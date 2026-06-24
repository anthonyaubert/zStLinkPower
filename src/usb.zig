//! USB bulk communication with the STLINK-V3PWR bridge interface (libusb).
//!
//! Wire protocol: write a 16-byte command block to the bulk-OUT endpoint, then
//! read the response from the bulk-IN endpoint. All commands target the bridge
//! interface (USB interface 3).
//!
//! Commands implemented:
//!   0xFB 0x80 → ST_GETVERSION_EXT        (12-byte response)
//!   0xF7      → STLINK_GET_TARGET_VOLTAGE (8 bytes: 2×u32 LE ADC)
//!               Voltage = 2.0 × adc[1] × 1.2 / adc[0]
//!   0xFC 0x60/0x61/0x62 → bridge GPIO init / write / read (see below)

const std = @import("std");
const Io = std.Io;
const c = @cImport(@cInclude("libusb.h"));

// ── Constants ─────────────────────────────────────────────────────────────────
const STLINK_VID: u16 = 0x0483;
const STLINK_PIDS = [_]u16{
    0x374E, // STLINK-V3E (with mass-storage)
    0x374F, // STLINK-V3 (no mass-storage)
    0x3754, // STLINK-V3PWR (older FW)
    0x3757, // STLINK-V3PWR (newer FW)
};
const BRIDGE_INTERFACE: u8 = 3;
const CMD_GET_VERSION_EXT: u8    = 0xFB;
const CMD_GET_TARGET_VOLTAGE: u8 = 0xF7;
const CMD_SIZE: usize = 16;
const USB_TIMEOUT_MS: c_uint = 5000;

// ── Bridge GPIO protocol (STLINK-V3 BRIDGE, opcodes verified against ST's
//    open-source bridge.cpp) ────────────────────────────────────────────────
// CDB layout (16 bytes):
//   INIT : FC 60 mask cfg0 cfg1 cfg2 cfg3 0..      → resp[0]==0x80 (OK)
//   WRITE: FC 61 mask valbits 0..                  → resp[0]==0x80, resp[2]=errmask
//   READ : FC 62 mask 0..                          → resp[0]==0x80, resp[2]=errmask, resp[3]=levels
// cfg byte = mode(b1:0) | speed(b3:2)<<2 | pull(b5:4)<<4 | outtype(b6)<<6
const CMD_BRIDGE: u8         = 0xFC;
const BRIDGE_INIT_GPIO: u8   = 0x60;
const BRIDGE_SET_GPIO: u8    = 0x61; // STLINK_BRIDGE_SET_RESET_GPIO
const BRIDGE_READ_GPIO: u8   = 0x62;
const BRIDGE_OK: u8          = 0x80;

/// Number of GPIO lines the bridge exposes (Bridge_GPIO0..3 → connector IO0..IO3).
pub const GPIO_COUNT: u8 = 4;

pub const GpioMode = enum(u2) { input = 0, output = 1, analog = 3 };
pub const GpioPull = enum(u2) { none = 0, up = 1, down = 2 };
pub const GpioOutType = enum(u1) { push_pull = 0, open_drain = 1 };

pub const GpioConf = struct {
    mode: GpioMode = .input,
    speed: u2 = 0, // 0=low .. 3=very high
    pull: GpioPull = .none,
    out_type: GpioOutType = .push_pull,

    fn byte(self: GpioConf) u8 {
        return (@as(u8, @intFromEnum(self.mode)) & 0x03) |
            ((@as(u8, self.speed) << 2) & 0x0C) |
            ((@as(u8, @intFromEnum(self.pull)) << 4) & 0x30) |
            ((@as(u8, @intFromEnum(self.out_type)) << 6) & 0x40);
    }
};

// ── Types ─────────────────────────────────────────────────────────────────────
const Endpoints = struct { bulk_in: u8, bulk_out: u8 };

pub const FirmwareVersion = struct {
    major: u8, swim: u8, jtag: u8, msc: u8, bridge: u8, power: u8,
    vid: u16, pid: u16,
};

pub const Measurement = struct {
    adc_ref: u32,
    adc_val: u32,

    pub fn voltage(self: Measurement) f64 {
        if (self.adc_ref == 0) return 0.0;
        return 2.0 * @as(f64, @floatFromInt(self.adc_val)) * 1.2 /
            @as(f64, @floatFromInt(self.adc_ref));
    }
};

// ── Device discovery ──────────────────────────────────────────────────────────

fn findStlink(ctx: *c.libusb_context) !*c.libusb_device {
    var dev_list: [*c]?*c.libusb_device = undefined;
    const count = c.libusb_get_device_list(ctx, &dev_list);
    if (count < 0) return error.LibUsbError;
    defer c.libusb_free_device_list(dev_list, 1);

    var found: ?*c.libusb_device = null;
    for (0..@intCast(count)) |i| {
        const dev = dev_list[i] orelse continue;
        var desc: c.libusb_device_descriptor = undefined;
        if (c.libusb_get_device_descriptor(dev, &desc) != 0) continue;
        if (desc.idVendor != STLINK_VID) continue;
        for (STLINK_PIDS) |pid| {
            if (desc.idProduct == pid) {
                _ = c.libusb_ref_device(dev);
                found = dev;
                break;
            }
        }
        if (found != null) break;
    }
    return found orelse error.DeviceNotFound;
}

fn findBulkEndpoints(handle: *c.libusb_device_handle, iface_num: u8) !Endpoints {
    const dev = c.libusb_get_device(handle);
    var cfg: ?*c.libusb_config_descriptor = null;
    if (c.libusb_get_active_config_descriptor(dev, &cfg) != 0) return error.ConfigDescError;
    defer c.libusb_free_config_descriptor(cfg);

    var ep_in: u8 = 0;
    var ep_out: u8 = 0;
    for (cfg.?.interface[0..cfg.?.bNumInterfaces]) |iface| {
        if (iface.num_altsetting < 1) continue;
        const alt = iface.altsetting[0];
        if (alt.bInterfaceNumber != iface_num) continue;
        for (alt.endpoint[0..alt.bNumEndpoints]) |ep| {
            if (ep.bmAttributes & c.LIBUSB_TRANSFER_TYPE_MASK != c.LIBUSB_TRANSFER_TYPE_BULK) continue;
            if ((ep.bEndpointAddress & c.LIBUSB_ENDPOINT_DIR_MASK) == c.LIBUSB_ENDPOINT_IN) {
                ep_in = ep.bEndpointAddress;
            } else {
                ep_out = ep.bEndpointAddress;
            }
        }
        break;
    }
    if (ep_in == 0 or ep_out == 0) return error.EndpointsNotFound;
    return .{ .bulk_in = ep_in, .bulk_out = ep_out };
}

// ── Low-level transfer ────────────────────────────────────────────────────────

fn makeCmd(opcode: u8, arg: u8) [CMD_SIZE]u8 {
    var cmd = [_]u8{0} ** CMD_SIZE;
    cmd[0] = opcode;
    cmd[1] = arg;
    return cmd;
}

fn sendCmd(handle: *c.libusb_device_handle, eps: Endpoints, cmd: [CMD_SIZE]u8, resp: []u8) !usize {
    var tx: [CMD_SIZE]u8 = cmd;
    var transferred: c_int = 0;
    if (c.libusb_bulk_transfer(handle, eps.bulk_out, &tx, CMD_SIZE, &transferred, USB_TIMEOUT_MS) != 0
        or transferred != CMD_SIZE) return error.UsbWriteError;
    if (c.libusb_bulk_transfer(handle, eps.bulk_in, resp.ptr, @intCast(resp.len), &transferred, USB_TIMEOUT_MS) != 0)
        return error.UsbReadError;
    return @intCast(transferred);
}

// ── Bridge GPIO commands ────────────────────────────────────────────────────

/// Configure the GPIO lines selected by `mask` (bit i → IO i). `confs[i]` is
/// applied to line i; only masked lines are reconfigured by the firmware.
pub fn gpioInit(handle: *c.libusb_device_handle, eps: Endpoints, mask: u8, confs: [GPIO_COUNT]GpioConf) !void {
    var cmd = [_]u8{0} ** CMD_SIZE;
    cmd[0] = CMD_BRIDGE;
    cmd[1] = BRIDGE_INIT_GPIO;
    cmd[2] = mask;
    for (0..GPIO_COUNT) |i| cmd[3 + i] = confs[i].byte();

    var resp: [2]u8 = undefined;
    if (try sendCmd(handle, eps, cmd, &resp) < 2) return error.ShortResponse;
    if (resp[0] != BRIDGE_OK) return error.BridgeError;
}

/// Result of a GPIO write/read: per-line error mask and (for read) levels.
pub const GpioStatus = struct {
    err_mask: u8, // bit i set → error on IO i (e.g. line not initialized)
    levels: u8,   // bit i = level of IO i (valid for reads)
};

/// Drive the masked GPIO lines: bit i of `values` → level for IO i.
pub fn gpioWrite(handle: *c.libusb_device_handle, eps: Endpoints, mask: u8, values: u8) !GpioStatus {
    var cmd = [_]u8{0} ** CMD_SIZE;
    cmd[0] = CMD_BRIDGE;
    cmd[1] = BRIDGE_SET_GPIO;
    cmd[2] = mask;
    cmd[3] = values & mask;

    var resp: [8]u8 = undefined;
    if (try sendCmd(handle, eps, cmd, &resp) < 8) return error.ShortResponse;
    if (resp[0] != BRIDGE_OK) return error.BridgeError;
    return .{ .err_mask = resp[2], .levels = 0 };
}

/// Read the masked GPIO lines; `levels` bit i holds the level of IO i.
pub fn gpioRead(handle: *c.libusb_device_handle, eps: Endpoints, mask: u8) !GpioStatus {
    var cmd = [_]u8{0} ** CMD_SIZE;
    cmd[0] = CMD_BRIDGE;
    cmd[1] = BRIDGE_READ_GPIO;
    cmd[2] = mask;

    var resp: [8]u8 = undefined;
    if (try sendCmd(handle, eps, cmd, &resp) < 8) return error.ShortResponse;
    if (resp[0] != BRIDGE_OK) return error.BridgeError;
    return .{ .err_mask = resp[2], .levels = resp[3] };
}

// ── STLINK commands ───────────────────────────────────────────────────────────

pub fn getVersionExt(handle: *c.libusb_device_handle, eps: Endpoints) !FirmwareVersion {
    var resp: [12]u8 = undefined;
    if (try sendCmd(handle, eps, makeCmd(CMD_GET_VERSION_EXT, 0x80), &resp) < 12) return error.ShortResponse;
    return .{
        .major  = resp[0], .swim  = resp[1], .jtag  = resp[2], .msc   = resp[3],
        .bridge = resp[4], .power = resp[5],
        .vid = @as(u16, resp[9])  << 8 | resp[8],
        .pid = @as(u16, resp[11]) << 8 | resp[10],
    };
}

pub fn getTargetVoltage(handle: *c.libusb_device_handle, eps: Endpoints) !Measurement {
    var resp: [8]u8 = undefined;
    if (try sendCmd(handle, eps, makeCmd(CMD_GET_TARGET_VOLTAGE, 0), &resp) < 8) return error.ShortResponse;
    return .{
        .adc_ref = std.mem.readInt(u32, resp[0..4], .little),
        .adc_val = std.mem.readInt(u32, resp[4..8], .little),
    };
}

// ── Bridge connection helper ────────────────────────────────────────────────

/// Owns a libusb context with the STLINK-V3PWR bridge interface claimed.
/// `close()` releases the interface and tears the context down.
const Bridge = struct {
    ctx: *c.libusb_context,
    handle: *c.libusb_device_handle,
    eps: Endpoints,
    vid: u16,
    pid: u16,

    fn open() !Bridge {
        var ctx: ?*c.libusb_context = null;
        if (c.libusb_init(&ctx) != 0) return error.LibUsbInitFailed;
        errdefer c.libusb_exit(ctx);

        const dev = try findStlink(ctx.?);
        defer c.libusb_unref_device(dev);

        var desc: c.libusb_device_descriptor = undefined;
        _ = c.libusb_get_device_descriptor(dev, &desc);

        var handle: ?*c.libusb_device_handle = null;
        if (c.libusb_open(dev, &handle) != 0) return error.CannotOpenDevice;
        errdefer c.libusb_close(handle);

        _ = c.libusb_set_auto_detach_kernel_driver(handle, 1);
        if (c.libusb_claim_interface(handle.?, BRIDGE_INTERFACE) != 0) return error.CannotClaimInterface;

        const eps = try findBulkEndpoints(handle.?, BRIDGE_INTERFACE);
        return .{ .ctx = ctx.?, .handle = handle.?, .eps = eps, .vid = desc.idVendor, .pid = desc.idProduct };
    }

    fn close(self: Bridge) void {
        _ = c.libusb_release_interface(self.handle, BRIDGE_INTERFACE);
        c.libusb_close(self.handle);
        c.libusb_exit(self.ctx);
    }
};

/// Open the bridge, printing a friendly error on failure.
fn openBridge(w: anytype) !Bridge {
    return Bridge.open() catch |err| {
        try w.print("Error: cannot open STLINK-V3PWR bridge ({s})\n", .{@errorName(err)});
        return err;
    };
}

// ── Measurement entry point ─────────────────────────────────────────────────

/// Continuously print the target voltage read from the bridge ADC.
pub fn runMeasure(io: Io, w: anytype) !void {
    const br = try openBridge(w);
    defer br.close();

    try w.print("Found STLINK  VID=0x{X:0>4}  PID=0x{X:0>4}\n", .{ br.vid, br.pid });
    try w.print("Bulk OUT=0x{X:0>2}  Bulk IN=0x{X:0>2}\n", .{ br.eps.bulk_out, br.eps.bulk_in });

    if (getVersionExt(br.handle, br.eps)) |ver| {
        try w.print("Firmware V{d}J{d}M{d}B{d}P{d}  VID=0x{X:0>4} PID=0x{X:0>4}\n",
            .{ ver.major, ver.jtag, ver.msc, ver.bridge, ver.power, ver.vid, ver.pid });
    } else |_| {}

    try w.print("\nMeasuring target voltage (Ctrl+C to stop)...\n\n", .{});
    var count: u32 = 0;
    while (true) : (count += 1) {
        if (getTargetVoltage(br.handle, br.eps)) |m| {
            try w.print("[{d:>4}]  Vtarget = {d:.3} V  (ref={d}  val={d})\n",
                .{ count, m.voltage(), m.adc_ref, m.adc_val });
        } else |err| {
            try w.print("[{d:>4}]  Error: {s}\n", .{ count, @errorName(err) });
            io.sleep(.fromSeconds(1), .awake) catch {};
            continue;
        }
        io.sleep(.fromMilliseconds(500), .awake) catch {};
    }
}

// ── GPIO entry points (CLI) ─────────────────────────────────────────────────

fn pinName(i: u8) []const u8 {
    return switch (i) {
        0 => "IO0", 1 => "IO1", 2 => "IO2", 3 => "IO3", else => "?",
    };
}

/// Configure one GPIO line (`pin` 0..3) according to `conf`.
/// The configuration persists in the device until reconfigured or power-cycled,
/// so a later `write`/`read` invocation (separate process) sees it.
pub fn runGpioInit(w: anytype, pin: u8, conf: GpioConf) !void {
    const br = try openBridge(w);
    defer br.close();

    const mask: u8 = @as(u8, 1) << @intCast(pin);
    var confs = [_]GpioConf{.{}} ** GPIO_COUNT;
    confs[pin] = conf;
    try gpioInit(br.handle, br.eps, mask, confs);
    try w.print("{s} configured as {s}\n", .{ pinName(pin), @tagName(conf.mode) });
}

/// Drive one GPIO line high or low (must be configured as output first).
pub fn runGpioWrite(w: anytype, pin: u8, value: u1) !void {
    const br = try openBridge(w);
    defer br.close();

    const mask: u8 = @as(u8, 1) << @intCast(pin);
    const vbits: u8 = if (value == 1) mask else 0;
    const st = try gpioWrite(br.handle, br.eps, mask, vbits);
    if (st.err_mask & mask != 0) {
        try w.print("Error: {s} not initialized as output (run 'gpio init {d} out' first)\n", .{ pinName(pin), pin });
        return error.GpioNotInitialized;
    }
    try w.print("{s} = {d}\n", .{ pinName(pin), value });
}

/// Read one GPIO line and print its level.
pub fn runGpioRead(w: anytype, pin: u8) !void {
    const br = try openBridge(w);
    defer br.close();

    const mask: u8 = @as(u8, 1) << @intCast(pin);
    const st = try gpioRead(br.handle, br.eps, mask);
    if (st.err_mask & mask != 0) {
        try w.print("Error: {s} not initialized (run 'gpio init {d} in' first)\n", .{ pinName(pin), pin });
        return error.GpioNotInitialized;
    }
    const level: u1 = if (st.levels & mask != 0) 1 else 0;
    try w.print("{s} = {d}\n", .{ pinName(pin), level });
}

/// Wiring self-test: drive each IO line both high and low and read the others
/// back, in a single USB session. A jumper between two IO pins shows up as a
/// confirmed pair. Requires T_VCC (connector pin 13) to be powered, otherwise
/// the connector pins are hi-Z and no coupling can be observed.
pub fn runGpioTest(w: anytype) !void {
    const br = try openBridge(w);
    defer br.close();

    // Robust coupling probe. A reader is only "coupled" to the driver if it
    // FOLLOWS the driver in BOTH polarities:
    //   phase HIGH: driver pushes 1, readers pull-down -> coupled reader = 1
    //   phase LOW : driver pulls  0, readers pull-up   -> coupled reader = 0
    // A pin that reads the driven value in just one phase is a pull/rail
    // artifact, not a real wire.
    try w.print("GPIO coupling probe (both polarities; * = follows in both)\n", .{});
    var couple = [_][GPIO_COUNT]bool{[_]bool{false} ** GPIO_COUNT} ** GPIO_COUNT;
    for (0..GPIO_COUNT) |driver| {
        const dmask: u8 = @as(u8, 1) << @intCast(driver);

        // phase HIGH
        var hi = [_]GpioConf{.{ .mode = .input, .pull = .down }} ** GPIO_COUNT;
        hi[driver] = .{ .mode = .output };
        try gpioInit(br.handle, br.eps, 0x0F, hi);
        _ = try gpioWrite(br.handle, br.eps, dmask, dmask);
        const sh = try gpioRead(br.handle, br.eps, 0x0F);

        // phase LOW
        var lo = [_]GpioConf{.{ .mode = .input, .pull = .up }} ** GPIO_COUNT;
        lo[driver] = .{ .mode = .output };
        try gpioInit(br.handle, br.eps, 0x0F, lo);
        _ = try gpioWrite(br.handle, br.eps, dmask, 0);
        const sl = try gpioRead(br.handle, br.eps, 0x0F);

        try w.print("  drive {s}: ", .{pinName(@intCast(driver))});
        for (0..GPIO_COUNT) |i| {
            if (i == driver) continue;
            const m: u8 = @as(u8, 1) << @intCast(i);
            const h: u1 = if (sh.levels & m != 0) 1 else 0; // expect 1 if coupled
            const l: u1 = if (sl.levels & m != 0) 1 else 0; // expect 0 if coupled
            const linked = (h == 1) and (l == 0);
            couple[driver][i] = linked;
            try w.print("{s}[hi={d} lo={d}]{s} ", .{ pinName(@intCast(i)), h, l, if (linked) "*" else "" });
        }
        try w.print("\n", .{});
    }

    // Summarize confirmed pairs (coupling seen from at least one direction).
    var found = false;
    for (0..GPIO_COUNT) |a| {
        for (a + 1..GPIO_COUNT) |b| {
            if (couple[a][b] or couple[b][a]) {
                try w.print("PAIR: {s} <-> {s} connected\n", .{ pinName(@intCast(a)), pinName(@intCast(b)) });
                found = true;
            }
        }
    }
    if (!found) try w.print("RESULT: no confirmed pair -> jumpers open OR T_VCC not powered.\n", .{});
}
