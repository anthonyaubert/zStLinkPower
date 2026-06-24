//! Power supply control via the STLINK-V3PWR VCP serial port.
//!
//! The STLINK-V3PWR exposes a dedicated Virtual COM port (/dev/cu.usbmodem*)
//! for power management.  Communication is plain ASCII, 115200 8N1, CR+LF.
//!
//! Workflow:
//!   htc              → host take control (required before sending commands)
//!   pwr on/off/get   → control / query output state
//!   volt vout <X>m   → set output voltage in millivolts (1600–3600, step 100)
//!   volt get         → get current voltage setting
//!   hrc              → host release control
//!
//! The power port is identified by sending "whoami" and checking for the
//! "STLINK-V3PWR" string in the response.

const std = @import("std");
const Io = std.Io;
const File = Io.File;
const Dir = Io.Dir;
const c = @cImport(@cInclude("termios.h"));

// ── Serial port ───────────────────────────────────────────────────────────────

/// Open a serial port and configure it for 115200 8N1 raw mode.
fn openSerialPort(io: Io, path: []const u8) !File {
    const file = try Dir.openFileAbsolute(io, path, .{ .mode = .read_write });

    var tty: c.struct_termios = std.mem.zeroes(c.struct_termios);
    _ = c.tcgetattr(file.handle, &tty);
    tty.c_iflag = 0;
    tty.c_oflag = 0;
    tty.c_cflag = c.CS8 | c.CREAD | c.CLOCAL;
    tty.c_lflag = 0;
    tty.c_cc[c.VMIN] = 0;
    tty.c_cc[c.VTIME] = 15; // 1.5 s per-read timeout
    _ = c.cfsetispeed(&tty, c.B115200);
    _ = c.cfsetospeed(&tty, c.B115200);
    _ = c.tcsetattr(file.handle, c.TCSANOW, &tty);

    return file;
}

fn nowMs(io: Io) i64 {
    return Io.Clock.awake.now(io).toMilliseconds();
}

/// Send an ASCII command and collect the response until the "stlp >" prompt.
/// Returns the trimmed response text (excluding the prompt).
pub fn vcpCmd(io: Io, port: File, cmd: []const u8, buf: []u8) ![]const u8 {
    _ = c.tcflush(port.handle, c.TCIFLUSH);
    try port.writeStreamingAll(io, cmd);
    try port.writeStreamingAll(io, "\r\n");

    var total: usize = 0;
    const deadline = nowMs(io) + 3000;

    while (nowMs(io) < deadline) {
        var tmp: [128]u8 = undefined;
        const n = port.readStreaming(io, &.{&tmp}) catch 0;
        if (n > 0) {
            const end = @min(total + n, buf.len - 1);
            @memcpy(buf[total..end], tmp[0 .. end - total]);
            total = end;
            if (std.mem.indexOf(u8, buf[0..total], "stlp >") != null) break;
        } else {
            io.sleep(.fromMilliseconds(10), .awake) catch {};
        }
    }

    const raw = std.mem.trimEnd(u8, buf[0..total], " \r\n");
    if (std.mem.lastIndexOf(u8, raw, "stlp >")) |idx| {
        return std.mem.trim(u8, raw[0..idx], " \r\n");
    }
    return std.mem.trim(u8, raw, " \r\n");
}

// ── Port discovery ────────────────────────────────────────────────────────────

/// Return true if the port at `path` responds to "whoami" with "STLINK-V3PWR".
fn probeWhoami(io: Io, path: []const u8) bool {
    const port = openSerialPort(io, path) catch return false;
    defer port.close(io);
    var buf: [256]u8 = undefined;
    const resp = vcpCmd(io, port, "whoami", &buf) catch return false;
    return std.mem.indexOf(u8, resp, "STLINK-V3PWR") != null;
}

/// Scan /dev/cu.usbmodem* and return an allocated path to the power VCP port.
/// Caller must free the returned slice with `allocator.free`.
pub fn findPowerPort(io: Io, allocator: std.mem.Allocator) ![]const u8 {
    var dev_dir = try Dir.openDirAbsolute(io, "/dev", .{ .iterate = true });
    defer dev_dir.close(io);

    var it = dev_dir.iterate();
    while (try it.next(io)) |entry| {
        if (!std.mem.startsWith(u8, entry.name, "cu.usbmodem")) continue;
        const path = try std.fmt.allocPrint(allocator, "/dev/{s}", .{entry.name});
        if (probeWhoami(io, path)) return path;
        allocator.free(path);
    }
    return error.PowerPortNotFound;
}

// ── Current measurement ───────────────────────────────────────────────────────

/// Parse one ascii_dec sample token: "6409-07" => 6409 x 10^-7 A. Returns µA.
fn parseSample(token: []const u8) ?f64 {
    const dash = std.mem.indexOfScalar(u8, token, '-') orelse return null;
    if (dash == 0 or dash + 1 >= token.len) return null;
    const mantissa = std.fmt.parseInt(u64, token[0..dash], 10) catch return null;
    const exponent = std.fmt.parseInt(u32, token[dash + 1 ..], 10) catch return null;
    const amps = @as(f64, @floatFromInt(mantissa)) * std.math.pow(f64, 10.0, -@as(f64, @floatFromInt(exponent)));
    return amps * 1e6;
}

/// Stream current samples for `duration_ms` at `freq_hz` (ascii_dec protocol).
/// Output on stdout: one "<epoch_ms> <current_uA>" line per sample, where
/// epoch_ms is the host wall-clock time of the sample (start time + n/freq) —
/// directly correlatable with host-timestamped RTT logs.
/// Summary on stderr: "samples=N avg=... min=... max=... (uA)".
pub fn runCurrentMeasure(
    io: Io,
    allocator: std.mem.Allocator,
    w: anytype,
    duration_ms: u32,
    freq_hz: u32,
) !void {
    const port_path = findPowerPort(io, allocator) catch |err| {
        try w.print("Error: power VCP port not found ({s})\n", .{@errorName(err)});
        return err;
    };
    defer allocator.free(port_path);

    const port = try openSerialPort(io, port_path);
    defer port.close(io);

    var buf: [4096]u8 = undefined;
    _ = try vcpCmd(io, port, "htc", &buf);
    defer _ = vcpCmd(io, port, "hrc", &buf) catch {};

    _ = try vcpCmd(io, port, "format ascii_dec", &buf);
    _ = try vcpCmd(io, port, "output current", &buf);

    var cmd_buf: [64]u8 = undefined;
    _ = try vcpCmd(io, port, try std.fmt.bufPrint(&cmd_buf, "freq {d}", .{freq_hz}), &buf);
    _ = try vcpCmd(io, port, try std.fmt.bufPrint(&cmd_buf, "acqtime {d}m", .{duration_ms}), &buf);

    _ = c.tcflush(port.handle, c.TCIFLUSH);
    try port.writeStreamingAll(io, "start\r\n");
    const start_epoch_ms = Io.Clock.real.now(io).toMilliseconds();

    const deadline = nowMs(io) + duration_ms + 3000;
    var pending: std.ArrayList(u8) = .empty;
    defer pending.deinit(allocator);

    var count: u64 = 0;
    var sum: f64 = 0;
    var min_ua: f64 = std.math.floatMax(f64);
    var max_ua: f64 = 0;
    const period_us: u64 = 1_000_000 / freq_hz;

    // The shell prompt reappears right after "ack start", so it cannot be
    // used as an end-of-stream marker. Stop on expected sample count (finite
    // acqtime) or on the deadline.
    const expected: u64 = @as(u64, duration_ms) * freq_hz / 1000;

    while (count < expected and nowMs(io) < deadline) {
        var tmp: [2048]u8 = undefined;
        const n = port.readStreaming(io, &.{&tmp}) catch |err| blk: {
            std.debug.print("read error: {s}\n", .{@errorName(err)});
            break :blk 0;
        };
        if (n == 0) continue; // VTIME read timeout, keep waiting until deadline

        try pending.appendSlice(allocator, tmp[0..n]);

        while (std.mem.indexOfScalar(u8, pending.items, '\n')) |nl| {
            const line = std.mem.trim(u8, pending.items[0..nl], " \r\t");

            var tokens = std.mem.tokenizeAny(u8, line, " \t");
            while (tokens.next()) |token| {
                if (parseSample(token)) |ua| {
                    const t_ms = start_epoch_ms + @as(i64, @intCast(count * period_us / 1000));
                    try w.print("{d} {d:.1}\n", .{ t_ms, ua });
                    count += 1;
                    sum += ua;
                    if (ua < min_ua) min_ua = ua;
                    if (ua > max_ua) max_ua = ua;
                }
            }

            const rest_len = pending.items.len - nl - 1;
            std.mem.copyForwards(u8, pending.items[0..rest_len], pending.items[nl + 1 ..]);
            pending.shrinkRetainingCapacity(rest_len);
        }
    }

    _ = vcpCmd(io, port, "stop", &buf) catch {};

    if (count == 0) {
        std.debug.print("No current samples received.\n", .{});
        return error.NoSamples;
    }
    std.debug.print("samples={d} avg={d:.1} min={d:.1} max={d:.1} (uA)\n", .{
        count, sum / @as(f64, @floatFromInt(count)), min_ua, max_ua,
    });
}

// ── Public entry point ────────────────────────────────────────────────────────

/// Find the power VCP port, send `vcp_cmd` (e.g. "pwr on"), print the response.
/// Wraps the command with htc / hrc (host take/release control).
pub fn runPwrCmd(io: Io, allocator: std.mem.Allocator, w: anytype, vcp_cmd: []const u8) !void {
    const port_path = findPowerPort(io, allocator) catch |err| {
        try w.print("Error: power VCP port not found ({s})\n", .{@errorName(err)});
        return err;
    };
    defer allocator.free(port_path);

    try w.print("Power port: {s}\n", .{port_path});

    const port = try openSerialPort(io, port_path);
    defer port.close(io);

    var buf: [16384]u8 = undefined;
    _ = try vcpCmd(io, port, "htc", &buf);
    const resp = try vcpCmd(io, port, vcp_cmd, &buf);
    try w.print("{s}\n", .{resp});
    _ = try vcpCmd(io, port, "hrc", &buf);
}
