//! zStLinkPower — STLINK-V3PWR control, measurement & bridge-GPIO tool.
//!
//! Two transports are used depending on the command:
//!   - Power/voltage/current commands talk to the device's VCP serial shell
//!     (see power.zig).
//!   - Voltage measurement and bridge GPIO talk to USB interface 3 via libusb
//!     (see usb.zig).
//!
//! Run with no arguments for periodic voltage measurement; see printUsage()
//! below (or the README) for the full command list.

const std = @import("std");
const Io = std.Io;
const File = Io.File;
const usb = @import("usb.zig");
const power = @import("power.zig");

// ── CLI ───────────────────────────────────────────────────────────────────────

const Command = union(enum) {
    measure,
    pwr_on,
    pwr_off,
    pwr_get,
    volt_set: u32, // millivolts
    volt_get,
    curr: struct { duration_ms: u32, freq_hz: u32 },
    raw: []const u8, // passthrough shell command on the power VCP
    gpio_init: struct { pin: u8, conf: usb.GpioConf },
    gpio_write: struct { pin: u8, value: u1 },
    gpio_read: u8,
    gpio_test,
};

/// Parse a GPIO pin token: accepts "0".."3" or "io0".."io3".
fn parsePin(s: []const u8) !u8 {
    const t = if (std.ascii.startsWithIgnoreCase(s, "io")) s[2..] else s;
    const n = std.fmt.parseInt(u8, t, 10) catch return error.InvalidPin;
    if (n >= usb.GPIO_COUNT) return error.InvalidPin;
    return n;
}

fn parseArgs(args: []const [:0]const u8) !Command {
    if (args.len == 0) return .measure;

    if (std.mem.eql(u8, args[0], "pwr")) {
        if (args.len < 2) return error.MissingArgument;
        if (std.mem.eql(u8, args[1], "on")) return .pwr_on;
        if (std.mem.eql(u8, args[1], "off")) return .pwr_off;
        if (std.mem.eql(u8, args[1], "get")) return .pwr_get;
        return error.InvalidArgument;
    }

    if (std.mem.eql(u8, args[0], "volt")) {
        if (args.len < 2) return error.MissingArgument;
        if (std.mem.eql(u8, args[1], "get")) return .volt_get;
        const mv = std.fmt.parseInt(u32, args[1], 10) catch return error.InvalidVoltage;
        if (mv < 1600 or mv > 3600 or mv % 100 != 0) return error.InvalidVoltage;
        return Command{ .volt_set = mv };
    }

    if (std.mem.eql(u8, args[0], "curr")) {
        if (args.len < 2) return error.MissingArgument;
        const duration_ms = std.fmt.parseInt(u32, args[1], 10) catch return error.InvalidArgument;
        if (duration_ms < 1 or duration_ms > 100_000) return error.InvalidArgument;
        var freq_hz: u32 = 1000;
        if (args.len >= 3) {
            freq_hz = std.fmt.parseInt(u32, args[2], 10) catch return error.InvalidArgument;
        }
        return Command{ .curr = .{ .duration_ms = duration_ms, .freq_hz = freq_hz } };
    }

    if (std.mem.eql(u8, args[0], "raw")) {
        if (args.len < 2) return error.MissingArgument;
        return Command{ .raw = args[1] };
    }

    if (std.mem.eql(u8, args[0], "gpio")) {
        if (args.len < 2) return error.MissingArgument;
        if (std.mem.eql(u8, args[1], "test")) return .gpio_test;
        if (args.len < 3) return error.MissingArgument;
        const pin = try parsePin(args[2]);

        if (std.mem.eql(u8, args[1], "init")) {
            if (args.len < 4) return error.MissingArgument;
            var conf: usb.GpioConf = .{};
            if (std.mem.eql(u8, args[3], "in")) {
                conf = .{ .mode = .input, .pull = .down };
            } else if (std.mem.eql(u8, args[3], "out")) {
                conf = .{ .mode = .output };
            } else if (std.mem.eql(u8, args[3], "out-od")) {
                conf = .{ .mode = .output, .out_type = .open_drain, .pull = .up };
            } else return error.InvalidArgument;
            return Command{ .gpio_init = .{ .pin = pin, .conf = conf } };
        }
        if (std.mem.eql(u8, args[1], "write")) {
            if (args.len < 4) return error.MissingArgument;
            const v: u1 = if (std.mem.eql(u8, args[3], "1")) 1 else if (std.mem.eql(u8, args[3], "0")) 0 else return error.InvalidArgument;
            return Command{ .gpio_write = .{ .pin = pin, .value = v } };
        }
        if (std.mem.eql(u8, args[1], "read")) {
            return Command{ .gpio_read = pin };
        }
        return error.InvalidArgument;
    }

    return error.UnknownCommand;
}

fn printUsage(w: anytype) !void {
    try w.print(
        \\Usage:
        \\  zStLinkPower                 periodic voltage measurement
        \\  zStLinkPower pwr on          turn power output ON
        \\  zStLinkPower pwr off         turn power output OFF
        \\  zStLinkPower pwr get         get power state
        \\  zStLinkPower volt <mV>       set voltage (1600-3600, step 100)
        \\  zStLinkPower volt get        get current voltage setting
        \\  zStLinkPower curr <ms> [hz]  stream current samples for <ms> at [hz]
        \\                               (default 1000 Hz); stdout: "<t_ms> <uA>"
        \\  zStLinkPower raw <cmd>       send a raw shell command (e.g. 'help')
        \\  zStLinkPower gpio init <pin> <in|out|out-od>   configure a bridge GPIO
        \\  zStLinkPower gpio write <pin> <0|1>            drive an output GPIO
        \\  zStLinkPower gpio read <pin>                   read a GPIO level
        \\  zStLinkPower gpio test                         loopback self-test
        \\                               <pin> = 0..3 or io0..io3 (Bridge_GPIO0..3)
        \\
    , .{});
}

// ── Main ──────────────────────────────────────────────────────────────────────

pub fn main(init: std.process.Init) !u8 {
    const io = init.io;
    const arena = init.arena.allocator();
    const allocator = init.gpa;

    const args = try init.minimal.args.toSlice(arena);

    // Unbuffered stdout: every print drains immediately.
    var out = File.stdout().writer(io, &.{});
    const w = &out.interface;

    const cmd = parseArgs(args[1..]) catch |err| {
        try w.print("Error: {s}\n\n", .{@errorName(err)});
        try printUsage(w);
        return 2;
    };

    // The run helpers print their own user-facing error message, so on failure
    // we just exit non-zero rather than letting Zig dump a stack trace.
    dispatch(io, allocator, w, cmd) catch return 1;
    return 0;
}

fn dispatch(io: Io, allocator: std.mem.Allocator, w: anytype, cmd: Command) !void {
    switch (cmd) {
        .measure => try usb.runMeasure(io, w),

        .pwr_on => try power.runPwrCmd(io, allocator, w, "pwr on"),
        .pwr_off => try power.runPwrCmd(io, allocator, w, "pwr off"),
        .pwr_get => try power.runPwrCmd(io, allocator, w, "pwr get"),
        .volt_get => try power.runPwrCmd(io, allocator, w, "volt get"),

        .volt_set => |mv| {
            var buf: [32]u8 = undefined;
            const vcp_cmd = try std.fmt.bufPrint(&buf, "volt vout {d}m", .{mv});
            try power.runPwrCmd(io, allocator, w, vcp_cmd);
        },

        .curr => |params| try power.runCurrentMeasure(io, allocator, w, params.duration_ms, params.freq_hz),

        .raw => |vcp_cmd| try power.runPwrCmd(io, allocator, w, vcp_cmd),

        .gpio_init => |g| try usb.runGpioInit(w, g.pin, g.conf),
        .gpio_write => |g| try usb.runGpioWrite(w, g.pin, g.value),
        .gpio_read => |pin| try usb.runGpioRead(w, pin),
        .gpio_test => try usb.runGpioTest(w),
    }
}
