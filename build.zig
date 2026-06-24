//! zStLinkPower build script (Zig 0.15)
//!
//! Uses libusb (Homebrew) for direct USB communication with STLINK-V3PWR.
//! No ST proprietary library required.
//!
//! Prerequisites:
//!   brew install libusb
//!
//! Build & run:
//!   zig build run

const std = @import("std");

pub fn build(b: *std.Build) void {
    const target = b.standardTargetOptions(.{});
    const optimize = b.standardOptimizeOption(.{});

    // ---- Root module --------------------------------------------------------
    const mod = b.createModule(.{
        .root_source_file = b.path("src/main.zig"),
        .target = target,
        .optimize = optimize,
        .link_libc = true,
    });

    // libusb from Homebrew (arm64 Mac: /opt/homebrew, Intel: /usr/local)
    const homebrew_prefix = if (@import("builtin").cpu.arch == .aarch64)
        "/opt/homebrew"
    else
        "/usr/local";

    const libusb_lib = b.fmt("{s}/lib", .{homebrew_prefix});
    const libusb_inc = b.fmt("{s}/include/libusb-1.0", .{homebrew_prefix});

    mod.addLibraryPath(.{ .cwd_relative = libusb_lib });
    mod.addRPath(.{ .cwd_relative = libusb_lib });
    mod.addSystemIncludePath(.{ .cwd_relative = libusb_inc });
    mod.linkSystemLibrary("usb-1.0", .{ .use_pkg_config = .no });

    // ---- Executable ---------------------------------------------------------
    const exe = b.addExecutable(.{
        .name = "zStLinkPower",
        .root_module = mod,
    });

    b.installArtifact(exe);

    // ---- Run step -----------------------------------------------------------
    const run_cmd = b.addRunArtifact(exe);
    run_cmd.step.dependOn(b.getInstallStep());
    if (b.args) |args| {
        run_cmd.addArgs(args);
    }

    const run_step = b.step("run", "Run the zStLinkPower measurement tool");
    run_step.dependOn(&run_cmd.step);
}
