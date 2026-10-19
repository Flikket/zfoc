const std = @import("std");

pub fn build(b: *std.Build) !void {
    const exec_name = "zfoc.elf";

    const target = b.standardTargetOptions(.{ .default_target = .{
        .abi = .eabihf,
        .cpu_arch = .thumb,
        .cpu_model = .{ .explicit = &std.Target.arm.cpu.cortex_m4 },
        .os_tag = .freestanding,
        .cpu_features_add = std.Target.arm.featureSet(&[_]std.Target.arm.Feature{
            .vfp4d16sp,
        }),
    } });

    const optimize = b.standardOptimizeOption(.{ .preferred_optimize_mode = .ReleaseFast });

    const elf = b.addExecutable(.{
        .name = exec_name,
        .root_module = b.createModule(.{
            .root_source_file = b.path("main.zig"),
            .target = target,
            .optimize = optimize,
            // .strip = true,
        }),
        .linkage = .static,
    });
    // elf.root_module.addCSourceFile("cmsis_device_g431xx.h");
    elf.entry = .{ .symbol_name = "reset_handler" };
    elf.setLinkerScript(b.path("linker.ld"));
    elf.link_gc_sections = true;
    elf.link_data_sections = true;
    elf.link_function_sections = true;
    b.installArtifact(elf);

    const flash = b.step("flash", "");
    const flash_argv = [_][:0]const u8{
        "C:\\ST\\STM32CubeCLT_1.17.0\\STM32CubeProgrammer\\bin\\STM32_Programmer_CLI.exe",
        "--connect",
        "port=swd",
        "shared",
        "--download",
        ".\\zig-out\\bin\\" ++ exec_name,
        "--hardRst",
        "--start",
    };
    flash.dependOn(&elf.step);
    flash.dependOn(&b.addSystemCommand(&flash_argv).step);
}
