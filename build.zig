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

    // ReleaseFast by default: the control interrupt has to fit in its 50 us
    // period (20 kHz PWM).
    // Use -Ddebug=true to build an unoptimised image for gdb.
    const debug = b.option(bool, "debug", "build without optimisations (gdb)") orelse false;
    // The bench supply voltage. Every sweep voltage is commanded relative to it,
    // so a wrong value scales every current in the log.
    const vdc_volts = b.option(f32, "vdc", "DC bus voltage in volts (default 12)") orelse 12.0;
    const opts = b.addOptions();
    opts.addOption(f32, "vdc", vdc_volts);
    // Square carrier instead of a sine. Measured on the model: exact on a clean
    // bridge, but no better than the sine against a conduction threshold in
    // series with each phase. Default on, because the next question at the bench
    // is which kind of knee this bridge has.
    const square = b.option(bool, "square", "square carrier instead of a sine (default true)") orelse true;
    opts.addOption(bool, "square", square);
    // Standstill prober instead of any carrier. See pulse.zig: the bridge's
    // per phase threshold cancels in the difference of two current slopes, which
    // is the only method so far that it does not spoil.
    const prober_mode = b.option(bool, "prober", "standstill pulse prober, no carrier (default true)") orelse true;
    opts.addOption(bool, "prober", prober_mode);
    // Calibration mode for the prober: fixed amplitude on all three axes, no
    // adaptation, and the inductance printed once per chord length. Answers
    // whether the first sample of a pulse is low, and where the rise stops being
    // linear, without any feedback loop arguing about it.
    // Floor on the prober's pulse amplitude. Below the bridge's per phase knee a
    // pulse measures the knee, not the winding; measured on the bench, 2.0 V
    // measures nothing on two axes and 3.5 V measures all three alike.
    // Ticks of zero volts between pulses. The pulses carry about 0.6 A on average
    // at three volts, which is a brake you can feel with your hand on the
    // carriage; a longer gap trades measurement rate for drag.
    // Crawl: drive a small torque vector along the measured angle. The first
    // mode in which the prober moves the motor instead of measuring it, so it is
    // off unless asked for, with a current limit, a voltage clamp, an abort when
    // the fit loses the rotor, and a twenty second stop.
    // Amplifier gain the firmware assumes. The DRV8301 power-on default is 10,
    // and the SPI writes that would raise it to 40 are not reaching the chip:
    // every boot reads back cr1=0 cr2=0. So the number here has to be whichever
    // gain the chip is actually running at, and that is settled by measurement,
    // not by argument: hold a vector, compare the amps with volts over ohms.
    // Open loop vector drive: rotate the applied voltage vector at an electrical
    // frequency and let the carriage follow it, the way a stepper follows its
    // driver. There is no position feedback in this mode at all - that is the
    // point, and the limitation: a coreless motor has no detent torque, so it
    // follows only while the load stays under what the current can hold.
    const vector_hz = b.option(f32, "vector", "open loop electrical frequency, Hz (0 = off)") orelse 0.0;
    opts.addOption(f32, "vector", vector_hz);
    const vamp = b.option(f32, "vamp", "open loop vector amplitude, volts (default 0.06)") orelse 0.06;
    opts.addOption(f32, "vamp", vamp);
    // One electrical cycle per two magnets of the track, so this is the distance
    // the carriage moves for every full turn of the applied vector. Measure it
    // with a ruler: the pitch of the magnets, times two.
    const pitch = b.option(f32, "pitch", "millimetres of travel per electrical cycle (default 20)") orelse 20.0;
    opts.addOption(f32, "pitch", pitch);
    const cgain = b.option(f32, "cgain", "current sense amplifier gain (default 40, which cr1=0x117A selects)") orelse 40.0;
    opts.addOption(f32, "cgain", cgain);
    const crawl = b.option(f32, "crawl", "crawl torque in amps along the measured angle (default 0 = off)") orelse 0.0;
    opts.addOption(f32, "crawl", crawl);
    const gap = b.option(u32, "gap", "prober gap ticks between pulses (default 44)") orelse 44;
    opts.addOption(u32, "gap", gap);
    const minv = b.option(f32, "minv", "prober minimum pulse amplitude in volts (default 3.0)") orelse 3.0;
    opts.addOption(f32, "minv", minv);
    const cal = b.option(bool, "cal", "prober calibration: fixed amplitude, L per chord length") orelse false;
    opts.addOption(bool, "cal", cal);
    const calv = b.option(f32, "calv", "calibration amplitude in volts (default 2.0)") orelse 2.0;
    opts.addOption(f32, "calv", calv);
    // Hold a steady vector along one axis instead of pulsing, and print all three
    // currents. Answers whether a leg that carries nothing during a 300 us pulse
    // carries current when the vector is simply held - a bootstrap that never
    // charges looks exactly like a dead phase in the pulsed path only.
    const calhold = b.option(i32, "calhold", "hold a steady vector along this axis (-1 off)") orelse -1;
    opts.addOption(i32, "calhold", calhold);

    // Bridge parked at exactly 50 percent, nothing switching, no pulses. Three
    // phase outputs then sit at half the bus and can be compared with a
    // multimeter, which is the only instrument this bench has. A half dead leg -
    // a gate resistor, a bootstrap, a DRV pin that never moves - shows up as a
    // leg whose average is 0 or full rail while the other two are at half. The
    // body diodes read perfect in that state, which is why the diode test kept
    // passing while the phase did nothing.
    const hold50 = b.option(bool, "hold50", "park the bridge at 50 percent, nothing else") orelse false;
    opts.addOption(bool, "hold50", hold50);

    // The reverse vector, held forever instead of for the few hundred
    // milliseconds the boot check uses. Same idea as hold50: the fault is visible
    // on a meter or a scope only if the state can be held long enough to look at,
    // and a window that has to be caught by power cycling is a window that gets
    // missed. Minus two volts along phase A: leg A low, legs B and C high.
    const holdneg = b.option(bool, "holdneg", "hold minus 2 V along phase A, nothing else") orelse false;
    opts.addOption(bool, "holdneg", holdneg);
    // Sliding mode observer + PLL (smo.zig): the position estimate from the
    // back-EMF instead of the inductance. HFI cannot work on this motor, see
    // the README. The defaults are the bench values; see smo.zig for what each
    // one does and how it is limited.
    const smo_on = b.option(bool, "smo", "position from the sliding mode observer + PLL instead of HFI (default false)") orelse false;
    opts.addOption(bool, "smo", smo_on);
    // Sliding gain in volts: above the back-EMF amplitude plus the bridge error.
    const smo_k = b.option(f32, "smo_k", "SMO sliding gain in volts (default 2.5)") orelse 2.5;
    opts.addOption(f32, "smo_k", smo_k);
    // Nominal phase resistance, ohm, and inductance, microhenry, of the model.
    const smo_r = b.option(f32, "smo_r", "SMO model phase resistance in ohm (default 0.1)") orelse 0.1;
    opts.addOption(f32, "smo_r", smo_r);
    const smo_luh = b.option(f32, "smo_luh", "SMO model phase inductance in microhenry (default 32)") orelse 32.0;
    opts.addOption(f32, "smo_luh", smo_luh);
    // Bridge conduction threshold per phase, volts. Measured between 1.0 and
    // 1.5 V on this bridge; the observer models it, it does not remove it.
    const smo_knee = b.option(f32, "smo_knee", "bridge threshold per phase in volts, modelled by the SMO (default 1.2)") orelse 1.2;
    opts.addOption(f32, "smo_knee", smo_knee);
    // Only the angle on the UART, as `pos: X.Y` at the telemetry rate. Every
    // other line is dropped: boot, sweep, state, [smo], [map], warnings. The
    // HardFault report goes through fault.zig and is not affected.
    const angle_only = b.option(bool, "angle_only", "print only the position angle on the UART (pos: X.Y), drop everything else") orelse false;
    opts.addOption(bool, "angle_only", angle_only);

    const optimize: std.builtin.OptimizeMode = if (debug) .Debug else .ReleaseFast;
    const tests = b.addTest(.{
        .root_module = b.createModule(.{
            .root_source_file = b.path("hfi.zig"),
            .target = b.graph.host,
            .optimize = .Debug, // safety checks on, tests have no deadline
        }),
    });
    const run_tests = b.addRunArtifact(tests);
    const pulse_tests = b.addTest(.{
        .root_module = b.createModule(.{
            .root_source_file = b.path("pulse.zig"),
            .target = b.graph.host,
            .optimize = .Debug,
        }),
    });
    const run_pulse_tests = b.addRunArtifact(pulse_tests);
    const smo_tests = b.addTest(.{
        .root_module = b.createModule(.{
            .root_source_file = b.path("smo.zig"),
            .target = b.graph.host,
            .optimize = .Debug,
        }),
    });
    const run_smo_tests = b.addRunArtifact(smo_tests);
    const test_step = b.step("test", "Run the observer, SMO and prober tests on the host");
    test_step.dependOn(&run_tests.step);
    test_step.dependOn(&run_pulse_tests.step);
    test_step.dependOn(&run_smo_tests.step);

    const elf = b.addExecutable(.{
        .name = exec_name,
        .root_module = b.createModule(.{
            .root_source_file = b.path("main.zig"),
            .target = target,
            .optimize = optimize,
            .imports = &.{.{ .name = "build_options", .module = opts.createModule() }},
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

    // --- uart probe: minimal firmware, see probe.zig -----------------------
    const probe = b.addExecutable(.{
        .name = "probe.elf",
        .root_module = b.createModule(.{
            .root_source_file = b.path("probe.zig"),
            .target = target,
            .optimize = optimize,
        }),
        .linkage = .static,
    });
    probe.entry = .{ .symbol_name = "reset_handler" };
    probe.setLinkerScript(b.path("linker.ld"));
    probe.link_gc_sections = true;
    probe.link_data_sections = true;
    probe.link_function_sections = true;
    const probe_step = b.step("probe", "Build the minimal uart probe firmware");
    probe_step.dependOn(&b.addInstallArtifact(probe, .{}).step);

    const probe_flash = b.step("probe-flash", "Build and flash the uart probe");
    const probe_flash_argv = [_][:0]const u8{
        "C:\\ST\\STM32CubeCLT_1.17.0\\STM32CubeProgrammer\\bin\\STM32_Programmer_CLI.exe",
        "--connect",
        "port=swd",
        "shared",
        "--download",
        ".\\zig-out\\bin\\probe.elf",
        "--hardRst",
        "--start",
    };
    probe_flash.dependOn(&probe.step);
    probe_flash.dependOn(&b.addSystemCommand(&probe_flash_argv).step);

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
