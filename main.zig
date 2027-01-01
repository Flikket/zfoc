//! HFI (high frequency injection) position estimation bring-up firmware.
//!
//! Everything that is not needed for the position estimate is switched off:
//! no open loop spinning, no current/torque control. The estimated electrical
//! rotor angle is streamed out on USART2 (115200 8N1, PA2 = TX, PA3 = RX) at
//! 50 Hz:
//!
//!     pos: 123.4 err: -12 hf: 312 ia: -27354 iapp: 88 ib: -27313 ibpp: 82 miss: 0
//!
//!     pos      estimated electrical angle, 0.0 .. 359.9 deg
//!     err      internal PLL error * 1000 (0 when locked, saturates at +-1000)
//!     hf       amplitude of the injected high frequency current [mA]
//!     ia, ib   measured phase currents [mA]
//!     iapp,ibpp peak to peak of ia/ib over the telemetry block [mA] - this is
//!              where the injected HF current shows up
//!     miss     ADC conversions that timed out (must stay 0)
//!
//! The angle is known modulo 180 deg (see the comment in hfi.zig): rotating
//! the shaft by hand should show a jump at +-180 deg, not a smooth 360.
//!
//! The boot banner is printed at start up and repeated every ~12 s, so it also
//! shows up if the serial port is opened after the board was reset.
//!
//! Interesting knobs live in `observer_config()` below.

const std = @import("std");
const cm = @import("f405_2.zig");
const hfi = @import("hfi.zig");
const smo = @import("smo.zig");
const clocks = @import("clocks.zig");
const uart = @import("uart.zig");
const fault = @import("fault.zig");

/// Every fault that the vector table can route here prints a report on USART2
/// (see fault.zig) instead of leaving the board silent.
pub const hard_fault_handler = fault.handler;

comptime {
    _ = cm; // pulls in the vector table and reset_handler
}

// ---------------------------------------------------------------------------
// Tunables
// ---------------------------------------------------------------------------

/// Target control interrupt rate. The real one is derived from the actual TIM1
/// clock in setup_timing(), so the firmware behaves the same at 168 MHz and in
/// the 16 MHz fallback (where ARR shrinks to keep the rate).
const target_isr_hz: f32 = 20_000.0;

/// TIM1 is centre aligned, PSC = 0, one interrupt per PWM period.
/// Both are computed at start up from clocks.timer1_hz().
var pwm_arr: u16 = 2100 - 1;
var isr_hz: f32 = 20_000.0;

const build_options = @import("build_options");

/// DC bus voltage used to scale the phase voltages into PWM duties [V].
/// -Dvdc=18 when the bench supply runs at 18 V. This is not cosmetic: every
/// voltage printed by the sweep is the *commanded* one, and at 12 V against a
/// 20 V assumption the bridge was actually being asked for 0.6x that. Changing
/// the supply therefore moved every current in the log and made a healing joint
/// look like a repaired board.
const vdc: f32 = build_options.vdc;

/// Current sense chain: i = (adc_volts - offset) / (gain * shunt).
const adc_vref: f32 = 3.3;
const adc_full_scale: f32 = 4096.0;
// DRV8301 amplifier gain. This is written to control register 2 at boot (the
// writes used to be discarded along with the reads), so the number here and the
// number in the chip agree - which they did not while the gain was left at the
// reset value of 10 and everything was scaled for 40.
const current_gain: f32 = build_options.cgain;
const shunt_ohm: f32 = 0.0005; // 0.5 mOhm, ODrive v3.5 and later
/// Bus divider on the 24 V board: 11:1.
const vbus_divider: f32 = 11.0;
/// Bus voltage measured this period, used for the modulation instead of a
/// compile-time constant.
var vdc_live: f32 = vdc;

fn smo_config(sample_hz: f32) smo.Config {
    return .{
        .sample_hz = sample_hz,
        .r_ohm = build_options.smo_r,
        .l_henry = build_options.smo_luh * 1e-6,
        .k_volts = build_options.smo_k,
    };
}

fn observer_config(sample_hz: f32) hfi.Config {
    return .{
    .injection = if (build_options.square) .square else .sine,
    .sample_hz = sample_hz,
    .inject_hz = 1_000.0,
    // 0.5 V at 1 kHz into ~120 uH is ~0.7 A of HF current. Raise it if `hf`
    // in the UART frame is too small/noisy, lower it if the motor sings too
    // loudly or gets warm while standing still.
    .inject_volts = 0.5,
    .demod_lpf_hz = 100.0,
    .pll_kp = 250.0,
    .pll_ki = 12_000.0,
    .saliency_sign = 1.0,
    .angle_trim = 0.0,
    };
}

const uart_baud: u32 = 115200;

/// UART frame rate = isr_hz / telemetry_div (20 Hz at 40 kHz).
var telemetry_div: u32 = 1000;
/// Samples per stroke map line: a quarter of a second at the 40 kHz interrupt.
const map_window: u32 = 10000;
/// Last map sequence number that was printed, so each window prints once.
var map_last_seq: u32 = 0xFFFF_FFFF;
/// Consecutive quarter second windows in which nothing at all locked.
var no_lock_windows: u32 = 0;
var fault_reported: u32 = 0;
var trace_last_gen: u32 = 0;
/// Set once when a prober build is asked to measure without ever having run a
/// cycle - which is what hold50 and holdneg do, by design. Printing the default
/// zeros in that state was read as a broken prober and cost a session of
/// hunting a hardware fault that the sweep had already disproved.
var parked_note: u8 = 0;

/// Repeat the boot banner every N telemetry frames (50 Hz * 12 s).
const banner_period: u32 = 600;

// ---------------------------------------------------------------------------
// Global state (filled by the TIM1 CC interrupt, read by main)
// ---------------------------------------------------------------------------

const pulse = @import("pulse.zig");

var observer: hfi.Observer = undefined;
/// Sliding mode observer + PLL (-Dsmo): the position estimate when it is on.
var smo_obs: smo.Observer = undefined;
/// Statistics of the current map window, filled in smo_tick and published at
/// the window boundary.
const SmoWindow = struct {
    n: u32 = 0,
    valid: u32 = 0,
    ia_min: f32 = 1e9,
    ia_max: f32 = -1e9,
    ib_min: f32 = 1e9,
    ib_max: f32 = -1e9,
    emf_max: f32 = 0.0,
    jumps: u32 = 0,
    prev_ib: f32 = 0.0,
    ie_sum: [2]f32 = .{ 0.0, 0.0 },
    z_sum: [2]f32 = .{ 0.0, 0.0 },
    i_sum: [2]f32 = .{ 0.0, 0.0 },
};
var smo_win: SmoWindow = .{};
/// Median of three on each measured phase current before the observer sees it:
/// a bad ADC sample on phase B was kicking the PLL (see smo.Median5).
var smo_med_a: smo.Median5 = .{};
/// Last commanded phase voltages, the duty that went to the timer, and the bus
/// voltage, written every tick in smo_tick and published at each window.
var smo_last_cmd: smo.vec3 = .{ 0.0, 0.0, 0.0 };
var smo_last_duty: smo.vec3 = .{ 0.5, 0.5, 0.5 };
var smo_med_b: smo.Median5 = .{};
/// Standstill inductance prober, used instead of the observer's carrier when
/// `-Dprober` is on.
var prober: pulse.Prober = pulse.Prober.init(.{}); // initialised in main() by setup_timing()
var current_offset_v: [2]f32 = .{ 0.85, 0.85 };
/// The same offsets in ADC counts: the raw-count demodulator in the interrupt
/// works on counts, so it needs the centre as a count, not as a voltage.
var current_offset_counts: [2]f32 = .{ 2048.0, 2048.0 };
var isr_ticks: u32 = 0;

const telemetry = struct {
    /// Incremented by the ISR for every new frame, main loop polls it.
    var frame: u32 = 0;
    var angle_deg10: u32 = 0;
    var err_milli: i32 = 0;
    var hf_ma: u32 = 0;
    var ia_ma: i32 = 0;
    var ib_ma: i32 = 0;
    /// Peak to peak of the measured currents over one telemetry block: this is
    /// where the injected HF current shows up.
    var ia_pp: u32 = 0;
    var ib_pp: u32 = 0;
    /// Raw ADC counts of both shunts and the CCR1 value that was applied.
    /// Together with iapp these separate "the ADC is not converting" from
    /// "the bridge is not switching": if ccr moves but the raw counts stay put,
    /// the ADC side is frozen; if ccr itself is constant, the modulation is
    /// not happening at all.
    var raw_a: u32 = 0;
    var raw_b: u32 = 0;
    var ccr_a: u32 = 0;
    var ccr_b: u32 = 0;
    var ccr_c: u32 = 0;
    /// Peak to peak of CCR1 over one telemetry block. `ccr` alone is sampled at
    /// exactly the same point of the injection period every time (the block
    /// length is an exact multiple of the injection period), so a working
    /// modulation can look perfectly constant in the frame. The swing cannot.
    var ccr_pp: u32 = 0;
    /// DRV8301 nFAULT pin (PD2): 1 = high = no fault, 0 = asserted.
    var nfault: u32 = 0;
    /// Raw peak to peak of channel A in ADC counts (iapp in mA divides this by
    /// the current scale, so a big pp with a tiny dm means the counts jump
    /// without following the injection).
    var raw_pp: u32 = 0;
    /// The injected carrier in channel A, demodulated from the raw counts
    /// exactly like the boot sweep does, split into its two projections (mA).
    /// If these are large while hf (the observer's own demodulator) is small,
    /// the measured current is fine and the fault is in the observer chain,
    /// not in the ADC.
    var overruns: u32 = 0;
    /// Share of the last window the PLL spent inside its lock window, and the
    /// mean |err| over it. A stroke map needs nothing else: move the carriage by
    /// hand and read the two numbers against time.
    var lock_permille: u32 = 0;
    var map_mag_ma: u32 = 0;
    var fault_held: u32 = 0;
    var map_err_milli: i32 = 0;
    var map_seq: u32 = 0;
    var demod_c: i32 = 0;
    var demod_s: i32 = 0;
    /// ADC conversions that timed out since reset.
    var adc_misses: u32 = 0;
    /// SMO + PLL estimate (-Dsmo): rotor angle in tenths of a degree, the
    /// commanded field angle in tenths of a degree, speed in mrad/s, back-EMF in
    /// mV and whether the back-EMF was above its threshold.
    var smo_deg10: u32 = 0;
    var smo_field_deg10: i32 = 0;
    var smo_omega_mrad: i32 = 0;
    var smo_emf_mv: i32 = 0;
    var smo_valid: u32 = 0;
    /// Over the last stroke map window (0.25 s): share of ticks with valid set,
    /// in permille, the swing (max - min) of the two measured phase currents in
    /// mA, and the peak back-EMF estimate in mV.
    var smo_valid_permille: u32 = 0;
    var smo_ia_swing_ma: u32 = 0;
    var smo_ib_swing_ma: u32 = 0;
    var smo_emf_peak_mv: u32 = 0;
    /// Samples in the window where phase B moved more than 0.5 A from the
    /// sample before, and the control ticks skipped because JEOC was not set
    /// on both converters (published with the misses, for the [smo] line).
    var smo_jumps: u32 = 0;
    var skew: u32 = 0;
    /// Window means of the observer's current error and injection, in mA and mV
    /// (alpha, beta). See [smo ie] on the serial line.
    var smo_ie_a_ma: i32 = 0;
    var smo_ie_b_ma: i32 = 0;
    var smo_z_a_mv: i32 = 0;
    var smo_z_b_mv: i32 = 0;
    /// Window mean of the measured current the observer sees, alpha/beta in mA.
    var smo_im_a_ma: i32 = 0;
    var smo_im_b_ma: i32 = 0;
    /// Duty per phase in permille, commanded phase volts in mV, and the bus in mV.
    var smo_duty_mil: [3]i32 = .{ 500, 500, 500 };
    var smo_cmd_mv: [3]i32 = .{ 0, 0, 0 };
    var smo_vdc_mv: i32 = 0;
};

/// Values that the ISR keeps around between frames.
const isr_diag = struct {
    var ia: f32 = 0.0;
    var ib: f32 = 0.0;
    var raw_a: u16 = 0;
    var raw_b: u16 = 0;
    var raw_c: u16 = 0;
    var vbus: f32 = 0.0;
    var ccr_a: u16 = 0;
    var ccr_b: u16 = 0;
    var ccr_c: u16 = 0;
    var ccr_min: u16 = 0xFFFF;
    var ccr_max: u16 = 0;
    var nfault: u32 = 1;
    var adc_misses: u32 = 0;
    /// Cycles between two control interrupts, straight from the core's cycle
    /// counter. The boot banner says 20 kHz because that is what the timer was
    /// asked for; the scope says 40. Every slope here is divided by a dt taken
    /// from the nominal rate, so if the real rate differs then every inductance
    /// is wrong by that factor - and this settles it with a number.
    var period_cyc: u32 = 0;
    var last_cyc: u32 = 0;
    /// Ticks where the two shunt channels did not both have fresh data when the
    /// handler arrived. Reading one now and the other a period later mixes two
    /// instants, and on a rising current that shows up as a sum that is not the
    /// sum of anything. The lag figure alternates between zero and a full pulse
    /// on the bench, which is what a race looks like; this counts it.
    var skew: u32 = 0;
    // synchronous demodulator on the raw counts
    /// Times the handler was still running when the next period's flag arrived.
    /// A control loop that does not fit in its period loses samples, and a lost
    /// sample in HFI is a phase jump in the demodulator - which looks exactly
    /// like a motor that suddenly has no saliency.
    var overruns: u32 = 0;
    var map_n: u32 = 0;
    var map_lock: u32 = 0;
    var map_err: f32 = 0.0;
    /// Mean carrier amplitude over the map window. This is the strength of the
    /// saliency response, and it is what varies along the stroke - printing the
    /// mean instead of one sample makes it usable as a strength-against-position
    /// curve when the carriage is moved by hand.
    var map_mag: f32 = 0.0;
    var map_seq: u32 = 0;
    /// Samples taken while nFAULT was low. Non-zero means the driver is in
    /// protection and everything measured after that is meaningless.
    var fault_held: u32 = 0;
    var acc_c: f32 = 0.0;
    var acc_s: f32 = 0.0;
    var acc_n: u32 = 0;
    var raw_min: u16 = 0xFFFF;
    var raw_max: u16 = 0;
};

/// min/max of the measured currents since the last telemetry frame.
const block = struct {
    var ia_min: f32 = 0.0;
    var ia_max: f32 = 0.0;
    var ib_min: f32 = 0.0;
    var ib_max: f32 = 0.0;
    var started: bool = false;

    fn update(ia: f32, ib: f32) void {
        if (!started) {
            ia_min = ia;
            ia_max = ia;
            ib_min = ib;
            ib_max = ib;
            started = true;
            return;
        }
        ia_min = @min(ia_min, ia);
        ia_max = @max(ia_max, ia);
        ib_min = @min(ib_min, ib);
        ib_max = @max(ib_max, ib);
    }
};

/// Boot time results, printed by the banner (which repeats, so they are kept).
const info = struct {
    var calib_pre: ?[2]u16 = null;
    var calib_post: [2]u16 = .{ 0, 0 };
        var drv_sr1: u16 = 0;
    var drv_cr1: u16 = 0;
    var drv_cr2: u16 = 0;
    var drv_sr2: u16 = 0;
    var sweep: ?SweepPoint = null;
    /// VREFINT read before the gate driver is enabled - the same read after it
    /// is what tells a broken converter from a motor with no current.
    var vref_off: ?u16 = null;
    /// Set when one phase conducts in neither direction. The HFI observer is
    /// then switched off instead of driving a broken bridge with a carrier.
    var phase_missing: ?u8 = null;
    /// Set when neither sign of the saliency converges at boot: the carrier is
    /// being injected but the demodulator cannot see where the rotor is, and a
    /// spinning carrier is noise and heat with nothing to show for it.
    var observer_ok: bool = true;
    /// Saliency sign measured by the boot calibration. It has to outlive the
    /// sweep: main() builds the real observer afterwards from a fresh config,
    /// and taking the default there threw the measurement away.
    var saliency_sign: f32 = 1.0;
};

/// Derive the PWM period, the interrupt rate and the observer tuning from the
/// clock tree that actually ended up active.
fn setup_timing() void {
    const timer_hz = clocks.timer1_hz();

    // centre aligned: PWM = timer / (2 * (ARR + 1)), see isr_hz below
    var arr_f = timer_hz / (2.0 * target_isr_hz) - 1.0;
    if (arr_f < 199.0) arr_f = 199.0; // keep at least 200 counts of resolution
    if (arr_f > 4199.0) arr_f = 4199.0;
    pwm_arr = @intFromFloat(arr_f + 0.5);

    // The interrupt rate, not the PWM rate: on this board the handler runs
    // every timer / (ARR + 1), i.e. twice per PWM period at 20 kHz. Measured
    // with the DWT cycle counter: 4198 cycles at 168 MHz = 25 us, which is
    // 40 kHz. Every per-tick quantity (observer dt, vector step, telemetry
    // divider) is in these ticks, so this value must be the real one.
    isr_hz = timer_hz / @as(f32, @floatFromInt(pwm_arr + 1));
    telemetry_div = @intFromFloat(isr_hz / 20.0 + 0.5);
    if (telemetry_div == 0) telemetry_div = 1;

    observer = hfi.Observer.init(observer_config(isr_hz));
}

/// Open loop vector state: the angle it has advanced to, and how many ticks.
var vec_theta: f32 = 0.0;
var vec_ticks: u32 = 0;

/// Last crawl stop already reported, so a latched stop is printed once.
var reported_stop: u8 = 0;

pub fn main() !void {
    if (build_options.calhold >= 0) {
        prober.hold = true;
        prober.hold_axis = @intCast(build_options.calhold);
        prober.hold_volts = build_options.calv;
    }
    prober.cfg.min_volts = build_options.minv;
    prober.cfg.gap_ticks = build_options.gap;
    prober.cfg.crawl_amps = build_options.crawl;
    if (build_options.cal) {
        prober.cfg.cal = true;
        // Amplitude, so the sign of calv means nothing here: a negative calv is
        // only ever meant for the hold directions.
        const cav = @abs(build_options.calv);
        prober.cfg.cal_volts = cav;
        prober.volts_lo = .{ cav, cav, cav };
    }
    clocks.init();
    setup_timing(); // bounded: falls back to HSI instead of hanging

    // The FPU is already on (reset_handler does it before any f32 code can
    // run); keep this as a belt-and-braces repeat for the case the startup
    // code is ever replaced.
    @as(*volatile u32, @ptrFromInt(0xE000ED88)).* |= 0x00F00000;

    // --- USART first: the very first thing on the wire is a marker, so a
    // silent port means main() never got here at all -----------------------
    cm.RCC.AHB1ENR.GPIOAEN = 1;
    cm.RCC.APB1ENR.USART2EN = 1;
    cm.GPIOA.MODER.MODER2 = 0b10; // PA2 = TX
    cm.GPIOA.MODER.MODER3 = 0b10; // PA3 = RX
    cm.GPIOA.AFRL.AFRL2 = 7;
    cm.GPIOA.AFRL.AFRL3 = 7;
    uart.init(uart.USART2, clocks.apb1_hz(), 115200);
    log_line("\r\n[boot] alive: sysclk {d} MHz ({s}), apb1 {d} MHz, tim1 {d} MHz, isr {d} Hz (arr {d})\r\n", .{
        @as(u32, @intFromFloat(clocks.sysclk_hz / 1e6)),
        clocks.name(),
        @as(u32, @intFromFloat(clocks.apb1_hz() / 1e6)),
        @as(u32, @intFromFloat(clocks.timer1_hz() / 1e6)),
        @as(u32, @intFromFloat(isr_hz)),
        pwm_arr,
    });
    if (clocks.source != .hse)
        log_line("[boot] WARNING: {s} - crystal did not start or PLL did not lock\r\n", .{clocks.name()});
    if (clocks.sysclk_hz != 168e6)
        log_line("[boot] WARNING: not 168 MHz, the HFI/FOC tuning below is invalid\r\n", .{});

    cm.RCC.AHB1ENR.GPIOBEN = 1;
    cm.RCC.AHB1ENR.GPIOCEN = 1;
    cm.RCC.AHB1ENR.GPIODEN = 1;
    cm.RCC.APB1ENR.USART2EN = 1;
    cm.RCC.APB1ENR.SPI3EN = 1;
    cm.RCC.APB2ENR.TIM1EN = 1;
    cm.RCC.APB2ENR.ADC1EN = 1;
    cm.RCC.APB2ENR.ADC2EN = 1;
    cm.RCC.APB2ENR.ADC3EN = 1;
    log_line("[boot] step 1/7: clocks + uart done\r\n", .{});

    // ADC clock: the register map has no ADCPRE field, so set it raw.
    // ADCPRE = /4 -> 10.5 MHz (the ADC is specified up to 36 MHz).
    const rcc_cfgr: *volatile u32 = @ptrFromInt(0x40023808);
    rcc_cfgr.* = (rcc_cfgr.* & ~@as(u32, 0b11 << 16)) | (@as(u32, 1) << 16);

    // board specific pins kept from the original firmware: PA0 and PB2 are
    // driven high, PD2 is the DRV8301 nFAULT input
    cm.GPIOA.MODER.MODER0 = 0b01;
    cm.GPIOB.MODER.MODER2 = 0b01;
    cm.GPIOD.MODER.MODER2 = 0b00;
    cm.GPIOB.ODR.ODR2 = 1;

    // SPI3 (DRV8301) - PB12 is the enable pin, PC13 the chip select.
    //
    // The bus itself is on PB3/PB4/PB5, not on PC10/11/12. SPI3 has both
    // mappings and this board uses the first: PB4 read as a live output under
    // both a pull-up and a pull-down, which is what a pin connected to a chip's
    // push-pull driver looks like, while PC11 followed the pull both ways and was
    // connected to nothing. Every frame ever sent went out on pins the driver is
    // not attached to, which is why the answer was always zero and the status
    // registers read back empty.
    cm.GPIOB.MODER.MODER12 = 0b01;
    cm.GPIOC.MODER.MODER10 = 0b10;
    cm.GPIOC.MODER.MODER11 = 0b10;
    cm.GPIOC.MODER.MODER12 = 0b10;
    cm.GPIOC.OSPEEDR.OSPEEDR10 = 3;
    cm.GPIOC.OSPEEDR.OSPEEDR11 = 3;
    cm.GPIOC.OSPEEDR.OSPEEDR12 = 3;
    cm.GPIOC.AFRH.AFRH10 = 6;
    cm.GPIOC.AFRH.AFRH11 = 6;
    cm.GPIOC.AFRH.AFRH12 = 6;
    // PB4 and PB5 have a hard pull-up on them and never move: that is the other
    // device on this bus, not the driver. PC11 reads zero with the select high
    // and one with it low, which is a chip being selected, so the bus lives here.
    cm.GPIOB.MODER.MODER3 = 0b00;
    cm.GPIOB.MODER.MODER4 = 0b00;
    cm.GPIOB.MODER.MODER5 = 0b00;
    cm.GPIOC.MODER.MODER13 = 0b01;
    cm.GPIOC.OSPEEDR.OSPEEDR13 = 3;
    cm.GPIOC.ODR.ODR13 = 1;
    spi_init(cm.SPI3);
    log_line("[boot] step 2/7: drv8301 pins + spi3 init done\r\n", .{});

    // The analog inputs, wired the way this board's reference firmware wires
    // them. This is an ODrive v3.6 design (ODESC v4.2), and its current sensing
    // is not what the old lines here assumed: phase A has no shunt at all, PC0
    // carries phase B and PC1 carries phase C, while the bus divider sits on
    // PA6. Reading PC0 and PC1 as A and B put every axis one phase out of step
    // with the pulse that had produced it.
    cm.GPIOA.MODER.MODER6 = 0b11; // bus divider, PA6
    adc1_init();
    cm.GPIOC.MODER.MODER0 = 0b11;
    cm.GPIOC.PUPDR.PUPDR0 = 0b00;
    adc2_init();
    cm.GPIOC.MODER.MODER1 = 0b11;
    cm.GPIOC.PUPDR.PUPDR1 = 0b00;
    adc3_init();

    // PWM outputs: TIM1 CH1/CH2/CH3 on PA8/PA9/PA10, CH1N..CH3N on PB13..PB15
    cm.GPIOA.MODER.MODER8 = 0b10;
    cm.GPIOA.MODER.MODER9 = 0b10;
    cm.GPIOA.MODER.MODER10 = 0b10;
    cm.GPIOB.MODER.MODER13 = 0b10;
    cm.GPIOB.MODER.MODER14 = 0b10;
    cm.GPIOB.MODER.MODER15 = 0b10;
    cm.GPIOA.OSPEEDR.OSPEEDR8 = 3;
    cm.GPIOA.OSPEEDR.OSPEEDR9 = 3;
    cm.GPIOA.OSPEEDR.OSPEEDR10 = 3;
    cm.GPIOB.OSPEEDR.OSPEEDR13 = 3;
    cm.GPIOB.OSPEEDR.OSPEEDR14 = 3;
    cm.GPIOB.OSPEEDR.OSPEEDR15 = 3;
    cm.GPIOA.AFRH.AFRH8 = 1;
    cm.GPIOA.AFRH.AFRH9 = 1;
    cm.GPIOA.AFRH.AFRH10 = 1;
    cm.GPIOB.AFRH.AFRH13 = 1;
    cm.GPIOB.AFRH.AFRH14 = 1;
    cm.GPIOB.AFRH.AFRH15 = 1;

    cm.RCC.APB2RSTR.TIM1RST = 1;
    cm.RCC.APB2RSTR.TIM1RST = 0;
    adv_tim_init(cm.TIM1, 0, pwm_arr);
    cm.TIM1.CR1.CEN = 1; // the ADC is triggered from TIM1, so start it now
    // Free running cycle counter, for measuring the real interrupt rate.
    // TRCENA alone does not start the counter: the counter has an enable bit of
    // its own in DWT_CTRL, and without it CYCCNT stays at zero forever - which
    // is exactly what the first attempt printed.
    mem_st(dwt_ctrl, mem_ld(dwt_ctrl) | (@as(u32, 1) << 24));
    mem_st(dwt_control, mem_ld(dwt_control) | 1);
    mem_st(dwt_cyccnt, 0);
    log_line("[boot] step 3/7: tim1 + adc started, duty 50%\r\n", .{});

    // --- gate driver is still disabled: first look at the current sense -----
    log_line("[boot] step 4/7: adc offsets, driver off ...\r\n", .{});
    info.vref_off = adc_read_vrefint();
    info.calib_pre = calibrate_current_offsets();
    if (info.calib_pre) |c| {
        log_line("[boot] adc offsets (driver off): {d}/{d} counts\r\n", .{ c[0], c[1] });
    } else {
        log_line("[boot] adc offsets (driver off): NO CONVERSION!\r\n", .{});
    }

    // --- DRV8301: enable + configure (SPI3) --------------------------------
    log_line("[boot] step 5/7: drv8301 enable + spi ...\r\n", .{});
    // The enable pin also gates the SPI interface, not only the output stages,
    // so pulse it low and give the chip its t_spi_ready before talking to it.
    cm.GPIOB.ODR.ODR12 = 0;
    clocks.delay_us(40);
    cm.GPIOB.ODR.ODR12 = 1;
    clocks.delay_ms(10);

    // Now that the driver is enabled, ask the same questions again - both words of
    // every exchange, and which values the control registers will hold - because at
    // step 2 the chip was still off and could only answer with zeros.
    info.drv_sr1 = drv8301_cmd.read(0x0) orelse 0xDEAD; // status register 1
    info.drv_sr2 = drv8301_cmd.read(0x1) orelse 0xDEAD; // status register 2

    // Configuration as the reference firmware writes it: overcurrent at about
    // 150 A, latch on fault, 6x PWM, gate drive 1.7 A; and gain 40 V/V, which
    // is the setting that makes a 0.5 mOhm shunt read +/-75 A. Gain 40 is what
    // this firmware assumes in adc_to_amps, and until now nothing ever wrote it.
    // The first write is ignored often enough that the reference sends it five
    // times; do the same rather than wonder later why the gain did not take.
    // The values the board's own firmware uses, read back from a working build:
    // sr1=0 sr2=0x801 cr1=0x117A cr2=0x1808. The difference in cr1 matters: 0x117A
    // has bits 12:11 at 10, which is amplifier gain 40, while the 0x0550 written
    // here before has them at 00, which is gain 10. The write never set 40 as its
    // comment claimed, it set 10, and every current in every log has been four
    // times its real value since.
    // 0x117A is a whole frame, not a data word: rw=0 (write), address 0010 = CR1,
    // data 0x17A. The working build's CR2 frame 0x1808 carries data 0x008, which is
    // what this firmware already writes, so the registers differ in CR1 alone.
    for (0..5) |_| _ = drv8301_cmd.write(0x2, 0x17A); // control register 1
    // Only ask for gain 40 if the firmware is also scaling for 40, so the two can
    // never drift apart: the amplifier gain lives in cr2 bit 3 and nothing else in
    // this firmware reads it.
    if (build_options.cgain >= 20.0) {
        _ = drv8301_cmd.write(0x3, 0x008); // control register 2, same as the working build
    }
    clocks.delay_us(100);
    info.drv_cr1 = drv8301_cmd.read(0x2) orelse 0xDEAD;
    info.drv_cr2 = drv8301_cmd.read(0x3) orelse 0xDEAD;
    log_line("[boot] drv8301 sr1={X} sr2={X} cr1={X} cr2={X} (DEAD = spi timeout)\r\n", .{ info.drv_sr1, info.drv_sr2, info.drv_cr1, info.drv_cr2 });

    // The amplifiers only settle once the driver is on and the phases are
    // switching (they drive 50% duty, so there is no motor current), so the
    // offsets that are actually used are measured here, not above.
    log_line("[boot] step 6/7: adc offsets, driver on ...\r\n", .{});
    clocks.delay_ms(50);
    info.calib_post = calibrate_current_offsets() orelse info.calib_pre orelse .{ 0, 0 };
    log_line("[boot] adc offsets (driver on): {d}/{d} counts\r\n", .{ info.calib_post[0], info.calib_post[1] });
    check_mid_rail(info.calib_post);

    // --- current path self test: measure the HF impedance of the motor and
    // pick the injection that actually produces a visible ripple -------------
    log_line("[boot] step 6b/7: current path sweep ...\r\n", .{});
    adc_sweep();
    if (info.sweep) |p| {
        var cfg = observer_config(isr_hz);
        cfg.inject_hz = p.hz;
        // Both the observer and the sweep express the excitation as the
        // amplitude of the alpha-beta voltage vector, so this is a direct copy.
        cfg.inject_volts = p.volts;
        cfg.saliency_sign = info.saliency_sign;
        observer = hfi.Observer.init(cfg);
    }

    send_banner();

    if (build_options.smo) {
        log_line("[boot] SMO + PLL position estimate (-Dsmo): back-EMF of the carriage, no carrier and no saliency. Open loop vector {d} Hz, {d} mV amplitude (0 Hz: no drive, move the carriage by hand).\r\n", .{
            @as(u32, @intFromFloat(build_options.vector + 0.5)),
            @as(u32, @intFromFloat(build_options.vamp * 1000.0 + 0.5)),
        });
        log_line("[boot] [smo] lines: rotor angle, field angle, speed, back-EMF. valid 0 means the back-EMF is under its threshold and the angle is held.\r\n", .{});
    } else if (build_options.prober) {
        const c = prober.cfg;
        log_line("[boot] STANDSTILL PROBER: no carrier. Pulses along three phase axes, {d} ticks each, amplitudes adapted around {d}/{d} mV.\r\n", .{
            c.on_ticks,
            @as(u32, @intFromFloat(prober.voltsLo(0) * 1000.0 + 0.5)),
            @as(u32, @intFromFloat(prober.voltsHi(0) * 1000.0 + 0.5)),
        });
        log_line("[boot] The bridge's threshold is a constant, so it cancels in the difference of two slopes: this is the first method here that it does not spoil.\r\n", .{});
        log_line("[boot] Move the carriage slowly through the stroke and watch the axis column in the [ind] lines.\r\n", .{});
        log_line("[boot] 'dead' counts cycles where no axis conducted: if it climbs, the pulses are under the knee.\r\n", .{});
        log_line("[boot] 'why 3' means the three axes disagree about the inductance by more than 2x: a contact or a wire, not a rotor. Check the resistance between the three motor terminals with the power off.\r\n", .{});
        if (build_options.hold50) {
            log_line("[boot] hold50: the bridge is parked at 50 percent and nothing switches. Measure the three phase outputs to ground with a DC multimeter: they must all read the same half rail. One leg at 0 V or at the rail is the fault the diode test cannot see.\r\n", .{});
        }
    }

    if (!info.observer_ok and info.phase_missing == null and !build_options.prober) {
        // Neither sign converged at boot, but that is measured at one position
        // of the carriage and this motor's saliency is strongly position
        // dependent. Run anyway to map the stroke, and park the bridge if half a
        // minute passes without a single locked window anywhere.
        log_line("[boot] no lock at boot: running the carrier anyway to map the stroke.\r\n", .{});
        log_line("[boot] Move the carriage slowly through its whole travel and watch the [map] lines.\r\n", .{});
        log_line("[boot] If no window locks in 30 s the bridge will be parked.\r\n", .{});
    }

    if (info.phase_missing) |ph| {
        // Fail safe: a carrier into a bridge with one open phase drives two
        // windings with several amps and can estimate nothing. Hold the phases
        // at neutral and say so, rather than filling the log with a wandering
        // angle that means nothing.
        set_duty(.{ 0.5, 0.5, 0.5 });
        log_line("[boot] HFI DISABLED: phase {s} is not in the circuit. Nothing to tune until it is.\r\n", .{
            switch (ph) {
                0 => "A",
                1 => "B",
                else => "C",
            },
        });
        var quiet: u32 = 0;
        while (true) {
            quiet +%= 1;
            if (quiet == 40_000_000) {
                quiet = 0;
                log_line("[boot] still waiting: phase {s} open, bridge parked at 50%\r\n", .{
                    switch (ph) {
                        0 => "A",
                        1 => "B",
                        else => "C",
                    },
                });
            }
        }
    }

    // --- from here on the HFI observer owns the inverter -------------------
    // TIM1_CC is IRQ 27: NVIC_IPR[27] = 0xE000E400 + 27, bit 27 of ISER0
    @as(*u8, @ptrFromInt(0xE000E41B)).* = 0x20; // priority
    @as(*u32, @ptrFromInt(0xE000E100)).* |= 1 << 27; // enable
    smo_obs = smo.Observer.init(smo_config(isr_hz));
    log_line("[boot] step 7/7: irq on, {s} running\r\n", .{if (build_options.smo) "smo" else "hfi"});

    // Skipped when a hold is requested for the whole run: this block ends with
    // prober.hold = false and would silently undo it, leaving the prober pulsing
    // and the [hold] line printing the gap between pulses, which reads as zeros.
    if (build_options.crawl > 0.0) {
        log_line("[crawl] slow pass: the torque axis current is regulated against the driver's real 40 V/V gain now, so the number in the log is the current. The stop guards are a lost rotor, twice the target, and the tick budget; a run is twenty seconds at most.\r\n", .{});
    }
    if (build_options.prober and build_options.calhold < 0 and !build_options.smo) {
        // Hold a steady vector along phase A and read the current back, with the
        // interrupt running and writing the duty exactly as the pulses do. The
        // pulses on the bench produce one corrupted sample and zeros; this says
        // whether the driving itself works in this path.
        prober.hold = true;
        prober.hold_volts = 2.0;
        clocks.delay_ms(60);
        log_line("[static] holding 2000 mV along phase A, current every 40 ms:\r\n", .{});
        {
            // Which pin each converter is actually on. Before the fix both read
            // channel 0 and agreed with each other on every line.
            clocks.delay_ms(40);
            const a0 = adc_read_channel(adc1_base, 0);
            const a10 = adc_read_channel(adc1_base, 10);
            const a11 = adc_read_channel(adc1_base, 11);
            const b0 = adc_read_channel(adc2_base, 0);
            const b11 = adc_read_channel(adc2_base, 11);
            log_line("[static] channels: adc1 ch0 {d} ch10 {d} ch11 {d} | adc2 ch0 {d} ch11 {d}\r\n", .{
                a0 orelse 0, a10 orelse 0, a11 orelse 0, b0 orelse 0, b11 orelse 0,
            });
        }
        var n: u32 = 0;
        while (n < 8) : (n += 1) {
            clocks.delay_ms(40);
            const vb = isr_diag.vbus;
            const vb10: u32 = @intFromFloat(finite(vb * 10.0, 0.0) + 0.5);
            // Raw counts, the duty actually in the timer and whether the handler
            // has been parking the bridge: "0 mA" on its own cannot say whether
            // that is no current, no conversion, or a bridge that was shut down.
            log_line("[static] vbus {d}.{d} V, ia {d} mA ib {d} mA | nf {d} parked {d} ccr {d}/{d}/{d} raw {d}/{d}/{d} miss {d} isr {d} cyc skew {d}\r\n", .{
                vb10 / 10,
                vb10 % 10,
                milli(isr_diag.ia),
                milli(isr_diag.ib),
                isr_diag.nfault,
                isr_diag.fault_held,
                mem_ld(tim1_base + tim1_ccr1),
                mem_ld(tim1_base + tim1_ccr2),
                mem_ld(tim1_base + tim1_ccr3),
                isr_diag.raw_a,
                isr_diag.raw_b,
                isr_diag.raw_c,
                isr_diag.adc_misses,
                isr_diag.period_cyc,
                isr_diag.skew,
            });
        }
        // The same hold with the opposite sign. A real current flips with it; a
        // drifted offset on both shunts does not, and both channels reading the
        // same value is exactly what an offset drift looks like.
        prober.hold_volts = -2.0;
        clocks.delay_ms(60);
        log_line("[static] now holding -2000 mV along phase A:\r\n", .{});
        n = 0;
        while (n < 4) : (n += 1) {
            clocks.delay_ms(40);
            const vb = isr_diag.vbus;
            const vb10: u32 = @intFromFloat(finite(vb * 10.0, 0.0) + 0.5);
            // Raw counts, the duty actually in the timer and whether the handler
            // has been parking the bridge: "0 mA" on its own cannot say whether
            // that is no current, no conversion, or a bridge that was shut down.
            log_line("[static] vbus {d}.{d} V, ia {d} mA ib {d} mA | nf {d} parked {d} ccr {d}/{d}/{d} raw {d}/{d}/{d} miss {d} isr {d} cyc skew {d}\r\n", .{
                vb10 / 10,
                vb10 % 10,
                milli(isr_diag.ia),
                milli(isr_diag.ib),
                isr_diag.nfault,
                isr_diag.fault_held,
                mem_ld(tim1_base + tim1_ccr1),
                mem_ld(tim1_base + tim1_ccr2),
                mem_ld(tim1_base + tim1_ccr3),
                isr_diag.raw_a,
                isr_diag.raw_b,
                isr_diag.raw_c,
                isr_diag.adc_misses,
                isr_diag.period_cyc,
                isr_diag.skew,
            });
        }
        // Same 2 V, three shapes. A square with one edge per period against a
        // square with an edge every four ticks tells whether the bridge stops
        // conducting because the voltage changes, and how fast it may change.
        prober.hold_volts = 2.0;
        prober.hold_mode = 1;
        prober.hold_second = 0.0;
        clocks.delay_ms(20);
        dump_hold(prober.snapshot(), "2 V unipolar, 4 ticks on, 4 off");
        prober.hold_mode = 2;
        prober.hold_second = -2.0;
        clocks.delay_ms(20);
        dump_hold(prober.snapshot(), "2 V bipolar, 4 ticks each way");
        prober.hold_mode = 0;
        clocks.delay_ms(20);
        dump_hold(prober.snapshot(), "2 V steady");
        prober.hold = false;
        set_duty(.{ 0.5, 0.5, 0.5 });
        clocks.delay_ms(40);
        log_line("[static] done, back to pulses\r\n", .{});
    }

    // --- telemetry loop ----------------------------------------------------
    var seen: u32 = 0;
    var idle: u32 = 0;

    // HFI self test: the first few hundred frames after the interrupt is
    // enabled say whether the observer holds an angle at all, which otherwise
    // needs somebody watching a carriage that is not supposed to move.
    var st_n: u32 = 0;
    var st_first: u32 = 0;
    var st_spread: u32 = 0;
    var st_err_max: i32 = 0;
    var st_hf_sum: u64 = 0;
    // Every second window is judged: the pull in of the first one is skipped.
    const st_half: u32 = 1000;
    while (true) {
        const frame = @atomicLoad(u32, &telemetry.frame, .acquire);
        if (frame == seen) {
            idle +%= 1;
            // Nothing from the control interrupt: say so every few seconds, it
            // is the most likely bring-up failure (no IRQ, no ADC trigger...).
            // This line must never appear in a working setup.
            if (idle == 100_000_000) {
                idle = 0;
                log_line("[boot] no telemetry from the control interrupt\r\n", .{});
            }
            continue;
        }
        seen = frame;
        idle = 0;

        if (seen % banner_period == 0) send_banner();

        if (!build_options.smo) {
            const d10 = @atomicLoad(u32, &telemetry.angle_deg10, .monotonic) % 3600;
            const e = @atomicLoad(i32, &telemetry.err_milli, .monotonic);
            // The PLL needs time to pull in, so the first half of the window is
            // counted but not judged: a lock that has settled is a lock that
            // stays put afterwards.
            if (st_n == st_half) st_first = d10;
            if (st_n >= st_half) {
                // angular distance from the first sample, shortest way round
                const diff = (d10 + 3600 - st_first) % 3600;
                st_spread = @max(st_spread, @min(diff, 3600 - diff));
                st_err_max = @max(st_err_max, if (e < 0) -e else e);
            }
            st_hf_sum += @atomicLoad(u32, &telemetry.hf_ma, .monotonic);
            st_n += 1;
            if (st_n >= st_half * 2) {
                const hf_avg: u32 = @intCast(st_hf_sum / st_n);
                const at = @atomicLoad(u32, &telemetry.angle_deg10, .monotonic) % 3600;
                if (hf_avg < 5) {
                    log_line("[hfi] {d} frames: carrier only {d} mA - the injection is not reaching the shunts\r\n", .{ st_n, hf_avg });
                } else if (st_spread > 900) {
                    log_line("[hfi] {d} frames: pos wandered {d}.{d} deg in the second half, carrier {d} mA - not locked. Try a slower pll or another saliency_sign\r\n", .{ st_n, st_spread / 10, st_spread % 10, hf_avg });
                } else {
                    log_line("[hfi] {d} frames: pos holds {d}.{d} deg within {d}.{d} deg, carrier {d} mA - tracking. Move the carriage by hand: pos must follow it\r\n", .{ st_n, at / 10, at % 10, st_spread / 10, st_spread % 10, hf_avg });
                }
                log_line("[hfi] worst err {d} of 1000 (the clamp)\r\n", .{st_err_max});
                st_n = 0;
                st_spread = 0;
                st_err_max = 0;
                st_hf_sum = 0;
            }
        }

        const deg10 = @atomicLoad(u32, &telemetry.angle_deg10, .monotonic) % 3600;
        const err = @atomicLoad(i32, &telemetry.err_milli, .monotonic);
        const hf_ma = @atomicLoad(u32, &telemetry.hf_ma, .monotonic);
        const ia_ma = @atomicLoad(i32, &telemetry.ia_ma, .monotonic);
        if (build_options.vector > 0.0) {
            // Open loop: the angle is the applied field's, not a measurement, and
            // the travel is that many electrical cycles times the magnet pitch.
            const cyc: u32 = vec_ticks / @as(u32, @intFromFloat(isr_hz / build_options.vector + 0.5));
            const mm: i32 = @intFromFloat(finite(@as(f32, @floatFromInt(cyc)) * build_options.pitch, 0.0) + 0.5);
            log_line("[vec] field {d} deg, {d} cycles, travel about {d} mm, volts {d}.{d} (open loop: no feedback)\r\n", .{
                @as(i32, @intFromFloat(finite(vec_theta * 57.2958, 0.0))),
                cyc,
                mm,
                @as(i32, @intFromFloat(build_options.vamp)),
                @as(u32, @intFromFloat(@abs(build_options.vamp) * 100.0 + 0.5)) % 100,
            });
        }
        if (build_options.crawl > 0.0 and (prober.crawl_stop == 0 or prober.crawl_stop != reported_stop)) {
            // The crawl line: what it is trying to do and what actually happened.
            // stop 1 = the fit lost the rotor, 2 = the current ran away from the
            // target, 3 = the twenty second budget ran out.
            //
            // A stop latches and nothing after it changes, so printing on every
            // banner repeated one identical line down the log, which read as though
            // a new run had happened each time. Print while running, and once at the
            // moment it stops.
            reported_stop = prober.crawl_stop;
            const r2 = prober.res;
            const a_deg: u32 = @intFromFloat(finite(r2.axis * 57.2958, 0.0) + 0.5);
            log_line("[crawl] angle {d} deg, iq {d} mA of {d}, volts {d}.{d}, ramp {d}%, stop {d}, ticks {d}\r\n", .{
                a_deg,
                @as(i32, @intFromFloat(finite(prober.crawl_i * 1000.0, 0.0))),
                @as(u32, @intFromFloat(finite(build_options.crawl * 1000.0, 0.0) + 0.5)),
                @as(i32, @intFromFloat(finite(prober.crawl_v, 0.0))),
                @as(u32, @intFromFloat(@abs(finite(prober.crawl_v, 0.0)) * 10.0 + 0.5)) % 10,
                @as(u32, @intFromFloat(finite(prober.crawl_ramp * 100.0, 0.0) + 0.5)),
                prober.crawl_stop,
                prober.crawl_ticks,
            });
        }
        if (build_options.calhold >= 0) {
            // The three currents with a steady vector along one axis. A star load
            // driven along A must read about I, -I/2, -I/2. A leg whose high side
            // never turns on reads zero on its own axis instead.
            const ib_ma_ = @atomicLoad(i32, &telemetry.ib_ma, .monotonic);
            // Signed: calv is negative for the low directions, and an unsigned
            // conversion of a negative number is undefined behaviour, which on
            // this target hung the board rather than printing a wrong number.
            const set_mv: i32 = @intFromFloat(@round(finite(build_options.calv * 1000.0, 0.0)));
            // Raw counts next to the amps: a channel that reads exactly its
            // offset while current flows elsewhere is not measuring a phase at
            // all, it is measuring nothing, and no arithmetic downstream can
            // recover from that.
            log_line("[hold] axis {d} at {d} mV: currents A/B/C {d}/{d}/{d} mA, raw {d}/{d} (offset {d}/{d}), pp {d}/{d} mA, ccr {d}/{d}/{d} of {d}\r\n", .{
                build_options.calhold,
                set_mv,
                ia_ma,
                ib_ma_,
                -(ia_ma + ib_ma_),
                @atomicLoad(u32, &telemetry.raw_a, .monotonic),
                @atomicLoad(u32, &telemetry.raw_b, .monotonic),
                @as(u32, @intFromFloat(finite(current_offset_counts[0], 0.0) + 0.5)),
                @as(u32, @intFromFloat(finite(current_offset_counts[1], 0.0) + 0.5)),
                @atomicLoad(u32, &telemetry.ia_pp, .monotonic),
                @atomicLoad(u32, &telemetry.ib_pp, .monotonic),
                @atomicLoad(u32, &telemetry.ccr_a, .monotonic),
                @atomicLoad(u32, &telemetry.ccr_b, .monotonic),
                @atomicLoad(u32, &telemetry.ccr_c, .monotonic),
                pwm_arr,
            });
        }
        const ib_ma = @atomicLoad(i32, &telemetry.ib_ma, .monotonic);
        const ia_pp = @atomicLoad(u32, &telemetry.ia_pp, .monotonic);
        const ib_pp = @atomicLoad(u32, &telemetry.ib_pp, .monotonic);
        const raw_a = @atomicLoad(u32, &telemetry.raw_a, .monotonic);
        const raw_b = @atomicLoad(u32, &telemetry.raw_b, .monotonic);
        const ccr = @atomicLoad(u32, &telemetry.ccr_a, .monotonic);
        const ccr_pp = @atomicLoad(u32, &telemetry.ccr_pp, .monotonic);
        const nfault = @atomicLoad(u32, &telemetry.nfault, .monotonic);
        const misses = @atomicLoad(u32, &telemetry.adc_misses, .monotonic);
        const ov = @atomicLoad(u32, &telemetry.overruns, .monotonic);

        // Stroke map: one line per quarter second, independent of the frames.
        // Move the carriage slowly and the lock column is the answer.
        const seq = @atomicLoad(u32, &telemetry.map_seq, .monotonic);
        if (seq != map_last_seq) {
            map_last_seq = seq;
            const lp = @atomicLoad(u32, &telemetry.lock_permille, .monotonic);
            const me = @atomicLoad(i32, &telemetry.map_err_milli, .monotonic);
            const at2 = @atomicLoad(u32, &telemetry.angle_deg10, .monotonic) % 3600;
            const car = @atomicLoad(u32, &telemetry.map_mag_ma, .monotonic);
            const fh = @atomicLoad(u32, &telemetry.fault_held, .monotonic);
            if (fh > 0 and fault_reported == 0) {
                fault_reported = 1;
                log_line("[fault] nFAULT went low: the driver shut its outputs down. Bridge parked, injection stopped.\r\n", .{});
                log_line("[fault] sr1 is unreadable (SPI DEAD), so the cause is not in the log: overcurrent, overtemperature or undervoltage. Power cycle and watch nf: - if it comes back 1 the board survived.\r\n", .{});
            }
            if (build_options.prober and prober.trace_gen != trace_last_gen) {
                trace_last_gen = prober.trace_gen;
                // The shape of one pulse, in mA, one number per interrupt, next
                // to the compare register that produced it: one pulse per sub
                // cycle, then the gap. If the current starts later than tick 1
                // the timer reloads the duty a period late and the sampling
                // window has to move; if it never starts, the bridge is not
                // conducting at all.
                const tr = prober.trace;
                var k: usize = 0;
                while (k + 10 <= tr.len) : (k += 10) {
                    log_line("[pulse] ticks {d}-{d} mA: {d} {d} {d} {d} {d} {d} {d} {d} {d} {d}\r\n", .{
                        k, k + 9,
                        milli(tr[k]), milli(tr[k + 1]), milli(tr[k + 2]), milli(tr[k + 3]), milli(tr[k + 4]),
                        milli(tr[k + 5]), milli(tr[k + 6]), milli(tr[k + 7]), milli(tr[k + 8]), milli(tr[k + 9]),
                    });
                }
                const tb = prober.trace_ib;
                k = 0;
                while (k + 10 <= tb.len) : (k += 10) {
                    log_line("[pulse] ticks {d}-{d} ib: {d} {d} {d} {d} {d} {d} {d} {d} {d} {d}\r\n", .{
                        k, k + 9,
                        milli(tb[k]), milli(tb[k + 1]), milli(tb[k + 2]), milli(tb[k + 3]), milli(tb[k + 4]),
                        milli(tb[k + 5]), milli(tb[k + 6]), milli(tb[k + 7]), milli(tb[k + 8]), milli(tb[k + 9]),
                    });
                }
                const td = prober.trace_duty;
                k = 0;
                while (k + 10 <= td.len) : (k += 10) {
                    log_line("[pulse] ticks {d}-{d} ccr1: {d} {d} {d} {d} {d} {d} {d} {d} {d} {d}\r\n", .{
                        k, k + 9,
                        td[k], td[k + 1], td[k + 2], td[k + 3], td[k + 4],
                        td[k + 5], td[k + 6], td[k + 7], td[k + 8], td[k + 9],
                    });
                }
                log_line("[pulse] axis A, low amplitude: {d} ticks of pulse, then the gap. The first block is the sum (phase A), the second is phase B alone, then the compare register.\r\n", .{prober.cfg.on_ticks});
                log_line("[pulse] the winding is symmetric, so on an A pulse phase B must be half the sum and of the opposite sign. If it is not, the two shunts are not being sampled at the same instant and the sum is an error, not a current.\r\n", .{});
            }
            if (build_options.smo) {
                const sd = @atomicLoad(u32, &telemetry.smo_deg10, .monotonic);
                const sf = @atomicLoad(i32, &telemetry.smo_field_deg10, .monotonic);
                const sw = @atomicLoad(i32, &telemetry.smo_omega_mrad, .monotonic);
                const se = @atomicLoad(i32, &telemetry.smo_emf_mv, .monotonic);
                const sv = @atomicLoad(u32, &telemetry.smo_valid, .monotonic);
                // Rotor angle in tenths of a degree, the field in whole degrees,
                // speed in rad/s (from mrad/s), back-EMF in mV. The rotor angle is
                // in the frame of the applied voltages: what matters is how it
                // moves, since its offset against the track is fixed.
                // isr is the measured control period in core cycles: 4198 at
                // 168 MHz is 40 kHz, the rate the observer's dt is built on.
                // The last four fields cover the previous 0.25 s: how often the
                // observer was valid, the swing of the two measured currents, and
                // the peak back-EMF. They show what the snapshot above cannot.
                const sp = @atomicLoad(u32, &telemetry.smo_valid_permille, .monotonic);
                const sia = @atomicLoad(u32, &telemetry.smo_ia_swing_ma, .monotonic);
                const sib = @atomicLoad(u32, &telemetry.smo_ib_swing_ma, .monotonic);
                const sep = @atomicLoad(u32, &telemetry.smo_emf_peak_mv, .monotonic);
                const sjump = @atomicLoad(u32, &telemetry.smo_jumps, .monotonic);
                const sskew = @atomicLoad(u32, &telemetry.skew, .monotonic);
                const smiss = @atomicLoad(u32, &telemetry.adc_misses, .monotonic);
                const sovr = @atomicLoad(u32, &telemetry.overruns, .monotonic);
                log_line("[smo] rotor {d}.{d} deg, field {d} deg, speed {d} rad/s, emf {d} mV, valid {d}, isr {d} cyc | last 0.25 s: valid {d}.{d}%, ia swing {d} mA, ib swing {d} mA, emf peak {d} mV, ib jumps {d} | miss {d} skew {d} ovr {d}\r\n", .{
                    sd / 10,
                    sd % 10,
                    @divTrunc(sf, 10),
                    @divTrunc(sw, 1000),
                    se,
                    sv,
                    isr_diag.period_cyc,
                    sp / 10,
                    sp % 10,
                    sia,
                    sib,
                    sep,
                    sjump,
                    smiss,
                    sskew,
                    sovr,
                });
                // Window means, same 0.25 s: ie is observer minus measured current.
                // If ie stays far from zero, the model is not following the bench.
                // z is the injection; its mean is the back-EMF part that is not R*ie.
                log_line("[smo ie] window mean: ie alpha {d} mA beta {d} mA, z alpha {d} mV beta {d} mV, measured alpha {d} mA beta {d} mA\r\n", .{
                    @atomicLoad(i32, &telemetry.smo_ie_a_ma, .monotonic),
                    @atomicLoad(i32, &telemetry.smo_ie_b_ma, .monotonic),
                    @atomicLoad(i32, &telemetry.smo_z_a_mv, .monotonic),
                    @atomicLoad(i32, &telemetry.smo_z_b_mv, .monotonic),
                    @atomicLoad(i32, &telemetry.smo_im_a_ma, .monotonic),
                    @atomicLoad(i32, &telemetry.smo_im_b_ma, .monotonic),
                });
                log_line("[smo pwm] duty a/b/c {d}/{d}/{d} permille, command a/b/c {d}/{d}/{d} mV, bus {d} mV\r\n", .{
                    telemetry.smo_duty_mil[0],
                    telemetry.smo_duty_mil[1],
                    telemetry.smo_duty_mil[2],
                    telemetry.smo_cmd_mv[0],
                    telemetry.smo_cmd_mv[1],
                    telemetry.smo_cmd_mv[2],
                    telemetry.smo_vdc_mv,
                });
            } else if (build_options.prober and prober.res.cycles == 0) {
                if (parked_note == 0) {
                    parked_note = 1;
                    log_line("[ind] the prober has not completed a single cycle. This build parks the bridge, so the numbers that used to appear here were the default zeros and meant nothing. Flash the plain build to measure.\r\n", .{});
                }
            } else if (build_options.prober) {
                // Read as a whole structure: the handler rewrites it once per
                // measurement cycle (about 185 Hz here, 4 Hz of printing), so a
                // torn value would be a mixed but valid set of numbers.
                const r = prober.res;
                var l_uh: [3]u32 = .{ 0, 0, 0 };
                for (0..3) |k| {
                    const l = if (r.inv[k] > 0.0) 1.0 / r.inv[k] else 0.0;
                    l_uh[k] = @intFromFloat(finite(l * 1e6, 0.0) + 0.5);
                }
                const sal = finite(r.saliency, 0.0);
                const sal10: u32 = @intFromFloat(sal * 10.0 + 0.5);
                log_line("[ind] L A/B/C {d}/{d}/{d} uH (A from B: {d}), lag {d} mA, sal {d}.{d}%, axis {d}.{d} deg, pulses {d}/{d}/{d} mV, peak A/B/C {d}/{d}/{d}, any {d} mA, why {d}/{d}/{d}, db {d}/{d}/{d}, at {d}/{d}/{d}, dead {d}/{d}\r\n", .{
                    l_uh[0],
                    l_uh[1],
                    l_uh[2],
                    if (prober.inv_a_b > 0.0) @as(u32, @intFromFloat(finite(1e6 / prober.inv_a_b, 0.0) + 0.5)) else 0,
                    @as(u32, @intFromFloat(finite(prober.lag * 1000.0, 0.0) + 0.5)),
                    sal10 / 10,
                    sal10 % 10,
                    at2 / 10,
                    at2 % 10,
                    @as(u32, @intFromFloat(finite(r.volts_lo[0] * 1000.0, 0.0) + 0.5)),
                    @as(u32, @intFromFloat(finite(r.volts_lo[1] * 1000.0, 0.0) + 0.5)),
                    @as(u32, @intFromFloat(finite(r.volts_lo[2] * 1000.0, 0.0) + 0.5)),
                    @as(u32, @intFromFloat(finite(r.peak_axis[0] * 1000.0, 0.0) + 0.5)),
                    @as(u32, @intFromFloat(finite(r.peak_axis[1] * 1000.0, 0.0) + 0.5)),
                    @as(u32, @intFromFloat(finite(r.peak_axis[2] * 1000.0, 0.0) + 0.5)),
                    @as(u32, @intFromFloat(finite(r.peak_any * 1000.0, 0.0) + 0.5)),
                    r.why[0],
                    r.why[1],
                    r.why[2],
                    @as(i32, @intFromFloat(finite(r.db[0], 0.0))),
                    @as(i32, @intFromFloat(finite(r.db[1], 0.0))),
                    @as(i32, @intFromFloat(finite(r.db[2], 0.0))),
                    r.at[0][0],
                    r.at[1][0],
                    r.at[2][0],
                    r.dead,
                    r.cycles,
                });
                if (build_options.cal) {
                    // One line per axis: inductance in microhenry for chord
                    // lengths 1 to cal_spans-1 ticks, left to right. A column
                    // that disagrees with its neighbours is that many ticks of
                    // measurement, not that many microhenries of winding.
                    for (0..3) |k| {
                        const axis_name: []const u8 = switch (k) {
                            0 => "A",
                            1 => "B",
                            else => "C",
                        };
                        log_line("[cal] {s} " ++
                            "{d} {d} {d} {d} {d} {d} {d} {d} {d} {d} {d} uH by span 1..11, {d} mV\r\n", .{
                            axis_name,
                            cal_uh(r, k, 1),  cal_uh(r, k, 2),  cal_uh(r, k, 3),
                            cal_uh(r, k, 4),  cal_uh(r, k, 5),  cal_uh(r, k, 6),
                            cal_uh(r, k, 7),  cal_uh(r, k, 8),  cal_uh(r, k, 9),
                            cal_uh(r, k, 10), cal_uh(r, k, 11),
                            @as(u32, @intFromFloat(finite(r.volts_lo[k] * 1000.0, 0.0) + 0.5)),
                        });
                    }
                }
                if (r.cycles > 20 and (r.cycles % 200) < 2 and r.spread > 1.6) {
                    const s10: u32 = @intFromFloat(finite(r.spread * 10.0, 10.0) + 0.5);
                    log_line("[ind] the three phases need {d}.{d}x different drive: their thresholds are not equal, so the angle is coarse until that is fixed by hand.\r\n", .{ s10 / 10, s10 % 10 });
                } else if (r.cycles > 20 and (r.cycles % 200) < 2 and !r.ok[0] and !r.ok[1] and !r.ok[2]) {
                    log_line("[ind] no axis conducted at {d} mV: the threshold is above that\r\n", .{@as(u32, @intFromFloat(prober.voltsHi(0) * 1000.0 + 0.5))});
                } else if (r.cycles > 20 and (r.cycles % 200) < 2 and (!r.ok[0] or !r.ok[1] or !r.ok[2])) {
                    log_line("[ind] one axis does not conduct while the others do: that phase has a higher threshold than the rest, and it is not the pulses, it is the connection.\r\n", .{});
                }
            } else {
                log_line("[map] locked {d}.{d}% of 250 ms, mean err {d}, pos {d}.{d}, strength {d} mA\r\n", .{
                    lp / 10, lp % 10, me, at2 / 10, at2 % 10, car,
                });
            }
            if (!build_options.prober and !build_options.smo) {
                if (lp >= 100) {
                    no_lock_windows = 0;
                } else {
                    no_lock_windows += 1;
                    if (no_lock_windows > 120) {
                        set_duty(.{ 0.5, 0.5, 0.5 });
                        log_line("[boot] HFI DISABLED: 30 s of carrier without a single locked window. Bridge parked at 50%.\r\n", .{});
                        var quiet: u32 = 0;
                        while (true) {
                            quiet +%= 1;
                            if (quiet == 40_000_000) {
                                quiet = 0;
                                log_line("[boot] still waiting: no lock anywhere on the stroke, bridge parked at 50%\r\n", .{});
                            }
                        }
                    }
                }
            }
        }

        const rpp = @atomicLoad(u32, &telemetry.raw_pp, .monotonic);
        const dmc = @atomicLoad(i32, &telemetry.demod_c, .monotonic);
        const dms = @atomicLoad(i32, &telemetry.demod_s, .monotonic);

        if (build_options.angle_only) {
            // The angle and nothing else, sent straight to the port: the
            // electrical angle with -Dsmo, the inductance axis without it.
            const a = if (build_options.smo) @atomicLoad(u32, &telemetry.smo_deg10, .monotonic) else deg10;
            uart.blast(uart.USART2, std.fmt.bufPrint(&angle_buf, "pos: {d}.{d}\r\n", .{ a / 10, a % 10 }) catch "", uart_baud);
        } else if (!build_options.smo) log_line("pos: {d}.{d} err: {d} hf: {d} dmc: {d} dms: {d} rpp: {d} ia: {d} iapp: {d} ib: {d} ibpp: {d} ra: {d} rb: {d} ccr: {d} cpp: {d} nf: {d} miss: {d} ov: {d}\r\n", .{
            deg10 / 10, deg10 % 10, err, hf_ma, dmc, dms, rpp, ia_ma, ia_pp, ib_ma, ib_pp, raw_a, raw_b, ccr, ccr_pp, nfault, misses, ov,
        });
    }
}

// ---------------------------------------------------------------------------
// Control interrupt: one call per PWM period (~20 kHz)
// ---------------------------------------------------------------------------

pub fn tim1cc_handler() void {
    if (cm.TIM1.SR.CC4IF != 1) return;
    cm.TIM1.SR.CC4IF = 0;
    {
        const now = mem_ld(dwt_cyccnt);
        if (isr_diag.last_cyc != 0) isr_diag.period_cyc = now -% isr_diag.last_cyc;
        isr_diag.last_cyc = now;
    }

    isr_ticks +%= 1;
    isr_diag.nfault = if (mem_ld(gpiod_idr) & gpiod_nfault != 0) 1 else 0;

    // nFAULT low means the driver has shut its outputs down: overcurrent,
    // overtemperature, undervoltage. Driving a carrier into it keeps the fault
    // latched, heats whatever is left and, with the amplifiers railed (a faulted
    // DRV pulls its shunt amplifier outputs to the rails, seen as raw 511 where
    // 2048 is zero current), it feeds the observer nonsense as if it were a
    // measurement. Park the bridge and stop pretending to estimate.
    if (isr_diag.nfault == 0) {
        set_duty(.{ 0.5, 0.5, 0.5 });
        isr_diag.fault_held +%= 1;
        if (isr_ticks % telemetry_div == 0) publish_telemetry();
        return;
    }

    // Never block in here: a dead ADC (wrong trigger, clock, ...) must not
    // freeze the firmware, otherwise nothing at all reaches the UART.
    const raw_a = adc_read_fast(adc1_base) orelse {
        isr_diag.adc_misses +%= 1;
        if (isr_ticks % telemetry_div == 0) publish_telemetry();
        return;
    };
    // Both shunts must have converted from the same trigger before either is
    // read. If one is not ready, the two results would come from different
    // periods and their sum would be a fiction - skip the tick and say so.
    if ((mem_ld(adc2_base + adc_sr) & adc_jeoc) == 0 or
        (mem_ld(adc3_base + adc_sr) & adc_jeoc) == 0)
    {
        isr_diag.skew +%= 1;
        if (isr_ticks % telemetry_div == 0) publish_telemetry();
        return;
    }
    const raw_b = adc_read_fast(adc2_base) orelse {
        isr_diag.adc_misses +%= 1;
        if (isr_ticks % telemetry_div == 0) publish_telemetry();
        return;
    };
    const raw_c = adc_read_fast(adc3_base) orelse {
        isr_diag.adc_misses +%= 1;
        if (isr_ticks % telemetry_div == 0) publish_telemetry();
        return;
    };

    // ADC1 is the bus divider, ADC2 is phase B, ADC3 is phase C. Phase A has no
    // shunt on this board, so it is the negative sum of the other two - which is
    // also what keeps the three axis currents the prober uses consistent with
    // the pulse it applies.
    isr_diag.raw_a = raw_a;
    isr_diag.raw_b = raw_b;
    isr_diag.raw_c = raw_c;
    const ib = adc_to_amps(raw_b, current_offset_v[0]);
    const ic_ = adc_to_amps(raw_c, current_offset_v[1]);
    const ia = -(ib + ic_);
    isr_diag.ia = ia;
    isr_diag.ib = ib;
    const vbus = @as(f32, @floatFromInt(raw_a)) * (adc_vref / adc_full_scale) * vbus_divider;
    isr_diag.vbus = vbus;
    // Only trust a bus reading inside the range this board works in; a divider
    // that is not populated, or not yet at speed, would otherwise scale every
    // voltage the modulation asks for.
    if (vbus > 6.0 and vbus < 30.0) vdc_live = vbus;
    block.update(ia, ib);

    if (build_options.smo) {
        smo_tick(ia, ib);
        return;
    }

    if (build_options.prober) {
        if (build_options.holdneg) {
            // Leg A low, legs B and C high, held. The positive version of this
            // carries 4.7 A on the bench and the negative one carries exactly
            // nothing, with the bridge switching correctly: the reverse direction
            // is dead. Watch a phase output here - a leg that never reaches the
            // rail is a high side that never turns on, which on this driver means
            // its bootstrap never charged.
            set_duty(hfi.svpwm(pulse.axisVolts(0, -2.0), vdc_live));
            if (isr_ticks % telemetry_div == 0) publish_telemetry();
            if (cm.TIM1.SR.CC4IF == 1) isr_diag.overruns +%= 1;
            return;
        }
        if (build_options.hold50) {
            // Nothing switching, all three legs at half the bus. Measure the
            // three phase outputs to ground: equal means the legs are equal,
            // and a leg at 0 V or at the rail is the fault.
            set_duty(.{ 0.5, 0.5, 0.5 });
            if (isr_ticks % telemetry_div == 0) publish_telemetry();
            if (cm.TIM1.SR.CC4IF == 1) isr_diag.overruns +%= 1;
            return;
        }
        if (build_options.vector > 0.0) {
            // Open loop: advance the vector at a fixed electrical rate and let the
            // carriage follow. Nothing measures where it is - the angle here is
            // the angle of the applied field, and travel is that many cycles times
            // the magnet pitch. It is the one way to move a coreless motor without
            // any sensor, and it slips when the load exceeds the current.
            vec_theta += 2.0 * std.math.pi * build_options.vector / isr_hz;
            if (vec_theta > std.math.pi) vec_theta -= 2.0 * std.math.pi;
            if (vec_theta < -std.math.pi) vec_theta += 2.0 * std.math.pi;
            vec_ticks +%= 1;
            const v_abc = pulse.angleVolts(vec_theta, build_options.vamp);
            set_duty(hfi.svpwm(v_abc, vdc_live));
            if (isr_ticks % telemetry_div == 0) publish_telemetry();
            if (cm.TIM1.SR.CC4IF == 1) isr_diag.overruns +%= 1;
            return;
        }
        // Pulses along three phase axes at two amplitudes. Each returns the
        // voltage for the next tick; the current is measured here, so the pulse
        // exactly covers the ticks it was scheduled for.
        const v_abc = prober.step(ia, ib);
        set_duty(hfi.svpwm(v_abc, vdc_live));
        // What the timer was actually left holding, so the trace can separate
        // "the bridge was never driven" from "it was driven and did not conduct".
        prober.note_duty(@truncate(@atomicLoad(u32, @as(*const volatile u32, @ptrFromInt(tim1_base + tim1_ccr1)), .monotonic)));
        if (isr_ticks % telemetry_div == 0) {
            publish_telemetry();
            const ax = finite(prober.res.axis * (180.0 / std.math.pi), 0.0);
            @atomicStore(u32, &telemetry.angle_deg10, @intFromFloat(ax * 10.0 + 0.5), .monotonic);
        }
        if (isr_ticks % (5 * telemetry_div) == 0) {
            isr_diag.map_seq +%= 1;
            @atomicStore(u32, &telemetry.map_seq, isr_diag.map_seq, .monotonic);
        }
        if (cm.TIM1.SR.CC4IF == 1) isr_diag.overruns +%= 1;
        return;
    }

    // HFI observer: infer the rotor position, return the voltages to apply
    const v_abc = observer.step(ia, ib);
    set_duty(hfi.svpwm(v_abc, vdc_live));

    // Independent check of the same data the observer just used: demodulate the
    // raw ADC counts against the phase that produced this PWM period. Same
    // maths as the boot sweep, so the two amplitudes are directly comparable.
    const sc = hfi.sinCos(observer.inj_phase);
    const x = @as(f32, @floatFromInt(raw_b)) - current_offset_counts[0];
    isr_diag.acc_c += x * sc.c;
    isr_diag.acc_s += x * sc.s;
    isr_diag.acc_n += 1;
    isr_diag.raw_min = @min(isr_diag.raw_min, raw_b);
    isr_diag.raw_max = @max(isr_diag.raw_max, raw_b);

    isr_diag.map_n += 1;
    const abs_err = @abs(observer.err);
    isr_diag.map_err += abs_err;
    isr_diag.map_mag += observer.mag;
    if (abs_err <= 0.2) isr_diag.map_lock += 1;
    if (isr_diag.map_n >= map_window) {
        const n: u32 = isr_diag.map_n;
        @atomicStore(u32, &telemetry.lock_permille, isr_diag.map_lock * 1000 / n, .monotonic);
        @atomicStore(i32, &telemetry.map_err_milli, @intFromFloat(isr_diag.map_err / @as(f32, @floatFromInt(n)) * 1000.0), .monotonic);
        @atomicStore(u32, &telemetry.map_mag_ma, @intFromFloat(@max(isr_diag.map_mag, 0.0) / @as(f32, @floatFromInt(n)) * 1000.0 + 0.5), .monotonic);
        isr_diag.map_seq +%= 1;
        @atomicStore(u32, &telemetry.map_seq, isr_diag.map_seq, .monotonic);
        isr_diag.map_n = 0;
        isr_diag.map_lock = 0;
        isr_diag.map_err = 0.0;
        isr_diag.map_mag = 0.0;
    }

    if (cm.TIM1.SR.CC4IF == 1) isr_diag.overruns +%= 1;

    if (isr_ticks % telemetry_div == 0) publish_telemetry();
}

/// SMO + PLL position estimate (smo.zig), one call per control period. The
/// voltage is the open loop vector of -Dvector when one is asked for, and zero
/// otherwise: with zero voltage the observer only sees the back-EMF of a
/// carriage moved by hand, which is the first thing to check on the bench.
fn smo_tick(ia: f32, ib: f32) void {
    var v_abc = hfi.vec3{ 0.0, 0.0, 0.0 };
    if (build_options.vector > 0.0) {
        vec_theta += 2.0 * std.math.pi * build_options.vector / isr_hz;
        if (vec_theta > std.math.pi) vec_theta -= 2.0 * std.math.pi;
        if (vec_theta < -std.math.pi) vec_theta += 2.0 * std.math.pi;
        vec_ticks +%= 1;
        // Same phase mapping as pulse.angleVolts, with the fast sin/cos: the
        // builtins are soft-float double inside on this core.
        const sc = hfi.sinCos(vec_theta);
        v_abc = hfi.inv_clarke(.{ sc.c * build_options.vamp, sc.s * build_options.vamp });
    }
    const duty = hfi.svpwm(v_abc, vdc_live);
    set_duty(duty);
    smo_last_cmd = v_abc;
    smo_last_duty = duty;
    // The observer is given what the bridge applies after its dead zone, not
    // what was asked for, and the three currents with their sum taken from the
    // two that are measured.
    const ia_f = smo_med_a.push(ia);
    const ib_f = smo_med_b.push(ib);
    const i_meas = smo.alphaBeta(.{ ia_f, ib_f, -(ia_f + ib_f) });
    smo_obs.step(
        i_meas,
        smo.appliedVolts(duty, vdc_live, build_options.smo_knee),
    );
    smo_win.i_sum[0] += i_meas[0];
    smo_win.i_sum[1] += i_meas[1];
    // The window statistics use the raw samples: that is where the glitches show.
    smo_win.n += 1;
    smo_win.valid += @intFromBool(smo_obs.valid);
    smo_win.ie_sum[0] += smo_obs.ie[0];
    smo_win.ie_sum[1] += smo_obs.ie[1];
    smo_win.z_sum[0] += smo_obs.z[0];
    smo_win.z_sum[1] += smo_obs.z[1];
    smo_win.ia_min = @min(smo_win.ia_min, ia);
    smo_win.ia_max = @max(smo_win.ia_max, ia);
    smo_win.ib_min = @min(smo_win.ib_min, ib);
    smo_win.ib_max = @max(smo_win.ib_max, ib);
    smo_win.emf_max = @max(smo_win.emf_max, finite(smo_obs.emf, 0.0));
    if (@abs(ib - smo_win.prev_ib) > 0.5) smo_win.jumps += 1;
    smo_win.prev_ib = ib;

    if (isr_ticks % telemetry_div == 0) {
        const deg = finite(smo_obs.angleDeg(), 0.0);
        @atomicStore(u32, &telemetry.smo_deg10, @intFromFloat(deg * 10.0 + 0.5), .monotonic);
        const field = finite(vec_theta * (180.0 / std.math.pi), 0.0);
        @atomicStore(i32, &telemetry.smo_field_deg10, milli(field * 0.01), .monotonic);
        @atomicStore(i32, &telemetry.smo_omega_mrad, milli(finite(smo_obs.omega, 0.0)), .monotonic);
        @atomicStore(i32, &telemetry.smo_emf_mv, milli(finite(smo_obs.emf, 0.0)), .monotonic);
        @atomicStore(u32, &telemetry.smo_valid, @intFromBool(smo_obs.valid), .monotonic);
        publish_telemetry();
    }
    if (isr_ticks % (5 * telemetry_div) == 0) {
        const n = @max(smo_win.n, 1);
        @atomicStore(u32, &telemetry.smo_valid_permille, smo_win.valid * 1000 / n, .monotonic);
        @atomicStore(u32, &telemetry.smo_ia_swing_ma, @intFromFloat((smo_win.ia_max - smo_win.ia_min) * 1000.0 + 0.5), .monotonic);
        @atomicStore(u32, &telemetry.smo_ib_swing_ma, @intFromFloat((smo_win.ib_max - smo_win.ib_min) * 1000.0 + 0.5), .monotonic);
        @atomicStore(u32, &telemetry.smo_emf_peak_mv, @intFromFloat(smo_win.emf_max * 1000.0 + 0.5), .monotonic);
        @atomicStore(u32, &telemetry.smo_jumps, smo_win.jumps, .monotonic);
        const nf: f32 = @floatFromInt(n);
        @atomicStore(i32, &telemetry.smo_ie_a_ma, @intFromFloat(@round(smo_win.ie_sum[0] / nf * 1000.0)), .monotonic);
        @atomicStore(i32, &telemetry.smo_ie_b_ma, @intFromFloat(@round(smo_win.ie_sum[1] / nf * 1000.0)), .monotonic);
        @atomicStore(i32, &telemetry.smo_z_a_mv, @intFromFloat(@round(smo_win.z_sum[0] / nf * 1000.0)), .monotonic);
        @atomicStore(i32, &telemetry.smo_z_b_mv, @intFromFloat(@round(smo_win.z_sum[1] / nf * 1000.0)), .monotonic);
        @atomicStore(i32, &telemetry.smo_im_a_ma, @intFromFloat(@round(smo_win.i_sum[0] / nf * 1000.0)), .monotonic);
        @atomicStore(i32, &telemetry.smo_im_b_ma, @intFromFloat(@round(smo_win.i_sum[1] / nf * 1000.0)), .monotonic);
        // Snapshot of the last tick: the command and the duty it became.
        inline for (0..3) |k| {
            telemetry.smo_duty_mil[k] = @intFromFloat(@round(smo_last_duty[k] * 1000.0));
            telemetry.smo_cmd_mv[k] = @intFromFloat(@round(smo_last_cmd[k] * 1000.0));
        }
        telemetry.smo_vdc_mv = @intFromFloat(@round(vdc_live * 1000.0));
        @atomicStore(u32, &telemetry.skew, isr_diag.skew, .monotonic);
        smo_win = .{};
        isr_diag.map_seq +%= 1;
        @atomicStore(u32, &telemetry.map_seq, isr_diag.map_seq, .monotonic);
    }
    if (cm.TIM1.SR.CC4IF == 1) isr_diag.overruns +%= 1;
}

fn publish_telemetry() void {
    // @round is a soft-float call on a Cortex-M4F, x + 0.5 is enough here
    const deg = finite(observer.angleDeg(), 0.0);
    const deg10: u32 = @intFromFloat(deg * 10.0 + 0.5);
    @atomicStore(u32, &telemetry.angle_deg10, deg10, .monotonic);
    @atomicStore(i32, &telemetry.err_milli, @intFromFloat(finite(observer.err, 0.0) * 1000.0), .monotonic);
    @atomicStore(u32, &telemetry.hf_ma, @intFromFloat(finite(observer.mag, 0.0) * 1000.0 + 0.5), .monotonic);
    @atomicStore(i32, &telemetry.ia_ma, milli(isr_diag.ia), .monotonic);
    @atomicStore(i32, &telemetry.ib_ma, milli(isr_diag.ib), .monotonic);
    @atomicStore(u32, &telemetry.ia_pp, milli_pp(block.ia_min, block.ia_max), .monotonic);
    @atomicStore(u32, &telemetry.ib_pp, milli_pp(block.ib_min, block.ib_max), .monotonic);
    @atomicStore(u32, &telemetry.raw_a, isr_diag.raw_a, .monotonic);
    @atomicStore(u32, &telemetry.raw_b, isr_diag.raw_b, .monotonic);
    @atomicStore(u32, &telemetry.ccr_a, isr_diag.ccr_a, .monotonic);
    @atomicStore(u32, &telemetry.ccr_b, isr_diag.ccr_b, .monotonic);
    @atomicStore(u32, &telemetry.ccr_c, isr_diag.ccr_c, .monotonic);
    const ccr_pp = if (isr_diag.ccr_max > isr_diag.ccr_min)
        isr_diag.ccr_max - isr_diag.ccr_min
    else
        0;
    @atomicStore(u32, &telemetry.ccr_pp, ccr_pp, .monotonic);
    @atomicStore(u32, &telemetry.nfault, isr_diag.nfault, .monotonic);
    @atomicStore(u32, &telemetry.raw_pp, isr_diag.raw_max -| isr_diag.raw_min, .monotonic);
    if (isr_diag.acc_n >= 32) {
        const k = 2.0 / @as(f32, @floatFromInt(isr_diag.acc_n));
        @atomicStore(u32, &telemetry.overruns, isr_diag.overruns, .monotonic);
        @atomicStore(u32, &telemetry.fault_held, isr_diag.fault_held, .monotonic);
        @atomicStore(i32, &telemetry.demod_c, milli(count_to_amps(k * isr_diag.acc_c)), .monotonic);
        @atomicStore(i32, &telemetry.demod_s, milli(count_to_amps(k * isr_diag.acc_s)), .monotonic);
    } else {
        @atomicStore(i32, &telemetry.demod_c, 0, .monotonic);
        @atomicStore(i32, &telemetry.demod_s, 0, .monotonic);
    }
    isr_diag.acc_c = 0.0;
    isr_diag.acc_s = 0.0;
    isr_diag.acc_n = 0;
    isr_diag.raw_min = 0xFFFF;
    isr_diag.raw_max = 0;
    @atomicStore(u32, &telemetry.adc_misses, isr_diag.adc_misses, .monotonic);
    isr_diag.ccr_min = 0xFFFF;
    isr_diag.ccr_max = 0;
    block.started = false;
    _ = @atomicRmw(u32, &telemetry.frame, .Add, 1, .release);
}

/// Uninitialised RAM / a divergent observer must never turn into an integer
/// conversion of NaN or infinity (that is UB in a ReleaseFast build).
fn finite(x: f32, fallback: f32) f32 {
    return if (std.math.isFinite(x)) x else fallback;
}

/// Microhenry for one axis at one chord length in ticks, 0 when that span had
/// no usable pair of slopes.
fn cal_uh(r: pulse.Result, axis: usize, span: usize) u32 {
    const l = finite(r.cal_l[axis][span], 0.0);
    return @intFromFloat(@max(l * 1e6, 0.0) + 0.5);
}

fn milli(x: f32) i32 {
    const scaled = finite(x, 0.0) * 1000.0;
    return @intFromFloat(if (scaled >= 0.0) scaled + 0.5 else scaled - 0.5);
}

fn milli_pp(lo: f32, hi: f32) u32 {
    const pp = (finite(hi, 0.0) - finite(lo, 0.0)) * 1000.0;
    return if (pp <= 0.0) 0 else @intFromFloat(pp + 0.5);
}

fn dump_hold(tr: [40]f32, label: []const u8) void {
    // isr_ticks tells whether the interrupt ran at all in that window: forty
    // zeros with a ticking counter is a real zero current, forty zeros with a
    // frozen counter is an interrupt that never completed a pass.
    log_line("[static] {s} (isr {d}, adc miss {d}):\r\n", .{ label, isr_ticks, isr_diag.adc_misses });
    var k: usize = 0;
    while (k + 10 <= tr.len) : (k += 10) {
        log_line("[static]   {d} {d} {d} {d} {d} {d} {d} {d} {d} {d}\r\n", .{
            milli(tr[k]),     milli(tr[k + 1]), milli(tr[k + 2]), milli(tr[k + 3]), milli(tr[k + 4]),
            milli(tr[k + 5]), milli(tr[k + 6]), milli(tr[k + 7]), milli(tr[k + 8]), milli(tr[k + 9]),
        });
    }
}

fn adc_to_amps(count: u16, offset_v: f32) f32 {
    const volts = adc_vref * @as(f32, @floatFromInt(count)) / adc_full_scale;
    return (volts - offset_v) / (current_gain * shunt_ohm);
}

/// TIM1 compare registers, written through volatile pointers.
const tim1_base: usize = 0x40010000;
const tim1_cr1: usize = 0x00;
const tim1_ccer: usize = 0x20;
const tim1_cnt: usize = 0x24;
const tim1_ccr1: usize = 0x34;
const tim1_ccr2: usize = 0x38;
const tim1_ccr3: usize = 0x3C;
const tim1_bdtr: usize = 0x44;
/// CC1E|CC1NE|CC2E|CC2NE|CC3E|CC3NE: both transistors of all three half
/// bridges are driven by the timer (the DRV8301 does not complement for us).
const tim1_ccer_both: u32 = 0b0101_0101_0101; // 0x555

/// GPIOD input data register (nFAULT of the DRV8301 is PD2, open drain,
/// active low).
const gpiod_idr: usize = 0x40020C10;
/// GPIOB output data register: bit 12 is the DRV8301 EN_GATE line.
const gpiob_odr: usize = 0x40020414;
const gpiob_engate: u32 = 1 << 12;
const gpiod_nfault: u32 = 1 << 2;

/// ADC registers that tell whether the injected sequence is set up at all.
const adc_cr2: usize = 0x08;
const tim1_sr: usize = 0x10; // NOT 0x04: that is CR2, where MMS = 111 holds bit 4 high
const tim1_cc4if: u32 = 1 << 4;
const dwt_ctrl: usize = 0xE000EDFC;
const dwt_cyccnt: usize = 0xE0001004;
const dwt_control: usize = 0xE0001000;
const adc_jsqr: usize = 0x38;
const adc_smpr1: usize = 0x0C;
/// ADC common control register (shared by ADC1/2/3), for the internal reference.
const adc_ccr: usize = 0x40012304;
const adc_ccr_tsvrefe: u32 = 1 << 23;


fn set_duty(duties: hfi.vec3) void {
    const a = duty_count(duties[0]);
    const b = duty_count(duties[1]);
    const c = duty_count(duties[2]);
    mem_st(tim1_base + tim1_ccr1, a);
    mem_st(tim1_base + tim1_ccr2, b);
    mem_st(tim1_base + tim1_ccr3, c);
    isr_diag.ccr_a = a;
    isr_diag.ccr_b = b;
    isr_diag.ccr_c = c;
    isr_diag.ccr_min = @min(isr_diag.ccr_min, a);
    isr_diag.ccr_max = @max(isr_diag.ccr_max, a);
}

fn duty_count(duty: f32) u16 {
    // Keep a couple of counts away from 0% and 100%: the ADC trigger is a
    // timer compare event, with a compare value of exactly ARR (100%) or 0 it
    // might never come.
    const arr: f32 = @floatFromInt(pwm_arr);
    const clamped = std.math.clamp(finite(duty, 0.5) * arr + 0.5, 2.0, arr - 2.0);
    return @intFromFloat(clamped);
}

/// Average both injected ADC channels and store the result as the
/// zero-current reference. Returns the raw counts, or null if the ADC never
/// converted (wrong trigger, clock, ...).
///
/// Note: the DRV8301 current sense amplifiers do NOT necessarily output their
/// zero-current value while the gate driver is disabled, so this has to be
/// called again once the driver is enabled and switching (with the phases at
/// 50% duty, i.e. zero volts, so no current flows).
/// The shunt amplifiers sit at VREF/2 once the gate driver is enabled. If they
/// read anything else the analog side of the DRV8301 is not powered, and no
/// amount of modulation will produce current - say so instead of leaving it to
/// be decoded from a number.
fn check_mid_rail(counts: [2]u16) void {
    if (counts[0] > 1800 and counts[0] < 2300 and counts[1] > 1800 and counts[1] < 2300) return;
    log_line("[boot] WARNING: shunt amplifiers not at mid-rail ({d}/{d}, expected ~2048): the DRV8301 analog supply is missing, check VM\r\n", .{ counts[0], counts[1] });
}

fn calibrate_current_offsets() ?[2]u16 {
    const samples = 512;
    var sum: [2]u32 = .{ 0, 0 };
    for (0..samples) |_| {
        const a = adc_read_timeout(adc2_base, 400_000) orelse return null;
        const b = adc_read_timeout(adc3_base, 400_000) orelse return null;
        sum[0] += a;
        sum[1] += b;
    }
    const counts: [2]u16 = .{
        @intCast(sum[0] / samples),
        @intCast(sum[1] / samples),
    };
    current_offset_v = .{
        adc_vref * @as(f32, @floatFromInt(counts[0])) / adc_full_scale,
        adc_vref * @as(f32, @floatFromInt(counts[1])) / adc_full_scale,
    };
    current_offset_counts = .{
        @floatFromInt(counts[0]),
        @floatFromInt(counts[1]),
    };
    return counts;
}

// Raw volatile register access for everything that polls a status bit. The
// generated register map has no volatile qualifiers, so a `while (SR.JEOC == 0)`
// loop gets its load hoisted out of the loop and the firmware polls a stale
// value forever. Stores are fine either way, reads in loops are not.
fn mem_ld(addr: usize) u32 {
    return @as(*volatile u32, @ptrFromInt(addr)).*;
}

fn mem_st(addr: usize, value: u32) void {
    @as(*volatile u32, @ptrFromInt(addr)).* = value;
}

const adc1_base: usize = 0x40012000;
const adc2_base: usize = 0x40012100;
const adc3_base: usize = 0x40012200;
const adc_sr: usize = 0x00;
const adc_jdr1: usize = 0x3C;
const adc_jeoc: u32 = 1 << 2;

/// Bounded ADC read, safe to use from the interrupt: ~10 us at most.
/// Read the internal 1.21 V reference through ADC1. The point is not the value
/// itself but that it is *not* the same number the shunt channel returns: a
/// converter that is stuck, mis-sequenced or reading the wrong input answers
/// this and the shunts identically, and that would otherwise look exactly like
/// "the phases carry no current".
fn adc_read_vrefint() ?u16 {
    const jsqr = mem_ld(adc1_base + adc_jsqr);
    const smpr1 = mem_ld(adc1_base + adc_smpr1);

    // Drop whatever is already sitting in JDR1 first. Without this the very
    // next read returns the *previous* channel's value, which is how a healthy
    // converter can look like it is handing back one fixed number.
    const sr = mem_ld(adc1_base + adc_sr);
    if (sr & adc_jeoc != 0) mem_st(adc1_base + adc_sr, sr & ~adc_jeoc);
    _ = mem_ld(adc1_base + adc_jdr1);

    // VREFINT is channel 17 in JSQ4; SMPR1 bits 23:21 are its sample time, and
    // it needs microseconds, so ask for the longest one.
    mem_st(adc_ccr, mem_ld(adc_ccr) | adc_ccr_tsvrefe);
    mem_st(adc1_base + adc_smpr1, (smpr1 & ~(@as(u32, 0b111) << 21)) | (@as(u32, 0b111) << 21));
    // The firmware puts its single converted channel in JSQ1 (bits 19:15) with
    // JL = 0, so writing JSQ4 does nothing at all - that is how the first
    // attempt came back with the shunt channel's value. Write both fields.
    const chan: u32 = (17 << 15) | 17;
    mem_st(adc1_base + adc_jsqr, (jsqr & ~((@as(u32, 0x1F) << 15) | 0x1F)) | chan);
    _ = adc_read_timeout(adc1_base, 400_000); // first one can still be the old channel
    const v = adc_read_timeout(adc1_base, 400_000);
    mem_st(adc1_base + adc_jsqr, jsqr);
    mem_st(adc1_base + adc_smpr1, smpr1);
    mem_st(adc_ccr, mem_ld(adc_ccr) & ~adc_ccr_tsvrefe);
    return v;
}

/// Read one injected channel by hand, in both sequence slots. Used to prove
/// which pin a converter is really on.
fn adc_read_channel(adc_base: usize, chan: u5) ?u16 {
    const jsqr = mem_ld(adc_base + adc_jsqr);
    const sr = mem_ld(adc_base + adc_sr);
    if (sr & adc_jeoc != 0) mem_st(adc_base + adc_sr, sr & ~adc_jeoc);
    _ = mem_ld(adc_base + adc_jdr1);
    mem_st(adc_base + adc_jsqr, (@as(u32, chan) << 15) | chan);
    _ = adc_read_timeout(adc_base, 400_000);
    const v = adc_read_timeout(adc_base, 400_000);
    mem_st(adc_base + adc_jsqr, jsqr);
    return v;
}

fn adc_read_fast(adc_base: usize) ?u16 {
    return adc_read_timeout(adc_base, 400);
}

fn adc_read_timeout(adc_base: usize, iterations: u32) ?u16 {
    var timeout = iterations;
    while (mem_ld(adc_base + adc_sr) & adc_jeoc == 0) {
        timeout -= 1;
        if (timeout == 0) return null;
    }
    mem_st(adc_base + adc_sr, mem_ld(adc_base + adc_sr) & ~adc_jeoc); // clear JEOC
    return @truncate(mem_ld(adc_base + adc_jdr1));
}

// ---------------------------------------------------------------------------
// UART helpers
// ---------------------------------------------------------------------------

/// Boot/diagnostic output. Deliberately flag-free (paced blast, see uart.zig):
/// during bring-up the text has to appear even if the USART status flags are
/// unusable. ~117 us per character at 115200.
var angle_buf: [32]u8 = undefined;

/// Diagnostic text that does not go through log_line. Dropped under -Dangle_only.
fn emit(text: []const u8, baud: u32) void {
    if (build_options.angle_only) return;
    uart.blast(uart.USART2, text, baud);
}

fn log_line(comptime fmt: []const u8, args: anytype) void {
    if (build_options.angle_only) return;
    // Long enough for the verdicts: a truncated diagnosis is worse than none,
    // and "[line too long]" has already cost one round trip.
    var buf: [320]u8 = undefined;
    if (std.fmt.bufPrint(&buf, fmt, args)) |text| {
        uart.blast(uart.USART2, text, uart_baud);
    } else |_| {
        uart.blast(uart.USART2, "[line too long]\r\n", uart_baud);
    }
}

// ---------------------------------------------------------------------------
// Current path self test
// ---------------------------------------------------------------------------
//
// Two questions decide whether HFI can work at all on a given motor, and both
// are answered by the same measurement:
//
//   1. does the injected voltage produce any current? (`iapp: 0` in a log
//      cannot tell "no current" from "current below one count" - one count is
//      40 mA - and the raw peak to peak is jumpy enough that a single glitch
//      looks like an ampere);
//   2. does the impedance depend on the *direction* of the injected vector?
//      That difference is the saliency, and it is the only thing HFI tracks. A
//      motor with no saliency cannot be tracked by HFI no matter how the loop
//      is tuned, and a coreless linear motor may well have none.
//
// The excitation is a sine (no net force, the carriage does not run away) and
// the response is extracted by synchronous demodulation against the very phase
// that generated the PWM: the noise floor falls with sqrt(N), a fraction of one
// ADC count becomes visible, and a lone glitch cannot fake a signal.

const sweep_ticks: u32 = 2_000; // 100 ms at 20 kHz, 20 to 100 whole periods
/// Peak response (in ADC counts) worth handing to HFI: 2 counts is ~80 mA and
/// the observer averages hundreds of samples, so it is plenty.
const sweep_min_amp: f32 = 4.0;

const SweepPoint = struct {
    /// Amplitude of the injected alpha-beta voltage vector (phase voltage).
    volts: f32 = 0.0,
    hz: f32 = 0.0,
    /// Direction of that vector in the alpha-beta plane, degrees.
    deg: f32 = 0.0,
    // Accumulated demodulator sums for both shunt channels, ADC counts.
    sum_ca: f32 = 0.0,
    sum_sa: f32 = 0.0,
    sum_cb: f32 = 0.0,
    sum_sb: f32 = 0.0,
    n: u32 = 0,
    lo_a: u16 = 0,
    hi_a: u16 = 0,
    pp_a: u32 = 0,
    pp_b: u32 = 0,
    misses: u32 = 0,

    fn k(self: SweepPoint) f32 {
        return if (self.n == 0) 0.0 else 2.0 / @as(f32, @floatFromInt(self.n));
    }

    /// Fundamental amplitude of channel A alone, in ADC counts.
    fn amp_counts(self: SweepPoint) f32 {
        return self.k() * @sqrt(self.sum_ca * self.sum_ca + self.sum_sa * self.sum_sa);
    }

    /// Magnitude of the current *vector*, in amps: i_alpha = i_a and
    /// i_beta = (i_a + 2 i_b)/sqrt(3), which is what the inverter's voltage
    /// vector actually drives.
    fn amps(self: SweepPoint) f32 {
        const kk = self.k();
        const ac = kk * self.sum_ca;
        const as = kk * self.sum_sa;
        const bc = (ac + 2.0 * kk * self.sum_cb) / @sqrt(3.0);
        const bs = (as + 2.0 * kk * self.sum_sb) / @sqrt(3.0);
        return count_to_amps(@sqrt(ac * ac + as * as + bc * bc + bs * bs));
    }

    /// How far the current lags the voltage, radians.
    fn phi(self: SweepPoint) f32 {
        return std.math.atan2(self.sum_sa, self.sum_ca);
    }

    /// |Z| = V/I in the alpha-beta plane.
    fn z(self: SweepPoint) f32 {
        const i = self.amps();
        return if (i > 1e-6) self.volts / i else 0.0;
    }

    /// Active and inductive part of that impedance (magnitudes: the shunt may
    /// be wired either way round and a motor is passive by definition).
    fn resistance(self: SweepPoint) f32 {
        return @abs(self.z() * @cos(self.phi()));
    }

    fn inductance(self: SweepPoint) f32 {
        return @abs(self.z() * @sin(self.phi())) / (hfi.tau * self.hz);
    }
};

fn count_to_amps(counts: f32) f32 {
    return counts * (adc_vref / adc_full_scale) / (current_gain * shunt_ohm);
}

/// Wait for the next TIM1 CC4 event, exactly the clock the control interrupt
/// would run on. Returns false if the timer is not counting at all.
fn tim1_take_cc4() bool {
    var guard: u32 = 200_000;
    while (mem_ld(tim1_base + tim1_sr) & tim1_cc4if == 0) {
        guard -= 1;
        if (guard == 0) return false;
    }
    const sr = mem_ld(tim1_base + tim1_sr);
    mem_st(tim1_base + tim1_sr, sr & ~tim1_cc4if);
    return true;
}

/// Apply `volts * cos(phase)` along `deg` in the alpha-beta plane and
/// demodulate what comes back.
/// Which sign of the saliency makes the loop converge is a property of the
/// motor and of how its phases are wired, not of the algorithm: with the wrong
/// one the error has the wrong sign, and a sign flipped error is positive
/// feedback - the loop sits at its clamp and the angle spins. That is the shape
/// of the last two logs, so the sign is measured here instead of assumed: run
/// the real loop both ways and keep the one that pulls |err| down.
const SignCal = struct { sign: f32 = 1.0, converged: bool = false };

fn calibrate_saliency_sign(volts: f32, hz: f32) SignCal {
    var score_pos: f32 = -1.0;
    var score_neg: f32 = -1.0;
    for ([_]f32{ 1.0, -1.0 }) |sign| {
        var cfg = observer_config(isr_hz);
        cfg.inject_volts = volts;
        cfg.inject_hz = hz;
        cfg.saliency_sign = sign;
        var probe = hfi.Observer.init(cfg);

        var sum: f32 = 0;
        var n: u32 = 0;
        var k: u32 = 0;
        var misses: u32 = 0;
        while (k < 6000) : (k += 1) {
            if (!tim1_take_cc4()) {
                misses += 1;
                if (misses > 200) break;
                continue;
            }
            const raw_a = adc_read_fast(adc1_base) orelse continue;
            const raw_b = adc_read_fast(adc2_base) orelse continue;
            const ia = adc_to_amps(raw_a, current_offset_v[0]);
            const ib = adc_to_amps(raw_b, current_offset_v[1]);
            const v_abc = probe.step(ia, ib);
            set_duty(hfi.svpwm(v_abc, vdc));
            // Score the second half only: the first 150 ms is the loop finding
            // out whether it has any business turning at all.
            if (k > 3000) {
                sum += @abs(probe.err);
                n += 1;
            }
        }
        set_duty(.{ 0.5, 0.5, 0.5 });
        if (n < 200) return .{};
        const mean = sum / @as(f32, @floatFromInt(n));
        if (sign > 0) score_pos = mean else score_neg = mean;
    }
    if (score_pos < 0 or score_neg < 0) return .{};
    const c1: u32 = @intFromFloat(score_pos * 1000.0 + 0.5);
    const c2: u32 = @intFromFloat(score_neg * 1000.0 + 0.5);
    const best: f32 = if (score_pos <= score_neg) 1.0 else -1.0;
    if (@min(score_pos, score_neg) > 0.5) {
        log_line("[sweep] saliency sign: neither direction converges (+1 leaves err {d}.{d:0>3}, -1 leaves {d}.{d:0>3}). The carrier is there but the demodulator does not see the saliency.\r\n", .{
            c1 / 1000, c1 % 1000, c2 / 1000, c2 % 1000,
        });
        return .{ .sign = best, .converged = false };
    }
    log_line("[sweep] saliency sign: +1 leaves err {d}.{d:0>3}, -1 leaves {d}.{d:0>3} -> using {s}1\r\n", .{
        c1 / 1000, c1 % 1000, c2 / 1000, c2 % 1000, if (best > 0) "+" else "-",
    });
    return .{ .sign = best, .converged = true };
}

fn sweep_point(volts: f32, hz: f32, deg: f32, ticks: u32) SweepPoint {
    var p = SweepPoint{ .volts = volts, .hz = hz, .deg = deg };
    const centre_a: f32 = current_offset_counts[0];
    const centre_b: f32 = current_offset_counts[1];
    const dphase = hfi.tau * hz / isr_hz;
    const ang = deg * std.math.pi / 180.0;
    const ea = @cos(ang);
    const eb = @sin(ang);

    var lo_a: u16 = 0xFFFF;
    var hi_a: u16 = 0;
    var lo_b: u16 = 0xFFFF;
    var hi_b: u16 = 0;
    var phase: f32 = 0.0;

    while (p.n < ticks) : (p.n += 1) {
        // A single missed timer or ADC event must not throw the whole point
        // away - the demodulator does not care about a few holes - but a run of
        // them means the hardware is not answering at all.
        if (!tim1_take_cc4()) {
            p.misses += 1;
            if (p.misses > 8) break;
            continue;
        }
        const sc = hfi.sinCos(phase);
        const v = volts * sc.c;
        const v_abc = hfi.inv_clarke(.{ v * ea, v * eb });
        set_duty(.{
            0.5 + v_abc[0] / vdc,
            0.5 + v_abc[1] / vdc,
            0.5 + v_abc[2] / vdc,
        });
        const ra = adc_read_fast(adc1_base) orelse {
            p.misses += 1;
            if (p.misses > 8) break;
            continue;
        };
        const rb = adc_read_fast(adc2_base) orelse {
            p.misses += 1;
            if (p.misses > 8) break;
            continue;
        };
        phase = hfi.wrapTau(phase + dphase);

        const xa = @as(f32, @floatFromInt(ra)) - centre_a;
        const xb = @as(f32, @floatFromInt(rb)) - centre_b;
        p.sum_ca += xa * sc.c;
        p.sum_sa += xa * sc.s;
        p.sum_cb += xb * sc.c;
        p.sum_sb += xb * sc.s;
        lo_a = @min(lo_a, ra);
        hi_a = @max(hi_a, ra);
        lo_b = @min(lo_b, rb);
        hi_b = @max(hi_b, rb);
    }
    set_duty(.{ 0.5, 0.5, 0.5 });

    p.lo_a = lo_a;
    p.hi_a = hi_a;
    p.pp_a = hi_a -| lo_a;
    p.pp_b = hi_b -| lo_b;
    return p;
}

fn sweep_log(p: SweepPoint) void {
    var buf: [256]u8 = undefined;
    const mv: u32 = @intFromFloat(@max(p.volts, 0.0) * 1000.0 + 0.5);
    const hz: u32 = @intFromFloat(p.hz);
    const deg: u32 = @intFromFloat(@max(p.deg, 0.0) + 0.5);

    if (p.misses > 8) {
        log_line("[sweep] {d} mV @ {d} Hz: ABORTED, timer or ADC stopped answering ({d} misses)\r\n", .{ mv, hz, p.misses });
        return;
    }

    const i_pk = p.amps();
    const i_ma10: i32 = @intFromFloat(i_pk * 10_000.0 + 0.5);
    if (i_pk < 1e-3) {
        emit(std.fmt.bufPrint(&buf,
            "[sweep] {d} mV @ {d} Hz @ {d} deg: ia {d}.{d} mA - no current (n {d} ra {d}..{d} pp {d}/{d} miss {d})\r\n",
            .{
                mv, hz, deg,
                @divTrunc(i_ma10, 10),
                @mod(@mod(i_ma10, 10) + 10, 10),
                p.n, p.lo_a, p.hi_a, p.pp_a, p.pp_b, p.misses,
            },
        ) catch "", uart_baud);
        return;
    }

    const z10: u32 = @intFromFloat(p.z() * 10.0 + 0.5);
    const r10: u32 = @intFromFloat(p.resistance() * 10.0 + 0.5);
    const l_uh: i32 = @intFromFloat(p.inductance() * 1e6);
    emit(std.fmt.bufPrint(&buf,
        "[sweep] {d} mV @ {d} Hz @ {d} deg: ia {d}.{d} mA |Z| {d}.{d} R {d}.{d} Ohm L {d} uH (n {d} ra {d}..{d})\r\n",
        .{
            mv, hz, deg,
            @divTrunc(i_ma10, 10),
            @mod(@mod(i_ma10, 10) + 10, 10),
            z10 / 10, z10 % 10,
            r10 / 10, r10 % 10,
            @max(l_uh, 0),
            p.n, p.lo_a, p.hi_a,
        },
    ) catch "", uart_baud);
}

/// Hold a constant vector and average the raw counts of one ADC channel. The
/// first half of the window is thrown away so the current can settle.
const dc_bins: usize = 160;
const dc_bin_ticks: u32 = 5;
var dc_bin_sum = [_]f32{0} ** dc_bins;
var dc_bin_n = [_]u32{0} ** dc_bins;

/// Applied as an exponential rise, a motor winding shows its time constant
/// directly: t until the current reaches 63% of its final value, and L = t * R.
fn dc_tau_us() u32 {
    var last: f32 = 0;
    var nlast: u32 = 0;
    for (dc_bins - 20..dc_bins) |k| {
        if (dc_bin_n[k] == 0) continue;
        last += dc_bin_sum[k] / @as(f32, @floatFromInt(dc_bin_n[k]));
        nlast += 1;
    }
    if (nlast == 0) return 0;
    const i_inf = last / @as(f32, @floatFromInt(nlast));
    const first = if (dc_bin_n[0] != 0) dc_bin_sum[0] / @as(f32, @floatFromInt(dc_bin_n[0])) else i_inf;
    const target = first + (i_inf - first) * 0.632;
    const rising = i_inf >= first;
    for (0..dc_bins) |k| {
        if (dc_bin_n[k] == 0) continue;
        const v = dc_bin_sum[k] / @as(f32, @floatFromInt(dc_bin_n[k]));
        if (if (rising) v >= target else v <= target) {
            const t = (@as(u32, @intCast(k)) * dc_bin_ticks) * 1_000_000 / @as(u32, @intFromFloat(isr_hz));
            return t;
        }
    }
    return 0;
}

fn dc_mean(duties: hfi.vec3, adc_base: usize, ticks: u32) f32 {
    set_duty(duties);
    for (0..dc_bins) |k| {
        dc_bin_sum[k] = 0;
        dc_bin_n[k] = 0;
    }
    var sum: f32 = 0.0;
    var n: u32 = 0;
    var i: u32 = 0;
    while (i < ticks) : (i += 1) {
        if (!tim1_take_cc4()) continue;
        const raw = adc_read_fast(adc_base) orelse continue;
        const b: usize = @intCast(i / dc_bin_ticks);
        if (b < dc_bins) {
            dc_bin_sum[b] += @floatFromInt(raw);
            dc_bin_n[b] += 1;
        }
        if (i < ticks / 2) continue;
        sum += @floatFromInt(raw);
        n += 1;
    }
    return if (n == 0) 0.0 else sum / @as(f32, @floatFromInt(n));
}

const DcAxis = struct {
    /// |Z| of the loop that this axis drives, ohms (0 = no current at all).
    z: f32 = 0.0,
    /// Current that flowed, amps.
    amps: f32 = 0.0,
    /// Mean raw counts with +V and with -V: their absolute value says where the
    /// shunt amplifier sits, which is how an unpowered amplifier looks.
    plus: f32 = 0.0,
    minus: f32 = 0.0,
    /// Time constant of the current rise, microseconds, and L = tau * R.
    tau_us: u32 = 0,
};

/// One direction, first +then- the voltage, and the mean of the raw counts for
/// each. No demodulator, no frequency, no phase: if the average does not move
/// here, the loop really is open. 20 ms of measurement per polarity keeps the
/// carriage from running anywhere.
///
/// The two axes drive different pairs of phases: alpha drives A against B and C
/// and shows up on channel A, beta drives B against C and shows up on channel B
/// (as 0.866 of the beta current, from the inverse Clarke transform). So the two
/// results together say *which* lead is not connected, not just "nothing works".
fn dc_axis(volts: f32, axis: hfi.vec2, adc_base: usize, gain: f32, ticks: u32) DcAxis {
    const up = hfi.inv_clarke(.{ axis[0] * volts, axis[1] * volts });
    const dn = hfi.inv_clarke(.{ -axis[0] * volts, -axis[1] * volts });
    const p = dc_mean(.{ 0.5 + up[0] / vdc, 0.5 + up[1] / vdc, 0.5 + up[2] / vdc }, adc_base, ticks);
    const tau = dc_tau_us();
    const m = dc_mean(.{ 0.5 + dn[0] / vdc, 0.5 + dn[1] / vdc, 0.5 + dn[2] / vdc }, adc_base, ticks);
    set_duty(.{ 0.5, 0.5, 0.5 });

    // +V then -V: the current swings by 2*I, so half the count difference is the
    // amplitude of the current that actually flowed.
    const amps = count_to_amps(@abs(p - m) * 0.5) / gain;
    return .{
        .z = if (amps > 1e-3) volts / amps else 0.0,
        .amps = amps,
        .plus = p,
        .minus = m,
        .tau_us = tau,
    };
}

const DcTest = struct {
    /// Largest current either axis drew, milliamps.
    ma: u32 = 0,
    /// Winding resistance from the axis that drew it, ohms.
    r: f32 = 0.0,
};

fn dc_test(volts: f32) DcTest {
    const mv: u32 = @intFromFloat(volts * 1000.0 + 0.5);
    const a = dc_axis(volts, .{ 1.0, 0.0 }, adc1_base, 1.0, 800);
    const b = dc_axis(volts, .{ 0.0, 1.0 }, adc2_base, @sqrt(3.0) / 2.0, 800);
    const a_ma = milli(a.amps);
    const b_ma = milli(b.amps);

    const ap10: u32 = @intFromFloat(@max(a.plus, 0.0) * 10.0 + 0.5);
    const am10: u32 = @intFromFloat(@max(a.minus, 0.0) * 10.0 + 0.5);
    const bp10: u32 = @intFromFloat(@max(b.plus, 0.0) * 10.0 + 0.5);
    const bm10: u32 = @intFromFloat(@max(b.minus, 0.0) * 10.0 + 0.5);

    if (a_ma < 20) {
        log_line("[sweep] dc alpha {d} mV: ra {d}.{d} / {d}.{d} = {d} mA - under the measurement floor, A against B and C\r\n", .{ mv, ap10 / 10, ap10 % 10, am10 / 10, am10 % 10, a_ma });
    } else {
        const z10: u32 = @intFromFloat(a.z * 10.0 + 0.5);
        // L = tau * R, in mH: tau is microseconds and R is ohms.
        const l_mh: u32 = @intFromFloat(@as(f32, @floatFromInt(a.tau_us)) * a.z / 1000.0 + 0.5);
        log_line("[sweep] dc alpha {d} mV: ra {d}.{d} / {d}.{d} = {d} mA => R {d}.{d} Ohm, tau {d} us, L {d} mH\r\n", .{ mv, ap10 / 10, ap10 % 10, am10 / 10, am10 % 10, a_ma, z10 / 10, z10 % 10, a.tau_us, l_mh });
    }
    if (b_ma < 20) {
        log_line("[sweep] dc beta {d} mV: rb {d}.{d} / {d}.{d} = {d} mA - under the measurement floor, B against C\r\n", .{ mv, bp10 / 10, bp10 % 10, bm10 / 10, bm10 % 10, b_ma });
    } else {
        const z10: u32 = @intFromFloat(b.z * 10.0 + 0.5);
        const l_mh: u32 = @intFromFloat(@as(f32, @floatFromInt(b.tau_us)) * b.z / 1000.0 + 0.5);
        log_line("[sweep] dc beta {d} mV: rb {d}.{d} / {d}.{d} = {d} mA => R {d}.{d} Ohm, tau {d} us, L {d} mH\r\n", .{ mv, bp10 / 10, bp10 % 10, bm10 / 10, bm10 % 10, b_ma, z10 / 10, z10 % 10, b.tau_us, l_mh });
    }
    return if (a_ma >= b_ma)
        .{ .ma = @intCast(@max(a_ma, 0)), .r = a.z }
    else
        .{ .ma = @intCast(@max(b_ma, 0)), .r = b.z };
}

const IvPoint = struct {
    v: f32,
    amps: f32,
};

/// Straight line through the points above the knee: I = (V - V_th) / R. Two
/// points are enough and they cannot be thrown off by the sub-count readings
/// below the knee, which is where a least squares fit over everything would go.
const IvFit = struct {
    vth: f32 = 0.0,
    r: f32 = 0.0,
    /// Highest point of the run, so the caller knows it left the knee behind.
    v_top: f32 = 0.0,
    amps_top: f32 = 0.0,
    /// The top of the curve stopped rising: something outside the winding is
    /// setting the current, so `r` below it is not a resistance.
    clamped: bool = false,
    /// Lowest voltage at which current actually flowed. This is measured, not
    /// extrapolated: with points that straddle a knee a straight line through
    /// the top ones extrapolates to wherever it likes, and calling that "linear
    /// from zero" is how a 1.5 V threshold got reported as a resistance.
    v_start: f32 = 0.0,
};

fn iv_fit(pts: []const IvPoint) IvFit {
    if (pts.len < 2) return .{};
    var v_start: f32 = 0.0;
    for (pts) |p| {
        if (p.amps > 0.1) {
            v_start = p.v;
            break;
        }
    }
    const top = pts[pts.len - 1];
    if (top.amps <= 0.0) return .{};

    // Only the points well above the knee: a least squares line through the
    // sub-count readings below it would tilt the fit and invent a slope that
    // the winding does not have.
    var n: f32 = 0;
    var sx: f32 = 0;
    var sy: f32 = 0;
    var sxx: f32 = 0;
    var sxy: f32 = 0;
    for (pts) |p| {
        if (p.amps < top.amps * 0.3) continue;
        n += 1;
        sx += p.v;
        sy += p.amps;
        sxx += p.v * p.v;
        sxy += p.v * p.amps;
    }
    if (n < 2) return .{ .v_top = top.v, .amps_top = top.amps, .v_start = v_start };
    const denom = n * sxx - sx * sx;
    if (@abs(denom) < 1e-9) return .{ .v_top = top.v, .amps_top = top.amps, .v_start = v_start };
    // A plateau means the current stopped following the voltage, so the line
    // through the top points describes the supply's limit or the driver's
    // overcurrent, not the winding. Check before believing the slope.
    var clamped = false;
    if (pts.len >= 3 and pts[pts.len - 2].amps > 0.0) {
        const a = pts[pts.len - 2];
        if (top.v > a.v * 1.3 and top.amps < a.amps * 1.15) clamped = true;
    }
    // A curve that flattens is not a resistance: the current has hit something
    // outside the winding. Compare the slope of the first usable segment with
    // the last one before the straight line below is believed.
    var sat = false;
    {
        var usable: [8]IvPoint = undefined;
        var m: usize = 0;
        for (pts) |p| {
            if (p.amps < top.amps * 0.3 or m >= usable.len) continue;
            usable[m] = p;
            m += 1;
        }
        if (m >= 3) {
            const s1 = (usable[1].amps - usable[0].amps) / @max(usable[1].v - usable[0].v, 1e-6);
            const s2 = (usable[m - 1].amps - usable[m - 2].amps) / @max(usable[m - 1].v - usable[m - 2].v, 1e-6);
            if (s2 * 2.0 < s1) sat = true;
        }
    }
    const slope = (n * sxy - sx * sy) / denom; // A/V
    const intercept = (sy - slope * sx) / n; // A at V = 0
    if (slope <= 0.0) return .{ .v_top = top.v, .amps_top = top.amps };
    return .{
        .vth = @max(0.0, -intercept / slope),
        .r = 1.0 / slope,
        .v_top = top.v,
        .amps_top = top.amps,
        .clamped = clamped or sat,
    };
}

fn iv_print(name: []const u8, fit: IvFit) void {
    if (fit.clamped) {
        log_line("[sweep] iv {s}: the current stops rising with voltage ({d} mA at {d} mV): the supply's current limit or the driver's overcurrent is holding it. Raise the limit or lower the test voltage - this is not the winding.\r\n", .{
            name,
            @as(u32, @intCast(@max(milli(fit.amps_top), 0))),
            @as(u32, @intFromFloat(fit.v_top * 1000.0 + 0.5)),
        });
    }
    if (fit.r <= 0.0) {
        log_line("[sweep] iv {s}: no current at any voltage\r\n", .{name});
        return;
    }
    const onset = if (fit.v_start > fit.vth) fit.v_start else fit.vth;
    const vt100: u32 = @intFromFloat(onset * 100.0 + 0.5);
    const r100: u32 = @intFromFloat(fit.r * 100.0 + 0.5);
    const ma: u32 = @intCast(@max(milli(fit.amps_top), 0));
    if (onset < 0.3) {
        log_line("[sweep] iv {s}: linear from zero, {d}.{d:0>2} Ohm ({d} mA at {d} mV)\r\n", .{ name, r100 / 100, r100 % 100, ma, @as(u32, @intFromFloat(fit.v_top * 1000.0 + 0.5)) });
    } else {
        log_line("[sweep] iv {s}: starts {d}.{d:0>2} V above zero, then {d}.{d:0>2} Ohm ({d} mA at {d} mV)\r\n", .{ name, vt100 / 100, vt100 % 100, r100 / 100, r100 % 100, ma, @as(u32, @intFromFloat(fit.v_top * 1000.0 + 0.5)) });
    }
}

/// The winding is not a resistor. I(V) is the only honest way to see what is in
/// the current path: a straight line through the origin is metal, a line that
/// starts a volt off the origin is a junction - and a bridge whose low side
/// never turns on conducts through its FETs' body diodes exactly like that.
/// Returns the fit of whichever axis drew the most current.
fn iv_scan() IvFit {
    const volts = [_]f32{ 0.5, 1.0, 1.5, 2.0, 3.0, 4.0 };
    var pa: [volts.len]IvPoint = undefined;
    var pb: [volts.len]IvPoint = undefined;
    var n: usize = 0;

    for (volts) |v| {
        // Short windows above 2 V: the current there is amps, and a DC step of
        // that size shoves the carriage.
        const ticks: u32 = if (v > 2.0) 400 else 800;
        const a = dc_axis(v, .{ 1.0, 0.0 }, adc1_base, 1.0, ticks);
        const b = dc_axis(v, .{ 0.0, 1.0 }, adc2_base, @sqrt(3.0) / 2.0, ticks);
        pa[n] = .{ .v = v, .amps = a.amps };
        pb[n] = .{ .v = v, .amps = b.amps };
        n += 1;
        log_line("[sweep] iv {d} mV: alpha {d} mA, beta {d} mA\r\n", .{
            @as(u32, @intFromFloat(v * 1000.0 + 0.5)),
            milli(a.amps),
            milli(b.amps),
        });
        if (@max(a.amps, b.amps) > 2.5) {
            log_line("[sweep] iv stopped: 2.5 A reached\r\n", .{});
            break;
        }
    }
    set_duty(.{ 0.5, 0.5, 0.5 });

    const fa = iv_fit(pa[0..n]);
    const fb = iv_fit(pb[0..n]);
    iv_print("alpha", fa);
    iv_print("beta", fb);

    // Alpha drives A against (B,C), beta drives B against C, and for a symmetric
    // winding the two slopes are the same number. A gap between them is extra
    // resistance in the phase alpha leans on - and it is stated in ohms, because
    // that is the difference between a cold joint and a damaged FET.
    // Only when both curves are straight: a saturating run inflates its own
    // slope and would report a resistance the winding does not have.
    if (fa.r > 0 and fb.r > 0 and !fa.clamped and !fb.clamped) {
        const diff = if (fa.r > fb.r) fa.r - fb.r else fb.r - fa.r;
        const lo_r = @min(fa.r, fb.r);
        if (diff * 5.0 > lo_r) {
            const extra10: u32 = @intFromFloat(diff * 10.0 + 0.5);
            const low10: u32 = @intFromFloat(lo_r * 10.0 + 0.5);
            log_line("[sweep] phase {s} carries {d}.{d} Ohm more than the other two ({d}.{d} vs {d}.{d} Ohm): a connection or a damaged FET, not tuning.\r\n", .{
                if (fa.r > fb.r) "A" else "B or C",
                extra10 / 10, extra10 % 10,
                @as(u32, @intFromFloat(@max(fa.r, fb.r) * 10.0 + 0.5)) / 10,
                @as(u32, @intFromFloat(@max(fa.r, fb.r) * 10.0 + 0.5)) % 10,
                low10 / 10,             low10 % 10,
            });
        }
    }
    if (@max(fa.vth, fb.vth) > 0.3) {
        log_line("[sweep] I(V) does not start at zero: something in the path needs a volt before it conducts. The sine below is sized to clear it.\r\n", .{});
    }
    return if (fa.amps_top >= fb.amps_top) fa else fb;
}

/// Vector current for one direction, from the difference of +V and -V against
/// the same winding. Differencing removes the amplifier offset, any drift and
/// the back EMF of a carriage that the previous step set moving - the same
/// reason the I-V curve measures that way.
fn dc_dir(volts: f32, axis: hfi.vec2, ticks: u32) f32 {
    const neutral = hfi.vec3{ 0.5, 0.5, 0.5 };
    const up = hfi.inv_clarke(.{ axis[0] * volts, axis[1] * volts });
    const dn = hfi.inv_clarke(.{ -axis[0] * volts, -axis[1] * volts });
    const adj_up = hfi.vec3{ 0.5 + up[0] / vdc, 0.5 + up[1] / vdc, 0.5 + up[2] / vdc };
    const adj_dn = hfi.vec3{ 0.5 + dn[0] / vdc, 0.5 + dn[1] / vdc, 0.5 + dn[2] / vdc };

    const au = dc_mean(adj_up, adc1_base, ticks);
    const bu = dc_mean(adj_up, adc2_base, ticks);
    const ad = dc_mean(adj_dn, adc1_base, ticks);
    const bd = dc_mean(adj_dn, adc2_base, ticks);
    set_duty(neutral);

    const ia = count_to_amps((au - ad) * 0.5);
    const ib = count_to_amps((bu - bd) * 0.5);
    const ibeta = (ia + 2.0 * ib) / @sqrt(3.0);
    return @sqrt(ia * ia + ibeta * ibeta);
}

/// Six directions, one polarity each. A half bridge whose upper device is dead
/// can still sink through that device's body diode but cannot source, and the
/// mirror image holds for a dead lower device - so comparing "A sources" with
/// "A sinks" says which half of the leg is gone, and comparing the three phases
/// says which leg. This is the difference between a log that says 'not locked'
/// and a log that says which FET to replace.
/// One direction, one number.
fn dir_one(volts: f32, deg: f32) u32 {
    const ang = deg * std.math.pi / 180.0;
    return @intCast(@max(milli(dc_dir(volts, .{ @cos(ang), @sin(ang) }, 600)), 0));
}

/// One sweep of the six stator directions, in phase order 000..300.
fn dir_pass(volts: f32) [6]u32 {
    const degs = [_]f32{ 0, 60, 120, 180, 240, 300 };
    var out: [6]u32 = undefined;
    for (degs, 0..) |d, k| out[k] = dir_one(volts, d);
    return out;
}

fn phase_scan() void {
    const names = [_][]const u8{ "A sources", "C sinks", "B sources", "A sinks", "C sources", "B sinks" };
    const degs = [_]f32{ 0, 60, 120, 180, 240, 300 };
    const volts: f32 = 2.0;

    log_line("[sweep] which half bridge is not switching: {d} mV into six directions, +V minus -V\r\n", .{
        @as(u32, @intFromFloat(volts * 1000.0 + 0.5)),
    });
    const ma = dir_pass(volts);
    for (ma, 0..) |v, k| {
        log_line("[sweep] dir {d:0>3} deg ({s}): {d} mA\r\n", .{ @as(u32, @intFromFloat(degs[k])), names[k], v });
    }

    // Half the voltage again in one direction. A winding follows Ohm, so this
    // has to halve; if it does not, the supply's current limit or the driver's
    // overcurrent is setting the current and all six numbers below are the
    // limiter talking, not the bridge.
    {
        const half = dir_one(volts * 0.5, 0.0);
        const full = ma[0];
        if (full > 100 and half * 10 > full * 8) {
            log_line("[sweep] direction 000 draws {d} mA at {d} mV and {d} mA at {d} mV: the current is limited from outside, not set by the winding. Every direction will read alike while it is.\r\n", .{
                half,
                @as(u32, @intFromFloat(volts * 500.0 + 0.5)),
                full,
                @as(u32, @intFromFloat(volts * 1000.0 + 0.5)),
            });
        }
    }

    // The same six directions again, right after the first set. A device is
    // repeatable; a joint that makes and breaks is not, and it is the one fault
    // that will quietly ruin the observer after everything else is fixed.
    const mb = dir_pass(volts);
    const triple = [_][2]usize{ .{ 0, 3 }, .{ 2, 5 }, .{ 4, 1 } };
    const pn = [_][]const u8{ "A", "B", "C" };
    var unstable: ?usize = null;
    var worst_ratio: f32 = 1.0;
    for (triple, 0..) |pr, k| {
        const sa: f32 = @floatFromInt(ma[pr[0]] + ma[pr[1]]);
        const sb: f32 = @floatFromInt(mb[pr[0]] + mb[pr[1]]);
        const hi = @max(sa, sb);
        const lo = @max(@min(sa, sb), 1.0);
        if (hi / lo > worst_ratio) {
            worst_ratio = hi / lo;
            // Below this the two passes agree; a contact that makes and breaks
            // moves the current by a factor, not by ten percent.
            if (hi / lo > 1.5) unstable = k;
        }
    }
    log_line("[sweep] second pass: A {d}/{d} then {d}/{d}, B {d}/{d} then {d}/{d}, C {d}/{d} then {d}/{d} mA\r\n", .{
        ma[0], ma[3], mb[0], mb[3],
        ma[2], ma[5], mb[2], mb[5],
        ma[4], ma[1], mb[4], mb[1],
    });
    if (unstable) |k| {
        const r10: u32 = @intFromFloat(worst_ratio * 10.0 + 0.5);
        log_line("[sweep] phase {s} moved {d}.{d}x between two identical passes: a joint that makes and breaks. Devices are repeatable, contacts are not.\r\n", .{
            pn[k], r10 / 10, r10 % 10,
        });
    } else {
        log_line("[sweep] both passes agree within 1.5x on every phase: the bridge is repeatable\r\n", .{});
    }

    // Pair the directions by phase: 0 sources / 180 sinks is A, 120/300 is B,
    // 240/60 is C. A phase that conducts one way but not the other has one dead
    // device; a phase that conducts neither way is not in the circuit at all,
    // and no gate drive fault takes out both devices and leaves the driver
    // reporting sr1 = 0.
    const pairs = [_][2]usize{ .{ 0, 3 }, .{ 2, 5 }, .{ 4, 1 } };
    const phase_names = [_][]const u8{ "A", "B", "C" };
    var worst: usize = 0;
    var worst_sum: u64 = 0xFFFF_FFFF;
    var best_sum: u64 = 0;
    for (pairs, 0..) |pr, k| {
        const sum: u64 = @as(u64, ma[pr[0]]) + @as(u64, ma[pr[1]]);
        if (sum < worst_sum) {
            worst_sum = sum;
            worst = k;
        }
        best_sum = @max(best_sum, sum);
    }
    if (best_sum == 0) {
        log_line("[sweep] no direction draws anything: the bridge is not switching at all\r\n", .{});
        return;
    }
    if (worst_sum * 10 < best_sum * 3) {
        const pr = pairs[worst];
        const src = ma[pr[0]];
        const snk = ma[pr[1]];
        const nm = phase_names[worst];
        // A tenth of a healthy direction is not "one weak device", it is a phase
        // that is not carrying current at all - the same statement the earlier
        // logs made with a bare 20 mA threshold, which let 52 mA read as a dead
        // lower device instead of an open phase.
        if (src * 10 < best_sum and snk * 10 < best_sum) {
            info.phase_missing = @intCast(worst);
            log_line("[sweep] PHASE {s} IS NOT IN THE CIRCUIT: {d}/{d} mA both ways, {d} mA is normal.\r\n", .{ nm, src, snk, best_sum / 2 });
        } else if (src * 3 < snk) {
            log_line("[sweep] phase {s}: upper device barely conducts ({d} mA sourcing vs {d} sinking). Check that FET, its gate resistor, the DRV output.\r\n", .{ nm, src, snk });
        } else if (snk * 3 < src) {
            log_line("[sweep] phase {s}: lower device barely conducts ({d} mA sinking vs {d} sourcing). Check that FET, its gate resistor, the DRV output.\r\n", .{ nm, snk, src });
        } else {
            log_line("[sweep] phase {s} conducts both ways but weakly: {d}/{d} mA where {d} mA is normal. Series resistance or a half dead FET - see the ohm line above.\r\n", .{ nm, src, snk, best_sum / 2 });
        }
    } else {
        log_line("[sweep] all six directions carry comparable current: both halves of every leg are switching\r\n", .{});
    }

    // One line that can be read (or pasted) on its own, in phase order.
    log_line("[sweep] SUMMARY phase currents at {d} mV: A {d}/{d}, B {d}/{d}, C {d}/{d} mA (source/sink)\r\n", .{
        @as(u32, @intFromFloat(volts * 1000.0 + 0.5)),
        ma[0],  ma[3],
        ma[2],  ma[5],
        ma[4],  ma[1],
    });
}

/// Count how often a pad changes level. Reading IDR of a pin that a timer
/// channel drives gives the level that is actually on the pad, so this
/// separates "the pin was never configured to output" from "the pin outputs and
/// something after it is broken" - the one question about the missing phase
/// that firmware can still answer.
fn pad_edges(gpio_idr: usize, bit: u5, loops: u32) u32 {
    const mask = @as(u32, 1) << bit;
    var edges: u32 = 0;
    var prev = mem_ld(gpio_idr) & mask;
    var i: u32 = 0;
    while (i < loops) : (i += 1) {
        const now = mem_ld(gpio_idr) & mask;
        if (now != prev) edges += 1;
        prev = now;
    }
    return edges;
}

/// Six pads, one asymmetric duty so every channel is switching, and the same
/// measurement on all of them. If A's pads are silent while B's and C's are not,
/// the fault is mine; if all six are alive, the fault is past the pin.
fn pad_scan() void {
    const gpioa_idr: usize = 0x40020010;
    const gpiob_idr: usize = 0x40020410;
    set_duty(.{ 0.70, 0.30, 0.50 });
    clocks.delay_us(200);

    const a_hi = pad_edges(gpioa_idr, 8, 3_000_000);
    const a_lo = pad_edges(gpiob_idr, 13, 3_000_000);
    const b_hi = pad_edges(gpioa_idr, 9, 3_000_000);
    const b_lo = pad_edges(gpiob_idr, 14, 3_000_000);
    const c_hi = pad_edges(gpioa_idr, 10, 3_000_000);
    const c_lo = pad_edges(gpiob_idr, 15, 3_000_000);
    set_duty(.{ 0.5, 0.5, 0.5 });

    log_line("[sweep] pads: A {d}/{d}  B {d}/{d}  C {d}/{d} edges (high/low, PA8 PB13, PA9 PB14, PA10 PB15)\r\n", .{
        a_hi, a_lo, b_hi, b_lo, c_hi, c_lo,
    });
    const others = @max(@max(b_hi, b_lo), @max(c_hi, c_lo));
    if (others < 100) {
        log_line("[sweep] no pad is switching although the timer is configured to: nothing is being driven at all\r\n", .{});
    } else if (@max(a_hi, a_lo) < others / 10) {
        log_line("[sweep] A's pads are silent while B's and C's switch: the fault is in the firmware pin setup, not the board.\r\n", .{});
    } else {
        log_line("[sweep] all six pads switch, A included: the PWM leaves the MCU, so the break is after it - trace, gate resistor, DRV output or FET.\r\n", .{});
    }
}

fn probe_dc_cal_pin(volts: f32) void {
    const gpiopa_odr: usize = 0x40020014;
    const low = dc_axis(volts, .{ 1.0, 0.0 }, adc1_base, 1.0, 800);
    mem_st(gpiopa_odr, mem_ld(gpiopa_odr) | 1);
    const high = dc_axis(volts, .{ 1.0, 0.0 }, adc1_base, 1.0, 800);
    mem_st(gpiopa_odr, mem_ld(gpiopa_odr) & ~@as(u32, 1));

    const l_ma = milli(low.amps);
    const h_ma = milli(high.amps);
    if (l_ma == h_ma and l_ma < 20) {
        log_line("[sweep] pa0 low {d} mA / high {d} mA: PA0 does not gate the shunts\r\n", .{ l_ma, h_ma });
    } else {
        log_line("[sweep] pa0 low {d} mA / high {d} mA: PA0 DOES change the shunt reading\r\n", .{ l_ma, h_ma });
    }
}

/// Everything needed to tell "no current because the phases are open" from "no
/// current because the measurement is dead", on one line, right where the sweep
/// gives up - so it cannot be missed when the log is copied by hand.
fn sweep_report_hardware() void {
    const sr1 = drv8301_cmd.read(0x0) orelse 0xDEAD;
    const en_gate: u32 = if (mem_ld(gpiob_odr) & gpiob_engate != 0) 1 else 0;
    const nf: u32 = if (mem_ld(gpiod_idr) & gpiod_nfault != 0) 1 else 0;
    const pre = info.calib_pre orelse .{ 0, 0 };
    // An unpowered shunt amplifier sits low; one that is powered and idle sits
    // at mid-rail. Reading the internal reference proves the converter itself
    // is converting and not handing back one fixed number.
    log_line("[sweep] hw: offsets driver off {d}/{d}, on {d}/{d}, vrefint off {d} on {d} (expect ~1520 both), en_gate {d}, nfault {d}\r\n", .{
        pre[0],                                 pre[1],
        info.calib_post[0],                     info.calib_post[1],
        info.vref_off orelse 0,                 adc_read_vrefint() orelse 0,
        en_gate,                                nf,
    });
    log_line("[sweep] hw: sr1 {X} frame {d} fault {d} gvdd_uv {d} pvdd_uv {d} otsd {d} oc {d}\r\n", .{
        sr1,             (sr1 >> 15) & 1,
        (sr1 >> 10) & 1, (sr1 >> 9) & 1,
        (sr1 >> 8) & 1,  (sr1 >> 7) & 1,
        sr1 & 0x3F,
    });
}

fn adc_sweep() void {
    log_line("[sweep] measuring the current path, control interrupt still off\r\n", .{});
    // With the bridge parked at 50% nothing switches: this is the noise floor
    // of the whole chain, and it separates "ADC frozen" from "no current".
    sweep_log(sweep_point(0.0, 1000.0, 0.0, sweep_ticks / 2));
    sweep_report_hardware();

    // A DC step measures the winding itself - no demodulator, no frequency, no
    // phase - so it runs first and sizes the sine below. The previous grid
    // stopped at 2 V because the old log claimed 2 ohm and 512 mA; the DC step
    // says ~37 ohm, where 2 V is 80 mA, about two ADC counts, invisible in
    // every frequency at once.
    const fit = iv_scan();
    if (fit.r <= 0.0) {
        log_line("[sweep] no DC current at any voltage: the phases are not connected to the bridge. Not a tuning problem.\r\n", .{});
        probe_dc_cal_pin(1.0);
        return;
    }
    phase_scan();

    // The sine has to clear the dead zone at its peak. A 1 V sine against a 1.2 V
    // knee conducts for no part of the cycle at all, which is exactly why every
    // frequency used to read zero, and no amount of averaging fixes it.
    const v_hi: f32 = @min(11.0, fit.vth + 2.0 * fit.r);
    const v_lo = fit.vth + (v_hi - fit.vth) / 4.0;
    // HFI lives on the inductive quadrature: the demodulator separates the
    // carrier from the resistive part of the response by its 90 degree lag, so
    // what matters is X_L = w*L against R. This motor measures R 1.0 ohm and
    // X_L 1.2 ohm at 500 Hz - the two are comparable, the quadrature signal is
    // small and the lock comes and goes. The same winding at 1500 Hz has
    // X_L 3.7 ohm, four times R, and draws a third of the current for the same
    // voltage. So the sweep climbs in frequency instead of sitting at 500.
    const freqs = [_]f32{ 500.0, 1000.0, 1500.0 };
    const volts = [_]f32{ v_lo, fit.vth + (v_hi - fit.vth) / 2.0, v_hi };
    log_line("[sweep] sine from {d} to {d} mV (vector), above the {d} mV knee\r\n", .{
        @as(u32, @intFromFloat(v_lo * 1000.0 + 0.5)),
        @as(u32, @intFromFloat(v_hi * 1000.0 + 0.5)),
        @as(u32, @intFromFloat(fit.vth * 1000.0 + 0.5)),
    });

    var pick: ?SweepPoint = null;
    for (freqs) |hz| {
        for (volts) |v| {
            const p = sweep_point(v, hz, 0.0, sweep_ticks);
            sweep_log(p);
            const shape_ok = p.amp_counts() * 4.0 >= @as(f32, @floatFromInt(p.pp_a));
            if (p.amp_counts() >= sweep_min_amp and shape_ok) {
                // Least excitation that produces a usable ripple, and at equal
                // voltage the higher frequency (further from anything the rotor
                // does, easier for the demodulator).
                const best = pick;
                if (best == null or v < best.?.volts or
                    (v == best.?.volts and hz > best.?.hz)) pick = p;
                // Visible already: do not push the motor harder.
                break;
            }
        }
    }

    info.sweep = pick;
    if (pick) |p| {
        log_line("[sweep] HFI will use {d} mV @ {d} Hz: fundamental {d} mA of {d} counts peak to peak\r\n", .{
            @as(u32, @intFromFloat(p.volts * 1000.0 + 0.5)),
            @as(u32, @intFromFloat(p.hz)),
            milli(p.amps()),
            p.pp_a,
        });
        {
            const xl = hfi.tau * p.hz * p.inductance();
            const r = p.resistance();
            const ratio10: u32 = @intFromFloat(@max(xl, 0.0) / @max(r, 1e-3) * 10.0 + 0.5);
            if (ratio10 < 20) {
                log_line("[sweep] at {d} Hz the winding is {d}.{d} times more inductive than resistive: the demodulator needs several times more, expect a loose lock\r\n", .{
                    @as(u32, @intFromFloat(p.hz)), ratio10 / 10, ratio10 % 10,
                });
            } else {
                log_line("[sweep] at {d} Hz X_L is {d}.{d} times R: inductive enough for the demodulator\r\n", .{
                    @as(u32, @intFromFloat(p.hz)), ratio10 / 10, ratio10 % 10,
                });
            }
        }
        const carrier_ma = milli(p.amps());
        if (carrier_ma > 700) {
            log_line("[sweep] WARNING: {d} mA of continuous carrier is a lot of heat in this winding; it is sized to clear the knee, not to run for hours\r\n", .{carrier_ma});
        }
        // 2 A of carrier is 8 W of copper loss in a hand wound coil. The
        // sweep has to climb high to clear the knee, but once the injection is
        // running the amplitude can usually come back down a long way.
        const trimmed = refine_injection(p);
        var chosen = p;
        if (trimmed.volts < p.volts) {
            log_line("[sweep] carrier backed off to {d} mV (pp {d} counts, was {d} mV)\r\n", .{
                @as(u32, @intFromFloat(trimmed.volts * 1000.0 + 0.5)),
                trimmed.pp_a,
                @as(u32, @intFromFloat(p.volts * 1000.0 + 0.5)),
            });
            chosen = trimmed;
        }

        // A carrier that draws as much as the thirty millisecond direction test
        // is a carrier that draws that much for as long as the motor is on. The
        // sweep has to climb to clear the knee, but the injection does not: cap
        // it and accept the smaller ripple, because a bridge costs more than an
        // evening and we have already lost one to this.
        // One proportional guess is not enough with a knee in the way: the
        // scaled voltage lands below it and carries nothing, so walk down in
        // quarter steps and keep the lowest amplitude that still shows.
        const cap_ma: u32 = 700;
        const cur_ma = milli(chosen.amps());
        if (cur_ma > cap_ma) {
            const best_hot = chosen;
            var got: ?SweepPoint = null;
            var v_try = chosen.volts;
            var step: u32 = 0;
            while (step < 4) : (step += 1) {
                v_try *= 0.75;
                const q = sweep_point(v_try, chosen.hz, 0.0, sweep_ticks);
                sweep_log(q);
                const shape_ok = q.amp_counts() * 4.0 >= @as(f32, @floatFromInt(q.pp_a));
                if (q.amp_counts() < sweep_min_amp or !shape_ok) break;
                got = q;
                if (milli(q.amps()) <= cap_ma) break;
            }
            if (got) |q| {
                log_line("[sweep] carrier capped from {d} mV to {d} mV: {d} mA is enough to see, {d} mA is not worth the heat\r\n", .{
                    @as(u32, @intFromFloat(best_hot.volts * 1000.0 + 0.5)),
                    @as(u32, @intFromFloat(q.volts * 1000.0 + 0.5)),
                    milli(q.amps()),
                    cur_ma,
                });
                chosen = q;
            } else {
                log_line("[sweep] carrier draws {d} mA and disappears below the knee when it is reduced: it will get hot, so keep the run short\r\n", .{cur_ma});
            }
        }
        info.sweep = chosen;
        if (build_options.prober) {
            log_line("[sweep] the prober runs on pulses, not on a carrier: no saliency sign to calibrate\r\n", .{});
        } else {
            const cal = calibrate_saliency_sign(chosen.volts, chosen.hz);
            info.saliency_sign = cal.sign;
            observer.cfg.saliency_sign = cal.sign;
            if (!cal.converged) info.observer_ok = false;
            saliency_scan(chosen);
        }
    } else {
        log_line("[sweep] a sine still shows nothing although DC current flows: the carrier is too small to demodulate at any of these frequencies.\r\n", .{});
    }
}

/// The same excitation, rotated through four directions. A salient motor shows
/// an impedance that depends on the direction; without that dependence there is
/// nothing for HFI to track, and no amount of tuning will help.
/// Step the amplitude down while the demodulated signal stays comfortable, and
/// keep the last point that did. Halving is too coarse with a knee in the way,
/// so the steps are 25% each.
fn refine_injection(base: SweepPoint) SweepPoint {
    var best = base;
    var v = base.volts;
    for (0..3) |_| {
        v *= 0.75;
        if (v < 0.2) break;
        const p = sweep_point(v, base.hz, base.deg, sweep_ticks);
        // A big raw swing is not a carrier. Near the knee the current is a
        // spike train: three amps peak to peak with four hundred milliamps of
        // fundamental, which demodulates into noise. A sine gives a fundamental
        // of half the raw peak to peak, so ask for most of that.
        if (p.amp_counts() < 8.0) break;
        if (p.amp_counts() * 4.0 < @as(f32, @floatFromInt(p.pp_a))) break;
        best = p;
    }
    return best;
}

fn saliency_scan(base: SweepPoint) void {
    const degs = [_]f32{ 0.0, 45.0, 90.0, 135.0 };
    var lo: f32 = 1e9;
    var hi: f32 = 0.0;
    var sum: f32 = 0.0;

    log_line("[sweep] saliency: rotating the same vector, {d} mV @ {d} Hz\r\n", .{
        @as(u32, @intFromFloat(base.volts * 1000.0 + 0.5)),
        @as(u32, @intFromFloat(base.hz)),
    });
    for (degs) |d| {
        const q = sweep_point(base.volts, base.hz, d, sweep_ticks);
        sweep_log(q);
        const i = q.amps();
        lo = @min(lo, i);
        hi = @max(hi, i);
        sum += i;
    }
    const mean = sum / @as(f32, @floatFromInt(degs.len));
    if (mean <= 1e-6) return;
    const spread10: u32 = @intFromFloat((hi - lo) / mean * 1000.0 + 0.5);

    if (spread10 < 20) {
        log_line("[sweep] saliency {d}.{d}% - the impedance does not care about direction: this motor has nothing for HFI to track\r\n", .{ spread10 / 10, spread10 % 10 });
    } else if (spread10 < 50) {
        log_line("[sweep] saliency {d}.{d}% - marginal for HFI, it will be noisy\r\n", .{ spread10 / 10, spread10 % 10 });
    } else {
        log_line("[sweep] saliency {d}.{d}% - enough for HFI to lock onto\r\n", .{ spread10 / 10, spread10 % 10 });
    }
}

/// Dump the hardware state that decides whether any current *can* flow: is the
/// timer counting, is the bridge actually enabled (MOE plus both outputs of
/// every half bridge), is the injected ADC sequence what we think it is.
fn send_state() void {
    var buf: [256]u8 = undefined;
    const cnt1 = mem_ld(tim1_base + tim1_cnt);
    const cnt2 = mem_ld(tim1_base + tim1_cnt);

    emit(std.fmt.bufPrint(&buf,
        \\state: tim1 cr1={X} ccer={X} bdtr={X} cnt={d}->{d} arr={d}
        \\state: adc1 cr2={X} jsqr={X} | adc2 cr2={X} jsqr={X} | en_gate {d}
        \\
    , .{
        mem_ld(tim1_base + tim1_cr1),
        mem_ld(tim1_base + tim1_ccer),
        mem_ld(tim1_base + tim1_bdtr),
        cnt1,
        cnt2,
        pwm_arr,
        mem_ld(adc1_base + adc_cr2),
        mem_ld(adc1_base + adc_jsqr),
        mem_ld(adc2_base + adc_cr2),
        mem_ld(adc2_base + adc_jsqr),
        if (mem_ld(gpiob_odr) & gpiob_engate != 0) @as(u32, 1) else @as(u32, 0),
    }) catch "", uart_baud);
}

/// Status registers of the gate driver, decoded. Bit 15 of the response word is
/// the frame fault bit: when it is set the chip did not understand the frame
/// and the rest of the word is zero, which must not be mistaken for "healthy".
fn send_driver_state() void {
    var buf: [256]u8 = undefined;
    const sr1 = drv8301_cmd.read(0x0) orelse 0xDEAD;
    const sr2 = drv8301_cmd.read(0x1) orelse 0xDEAD;
    const nf: u32 = if (mem_ld(gpiod_idr) & gpiod_nfault != 0) 1 else 0;

    emit(std.fmt.bufPrint(&buf,
        "drv: nfault {d} sr1 {X} (frame {d} fault {d} gvdd_uv {d} pvdd_uv {d} otsd {d} otw {d} oc {X}) sr2 {X}\r\n",
        .{
            nf,                                                                sr1,
            (sr1 >> 15) & 1,                                                   (sr1 >> 10) & 1,
            (sr1 >> 9) & 1,                                                    (sr1 >> 8) & 1,
            (sr1 >> 7) & 1,                                                    (sr1 >> 6) & 1,
            sr1 & 0b11_1111,                                                   sr2,
        },
    ) catch "", uart_baud);
}

/// The two facts together pin down "there is no current": the bridge is
/// modulated (CCR swings) but the shunts see nothing. Say it out loud, a
/// silently zero HF current is the most confusing failure of the whole setup.
fn send_current_hint() void {
    const ccr_pp = @atomicLoad(u32, &telemetry.ccr_pp, .monotonic);
    const ia_pp = @atomicLoad(u32, &telemetry.ia_pp, .monotonic);
    const ib_pp = @atomicLoad(u32, &telemetry.ib_pp, .monotonic);
    if (ccr_pp > 4 and ia_pp < 80 and ib_pp < 80)
        log_line("[warn] ccr swings {d} counts but iapp {d} / ibpp {d} mA: no current in the phases\r\n", .{ ccr_pp, ia_pp, ib_pp });
}

fn send_banner() void {
    var buf: [640]u8 = undefined;
    const pre = info.calib_pre orelse .{ 0, 0 };
    emit(std.fmt.bufPrint(&buf,
        \\=== zfoc HFI bring-up ===
        \\pwm arr {d} @ {d} Hz, vdc {d} V, current {d} x {d} uOhm = {d} mA/count
        \\inject {d} mV (vector) @ {d} Hz {s}, demod lpf {d} Hz, pll {d}/{d}
        \\adc offsets: driver off {d}/{d}, driver on {d}/{d} counts
        \\drv8301: sr1={X} sr2={X}
        \\
    , .{
        pwm_arr,
        @as(u32, @intFromFloat(isr_hz)),
        @as(u32, @intFromFloat(vdc)),
        @as(u32, @intFromFloat(current_gain)),
        @as(u32, @intFromFloat(shunt_ohm * 1e6)),
        @as(u32, @intFromFloat(1000.0 * adc_vref / adc_full_scale / (current_gain * shunt_ohm))),
        @as(u32, @intFromFloat(observer.cfg.inject_volts * 1000.0)),
        @as(u32, @intFromFloat(observer.cfg.inject_hz)),
        switch (observer.cfg.injection) {
            .square => "square",
            .sine => "sine",
        },
        @as(u32, @intFromFloat(observer.cfg.demod_lpf_hz)),
        @as(u32, @intFromFloat(observer.cfg.pll_kp)),
        @as(u32, @intFromFloat(observer.cfg.pll_ki)),
        pre[0],
        pre[1],
        info.calib_post[0],
        info.calib_post[1],
        info.drv_sr1,
        info.drv_sr2,
    }) catch "", uart_baud);

    send_state();
    send_driver_state();
    send_current_hint();
}

// ---------------------------------------------------------------------------
// DRV8301 (SPI3)
// ---------------------------------------------------------------------------

/// Every frame the driver exchange sends, with what came back and the state of
/// the SPI status register after it. The point is to stop guessing why the chip
/// answers zero: a frame that completes with SR showing no overrun and no mode
/// fault, and RXNE set, is a chip that was clocked and said nothing.

const drv8301_cmd = packed struct(u16) {
    rw: enum(u1) { read = 1, write = 0 } = .write,
    addr: u4 = 0,
    data: u11 = 0,

    /// A write: one frame, the response is ignored (the DRV answers a frame
    /// late, so the response to a write is the previous operation's).
    /// One DRV8301 exchange, as the reference driver does it: the frame, then a
    /// dummy 0xFFFF to clock the answer out, because the chip shifts its reply
    /// into the frame *after* the one that asked.
    ///
    /// This is what worked on this board. The read below was rewritten to send
    /// the command twice, which is just as plausible on paper and returns zero
    /// on this chip: every boot then reported cr1=0 cr2=0 and the gain written
    /// to cr2 never took, so the amplifiers sat at the power-on default of 10
    /// while everything downstream was scaled for 40.
    fn transmit(frame: u16) ?u16 {
        // Two selects, one per word, which is how the board's own firmware frames
        // this bus and how it gets an answer: lower the select, clock the command,
        // raise it, lower it again, clock a dummy, and the dummy's transfer is the
        // one that carries the reply. Holding the select low across both words
        // instead - which this firmware has been doing since it was moved back to
        // these pins - reads the reply frame's own gap and returns zero, and that
        // is exactly the zero every log since then has shown.
        // The select is driven through BSRR at its raw address rather than
        // through the register description's fields. BSRR is not a normal
        // register - the low half sets bits and the high half clears them - and a
        // description that orders its fields by pin number instead of by that
        // split will drive the wrong half. That would leave the select idle
        // forever while every status register still reads back correct.
        mem_st(gpioc_bssr, 1 << (13 + 16)); // nSCS low: clear PC13
        clocks.delay_us(10); // give the driver its select setup time: at 2 us the first bits of a frame still slipped
        _ = spi_transmit(frame);
        mem_st(gpioc_bssr, 1 << 13); // nSCS high: set PC13
        mem_st(gpioc_bssr, 1 << (13 + 16)); // nSCS low
        const x = spi_transmit(0xFFFF);
        clocks.delay_us(10); // and its hold time
        mem_st(gpioc_bssr, 1 << 13); // nSCS high
        return x;
    }

    fn write(addr: u4, data: u11) ?u16 {
        return transmit((@as(u16, addr) << 11) | data);
    }

    fn read(addr: u4) ?u16 {
        // The data field is a don't-care on a read, but the reference build fills
        // it with addr+1 (its reads come out as 0x8001, 0x8802, 0x9003, 0x9804) and
        // there is no reason to keep a difference that buys nothing.
        return transmit(0x8000 | (@as(u16, addr) << 11) | (@as(u16, addr) + 1));
    }
};

fn spi_init(spi: type) void {
    spi.CR1.* = @bitCast(@as(u32, 0));
    spi.CR2.* = @bitCast(@as(u32, 0));
    spi.CR1.MSTR = 1;
    spi.CR1.SSM = 1;
    spi.CR1.SSI = 1;
    spi.CR1.CPOL = 0;
    spi.CR1.CPHA = 1;
    spi.CR1.DFF = 1;
    spi.CR1.LSBFIRST = 0;
    spi.CR1.BR = 0b111;
    spi.CR1.SPE = 1;
}

const spi3_base: usize = 0x40003C00;
const gpioc_bssr: usize = 0x40020818;
const spi_cr1: usize = 0x00;
const spi_sr: usize = 0x08;
const spi_dr: usize = 0x0C;
const spi_rxne: u32 = 1 << 0;
const spi_txe: u32 = 1 << 1;
const spi_bsy: u32 = 1 << 7;

/// Bounded SPI transfer, raw volatile access. Every wait has a timeout: an
/// unresponsive slave (not powered, wrong mode, ...) must not be able to hang
/// the firmware before the UART says anything.
/// Set a pin to input with a pull-up, then a pull-down, and report both levels.
/// A pin wired to a chip's push-pull output ignores both; a pin connected to
/// nothing follows them.
fn pinTrial(port: anytype, n: u5) [2]u32 {
    const shift: u5 = 2 * n;
    const mod_old = @as(u32, @bitCast(port.MODER.*)) & (@as(u32, 0b11) << shift);
    const pu_old = @as(u32, @bitCast(port.PUPDR.*)) & (@as(u32, 0b11) << shift);
    port.MODER.* = @bitCast(@as(u32, @bitCast(port.MODER.*)) & ~(@as(u32, 0b11) << shift));
    port.PUPDR.* = @bitCast((@as(u32, @bitCast(port.PUPDR.*)) & ~(@as(u32, 0b11) << shift)) | (@as(u32, 0b01) << shift));
    clocks.delay_us(20);
    const up: u32 = (@as(u32, @bitCast(port.IDR.*)) >> n) & 1;
    port.PUPDR.* = @bitCast((@as(u32, @bitCast(port.PUPDR.*)) & ~(@as(u32, 0b11) << shift)) | (@as(u32, 0b10) << shift));
    clocks.delay_us(20);
    const down: u32 = (@as(u32, @bitCast(port.IDR.*)) >> n) & 1;
    port.MODER.* = @bitCast((@as(u32, @bitCast(port.MODER.*)) & ~(@as(u32, 0b11) << shift)) | mod_old);
    port.PUPDR.* = @bitCast((@as(u32, @bitCast(port.PUPDR.*)) & ~(@as(u32, 0b11) << shift)) | pu_old);
    return .{ up, down };
}

/// Clock two words out by hand on PC10 (sck) and PC12 (mosi), reading PC11
/// (miso), with the select held low across both.
///
/// This throws away the peripheral: no mode, no prescaler, no receive flags, no
/// interrupt. If the chip answers here and not through SPI3, the fault is in the
/// controller's configuration; if it does not answer here either, the fault is
/// on the wire or in the chip, and no amount of firmware will change it.
///
/// `late` chooses where in the clock the line is read: after the rising edge or
/// before it. Both are tried because the chip's phase is documented as the one
/// this firmware already uses, and that one returns zeros.
fn bitbang_2words(w0: u16, w1: u16, late: bool) [2]u16 {
    cm.GPIOC.MODER.MODER10 = 0b01; // sck out
    cm.GPIOC.MODER.MODER12 = 0b01; // mosi out
    cm.GPIOC.MODER.MODER11 = 0b00; // miso in
    cm.GPIOC.PUPDR.PUPDR11 = 0b00;
    cm.GPIOC.ODR.ODR10 = 0;
    var out: [2]u16 = .{ 0, 0 };
    cm.GPIOC.BSRR.BR13 = 1; // select
    clocks.delay_us(3);
    const words: [2]u16 = .{ w0, w1 };
    for (0..2) |wi| {
        var v: u16 = 0;
        var i: u5 = 0;
        while (i < 16) : (i += 1) {
            const shift: u5 = @intCast(15 - @as(u5, i));
            const bit: u1 = @intCast((words[wi] >> @as(u4, @intCast(shift))) & 1);
            cm.GPIOC.ODR.ODR12 = bit;
            clocks.delay_us(3);
            if (!late) {
                v = (v << 1) | @as(u16, cm.GPIOC.IDR.IDR11);
            }
            cm.GPIOC.ODR.ODR10 = 1;
            clocks.delay_us(3);
            if (late) {
                v = (v << 1) | @as(u16, cm.GPIOC.IDR.IDR11);
            }
            cm.GPIOC.ODR.ODR10 = 0;
            clocks.delay_us(3);
        }
        out[wi] = v;
    }
    cm.GPIOC.BSRR.BS13 = 1;
    clocks.delay_us(3);
    cm.GPIOC.MODER.MODER10 = 0b10;
    cm.GPIOC.MODER.MODER11 = 0b10;
    cm.GPIOC.MODER.MODER12 = 0b10;
    cm.GPIOC.AFRH.AFRH10 = 6;
    cm.GPIOC.AFRH.AFRH11 = 6;
    cm.GPIOC.AFRH.AFRH12 = 6;
    return out;
}

fn spi_transmit(tx: u16) ?u16 {
    var t: u32 = 100_000;
    while (mem_ld(spi3_base + spi_sr) & spi_txe == 0) {
        t -= 1;
        if (t == 0) return null;
    }
    mem_st(spi3_base + spi_dr, tx);

    t = 100_000;
    while (mem_ld(spi3_base + spi_sr) & spi_bsy != 0) {
        t -= 1;
        if (t == 0) return null;
    }

    t = 100_000;
    while (mem_ld(spi3_base + spi_sr) & spi_rxne == 0) {
        t -= 1;
        if (t == 0) return null;
    }
    return @truncate(mem_ld(spi3_base + spi_dr));
}

// ---------------------------------------------------------------------------
// ADC (injected, hardware triggered by TIM1, one conversion per PWM period)
// ---------------------------------------------------------------------------

fn adc1_init() void {
    const adc = cm.ADC1;
    adc.CR1.RES = 0b00;
    adc.CR2.JEXTEN = 0b01;
    adc.CR2.JEXTSEL = 0b0001;
    adc.CR2.ALIGN = 0;
    adc.SMPR1.SMPx_x = 0b00000_001_001_001_001_001_001_001_001_001;
    adc.SMPR2.SMPx_x = 0b00000_001_001_001_001_001_001_001_001_001;
    // JL is 0: exactly one conversion runs, and which slot it takes is the thing
    // this file already got wrong once (see adc_read_vrefint). Write both slots,
    // JSQ1 and JSQ4, so it cannot matter.
    // Channel 6 is PA6, the bus divider: 11:1 on the 24 V board.
    mem_st(adc1_base + adc_jsqr, (@as(u32, 6) << 15) | 6);
    adc.SR.* = @bitCast(@as(u32, 0));
    adc.CR2.ADON = 1;
}

fn adc3_init() void {
    const adc = cm.ADC3;
    adc.CR1.RES = 0b00;
    adc.CR2.JEXTEN = 0b01;
    adc.CR2.JEXTSEL = 0b0001; // TIM1_TRGO, same trigger as the other two
    adc.CR2.ALIGN = 0;
    adc.SMPR1.SMPx_x = 0b00000_001_001_001_001_001_001_001_001_001;
    adc.SMPR2.SMPx_x = 0b00000_001_001_001_001_001_001_001_001_001;
    // Channel 11 is PC1, phase C current.
    mem_st(adc3_base + adc_jsqr, (@as(u32, 11) << 15) | 11);
    adc.SR.* = @bitCast(@as(u32, 0));
    adc.CR2.ADON = 1;
}

fn adc2_init() void {
    const adc = cm.ADC2;
    adc.CR1.RES = 0b00;
    adc.CR2.JEXTEN = 0b01;
    adc.CR2.JEXTSEL = 0b0001;
    adc.CR2.ALIGN = 0;
    adc.SMPR1.SMPx_x = 0b00000_001_001_001_001_001_001_001_001_001;
    adc.SMPR2.SMPx_x = 0b00000_001_001_001_001_001_001_001_001_001;
    // Channel 10 is PC0, phase B current. Both slots: see adc1_init.
    mem_st(adc2_base + adc_jsqr, (@as(u32, 10) << 15) | 10);
    adc.SR.* = @bitCast(@as(u32, 0));
    adc.CR2.ADON = 1;
}

// ---------------------------------------------------------------------------
// TIM1 (centre aligned, 3 complementary pairs, CC4 interrupt)
// ---------------------------------------------------------------------------

fn adv_tim_init(tim: type, psc: u16, arr: u16) void {
    tim.CR1.ARPE = 1;
    tim.CR1.CMS = 2; // centre aligned, compare flags set while counting up
    tim.CR1.URS = 1;

    tim.CR2.MMS = 0b111;
    tim.EGR.CC4G = 1;
    tim.DIER.CC4IE = 1;

    tim.CCMR1_Output.OC1M = 0b110;
    tim.CCMR1_Output.OC2M = 0b110;
    tim.CCMR2_Output.OC3M = 0b110;
    tim.CCMR2_Output.OC4M = 0b110;
    tim.CCMR1_Output.OC1PE = 1;
    tim.CCMR1_Output.OC2PE = 1;
    tim.CCMR2_Output.OC3PE = 1;
    tim.CCMR2_Output.OC4PE = 1;
    // Both outputs of every half bridge: CCxE (high side) and CCxNE (low
    // side). The DRV8301 runs in 6-PWM mode (control register 1, D3 = 0), so
    // it does not generate the complementary signal itself: with CCxNE left
    // at zero the low side never turns on, no current can flow through the
    // motor (only the body diodes could conduct, which needs ~0.7 V per
    // phase, far above the 0.5 V injection) and the current sense amplifiers
    // just sit at their zero point. Write the whole register at once instead
    // of ORing bits into a non-volatile map.
    mem_st(tim1_base + tim1_ccer, tim1_ccer_both); // CC1E|CC1NE|CC2E|CC2NE|CC3E|CC3NE

    tim.CNT.CNT = 0;
    tim.PSC.PSC = psc;
    tim.ARR.ARR = arr;
    tim.CCR1.CCR1 = arr / 2;
    tim.CCR2.CCR2 = arr / 2;
    tim.CCR3.CCR3 = arr / 2;
    // CC4 also drives T1_TRGO, which is what starts the ADC. It has to fire
    // while the low side is conducting, because that is the only time the shunt
    // in the source of the low side FET carries the phase current - the rest of
    // the period the amplifier output says nothing about the motor.
    //
    // Edge aligned, counting up: the high side conducts from 0 to duty and the
    // low side from duty to the rollover, so the safe window is near the end and
    // wide enough for every duty this code asks for. One count before the
    // rollover was too close: the sample and hold closes 24 ns before the FETs
    // switch again, inside the dead time and the ringing, and what it holds is
    // the commutation rather than the current.
    tim.CCR4.CCR4 = arr - arr / 8;
    tim.BDTR.* = @bitCast(@as(u32, 0b0_1_0_0_0_0_00_00011001));

    tim.SR.* = @bitCast(@as(u32, 0));
    tim.EGR.UG = 1;
    tim.BDTR.MOE = 1;
}

fn adv_tim_set_duty(tim: type, a_cnt: u16, b_cnt: u16, c_cnt: u16) void {
    tim.CCR1.CCR1 = a_cnt;
    tim.CCR2.CCR2 = b_cnt;
    tim.CCR3.CCR3 = c_cnt;
}

// ---------------------------------------------------------------------------
// USART
// ---------------------------------------------------------------------------
