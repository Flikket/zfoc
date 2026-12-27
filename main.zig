//! HFI (high frequency injection) position estimation bring-up firmware.
//!
//! Everything that is not needed for the position estimate is switched off:
//! no open loop spinning, no current/torque control. The estimated electrical
//! rotor angle is streamed out on USART2 (115200 8N1, PA2 = TX, PA3 = RX) at
//! 100 Hz:
//!
//!     pos: 123.4 deg  err: -12  hf: 312 mA
//!
//!     pos  - estimated electrical angle, 0.0 .. 359.9 deg
//!     err  - internal PLL error * 1000 (0 when locked, saturates at +-1000)
//!     hf   - amplitude of the injected high frequency current
//!
//! The angle is known modulo 180 deg (see the comment in hfi.zig): rotating
//! the shaft by hand should show a jump at +-180 deg, not a smooth 360.
//!
//! Interesting knobs live in `observer_cfg` below.

const std = @import("std");
const cm = @import("f405_2.zig");
const hfi = @import("hfi.zig");

comptime {
    _ = cm; // pulls in the vector table and reset_handler
}

// ---------------------------------------------------------------------------
// Tunables
// ---------------------------------------------------------------------------

/// TIM1 is centre aligned, PSC = 0, clocked from the 168 MHz APB2 timer
/// clock, so one PWM period (and one control step) is 2*ARR/168e6 ~ 25 us,
/// i.e. 40 kHz.
const pwm_arr: u16 = 2100 - 1;

/// DC bus voltage used to scale the phase voltages into PWM duties [V].
/// The HFI observer does not need it to be exact (it only scales the
/// amplitude of the injected current), but the closer the better.
const vdc: f32 = 20.0;

/// Current sense chain: i = (adc_volts - offset) / (gain * shunt).
const adc_vref: f32 = 3.3;
const adc_full_scale: f32 = 4096.0;
const current_gain: f32 = 40.0; // DRV8301 amplifier gain
const shunt_ohm: f32 = 0.0005; // 0.5 mOhm

const observer_cfg = hfi.Config{
    .sample_hz = 40_000.0,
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

/// UART frame rate = ISR rate / telemetry_div (800 -> 50 Hz with the 40 kHz
/// interrupt, and the long frame still fits in the 115200 baud budget).
const telemetry_div: u32 = 800;

// ---------------------------------------------------------------------------
// Global state (filled by the TIM1 CC interrupt, read by main)
// ---------------------------------------------------------------------------

var observer = hfi.Observer.init(observer_cfg);
var current_offset_v: [2]f32 = .{ 0.85, 0.85 };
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
    var current_offset_counts: [2]u16 = .{ 0, 0 };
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

pub fn main() !void {
    init(); // 168 MHz clock tree

    @as(*u32, @ptrFromInt(0xE000ED88)).* |= 0x00F00000; // FPU enable

    cm.RCC.AHB1ENR.GPIOAEN = 1;
    cm.RCC.AHB1ENR.GPIOBEN = 1;
    cm.RCC.AHB1ENR.GPIOCEN = 1;
    cm.RCC.AHB1ENR.GPIODEN = 1;
    cm.RCC.APB1ENR.USART2EN = 1;
    cm.RCC.APB1ENR.SPI3EN = 1;
    cm.RCC.APB2ENR.TIM1EN = 1;
    cm.RCC.APB2ENR.ADC1EN = 1;
    cm.RCC.APB2ENR.ADC2EN = 1;

    // ADC clock: the register map has no ADCPRE field, so set it raw.
    // PCLK2/4 = 21 MHz (the ADC is specified up to 36 MHz).
    const rcc_cfgr: *volatile u32 = @ptrFromInt(0x40023808);
    rcc_cfgr.* = (rcc_cfgr.* & ~@as(u32, 0b11 << 16)) | (@as(u32, 1) << 16);

    // board specific pins kept from the original firmware: PA0 and PB2 are
    // driven high, PD2 is the DRV8301 nFAULT input
    cm.GPIOA.MODER.MODER0 = 0b01;
    cm.GPIOB.MODER.MODER2 = 0b01;
    cm.GPIOD.MODER.MODER2 = 0b00;
    cm.GPIOB.ODR.ODR2 = 1;

    // USART2 on PA2/PA3
    cm.GPIOA.MODER.MODER2 = 0b10;
    cm.GPIOA.MODER.MODER3 = 0b10;
    cm.GPIOA.AFRL.AFRL2 = 7;
    cm.GPIOA.AFRL.AFRL3 = 7;
    usart_init(cm.USART2, 42e+6, 115200);

    // SPI3 (DRV8301) - PB12 is the enable pin, PC13 the chip select
    cm.GPIOB.MODER.MODER12 = 0b01;
    cm.GPIOC.MODER.MODER10 = 0b10;
    cm.GPIOC.MODER.MODER11 = 0b10;
    cm.GPIOC.MODER.MODER12 = 0b10;
    cm.GPIOC.MODER.MODER13 = 0b01;
    cm.GPIOC.OSPEEDR.OSPEEDR10 = 3;
    cm.GPIOC.OSPEEDR.OSPEEDR11 = 3;
    cm.GPIOC.OSPEEDR.OSPEEDR12 = 3;
    cm.GPIOC.OSPEEDR.OSPEEDR13 = 3;
    cm.GPIOC.ODR.ODR13 = 1;
    cm.GPIOC.AFRH.AFRH10 = 6;
    cm.GPIOC.AFRH.AFRH11 = 6;
    cm.GPIOC.AFRH.AFRH12 = 6;
    spi_init(cm.SPI3);

    // Current sense inputs: PC0 -> ADC1 injected ch10, PC1 -> ADC2 injected ch11
    cm.GPIOC.MODER.MODER0 = 0b11;
    cm.GPIOC.PUPDR.PUPDR0 = 0b00;
    adc1_init();
    cm.GPIOC.MODER.MODER1 = 0b11;
    cm.GPIOC.PUPDR.PUPDR1 = 0b00;
    adc2_init();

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
    cm.TIM1.CR1.CEN = 1; // the ADC is triggered from TIM1 CC3, so start it now

    // --- gate driver is still disabled: first look at the current sense -----
    const calib_pre = calibrate_current_offsets();

    // --- DRV8301: enable + configure (SPI3) --------------------------------
    cm.GPIOB.ODR.ODR12 = 1;
    for (0..100_000) |_| {}
    const sr1 = drv8301_cmd.transmit(0b1_0000_00000000001); // status register 1
    const sr2 = drv8301_cmd.transmit(0b1_0001_00000000010); // status register 2
    _ = drv8301_cmd.transmit(0b0_0010_00101111010); // control register 1
    _ = drv8301_cmd.transmit(0b0_0011_00000001000); // control register 2

    // The amplifiers only settle once the driver is on and the phases are
    // switching (they drive ~50% duty, so there is no motor current), so the
    // offsets that are actually used are measured here, not above.
    for (0..400_000) |_| {}
    const calib_post: [2]u16 = calibrate_current_offsets() orelse calib_pre orelse .{ 0, 0 };

    // --- from here on the HFI observer owns the inverter -------------------
    // TIM1_CC is IRQ 27: NVIC_IPR[27] = 0xE000E400 + 27, bit 27 of ISER0
    @as(*u8, @ptrFromInt(0xE000E41B)).* = 0x20; // priority
    @as(*u32, @ptrFromInt(0xE000E100)).* |= 1 << 27; // enable

    var buf: [256]u8 = @splat(0);
    const pre = calib_pre orelse .{ 0, 0 };
    usart_transmit(cm.USART2, std.fmt.bufPrint(&buf,
        \\
        \\=== zfoc HFI bring-up ===
        \\pwm: arr {d}, vdc {d} V, current {d} x {d} uOhm = {d} mA/count
        \\inject: {d} mV @ {d} Hz, demod lpf {d} Hz
        \\adc offsets: driver off {d}/{d}, driver on {d}/{d} counts ({s})
        \\drv8301: sr1={X} sr2={X}
        \\
    , .{
        pwm_arr,
        @as(u32, @intFromFloat(vdc)),
        @as(u32, @intFromFloat(current_gain)),
        @as(u32, @intFromFloat(shunt_ohm * 1e6)),
        @as(u32, @intFromFloat(1000.0 * adc_vref / adc_full_scale / (current_gain * shunt_ohm))),
        @as(u32, @intFromFloat(observer_cfg.inject_volts * 1000.0)),
        @as(u32, @intFromFloat(observer_cfg.inject_hz)),
        @as(u32, @intFromFloat(observer_cfg.demod_lpf_hz)),
        pre[0],
        pre[1],
        calib_post[0],
        calib_post[1],
        if (calib_pre != null) "ok" else "NO CONVERSION, check the ADC trigger",
        sr1,
        sr2,
    }) catch "");

    // --- telemetry loop ----------------------------------------------------
    var seen: u32 = 0;
    var idle: u32 = 0;
    while (true) {
        const frame = @atomicLoad(u32, &telemetry.frame, .acquire);
        if (frame == seen) {
            idle +%= 1;
            // nothing from the control interrupt: say so once, it is the most
            // likely bring-up failure (no IRQ, no ADC trigger, ...)
            if (idle == 20_000_000)
                usart_transmit(cm.USART2, "no TIM1_CC interrupt / no telemetry\n");
            continue;
        }
        seen = frame;
        idle = 0;

        const deg10 = @atomicLoad(u32, &telemetry.angle_deg10, .monotonic) % 3600;
        const err = @atomicLoad(i32, &telemetry.err_milli, .monotonic);
        const hf_ma = @atomicLoad(u32, &telemetry.hf_ma, .monotonic);
        const ia_ma = @atomicLoad(i32, &telemetry.ia_ma, .monotonic);
        const ib_ma = @atomicLoad(i32, &telemetry.ib_ma, .monotonic);
        const ia_pp = @atomicLoad(u32, &telemetry.ia_pp, .monotonic);
        const ib_pp = @atomicLoad(u32, &telemetry.ib_pp, .monotonic);

        usart_transmit(cm.USART2, std.fmt.bufPrint(&buf,
            "pos: {d}.{d} err: {d} hf: {d} ia: {d} iapp: {d} ib: {d} ibpp: {d}\n",
            .{ deg10 / 10, deg10 % 10, err, hf_ma, ia_ma, ia_pp, ib_ma, ib_pp },
        ) catch "");
    }
}

// ---------------------------------------------------------------------------
// Control interrupt: one call per PWM period (40 kHz)
// ---------------------------------------------------------------------------

pub fn tim1cc_handler() void {
    if (cm.TIM1.SR.CC4IF != 1) return;
    cm.TIM1.SR.CC4IF = 0;

    // measured phase currents (ADC1 -> A, ADC2 -> B)
    const ia = adc_to_amps(adc1_read(), current_offset_v[0]);
    const ib = adc_to_amps(adc2_read(), current_offset_v[1]);

    block.update(ia, ib);

    // HFI observer: infer the rotor position, return the voltages to apply
    const v_abc = observer.step(ia, ib);
    set_duty(hfi.svpwm(v_abc, vdc));

    isr_ticks +%= 1;
    if (isr_ticks % telemetry_div == 0) publish_telemetry(ia, ib);
}

fn publish_telemetry(ia: f32, ib: f32) void {
    // @round is a soft-float call on a Cortex-M4F, x + 0.5 is enough here
    const deg10: u32 = @intFromFloat(observer.angleDeg() * 10.0 + 0.5);
    @atomicStore(u32, &telemetry.angle_deg10, deg10, .monotonic);
    @atomicStore(i32, &telemetry.err_milli, @intFromFloat(observer.err * 1000.0), .monotonic);
    @atomicStore(u32, &telemetry.hf_ma, @intFromFloat(observer.mag * 1000.0 + 0.5), .monotonic);
    @atomicStore(i32, &telemetry.ia_ma, i32_from_milli(ia), .monotonic);
    @atomicStore(i32, &telemetry.ib_ma, i32_from_milli(ib), .monotonic);
    @atomicStore(u32, &telemetry.ia_pp, pp_milli(block.ia_min, block.ia_max), .monotonic);
    @atomicStore(u32, &telemetry.ib_pp, pp_milli(block.ib_min, block.ib_max), .monotonic);
    block.started = false;
    _ = @atomicRmw(u32, &telemetry.frame, .Add, 1, .release);
}

fn i32_from_milli(x: f32) i32 {
    const scaled = x * 1000.0;
    return @intFromFloat(if (scaled >= 0.0) scaled + 0.5 else scaled - 0.5);
}

fn pp_milli(lo: f32, hi: f32) u32 {
    const pp = (hi - lo) * 1000.0;
    return if (pp <= 0.0) 0 else @intFromFloat(pp + 0.5);
}

fn adc_to_amps(count: u16, offset_v: f32) f32 {
    const volts = adc_vref * @as(f32, @floatFromInt(count)) / adc_full_scale;
    return (volts - offset_v) / (current_gain * shunt_ohm);
}

fn set_duty(duties: hfi.vec3) void {
    adv_tim_set_duty(cm.TIM1, duty_count(duties[0]), duty_count(duties[1]), duty_count(duties[2]));
}

fn duty_count(duty: f32) u16 {
    // Keep a couple of counts away from 0% and 100%: the ADC trigger is the
    // CC3 compare event, with a compare value of exactly ARR (100%) or 0 it
    // would never come and adc_read() would block forever.
    const arr: f32 = @floatFromInt(pwm_arr);
    return @intFromFloat(std.math.clamp(duty * arr + 0.5, 2.0, arr - 2.0));
}

/// Average both injected ADC channels and store the result as the
/// zero-current reference. Returns the raw counts, or null if the ADC never
/// converted (wrong trigger, clock, ...).
///
/// Note: the DRV8301 current sense amplifiers do NOT necessarily output their
/// zero-current value while the gate driver is disabled, so this has to be
/// called again once the driver is enabled and switching (with the phases at
/// 50% duty, i.e. zero volts, so no current flows).
fn calibrate_current_offsets() ?[2]u16 {
    const samples = 512;
    var sum: [2]u32 = .{ 0, 0 };
    for (0..samples) |_| {
        const a = adc_read_timeout(cm.ADC1) orelse return null;
        const b = adc_read_timeout(cm.ADC2) orelse return null;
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
    return counts;
}

/// Bounded version of adc_read(): ~1 ms of waiting at 168 MHz.
fn adc_read_timeout(adc: type) ?u16 {
    var timeout: u32 = 40_000;
    while (adc.SR.JEOC == 0) {
        timeout -= 1;
        if (timeout == 0) return null;
    }
    adc.SR.JEOC = 0;
    return adc.JDR1.JDATA;
}

// ---------------------------------------------------------------------------
// DRV8301 (SPI3)
// ---------------------------------------------------------------------------

const drv8301_cmd = packed struct(u16) {
    rw: enum(u1) { read = 1, write = 0 } = .write,
    addr: u4 = 0,
    data: u11 = 0,

    fn transmit(frame: u16) u16 {
        cm.GPIOC.BSRR.BR13 = 1;
        _ = spi_transmit(cm.SPI3, frame);
        cm.GPIOC.BSRR.BS13 = 1;
        cm.GPIOC.BSRR.BR13 = 1;
        const x = spi_transmit(cm.SPI3, 0xFFFF);
        cm.GPIOC.BSRR.BS13 = 1;
        return x;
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

fn spi_transmit(spi: type, tx: u16) u16 {
    while (spi.SR.TXE == 0) {}
    spi.DR.DR = tx;
    while (spi.SR.BSY == 1) {}
    while (spi.SR.RXNE == 0) {}
    return spi.DR.*.DR;
}

// ---------------------------------------------------------------------------
// ADC (injected, hardware triggered by TIM1_CC3, one conversion per PWM
// period in parallel with the PWM ripple peak)
// ---------------------------------------------------------------------------

fn adc1_init() void {
    const adc = cm.ADC1;
    adc.CR1.RES = 0b00;
    adc.CR2.JEXTEN = 0b01;
    adc.CR2.JEXTSEL = 0b0001;
    adc.CR2.ALIGN = 0;
    adc.SMPR1.SMPx_x = 0b00000_001_001_001_001_001_001_001_001_001;
    adc.SMPR2.SMPx_x = 0b00000_001_001_001_001_001_001_001_001_001;
    adc.JSQR.JSQ4 = 10;
    adc.SR.* = @bitCast(@as(u32, 0));
    adc.CR2.ADON = 1;
}

fn adc1_read() u16 {
    const adc = cm.ADC1;
    while (adc.SR.JEOC == 0) {}
    adc.SR.JEOC = 0;
    return adc.JDR1.JDATA;
}

fn adc2_init() void {
    const adc = cm.ADC2;
    adc.CR1.RES = 0b00;
    adc.CR2.JEXTEN = 0b01;
    adc.CR2.JEXTSEL = 0b0001;
    adc.CR2.ALIGN = 0;
    adc.SMPR1.SMPx_x = 0b00000_001_001_001_001_001_001_001_001_001;
    adc.SMPR2.SMPx_x = 0b00000_001_001_001_001_001_001_001_001_001;
    adc.JSQR.JSQ4 = 11;
    adc.SR.* = @bitCast(@as(u32, 0));
    adc.CR2.ADON = 1;
}

fn adc2_read() u16 {
    const adc = cm.ADC2;
    while (adc.SR.JEOC == 0) {}
    adc.SR.JEOC = 0;
    return adc.JDR1.JDATA;
}

// ---------------------------------------------------------------------------
// TIM1 (centre aligned, 3 complementary pairs, CC4 interrupt at 40 kHz)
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
    tim.CCER.CC1E = 1;
    tim.CCER.CC2E = 1;
    tim.CCER.CC3E = 1;

    tim.CNT.CNT = 0;
    tim.PSC.PSC = psc;
    tim.ARR.ARR = arr;
    tim.CCR1.CCR1 = arr / 2;
    tim.CCR2.CCR2 = arr / 2;
    tim.CCR3.CCR3 = arr / 2;
    tim.CCR4.CCR4 = arr - 1;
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

fn usart_init(usart: type, freq_ck: comptime_float, baud: comptime_float) void {
    const brr = freq_ck / baud / 16.0;

    usart.CR1.* = @bitCast(@as(u32, 0));
    usart.CR2.* = @bitCast(@as(u32, 0));
    usart.CR3.* = @bitCast(@as(u32, 0));
    usart.BRR.DIV_Mantissa = @trunc(brr);
    usart.BRR.DIV_Fraction = @round(16 * (brr - @trunc(brr)));
    usart.CR1.RE = 1;
    usart.CR1.TE = 1;
    usart.CR1.UE = 1;
}

fn usart_transmit(usart: type, buf: []const u8) void {
    for (buf) |char| {
        while (usart.SR.TXE == 0) {}
        usart.DR.DR = char;
    }
}

// ---------------------------------------------------------------------------
// Clock tree: HSE 8 MHz -> PLL -> 168 MHz
// ---------------------------------------------------------------------------

fn init() void {
    const m = 8;
    const n = 336;
    const p = 2;
    const q = 7;

    const rcc = cm.RCC;

    rcc.CR.HSION = 1;
    while (rcc.CR.HSIRDY == 0) {}

    rcc.CFGR.SW1 = 0;
    rcc.CFGR.SW0 = 0;
    while (rcc.CFGR.SWS1 != 0 and rcc.CFGR.SWS0 != 0) {}

    rcc.CR.PLLON = 0;
    while (rcc.CR.PLLRDY != 0) {}

    rcc.CR.HSEON = 1;
    while (rcc.CR.HSERDY == 0) {}

    rcc.APB1ENR.PWREN = 1;

    cm.FLASH.ACR.LATENCY = 5;
    cm.FLASH.ACR.ICEN = 1;
    cm.FLASH.ACR.DCEN = 1;
    cm.FLASH.ACR.PRFTEN = 1;

    rcc.CFGR.HPRE = 0;
    rcc.CFGR.PPRE1 = 0b101;
    rcc.CFGR.PPRE2 = 0b101;

    rcc.PLLCFGR.PLLM0 = 1 & (m >> 0);
    rcc.PLLCFGR.PLLM1 = 1 & (m >> 1);
    rcc.PLLCFGR.PLLM2 = 1 & (m >> 2);
    rcc.PLLCFGR.PLLM3 = 1 & (m >> 3);
    rcc.PLLCFGR.PLLM4 = 1 & (m >> 4);
    rcc.PLLCFGR.PLLM5 = 1 & (m >> 5);

    rcc.PLLCFGR.PLLN0 = 1 & (n >> 0);
    rcc.PLLCFGR.PLLN1 = 1 & (n >> 1);
    rcc.PLLCFGR.PLLN2 = 1 & (n >> 2);
    rcc.PLLCFGR.PLLN3 = 1 & (n >> 3);
    rcc.PLLCFGR.PLLN4 = 1 & (n >> 4);
    rcc.PLLCFGR.PLLN5 = 1 & (n >> 5);
    rcc.PLLCFGR.PLLN6 = 1 & (n >> 6);
    rcc.PLLCFGR.PLLN7 = 1 & (n >> 7);
    rcc.PLLCFGR.PLLN8 = 1 & (n >> 8);

    rcc.PLLCFGR.PLLP0 = (((p - 2) / 2) >> 0);
    rcc.PLLCFGR.PLLP1 = (((p - 2) / 2) >> 1);

    rcc.PLLCFGR.PLLQ0 = 1 & (q >> 0);
    rcc.PLLCFGR.PLLQ1 = 1 & (q >> 1);
    rcc.PLLCFGR.PLLQ2 = 1 & (q >> 2);
    rcc.PLLCFGR.PLLQ3 = 1 & (q >> 3);

    rcc.PLLCFGR.PLLSRC = 1;

    rcc.CR.PLLON = 1;
    while (rcc.CR.PLLRDY == 0) {}

    rcc.CFGR.SW1 = 1;
    rcc.CFGR.SW0 = 0;
    while (rcc.CFGR.SWS1 != 1 and rcc.CFGR.SWS0 != 0) {}
}
