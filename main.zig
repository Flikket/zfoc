const cm = @import("f405_2.zig");
const std = @import("std");
comptime {
    _ = cm;
}

pub fn main() !void {
    init();

    @as(*u32, @ptrFromInt(0xE000ED88)).* |= 0x00F00000; // FPU Enable
    @as(*u32, @ptrFromInt(0xE000E100)).* |= 1 << 27; // TIM1CC_IRQ Enable
    @as(*u32, @ptrFromInt(0xE000E408)).* |= 2 << 28; // TIM1CC_IRQ Set priority

    cm.RCC.AHB1ENR.GPIOAEN = 1;
    cm.RCC.AHB1ENR.GPIOBEN = 1;
    cm.RCC.AHB1ENR.GPIOCEN = 1;
    cm.RCC.AHB1ENR.GPIODEN = 1;
    cm.RCC.APB1ENR.USART2EN = 1;
    cm.RCC.APB1ENR.SPI3EN = 1;
    cm.RCC.APB2ENR.TIM1EN = 1;
    cm.RCC.APB2ENR.ADC1EN = 1;
    cm.RCC.APB2ENR.ADC2EN = 1;

    cm.GPIOA.MODER.MODER0 = 1;
    cm.GPIOB.MODER.MODER12 = 1;
    cm.GPIOB.MODER.MODER2 = 1;
    cm.GPIOD.MODER.MODER2 = 0;

    // USART2 Init
    cm.GPIOA.MODER.MODER2 = 0b10;
    cm.GPIOA.MODER.MODER3 = 0b10;
    cm.GPIOA.AFRL.AFRL2 = 7;
    cm.GPIOA.AFRL.AFRL3 = 7;
    usart_init(cm.USART2, 42e+6, 115200);

    // SPI3 init
    cm.GPIOC.MODER.MODER10 = 0b10;
    cm.GPIOC.MODER.MODER11 = 0b10;
    cm.GPIOC.MODER.MODER12 = 0b10;
    cm.GPIOC.MODER.MODER13 = 0b01;
    cm.GPIOB.OSPEEDR.OSPEEDR10 = 3;
    cm.GPIOB.OSPEEDR.OSPEEDR11 = 3;
    cm.GPIOB.OSPEEDR.OSPEEDR12 = 3;
    cm.GPIOB.OSPEEDR.OSPEEDR13 = 3;
    cm.GPIOC.ODR.ODR13 = 1;
    cm.GPIOC.AFRH.AFRH10 = 6;
    cm.GPIOC.AFRH.AFRH11 = 6;
    cm.GPIOC.AFRH.AFRH12 = 6;
    spi_init(cm.SPI3);

    // ADC1 Init
    cm.GPIOC.MODER.MODER0 = 0b11;
    cm.GPIOC.PUPDR.PUPDR0 = 0b00;
    adc1_init();

    // ADC2 Init
    cm.GPIOC.MODER.MODER1 = 0b11;
    cm.GPIOC.PUPDR.PUPDR1 = 0b00;
    adc2_init();

    // TIM1 Init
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
    //pwm_init();
    cm.RCC.APB2RSTR.TIM1RST = 1;
    cm.RCC.APB2RSTR.TIM1RST = 0;
    adv_tim_init(cm.TIM1, 0, 2100 - 1);

    cm.GPIOB.ODR.ODR2 = 1;
    var utxb: [1000]u8 = @splat(0);

    //_ = (drv8301_cmd{ .rw = .write, .addr = 2, .data = 0b00101110010 }).transmit();
    // = (drv8301_cmd{ .rw = .write, .addr = 3, .data = 0b00000001000 }).transmit();
    //cm.GPIOB.ODR.ODR2 = 0;
    //_ = spi_transmit(cm.SPI3, 0b0_010_00101110010);
    //cm.GPIOB.ODR.ODR2 = 1;
    //_ = (drv8301_cmd{ .rw = .read, .addr = 1, .data = 0 }).transmit();

    //while (true) {}

    //_ = (drv8301_cmd{ .rw = .write, .addr = 3, .data = 1 }).transmit();

    // DRV8301 Enable + Init
    cm.GPIOB.ODR.ODR12 = 1;
    for (0..100000) |_| {}
    _ = drv8301_cmd.transmit(0b0_0010_00101111010);
    _ = drv8301_cmd.transmit(0b0_0011_00000001000);
    cm.TIM1.CR1.CEN = 1;

    while (true) {
        //usart_transmit(cm.USART2, try std.fmt.bufPrint(&utxb, "spi3-sr: [{any}]\n", .{cm.SPI3.SR}));
        //usart_transmit(cm.USART2, try std.fmt.bufPrint(&utxb, "sr1: [{X}]\n", .{(drv8301_cmd{ .rw = .read, .addr = 0, .data = 0 }).transmit()}));
        //usart_transmit(cm.USART2, try std.fmt.bufPrint(&utxb, "sr1: [{X}]\n", .{drv8301_cmd.transmit(0b1_0000_00000000001)}));
        //usart_transmit(cm.USART2, try std.fmt.bufPrint(&utxb, "sr2: [{X}]\n", .{drv8301_cmd.transmit(0b1_0001_00000000010)}));
        //usart_transmit(cm.USART2, try std.fmt.bufPrint(&utxb, "cr1: [{X}]\n", .{drv8301_cmd.transmit(0b1_0010_00000000011)}));
        //usart_transmit(cm.USART2, try std.fmt.bufPrint(&utxb, "cr2: [{X}]\n", .{drv8301_cmd.transmit(0b1_0011_00000000100)}));
        //usart_transmit(cm.USART2, try std.fmt.bufPrint(&utxb, "cr1: [{X}]\n", .{(drv8301_cmd{ .rw = .read, .addr = 2, .data = 0 }).transmit()}));
        //usart_transmit(cm.USART2, try std.fmt.bufPrint(&utxb, "cr2: [{X}]\n", .{(drv8301_cmd{ .rw = .read, .addr = 3, .data = 0 }).transmit()}));
        //usart_transmit(cm.USART2, try std.fmt.bufPrint(&utxb, "nfault: [{X}]\n\n", .{cm.GPIOD.IDR.IDR2}));
        //usart_transmit(cm.USART2, try std.fmt.bufPrint(&utxb, "GATE_EN: [{X}]\n\n", .{cm.GPIOB.ODR.ODR12}));
        //usart_transmit(cm.USART2, try std.fmt.bufPrint(&utxb, "TIM1: [{any} {any} {any}]\n\n", .{ cm.TIM1.CNT.CNT, cm.TIM1.ARR.ARR, cm.TIM1.SR }));
        //var delay: u32 = 10000;

        while (phase < std.math.pi * 2 * 6) {
            //const a_duty, const b_duty, const c_duty = spwm(phase, 0.1, cm.TIM1.ARR.ARR);
            //_ = svpwm(.{ 1, 2, 3 }, 123, 444);

            //usart_transmit(cm.USART2, try std.fmt.bufPrint(&utxb, "{}\t{}\t{}\n", .{ cm.TIM1.CCR1.CCR1, cm.TIM1.CCR2.CCR2, cm.TIM1.CCR3.CCR3 }));
            //usart_transmit(cm.USART2, try std.fmt.bufPrint(&utxb, "{}\n", .{@as(i32, @round(e * 1000))}));
            //usart_transmit(cm.USART2, try std.fmt.bufPrint(&utxb, "angle: {}\n", .{@as(i32, @round(phase * 180.0 / std.math.pi))}));
            //usart_transmit(cm.USART2, try std.fmt.bufPrint(&utxb, "{}\t{}\n", .{ adc1_read(), adc2_read() }));
            //phase += @as(f32, 4.0 * std.math.pi / 180.0);

            for (0..5000) |_| {}
            //delay -= 100;
        }
        cm.GPIOB.ODR.ODR12 = 0;
        while (true) {}

        for (0..1000000) |_| {}

        while (phase > 0) {
            const a_duty, const b_duty, const c_duty = spwm(phase, 0.1, cm.TIM1.ARR.ARR);
            adv_tim_set_duty(cm.TIM1, a_duty, b_duty, c_duty);
            //usart_transmit(cm.USART2, try std.fmt.bufPrint(&utxb, "a: {} b: {} c: {}\n", .{ a_duty, b_duty, c_duty }));
            //usart_transmit(cm.USART2, try std.fmt.bufPrint(&utxb, "angle: {}\n", .{@as(i32, @round(phase * 180.0 / std.math.pi))}));
            usart_transmit(cm.USART2, try std.fmt.bufPrint(&utxb, "{}\t{}\n", .{ adc1_read(), adc2_read() }));
            phase -= @as(f32, 8.0 * std.math.pi / 180.0);

            for (0..10000) |_| {}
            //delay -= 100;
        }

        cm.TIM1.CR1.CEN = 0;
        while (true) {}
    }
}

var phase: f32 = 0;
var dv: f32 = 0;
var qv: f32 = 0;
const v_inj = 1;
var inj_dir: enum(u1) { add, sub } = .add;
var iq_hf: f32 = 0;
var id_hf: f32 = 0;
var e: f32 = 0;
//40khz irq
const state = struct {
    var count: usize = 0;
    var lpf_d: iir_filter = .init(150, 5000);
    var lpf_q: iir_filter = .init(150, 5000);
    var lpf_e: iir_filter = .init(50, 5000);
    var pi_di: pi_reg = .init(0.03, 1, 1.0 / 5000.0);
    var pi_qi: pi_reg = .init(0.03, 1, 1.0 / 5000.0);
};
var pbuf: [100]u8 = @splat(0);
pub fn tim1cc_handler() void {
    if (cm.TIM1.SR.CC4IF == 1) {
        cm.TIM1.SR.CC4IF = 0;
        state.count += 1;
        state.count = state.count % 256;

        if (state.count % 8 == 0) {
            const va: f32 = 3.3 * (@as(f32, @floatFromInt(adc1_read())) / 4096.0);
            const vb: f32 = 3.3 * (@as(f32, @floatFromInt(adc2_read())) / 4096.0);
            const ia = (va - 0.85) / (40.0 * 0.0005);
            const ib = (vb - 0.85) / (40.0 * 0.0005);
            const d, const q = park(clarkeAB(.{ ia, ib }), phase);
            const dv_filtered = state.lpf_d.update(d);
            const qv_filtered = state.lpf_q.update(q);

            dv = state.pi_di.update(0.0 - dv_filtered);
            qv = state.pi_di.update(5.0 - qv_filtered);

            iq_hf = ia;
            id_hf = ib;
            //e = switch (inj_dir) {
            //    .add => state.lpf_e.update(iq_hf),
            //    .sub => state.lpf_e.update(-iq_hf),
            //};
        }
        if (state.count % 32 == 0) usart_transmit(cm.USART2, std.fmt.bufPrint(&pbuf, "{}\t{}\n", .{ @as(i32, @round(iq_hf * 1000)), @as(i32, @round(id_hf * 1000)) }) catch "");
        if (state.count % 32 == 0) {
            inj_dir = @enumFromInt(1 - @intFromEnum(inj_dir));
        }

        if (state.count % 2 == 0) {
            dv = 0;
            qv = 5;
            const d_inj = switch (inj_dir) {
                .add => dv + v_inj,
                .sub => dv - v_inj,
            };
            dv = 0;
            const a_duty, const b_duty, const c_duty = svpwm(inv_clarke(inv_park(.{ d_inj, qv }, phase)), 20.0, cm.TIM1.ARR.ARR);
            adv_tim_set_duty(cm.TIM1, a_duty, b_duty, c_duty);
        }

        phase += @as(f32, 0.1 * std.math.pi / 180.0);
    }
}

const drv8301_cmd = packed struct(u16) {
    rw: enum(u1) { read = 1, write = 0 },
    addr: u4,
    data: u11,

    pub fn transmit(frame: u16) u16 {
        cm.GPIOC.BSRR.BR13 = 1;
        //const frame: u16 = 0b1001100000000000;
        _ = spi_transmit(cm.SPI3, frame);
        cm.GPIOC.BSRR.BS13 = 1;
        cm.GPIOC.BSRR.BR13 = 1;
        const x = spi_transmit(cm.SPI3, 0xFFFF);
        cm.GPIOC.BSRR.BS13 = 1;

        //cm.GPIOC.BSRR.BR13 = 1;
        //const y = spi_transmit(cm.SPI3, frame);
        //cm.GPIOC.BSRR.BS13 = 1;
        //_ = y;
        return x;
    }
};

const iir_filter = struct {
    y: f32,
    a: f32,

    fn init(cutoff_hz: f32, sample_hz: f32) @This() {
        return .{
            .y = 0.0,
            .a = 1.0 - @exp(-2.0 * std.math.pi * cutoff_hz / sample_hz),
        };
    }

    fn update(self: *@This(), input: f32) f32 {
        self.y += self.a * (input - self.y);
        return self.y;
    }
};

const pi_reg = struct {
    kp: f32,
    ki: f32,
    dt: f32,
    integral: f32,

    fn init(kp: f32, ki: f32, dt: f32) @This() {
        return .{ .kp = kp, .ki = ki, .dt = dt, .integral = 0.0 };
    }

    fn update(self: *@This(), err: f32) f32 {
        self.integral = err * self.dt;
        const output = self.kp * err + self.ki * self.integral;
        return output;
    }
};

const vec2 = @Vector(2, f32);
const vec3 = @Vector(3, f32);

fn clarkeAB(AB: vec2) vec2 {
    const A, const B = AB;
    return .{ A, (1.0 / @sqrt(3.0)) * (A + 2.0 * B) };
}

fn clarkeAC(AC: vec2) vec2 {
    return clarkeAB(.{ AC[0], -AC[0] - AC[1] });
}

fn clarkeBC(BC: vec2) vec2 {
    return clarkeAB(.{ -BC[0] - BC[1], BC[0] });
}

fn inv_clarke(ab: vec2) vec3 {
    const a, const b = ab;
    const B = (-0.5) * a + (@sqrt(3.0) / 2.0) * b;
    const C = (-0.5) * a - (@sqrt(3.0) / 2.0) * b;
    return .{ a, B, C };
}

fn park(ab: vec2, theta: f32) vec2 {
    const a, const b = ab;
    const st: f32 = @sin(theta);
    const ct: f32 = @cos(theta);
    return .{ (b * st + a * ct), (b * ct - a * st) };
}

fn inv_park(dq: vec2, theta: f32) vec2 {
    const d, const q = dq;
    const st, const ct = .{ @sin(theta), @cos(theta) };
    return .{ (d * ct - q * st), (d * st + q * ct) };
}

fn svpwm(ABC: vec3, vdc: f32, mul: u16) @Vector(3, u16) {
    const common = (@reduce(.Max, ABC) + @reduce(.Min, ABC)) * (-0.5);
    const duties = std.math.clamp(
        @mulAdd(vec3, ABC + @as(vec3, @splat(common)), @splat(1 / vdc), @splat(0.5)),
        @as(vec3, @splat(0.0)),
        @as(vec3, @splat(1.0)),
    );
    return @round(@as(vec3, @splat(@floatFromInt(mul))) * duties);
}

fn _svpwm(ABC: vec3, vdc: f32) vec3 {
    const A, const B, const C = ABC;
    const inv_vdc = 1 / vdc;

    const max = @max(A, B, C);
    const min = @min(A, B, C);
    const common = (-0.5) * (max + min);

    return .{
        @min(@max(0.5 + inv_vdc * (A + common), 0.0), 1.0),
        @min(@max(0.5 + inv_vdc * (B + common), 0.0), 1.0),
        @min(@max(0.5 + inv_vdc * (C + common), 0.0), 1.0),
    };
}

fn spwm(theta: f32, mod: f32, mul: u16) @Vector(3, u16) {
    const offset_sin: comptime_float = @sin(2.0 * std.math.pi / 3.0);
    const offset_cos: comptime_float = @cos(2.0 * std.math.pi / 3.0);

    const phase_sin: f32 = @sin(theta);
    const phase_cos: f32 = @cos(theta);

    const spco = phase_sin * offset_cos;
    const cpso = phase_cos * offset_sin;

    const a_up = phase_sin * mod * 0.5 + 0.5;
    const b_up = (spco + cpso) * mod * 0.5 + 0.5;
    const c_up = (spco - cpso) * mod * 0.5 + 0.5;

    return .{
        @round(mul * a_up),
        @round(mul * b_up),
        @round(mul * c_up),
    };
}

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

fn adv_tim_init(tim: type, psc: u16, arr: u16) void {
    //var buf: [500]u8 = @splat(0);
    tim.CR1.ARPE = 1;
    tim.CR1.CMS = 2;
    tim.CR1.URS = 1;

    tim.CR2.MMS = 0b111;
    tim.EGR.CC4G = 1;
    tim.DIER.CC4IE = 1;

    tim.CCMR1_Output.OC1M = 0b110;
    tim.CCMR1_Output.OC2M = 0b110;
    tim.CCMR2_Output.OC3M = 0b110;
    tim.CCMR2_Output.OC3M = 0b110;
    tim.CCMR2_Output.OC4M = 0b110;
    tim.CCMR1_Output.OC1PE = 1;
    tim.CCMR1_Output.OC2PE = 1;
    tim.CCMR2_Output.OC3PE = 1;
    tim.CCMR2_Output.OC4PE = 1;
    tim.CCER.CC1E = 1;
    //tim.CCER.CC1NE = 1;
    tim.CCER.CC2E = 1;
    //tim.CCER.CC2NE = 1;
    tim.CCER.CC3E = 1;
    //tim.CCER.CC3NE = 1;
    //tim.CCER.CC4E = 1;
    tim.CNT.CNT = 0;
    tim.PSC.PSC = psc;
    tim.ARR.ARR = arr;
    tim.CCR1.CCR1 = 0;
    tim.CCR2.CCR2 = 0;
    tim.CCR3.CCR3 = 0;
    tim.CCR4.CCR4 = arr - 1;
    tim.BDTR.* = @bitCast(@as(u32, 0b0_1_0_0_0_0_00_00011001));

    //usart_transmit(cm.USART2, std.fmt.bufPrint(&buf, "TIM1+Init BDTR: [{any}]\n\n", .{cm.TIM1.BDTR}) catch "err!\n\n");
    tim.SR.* = @bitCast(@as(u32, 0));
    tim.EGR.UG = 1;

    tim.BDTR.MOE = 1;
    //usart_transmit(cm.USART2, std.fmt.bufPrint(&buf, "TIM1+Init SR: [{any}]\n\n", .{cm.TIM1.SR}) catch "err!\n\n");
    //usart_transmit(cm.USART2, std.fmt.bufPrint(&buf, "TIM1+Init BDTR: [{any}]\n\n", .{cm.TIM1.BDTR}) catch "err!\n\n");
}

fn adv_tim_set_duty(tim: type, a_cnt: u16, b_cnt: u16, c_cnt: u16) void {
    tim.CCR1.CCR1 = a_cnt;
    tim.CCR2.CCR2 = b_cnt;
    tim.CCR3.CCR3 = c_cnt;
}

fn spi_init(spi: type) void {
    spi.CR1.* = @bitCast(@as(u32, 0));
    spi.CR2.* = @bitCast(@as(u32, 0));
    spi.CR1.BR = 0b101;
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

fn init() void {
    // 168 Mhz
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
