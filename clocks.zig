//! Clock tree + delays, shared by the firmware and the uart probe.
//!
//! Everything here is bounded: a crystal that does not start or a PLL that does
//! not lock must not hang the firmware before it has said anything over UART.
//! Instead the code falls back to HSI and records what happened, and the caller
//! prints it.
//!
//! Target: HSE 8 MHz -> PLL (M=8, N=336, P=2) -> 168 MHz,
//!         PPRE1 = PPRE2 = /4 -> APB1 = APB2 = 42 MHz, TIM1 clock = 84 MHz.

const cm = @import("f405_2.zig");

pub const Source = enum {
    hse,
    /// HSE did not start in time, PLL is fed from the 16 MHz HSI instead.
    hsi_pll,
    /// PLL never became the system clock, the core runs from HSI at 16 MHz.
    hsi_direct,
};

pub var sysclk_hz: f32 = 16e6;
pub var source: Source = .hsi_direct;

/// PPRE1 = /4, so the APB1 clock (USART2 baud base) is a quarter of SYSCLK.
pub fn apb1_hz() f32 {
    return sysclk_hz / 4.0;
}

pub fn name() []const u8 {
    return switch (source) {
        .hse => "HSE 8 MHz",
        .hsi_pll => "HSI 16 MHz (HSE FAILED)",
        .hsi_direct => "HSI 16 MHz direct (PLL FAILED)",
    };
}

pub fn init() void {
    const rcc = cm.RCC;
    const pllcfgr: *volatile u32 = @ptrFromInt(0x40023804);

    rcc.CR.HSION = 1;
    while (rcc.CR.HSIRDY == 0) {}

    rcc.CFGR.SW1 = 0;
    rcc.CFGR.SW0 = 0;
    while (!(rcc.CFGR.SWS1 == 0 and rcc.CFGR.SWS0 == 0)) {}

    rcc.CR.PLLON = 0;
    while (rcc.CR.PLLRDY != 0) {}

    rcc.APB1ENR.PWREN = 1;

    cm.FLASH.ACR.LATENCY = 5;
    cm.FLASH.ACR.ICEN = 1;
    cm.FLASH.ACR.DCEN = 1;
    cm.FLASH.ACR.PRFTEN = 1;

    rcc.CFGR.HPRE = 0;
    rcc.CFGR.PPRE1 = 0b101;
    rcc.CFGR.PPRE2 = 0b101;

    // --- HSE, with a timeout -------------------------------------------
    rcc.CR.HSEON = 1;
    var t: u32 = 500_000;
    while (rcc.CR.HSERDY == 0) {
        t -= 1;
        if (t == 0) break;
    }
    const hse_ok = rcc.CR.HSERDY == 1;

    // PLL: VCO input 1 MHz (HSE 8 / 8, HSI 16 / 16), VCO 336 MHz, /2 = 168 MHz
    const m: u32 = if (hse_ok) 8 else 16;
    const n: u32 = 336;
    const q: u32 = 7;
    pllcfgr.* = m | (n << 6) | (0 << 16) | (@as(u32, if (hse_ok) 1 else 0) << 22) | (q << 24);

    rcc.CR.PLLON = 1;
    t = 500_000;
    while (rcc.CR.PLLRDY == 0) {
        t -= 1;
        if (t == 0) break;
    }

    if (rcc.CR.PLLRDY == 1) {
        rcc.CFGR.SW1 = 1;
        rcc.CFGR.SW0 = 0;
        t = 500_000;
        while (!(rcc.CFGR.SWS1 == 1 and rcc.CFGR.SWS0 == 0)) {
            t -= 1;
            if (t == 0) break;
        }
    }

    if (rcc.CFGR.SWS1 == 1 and rcc.CFGR.SWS0 == 0) {
        sysclk_hz = 168e6;
        source = if (hse_ok) .hse else .hsi_pll;
    } else {
        // PLL never took over: run from HSI and let the caller complain.
        sysclk_hz = 16e6;
        source = .hsi_direct;
    }
}

// ---------------------------------------------------------------------------
// Delays
// ---------------------------------------------------------------------------

/// Busy wait that the optimizer cannot remove: a plain `for (0..N) |_| {}` is
/// deleted in ReleaseFast. One iteration is ~4 cycles.
var delay_sink: u32 = 0;

pub fn delay_loops(n: u32) void {
    var i: u32 = 0;
    while (i < n) : (i += 1) {
        @as(*volatile u32, &delay_sink).* = i;
    }
}

pub fn delay_ms(ms: u32) void {
    const loops_per_ms: u32 = @intFromFloat(sysclk_hz / 4000.0);
    delay_loops(ms *% loops_per_ms);
}

pub fn delay_us(us: u32) void {
    const loops_per_us: u32 = @intFromFloat(sysclk_hz / 4e6);
    delay_loops(us *% loops_per_us);
}
