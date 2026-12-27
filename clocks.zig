//! Clock tree + delays, shared by the firmware, the probe and the fault report.
//!
//! All register access is done with raw volatile u32 reads and writes. This is
//! not cosmetic: the generated register map (f405_2.zig) has no volatile
//! qualifiers, so `while (RCC.CR.HSERDY == 0) {}` was compiled into "read CR
//! once, before writing HSEON, then loop" - the ready flags were read from a
//! stale snapshot and the firmware concluded that the crystal and the PLL had
//! failed even when they had not.
//!
//! Everything here is also bounded: a crystal that does not start or a PLL that
//! does not lock does not hang the firmware, it just records the fallback.
//!
//! Target: HSE 8 MHz -> PLL (M=8, N=336, P=2) -> 168 MHz,
//!         PPRE1 = PPRE2 = /4 -> APB1 = APB2 = 42 MHz, TIM1 clock = 84 MHz.

const RCC_CR: usize = 0x40023800;
const RCC_PLLCFGR: usize = 0x40023804;
const RCC_CFGR: usize = 0x40023808;
const RCC_APB1ENR: usize = 0x40023840;
const FLASH_ACR: usize = 0x40023C00;

// RCC_CR bits
const HSION: u32 = 1 << 0;
const HSIRDY: u32 = 1 << 1;
const HSEON: u32 = 1 << 16;
const HSERDY: u32 = 1 << 17;
const PLLON: u32 = 1 << 24;
const PLLRDY: u32 = 1 << 25;

// RCC_CFGR bits
const SW: u32 = 0b11;
const SWS: u32 = 0b11 << 2;

pub const Source = enum {
    /// 168 MHz from the HSE crystal.
    hse,
    /// 168 MHz from the PLL fed by HSI - the crystal did not start.
    hsi_pll,
    /// PLL never became the system clock, the core runs from HSI at 16 MHz.
    hsi_direct,
};

pub var sysclk_hz: f32 = 16e6;
pub var source: Source = .hsi_direct;

fn ld(addr: usize) u32 {
    return @as(*volatile u32, @ptrFromInt(addr)).*;
}

fn st(addr: usize, value: u32) void {
    @as(*volatile u32, @ptrFromInt(addr)).* = value;
}

fn set_bits(addr: usize, mask: u32) void {
    st(addr, ld(addr) | mask);
}

fn clr_bits(addr: usize, mask: u32) void {
    st(addr, ld(addr) & ~mask);
}

/// Wait until (reg & mask) == value. Returns false on timeout.
fn wait_bits(addr: usize, mask: u32, value: u32, iterations: u32) bool {
    var t: u32 = iterations;
    while (ld(addr) & mask != value) {
        t -= 1;
        if (t == 0) return false;
    }
    return true;
}

pub fn name() []const u8 {
    return switch (source) {
        .hse => "HSE 8 MHz",
        .hsi_pll => "HSI 16 MHz (HSE FAILED)",
        .hsi_direct => "HSI 16 MHz direct (PLL FAILED)",
    };
}

/// Divisors as described in RM0090, RCC_CFGR.
const hpre_div = [16]u32{ 1, 1, 1, 1, 1, 1, 1, 1, 2, 4, 8, 16, 64, 128, 256, 512 };
const ppre_div = [8]u32{ 1, 1, 1, 1, 2, 4, 8, 16 };

fn hclk_div(cfgr: u32) u32 {
    return hpre_div[@intCast((cfgr >> 4) & 0xF)];
}

/// APB1 clock (USART2 baud base).
pub fn apb1_hz() f32 {
    const cfgr = ld(RCC_CFGR);
    const hclk = sysclk_hz / @as(f32, @floatFromInt(hclk_div(cfgr)));
    return hclk / @as(f32, @floatFromInt(ppre_div[@intCast((cfgr >> 10) & 0b111)]));
}

/// TIM1 clock: on APB2, and the timer clock is 2 x PCLK2 unless the APB2
/// prescaler is 1.
pub fn timer1_hz() f32 {
    const cfgr = ld(RCC_CFGR);
    const hclk = sysclk_hz / @as(f32, @floatFromInt(hclk_div(cfgr)));
    const div = ppre_div[@intCast((cfgr >> 14) & 0b111)];
    const pclk2 = hclk / @as(f32, @floatFromInt(div));
    return if (div == 1) pclk2 else pclk2 * 2.0;
}

pub fn init() void {
    // --- run from HSI while the PLL is reconfigured ----------------------
    set_bits(RCC_CR, HSION);
    _ = wait_bits(RCC_CR, HSIRDY, HSIRDY, 200_000);

    clr_bits(RCC_CFGR, SW);
    _ = wait_bits(RCC_CFGR, SWS, 0, 200_000);

    clr_bits(RCC_CR, PLLON);
    _ = wait_bits(RCC_CR, PLLRDY, 0, 200_000);

    set_bits(RCC_APB1ENR, 1 << 28); // PWREN

    // 5 wait states + prefetch + I-cache + D-cache (168 MHz needs 5)
    st(FLASH_ACR, 5 | (1 << 8) | (1 << 9) | (1 << 10));

    // AHB = /1, APB1 = APB2 = /4
    var cfgr = ld(RCC_CFGR);
    cfgr &= ~(@as(u32, 0xF) << 4);
    cfgr &= ~(@as(u32, 0b111) << 10);
    cfgr &= ~(@as(u32, 0b111) << 14);
    cfgr |= @as(u32, 0b101) << 10; // APB1 = HCLK / 4
    cfgr |= @as(u32, 0b101) << 14; // APB2 = HCLK / 4
    st(RCC_CFGR, cfgr);

    // --- HSE, with a timeout --------------------------------------------
    set_bits(RCC_CR, HSEON);
    const hse_ok = wait_bits(RCC_CR, HSERDY, HSERDY, 2_000_000);

    // --- PLL: VCO in 1 MHz, VCO 336 MHz, /2 = 168 MHz, /7 = 48 MHz ------
    const m: u32 = if (hse_ok) 8 else 16;
    const n: u32 = 336;
    const q: u32 = 7;
    st(RCC_PLLCFGR, m | (n << 6) | (0 << 16) | (@as(u32, if (hse_ok) 1 else 0) << 22) | (q << 24));

    set_bits(RCC_CR, PLLON);
    const pll_ok = wait_bits(RCC_CR, PLLRDY, PLLRDY, 2_000_000);

    if (pll_ok) {
        clr_bits(RCC_CFGR, SW);
        set_bits(RCC_CFGR, 0b10); // SW = PLL
        if (wait_bits(RCC_CFGR, SWS, 0b10 << 2, 2_000_000)) {
            sysclk_hz = 168e6;
            source = if (hse_ok) .hse else .hsi_pll;
            return;
        }
    }

    // PLL did not take over: stay on HSI (16 MHz, APB1 = 4 MHz).
    sysclk_hz = 16e6;
    source = .hsi_direct;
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
