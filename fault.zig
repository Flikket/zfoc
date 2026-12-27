//! Last-resort fault reporter.
//!
//! A Cortex-M4 with a null/looping HardFault handler that faults before it has
//! printed anything is a silent board: no output, no clue, "the flash worked,
//! nothing happens". This handler prints the fault status registers over
//! USART2 instead.
//!
//! Deliberately self-contained: raw register addresses, no @import of the
//! register map, no std.fmt, no floats except the APB1 estimate for the baud
//! rate (the system clock is reconstructed from RCC->CFGR, because the fault may
//! have happened before or after the clock setup).
//!
//! Reading the report:
//!   cfsr bit 16 UNDEFINSTR, 17 INVSTATE, 18 INVPC, 19 NOCP (FPU/coprocessor
//!   accessed while disabled), 24 UNALIGNED, 25 DIVBYZERO,
//!   bits 0..7 MemManage (8 IMPRECISERR = BusFault, 9 PRECISERR, 10 IBUSERR).
//!   hfsr bit 1 VECTTBL (bad vector), bit 30 FORCED (escalated to hard fault),
//!   bit 31 DEBUGEVT.

const usart_sr = 0x40004400; // USART2
const usart_dr = 0x40004404;
const usart_brr = 0x40004408;
const usart_cr1 = 0x4000440C;

const rcc_ahb1enr = 0x40023830;
const rcc_apb1enr = 0x40023840;
const rcc_cfgr = 0x40023808;
const rcc_pllcfgr = 0x40023804;

const gpioa_moder = 0x40020000;
const gpioa_afrl = 0x40020020;

const cfsr_addr = 0xE000ED28;
const hfsr_addr = 0xE000ED2C;
const mmfar_addr = 0xE000ED34;
const bfar_addr = 0xE000ED38;

fn ld(addr: usize) u32 {
    return @as(*volatile u32, @ptrFromInt(addr)).*;
}

fn st(addr: usize, value: u32) void {
    @as(*volatile u32, @ptrFromInt(addr)).* = value;
}

/// Estimated system clock, used only to pace the output.
var sysclk_est: u32 = 16_000_000;

fn delay_char() void {
    // one character time at 115200 baud is ~87 us, use ~120 us; the loop below
    // runs about 4 cycles per iteration
    var n: u32 = (sysclk_est / 4_000_000) * 120;
    while (n > 0) : (n -= 1) {
        @as(*volatile u32, @ptrFromInt(0x2001FFFC)).* = n; // scrub RAM, cannot be optimised away
    }
}

/// No status-flag polling: a fault report has to appear even if the USART is in
/// a state where TXE never sets.
fn putc(ch: u8) void {
    st(usart_dr, ch);
    delay_char();
}

fn puts(s: []const u8) void {
    for (s) |ch| putc(ch);
}

fn put_hex(label: []const u8, value: u32) void {
    puts(label);
    var shift: u5 = 28;
    var started = false;
    while (true) {
        const nib: u8 = @intCast((value >> shift) & 0xF);
        if (nib != 0 or started or shift == 0) {
            started = true;
            putc(if (nib < 10) '0' + nib else 'A' + (nib - 10));
        }
        if (shift == 0) break;
        shift -= 4;
    }
    puts("\r\n");
}

/// System clock as configured right now (USART2 baud base is derived from it).
fn sysclk_hz() u32 {
    const cfgr = ld(rcc_cfgr);
    const sws = (cfgr >> 2) & 0b11;
    var sysclk: u32 = 16_000_000;
    switch (sws) {
        0b00 => sysclk = 16_000_000, // HSI
        0b01 => sysclk = 8_000_000, // HSE (assumed 8 MHz)
        0b10 => { // PLL
            const p = ld(rcc_pllcfgr);
            const m = p & 0x3F;
            const n = (p >> 6) & 0x1FF;
            const pd = ((p >> 16) & 0b11) * 2 + 2;
            const src: u32 = if ((p >> 22) & 1 == 1) 8_000_000 else 16_000_000;
            if (m != 0 and pd != 0) sysclk = src / m * n / pd;
        },
        else => sysclk = 16_000_000,
    }
    return sysclk;
}

fn apb1_hz() u32 {
    const cfgr = ld(rcc_cfgr);
    const hpre_div = [16]u32{ 1, 1, 1, 1, 1, 1, 1, 1, 2, 4, 8, 16, 64, 128, 256, 512 };
    const ppre_div = [8]u32{ 1, 1, 1, 1, 2, 4, 8, 16 };
    const hclk = sysclk_hz() / hpre_div[@intCast((cfgr >> 4) & 0xF)];
    return hclk / ppre_div[@intCast((cfgr >> 10) & 0x7)];
}

pub fn handler() void {
    sysclk_est = sysclk_hz();

    // Bring USART2 up regardless of what state the firmware was in.
    st(rcc_ahb1enr, ld(rcc_ahb1enr) | (1 << 0)); // GPIOA
    st(rcc_apb1enr, ld(rcc_apb1enr) | (1 << 17)); // USART2
    st(gpioa_moder, (ld(gpioa_moder) & ~@as(u32, 0b1111 << 4)) | (0b1010 << 4)); // PA2/PA3 = AF
    st(gpioa_afrl, (ld(gpioa_afrl) & ~@as(u32, 0xFF << 8)) | (7 << 8) | (7 << 12));

    const div = apb1_hz() / 115200; // integer USARTDIV, good enough for a report
    if (div >= 16) st(usart_brr, div);
    st(usart_cr1, (1 << 3) | (1 << 2) | (1 << 13)); // TE | RE | UE

    puts("\r\n\r\n*** HARD FAULT ***\r\n");

    const cfsr = ld(cfsr_addr);
    const hfsr = ld(hfsr_addr);
    put_hex("cfsr  ", cfsr);
    put_hex("hfsr  ", hfsr);
    put_hex("mmfar ", ld(mmfar_addr));
    put_hex("bfar  ", ld(bfar_addr));
    put_hex("apb1  ", apb1_hz());

    if (cfsr & (1 << 19) != 0) puts("cause: NOCP - coprocessor (FPU) used while disabled\r\n");
    if (cfsr & (1 << 16) != 0) puts("cause: UNDEFINSTR\r\n");
    if (cfsr & (1 << 17) != 0) puts("cause: INVSTATE\r\n");
    if (cfsr & (1 << 18) != 0) puts("cause: INVPC\r\n");
    if (cfsr & (1 << 24) != 0) puts("cause: UNALIGNED\r\n");
    if (cfsr & (1 << 25) != 0) puts("cause: DIVBYZERO\r\n");
    if (cfsr & (1 << 10) != 0) puts("cause: IBUSERR\r\n");
    if (cfsr & (1 << 9) != 0) puts("cause: PRECISERR (see bfar)\r\n");
    if (hfsr & (1 << 1) != 0) puts("cause: VECTTBL - bad vector table entry\r\n");
    puts("*** halted, reset the board ***\r\n");
    while (true) {}
}
