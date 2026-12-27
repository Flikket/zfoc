//! Polled USART helpers, shared by the firmware, the probe and the fault
//! reporter.
//!
//! Register access is done with raw volatile u32 reads and writes (not through
//! the generated packed-struct register map) so that
//!   * every flag read is really re-read from the peripheral,
//!   * every store really happens,
//!   * there is no read-modify-write of DR.
//!
//! Two output paths:
//!   write()  - waits for TXE, but with a timeout, so a broken status flag can
//!              never hang the firmware.
//!   blast()  - ignores the status flags completely and paces the bytes with a
//!              delay. This is what the probe and the fault report use: it
//!              works even if the USART flags are unusable, which is exactly
//!              the situation a bring-up has to survive.

const clocks = @import("clocks.zig");

pub const USART1: usize = 0x40011000;
pub const USART2: usize = 0x40004400;
pub const USART3: usize = 0x40004800;

const SR: usize = 0x00;
const DR: usize = 0x04;
const BRR: usize = 0x08;
const CR1: usize = 0x0C;
const CR2: usize = 0x10;
const CR3: usize = 0x14;

const TXE: u32 = 1 << 7; // SR: transmit data register empty

fn ld(base: usize, off: usize) u32 {
    return @as(*volatile u32, @ptrFromInt(base + off)).*;
}

fn st(base: usize, off: usize, value: u32) void {
    @as(*volatile u32, @ptrFromInt(base + off)).* = value;
}

pub fn set_baud(base: usize, freq_ck: f32, baud: u32) void {
    // BRR = fCK / baud, OVER8 = 0: 12 bit mantissa, 4 bit fraction
    const usartdiv = freq_ck / @as(f32, @floatFromInt(baud)) / 16.0;
    const mant: u32 = @intFromFloat(usartdiv);
    var frac: u32 = @intFromFloat((usartdiv - @as(f32, @floatFromInt(mant))) * 16.0 + 0.5);
    if (frac > 15) frac = 15;
    st(base, BRR, (mant << 4) | frac);
}

pub fn init(base: usize, freq_ck: f32, baud: u32) void {
    set_baud(base, freq_ck, baud);
    st(base, CR2, 0);
    st(base, CR3, 0);
    st(base, CR1, (1 << 13) | (1 << 3) | (1 << 2)); // UE | TE | RE
}

/// Wait for TXE (bounded) and push the buffer out.
pub fn write(base: usize, buf: []const u8) void {
    for (buf) |ch| {
        var t: u32 = 200_000;
        while (ld(base, SR) & TXE == 0) {
            t -= 1;
            if (t == 0) return; // never hang on a stuck flag
        }
        st(base, DR, ch);
    }
}

/// Push the buffer out. Normal path: wait for TXE (bounded). If TXE does not
/// come, fall back to pacing the bytes with a delay instead of dropping the
/// rest of the line. The pacing has to be *longer* than one character time at
/// this baud, otherwise the next byte overwrites the one still in TDR and
/// characters silently disappear (that is exactly what happened with the first
/// version of this function: ~2 cycles per delay loop iteration, not 4, so the
/// pause was half of what it should have been).
pub fn blast(base: usize, buf: []const u8, baud: u32) void {
    const us_per_char = (10_000_000 / baud) * 3 / 2 + 60; // 1.5 char times + margin
    var paced = false;
    for (buf) |ch| {
        if (!paced) {
            var t: u32 = 50_000;
            while (ld(base, SR) & TXE == 0) {
                t -= 1;
                if (t == 0) {
                    paced = true;
                    break;
                }
            }
        }
        st(base, DR, ch);
        if (paced) clocks.delay_us(us_per_char);
    }
}

/// printf into a stack buffer; a too long line is sent truncated rather than
/// dropped. Uses write(), so it cannot hang either.
pub fn print(base: usize, comptime fmt: []const u8, args: anytype) void {
    var buf: [256]u8 = undefined;
    if (std_fmt_bufPrint(&buf, fmt, args)) |text| {
        write(base, text);
    } else |_| {
        write(base, "[line too long]\r\n");
    }
}

const std = @import("std");
fn std_fmt_bufPrint(buf: []u8, comptime fmt: []const u8, args: anytype) ![]const u8 {
    return std.fmt.bufPrint(buf, fmt, args);
}
