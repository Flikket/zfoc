//! Polled USART helpers, shared by the firmware and the uart probe.

const std = @import("std");

pub fn init(usart: type, freq_ck: f32, baud: u32) void {
    set_baud(usart, freq_ck, baud);

    usart.CR1.* = @bitCast(@as(u32, 0));
    usart.CR2.* = @bitCast(@as(u32, 0));
    usart.CR3.* = @bitCast(@as(u32, 0));
    usart.CR1.RE = 1;
    usart.CR1.TE = 1;
    usart.CR1.UE = 1;
}

/// Recompute BRR only (the probe sweeps through baud rates).
pub fn set_baud(usart: type, freq_ck: f32, baud: u32) void {
    // BRR = fCK / baud, OVER8 = 0: 12 bit mantissa, 4 bit fraction
    const brr = freq_ck / @as(f32, @floatFromInt(baud)) / 16.0;
    const mant: u32 = @intFromFloat(brr);
    var frac: u32 = @intFromFloat((brr - @as(f32, @floatFromInt(mant))) * 16.0 + 0.5);
    if (frac > 15) frac = 15;
    const raw: u32 = (mant << 4) | frac;
    const brr_reg: *volatile u32 = @ptrCast(usart.BRR);
    brr_reg.* = raw;
}

pub fn write(usart: type, buf: []const u8) void {
    for (buf) |char| {
        while (usart.SR.TXE == 0) {}
        usart.DR.DR = char;
    }
}

/// printf into a stack buffer. A too long line is sent truncated rather than
/// dropped: on a bring-up firmware "some text" always beats "no text".
pub fn print(usart: type, comptime fmt: []const u8, args: anytype) void {
    var buf: [256]u8 = undefined;
    if (std.fmt.bufPrint(&buf, fmt, args)) |text| {
        write(usart, text);
    } else |_| {
        write(usart, "[line too long]\r\n");
    }
}
