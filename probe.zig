//! UART probe: the dumbest possible firmware that proves "the board runs and
//! bytes reach the PC over USART2" (PA2 = TX, PA3 = RX).
//!
//! Deliberate design rules, learned the hard way:
//!   * no std.fmt, no allocation, no buffers - only comptime string literals
//!     and a hand written decimal printer;
//!   * no status-flag polling: every byte is written to DR and followed by a
//!     fixed delay of one character time, so output works even if TXE/TC
//!     behave oddly;
//!   * single-letter markers at each stage, so the last visible letter tells
//!     where the firmware is;
//!   * the same line is repeated at every common baud rate in a loop, so a
//!     terminal set to any of them eventually shows readable text.
//!
//! Build: `zig build probe`, flash: `zig build probe-flash`.

const cm = @import("f405_2.zig");
const clocks = @import("clocks.zig");
const uart = @import("uart.zig");
const fault = @import("fault.zig");

comptime {
    _ = cm; // vector table + reset_handler
}

pub const hard_fault_handler = fault.handler;

/// The vector table wants a TIM1_CC handler; the probe never enables the
/// interrupt, the symbol only has to exist.
pub fn tim1cc_handler() void {}

const base = uart.USART2;
const bauds = [_]u32{ 115200, 57600, 38400, 19200, 9600, 230400, 4800 };

/// raw output: bytes + pacing, no flags involved
fn say(baud: u32, text: []const u8) void {
    uart.blast(base, text, baud);
}

fn say_num(baud: u32, value: u32) void {
    var buf: [10]u8 = undefined;
    var n: usize = 0;
    var v = value;
    if (v == 0) {
        say(baud, "0");
        return;
    }
    while (v > 0) : (v /= 10) {
        buf[n] = '0' + @as(u8, @intCast(v % 10));
        n += 1;
    }
    while (n > 0) {
        n -= 1;
        uart.blast(base, buf[n .. n + 1], baud);
    }
}

pub fn main() !void {
    clocks.init();

    cm.RCC.AHB1ENR.GPIOAEN = 1;
    cm.RCC.APB1ENR.USART2EN = 1;
    cm.GPIOA.MODER.MODER2 = 0b10; // PA2 = TX, AF7
    cm.GPIOA.MODER.MODER3 = 0b10; // PA3 = RX, AF7
    cm.GPIOA.AFRL.AFRL2 = 7;
    cm.GPIOA.AFRL.AFRL3 = 7;

    uart.init(base, clocks.apb1_hz(), 115200);

    // 'A' = clocks + gpio + usart are set up. If the board resets in a loop
    // this letter repeats; if the firmware hangs, it stops here.
    say(115200, "\r\n\r\nA");

    var round: u32 = 0;
    while (true) : (round += 1) {
        for (bauds) |baud| {
            uart.set_baud(base, clocks.apb1_hz(), baud);
            clocks.delay_ms(5);
            say(baud, "\r\nB ");
            say_num(baud, baud);
            say(baud, " Hz  clk ");
            say(baud, clocks.name());
            say(baud, "  round ");
            say_num(baud, round);
            say(baud, "  uart works\r\n");
            clocks.delay_ms(30);
        }
    }
}
