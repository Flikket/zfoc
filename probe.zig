//! UART probe: the smallest possible firmware that proves "the board runs and
//! something reaches the PC over USART2".
//!
//! It touches no peripherals except the clock tree and USART2 (PA2 = TX,
//! PA3 = RX). Nothing can block: the only wait is `TXE`, which is always set
//! because the transmitter is enabled.
//!
//! It sweeps through the common baud rates and repeats forever, so it works
//! even if the terminal is set to the wrong speed: within a couple of seconds a
//! legible line appears at whatever rate the terminal happens to use. If
//! several baud rates show garbage and one shows clean text, that baud rate is
//! the real one for this wire/terminal combination.
//!
//! Build: `zig build probe`, flash: `zig build probe-flash`.
//!
//! Purpose: tell a firmware problem apart from a wiring / port / tool problem.
//! If this probe is silent too, the firmware is not what is broken.

const std = @import("std");
const cm = @import("f405_2.zig");
const clocks = @import("clocks.zig");
const uart = @import("uart.zig");
const fault = @import("fault.zig");

/// Every fault that the vector table can route here prints a report on USART2
/// (see fault.zig) instead of leaving the board silent.
pub const hard_fault_handler = fault.handler;

comptime {
    _ = cm; // vector table + reset_handler
}

/// The vector table wants a TIM1_CC handler; the probe never enables the
/// interrupt, it only has to exist.
pub fn tim1cc_handler() void {}

const bauds = [_]u32{ 115200, 57600, 38400, 19200, 9600, 230400, 4800 };

pub fn main() !void {
    clocks.init();

    cm.RCC.AHB1ENR.GPIOAEN = 1;
    cm.RCC.APB1ENR.USART2EN = 1;
    cm.GPIOA.MODER.MODER2 = 0b10; // PA2 = TX, AF7
    cm.GPIOA.MODER.MODER3 = 0b10; // PA3 = RX, AF7
    cm.GPIOA.AFRL.AFRL2 = 7;
    cm.GPIOA.AFRL.AFRL3 = 7;

    uart.init(cm.USART2, clocks.apb1_hz(), 115200);

    var round: u32 = 0;
    while (true) : (round += 1) {
        for (bauds) |baud| {
            uart.set_baud(cm.USART2, clocks.apb1_hz(), baud);
            // A few hundred ms at each rate: 12 lines at 4800 baud ~ 1 s.
            for (0..12) |i| {
                uart.print(cm.USART2, "PROBE baud {d} line {d} round {d} | sysclk {d} MHz from {s} | if you can read this the uart works\r\n", .{
                    baud,
                    i,
                    round,
                    @as(u32, @intFromFloat(clocks.sysclk_hz / 1e6)),
                    clocks.name(),
                });
            }
            clocks.delay_ms(20);
        }
    }
}
