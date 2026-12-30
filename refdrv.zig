// The board's own firmware, for the driver bring-up only, copied in as it was
// written. It is here as an oracle: this repository's SPI code and this code are
// meant to be the same sequence, one of them gets answers on this board and the
// other does not, and rather than keep reading both, put the known-good one into
// the same binary and call it first, before any of the code under suspicion has
// run. If the oracle answers, the difference is real and can be bisected against
// a working reference; if it does not, the difference is not in this code at all.
const cm = @import("f405_2.zig");

fn spiInit(spi: type) void {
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

fn spiTransmit(spi: type, tx: u16) u16 {
    while (spi.SR.TXE == 0) {}
    spi.DR.DR = tx;
    while (spi.SR.BSY == 1) {}
    while (spi.SR.RXNE == 0) {}
    return spi.DR.*.DR;
}

fn cmd(frame: u16) u16 {
    cm.GPIOC.BSRR.BR13 = 1;
    _ = spiTransmit(cm.SPI3, frame);
    cm.GPIOC.BSRR.BS13 = 1;
    cm.GPIOC.BSRR.BR13 = 1;
    const x = spiTransmit(cm.SPI3, 0xFFFF);
    cm.GPIOC.BSRR.BS13 = 1;
    return x;
}

/// Set the pins up the way the reference does and read the four registers.
pub fn read() [4]u16 {
    cm.RCC.AHB1ENR.GPIOAEN = 1;
    cm.RCC.AHB1ENR.GPIOBEN = 1;
    cm.RCC.AHB1ENR.GPIOCEN = 1;
    cm.RCC.AHB1ENR.GPIODEN = 1;
    cm.RCC.APB1ENR.SPI3EN = 1;

    cm.GPIOB.MODER.MODER12 = 1;
    cm.GPIOB.MODER.MODER2 = 1;
    cm.GPIOD.MODER.MODER2 = 0;

    cm.GPIOC.MODER.MODER10 = 0b10;
    cm.GPIOC.MODER.MODER11 = 0b10;
    cm.GPIOC.MODER.MODER12 = 0b10;
    cm.GPIOC.MODER.MODER13 = 0b01;
    cm.GPIOC.ODR.ODR13 = 1;
    cm.GPIOC.AFRH.AFRH10 = 6;
    cm.GPIOC.AFRH.AFRH11 = 6;
    cm.GPIOC.AFRH.AFRH12 = 6;
    spiInit(cm.SPI3);

    cm.GPIOB.ODR.ODR2 = 1;
    cm.GPIOB.ODR.ODR12 = 1;
    for (0..100000) |_| {}

    _ = cmd(0b0_0010_00101111010); // write cr1
    _ = cmd(0b0_0011_00000001000); // write cr2
    return .{
        cmd(0b1_0000_00000000001),
        cmd(0b1_0001_00000000010),
        cmd(0b1_0010_00000000011),
        cmd(0b1_0011_00000000100),
    };
}
