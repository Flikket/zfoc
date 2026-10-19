/* ENTRY(reset_handler); */

MEMORY {
    FLASH   (rx)    : ORIGIN = 0x8000000,    LENGTH = 1024K
    RAM     (xrw)   : ORIGIN = 0x20000000,   LENGTH = 112K
}

_estack = ORIGIN(RAM) + LENGTH(RAM); 

SECTIONS {
    
    .isr_vector : { . = ALIGN(4); KEEP(*(.isr_vector)) . = ALIGN(4); } > FLASH AT >FLASH

    .text : { . = ALIGN(4); *(.text .text.*) *(.rodata .rodata.*) . = ALIGN(4); _etext = .; } > FLASH AT >FLASH
    
    .data :  { . = ALIGN(4); _sdata = .; *(.data .data.*); . = ALIGN(4); _edata = .; } > RAM AT >FLASH

    .bss :  { . = ALIGN(4); _sbss = .; *(.bss .bss.*) . = ALIGN(4); _ebss = .; } > RAM AT >RAM
    
    _sidata = LOADADDR(.data);
    
    /DISCARD/ : {
        libc.a:* ( * )
        libm.a:* ( * )
        libgcc.a:* ( * )
    }
    /* /DISCARD/ : {
        *(*)
    } */
}
