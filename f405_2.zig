const root = @import("root");

extern const _sdata: usize;
extern const _edata: usize;
extern const _sbss: usize;
extern const _ebss: usize;
extern const _estack: usize;
extern const _sidata: usize;

pub export var vec linksection(".isr_vector") = [_]?*const anyopaque{
    &_estack, // _estack
    &reset_handler, // Reset_Handler
    &default_handler, // NMI_Handler
    &root.hard_fault_handler, // HardFault_Handler
    &root.hard_fault_handler, // MemManage_Handler
    &root.hard_fault_handler, // BusFault_Handler
    &root.hard_fault_handler, // UsageFault_Handler
    null, // 0
    null, // 0
    null, // 0
    null, // 0
    &default_handler, // SVC_Handler
    null, // 0
    null, // 0
    &default_handler, // PendSV_Handler
    &default_handler, // SysTick_Handler
    null, // WWDG_IRQHandler
    null, // PVD_PVM_IRQHandler
    null, // RTC_TAMP_LSECSS_IRQHandler
    null, // RTC_WKUP_IRQHandler
    null, // FLASH_IRQHandler
    null, // RCC_IRQHandler
    null, // EXTI0_IRQHandler
    null, // EXTI1_IRQHandler
    null, // EXTI2_IRQHandler
    null, // EXTI3_IRQHandler
    null, // EXTI4_IRQHandler
    null, // DMA1_Channel1_IRQHandler
    null, // DMA1_Channel2_IRQHandler
    null, // DMA1_Channel3_IRQHandler
    null, // DMA1_Channel4_IRQHandler
    null, // DMA1_Channel5_IRQHandler
    null, // DMA1_Channel6_IRQHandler
    null, // 0
    null, // ADC1_2_IRQHandler
    null, // USB_HP_IRQHandler
    null, // USB_LP_IRQHandler
    null, // FDCAN1_IT0_IRQHandler
    null, // FDCAN1_IT1_IRQHandler
    null, // EXTI9_5_IRQHandler
    null, // TIM1_BRK_TIM15_IRQHandler
    null, // TIM1_UP_TIM16_IRQHandler
    null, // TIM1_TRG_COM_TIM17_IRQHandler
    &root.tim1cc_handler, // TIM1_CC_IRQHandler
    null, // TIM2_IRQHandler
    null, // TIM3_IRQHandler
    null, // TIM4_IRQHandler
    null, // I2C1_EV_IRQHandler
    null, // I2C1_ER_IRQHandler
    null, // I2C2_EV_IRQHandler
    null, // I2C2_ER_IRQHandler
    null, // SPI1_IRQHandler
    null, // SPI2_IRQHandler
    null, // USART1_IRQHandler
    null, // USART2_IRQHandler
    null, // USART3_IRQHandler
    null, // EXTI15_10_IRQHandler
    null, // RTC_Alarm_IRQHandler
    null, // USBWakeUp_IRQHandler
    null, // TIM8_BRK_IRQHandler
    null, // TIM8_UP_IRQHandler
    null, // TIM8_TRG_COM_IRQHandler
    null, // TIM8_CC_IRQHandler
    null, // 0
    null, // 0
    null, // LPTIM1_IRQHandler
    null, // 0
    null, // SPI3_IRQHandler
    null, // UART4_IRQHandler
    null, // 0
    null, // TIM6_DAC_IRQHandler
    null, // TIM7_IRQHandler
    null, // DMA2_Channel1_IRQHandler
    null, // DMA2_Channel2_IRQHandler
    null, // DMA2_Channel3_IRQHandler
    null, // DMA2_Channel4_IRQHandler
    null, // DMA2_Channel5_IRQHandler
    null, // 0
    null, // 0
    null, // UCPD1_IRQHandler
    null, // COMP1_2_3_IRQHandler
    null, // COMP4_IRQHandler
    null, // 0
    null, // 0
    null, // 0
    null, // 0
    null, // 0
    null, // 0
    null, // 0
    null, // 0
    null, // 0
    null, // CRS_IRQHandler
    null, // SAI1_IRQHandler
    null, // 0
    null, // 0
    null, // 0
    null, // 0
    null, // FPU_IRQHandler
    null, // 0
    null, // 0
    null, // 0
    null, // 0
    null, // 0
    null, // 0
    null, // 0
    null, // 0
    null, // RNG_IRQHandler
    null, // LPUART1_IRQHandler
    null, // I2C3_EV_IRQHandler
    null, // I2C3_ER_IRQHandler
    null, // DMAMUX_OVR_IRQHandler
    null, // 0
    null, // 0
    null, // DMA2_Channel6_IRQHandler
    null, // 0
    null, // 0
    null, // CORDIC_IRQHandler
    null, // FMAC_IRQHandler
};

fn default_handler() void {
    while (true) {}
}

fn default_handler1() void {
    while (true) {}
}

export fn reset_handler() void {
    // FPU on, absolutely first: CPACR = 0xE000ED88, full access to CP10/CP11.
    //
    // This cannot live in main(): a function that touches f32 gets a VFP
    // prologue (`vpush {d8}`) emitted *before* its first statement, and with
    // CPACR = 0 (reset value) the very first VFP instruction raises a NOCP
    // UsageFault, which escalates to HardFault and the board goes silent -
    // before a single byte reaches the UART. The volatile store plus the
    // dsb/isb sequence is the documented way to switch the coprocessor on.
    @as(*volatile u32, @ptrFromInt(0xE000ED88)).* |= 0x00F00000;
    asm volatile ("dsb 0xF\nisb 0xF" ::: .{ .memory = true });

    // Zero .bss and copy .data from flash.
    //
    // Written as explicit volatile byte loops on purpose: the previous
    // `if (_sbss != _ebss) @memset(...)` version compared the *contents* of the
    // linker symbols instead of their addresses, and recent optimisation
    // changed it into "nothing at all" - the built image then had no .bss/.data
    // initialisation whatsoever, so every global started out as whatever was
    // left in RAM. Volatile stores cannot be removed by the optimiser.
    const bss: [*]volatile u8 = @ptrFromInt(@intFromPtr(&_sbss));
    var i: usize = 0;
    const bss_len = @intFromPtr(&_ebss) - @intFromPtr(&_sbss);
    while (i < bss_len) : (i += 1) bss[i] = 0;

    const dst: [*]volatile u8 = @ptrFromInt(@intFromPtr(&_sdata));
    const src: [*]const u8 = @ptrFromInt(@intFromPtr(&_sidata));
    const data_len = @intFromPtr(&_edata) - @intFromPtr(&_sdata);
    i = 0;
    while (i < data_len) : (i += 1) dst[i] = src[i];

    // .never_inline on purpose: when main() is inlined here, LLVM puts a VFP
    // prologue (vpush {d8..d13}) at the top of reset_handler, *above* the
    // coprocessor enable, and the firmware faults before doing anything.
    @call(.never_inline, root.main, .{}) catch default_handler();
    while (true) {}
}

pub const RNG = struct {
    pub const CR: *volatile packed struct(u32) {
        __reserved__1: u2,
        RNGEN: u1,
        IE: u1,
        __reserved__2: u28,
    } = @ptrFromInt(1342572544);

    pub const SR: *volatile packed struct(u32) {
        DRDY: u1,
        CECS: u1,
        SECS: u1,
        __reserved__3: u2,
        CEIS: u1,
        SEIS: u1,
        __reserved__4: u25,
    } = @ptrFromInt(1342572548);

    pub const DR: *volatile packed struct(u32) {
        RNDATA: u32,
    } = @ptrFromInt(1342572552);
};

pub const DCMI = struct {
    pub const CR: *volatile packed struct(u32) {
        CAPTURE: u1,
        CM: u1,
        CROP: u1,
        JPEG: u1,
        ESS: u1,
        PCKPOL: u1,
        HSPOL: u1,
        VSPOL: u1,
        FCRC: u2,
        EDM: u2,
        __reserved__5: u2,
        ENABLE: u1,
        __reserved__6: u17,
    } = @ptrFromInt(1342504960);

    pub const SR: *volatile packed struct(u32) {
        HSYNC: u1,
        VSYNC: u1,
        FNE: u1,
        __reserved__7: u29,
    } = @ptrFromInt(1342504964);

    pub const RIS: *volatile packed struct(u32) {
        FRAME_RIS: u1,
        OVR_RIS: u1,
        ERR_RIS: u1,
        VSYNC_RIS: u1,
        LINE_RIS: u1,
        __reserved__8: u27,
    } = @ptrFromInt(1342504968);

    pub const IER: *volatile packed struct(u32) {
        FRAME_IE: u1,
        OVR_IE: u1,
        ERR_IE: u1,
        VSYNC_IE: u1,
        LINE_IE: u1,
        __reserved__9: u27,
    } = @ptrFromInt(1342504972);

    pub const MIS: *volatile packed struct(u32) {
        FRAME_MIS: u1,
        OVR_MIS: u1,
        ERR_MIS: u1,
        VSYNC_MIS: u1,
        LINE_MIS: u1,
        __reserved__10: u27,
    } = @ptrFromInt(1342504976);

    pub const ICR: *volatile packed struct(u32) {
        FRAME_ISC: u1,
        OVR_ISC: u1,
        ERR_ISC: u1,
        VSYNC_ISC: u1,
        LINE_ISC: u1,
        __reserved__11: u27,
    } = @ptrFromInt(1342504980);

    pub const ESCR: *volatile packed struct(u32) {
        FSC: u8,
        LSC: u8,
        LEC: u8,
        FEC: u8,
    } = @ptrFromInt(1342504984);

    pub const ESUR: *volatile packed struct(u32) {
        FSU: u8,
        LSU: u8,
        LEU: u8,
        FEU: u8,
    } = @ptrFromInt(1342504988);

    pub const CWSTRT: *volatile packed struct(u32) {
        HOFFCNT: u14,
        __reserved__12: u2,
        VST: u13,
        __reserved__13: u3,
    } = @ptrFromInt(1342504992);

    pub const CWSIZE: *volatile packed struct(u32) {
        CAPCNT: u14,
        __reserved__14: u2,
        VLINE: u14,
        __reserved__15: u2,
    } = @ptrFromInt(1342504996);

    pub const DR: *volatile packed struct(u32) {
        Byte0: u8,
        Byte1: u8,
        Byte2: u8,
        Byte3: u8,
    } = @ptrFromInt(1342505000);
};

pub const FSMC = struct {
    pub const BCR1: *volatile packed struct(u32) {
        MBKEN: u1,
        MUXEN: u1,
        MTYP: u2,
        MWID: u2,
        FACCEN: u1,
        __reserved__16: u1,
        BURSTEN: u1,
        WAITPOL: u1,
        WRAPMOD: u1,
        WAITCFG: u1,
        WREN: u1,
        WAITEN: u1,
        EXTMOD: u1,
        ASYNCWAIT: u1,
        CPSIZE: u3,
        CBURSTRW: u1,
        __reserved__17: u12,
    } = @ptrFromInt(2684354560);

    pub const BTR1: *volatile packed struct(u32) {
        ADDSET: u4,
        ADDHLD: u4,
        DATAST: u8,
        BUSTURN: u4,
        CLKDIV: u4,
        DATLAT: u4,
        ACCMOD: u2,
        __reserved__18: u2,
    } = @ptrFromInt(2684354564);

    pub const BCR2: *volatile packed struct(u32) {
        MBKEN: u1,
        MUXEN: u1,
        MTYP: u2,
        MWID: u2,
        FACCEN: u1,
        __reserved__19: u1,
        BURSTEN: u1,
        WAITPOL: u1,
        WRAPMOD: u1,
        WAITCFG: u1,
        WREN: u1,
        WAITEN: u1,
        EXTMOD: u1,
        ASYNCWAIT: u1,
        CPSIZE: u3,
        CBURSTRW: u1,
        __reserved__20: u12,
    } = @ptrFromInt(2684354568);

    pub const BTR2: *volatile packed struct(u32) {
        ADDSET: u4,
        ADDHLD: u4,
        DATAST: u8,
        BUSTURN: u4,
        CLKDIV: u4,
        DATLAT: u4,
        ACCMOD: u2,
        __reserved__21: u2,
    } = @ptrFromInt(2684354572);

    pub const BCR3: *volatile packed struct(u32) {
        MBKEN: u1,
        MUXEN: u1,
        MTYP: u2,
        MWID: u2,
        FACCEN: u1,
        __reserved__22: u1,
        BURSTEN: u1,
        WAITPOL: u1,
        WRAPMOD: u1,
        WAITCFG: u1,
        WREN: u1,
        WAITEN: u1,
        EXTMOD: u1,
        ASYNCWAIT: u1,
        CPSIZE: u3,
        CBURSTRW: u1,
        __reserved__23: u12,
    } = @ptrFromInt(2684354576);

    pub const BTR3: *volatile packed struct(u32) {
        ADDSET: u4,
        ADDHLD: u4,
        DATAST: u8,
        BUSTURN: u4,
        CLKDIV: u4,
        DATLAT: u4,
        ACCMOD: u2,
        __reserved__24: u2,
    } = @ptrFromInt(2684354580);

    pub const BCR4: *volatile packed struct(u32) {
        MBKEN: u1,
        MUXEN: u1,
        MTYP: u2,
        MWID: u2,
        FACCEN: u1,
        __reserved__25: u1,
        BURSTEN: u1,
        WAITPOL: u1,
        WRAPMOD: u1,
        WAITCFG: u1,
        WREN: u1,
        WAITEN: u1,
        EXTMOD: u1,
        ASYNCWAIT: u1,
        CPSIZE: u3,
        CBURSTRW: u1,
        __reserved__26: u12,
    } = @ptrFromInt(2684354584);

    pub const BTR4: *volatile packed struct(u32) {
        ADDSET: u4,
        ADDHLD: u4,
        DATAST: u8,
        BUSTURN: u4,
        CLKDIV: u4,
        DATLAT: u4,
        ACCMOD: u2,
        __reserved__27: u2,
    } = @ptrFromInt(2684354588);

    pub const PCR2: *volatile packed struct(u32) {
        __reserved__28: u1,
        PWAITEN: u1,
        PBKEN: u1,
        PTYP: u1,
        PWID: u2,
        ECCEN: u1,
        __reserved__29: u2,
        TCLR: u4,
        TAR: u4,
        ECCPS: u3,
        __reserved__30: u12,
    } = @ptrFromInt(2684354656);

    pub const SR2: *volatile packed struct(u32) {
        IRS: u1,
        ILS: u1,
        IFS: u1,
        IREN: u1,
        ILEN: u1,
        IFEN: u1,
        FEMPT: u1,
        __reserved__31: u25,
    } = @ptrFromInt(2684354660);

    pub const PMEM2: *volatile packed struct(u32) {
        MEMSETx: u8,
        MEMWAITx: u8,
        MEMHOLDx: u8,
        MEMHIZx: u8,
    } = @ptrFromInt(2684354664);

    pub const PATT2: *volatile packed struct(u32) {
        ATTSETx: u8,
        ATTWAITx: u8,
        ATTHOLDx: u8,
        ATTHIZx: u8,
    } = @ptrFromInt(2684354668);

    pub const ECCR2: *volatile packed struct(u32) {
        ECCx: u32,
    } = @ptrFromInt(2684354676);

    pub const PCR3: *volatile packed struct(u32) {
        __reserved__32: u1,
        PWAITEN: u1,
        PBKEN: u1,
        PTYP: u1,
        PWID: u2,
        ECCEN: u1,
        __reserved__33: u2,
        TCLR: u4,
        TAR: u4,
        ECCPS: u3,
        __reserved__34: u12,
    } = @ptrFromInt(2684354688);

    pub const SR3: *volatile packed struct(u32) {
        IRS: u1,
        ILS: u1,
        IFS: u1,
        IREN: u1,
        ILEN: u1,
        IFEN: u1,
        FEMPT: u1,
        __reserved__35: u25,
    } = @ptrFromInt(2684354692);

    pub const PMEM3: *volatile packed struct(u32) {
        MEMSETx: u8,
        MEMWAITx: u8,
        MEMHOLDx: u8,
        MEMHIZx: u8,
    } = @ptrFromInt(2684354696);

    pub const PATT3: *volatile packed struct(u32) {
        ATTSETx: u8,
        ATTWAITx: u8,
        ATTHOLDx: u8,
        ATTHIZx: u8,
    } = @ptrFromInt(2684354700);

    pub const ECCR3: *volatile packed struct(u32) {
        ECCx: u32,
    } = @ptrFromInt(2684354708);

    pub const PCR4: *volatile packed struct(u32) {
        __reserved__36: u1,
        PWAITEN: u1,
        PBKEN: u1,
        PTYP: u1,
        PWID: u2,
        ECCEN: u1,
        __reserved__37: u2,
        TCLR: u4,
        TAR: u4,
        ECCPS: u3,
        __reserved__38: u12,
    } = @ptrFromInt(2684354720);

    pub const SR4: *volatile packed struct(u32) {
        IRS: u1,
        ILS: u1,
        IFS: u1,
        IREN: u1,
        ILEN: u1,
        IFEN: u1,
        FEMPT: u1,
        __reserved__39: u25,
    } = @ptrFromInt(2684354724);

    pub const PMEM4: *volatile packed struct(u32) {
        MEMSETx: u8,
        MEMWAITx: u8,
        MEMHOLDx: u8,
        MEMHIZx: u8,
    } = @ptrFromInt(2684354728);

    pub const PATT4: *volatile packed struct(u32) {
        ATTSETx: u8,
        ATTWAITx: u8,
        ATTHOLDx: u8,
        ATTHIZx: u8,
    } = @ptrFromInt(2684354732);

    pub const PIO4: *volatile packed struct(u32) {
        IOSETx: u8,
        IOWAITx: u8,
        IOHOLDx: u8,
        IOHIZx: u8,
    } = @ptrFromInt(2684354736);

    pub const BWTR1: *volatile packed struct(u32) {
        ADDSET: u4,
        ADDHLD: u4,
        DATAST: u8,
        BUSTURN: u4,
        __reserved__40: u8,
        ACCMOD: u2,
        __reserved__41: u2,
    } = @ptrFromInt(2684354820);

    pub const BWTR2: *volatile packed struct(u32) {
        ADDSET: u4,
        ADDHLD: u4,
        DATAST: u8,
        BUSTURN: u4,
        __reserved__42: u8,
        ACCMOD: u2,
        __reserved__43: u2,
    } = @ptrFromInt(2684354828);

    pub const BWTR3: *volatile packed struct(u32) {
        ADDSET: u4,
        ADDHLD: u4,
        DATAST: u8,
        BUSTURN: u4,
        __reserved__44: u8,
        ACCMOD: u2,
        __reserved__45: u2,
    } = @ptrFromInt(2684354820);

    pub const BWTR4: *volatile packed struct(u32) {
        ADDSET: u4,
        ADDHLD: u4,
        DATAST: u8,
        BUSTURN: u4,
        __reserved__46: u8,
        ACCMOD: u2,
        __reserved__47: u2,
    } = @ptrFromInt(2684354828);

    pub const SDCR1: *volatile packed struct(u32) {
        NC: u2,
        NR: u2,
        MWID: u2,
        NB: u1,
        CAS: u2,
        WP: u1,
        SDCLK: u2,
        RBURST: u1,
        RPIPE: u2,
        __reserved__48: u17,
    } = @ptrFromInt(2684354880);

    pub const SDCR2: *volatile packed struct(u32) {
        NC: u2,
        NR: u2,
        MWID: u2,
        NB: u1,
        CAS: u2,
        WP: u1,
        SDCLK: u2,
        __reserved__49: u20,
    } = @ptrFromInt(2684354884);

    pub const SDTR1: *volatile packed struct(u32) {
        TMRD: u4,
        TXSR: u4,
        TRAS: u4,
        TRC: u4,
        TWR: u4,
        TRP: u4,
        TRCD: u4,
        __reserved__50: u4,
    } = @ptrFromInt(2684354888);

    pub const SDTR2: *volatile packed struct(u32) {
        TMRD: u4,
        TXSR: u4,
        TRAS: u4,
        TRC: u4,
        TWR: u4,
        TRP: u4,
        TRCD: u4,
        __reserved__51: u4,
    } = @ptrFromInt(2684354892);

    pub const SDCMR: *volatile packed struct(u32) {
        MODE: u3,
        CTB2: u1,
        CTB1: u1,
        NRFS: u4,
        MRD: u13,
        __reserved__52: u10,
    } = @ptrFromInt(2684354896);

    pub const SDRTR: *volatile packed struct(u32) {
        CRE: u1,
        COUNT: u13,
        REIE: u1,
        __reserved__53: u17,
    } = @ptrFromInt(2684354900);

    pub const SDSR: *volatile packed struct(u32) {
        RE: u1,
        MODES1: u2,
        MODES2: u2,
        BUSY: u1,
        __reserved__54: u26,
    } = @ptrFromInt(2684354904);
};

pub const DBG = struct {
    pub const DBGMCU_IDCODE: *volatile packed struct(u32) {
        DEV_ID: u12,
        __reserved__55: u4,
        REV_ID: u16,
    } = @ptrFromInt(3758366720);

    pub const DBGMCU_CR: *volatile packed struct(u32) {
        DBG_SLEEP: u1,
        DBG_STOP: u1,
        DBG_STANDBY: u1,
        __reserved__56: u2,
        TRACE_IOEN: u1,
        TRACE_MODE: u2,
        __reserved__57: u8,
        DBG_I2C2_SMBUS_TIMEOUT: u1,
        DBG_TIM8_STOP: u1,
        DBG_TIM5_STOP: u1,
        DBG_TIM6_STOP: u1,
        DBG_TIM7_STOP: u1,
        __reserved__58: u11,
    } = @ptrFromInt(3758366724);

    pub const DBGMCU_APB1_FZ: *volatile packed struct(u32) {
        DBG_TIM2_STOP: u1,
        DBG_TIM3_STOP: u1,
        DBG_TIM4_STOP: u1,
        DBG_TIM5_STOP: u1,
        DBG_TIM6_STOP: u1,
        DBG_TIM7_STOP: u1,
        DBG_TIM12_STOP: u1,
        DBG_TIM13_STOP: u1,
        DBG_TIM14_STOP: u1,
        __reserved__59: u2,
        DBG_WWDG_STOP: u1,
        DBG_IWDEG_STOP: u1,
        __reserved__60: u8,
        DBG_J2C1_SMBUS_TIMEOUT: u1,
        DBG_J2C2_SMBUS_TIMEOUT: u1,
        DBG_J2C3SMBUS_TIMEOUT: u1,
        __reserved__61: u1,
        DBG_CAN1_STOP: u1,
        DBG_CAN2_STOP: u1,
        __reserved__62: u5,
    } = @ptrFromInt(3758366728);

    pub const DBGMCU_APB2_FZ: *volatile packed struct(u32) {
        DBG_TIM1_STOP: u1,
        DBG_TIM8_STOP: u1,
        __reserved__63: u14,
        DBG_TIM9_STOP: u1,
        DBG_TIM10_STOP: u1,
        DBG_TIM11_STOP: u1,
        __reserved__64: u13,
    } = @ptrFromInt(3758366732);
};

pub const DMA2 = struct {
    pub const LISR: *volatile packed struct(u32) {
        FEIF0: u1,
        __reserved__65: u1,
        DMEIF0: u1,
        TEIF0: u1,
        HTIF0: u1,
        TCIF0: u1,
        FEIF1: u1,
        __reserved__66: u1,
        DMEIF1: u1,
        TEIF1: u1,
        HTIF1: u1,
        TCIF1: u1,
        __reserved__67: u4,
        FEIF2: u1,
        __reserved__68: u1,
        DMEIF2: u1,
        TEIF2: u1,
        HTIF2: u1,
        TCIF2: u1,
        FEIF3: u1,
        __reserved__69: u1,
        DMEIF3: u1,
        TEIF3: u1,
        HTIF3: u1,
        TCIF3: u1,
        __reserved__70: u4,
    } = @ptrFromInt(1073898496);

    pub const HISR: *volatile packed struct(u32) {
        FEIF4: u1,
        __reserved__71: u1,
        DMEIF4: u1,
        TEIF4: u1,
        HTIF4: u1,
        TCIF4: u1,
        FEIF5: u1,
        __reserved__72: u1,
        DMEIF5: u1,
        TEIF5: u1,
        HTIF5: u1,
        TCIF5: u1,
        __reserved__73: u4,
        FEIF6: u1,
        __reserved__74: u1,
        DMEIF6: u1,
        TEIF6: u1,
        HTIF6: u1,
        TCIF6: u1,
        FEIF7: u1,
        __reserved__75: u1,
        DMEIF7: u1,
        TEIF7: u1,
        HTIF7: u1,
        TCIF7: u1,
        __reserved__76: u4,
    } = @ptrFromInt(1073898500);

    pub const LIFCR: *volatile packed struct(u32) {
        CFEIF0: u1,
        __reserved__77: u1,
        CDMEIF0: u1,
        CTEIF0: u1,
        CHTIF0: u1,
        CTCIF0: u1,
        CFEIF1: u1,
        __reserved__78: u1,
        CDMEIF1: u1,
        CTEIF1: u1,
        CHTIF1: u1,
        CTCIF1: u1,
        __reserved__79: u4,
        CFEIF2: u1,
        __reserved__80: u1,
        CDMEIF2: u1,
        CTEIF2: u1,
        CHTIF2: u1,
        CTCIF2: u1,
        CFEIF3: u1,
        __reserved__81: u1,
        CDMEIF3: u1,
        CTEIF3: u1,
        CHTIF3: u1,
        CTCIF3: u1,
        __reserved__82: u4,
    } = @ptrFromInt(1073898504);

    pub const HIFCR: *volatile packed struct(u32) {
        CFEIF4: u1,
        __reserved__83: u1,
        CDMEIF4: u1,
        CTEIF4: u1,
        CHTIF4: u1,
        CTCIF4: u1,
        CFEIF5: u1,
        __reserved__84: u1,
        CDMEIF5: u1,
        CTEIF5: u1,
        CHTIF5: u1,
        CTCIF5: u1,
        __reserved__85: u4,
        CFEIF6: u1,
        __reserved__86: u1,
        CDMEIF6: u1,
        CTEIF6: u1,
        CHTIF6: u1,
        CTCIF6: u1,
        CFEIF7: u1,
        __reserved__87: u1,
        CDMEIF7: u1,
        CTEIF7: u1,
        CHTIF7: u1,
        CTCIF7: u1,
        __reserved__88: u4,
    } = @ptrFromInt(1073898508);

    pub const S0CR: *volatile packed struct(u32) {
        EN: u1,
        DMEIE: u1,
        TEIE: u1,
        HTIE: u1,
        TCIE: u1,
        PFCTRL: u1,
        DIR: u2,
        CIRC: u1,
        PINC: u1,
        MINC: u1,
        PSIZE: u2,
        MSIZE: u2,
        PINCOS: u1,
        PL: u2,
        DBM: u1,
        CT: u1,
        __reserved__89: u1,
        PBURST: u2,
        MBURST: u2,
        CHSEL: u3,
        __reserved__90: u4,
    } = @ptrFromInt(1073898512);

    pub const S0NDTR: *volatile packed struct(u32) {
        NDT: u16,
        __reserved__91: u16,
    } = @ptrFromInt(1073898516);

    pub const S0PAR: *volatile packed struct(u32) {
        PA: u32,
    } = @ptrFromInt(1073898520);

    pub const S0M0AR: *volatile packed struct(u32) {
        M0A: u32,
    } = @ptrFromInt(1073898524);

    pub const S0M1AR: *volatile packed struct(u32) {
        M1A: u32,
    } = @ptrFromInt(1073898528);

    pub const S0FCR: *volatile packed struct(u32) {
        FTH: u2,
        DMDIS: u1,
        FS: u3,
        __reserved__92: u1,
        FEIE: u1,
        __reserved__93: u24,
    } = @ptrFromInt(1073898532);

    pub const S1CR: *volatile packed struct(u32) {
        EN: u1,
        DMEIE: u1,
        TEIE: u1,
        HTIE: u1,
        TCIE: u1,
        PFCTRL: u1,
        DIR: u2,
        CIRC: u1,
        PINC: u1,
        MINC: u1,
        PSIZE: u2,
        MSIZE: u2,
        PINCOS: u1,
        PL: u2,
        DBM: u1,
        CT: u1,
        ACK: u1,
        PBURST: u2,
        MBURST: u2,
        CHSEL: u3,
        __reserved__94: u4,
    } = @ptrFromInt(1073898536);

    pub const S1NDTR: *volatile packed struct(u32) {
        NDT: u16,
        __reserved__95: u16,
    } = @ptrFromInt(1073898540);

    pub const S1PAR: *volatile packed struct(u32) {
        PA: u32,
    } = @ptrFromInt(1073898544);

    pub const S1M0AR: *volatile packed struct(u32) {
        M0A: u32,
    } = @ptrFromInt(1073898548);

    pub const S1M1AR: *volatile packed struct(u32) {
        M1A: u32,
    } = @ptrFromInt(1073898552);

    pub const S1FCR: *volatile packed struct(u32) {
        FTH: u2,
        DMDIS: u1,
        FS: u3,
        __reserved__96: u1,
        FEIE: u1,
        __reserved__97: u24,
    } = @ptrFromInt(1073898556);

    pub const S2CR: *volatile packed struct(u32) {
        EN: u1,
        DMEIE: u1,
        TEIE: u1,
        HTIE: u1,
        TCIE: u1,
        PFCTRL: u1,
        DIR: u2,
        CIRC: u1,
        PINC: u1,
        MINC: u1,
        PSIZE: u2,
        MSIZE: u2,
        PINCOS: u1,
        PL: u2,
        DBM: u1,
        CT: u1,
        ACK: u1,
        PBURST: u2,
        MBURST: u2,
        CHSEL: u3,
        __reserved__98: u4,
    } = @ptrFromInt(1073898560);

    pub const S2NDTR: *volatile packed struct(u32) {
        NDT: u16,
        __reserved__99: u16,
    } = @ptrFromInt(1073898564);

    pub const S2PAR: *volatile packed struct(u32) {
        PA: u32,
    } = @ptrFromInt(1073898568);

    pub const S2M0AR: *volatile packed struct(u32) {
        M0A: u32,
    } = @ptrFromInt(1073898572);

    pub const S2M1AR: *volatile packed struct(u32) {
        M1A: u32,
    } = @ptrFromInt(1073898576);

    pub const S2FCR: *volatile packed struct(u32) {
        FTH: u2,
        DMDIS: u1,
        FS: u3,
        __reserved__100: u1,
        FEIE: u1,
        __reserved__101: u24,
    } = @ptrFromInt(1073898580);

    pub const S3CR: *volatile packed struct(u32) {
        EN: u1,
        DMEIE: u1,
        TEIE: u1,
        HTIE: u1,
        TCIE: u1,
        PFCTRL: u1,
        DIR: u2,
        CIRC: u1,
        PINC: u1,
        MINC: u1,
        PSIZE: u2,
        MSIZE: u2,
        PINCOS: u1,
        PL: u2,
        DBM: u1,
        CT: u1,
        ACK: u1,
        PBURST: u2,
        MBURST: u2,
        CHSEL: u3,
        __reserved__102: u4,
    } = @ptrFromInt(1073898584);

    pub const S3NDTR: *volatile packed struct(u32) {
        NDT: u16,
        __reserved__103: u16,
    } = @ptrFromInt(1073898588);

    pub const S3PAR: *volatile packed struct(u32) {
        PA: u32,
    } = @ptrFromInt(1073898592);

    pub const S3M0AR: *volatile packed struct(u32) {
        M0A: u32,
    } = @ptrFromInt(1073898596);

    pub const S3M1AR: *volatile packed struct(u32) {
        M1A: u32,
    } = @ptrFromInt(1073898600);

    pub const S3FCR: *volatile packed struct(u32) {
        FTH: u2,
        DMDIS: u1,
        FS: u3,
        __reserved__104: u1,
        FEIE: u1,
        __reserved__105: u24,
    } = @ptrFromInt(1073898604);

    pub const S4CR: *volatile packed struct(u32) {
        EN: u1,
        DMEIE: u1,
        TEIE: u1,
        HTIE: u1,
        TCIE: u1,
        PFCTRL: u1,
        DIR: u2,
        CIRC: u1,
        PINC: u1,
        MINC: u1,
        PSIZE: u2,
        MSIZE: u2,
        PINCOS: u1,
        PL: u2,
        DBM: u1,
        CT: u1,
        ACK: u1,
        PBURST: u2,
        MBURST: u2,
        CHSEL: u3,
        __reserved__106: u4,
    } = @ptrFromInt(1073898608);

    pub const S4NDTR: *volatile packed struct(u32) {
        NDT: u16,
        __reserved__107: u16,
    } = @ptrFromInt(1073898612);

    pub const S4PAR: *volatile packed struct(u32) {
        PA: u32,
    } = @ptrFromInt(1073898616);

    pub const S4M0AR: *volatile packed struct(u32) {
        M0A: u32,
    } = @ptrFromInt(1073898620);

    pub const S4M1AR: *volatile packed struct(u32) {
        M1A: u32,
    } = @ptrFromInt(1073898624);

    pub const S4FCR: *volatile packed struct(u32) {
        FTH: u2,
        DMDIS: u1,
        FS: u3,
        __reserved__108: u1,
        FEIE: u1,
        __reserved__109: u24,
    } = @ptrFromInt(1073898628);

    pub const S5CR: *volatile packed struct(u32) {
        EN: u1,
        DMEIE: u1,
        TEIE: u1,
        HTIE: u1,
        TCIE: u1,
        PFCTRL: u1,
        DIR: u2,
        CIRC: u1,
        PINC: u1,
        MINC: u1,
        PSIZE: u2,
        MSIZE: u2,
        PINCOS: u1,
        PL: u2,
        DBM: u1,
        CT: u1,
        ACK: u1,
        PBURST: u2,
        MBURST: u2,
        CHSEL: u3,
        __reserved__110: u4,
    } = @ptrFromInt(1073898632);

    pub const S5NDTR: *volatile packed struct(u32) {
        NDT: u16,
        __reserved__111: u16,
    } = @ptrFromInt(1073898636);

    pub const S5PAR: *volatile packed struct(u32) {
        PA: u32,
    } = @ptrFromInt(1073898640);

    pub const S5M0AR: *volatile packed struct(u32) {
        M0A: u32,
    } = @ptrFromInt(1073898644);

    pub const S5M1AR: *volatile packed struct(u32) {
        M1A: u32,
    } = @ptrFromInt(1073898648);

    pub const S5FCR: *volatile packed struct(u32) {
        FTH: u2,
        DMDIS: u1,
        FS: u3,
        __reserved__112: u1,
        FEIE: u1,
        __reserved__113: u24,
    } = @ptrFromInt(1073898652);

    pub const S6CR: *volatile packed struct(u32) {
        EN: u1,
        DMEIE: u1,
        TEIE: u1,
        HTIE: u1,
        TCIE: u1,
        PFCTRL: u1,
        DIR: u2,
        CIRC: u1,
        PINC: u1,
        MINC: u1,
        PSIZE: u2,
        MSIZE: u2,
        PINCOS: u1,
        PL: u2,
        DBM: u1,
        CT: u1,
        ACK: u1,
        PBURST: u2,
        MBURST: u2,
        CHSEL: u3,
        __reserved__114: u4,
    } = @ptrFromInt(1073898656);

    pub const S6NDTR: *volatile packed struct(u32) {
        NDT: u16,
        __reserved__115: u16,
    } = @ptrFromInt(1073898660);

    pub const S6PAR: *volatile packed struct(u32) {
        PA: u32,
    } = @ptrFromInt(1073898664);

    pub const S6M0AR: *volatile packed struct(u32) {
        M0A: u32,
    } = @ptrFromInt(1073898668);

    pub const S6M1AR: *volatile packed struct(u32) {
        M1A: u32,
    } = @ptrFromInt(1073898672);

    pub const S6FCR: *volatile packed struct(u32) {
        FTH: u2,
        DMDIS: u1,
        FS: u3,
        __reserved__116: u1,
        FEIE: u1,
        __reserved__117: u24,
    } = @ptrFromInt(1073898676);

    pub const S7CR: *volatile packed struct(u32) {
        EN: u1,
        DMEIE: u1,
        TEIE: u1,
        HTIE: u1,
        TCIE: u1,
        PFCTRL: u1,
        DIR: u2,
        CIRC: u1,
        PINC: u1,
        MINC: u1,
        PSIZE: u2,
        MSIZE: u2,
        PINCOS: u1,
        PL: u2,
        DBM: u1,
        CT: u1,
        ACK: u1,
        PBURST: u2,
        MBURST: u2,
        CHSEL: u3,
        __reserved__118: u4,
    } = @ptrFromInt(1073898680);

    pub const S7NDTR: *volatile packed struct(u32) {
        NDT: u16,
        __reserved__119: u16,
    } = @ptrFromInt(1073898684);

    pub const S7PAR: *volatile packed struct(u32) {
        PA: u32,
    } = @ptrFromInt(1073898688);

    pub const S7M0AR: *volatile packed struct(u32) {
        M0A: u32,
    } = @ptrFromInt(1073898692);

    pub const S7M1AR: *volatile packed struct(u32) {
        M1A: u32,
    } = @ptrFromInt(1073898696);

    pub const S7FCR: *volatile packed struct(u32) {
        FTH: u2,
        DMDIS: u1,
        FS: u3,
        __reserved__120: u1,
        FEIE: u1,
        __reserved__121: u24,
    } = @ptrFromInt(1073898700);
};

pub const DMA1 = struct {
    pub const LISR: *volatile packed struct(u32) {
        FEIF0: u1,
        __reserved__122: u1,
        DMEIF0: u1,
        TEIF0: u1,
        HTIF0: u1,
        TCIF0: u1,
        FEIF1: u1,
        __reserved__123: u1,
        DMEIF1: u1,
        TEIF1: u1,
        HTIF1: u1,
        TCIF1: u1,
        __reserved__124: u4,
        FEIF2: u1,
        __reserved__125: u1,
        DMEIF2: u1,
        TEIF2: u1,
        HTIF2: u1,
        TCIF2: u1,
        FEIF3: u1,
        __reserved__126: u1,
        DMEIF3: u1,
        TEIF3: u1,
        HTIF3: u1,
        TCIF3: u1,
        __reserved__127: u4,
    } = @ptrFromInt(1073897472);

    pub const HISR: *volatile packed struct(u32) {
        FEIF4: u1,
        __reserved__128: u1,
        DMEIF4: u1,
        TEIF4: u1,
        HTIF4: u1,
        TCIF4: u1,
        FEIF5: u1,
        __reserved__129: u1,
        DMEIF5: u1,
        TEIF5: u1,
        HTIF5: u1,
        TCIF5: u1,
        __reserved__130: u4,
        FEIF6: u1,
        __reserved__131: u1,
        DMEIF6: u1,
        TEIF6: u1,
        HTIF6: u1,
        TCIF6: u1,
        FEIF7: u1,
        __reserved__132: u1,
        DMEIF7: u1,
        TEIF7: u1,
        HTIF7: u1,
        TCIF7: u1,
        __reserved__133: u4,
    } = @ptrFromInt(1073897476);

    pub const LIFCR: *volatile packed struct(u32) {
        CFEIF0: u1,
        __reserved__134: u1,
        CDMEIF0: u1,
        CTEIF0: u1,
        CHTIF0: u1,
        CTCIF0: u1,
        CFEIF1: u1,
        __reserved__135: u1,
        CDMEIF1: u1,
        CTEIF1: u1,
        CHTIF1: u1,
        CTCIF1: u1,
        __reserved__136: u4,
        CFEIF2: u1,
        __reserved__137: u1,
        CDMEIF2: u1,
        CTEIF2: u1,
        CHTIF2: u1,
        CTCIF2: u1,
        CFEIF3: u1,
        __reserved__138: u1,
        CDMEIF3: u1,
        CTEIF3: u1,
        CHTIF3: u1,
        CTCIF3: u1,
        __reserved__139: u4,
    } = @ptrFromInt(1073897480);

    pub const HIFCR: *volatile packed struct(u32) {
        CFEIF4: u1,
        __reserved__140: u1,
        CDMEIF4: u1,
        CTEIF4: u1,
        CHTIF4: u1,
        CTCIF4: u1,
        CFEIF5: u1,
        __reserved__141: u1,
        CDMEIF5: u1,
        CTEIF5: u1,
        CHTIF5: u1,
        CTCIF5: u1,
        __reserved__142: u4,
        CFEIF6: u1,
        __reserved__143: u1,
        CDMEIF6: u1,
        CTEIF6: u1,
        CHTIF6: u1,
        CTCIF6: u1,
        CFEIF7: u1,
        __reserved__144: u1,
        CDMEIF7: u1,
        CTEIF7: u1,
        CHTIF7: u1,
        CTCIF7: u1,
        __reserved__145: u4,
    } = @ptrFromInt(1073897484);

    pub const S0CR: *volatile packed struct(u32) {
        EN: u1,
        DMEIE: u1,
        TEIE: u1,
        HTIE: u1,
        TCIE: u1,
        PFCTRL: u1,
        DIR: u2,
        CIRC: u1,
        PINC: u1,
        MINC: u1,
        PSIZE: u2,
        MSIZE: u2,
        PINCOS: u1,
        PL: u2,
        DBM: u1,
        CT: u1,
        __reserved__146: u1,
        PBURST: u2,
        MBURST: u2,
        CHSEL: u3,
        __reserved__147: u4,
    } = @ptrFromInt(1073897488);

    pub const S0NDTR: *volatile packed struct(u32) {
        NDT: u16,
        __reserved__148: u16,
    } = @ptrFromInt(1073897492);

    pub const S0PAR: *volatile packed struct(u32) {
        PA: u32,
    } = @ptrFromInt(1073897496);

    pub const S0M0AR: *volatile packed struct(u32) {
        M0A: u32,
    } = @ptrFromInt(1073897500);

    pub const S0M1AR: *volatile packed struct(u32) {
        M1A: u32,
    } = @ptrFromInt(1073897504);

    pub const S0FCR: *volatile packed struct(u32) {
        FTH: u2,
        DMDIS: u1,
        FS: u3,
        __reserved__149: u1,
        FEIE: u1,
        __reserved__150: u24,
    } = @ptrFromInt(1073897508);

    pub const S1CR: *volatile packed struct(u32) {
        EN: u1,
        DMEIE: u1,
        TEIE: u1,
        HTIE: u1,
        TCIE: u1,
        PFCTRL: u1,
        DIR: u2,
        CIRC: u1,
        PINC: u1,
        MINC: u1,
        PSIZE: u2,
        MSIZE: u2,
        PINCOS: u1,
        PL: u2,
        DBM: u1,
        CT: u1,
        ACK: u1,
        PBURST: u2,
        MBURST: u2,
        CHSEL: u3,
        __reserved__151: u4,
    } = @ptrFromInt(1073897512);

    pub const S1NDTR: *volatile packed struct(u32) {
        NDT: u16,
        __reserved__152: u16,
    } = @ptrFromInt(1073897516);

    pub const S1PAR: *volatile packed struct(u32) {
        PA: u32,
    } = @ptrFromInt(1073897520);

    pub const S1M0AR: *volatile packed struct(u32) {
        M0A: u32,
    } = @ptrFromInt(1073897524);

    pub const S1M1AR: *volatile packed struct(u32) {
        M1A: u32,
    } = @ptrFromInt(1073897528);

    pub const S1FCR: *volatile packed struct(u32) {
        FTH: u2,
        DMDIS: u1,
        FS: u3,
        __reserved__153: u1,
        FEIE: u1,
        __reserved__154: u24,
    } = @ptrFromInt(1073897532);

    pub const S2CR: *volatile packed struct(u32) {
        EN: u1,
        DMEIE: u1,
        TEIE: u1,
        HTIE: u1,
        TCIE: u1,
        PFCTRL: u1,
        DIR: u2,
        CIRC: u1,
        PINC: u1,
        MINC: u1,
        PSIZE: u2,
        MSIZE: u2,
        PINCOS: u1,
        PL: u2,
        DBM: u1,
        CT: u1,
        ACK: u1,
        PBURST: u2,
        MBURST: u2,
        CHSEL: u3,
        __reserved__155: u4,
    } = @ptrFromInt(1073897536);

    pub const S2NDTR: *volatile packed struct(u32) {
        NDT: u16,
        __reserved__156: u16,
    } = @ptrFromInt(1073897540);

    pub const S2PAR: *volatile packed struct(u32) {
        PA: u32,
    } = @ptrFromInt(1073897544);

    pub const S2M0AR: *volatile packed struct(u32) {
        M0A: u32,
    } = @ptrFromInt(1073897548);

    pub const S2M1AR: *volatile packed struct(u32) {
        M1A: u32,
    } = @ptrFromInt(1073897552);

    pub const S2FCR: *volatile packed struct(u32) {
        FTH: u2,
        DMDIS: u1,
        FS: u3,
        __reserved__157: u1,
        FEIE: u1,
        __reserved__158: u24,
    } = @ptrFromInt(1073897556);

    pub const S3CR: *volatile packed struct(u32) {
        EN: u1,
        DMEIE: u1,
        TEIE: u1,
        HTIE: u1,
        TCIE: u1,
        PFCTRL: u1,
        DIR: u2,
        CIRC: u1,
        PINC: u1,
        MINC: u1,
        PSIZE: u2,
        MSIZE: u2,
        PINCOS: u1,
        PL: u2,
        DBM: u1,
        CT: u1,
        ACK: u1,
        PBURST: u2,
        MBURST: u2,
        CHSEL: u3,
        __reserved__159: u4,
    } = @ptrFromInt(1073897560);

    pub const S3NDTR: *volatile packed struct(u32) {
        NDT: u16,
        __reserved__160: u16,
    } = @ptrFromInt(1073897564);

    pub const S3PAR: *volatile packed struct(u32) {
        PA: u32,
    } = @ptrFromInt(1073897568);

    pub const S3M0AR: *volatile packed struct(u32) {
        M0A: u32,
    } = @ptrFromInt(1073897572);

    pub const S3M1AR: *volatile packed struct(u32) {
        M1A: u32,
    } = @ptrFromInt(1073897576);

    pub const S3FCR: *volatile packed struct(u32) {
        FTH: u2,
        DMDIS: u1,
        FS: u3,
        __reserved__161: u1,
        FEIE: u1,
        __reserved__162: u24,
    } = @ptrFromInt(1073897580);

    pub const S4CR: *volatile packed struct(u32) {
        EN: u1,
        DMEIE: u1,
        TEIE: u1,
        HTIE: u1,
        TCIE: u1,
        PFCTRL: u1,
        DIR: u2,
        CIRC: u1,
        PINC: u1,
        MINC: u1,
        PSIZE: u2,
        MSIZE: u2,
        PINCOS: u1,
        PL: u2,
        DBM: u1,
        CT: u1,
        ACK: u1,
        PBURST: u2,
        MBURST: u2,
        CHSEL: u3,
        __reserved__163: u4,
    } = @ptrFromInt(1073897584);

    pub const S4NDTR: *volatile packed struct(u32) {
        NDT: u16,
        __reserved__164: u16,
    } = @ptrFromInt(1073897588);

    pub const S4PAR: *volatile packed struct(u32) {
        PA: u32,
    } = @ptrFromInt(1073897592);

    pub const S4M0AR: *volatile packed struct(u32) {
        M0A: u32,
    } = @ptrFromInt(1073897596);

    pub const S4M1AR: *volatile packed struct(u32) {
        M1A: u32,
    } = @ptrFromInt(1073897600);

    pub const S4FCR: *volatile packed struct(u32) {
        FTH: u2,
        DMDIS: u1,
        FS: u3,
        __reserved__165: u1,
        FEIE: u1,
        __reserved__166: u24,
    } = @ptrFromInt(1073897604);

    pub const S5CR: *volatile packed struct(u32) {
        EN: u1,
        DMEIE: u1,
        TEIE: u1,
        HTIE: u1,
        TCIE: u1,
        PFCTRL: u1,
        DIR: u2,
        CIRC: u1,
        PINC: u1,
        MINC: u1,
        PSIZE: u2,
        MSIZE: u2,
        PINCOS: u1,
        PL: u2,
        DBM: u1,
        CT: u1,
        ACK: u1,
        PBURST: u2,
        MBURST: u2,
        CHSEL: u3,
        __reserved__167: u4,
    } = @ptrFromInt(1073897608);

    pub const S5NDTR: *volatile packed struct(u32) {
        NDT: u16,
        __reserved__168: u16,
    } = @ptrFromInt(1073897612);

    pub const S5PAR: *volatile packed struct(u32) {
        PA: u32,
    } = @ptrFromInt(1073897616);

    pub const S5M0AR: *volatile packed struct(u32) {
        M0A: u32,
    } = @ptrFromInt(1073897620);

    pub const S5M1AR: *volatile packed struct(u32) {
        M1A: u32,
    } = @ptrFromInt(1073897624);

    pub const S5FCR: *volatile packed struct(u32) {
        FTH: u2,
        DMDIS: u1,
        FS: u3,
        __reserved__169: u1,
        FEIE: u1,
        __reserved__170: u24,
    } = @ptrFromInt(1073897628);

    pub const S6CR: *volatile packed struct(u32) {
        EN: u1,
        DMEIE: u1,
        TEIE: u1,
        HTIE: u1,
        TCIE: u1,
        PFCTRL: u1,
        DIR: u2,
        CIRC: u1,
        PINC: u1,
        MINC: u1,
        PSIZE: u2,
        MSIZE: u2,
        PINCOS: u1,
        PL: u2,
        DBM: u1,
        CT: u1,
        ACK: u1,
        PBURST: u2,
        MBURST: u2,
        CHSEL: u3,
        __reserved__171: u4,
    } = @ptrFromInt(1073897632);

    pub const S6NDTR: *volatile packed struct(u32) {
        NDT: u16,
        __reserved__172: u16,
    } = @ptrFromInt(1073897636);

    pub const S6PAR: *volatile packed struct(u32) {
        PA: u32,
    } = @ptrFromInt(1073897640);

    pub const S6M0AR: *volatile packed struct(u32) {
        M0A: u32,
    } = @ptrFromInt(1073897644);

    pub const S6M1AR: *volatile packed struct(u32) {
        M1A: u32,
    } = @ptrFromInt(1073897648);

    pub const S6FCR: *volatile packed struct(u32) {
        FTH: u2,
        DMDIS: u1,
        FS: u3,
        __reserved__173: u1,
        FEIE: u1,
        __reserved__174: u24,
    } = @ptrFromInt(1073897652);

    pub const S7CR: *volatile packed struct(u32) {
        EN: u1,
        DMEIE: u1,
        TEIE: u1,
        HTIE: u1,
        TCIE: u1,
        PFCTRL: u1,
        DIR: u2,
        CIRC: u1,
        PINC: u1,
        MINC: u1,
        PSIZE: u2,
        MSIZE: u2,
        PINCOS: u1,
        PL: u2,
        DBM: u1,
        CT: u1,
        ACK: u1,
        PBURST: u2,
        MBURST: u2,
        CHSEL: u3,
        __reserved__175: u4,
    } = @ptrFromInt(1073897656);

    pub const S7NDTR: *volatile packed struct(u32) {
        NDT: u16,
        __reserved__176: u16,
    } = @ptrFromInt(1073897660);

    pub const S7PAR: *volatile packed struct(u32) {
        PA: u32,
    } = @ptrFromInt(1073897664);

    pub const S7M0AR: *volatile packed struct(u32) {
        M0A: u32,
    } = @ptrFromInt(1073897668);

    pub const S7M1AR: *volatile packed struct(u32) {
        M1A: u32,
    } = @ptrFromInt(1073897672);

    pub const S7FCR: *volatile packed struct(u32) {
        FTH: u2,
        DMDIS: u1,
        FS: u3,
        __reserved__177: u1,
        FEIE: u1,
        __reserved__178: u24,
    } = @ptrFromInt(1073897676);
};

pub const RCC = struct {
    pub const CR: *volatile packed struct(u32) {
        HSION: u1,
        HSIRDY: u1,
        __reserved__179: u1,
        HSITRIM: u5,
        HSICAL: u8,
        HSEON: u1,
        HSERDY: u1,
        HSEBYP: u1,
        CSSON: u1,
        __reserved__180: u4,
        PLLON: u1,
        PLLRDY: u1,
        PLLI2SON: u1,
        PLLI2SRDY: u1,
        __reserved__181: u4,
    } = @ptrFromInt(1073887232);

    pub const PLLCFGR: *volatile packed struct(u32) {
        PLLM0: u1,
        PLLM1: u1,
        PLLM2: u1,
        PLLM3: u1,
        PLLM4: u1,
        PLLM5: u1,
        PLLN0: u1,
        PLLN1: u1,
        PLLN2: u1,
        PLLN3: u1,
        PLLN4: u1,
        PLLN5: u1,
        PLLN6: u1,
        PLLN7: u1,
        PLLN8: u1,
        __reserved__182: u1,
        PLLP0: u1,
        PLLP1: u1,
        __reserved__183: u4,
        PLLSRC: u1,
        __reserved__184: u1,
        PLLQ0: u1,
        PLLQ1: u1,
        PLLQ2: u1,
        PLLQ3: u1,
        __reserved__185: u4,
    } = @ptrFromInt(1073887236);

    pub const CFGR: *volatile packed struct(u32) {
        SW0: u1,
        SW1: u1,
        SWS0: u1,
        SWS1: u1,
        HPRE: u4,
        __reserved__186: u2,
        PPRE1: u3,
        PPRE2: u3,
        RTCPRE: u5,
        MCO1: u2,
        I2SSRC: u1,
        MCO1PRE: u3,
        MCO2PRE: u3,
        MCO2: u2,
    } = @ptrFromInt(1073887240);

    pub const CIR: *volatile packed struct(u32) {
        LSIRDYF: u1,
        LSERDYF: u1,
        HSIRDYF: u1,
        HSERDYF: u1,
        PLLRDYF: u1,
        PLLI2SRDYF: u1,
        __reserved__187: u1,
        CSSF: u1,
        LSIRDYIE: u1,
        LSERDYIE: u1,
        HSIRDYIE: u1,
        HSERDYIE: u1,
        PLLRDYIE: u1,
        PLLI2SRDYIE: u1,
        __reserved__188: u2,
        LSIRDYC: u1,
        LSERDYC: u1,
        HSIRDYC: u1,
        HSERDYC: u1,
        PLLRDYC: u1,
        PLLI2SRDYC: u1,
        __reserved__189: u1,
        CSSC: u1,
        __reserved__190: u8,
    } = @ptrFromInt(1073887244);

    pub const AHB1RSTR: *volatile packed struct(u32) {
        GPIOARST: u1,
        GPIOBRST: u1,
        GPIOCRST: u1,
        GPIODRST: u1,
        GPIOERST: u1,
        GPIOFRST: u1,
        GPIOGRST: u1,
        GPIOHRST: u1,
        GPIOIRST: u1,
        __reserved__191: u3,
        CRCRST: u1,
        __reserved__192: u8,
        DMA1RST: u1,
        DMA2RST: u1,
        __reserved__193: u2,
        ETHMACRST: u1,
        __reserved__194: u3,
        OTGHSRST: u1,
        __reserved__195: u2,
    } = @ptrFromInt(1073887248);

    pub const AHB2RSTR: *volatile packed struct(u32) {
        DCMIRST: u1,
        __reserved__196: u5,
        RNGRST: u1,
        OTGFSRST: u1,
        __reserved__197: u24,
    } = @ptrFromInt(1073887252);

    pub const AHB3RSTR: *volatile packed struct(u32) {
        FSMCRST: u1,
        __reserved__198: u31,
    } = @ptrFromInt(1073887256);

    pub const APB1RSTR: *volatile packed struct(u32) {
        TIM2RST: u1,
        TIM3RST: u1,
        TIM4RST: u1,
        TIM5RST: u1,
        TIM6RST: u1,
        TIM7RST: u1,
        TIM12RST: u1,
        TIM13RST: u1,
        TIM14RST: u1,
        __reserved__199: u2,
        WWDGRST: u1,
        __reserved__200: u2,
        SPI2RST: u1,
        SPI3RST: u1,
        __reserved__201: u1,
        UART2RST: u1,
        UART3RST: u1,
        UART4RST: u1,
        UART5RST: u1,
        I2C1RST: u1,
        I2C2RST: u1,
        I2C3RST: u1,
        __reserved__202: u1,
        CAN1RST: u1,
        CAN2RST: u1,
        __reserved__203: u1,
        PWRRST: u1,
        DACRST: u1,
        __reserved__204: u2,
    } = @ptrFromInt(1073887264);

    pub const APB2RSTR: *volatile packed struct(u32) {
        TIM1RST: u1,
        TIM8RST: u1,
        __reserved__205: u2,
        USART1RST: u1,
        USART6RST: u1,
        __reserved__206: u2,
        ADCRST: u1,
        __reserved__207: u2,
        SDIORST: u1,
        SPI1RST: u1,
        __reserved__208: u1,
        SYSCFGRST: u1,
        __reserved__209: u1,
        TIM9RST: u1,
        TIM10RST: u1,
        TIM11RST: u1,
        __reserved__210: u13,
    } = @ptrFromInt(1073887268);

    pub const AHB1ENR: *volatile packed struct(u32) {
        GPIOAEN: u1,
        GPIOBEN: u1,
        GPIOCEN: u1,
        GPIODEN: u1,
        GPIOEEN: u1,
        GPIOFEN: u1,
        GPIOGEN: u1,
        GPIOHEN: u1,
        GPIOIEN: u1,
        __reserved__211: u3,
        CRCEN: u1,
        __reserved__212: u5,
        BKPSRAMEN: u1,
        __reserved__213: u1,
        CCMDATARAMEN: u1,
        DMA1EN: u1,
        DMA2EN: u1,
        __reserved__214: u2,
        ETHMACEN: u1,
        ETHMACTXEN: u1,
        ETHMACRXEN: u1,
        ETHMACPTPEN: u1,
        OTGHSEN: u1,
        OTGHSULPIEN: u1,
        __reserved__215: u1,
    } = @ptrFromInt(1073887280);

    pub const AHB2ENR: *volatile packed struct(u32) {
        DCMIEN: u1,
        __reserved__216: u5,
        RNGEN: u1,
        OTGFSEN: u1,
        __reserved__217: u24,
    } = @ptrFromInt(1073887284);

    pub const AHB3ENR: *volatile packed struct(u32) {
        FSMCEN: u1,
        __reserved__218: u31,
    } = @ptrFromInt(1073887288);

    pub const APB1ENR: *volatile packed struct(u32) {
        TIM2EN: u1,
        TIM3EN: u1,
        TIM4EN: u1,
        TIM5EN: u1,
        TIM6EN: u1,
        TIM7EN: u1,
        TIM12EN: u1,
        TIM13EN: u1,
        TIM14EN: u1,
        __reserved__219: u2,
        WWDGEN: u1,
        __reserved__220: u2,
        SPI2EN: u1,
        SPI3EN: u1,
        __reserved__221: u1,
        USART2EN: u1,
        USART3EN: u1,
        UART4EN: u1,
        UART5EN: u1,
        I2C1EN: u1,
        I2C2EN: u1,
        I2C3EN: u1,
        __reserved__222: u1,
        CAN1EN: u1,
        CAN2EN: u1,
        __reserved__223: u1,
        PWREN: u1,
        DACEN: u1,
        __reserved__224: u2,
    } = @ptrFromInt(1073887296);

    pub const APB2ENR: *volatile packed struct(u32) {
        TIM1EN: u1,
        TIM8EN: u1,
        __reserved__225: u2,
        USART1EN: u1,
        USART6EN: u1,
        __reserved__226: u2,
        ADC1EN: u1,
        ADC2EN: u1,
        ADC3EN: u1,
        SDIOEN: u1,
        SPI1EN: u1,
        __reserved__227: u1,
        SYSCFGEN: u1,
        __reserved__228: u1,
        TIM9EN: u1,
        TIM10EN: u1,
        TIM11EN: u1,
        __reserved__229: u13,
    } = @ptrFromInt(1073887300);

    pub const AHB1LPENR: *volatile packed struct(u32) {
        GPIOALPEN: u1,
        GPIOBLPEN: u1,
        GPIOCLPEN: u1,
        GPIODLPEN: u1,
        GPIOELPEN: u1,
        GPIOFLPEN: u1,
        GPIOGLPEN: u1,
        GPIOHLPEN: u1,
        GPIOILPEN: u1,
        __reserved__230: u3,
        CRCLPEN: u1,
        __reserved__231: u2,
        FLITFLPEN: u1,
        SRAM1LPEN: u1,
        SRAM2LPEN: u1,
        BKPSRAMLPEN: u1,
        __reserved__232: u2,
        DMA1LPEN: u1,
        DMA2LPEN: u1,
        __reserved__233: u2,
        ETHMACLPEN: u1,
        ETHMACTXLPEN: u1,
        ETHMACRXLPEN: u1,
        ETHMACPTPLPEN: u1,
        OTGHSLPEN: u1,
        OTGHSULPILPEN: u1,
        __reserved__234: u1,
    } = @ptrFromInt(1073887312);

    pub const AHB2LPENR: *volatile packed struct(u32) {
        DCMILPEN: u1,
        __reserved__235: u5,
        RNGLPEN: u1,
        OTGFSLPEN: u1,
        __reserved__236: u24,
    } = @ptrFromInt(1073887316);

    pub const AHB3LPENR: *volatile packed struct(u32) {
        FSMCLPEN: u1,
        __reserved__237: u31,
    } = @ptrFromInt(1073887320);

    pub const APB1LPENR: *volatile packed struct(u32) {
        TIM2LPEN: u1,
        TIM3LPEN: u1,
        TIM4LPEN: u1,
        TIM5LPEN: u1,
        TIM6LPEN: u1,
        TIM7LPEN: u1,
        TIM12LPEN: u1,
        TIM13LPEN: u1,
        TIM14LPEN: u1,
        __reserved__238: u2,
        WWDGLPEN: u1,
        __reserved__239: u2,
        SPI2LPEN: u1,
        SPI3LPEN: u1,
        __reserved__240: u1,
        USART2LPEN: u1,
        USART3LPEN: u1,
        UART4LPEN: u1,
        UART5LPEN: u1,
        I2C1LPEN: u1,
        I2C2LPEN: u1,
        I2C3LPEN: u1,
        __reserved__241: u1,
        CAN1LPEN: u1,
        CAN2LPEN: u1,
        __reserved__242: u1,
        PWRLPEN: u1,
        DACLPEN: u1,
        __reserved__243: u2,
    } = @ptrFromInt(1073887328);

    pub const APB2LPENR: *volatile packed struct(u32) {
        TIM1LPEN: u1,
        TIM8LPEN: u1,
        __reserved__244: u2,
        USART1LPEN: u1,
        USART6LPEN: u1,
        __reserved__245: u2,
        ADC1LPEN: u1,
        ADC2LPEN: u1,
        ADC3LPEN: u1,
        SDIOLPEN: u1,
        SPI1LPEN: u1,
        __reserved__246: u1,
        SYSCFGLPEN: u1,
        __reserved__247: u1,
        TIM9LPEN: u1,
        TIM10LPEN: u1,
        TIM11LPEN: u1,
        __reserved__248: u13,
    } = @ptrFromInt(1073887332);

    pub const BDCR: *volatile packed struct(u32) {
        LSEON: u1,
        LSERDY: u1,
        LSEBYP: u1,
        __reserved__249: u5,
        RTCSEL0: u1,
        RTCSEL1: u1,
        __reserved__250: u5,
        RTCEN: u1,
        BDRST: u1,
        __reserved__251: u15,
    } = @ptrFromInt(1073887344);

    pub const CSR: *volatile packed struct(u32) {
        LSION: u1,
        LSIRDY: u1,
        __reserved__252: u22,
        RMVF: u1,
        BORRSTF: u1,
        PADRSTF: u1,
        PORRSTF: u1,
        SFTRSTF: u1,
        WDGRSTF: u1,
        WWDGRSTF: u1,
        LPWRRSTF: u1,
    } = @ptrFromInt(1073887348);

    pub const SSCGR: *volatile packed struct(u32) {
        MODPER: u13,
        INCSTEP: u15,
        __reserved__253: u2,
        SPREADSEL: u1,
        SSCGEN: u1,
    } = @ptrFromInt(1073887360);

    pub const PLLI2SCFGR: *volatile packed struct(u32) {
        __reserved__254: u6,
        PLLI2SNx: u9,
        __reserved__255: u13,
        PLLI2SRx: u3,
        __reserved__256: u1,
    } = @ptrFromInt(1073887364);
};

pub const GPIOI = struct {
    pub const MODER: *volatile packed struct(u32) {
        MODER0: u2,
        MODER1: u2,
        MODER2: u2,
        MODER3: u2,
        MODER4: u2,
        MODER5: u2,
        MODER6: u2,
        MODER7: u2,
        MODER8: u2,
        MODER9: u2,
        MODER10: u2,
        MODER11: u2,
        MODER12: u2,
        MODER13: u2,
        MODER14: u2,
        MODER15: u2,
    } = @ptrFromInt(1073881088);

    pub const OTYPER: *volatile packed struct(u32) {
        OT0: u1,
        OT1: u1,
        OT2: u1,
        OT3: u1,
        OT4: u1,
        OT5: u1,
        OT6: u1,
        OT7: u1,
        OT8: u1,
        OT9: u1,
        OT10: u1,
        OT11: u1,
        OT12: u1,
        OT13: u1,
        OT14: u1,
        OT15: u1,
        __reserved__257: u16,
    } = @ptrFromInt(1073881092);

    pub const OSPEEDR: *volatile packed struct(u32) {
        OSPEEDR0: u2,
        OSPEEDR1: u2,
        OSPEEDR2: u2,
        OSPEEDR3: u2,
        OSPEEDR4: u2,
        OSPEEDR5: u2,
        OSPEEDR6: u2,
        OSPEEDR7: u2,
        OSPEEDR8: u2,
        OSPEEDR9: u2,
        OSPEEDR10: u2,
        OSPEEDR11: u2,
        OSPEEDR12: u2,
        OSPEEDR13: u2,
        OSPEEDR14: u2,
        OSPEEDR15: u2,
    } = @ptrFromInt(1073881096);

    pub const PUPDR: *volatile packed struct(u32) {
        PUPDR0: u2,
        PUPDR1: u2,
        PUPDR2: u2,
        PUPDR3: u2,
        PUPDR4: u2,
        PUPDR5: u2,
        PUPDR6: u2,
        PUPDR7: u2,
        PUPDR8: u2,
        PUPDR9: u2,
        PUPDR10: u2,
        PUPDR11: u2,
        PUPDR12: u2,
        PUPDR13: u2,
        PUPDR14: u2,
        PUPDR15: u2,
    } = @ptrFromInt(1073881100);

    pub const IDR: *volatile packed struct(u32) {
        IDR0: u1,
        IDR1: u1,
        IDR2: u1,
        IDR3: u1,
        IDR4: u1,
        IDR5: u1,
        IDR6: u1,
        IDR7: u1,
        IDR8: u1,
        IDR9: u1,
        IDR10: u1,
        IDR11: u1,
        IDR12: u1,
        IDR13: u1,
        IDR14: u1,
        IDR15: u1,
        __reserved__258: u16,
    } = @ptrFromInt(1073881104);

    pub const ODR: *volatile packed struct(u32) {
        ODR0: u1,
        ODR1: u1,
        ODR2: u1,
        ODR3: u1,
        ODR4: u1,
        ODR5: u1,
        ODR6: u1,
        ODR7: u1,
        ODR8: u1,
        ODR9: u1,
        ODR10: u1,
        ODR11: u1,
        ODR12: u1,
        ODR13: u1,
        ODR14: u1,
        ODR15: u1,
        __reserved__259: u16,
    } = @ptrFromInt(1073881108);

    pub const BSRR: *volatile packed struct(u32) {
        BS0: u1,
        BS1: u1,
        BS2: u1,
        BS3: u1,
        BS4: u1,
        BS5: u1,
        BS6: u1,
        BS7: u1,
        BS8: u1,
        BS9: u1,
        BS10: u1,
        BS11: u1,
        BS12: u1,
        BS13: u1,
        BS14: u1,
        BS15: u1,
        BR0: u1,
        BR1: u1,
        BR2: u1,
        BR3: u1,
        BR4: u1,
        BR5: u1,
        BR6: u1,
        BR7: u1,
        BR8: u1,
        BR9: u1,
        BR10: u1,
        BR11: u1,
        BR12: u1,
        BR13: u1,
        BR14: u1,
        BR15: u1,
    } = @ptrFromInt(1073881112);

    pub const LCKR: *volatile packed struct(u32) {
        LCK0: u1,
        LCK1: u1,
        LCK2: u1,
        LCK3: u1,
        LCK4: u1,
        LCK5: u1,
        LCK6: u1,
        LCK7: u1,
        LCK8: u1,
        LCK9: u1,
        LCK10: u1,
        LCK11: u1,
        LCK12: u1,
        LCK13: u1,
        LCK14: u1,
        LCK15: u1,
        LCKK: u1,
        __reserved__260: u15,
    } = @ptrFromInt(1073881116);

    pub const AFRL: *volatile packed struct(u32) {
        AFRL0: u4,
        AFRL1: u4,
        AFRL2: u4,
        AFRL3: u4,
        AFRL4: u4,
        AFRL5: u4,
        AFRL6: u4,
        AFRL7: u4,
    } = @ptrFromInt(1073881120);

    pub const AFRH: *volatile packed struct(u32) {
        AFRH8: u4,
        AFRH9: u4,
        AFRH10: u4,
        AFRH11: u4,
        AFRH12: u4,
        AFRH13: u4,
        AFRH14: u4,
        AFRH15: u4,
    } = @ptrFromInt(1073881124);
};

pub const GPIOH = struct {
    pub const MODER: *volatile packed struct(u32) {
        MODER0: u2,
        MODER1: u2,
        MODER2: u2,
        MODER3: u2,
        MODER4: u2,
        MODER5: u2,
        MODER6: u2,
        MODER7: u2,
        MODER8: u2,
        MODER9: u2,
        MODER10: u2,
        MODER11: u2,
        MODER12: u2,
        MODER13: u2,
        MODER14: u2,
        MODER15: u2,
    } = @ptrFromInt(1073880064);

    pub const OTYPER: *volatile packed struct(u32) {
        OT0: u1,
        OT1: u1,
        OT2: u1,
        OT3: u1,
        OT4: u1,
        OT5: u1,
        OT6: u1,
        OT7: u1,
        OT8: u1,
        OT9: u1,
        OT10: u1,
        OT11: u1,
        OT12: u1,
        OT13: u1,
        OT14: u1,
        OT15: u1,
        __reserved__261: u16,
    } = @ptrFromInt(1073880068);

    pub const OSPEEDR: *volatile packed struct(u32) {
        OSPEEDR0: u2,
        OSPEEDR1: u2,
        OSPEEDR2: u2,
        OSPEEDR3: u2,
        OSPEEDR4: u2,
        OSPEEDR5: u2,
        OSPEEDR6: u2,
        OSPEEDR7: u2,
        OSPEEDR8: u2,
        OSPEEDR9: u2,
        OSPEEDR10: u2,
        OSPEEDR11: u2,
        OSPEEDR12: u2,
        OSPEEDR13: u2,
        OSPEEDR14: u2,
        OSPEEDR15: u2,
    } = @ptrFromInt(1073880072);

    pub const PUPDR: *volatile packed struct(u32) {
        PUPDR0: u2,
        PUPDR1: u2,
        PUPDR2: u2,
        PUPDR3: u2,
        PUPDR4: u2,
        PUPDR5: u2,
        PUPDR6: u2,
        PUPDR7: u2,
        PUPDR8: u2,
        PUPDR9: u2,
        PUPDR10: u2,
        PUPDR11: u2,
        PUPDR12: u2,
        PUPDR13: u2,
        PUPDR14: u2,
        PUPDR15: u2,
    } = @ptrFromInt(1073880076);

    pub const IDR: *volatile packed struct(u32) {
        IDR0: u1,
        IDR1: u1,
        IDR2: u1,
        IDR3: u1,
        IDR4: u1,
        IDR5: u1,
        IDR6: u1,
        IDR7: u1,
        IDR8: u1,
        IDR9: u1,
        IDR10: u1,
        IDR11: u1,
        IDR12: u1,
        IDR13: u1,
        IDR14: u1,
        IDR15: u1,
        __reserved__262: u16,
    } = @ptrFromInt(1073880080);

    pub const ODR: *volatile packed struct(u32) {
        ODR0: u1,
        ODR1: u1,
        ODR2: u1,
        ODR3: u1,
        ODR4: u1,
        ODR5: u1,
        ODR6: u1,
        ODR7: u1,
        ODR8: u1,
        ODR9: u1,
        ODR10: u1,
        ODR11: u1,
        ODR12: u1,
        ODR13: u1,
        ODR14: u1,
        ODR15: u1,
        __reserved__263: u16,
    } = @ptrFromInt(1073880084);

    pub const BSRR: *volatile packed struct(u32) {
        BS0: u1,
        BS1: u1,
        BS2: u1,
        BS3: u1,
        BS4: u1,
        BS5: u1,
        BS6: u1,
        BS7: u1,
        BS8: u1,
        BS9: u1,
        BS10: u1,
        BS11: u1,
        BS12: u1,
        BS13: u1,
        BS14: u1,
        BS15: u1,
        BR0: u1,
        BR1: u1,
        BR2: u1,
        BR3: u1,
        BR4: u1,
        BR5: u1,
        BR6: u1,
        BR7: u1,
        BR8: u1,
        BR9: u1,
        BR10: u1,
        BR11: u1,
        BR12: u1,
        BR13: u1,
        BR14: u1,
        BR15: u1,
    } = @ptrFromInt(1073880088);

    pub const LCKR: *volatile packed struct(u32) {
        LCK0: u1,
        LCK1: u1,
        LCK2: u1,
        LCK3: u1,
        LCK4: u1,
        LCK5: u1,
        LCK6: u1,
        LCK7: u1,
        LCK8: u1,
        LCK9: u1,
        LCK10: u1,
        LCK11: u1,
        LCK12: u1,
        LCK13: u1,
        LCK14: u1,
        LCK15: u1,
        LCKK: u1,
        __reserved__264: u15,
    } = @ptrFromInt(1073880092);

    pub const AFRL: *volatile packed struct(u32) {
        AFRL0: u4,
        AFRL1: u4,
        AFRL2: u4,
        AFRL3: u4,
        AFRL4: u4,
        AFRL5: u4,
        AFRL6: u4,
        AFRL7: u4,
    } = @ptrFromInt(1073880096);

    pub const AFRH: *volatile packed struct(u32) {
        AFRH8: u4,
        AFRH9: u4,
        AFRH10: u4,
        AFRH11: u4,
        AFRH12: u4,
        AFRH13: u4,
        AFRH14: u4,
        AFRH15: u4,
    } = @ptrFromInt(1073880100);
};

pub const GPIOG = struct {
    pub const MODER: *volatile packed struct(u32) {
        MODER0: u2,
        MODER1: u2,
        MODER2: u2,
        MODER3: u2,
        MODER4: u2,
        MODER5: u2,
        MODER6: u2,
        MODER7: u2,
        MODER8: u2,
        MODER9: u2,
        MODER10: u2,
        MODER11: u2,
        MODER12: u2,
        MODER13: u2,
        MODER14: u2,
        MODER15: u2,
    } = @ptrFromInt(1073879040);

    pub const OTYPER: *volatile packed struct(u32) {
        OT0: u1,
        OT1: u1,
        OT2: u1,
        OT3: u1,
        OT4: u1,
        OT5: u1,
        OT6: u1,
        OT7: u1,
        OT8: u1,
        OT9: u1,
        OT10: u1,
        OT11: u1,
        OT12: u1,
        OT13: u1,
        OT14: u1,
        OT15: u1,
        __reserved__265: u16,
    } = @ptrFromInt(1073879044);

    pub const OSPEEDR: *volatile packed struct(u32) {
        OSPEEDR0: u2,
        OSPEEDR1: u2,
        OSPEEDR2: u2,
        OSPEEDR3: u2,
        OSPEEDR4: u2,
        OSPEEDR5: u2,
        OSPEEDR6: u2,
        OSPEEDR7: u2,
        OSPEEDR8: u2,
        OSPEEDR9: u2,
        OSPEEDR10: u2,
        OSPEEDR11: u2,
        OSPEEDR12: u2,
        OSPEEDR13: u2,
        OSPEEDR14: u2,
        OSPEEDR15: u2,
    } = @ptrFromInt(1073879048);

    pub const PUPDR: *volatile packed struct(u32) {
        PUPDR0: u2,
        PUPDR1: u2,
        PUPDR2: u2,
        PUPDR3: u2,
        PUPDR4: u2,
        PUPDR5: u2,
        PUPDR6: u2,
        PUPDR7: u2,
        PUPDR8: u2,
        PUPDR9: u2,
        PUPDR10: u2,
        PUPDR11: u2,
        PUPDR12: u2,
        PUPDR13: u2,
        PUPDR14: u2,
        PUPDR15: u2,
    } = @ptrFromInt(1073879052);

    pub const IDR: *volatile packed struct(u32) {
        IDR0: u1,
        IDR1: u1,
        IDR2: u1,
        IDR3: u1,
        IDR4: u1,
        IDR5: u1,
        IDR6: u1,
        IDR7: u1,
        IDR8: u1,
        IDR9: u1,
        IDR10: u1,
        IDR11: u1,
        IDR12: u1,
        IDR13: u1,
        IDR14: u1,
        IDR15: u1,
        __reserved__266: u16,
    } = @ptrFromInt(1073879056);

    pub const ODR: *volatile packed struct(u32) {
        ODR0: u1,
        ODR1: u1,
        ODR2: u1,
        ODR3: u1,
        ODR4: u1,
        ODR5: u1,
        ODR6: u1,
        ODR7: u1,
        ODR8: u1,
        ODR9: u1,
        ODR10: u1,
        ODR11: u1,
        ODR12: u1,
        ODR13: u1,
        ODR14: u1,
        ODR15: u1,
        __reserved__267: u16,
    } = @ptrFromInt(1073879060);

    pub const BSRR: *volatile packed struct(u32) {
        BS0: u1,
        BS1: u1,
        BS2: u1,
        BS3: u1,
        BS4: u1,
        BS5: u1,
        BS6: u1,
        BS7: u1,
        BS8: u1,
        BS9: u1,
        BS10: u1,
        BS11: u1,
        BS12: u1,
        BS13: u1,
        BS14: u1,
        BS15: u1,
        BR0: u1,
        BR1: u1,
        BR2: u1,
        BR3: u1,
        BR4: u1,
        BR5: u1,
        BR6: u1,
        BR7: u1,
        BR8: u1,
        BR9: u1,
        BR10: u1,
        BR11: u1,
        BR12: u1,
        BR13: u1,
        BR14: u1,
        BR15: u1,
    } = @ptrFromInt(1073879064);

    pub const LCKR: *volatile packed struct(u32) {
        LCK0: u1,
        LCK1: u1,
        LCK2: u1,
        LCK3: u1,
        LCK4: u1,
        LCK5: u1,
        LCK6: u1,
        LCK7: u1,
        LCK8: u1,
        LCK9: u1,
        LCK10: u1,
        LCK11: u1,
        LCK12: u1,
        LCK13: u1,
        LCK14: u1,
        LCK15: u1,
        LCKK: u1,
        __reserved__268: u15,
    } = @ptrFromInt(1073879068);

    pub const AFRL: *volatile packed struct(u32) {
        AFRL0: u4,
        AFRL1: u4,
        AFRL2: u4,
        AFRL3: u4,
        AFRL4: u4,
        AFRL5: u4,
        AFRL6: u4,
        AFRL7: u4,
    } = @ptrFromInt(1073879072);

    pub const AFRH: *volatile packed struct(u32) {
        AFRH8: u4,
        AFRH9: u4,
        AFRH10: u4,
        AFRH11: u4,
        AFRH12: u4,
        AFRH13: u4,
        AFRH14: u4,
        AFRH15: u4,
    } = @ptrFromInt(1073879076);
};

pub const GPIOF = struct {
    pub const MODER: *volatile packed struct(u32) {
        MODER0: u2,
        MODER1: u2,
        MODER2: u2,
        MODER3: u2,
        MODER4: u2,
        MODER5: u2,
        MODER6: u2,
        MODER7: u2,
        MODER8: u2,
        MODER9: u2,
        MODER10: u2,
        MODER11: u2,
        MODER12: u2,
        MODER13: u2,
        MODER14: u2,
        MODER15: u2,
    } = @ptrFromInt(1073878016);

    pub const OTYPER: *volatile packed struct(u32) {
        OT0: u1,
        OT1: u1,
        OT2: u1,
        OT3: u1,
        OT4: u1,
        OT5: u1,
        OT6: u1,
        OT7: u1,
        OT8: u1,
        OT9: u1,
        OT10: u1,
        OT11: u1,
        OT12: u1,
        OT13: u1,
        OT14: u1,
        OT15: u1,
        __reserved__269: u16,
    } = @ptrFromInt(1073878020);

    pub const OSPEEDR: *volatile packed struct(u32) {
        OSPEEDR0: u2,
        OSPEEDR1: u2,
        OSPEEDR2: u2,
        OSPEEDR3: u2,
        OSPEEDR4: u2,
        OSPEEDR5: u2,
        OSPEEDR6: u2,
        OSPEEDR7: u2,
        OSPEEDR8: u2,
        OSPEEDR9: u2,
        OSPEEDR10: u2,
        OSPEEDR11: u2,
        OSPEEDR12: u2,
        OSPEEDR13: u2,
        OSPEEDR14: u2,
        OSPEEDR15: u2,
    } = @ptrFromInt(1073878024);

    pub const PUPDR: *volatile packed struct(u32) {
        PUPDR0: u2,
        PUPDR1: u2,
        PUPDR2: u2,
        PUPDR3: u2,
        PUPDR4: u2,
        PUPDR5: u2,
        PUPDR6: u2,
        PUPDR7: u2,
        PUPDR8: u2,
        PUPDR9: u2,
        PUPDR10: u2,
        PUPDR11: u2,
        PUPDR12: u2,
        PUPDR13: u2,
        PUPDR14: u2,
        PUPDR15: u2,
    } = @ptrFromInt(1073878028);

    pub const IDR: *volatile packed struct(u32) {
        IDR0: u1,
        IDR1: u1,
        IDR2: u1,
        IDR3: u1,
        IDR4: u1,
        IDR5: u1,
        IDR6: u1,
        IDR7: u1,
        IDR8: u1,
        IDR9: u1,
        IDR10: u1,
        IDR11: u1,
        IDR12: u1,
        IDR13: u1,
        IDR14: u1,
        IDR15: u1,
        __reserved__270: u16,
    } = @ptrFromInt(1073878032);

    pub const ODR: *volatile packed struct(u32) {
        ODR0: u1,
        ODR1: u1,
        ODR2: u1,
        ODR3: u1,
        ODR4: u1,
        ODR5: u1,
        ODR6: u1,
        ODR7: u1,
        ODR8: u1,
        ODR9: u1,
        ODR10: u1,
        ODR11: u1,
        ODR12: u1,
        ODR13: u1,
        ODR14: u1,
        ODR15: u1,
        __reserved__271: u16,
    } = @ptrFromInt(1073878036);

    pub const BSRR: *volatile packed struct(u32) {
        BS0: u1,
        BS1: u1,
        BS2: u1,
        BS3: u1,
        BS4: u1,
        BS5: u1,
        BS6: u1,
        BS7: u1,
        BS8: u1,
        BS9: u1,
        BS10: u1,
        BS11: u1,
        BS12: u1,
        BS13: u1,
        BS14: u1,
        BS15: u1,
        BR0: u1,
        BR1: u1,
        BR2: u1,
        BR3: u1,
        BR4: u1,
        BR5: u1,
        BR6: u1,
        BR7: u1,
        BR8: u1,
        BR9: u1,
        BR10: u1,
        BR11: u1,
        BR12: u1,
        BR13: u1,
        BR14: u1,
        BR15: u1,
    } = @ptrFromInt(1073878040);

    pub const LCKR: *volatile packed struct(u32) {
        LCK0: u1,
        LCK1: u1,
        LCK2: u1,
        LCK3: u1,
        LCK4: u1,
        LCK5: u1,
        LCK6: u1,
        LCK7: u1,
        LCK8: u1,
        LCK9: u1,
        LCK10: u1,
        LCK11: u1,
        LCK12: u1,
        LCK13: u1,
        LCK14: u1,
        LCK15: u1,
        LCKK: u1,
        __reserved__272: u15,
    } = @ptrFromInt(1073878044);

    pub const AFRL: *volatile packed struct(u32) {
        AFRL0: u4,
        AFRL1: u4,
        AFRL2: u4,
        AFRL3: u4,
        AFRL4: u4,
        AFRL5: u4,
        AFRL6: u4,
        AFRL7: u4,
    } = @ptrFromInt(1073878048);

    pub const AFRH: *volatile packed struct(u32) {
        AFRH8: u4,
        AFRH9: u4,
        AFRH10: u4,
        AFRH11: u4,
        AFRH12: u4,
        AFRH13: u4,
        AFRH14: u4,
        AFRH15: u4,
    } = @ptrFromInt(1073878052);
};

pub const GPIOE = struct {
    pub const MODER: *volatile packed struct(u32) {
        MODER0: u2,
        MODER1: u2,
        MODER2: u2,
        MODER3: u2,
        MODER4: u2,
        MODER5: u2,
        MODER6: u2,
        MODER7: u2,
        MODER8: u2,
        MODER9: u2,
        MODER10: u2,
        MODER11: u2,
        MODER12: u2,
        MODER13: u2,
        MODER14: u2,
        MODER15: u2,
    } = @ptrFromInt(1073876992);

    pub const OTYPER: *volatile packed struct(u32) {
        OT0: u1,
        OT1: u1,
        OT2: u1,
        OT3: u1,
        OT4: u1,
        OT5: u1,
        OT6: u1,
        OT7: u1,
        OT8: u1,
        OT9: u1,
        OT10: u1,
        OT11: u1,
        OT12: u1,
        OT13: u1,
        OT14: u1,
        OT15: u1,
        __reserved__273: u16,
    } = @ptrFromInt(1073876996);

    pub const OSPEEDR: *volatile packed struct(u32) {
        OSPEEDR0: u2,
        OSPEEDR1: u2,
        OSPEEDR2: u2,
        OSPEEDR3: u2,
        OSPEEDR4: u2,
        OSPEEDR5: u2,
        OSPEEDR6: u2,
        OSPEEDR7: u2,
        OSPEEDR8: u2,
        OSPEEDR9: u2,
        OSPEEDR10: u2,
        OSPEEDR11: u2,
        OSPEEDR12: u2,
        OSPEEDR13: u2,
        OSPEEDR14: u2,
        OSPEEDR15: u2,
    } = @ptrFromInt(1073877000);

    pub const PUPDR: *volatile packed struct(u32) {
        PUPDR0: u2,
        PUPDR1: u2,
        PUPDR2: u2,
        PUPDR3: u2,
        PUPDR4: u2,
        PUPDR5: u2,
        PUPDR6: u2,
        PUPDR7: u2,
        PUPDR8: u2,
        PUPDR9: u2,
        PUPDR10: u2,
        PUPDR11: u2,
        PUPDR12: u2,
        PUPDR13: u2,
        PUPDR14: u2,
        PUPDR15: u2,
    } = @ptrFromInt(1073877004);

    pub const IDR: *volatile packed struct(u32) {
        IDR0: u1,
        IDR1: u1,
        IDR2: u1,
        IDR3: u1,
        IDR4: u1,
        IDR5: u1,
        IDR6: u1,
        IDR7: u1,
        IDR8: u1,
        IDR9: u1,
        IDR10: u1,
        IDR11: u1,
        IDR12: u1,
        IDR13: u1,
        IDR14: u1,
        IDR15: u1,
        __reserved__274: u16,
    } = @ptrFromInt(1073877008);

    pub const ODR: *volatile packed struct(u32) {
        ODR0: u1,
        ODR1: u1,
        ODR2: u1,
        ODR3: u1,
        ODR4: u1,
        ODR5: u1,
        ODR6: u1,
        ODR7: u1,
        ODR8: u1,
        ODR9: u1,
        ODR10: u1,
        ODR11: u1,
        ODR12: u1,
        ODR13: u1,
        ODR14: u1,
        ODR15: u1,
        __reserved__275: u16,
    } = @ptrFromInt(1073877012);

    pub const BSRR: *volatile packed struct(u32) {
        BS0: u1,
        BS1: u1,
        BS2: u1,
        BS3: u1,
        BS4: u1,
        BS5: u1,
        BS6: u1,
        BS7: u1,
        BS8: u1,
        BS9: u1,
        BS10: u1,
        BS11: u1,
        BS12: u1,
        BS13: u1,
        BS14: u1,
        BS15: u1,
        BR0: u1,
        BR1: u1,
        BR2: u1,
        BR3: u1,
        BR4: u1,
        BR5: u1,
        BR6: u1,
        BR7: u1,
        BR8: u1,
        BR9: u1,
        BR10: u1,
        BR11: u1,
        BR12: u1,
        BR13: u1,
        BR14: u1,
        BR15: u1,
    } = @ptrFromInt(1073877016);

    pub const LCKR: *volatile packed struct(u32) {
        LCK0: u1,
        LCK1: u1,
        LCK2: u1,
        LCK3: u1,
        LCK4: u1,
        LCK5: u1,
        LCK6: u1,
        LCK7: u1,
        LCK8: u1,
        LCK9: u1,
        LCK10: u1,
        LCK11: u1,
        LCK12: u1,
        LCK13: u1,
        LCK14: u1,
        LCK15: u1,
        LCKK: u1,
        __reserved__276: u15,
    } = @ptrFromInt(1073877020);

    pub const AFRL: *volatile packed struct(u32) {
        AFRL0: u4,
        AFRL1: u4,
        AFRL2: u4,
        AFRL3: u4,
        AFRL4: u4,
        AFRL5: u4,
        AFRL6: u4,
        AFRL7: u4,
    } = @ptrFromInt(1073877024);

    pub const AFRH: *volatile packed struct(u32) {
        AFRH8: u4,
        AFRH9: u4,
        AFRH10: u4,
        AFRH11: u4,
        AFRH12: u4,
        AFRH13: u4,
        AFRH14: u4,
        AFRH15: u4,
    } = @ptrFromInt(1073877028);
};

pub const GPIOD = struct {
    pub const MODER: *volatile packed struct(u32) {
        MODER0: u2,
        MODER1: u2,
        MODER2: u2,
        MODER3: u2,
        MODER4: u2,
        MODER5: u2,
        MODER6: u2,
        MODER7: u2,
        MODER8: u2,
        MODER9: u2,
        MODER10: u2,
        MODER11: u2,
        MODER12: u2,
        MODER13: u2,
        MODER14: u2,
        MODER15: u2,
    } = @ptrFromInt(1073875968);

    pub const OTYPER: *volatile packed struct(u32) {
        OT0: u1,
        OT1: u1,
        OT2: u1,
        OT3: u1,
        OT4: u1,
        OT5: u1,
        OT6: u1,
        OT7: u1,
        OT8: u1,
        OT9: u1,
        OT10: u1,
        OT11: u1,
        OT12: u1,
        OT13: u1,
        OT14: u1,
        OT15: u1,
        __reserved__277: u16,
    } = @ptrFromInt(1073875972);

    pub const OSPEEDR: *volatile packed struct(u32) {
        OSPEEDR0: u2,
        OSPEEDR1: u2,
        OSPEEDR2: u2,
        OSPEEDR3: u2,
        OSPEEDR4: u2,
        OSPEEDR5: u2,
        OSPEEDR6: u2,
        OSPEEDR7: u2,
        OSPEEDR8: u2,
        OSPEEDR9: u2,
        OSPEEDR10: u2,
        OSPEEDR11: u2,
        OSPEEDR12: u2,
        OSPEEDR13: u2,
        OSPEEDR14: u2,
        OSPEEDR15: u2,
    } = @ptrFromInt(1073875976);

    pub const PUPDR: *volatile packed struct(u32) {
        PUPDR0: u2,
        PUPDR1: u2,
        PUPDR2: u2,
        PUPDR3: u2,
        PUPDR4: u2,
        PUPDR5: u2,
        PUPDR6: u2,
        PUPDR7: u2,
        PUPDR8: u2,
        PUPDR9: u2,
        PUPDR10: u2,
        PUPDR11: u2,
        PUPDR12: u2,
        PUPDR13: u2,
        PUPDR14: u2,
        PUPDR15: u2,
    } = @ptrFromInt(1073875980);

    pub const IDR: *volatile packed struct(u32) {
        IDR0: u1,
        IDR1: u1,
        IDR2: u1,
        IDR3: u1,
        IDR4: u1,
        IDR5: u1,
        IDR6: u1,
        IDR7: u1,
        IDR8: u1,
        IDR9: u1,
        IDR10: u1,
        IDR11: u1,
        IDR12: u1,
        IDR13: u1,
        IDR14: u1,
        IDR15: u1,
        __reserved__278: u16,
    } = @ptrFromInt(1073875984);

    pub const ODR: *volatile packed struct(u32) {
        ODR0: u1,
        ODR1: u1,
        ODR2: u1,
        ODR3: u1,
        ODR4: u1,
        ODR5: u1,
        ODR6: u1,
        ODR7: u1,
        ODR8: u1,
        ODR9: u1,
        ODR10: u1,
        ODR11: u1,
        ODR12: u1,
        ODR13: u1,
        ODR14: u1,
        ODR15: u1,
        __reserved__279: u16,
    } = @ptrFromInt(1073875988);

    pub const BSRR: *volatile packed struct(u32) {
        BS0: u1,
        BS1: u1,
        BS2: u1,
        BS3: u1,
        BS4: u1,
        BS5: u1,
        BS6: u1,
        BS7: u1,
        BS8: u1,
        BS9: u1,
        BS10: u1,
        BS11: u1,
        BS12: u1,
        BS13: u1,
        BS14: u1,
        BS15: u1,
        BR0: u1,
        BR1: u1,
        BR2: u1,
        BR3: u1,
        BR4: u1,
        BR5: u1,
        BR6: u1,
        BR7: u1,
        BR8: u1,
        BR9: u1,
        BR10: u1,
        BR11: u1,
        BR12: u1,
        BR13: u1,
        BR14: u1,
        BR15: u1,
    } = @ptrFromInt(1073875992);

    pub const LCKR: *volatile packed struct(u32) {
        LCK0: u1,
        LCK1: u1,
        LCK2: u1,
        LCK3: u1,
        LCK4: u1,
        LCK5: u1,
        LCK6: u1,
        LCK7: u1,
        LCK8: u1,
        LCK9: u1,
        LCK10: u1,
        LCK11: u1,
        LCK12: u1,
        LCK13: u1,
        LCK14: u1,
        LCK15: u1,
        LCKK: u1,
        __reserved__280: u15,
    } = @ptrFromInt(1073875996);

    pub const AFRL: *volatile packed struct(u32) {
        AFRL0: u4,
        AFRL1: u4,
        AFRL2: u4,
        AFRL3: u4,
        AFRL4: u4,
        AFRL5: u4,
        AFRL6: u4,
        AFRL7: u4,
    } = @ptrFromInt(1073876000);

    pub const AFRH: *volatile packed struct(u32) {
        AFRH8: u4,
        AFRH9: u4,
        AFRH10: u4,
        AFRH11: u4,
        AFRH12: u4,
        AFRH13: u4,
        AFRH14: u4,
        AFRH15: u4,
    } = @ptrFromInt(1073876004);
};

pub const GPIOC = struct {
    pub const MODER: *volatile packed struct(u32) {
        MODER0: u2,
        MODER1: u2,
        MODER2: u2,
        MODER3: u2,
        MODER4: u2,
        MODER5: u2,
        MODER6: u2,
        MODER7: u2,
        MODER8: u2,
        MODER9: u2,
        MODER10: u2,
        MODER11: u2,
        MODER12: u2,
        MODER13: u2,
        MODER14: u2,
        MODER15: u2,
    } = @ptrFromInt(1073874944);

    pub const OTYPER: *volatile packed struct(u32) {
        OT0: u1,
        OT1: u1,
        OT2: u1,
        OT3: u1,
        OT4: u1,
        OT5: u1,
        OT6: u1,
        OT7: u1,
        OT8: u1,
        OT9: u1,
        OT10: u1,
        OT11: u1,
        OT12: u1,
        OT13: u1,
        OT14: u1,
        OT15: u1,
        __reserved__281: u16,
    } = @ptrFromInt(1073874948);

    pub const OSPEEDR: *volatile packed struct(u32) {
        OSPEEDR0: u2,
        OSPEEDR1: u2,
        OSPEEDR2: u2,
        OSPEEDR3: u2,
        OSPEEDR4: u2,
        OSPEEDR5: u2,
        OSPEEDR6: u2,
        OSPEEDR7: u2,
        OSPEEDR8: u2,
        OSPEEDR9: u2,
        OSPEEDR10: u2,
        OSPEEDR11: u2,
        OSPEEDR12: u2,
        OSPEEDR13: u2,
        OSPEEDR14: u2,
        OSPEEDR15: u2,
    } = @ptrFromInt(1073874952);

    pub const PUPDR: *volatile packed struct(u32) {
        PUPDR0: u2,
        PUPDR1: u2,
        PUPDR2: u2,
        PUPDR3: u2,
        PUPDR4: u2,
        PUPDR5: u2,
        PUPDR6: u2,
        PUPDR7: u2,
        PUPDR8: u2,
        PUPDR9: u2,
        PUPDR10: u2,
        PUPDR11: u2,
        PUPDR12: u2,
        PUPDR13: u2,
        PUPDR14: u2,
        PUPDR15: u2,
    } = @ptrFromInt(1073874956);

    pub const IDR: *volatile packed struct(u32) {
        IDR0: u1,
        IDR1: u1,
        IDR2: u1,
        IDR3: u1,
        IDR4: u1,
        IDR5: u1,
        IDR6: u1,
        IDR7: u1,
        IDR8: u1,
        IDR9: u1,
        IDR10: u1,
        IDR11: u1,
        IDR12: u1,
        IDR13: u1,
        IDR14: u1,
        IDR15: u1,
        __reserved__282: u16,
    } = @ptrFromInt(1073874960);

    pub const ODR: *volatile packed struct(u32) {
        ODR0: u1,
        ODR1: u1,
        ODR2: u1,
        ODR3: u1,
        ODR4: u1,
        ODR5: u1,
        ODR6: u1,
        ODR7: u1,
        ODR8: u1,
        ODR9: u1,
        ODR10: u1,
        ODR11: u1,
        ODR12: u1,
        ODR13: u1,
        ODR14: u1,
        ODR15: u1,
        __reserved__283: u16,
    } = @ptrFromInt(1073874964);

    pub const BSRR: *volatile packed struct(u32) {
        BS0: u1,
        BS1: u1,
        BS2: u1,
        BS3: u1,
        BS4: u1,
        BS5: u1,
        BS6: u1,
        BS7: u1,
        BS8: u1,
        BS9: u1,
        BS10: u1,
        BS11: u1,
        BS12: u1,
        BS13: u1,
        BS14: u1,
        BS15: u1,
        BR0: u1,
        BR1: u1,
        BR2: u1,
        BR3: u1,
        BR4: u1,
        BR5: u1,
        BR6: u1,
        BR7: u1,
        BR8: u1,
        BR9: u1,
        BR10: u1,
        BR11: u1,
        BR12: u1,
        BR13: u1,
        BR14: u1,
        BR15: u1,
    } = @ptrFromInt(1073874968);

    pub const LCKR: *volatile packed struct(u32) {
        LCK0: u1,
        LCK1: u1,
        LCK2: u1,
        LCK3: u1,
        LCK4: u1,
        LCK5: u1,
        LCK6: u1,
        LCK7: u1,
        LCK8: u1,
        LCK9: u1,
        LCK10: u1,
        LCK11: u1,
        LCK12: u1,
        LCK13: u1,
        LCK14: u1,
        LCK15: u1,
        LCKK: u1,
        __reserved__284: u15,
    } = @ptrFromInt(1073874972);

    pub const AFRL: *volatile packed struct(u32) {
        AFRL0: u4,
        AFRL1: u4,
        AFRL2: u4,
        AFRL3: u4,
        AFRL4: u4,
        AFRL5: u4,
        AFRL6: u4,
        AFRL7: u4,
    } = @ptrFromInt(1073874976);

    pub const AFRH: *volatile packed struct(u32) {
        AFRH8: u4,
        AFRH9: u4,
        AFRH10: u4,
        AFRH11: u4,
        AFRH12: u4,
        AFRH13: u4,
        AFRH14: u4,
        AFRH15: u4,
    } = @ptrFromInt(1073874980);
};

pub const GPIOJ = struct {
    pub const MODER: *volatile packed struct(u32) {
        MODER0: u2,
        MODER1: u2,
        MODER2: u2,
        MODER3: u2,
        MODER4: u2,
        MODER5: u2,
        MODER6: u2,
        MODER7: u2,
        MODER8: u2,
        MODER9: u2,
        MODER10: u2,
        MODER11: u2,
        MODER12: u2,
        MODER13: u2,
        MODER14: u2,
        MODER15: u2,
    } = @ptrFromInt(1073882112);

    pub const OTYPER: *volatile packed struct(u32) {
        OT0: u1,
        OT1: u1,
        OT2: u1,
        OT3: u1,
        OT4: u1,
        OT5: u1,
        OT6: u1,
        OT7: u1,
        OT8: u1,
        OT9: u1,
        OT10: u1,
        OT11: u1,
        OT12: u1,
        OT13: u1,
        OT14: u1,
        OT15: u1,
        __reserved__285: u16,
    } = @ptrFromInt(1073882116);

    pub const OSPEEDR: *volatile packed struct(u32) {
        OSPEEDR0: u2,
        OSPEEDR1: u2,
        OSPEEDR2: u2,
        OSPEEDR3: u2,
        OSPEEDR4: u2,
        OSPEEDR5: u2,
        OSPEEDR6: u2,
        OSPEEDR7: u2,
        OSPEEDR8: u2,
        OSPEEDR9: u2,
        OSPEEDR10: u2,
        OSPEEDR11: u2,
        OSPEEDR12: u2,
        OSPEEDR13: u2,
        OSPEEDR14: u2,
        OSPEEDR15: u2,
    } = @ptrFromInt(1073882120);

    pub const PUPDR: *volatile packed struct(u32) {
        PUPDR0: u2,
        PUPDR1: u2,
        PUPDR2: u2,
        PUPDR3: u2,
        PUPDR4: u2,
        PUPDR5: u2,
        PUPDR6: u2,
        PUPDR7: u2,
        PUPDR8: u2,
        PUPDR9: u2,
        PUPDR10: u2,
        PUPDR11: u2,
        PUPDR12: u2,
        PUPDR13: u2,
        PUPDR14: u2,
        PUPDR15: u2,
    } = @ptrFromInt(1073882124);

    pub const IDR: *volatile packed struct(u32) {
        IDR0: u1,
        IDR1: u1,
        IDR2: u1,
        IDR3: u1,
        IDR4: u1,
        IDR5: u1,
        IDR6: u1,
        IDR7: u1,
        IDR8: u1,
        IDR9: u1,
        IDR10: u1,
        IDR11: u1,
        IDR12: u1,
        IDR13: u1,
        IDR14: u1,
        IDR15: u1,
        __reserved__286: u16,
    } = @ptrFromInt(1073882128);

    pub const ODR: *volatile packed struct(u32) {
        ODR0: u1,
        ODR1: u1,
        ODR2: u1,
        ODR3: u1,
        ODR4: u1,
        ODR5: u1,
        ODR6: u1,
        ODR7: u1,
        ODR8: u1,
        ODR9: u1,
        ODR10: u1,
        ODR11: u1,
        ODR12: u1,
        ODR13: u1,
        ODR14: u1,
        ODR15: u1,
        __reserved__287: u16,
    } = @ptrFromInt(1073882132);

    pub const BSRR: *volatile packed struct(u32) {
        BS0: u1,
        BS1: u1,
        BS2: u1,
        BS3: u1,
        BS4: u1,
        BS5: u1,
        BS6: u1,
        BS7: u1,
        BS8: u1,
        BS9: u1,
        BS10: u1,
        BS11: u1,
        BS12: u1,
        BS13: u1,
        BS14: u1,
        BS15: u1,
        BR0: u1,
        BR1: u1,
        BR2: u1,
        BR3: u1,
        BR4: u1,
        BR5: u1,
        BR6: u1,
        BR7: u1,
        BR8: u1,
        BR9: u1,
        BR10: u1,
        BR11: u1,
        BR12: u1,
        BR13: u1,
        BR14: u1,
        BR15: u1,
    } = @ptrFromInt(1073882136);

    pub const LCKR: *volatile packed struct(u32) {
        LCK0: u1,
        LCK1: u1,
        LCK2: u1,
        LCK3: u1,
        LCK4: u1,
        LCK5: u1,
        LCK6: u1,
        LCK7: u1,
        LCK8: u1,
        LCK9: u1,
        LCK10: u1,
        LCK11: u1,
        LCK12: u1,
        LCK13: u1,
        LCK14: u1,
        LCK15: u1,
        LCKK: u1,
        __reserved__288: u15,
    } = @ptrFromInt(1073882140);

    pub const AFRL: *volatile packed struct(u32) {
        AFRL0: u4,
        AFRL1: u4,
        AFRL2: u4,
        AFRL3: u4,
        AFRL4: u4,
        AFRL5: u4,
        AFRL6: u4,
        AFRL7: u4,
    } = @ptrFromInt(1073882144);

    pub const AFRH: *volatile packed struct(u32) {
        AFRH8: u4,
        AFRH9: u4,
        AFRH10: u4,
        AFRH11: u4,
        AFRH12: u4,
        AFRH13: u4,
        AFRH14: u4,
        AFRH15: u4,
    } = @ptrFromInt(1073882148);
};

pub const GPIOK = struct {
    pub const MODER: *volatile packed struct(u32) {
        MODER0: u2,
        MODER1: u2,
        MODER2: u2,
        MODER3: u2,
        MODER4: u2,
        MODER5: u2,
        MODER6: u2,
        MODER7: u2,
        MODER8: u2,
        MODER9: u2,
        MODER10: u2,
        MODER11: u2,
        MODER12: u2,
        MODER13: u2,
        MODER14: u2,
        MODER15: u2,
    } = @ptrFromInt(1073883136);

    pub const OTYPER: *volatile packed struct(u32) {
        OT0: u1,
        OT1: u1,
        OT2: u1,
        OT3: u1,
        OT4: u1,
        OT5: u1,
        OT6: u1,
        OT7: u1,
        OT8: u1,
        OT9: u1,
        OT10: u1,
        OT11: u1,
        OT12: u1,
        OT13: u1,
        OT14: u1,
        OT15: u1,
        __reserved__289: u16,
    } = @ptrFromInt(1073883140);

    pub const OSPEEDR: *volatile packed struct(u32) {
        OSPEEDR0: u2,
        OSPEEDR1: u2,
        OSPEEDR2: u2,
        OSPEEDR3: u2,
        OSPEEDR4: u2,
        OSPEEDR5: u2,
        OSPEEDR6: u2,
        OSPEEDR7: u2,
        OSPEEDR8: u2,
        OSPEEDR9: u2,
        OSPEEDR10: u2,
        OSPEEDR11: u2,
        OSPEEDR12: u2,
        OSPEEDR13: u2,
        OSPEEDR14: u2,
        OSPEEDR15: u2,
    } = @ptrFromInt(1073883144);

    pub const PUPDR: *volatile packed struct(u32) {
        PUPDR0: u2,
        PUPDR1: u2,
        PUPDR2: u2,
        PUPDR3: u2,
        PUPDR4: u2,
        PUPDR5: u2,
        PUPDR6: u2,
        PUPDR7: u2,
        PUPDR8: u2,
        PUPDR9: u2,
        PUPDR10: u2,
        PUPDR11: u2,
        PUPDR12: u2,
        PUPDR13: u2,
        PUPDR14: u2,
        PUPDR15: u2,
    } = @ptrFromInt(1073883148);

    pub const IDR: *volatile packed struct(u32) {
        IDR0: u1,
        IDR1: u1,
        IDR2: u1,
        IDR3: u1,
        IDR4: u1,
        IDR5: u1,
        IDR6: u1,
        IDR7: u1,
        IDR8: u1,
        IDR9: u1,
        IDR10: u1,
        IDR11: u1,
        IDR12: u1,
        IDR13: u1,
        IDR14: u1,
        IDR15: u1,
        __reserved__290: u16,
    } = @ptrFromInt(1073883152);

    pub const ODR: *volatile packed struct(u32) {
        ODR0: u1,
        ODR1: u1,
        ODR2: u1,
        ODR3: u1,
        ODR4: u1,
        ODR5: u1,
        ODR6: u1,
        ODR7: u1,
        ODR8: u1,
        ODR9: u1,
        ODR10: u1,
        ODR11: u1,
        ODR12: u1,
        ODR13: u1,
        ODR14: u1,
        ODR15: u1,
        __reserved__291: u16,
    } = @ptrFromInt(1073883156);

    pub const BSRR: *volatile packed struct(u32) {
        BS0: u1,
        BS1: u1,
        BS2: u1,
        BS3: u1,
        BS4: u1,
        BS5: u1,
        BS6: u1,
        BS7: u1,
        BS8: u1,
        BS9: u1,
        BS10: u1,
        BS11: u1,
        BS12: u1,
        BS13: u1,
        BS14: u1,
        BS15: u1,
        BR0: u1,
        BR1: u1,
        BR2: u1,
        BR3: u1,
        BR4: u1,
        BR5: u1,
        BR6: u1,
        BR7: u1,
        BR8: u1,
        BR9: u1,
        BR10: u1,
        BR11: u1,
        BR12: u1,
        BR13: u1,
        BR14: u1,
        BR15: u1,
    } = @ptrFromInt(1073883160);

    pub const LCKR: *volatile packed struct(u32) {
        LCK0: u1,
        LCK1: u1,
        LCK2: u1,
        LCK3: u1,
        LCK4: u1,
        LCK5: u1,
        LCK6: u1,
        LCK7: u1,
        LCK8: u1,
        LCK9: u1,
        LCK10: u1,
        LCK11: u1,
        LCK12: u1,
        LCK13: u1,
        LCK14: u1,
        LCK15: u1,
        LCKK: u1,
        __reserved__292: u15,
    } = @ptrFromInt(1073883164);

    pub const AFRL: *volatile packed struct(u32) {
        AFRL0: u4,
        AFRL1: u4,
        AFRL2: u4,
        AFRL3: u4,
        AFRL4: u4,
        AFRL5: u4,
        AFRL6: u4,
        AFRL7: u4,
    } = @ptrFromInt(1073883168);

    pub const AFRH: *volatile packed struct(u32) {
        AFRH8: u4,
        AFRH9: u4,
        AFRH10: u4,
        AFRH11: u4,
        AFRH12: u4,
        AFRH13: u4,
        AFRH14: u4,
        AFRH15: u4,
    } = @ptrFromInt(1073883172);
};

pub const GPIOB = struct {
    pub const MODER: *volatile packed struct(u32) {
        MODER0: u2,
        MODER1: u2,
        MODER2: u2,
        MODER3: u2,
        MODER4: u2,
        MODER5: u2,
        MODER6: u2,
        MODER7: u2,
        MODER8: u2,
        MODER9: u2,
        MODER10: u2,
        MODER11: u2,
        MODER12: u2,
        MODER13: u2,
        MODER14: u2,
        MODER15: u2,
    } = @ptrFromInt(1073873920);

    pub const OTYPER: *volatile packed struct(u32) {
        OT0: u1,
        OT1: u1,
        OT2: u1,
        OT3: u1,
        OT4: u1,
        OT5: u1,
        OT6: u1,
        OT7: u1,
        OT8: u1,
        OT9: u1,
        OT10: u1,
        OT11: u1,
        OT12: u1,
        OT13: u1,
        OT14: u1,
        OT15: u1,
        __reserved__293: u16,
    } = @ptrFromInt(1073873924);

    pub const OSPEEDR: *volatile packed struct(u32) {
        OSPEEDR0: u2,
        OSPEEDR1: u2,
        OSPEEDR2: u2,
        OSPEEDR3: u2,
        OSPEEDR4: u2,
        OSPEEDR5: u2,
        OSPEEDR6: u2,
        OSPEEDR7: u2,
        OSPEEDR8: u2,
        OSPEEDR9: u2,
        OSPEEDR10: u2,
        OSPEEDR11: u2,
        OSPEEDR12: u2,
        OSPEEDR13: u2,
        OSPEEDR14: u2,
        OSPEEDR15: u2,
    } = @ptrFromInt(1073873928);

    pub const PUPDR: *volatile packed struct(u32) {
        PUPDR0: u2,
        PUPDR1: u2,
        PUPDR2: u2,
        PUPDR3: u2,
        PUPDR4: u2,
        PUPDR5: u2,
        PUPDR6: u2,
        PUPDR7: u2,
        PUPDR8: u2,
        PUPDR9: u2,
        PUPDR10: u2,
        PUPDR11: u2,
        PUPDR12: u2,
        PUPDR13: u2,
        PUPDR14: u2,
        PUPDR15: u2,
    } = @ptrFromInt(1073873932);

    pub const IDR: *volatile packed struct(u32) {
        IDR0: u1,
        IDR1: u1,
        IDR2: u1,
        IDR3: u1,
        IDR4: u1,
        IDR5: u1,
        IDR6: u1,
        IDR7: u1,
        IDR8: u1,
        IDR9: u1,
        IDR10: u1,
        IDR11: u1,
        IDR12: u1,
        IDR13: u1,
        IDR14: u1,
        IDR15: u1,
        __reserved__294: u16,
    } = @ptrFromInt(1073873936);

    pub const ODR: *volatile packed struct(u32) {
        ODR0: u1,
        ODR1: u1,
        ODR2: u1,
        ODR3: u1,
        ODR4: u1,
        ODR5: u1,
        ODR6: u1,
        ODR7: u1,
        ODR8: u1,
        ODR9: u1,
        ODR10: u1,
        ODR11: u1,
        ODR12: u1,
        ODR13: u1,
        ODR14: u1,
        ODR15: u1,
        __reserved__295: u16,
    } = @ptrFromInt(1073873940);

    pub const BSRR: *volatile packed struct(u32) {
        BS0: u1,
        BS1: u1,
        BS2: u1,
        BS3: u1,
        BS4: u1,
        BS5: u1,
        BS6: u1,
        BS7: u1,
        BS8: u1,
        BS9: u1,
        BS10: u1,
        BS11: u1,
        BS12: u1,
        BS13: u1,
        BS14: u1,
        BS15: u1,
        BR0: u1,
        BR1: u1,
        BR2: u1,
        BR3: u1,
        BR4: u1,
        BR5: u1,
        BR6: u1,
        BR7: u1,
        BR8: u1,
        BR9: u1,
        BR10: u1,
        BR11: u1,
        BR12: u1,
        BR13: u1,
        BR14: u1,
        BR15: u1,
    } = @ptrFromInt(1073873944);

    pub const LCKR: *volatile packed struct(u32) {
        LCK0: u1,
        LCK1: u1,
        LCK2: u1,
        LCK3: u1,
        LCK4: u1,
        LCK5: u1,
        LCK6: u1,
        LCK7: u1,
        LCK8: u1,
        LCK9: u1,
        LCK10: u1,
        LCK11: u1,
        LCK12: u1,
        LCK13: u1,
        LCK14: u1,
        LCK15: u1,
        LCKK: u1,
        __reserved__296: u15,
    } = @ptrFromInt(1073873948);

    pub const AFRL: *volatile packed struct(u32) {
        AFRL0: u4,
        AFRL1: u4,
        AFRL2: u4,
        AFRL3: u4,
        AFRL4: u4,
        AFRL5: u4,
        AFRL6: u4,
        AFRL7: u4,
    } = @ptrFromInt(1073873952);

    pub const AFRH: *volatile packed struct(u32) {
        AFRH8: u4,
        AFRH9: u4,
        AFRH10: u4,
        AFRH11: u4,
        AFRH12: u4,
        AFRH13: u4,
        AFRH14: u4,
        AFRH15: u4,
    } = @ptrFromInt(1073873956);
};

pub const GPIOA = struct {
    pub const MODER: *volatile packed struct(u32) {
        MODER0: u2,
        MODER1: u2,
        MODER2: u2,
        MODER3: u2,
        MODER4: u2,
        MODER5: u2,
        MODER6: u2,
        MODER7: u2,
        MODER8: u2,
        MODER9: u2,
        MODER10: u2,
        MODER11: u2,
        MODER12: u2,
        MODER13: u2,
        MODER14: u2,
        MODER15: u2,
    } = @ptrFromInt(1073872896);

    pub const OTYPER: *volatile packed struct(u32) {
        OT0: u1,
        OT1: u1,
        OT2: u1,
        OT3: u1,
        OT4: u1,
        OT5: u1,
        OT6: u1,
        OT7: u1,
        OT8: u1,
        OT9: u1,
        OT10: u1,
        OT11: u1,
        OT12: u1,
        OT13: u1,
        OT14: u1,
        OT15: u1,
        __reserved__297: u16,
    } = @ptrFromInt(1073872900);

    pub const OSPEEDR: *volatile packed struct(u32) {
        OSPEEDR0: u2,
        OSPEEDR1: u2,
        OSPEEDR2: u2,
        OSPEEDR3: u2,
        OSPEEDR4: u2,
        OSPEEDR5: u2,
        OSPEEDR6: u2,
        OSPEEDR7: u2,
        OSPEEDR8: u2,
        OSPEEDR9: u2,
        OSPEEDR10: u2,
        OSPEEDR11: u2,
        OSPEEDR12: u2,
        OSPEEDR13: u2,
        OSPEEDR14: u2,
        OSPEEDR15: u2,
    } = @ptrFromInt(1073872904);

    pub const PUPDR: *volatile packed struct(u32) {
        PUPDR0: u2,
        PUPDR1: u2,
        PUPDR2: u2,
        PUPDR3: u2,
        PUPDR4: u2,
        PUPDR5: u2,
        PUPDR6: u2,
        PUPDR7: u2,
        PUPDR8: u2,
        PUPDR9: u2,
        PUPDR10: u2,
        PUPDR11: u2,
        PUPDR12: u2,
        PUPDR13: u2,
        PUPDR14: u2,
        PUPDR15: u2,
    } = @ptrFromInt(1073872908);

    pub const IDR: *volatile packed struct(u32) {
        IDR0: u1,
        IDR1: u1,
        IDR2: u1,
        IDR3: u1,
        IDR4: u1,
        IDR5: u1,
        IDR6: u1,
        IDR7: u1,
        IDR8: u1,
        IDR9: u1,
        IDR10: u1,
        IDR11: u1,
        IDR12: u1,
        IDR13: u1,
        IDR14: u1,
        IDR15: u1,
        __reserved__298: u16,
    } = @ptrFromInt(1073872912);

    pub const ODR: *volatile packed struct(u32) {
        ODR0: u1,
        ODR1: u1,
        ODR2: u1,
        ODR3: u1,
        ODR4: u1,
        ODR5: u1,
        ODR6: u1,
        ODR7: u1,
        ODR8: u1,
        ODR9: u1,
        ODR10: u1,
        ODR11: u1,
        ODR12: u1,
        ODR13: u1,
        ODR14: u1,
        ODR15: u1,
        __reserved__299: u16,
    } = @ptrFromInt(1073872916);

    pub const BSRR: *volatile packed struct(u32) {
        BS0: u1,
        BS1: u1,
        BS2: u1,
        BS3: u1,
        BS4: u1,
        BS5: u1,
        BS6: u1,
        BS7: u1,
        BS8: u1,
        BS9: u1,
        BS10: u1,
        BS11: u1,
        BS12: u1,
        BS13: u1,
        BS14: u1,
        BS15: u1,
        BR0: u1,
        BR1: u1,
        BR2: u1,
        BR3: u1,
        BR4: u1,
        BR5: u1,
        BR6: u1,
        BR7: u1,
        BR8: u1,
        BR9: u1,
        BR10: u1,
        BR11: u1,
        BR12: u1,
        BR13: u1,
        BR14: u1,
        BR15: u1,
    } = @ptrFromInt(1073872920);

    pub const LCKR: *volatile packed struct(u32) {
        LCK0: u1,
        LCK1: u1,
        LCK2: u1,
        LCK3: u1,
        LCK4: u1,
        LCK5: u1,
        LCK6: u1,
        LCK7: u1,
        LCK8: u1,
        LCK9: u1,
        LCK10: u1,
        LCK11: u1,
        LCK12: u1,
        LCK13: u1,
        LCK14: u1,
        LCK15: u1,
        LCKK: u1,
        __reserved__300: u15,
    } = @ptrFromInt(1073872924);

    pub const AFRL: *volatile packed struct(u32) {
        AFRL0: u4,
        AFRL1: u4,
        AFRL2: u4,
        AFRL3: u4,
        AFRL4: u4,
        AFRL5: u4,
        AFRL6: u4,
        AFRL7: u4,
    } = @ptrFromInt(1073872928);

    pub const AFRH: *volatile packed struct(u32) {
        AFRH8: u4,
        AFRH9: u4,
        AFRH10: u4,
        AFRH11: u4,
        AFRH12: u4,
        AFRH13: u4,
        AFRH14: u4,
        AFRH15: u4,
    } = @ptrFromInt(1073872932);
};

pub const SYSCFG = struct {
    pub const MEMRM: *volatile packed struct(u32) {
        MEM_MODE: u2,
        __reserved__301: u30,
    } = @ptrFromInt(1073821696);

    pub const PMC: *volatile packed struct(u32) {
        __reserved__302: u23,
        MII_RMII_SEL: u1,
        __reserved__303: u8,
    } = @ptrFromInt(1073821700);

    pub const EXTICR1: *volatile packed struct(u32) {
        EXTI0: u4,
        EXTI1: u4,
        EXTI2: u4,
        EXTI3: u4,
        __reserved__304: u16,
    } = @ptrFromInt(1073821704);

    pub const EXTICR2: *volatile packed struct(u32) {
        EXTI4: u4,
        EXTI5: u4,
        EXTI6: u4,
        EXTI7: u4,
        __reserved__305: u16,
    } = @ptrFromInt(1073821708);

    pub const EXTICR3: *volatile packed struct(u32) {
        EXTI8: u4,
        EXTI9: u4,
        EXTI10: u4,
        EXTI11: u4,
        __reserved__306: u16,
    } = @ptrFromInt(1073821712);

    pub const EXTICR4: *volatile packed struct(u32) {
        EXTI12: u4,
        EXTI13: u4,
        EXTI14: u4,
        EXTI15: u4,
        __reserved__307: u16,
    } = @ptrFromInt(1073821716);

    pub const CMPCR: *volatile packed struct(u32) {
        CMP_PD: u1,
        __reserved__308: u7,
        READY: u1,
        __reserved__309: u23,
    } = @ptrFromInt(1073821728);
};

pub const SPI1 = struct {
    pub const CR1: *volatile packed struct(u32) {
        CPHA: u1,
        CPOL: u1,
        MSTR: u1,
        BR: u3,
        SPE: u1,
        LSBFIRST: u1,
        SSI: u1,
        SSM: u1,
        RXONLY: u1,
        DFF: u1,
        CRCNEXT: u1,
        CRCEN: u1,
        BIDIOE: u1,
        BIDIMODE: u1,
        __reserved__310: u16,
    } = @ptrFromInt(1073819648);

    pub const CR2: *volatile packed struct(u32) {
        RXDMAEN: u1,
        TXDMAEN: u1,
        SSOE: u1,
        __reserved__311: u1,
        FRF: u1,
        ERRIE: u1,
        RXNEIE: u1,
        TXEIE: u1,
        __reserved__312: u24,
    } = @ptrFromInt(1073819652);

    pub const SR: *volatile packed struct(u32) {
        RXNE: u1,
        TXE: u1,
        CHSIDE: u1,
        UDR: u1,
        CRCERR: u1,
        MODF: u1,
        OVR: u1,
        BSY: u1,
        TIFRFE: u1,
        __reserved__313: u23,
    } = @ptrFromInt(1073819656);

    pub const DR: *volatile packed struct(u32) {
        DR: u16,
        __reserved__314: u16,
    } = @ptrFromInt(1073819660);

    pub const CRCPR: *volatile packed struct(u32) {
        CRCPOLY: u16,
        __reserved__315: u16,
    } = @ptrFromInt(1073819664);

    pub const RXCRCR: *volatile packed struct(u32) {
        RxCRC: u16,
        __reserved__316: u16,
    } = @ptrFromInt(1073819668);

    pub const TXCRCR: *volatile packed struct(u32) {
        TxCRC: u16,
        __reserved__317: u16,
    } = @ptrFromInt(1073819672);

    pub const I2SCFGR: *volatile packed struct(u32) {
        CHLEN: u1,
        DATLEN: u2,
        CKPOL: u1,
        I2SSTD: u2,
        __reserved__318: u1,
        PCMSYNC: u1,
        I2SCFG: u2,
        I2SE: u1,
        I2SMOD: u1,
        __reserved__319: u20,
    } = @ptrFromInt(1073819676);

    pub const I2SPR: *volatile packed struct(u32) {
        I2SDIV: u8,
        ODD: u1,
        MCKOE: u1,
        __reserved__320: u22,
    } = @ptrFromInt(1073819680);
};

pub const SPI2 = struct {
    pub const CR1: *volatile packed struct(u32) {
        CPHA: u1,
        CPOL: u1,
        MSTR: u1,
        BR: u3,
        SPE: u1,
        LSBFIRST: u1,
        SSI: u1,
        SSM: u1,
        RXONLY: u1,
        DFF: u1,
        CRCNEXT: u1,
        CRCEN: u1,
        BIDIOE: u1,
        BIDIMODE: u1,
        __reserved__321: u16,
    } = @ptrFromInt(1073756160);

    pub const CR2: *volatile packed struct(u32) {
        RXDMAEN: u1,
        TXDMAEN: u1,
        SSOE: u1,
        __reserved__322: u1,
        FRF: u1,
        ERRIE: u1,
        RXNEIE: u1,
        TXEIE: u1,
        __reserved__323: u24,
    } = @ptrFromInt(1073756164);

    pub const SR: *volatile packed struct(u32) {
        RXNE: u1,
        TXE: u1,
        CHSIDE: u1,
        UDR: u1,
        CRCERR: u1,
        MODF: u1,
        OVR: u1,
        BSY: u1,
        TIFRFE: u1,
        __reserved__324: u23,
    } = @ptrFromInt(1073756168);

    pub const DR: *volatile packed struct(u32) {
        DR: u16,
        __reserved__325: u16,
    } = @ptrFromInt(1073756172);

    pub const CRCPR: *volatile packed struct(u32) {
        CRCPOLY: u16,
        __reserved__326: u16,
    } = @ptrFromInt(1073756176);

    pub const RXCRCR: *volatile packed struct(u32) {
        RxCRC: u16,
        __reserved__327: u16,
    } = @ptrFromInt(1073756180);

    pub const TXCRCR: *volatile packed struct(u32) {
        TxCRC: u16,
        __reserved__328: u16,
    } = @ptrFromInt(1073756184);

    pub const I2SCFGR: *volatile packed struct(u32) {
        CHLEN: u1,
        DATLEN: u2,
        CKPOL: u1,
        I2SSTD: u2,
        __reserved__329: u1,
        PCMSYNC: u1,
        I2SCFG: u2,
        I2SE: u1,
        I2SMOD: u1,
        __reserved__330: u20,
    } = @ptrFromInt(1073756188);

    pub const I2SPR: *volatile packed struct(u32) {
        I2SDIV: u8,
        ODD: u1,
        MCKOE: u1,
        __reserved__331: u22,
    } = @ptrFromInt(1073756192);
};

pub const SPI3 = struct {
    pub const CR1: *volatile packed struct(u32) {
        CPHA: u1,
        CPOL: u1,
        MSTR: u1,
        BR: u3,
        SPE: u1,
        LSBFIRST: u1,
        SSI: u1,
        SSM: u1,
        RXONLY: u1,
        DFF: u1,
        CRCNEXT: u1,
        CRCEN: u1,
        BIDIOE: u1,
        BIDIMODE: u1,
        __reserved__332: u16,
    } = @ptrFromInt(1073757184);

    pub const CR2: *volatile packed struct(u32) {
        RXDMAEN: u1,
        TXDMAEN: u1,
        SSOE: u1,
        __reserved__333: u1,
        FRF: u1,
        ERRIE: u1,
        RXNEIE: u1,
        TXEIE: u1,
        __reserved__334: u24,
    } = @ptrFromInt(1073757188);

    pub const SR: *volatile packed struct(u32) {
        RXNE: u1,
        TXE: u1,
        CHSIDE: u1,
        UDR: u1,
        CRCERR: u1,
        MODF: u1,
        OVR: u1,
        BSY: u1,
        TIFRFE: u1,
        __reserved__335: u23,
    } = @ptrFromInt(1073757192);

    pub const DR: *volatile packed struct(u32) {
        DR: u16,
        __reserved__336: u16,
    } = @ptrFromInt(1073757196);

    pub const CRCPR: *volatile packed struct(u32) {
        CRCPOLY: u16,
        __reserved__337: u16,
    } = @ptrFromInt(1073757200);

    pub const RXCRCR: *volatile packed struct(u32) {
        RxCRC: u16,
        __reserved__338: u16,
    } = @ptrFromInt(1073757204);

    pub const TXCRCR: *volatile packed struct(u32) {
        TxCRC: u16,
        __reserved__339: u16,
    } = @ptrFromInt(1073757208);

    pub const I2SCFGR: *volatile packed struct(u32) {
        CHLEN: u1,
        DATLEN: u2,
        CKPOL: u1,
        I2SSTD: u2,
        __reserved__340: u1,
        PCMSYNC: u1,
        I2SCFG: u2,
        I2SE: u1,
        I2SMOD: u1,
        __reserved__341: u20,
    } = @ptrFromInt(1073757212);

    pub const I2SPR: *volatile packed struct(u32) {
        I2SDIV: u8,
        ODD: u1,
        MCKOE: u1,
        __reserved__342: u22,
    } = @ptrFromInt(1073757216);
};

pub const I2S2ext = struct {
    pub const CR1: *volatile packed struct(u32) {
        CPHA: u1,
        CPOL: u1,
        MSTR: u1,
        BR: u3,
        SPE: u1,
        LSBFIRST: u1,
        SSI: u1,
        SSM: u1,
        RXONLY: u1,
        DFF: u1,
        CRCNEXT: u1,
        CRCEN: u1,
        BIDIOE: u1,
        BIDIMODE: u1,
        __reserved__343: u16,
    } = @ptrFromInt(1073755136);

    pub const CR2: *volatile packed struct(u32) {
        RXDMAEN: u1,
        TXDMAEN: u1,
        SSOE: u1,
        __reserved__344: u1,
        FRF: u1,
        ERRIE: u1,
        RXNEIE: u1,
        TXEIE: u1,
        __reserved__345: u24,
    } = @ptrFromInt(1073755140);

    pub const SR: *volatile packed struct(u32) {
        RXNE: u1,
        TXE: u1,
        CHSIDE: u1,
        UDR: u1,
        CRCERR: u1,
        MODF: u1,
        OVR: u1,
        BSY: u1,
        TIFRFE: u1,
        __reserved__346: u23,
    } = @ptrFromInt(1073755144);

    pub const DR: *volatile packed struct(u32) {
        DR: u16,
        __reserved__347: u16,
    } = @ptrFromInt(1073755148);

    pub const CRCPR: *volatile packed struct(u32) {
        CRCPOLY: u16,
        __reserved__348: u16,
    } = @ptrFromInt(1073755152);

    pub const RXCRCR: *volatile packed struct(u32) {
        RxCRC: u16,
        __reserved__349: u16,
    } = @ptrFromInt(1073755156);

    pub const TXCRCR: *volatile packed struct(u32) {
        TxCRC: u16,
        __reserved__350: u16,
    } = @ptrFromInt(1073755160);

    pub const I2SCFGR: *volatile packed struct(u32) {
        CHLEN: u1,
        DATLEN: u2,
        CKPOL: u1,
        I2SSTD: u2,
        __reserved__351: u1,
        PCMSYNC: u1,
        I2SCFG: u2,
        I2SE: u1,
        I2SMOD: u1,
        __reserved__352: u20,
    } = @ptrFromInt(1073755164);

    pub const I2SPR: *volatile packed struct(u32) {
        I2SDIV: u8,
        ODD: u1,
        MCKOE: u1,
        __reserved__353: u22,
    } = @ptrFromInt(1073755168);
};

pub const I2S3ext = struct {
    pub const CR1: *volatile packed struct(u32) {
        CPHA: u1,
        CPOL: u1,
        MSTR: u1,
        BR: u3,
        SPE: u1,
        LSBFIRST: u1,
        SSI: u1,
        SSM: u1,
        RXONLY: u1,
        DFF: u1,
        CRCNEXT: u1,
        CRCEN: u1,
        BIDIOE: u1,
        BIDIMODE: u1,
        __reserved__354: u16,
    } = @ptrFromInt(1073758208);

    pub const CR2: *volatile packed struct(u32) {
        RXDMAEN: u1,
        TXDMAEN: u1,
        SSOE: u1,
        __reserved__355: u1,
        FRF: u1,
        ERRIE: u1,
        RXNEIE: u1,
        TXEIE: u1,
        __reserved__356: u24,
    } = @ptrFromInt(1073758212);

    pub const SR: *volatile packed struct(u32) {
        RXNE: u1,
        TXE: u1,
        CHSIDE: u1,
        UDR: u1,
        CRCERR: u1,
        MODF: u1,
        OVR: u1,
        BSY: u1,
        TIFRFE: u1,
        __reserved__357: u23,
    } = @ptrFromInt(1073758216);

    pub const DR: *volatile packed struct(u32) {
        DR: u16,
        __reserved__358: u16,
    } = @ptrFromInt(1073758220);

    pub const CRCPR: *volatile packed struct(u32) {
        CRCPOLY: u16,
        __reserved__359: u16,
    } = @ptrFromInt(1073758224);

    pub const RXCRCR: *volatile packed struct(u32) {
        RxCRC: u16,
        __reserved__360: u16,
    } = @ptrFromInt(1073758228);

    pub const TXCRCR: *volatile packed struct(u32) {
        TxCRC: u16,
        __reserved__361: u16,
    } = @ptrFromInt(1073758232);

    pub const I2SCFGR: *volatile packed struct(u32) {
        CHLEN: u1,
        DATLEN: u2,
        CKPOL: u1,
        I2SSTD: u2,
        __reserved__362: u1,
        PCMSYNC: u1,
        I2SCFG: u2,
        I2SE: u1,
        I2SMOD: u1,
        __reserved__363: u20,
    } = @ptrFromInt(1073758236);

    pub const I2SPR: *volatile packed struct(u32) {
        I2SDIV: u8,
        ODD: u1,
        MCKOE: u1,
        __reserved__364: u22,
    } = @ptrFromInt(1073758240);
};

pub const SDIO = struct {
    pub const POWER: *volatile packed struct(u32) {
        PWRCTRL: u2,
        __reserved__365: u30,
    } = @ptrFromInt(1073818624);

    pub const CLKCR: *volatile packed struct(u32) {
        CLKDIV: u8,
        CLKEN: u1,
        PWRSAV: u1,
        BYPASS: u1,
        WIDBUS: u2,
        NEGEDGE: u1,
        HWFC_EN: u1,
        __reserved__366: u17,
    } = @ptrFromInt(1073818628);

    pub const ARG: *volatile packed struct(u32) {
        CMDARG: u32,
    } = @ptrFromInt(1073818632);

    pub const CMD: *volatile packed struct(u32) {
        CMDINDEX: u6,
        WAITRESP: u2,
        WAITINT: u1,
        WAITPEND: u1,
        CPSMEN: u1,
        SDIOSuspend: u1,
        ENCMDcompl: u1,
        nIEN: u1,
        CE_ATACMD: u1,
        __reserved__367: u17,
    } = @ptrFromInt(1073818636);

    pub const RESPCMD: *volatile packed struct(u32) {
        RESPCMD: u6,
        __reserved__368: u26,
    } = @ptrFromInt(1073818640);

    pub const RESP1: *volatile packed struct(u32) {
        CARDSTATUS1: u32,
    } = @ptrFromInt(1073818644);

    pub const RESP2: *volatile packed struct(u32) {
        CARDSTATUS2: u32,
    } = @ptrFromInt(1073818648);

    pub const RESP3: *volatile packed struct(u32) {
        CARDSTATUS3: u32,
    } = @ptrFromInt(1073818652);

    pub const RESP4: *volatile packed struct(u32) {
        CARDSTATUS4: u32,
    } = @ptrFromInt(1073818656);

    pub const DTIMER: *volatile packed struct(u32) {
        DATATIME: u32,
    } = @ptrFromInt(1073818660);

    pub const DLEN: *volatile packed struct(u32) {
        DATALENGTH: u25,
        __reserved__369: u7,
    } = @ptrFromInt(1073818664);

    pub const DCTRL: *volatile packed struct(u32) {
        DTEN: u1,
        DTDIR: u1,
        DTMODE: u1,
        DMAEN: u1,
        DBLOCKSIZE: u4,
        RWSTART: u1,
        RWSTOP: u1,
        RWMOD: u1,
        SDIOEN: u1,
        __reserved__370: u20,
    } = @ptrFromInt(1073818668);

    pub const DCOUNT: *volatile packed struct(u32) {
        DATACOUNT: u25,
        __reserved__371: u7,
    } = @ptrFromInt(1073818672);

    pub const STA: *volatile packed struct(u32) {
        CCRCFAIL: u1,
        DCRCFAIL: u1,
        CTIMEOUT: u1,
        DTIMEOUT: u1,
        TXUNDERR: u1,
        RXOVERR: u1,
        CMDREND: u1,
        CMDSENT: u1,
        DATAEND: u1,
        STBITERR: u1,
        DBCKEND: u1,
        CMDACT: u1,
        TXACT: u1,
        RXACT: u1,
        TXFIFOHE: u1,
        RXFIFOHF: u1,
        TXFIFOF: u1,
        RXFIFOF: u1,
        TXFIFOE: u1,
        RXFIFOE: u1,
        TXDAVL: u1,
        RXDAVL: u1,
        SDIOIT: u1,
        CEATAEND: u1,
        __reserved__372: u8,
    } = @ptrFromInt(1073818676);

    pub const ICR: *volatile packed struct(u32) {
        CCRCFAILC: u1,
        DCRCFAILC: u1,
        CTIMEOUTC: u1,
        DTIMEOUTC: u1,
        TXUNDERRC: u1,
        RXOVERRC: u1,
        CMDRENDC: u1,
        CMDSENTC: u1,
        DATAENDC: u1,
        STBITERRC: u1,
        DBCKENDC: u1,
        __reserved__373: u11,
        SDIOITC: u1,
        CEATAENDC: u1,
        __reserved__374: u8,
    } = @ptrFromInt(1073818680);

    pub const MASK: *volatile packed struct(u32) {
        CCRCFAILIE: u1,
        DCRCFAILIE: u1,
        CTIMEOUTIE: u1,
        DTIMEOUTIE: u1,
        TXUNDERRIE: u1,
        RXOVERRIE: u1,
        CMDRENDIE: u1,
        CMDSENTIE: u1,
        DATAENDIE: u1,
        STBITERRIE: u1,
        DBCKENDIE: u1,
        CMDACTIE: u1,
        TXACTIE: u1,
        RXACTIE: u1,
        TXFIFOHEIE: u1,
        RXFIFOHFIE: u1,
        TXFIFOFIE: u1,
        RXFIFOFIE: u1,
        TXFIFOEIE: u1,
        RXFIFOEIE: u1,
        TXDAVLIE: u1,
        RXDAVLIE: u1,
        SDIOITIE: u1,
        CEATAENDIE: u1,
        __reserved__375: u8,
    } = @ptrFromInt(1073818684);

    pub const FIFOCNT: *volatile packed struct(u32) {
        FIFOCOUNT: u24,
        __reserved__376: u8,
    } = @ptrFromInt(1073818696);

    pub const FIFO: *volatile packed struct(u32) {
        FIFOData: u32,
    } = @ptrFromInt(1073818752);
};

pub const ADC1 = struct {
    pub const SR: *volatile packed struct(u32) {
        AWD: u1,
        EOC: u1,
        JEOC: u1,
        JSTRT: u1,
        STRT: u1,
        OVR: u1,
        __reserved__377: u26,
    } = @ptrFromInt(1073815552);

    pub const CR1: *volatile packed struct(u32) {
        AWDCH: u5,
        EOCIE: u1,
        AWDIE: u1,
        JEOCIE: u1,
        SCAN: u1,
        AWDSGL: u1,
        JAUTO: u1,
        DISCEN: u1,
        JDISCEN: u1,
        DISCNUM: u3,
        __reserved__378: u6,
        JAWDEN: u1,
        AWDEN: u1,
        RES: u2,
        OVRIE: u1,
        __reserved__379: u5,
    } = @ptrFromInt(1073815556);

    pub const CR2: *volatile packed struct(u32) {
        ADON: u1,
        CONT: u1,
        __reserved__380: u6,
        DMA: u1,
        DDS: u1,
        EOCS: u1,
        ALIGN: u1,
        __reserved__381: u4,
        JEXTSEL: u4,
        JEXTEN: u2,
        JSWSTART: u1,
        __reserved__382: u1,
        EXTSEL: u4,
        EXTEN: u2,
        SWSTART: u1,
        __reserved__383: u1,
    } = @ptrFromInt(1073815560);

    pub const SMPR1: *volatile packed struct(u32) {
        SMPx_x: u32,
    } = @ptrFromInt(1073815564);

    pub const SMPR2: *volatile packed struct(u32) {
        SMPx_x: u32,
    } = @ptrFromInt(1073815568);

    pub const JOFR1: *volatile packed struct(u32) {
        JOFFSET1: u12,
        __reserved__384: u20,
    } = @ptrFromInt(1073815572);

    pub const JOFR2: *volatile packed struct(u32) {
        JOFFSET2: u12,
        __reserved__385: u20,
    } = @ptrFromInt(1073815576);

    pub const JOFR3: *volatile packed struct(u32) {
        JOFFSET3: u12,
        __reserved__386: u20,
    } = @ptrFromInt(1073815580);

    pub const JOFR4: *volatile packed struct(u32) {
        JOFFSET4: u12,
        __reserved__387: u20,
    } = @ptrFromInt(1073815584);

    pub const HTR: *volatile packed struct(u32) {
        HT: u12,
        __reserved__388: u20,
    } = @ptrFromInt(1073815588);

    pub const LTR: *volatile packed struct(u32) {
        LT: u12,
        __reserved__389: u20,
    } = @ptrFromInt(1073815592);

    pub const SQR1: *volatile packed struct(u32) {
        SQ13: u5,
        SQ14: u5,
        SQ15: u5,
        SQ16: u5,
        L: u4,
        __reserved__390: u8,
    } = @ptrFromInt(1073815596);

    pub const SQR2: *volatile packed struct(u32) {
        SQ7: u5,
        SQ8: u5,
        SQ9: u5,
        SQ10: u5,
        SQ11: u5,
        SQ12: u5,
        __reserved__391: u2,
    } = @ptrFromInt(1073815600);

    pub const SQR3: *volatile packed struct(u32) {
        SQ1: u5,
        SQ2: u5,
        SQ3: u5,
        SQ4: u5,
        SQ5: u5,
        SQ6: u5,
        __reserved__392: u2,
    } = @ptrFromInt(1073815604);

    pub const JSQR: *volatile packed struct(u32) {
        JSQ1: u5,
        JSQ2: u5,
        JSQ3: u5,
        JSQ4: u5,
        JL: u2,
        __reserved__393: u10,
    } = @ptrFromInt(1073815608);

    pub const JDR1: *volatile packed struct(u32) {
        JDATA: u16,
        __reserved__394: u16,
    } = @ptrFromInt(1073815612);

    pub const JDR2: *volatile packed struct(u32) {
        JDATA: u16,
        __reserved__395: u16,
    } = @ptrFromInt(1073815616);

    pub const JDR3: *volatile packed struct(u32) {
        JDATA: u16,
        __reserved__396: u16,
    } = @ptrFromInt(1073815620);

    pub const JDR4: *volatile packed struct(u32) {
        JDATA: u16,
        __reserved__397: u16,
    } = @ptrFromInt(1073815624);

    pub const DR: *volatile packed struct(u32) {
        DATA: u16,
        __reserved__398: u16,
    } = @ptrFromInt(1073815628);
};

pub const ADC2 = struct {
    pub const SR: *volatile packed struct(u32) {
        AWD: u1,
        EOC: u1,
        JEOC: u1,
        JSTRT: u1,
        STRT: u1,
        OVR: u1,
        __reserved__399: u26,
    } = @ptrFromInt(1073815808);

    pub const CR1: *volatile packed struct(u32) {
        AWDCH: u5,
        EOCIE: u1,
        AWDIE: u1,
        JEOCIE: u1,
        SCAN: u1,
        AWDSGL: u1,
        JAUTO: u1,
        DISCEN: u1,
        JDISCEN: u1,
        DISCNUM: u3,
        __reserved__400: u6,
        JAWDEN: u1,
        AWDEN: u1,
        RES: u2,
        OVRIE: u1,
        __reserved__401: u5,
    } = @ptrFromInt(1073815812);

    pub const CR2: *volatile packed struct(u32) {
        ADON: u1,
        CONT: u1,
        __reserved__402: u6,
        DMA: u1,
        DDS: u1,
        EOCS: u1,
        ALIGN: u1,
        __reserved__403: u4,
        JEXTSEL: u4,
        JEXTEN: u2,
        JSWSTART: u1,
        __reserved__404: u1,
        EXTSEL: u4,
        EXTEN: u2,
        SWSTART: u1,
        __reserved__405: u1,
    } = @ptrFromInt(1073815816);

    pub const SMPR1: *volatile packed struct(u32) {
        SMPx_x: u32,
    } = @ptrFromInt(1073815820);

    pub const SMPR2: *volatile packed struct(u32) {
        SMPx_x: u32,
    } = @ptrFromInt(1073815824);

    pub const JOFR1: *volatile packed struct(u32) {
        JOFFSET1: u12,
        __reserved__406: u20,
    } = @ptrFromInt(1073815828);

    pub const JOFR2: *volatile packed struct(u32) {
        JOFFSET2: u12,
        __reserved__407: u20,
    } = @ptrFromInt(1073815832);

    pub const JOFR3: *volatile packed struct(u32) {
        JOFFSET3: u12,
        __reserved__408: u20,
    } = @ptrFromInt(1073815836);

    pub const JOFR4: *volatile packed struct(u32) {
        JOFFSET4: u12,
        __reserved__409: u20,
    } = @ptrFromInt(1073815840);

    pub const HTR: *volatile packed struct(u32) {
        HT: u12,
        __reserved__410: u20,
    } = @ptrFromInt(1073815844);

    pub const LTR: *volatile packed struct(u32) {
        LT: u12,
        __reserved__411: u20,
    } = @ptrFromInt(1073815848);

    pub const SQR1: *volatile packed struct(u32) {
        SQ13: u5,
        SQ14: u5,
        SQ15: u5,
        SQ16: u5,
        L: u4,
        __reserved__412: u8,
    } = @ptrFromInt(1073815852);

    pub const SQR2: *volatile packed struct(u32) {
        SQ7: u5,
        SQ8: u5,
        SQ9: u5,
        SQ10: u5,
        SQ11: u5,
        SQ12: u5,
        __reserved__413: u2,
    } = @ptrFromInt(1073815856);

    pub const SQR3: *volatile packed struct(u32) {
        SQ1: u5,
        SQ2: u5,
        SQ3: u5,
        SQ4: u5,
        SQ5: u5,
        SQ6: u5,
        __reserved__414: u2,
    } = @ptrFromInt(1073815860);

    pub const JSQR: *volatile packed struct(u32) {
        JSQ1: u5,
        JSQ2: u5,
        JSQ3: u5,
        JSQ4: u5,
        JL: u2,
        __reserved__415: u10,
    } = @ptrFromInt(1073815864);

    pub const JDR1: *volatile packed struct(u32) {
        JDATA: u16,
        __reserved__416: u16,
    } = @ptrFromInt(1073815868);

    pub const JDR2: *volatile packed struct(u32) {
        JDATA: u16,
        __reserved__417: u16,
    } = @ptrFromInt(1073815872);

    pub const JDR3: *volatile packed struct(u32) {
        JDATA: u16,
        __reserved__418: u16,
    } = @ptrFromInt(1073815876);

    pub const JDR4: *volatile packed struct(u32) {
        JDATA: u16,
        __reserved__419: u16,
    } = @ptrFromInt(1073815880);

    pub const DR: *volatile packed struct(u32) {
        DATA: u16,
        __reserved__420: u16,
    } = @ptrFromInt(1073815884);
};

pub const ADC3 = struct {
    pub const SR: *volatile packed struct(u32) {
        AWD: u1,
        EOC: u1,
        JEOC: u1,
        JSTRT: u1,
        STRT: u1,
        OVR: u1,
        __reserved__421: u26,
    } = @ptrFromInt(1073816064);

    pub const CR1: *volatile packed struct(u32) {
        AWDCH: u5,
        EOCIE: u1,
        AWDIE: u1,
        JEOCIE: u1,
        SCAN: u1,
        AWDSGL: u1,
        JAUTO: u1,
        DISCEN: u1,
        JDISCEN: u1,
        DISCNUM: u3,
        __reserved__422: u6,
        JAWDEN: u1,
        AWDEN: u1,
        RES: u2,
        OVRIE: u1,
        __reserved__423: u5,
    } = @ptrFromInt(1073816068);

    pub const CR2: *volatile packed struct(u32) {
        ADON: u1,
        CONT: u1,
        __reserved__424: u6,
        DMA: u1,
        DDS: u1,
        EOCS: u1,
        ALIGN: u1,
        __reserved__425: u4,
        JEXTSEL: u4,
        JEXTEN: u2,
        JSWSTART: u1,
        __reserved__426: u1,
        EXTSEL: u4,
        EXTEN: u2,
        SWSTART: u1,
        __reserved__427: u1,
    } = @ptrFromInt(1073816072);

    pub const SMPR1: *volatile packed struct(u32) {
        SMPx_x: u32,
    } = @ptrFromInt(1073816076);

    pub const SMPR2: *volatile packed struct(u32) {
        SMPx_x: u32,
    } = @ptrFromInt(1073816080);

    pub const JOFR1: *volatile packed struct(u32) {
        JOFFSET1: u12,
        __reserved__428: u20,
    } = @ptrFromInt(1073816084);

    pub const JOFR2: *volatile packed struct(u32) {
        JOFFSET2: u12,
        __reserved__429: u20,
    } = @ptrFromInt(1073816088);

    pub const JOFR3: *volatile packed struct(u32) {
        JOFFSET3: u12,
        __reserved__430: u20,
    } = @ptrFromInt(1073816092);

    pub const JOFR4: *volatile packed struct(u32) {
        JOFFSET4: u12,
        __reserved__431: u20,
    } = @ptrFromInt(1073816096);

    pub const HTR: *volatile packed struct(u32) {
        HT: u12,
        __reserved__432: u20,
    } = @ptrFromInt(1073816100);

    pub const LTR: *volatile packed struct(u32) {
        LT: u12,
        __reserved__433: u20,
    } = @ptrFromInt(1073816104);

    pub const SQR1: *volatile packed struct(u32) {
        SQ13: u5,
        SQ14: u5,
        SQ15: u5,
        SQ16: u5,
        L: u4,
        __reserved__434: u8,
    } = @ptrFromInt(1073816108);

    pub const SQR2: *volatile packed struct(u32) {
        SQ7: u5,
        SQ8: u5,
        SQ9: u5,
        SQ10: u5,
        SQ11: u5,
        SQ12: u5,
        __reserved__435: u2,
    } = @ptrFromInt(1073816112);

    pub const SQR3: *volatile packed struct(u32) {
        SQ1: u5,
        SQ2: u5,
        SQ3: u5,
        SQ4: u5,
        SQ5: u5,
        SQ6: u5,
        __reserved__436: u2,
    } = @ptrFromInt(1073816116);

    pub const JSQR: *volatile packed struct(u32) {
        JSQ1: u5,
        JSQ2: u5,
        JSQ3: u5,
        JSQ4: u5,
        JL: u2,
        __reserved__437: u10,
    } = @ptrFromInt(1073816120);

    pub const JDR1: *volatile packed struct(u32) {
        JDATA: u16,
        __reserved__438: u16,
    } = @ptrFromInt(1073816124);

    pub const JDR2: *volatile packed struct(u32) {
        JDATA: u16,
        __reserved__439: u16,
    } = @ptrFromInt(1073816128);

    pub const JDR3: *volatile packed struct(u32) {
        JDATA: u16,
        __reserved__440: u16,
    } = @ptrFromInt(1073816132);

    pub const JDR4: *volatile packed struct(u32) {
        JDATA: u16,
        __reserved__441: u16,
    } = @ptrFromInt(1073816136);

    pub const DR: *volatile packed struct(u32) {
        DATA: u16,
        __reserved__442: u16,
    } = @ptrFromInt(1073816140);
};

pub const USART6 = struct {
    pub const SR: *volatile packed struct(u32) {
        PE: u1,
        FE: u1,
        NF: u1,
        ORE: u1,
        IDLE: u1,
        RXNE: u1,
        TC: u1,
        TXE: u1,
        LBD: u1,
        CTS: u1,
        __reserved__443: u22,
    } = @ptrFromInt(1073812480);

    pub const DR: *volatile packed struct(u32) {
        DR: u9,
        __reserved__444: u23,
    } = @ptrFromInt(1073812484);

    pub const BRR: *volatile packed struct(u32) {
        DIV_Fraction: u4,
        DIV_Mantissa: u12,
        __reserved__445: u16,
    } = @ptrFromInt(1073812488);

    pub const CR1: *volatile packed struct(u32) {
        SBK: u1,
        RWU: u1,
        RE: u1,
        TE: u1,
        IDLEIE: u1,
        RXNEIE: u1,
        TCIE: u1,
        TXEIE: u1,
        PEIE: u1,
        PS: u1,
        PCE: u1,
        WAKE: u1,
        M: u1,
        UE: u1,
        __reserved__446: u1,
        OVER8: u1,
        __reserved__447: u16,
    } = @ptrFromInt(1073812492);

    pub const CR2: *volatile packed struct(u32) {
        ADD: u4,
        __reserved__448: u1,
        LBDL: u1,
        LBDIE: u1,
        __reserved__449: u1,
        LBCL: u1,
        CPHA: u1,
        CPOL: u1,
        CLKEN: u1,
        STOP: u2,
        LINEN: u1,
        __reserved__450: u17,
    } = @ptrFromInt(1073812496);

    pub const CR3: *volatile packed struct(u32) {
        EIE: u1,
        IREN: u1,
        IRLP: u1,
        HDSEL: u1,
        NACK: u1,
        SCEN: u1,
        DMAR: u1,
        DMAT: u1,
        RTSE: u1,
        CTSE: u1,
        CTSIE: u1,
        ONEBIT: u1,
        __reserved__451: u20,
    } = @ptrFromInt(1073812500);

    pub const GTPR: *volatile packed struct(u32) {
        PSC: u8,
        GT: u8,
        __reserved__452: u16,
    } = @ptrFromInt(1073812504);
};

pub const USART1 = struct {
    pub const SR: *volatile packed struct(u32) {
        PE: u1,
        FE: u1,
        NF: u1,
        ORE: u1,
        IDLE: u1,
        RXNE: u1,
        TC: u1,
        TXE: u1,
        LBD: u1,
        CTS: u1,
        __reserved__453: u22,
    } = @ptrFromInt(1073811456);

    pub const DR: *volatile packed struct(u32) {
        DR: u9,
        __reserved__454: u23,
    } = @ptrFromInt(1073811460);

    pub const BRR: *volatile packed struct(u32) {
        DIV_Fraction: u4,
        DIV_Mantissa: u12,
        __reserved__455: u16,
    } = @ptrFromInt(1073811464);

    pub const CR1: *volatile packed struct(u32) {
        SBK: u1,
        RWU: u1,
        RE: u1,
        TE: u1,
        IDLEIE: u1,
        RXNEIE: u1,
        TCIE: u1,
        TXEIE: u1,
        PEIE: u1,
        PS: u1,
        PCE: u1,
        WAKE: u1,
        M: u1,
        UE: u1,
        __reserved__456: u1,
        OVER8: u1,
        __reserved__457: u16,
    } = @ptrFromInt(1073811468);

    pub const CR2: *volatile packed struct(u32) {
        ADD: u4,
        __reserved__458: u1,
        LBDL: u1,
        LBDIE: u1,
        __reserved__459: u1,
        LBCL: u1,
        CPHA: u1,
        CPOL: u1,
        CLKEN: u1,
        STOP: u2,
        LINEN: u1,
        __reserved__460: u17,
    } = @ptrFromInt(1073811472);

    pub const CR3: *volatile packed struct(u32) {
        EIE: u1,
        IREN: u1,
        IRLP: u1,
        HDSEL: u1,
        NACK: u1,
        SCEN: u1,
        DMAR: u1,
        DMAT: u1,
        RTSE: u1,
        CTSE: u1,
        CTSIE: u1,
        ONEBIT: u1,
        __reserved__461: u20,
    } = @ptrFromInt(1073811476);

    pub const GTPR: *volatile packed struct(u32) {
        PSC: u8,
        GT: u8,
        __reserved__462: u16,
    } = @ptrFromInt(1073811480);
};

pub const USART2 = struct {
    pub const SR: *volatile packed struct(u32) {
        PE: u1,
        FE: u1,
        NF: u1,
        ORE: u1,
        IDLE: u1,
        RXNE: u1,
        TC: u1,
        TXE: u1,
        LBD: u1,
        CTS: u1,
        __reserved__463: u22,
    } = @ptrFromInt(1073759232);

    pub const DR: *volatile packed struct(u32) {
        DR: u9,
        __reserved__464: u23,
    } = @ptrFromInt(1073759236);

    pub const BRR: *volatile packed struct(u32) {
        DIV_Fraction: u4,
        DIV_Mantissa: u12,
        __reserved__465: u16,
    } = @ptrFromInt(1073759240);

    pub const CR1: *volatile packed struct(u32) {
        SBK: u1,
        RWU: u1,
        RE: u1,
        TE: u1,
        IDLEIE: u1,
        RXNEIE: u1,
        TCIE: u1,
        TXEIE: u1,
        PEIE: u1,
        PS: u1,
        PCE: u1,
        WAKE: u1,
        M: u1,
        UE: u1,
        __reserved__466: u1,
        OVER8: u1,
        __reserved__467: u16,
    } = @ptrFromInt(1073759244);

    pub const CR2: *volatile packed struct(u32) {
        ADD: u4,
        __reserved__468: u1,
        LBDL: u1,
        LBDIE: u1,
        __reserved__469: u1,
        LBCL: u1,
        CPHA: u1,
        CPOL: u1,
        CLKEN: u1,
        STOP: u2,
        LINEN: u1,
        __reserved__470: u17,
    } = @ptrFromInt(1073759248);

    pub const CR3: *volatile packed struct(u32) {
        EIE: u1,
        IREN: u1,
        IRLP: u1,
        HDSEL: u1,
        NACK: u1,
        SCEN: u1,
        DMAR: u1,
        DMAT: u1,
        RTSE: u1,
        CTSE: u1,
        CTSIE: u1,
        ONEBIT: u1,
        __reserved__471: u20,
    } = @ptrFromInt(1073759252);

    pub const GTPR: *volatile packed struct(u32) {
        PSC: u8,
        GT: u8,
        __reserved__472: u16,
    } = @ptrFromInt(1073759256);
};

pub const USART3 = struct {
    pub const SR: *volatile packed struct(u32) {
        PE: u1,
        FE: u1,
        NF: u1,
        ORE: u1,
        IDLE: u1,
        RXNE: u1,
        TC: u1,
        TXE: u1,
        LBD: u1,
        CTS: u1,
        __reserved__473: u22,
    } = @ptrFromInt(1073760256);

    pub const DR: *volatile packed struct(u32) {
        DR: u9,
        __reserved__474: u23,
    } = @ptrFromInt(1073760260);

    pub const BRR: *volatile packed struct(u32) {
        DIV_Fraction: u4,
        DIV_Mantissa: u12,
        __reserved__475: u16,
    } = @ptrFromInt(1073760264);

    pub const CR1: *volatile packed struct(u32) {
        SBK: u1,
        RWU: u1,
        RE: u1,
        TE: u1,
        IDLEIE: u1,
        RXNEIE: u1,
        TCIE: u1,
        TXEIE: u1,
        PEIE: u1,
        PS: u1,
        PCE: u1,
        WAKE: u1,
        M: u1,
        UE: u1,
        __reserved__476: u1,
        OVER8: u1,
        __reserved__477: u16,
    } = @ptrFromInt(1073760268);

    pub const CR2: *volatile packed struct(u32) {
        ADD: u4,
        __reserved__478: u1,
        LBDL: u1,
        LBDIE: u1,
        __reserved__479: u1,
        LBCL: u1,
        CPHA: u1,
        CPOL: u1,
        CLKEN: u1,
        STOP: u2,
        LINEN: u1,
        __reserved__480: u17,
    } = @ptrFromInt(1073760272);

    pub const CR3: *volatile packed struct(u32) {
        EIE: u1,
        IREN: u1,
        IRLP: u1,
        HDSEL: u1,
        NACK: u1,
        SCEN: u1,
        DMAR: u1,
        DMAT: u1,
        RTSE: u1,
        CTSE: u1,
        CTSIE: u1,
        ONEBIT: u1,
        __reserved__481: u20,
    } = @ptrFromInt(1073760276);

    pub const GTPR: *volatile packed struct(u32) {
        PSC: u8,
        GT: u8,
        __reserved__482: u16,
    } = @ptrFromInt(1073760280);
};

pub const DAC = struct {
    pub const CR: *volatile packed struct(u32) {
        EN1: u1,
        BOFF1: u1,
        TEN1: u1,
        TSEL1: u3,
        WAVE1: u2,
        MAMP1: u4,
        DMAEN1: u1,
        DMAUDRIE1: u1,
        __reserved__483: u2,
        EN2: u1,
        BOFF2: u1,
        TEN2: u1,
        TSEL2: u3,
        WAVE2: u2,
        MAMP2: u4,
        DMAEN2: u1,
        DMAUDRIE2: u1,
        __reserved__484: u2,
    } = @ptrFromInt(1073771520);

    pub const SWTRIGR: *volatile packed struct(u32) {
        SWTRIG1: u1,
        SWTRIG2: u1,
        __reserved__485: u30,
    } = @ptrFromInt(1073771524);

    pub const DHR12R1: *volatile packed struct(u32) {
        DACC1DHR: u12,
        __reserved__486: u20,
    } = @ptrFromInt(1073771528);

    pub const DHR12L1: *volatile packed struct(u32) {
        __reserved__487: u4,
        DACC1DHR: u12,
        __reserved__488: u16,
    } = @ptrFromInt(1073771532);

    pub const DHR8R1: *volatile packed struct(u32) {
        DACC1DHR: u8,
        __reserved__489: u24,
    } = @ptrFromInt(1073771536);

    pub const DHR12R2: *volatile packed struct(u32) {
        DACC2DHR: u12,
        __reserved__490: u20,
    } = @ptrFromInt(1073771540);

    pub const DHR12L2: *volatile packed struct(u32) {
        __reserved__491: u4,
        DACC2DHR: u12,
        __reserved__492: u16,
    } = @ptrFromInt(1073771544);

    pub const DHR8R2: *volatile packed struct(u32) {
        DACC2DHR: u8,
        __reserved__493: u24,
    } = @ptrFromInt(1073771548);

    pub const DHR12RD: *volatile packed struct(u32) {
        DACC1DHR: u12,
        __reserved__494: u4,
        DACC2DHR: u12,
        __reserved__495: u4,
    } = @ptrFromInt(1073771552);

    pub const DHR12LD: *volatile packed struct(u32) {
        __reserved__496: u4,
        DACC1DHR: u12,
        __reserved__497: u4,
        DACC2DHR: u12,
    } = @ptrFromInt(1073771556);

    pub const DHR8RD: *volatile packed struct(u32) {
        DACC1DHR: u8,
        DACC2DHR: u8,
        __reserved__498: u16,
    } = @ptrFromInt(1073771560);

    pub const DOR1: *volatile packed struct(u32) {
        DACC1DOR: u12,
        __reserved__499: u20,
    } = @ptrFromInt(1073771564);

    pub const DOR2: *volatile packed struct(u32) {
        DACC2DOR: u12,
        __reserved__500: u20,
    } = @ptrFromInt(1073771568);

    pub const SR: *volatile packed struct(u32) {
        __reserved__501: u13,
        DMAUDR1: u1,
        __reserved__502: u15,
        DMAUDR2: u1,
        __reserved__503: u2,
    } = @ptrFromInt(1073771572);
};

pub const PWR = struct {
    pub const CR: *volatile packed struct(u32) {
        LPDS: u1,
        PDDS: u1,
        CWUF: u1,
        CSBF: u1,
        PVDE: u1,
        PLS: u3,
        DBP: u1,
        FPDS: u1,
        __reserved__504: u22,
    } = @ptrFromInt(1073770496);

    pub const CSR: *volatile packed struct(u32) {
        WUF: u1,
        SBF: u1,
        PVDO: u1,
        BRR: u1,
        __reserved__505: u4,
        EWUP: u1,
        BRE: u1,
        __reserved__506: u4,
        VOSRDY: u1,
        __reserved__507: u17,
    } = @ptrFromInt(1073770500);
};

pub const I2C3 = struct {
    pub const CR1: *volatile packed struct(u32) {
        PE: u1,
        SMBUS: u1,
        __reserved__508: u1,
        SMBTYPE: u1,
        ENARP: u1,
        ENPEC: u1,
        ENGC: u1,
        NOSTRETCH: u1,
        START: u1,
        STOP: u1,
        ACK: u1,
        POS: u1,
        PEC: u1,
        ALERT: u1,
        __reserved__509: u1,
        SWRST: u1,
        __reserved__510: u16,
    } = @ptrFromInt(1073765376);

    pub const CR2: *volatile packed struct(u32) {
        FREQ: u6,
        __reserved__511: u2,
        ITERREN: u1,
        ITEVTEN: u1,
        ITBUFEN: u1,
        DMAEN: u1,
        LAST: u1,
        __reserved__512: u19,
    } = @ptrFromInt(1073765380);

    pub const OAR1: *volatile packed struct(u32) {
        ADD0: u1,
        ADD7: u7,
        ADD10: u2,
        __reserved__513: u5,
        ADDMODE: u1,
        __reserved__514: u16,
    } = @ptrFromInt(1073765384);

    pub const OAR2: *volatile packed struct(u32) {
        ENDUAL: u1,
        ADD2: u7,
        __reserved__515: u24,
    } = @ptrFromInt(1073765388);

    pub const DR: *volatile packed struct(u32) {
        DR: u8,
        __reserved__516: u24,
    } = @ptrFromInt(1073765392);

    pub const SR1: *volatile packed struct(u32) {
        SB: u1,
        ADDR: u1,
        BTF: u1,
        ADD10: u1,
        STOPF: u1,
        __reserved__517: u1,
        RxNE: u1,
        TxE: u1,
        BERR: u1,
        ARLO: u1,
        AF: u1,
        OVR: u1,
        PECERR: u1,
        __reserved__518: u1,
        TIMEOUT: u1,
        SMBALERT: u1,
        __reserved__519: u16,
    } = @ptrFromInt(1073765396);

    pub const SR2: *volatile packed struct(u32) {
        MSL: u1,
        BUSY: u1,
        TRA: u1,
        __reserved__520: u1,
        GENCALL: u1,
        SMBDEFAULT: u1,
        SMBHOST: u1,
        DUALF: u1,
        PEC: u8,
        __reserved__521: u16,
    } = @ptrFromInt(1073765400);

    pub const CCR: *volatile packed struct(u32) {
        CCR: u12,
        __reserved__522: u2,
        DUTY: u1,
        F_S: u1,
        __reserved__523: u16,
    } = @ptrFromInt(1073765404);

    pub const TRISE: *volatile packed struct(u32) {
        TRISE: u6,
        __reserved__524: u26,
    } = @ptrFromInt(1073765408);
};

pub const I2C2 = struct {
    pub const CR1: *volatile packed struct(u32) {
        PE: u1,
        SMBUS: u1,
        __reserved__525: u1,
        SMBTYPE: u1,
        ENARP: u1,
        ENPEC: u1,
        ENGC: u1,
        NOSTRETCH: u1,
        START: u1,
        STOP: u1,
        ACK: u1,
        POS: u1,
        PEC: u1,
        ALERT: u1,
        __reserved__526: u1,
        SWRST: u1,
        __reserved__527: u16,
    } = @ptrFromInt(1073764352);

    pub const CR2: *volatile packed struct(u32) {
        FREQ: u6,
        __reserved__528: u2,
        ITERREN: u1,
        ITEVTEN: u1,
        ITBUFEN: u1,
        DMAEN: u1,
        LAST: u1,
        __reserved__529: u19,
    } = @ptrFromInt(1073764356);

    pub const OAR1: *volatile packed struct(u32) {
        ADD0: u1,
        ADD7: u7,
        ADD10: u2,
        __reserved__530: u5,
        ADDMODE: u1,
        __reserved__531: u16,
    } = @ptrFromInt(1073764360);

    pub const OAR2: *volatile packed struct(u32) {
        ENDUAL: u1,
        ADD2: u7,
        __reserved__532: u24,
    } = @ptrFromInt(1073764364);

    pub const DR: *volatile packed struct(u32) {
        DR: u8,
        __reserved__533: u24,
    } = @ptrFromInt(1073764368);

    pub const SR1: *volatile packed struct(u32) {
        SB: u1,
        ADDR: u1,
        BTF: u1,
        ADD10: u1,
        STOPF: u1,
        __reserved__534: u1,
        RxNE: u1,
        TxE: u1,
        BERR: u1,
        ARLO: u1,
        AF: u1,
        OVR: u1,
        PECERR: u1,
        __reserved__535: u1,
        TIMEOUT: u1,
        SMBALERT: u1,
        __reserved__536: u16,
    } = @ptrFromInt(1073764372);

    pub const SR2: *volatile packed struct(u32) {
        MSL: u1,
        BUSY: u1,
        TRA: u1,
        __reserved__537: u1,
        GENCALL: u1,
        SMBDEFAULT: u1,
        SMBHOST: u1,
        DUALF: u1,
        PEC: u8,
        __reserved__538: u16,
    } = @ptrFromInt(1073764376);

    pub const CCR: *volatile packed struct(u32) {
        CCR: u12,
        __reserved__539: u2,
        DUTY: u1,
        F_S: u1,
        __reserved__540: u16,
    } = @ptrFromInt(1073764380);

    pub const TRISE: *volatile packed struct(u32) {
        TRISE: u6,
        __reserved__541: u26,
    } = @ptrFromInt(1073764384);
};

pub const I2C1 = struct {
    pub const CR1: *volatile packed struct(u32) {
        PE: u1,
        SMBUS: u1,
        __reserved__542: u1,
        SMBTYPE: u1,
        ENARP: u1,
        ENPEC: u1,
        ENGC: u1,
        NOSTRETCH: u1,
        START: u1,
        STOP: u1,
        ACK: u1,
        POS: u1,
        PEC: u1,
        ALERT: u1,
        __reserved__543: u1,
        SWRST: u1,
        __reserved__544: u16,
    } = @ptrFromInt(1073763328);

    pub const CR2: *volatile packed struct(u32) {
        FREQ: u6,
        __reserved__545: u2,
        ITERREN: u1,
        ITEVTEN: u1,
        ITBUFEN: u1,
        DMAEN: u1,
        LAST: u1,
        __reserved__546: u19,
    } = @ptrFromInt(1073763332);

    pub const OAR1: *volatile packed struct(u32) {
        ADD0: u1,
        ADD7: u7,
        ADD10: u2,
        __reserved__547: u5,
        ADDMODE: u1,
        __reserved__548: u16,
    } = @ptrFromInt(1073763336);

    pub const OAR2: *volatile packed struct(u32) {
        ENDUAL: u1,
        ADD2: u7,
        __reserved__549: u24,
    } = @ptrFromInt(1073763340);

    pub const DR: *volatile packed struct(u32) {
        DR: u8,
        __reserved__550: u24,
    } = @ptrFromInt(1073763344);

    pub const SR1: *volatile packed struct(u32) {
        SB: u1,
        ADDR: u1,
        BTF: u1,
        ADD10: u1,
        STOPF: u1,
        __reserved__551: u1,
        RxNE: u1,
        TxE: u1,
        BERR: u1,
        ARLO: u1,
        AF: u1,
        OVR: u1,
        PECERR: u1,
        __reserved__552: u1,
        TIMEOUT: u1,
        SMBALERT: u1,
        __reserved__553: u16,
    } = @ptrFromInt(1073763348);

    pub const SR2: *volatile packed struct(u32) {
        MSL: u1,
        BUSY: u1,
        TRA: u1,
        __reserved__554: u1,
        GENCALL: u1,
        SMBDEFAULT: u1,
        SMBHOST: u1,
        DUALF: u1,
        PEC: u8,
        __reserved__555: u16,
    } = @ptrFromInt(1073763352);

    pub const CCR: *volatile packed struct(u32) {
        CCR: u12,
        __reserved__556: u2,
        DUTY: u1,
        F_S: u1,
        __reserved__557: u16,
    } = @ptrFromInt(1073763356);

    pub const TRISE: *volatile packed struct(u32) {
        TRISE: u6,
        __reserved__558: u26,
    } = @ptrFromInt(1073763360);
};

pub const IWDG = struct {
    pub const KR: *volatile packed struct(u32) {
        KEY: u16,
        __reserved__559: u16,
    } = @ptrFromInt(1073754112);

    pub const PR: *volatile packed struct(u32) {
        PR: u3,
        __reserved__560: u29,
    } = @ptrFromInt(1073754116);

    pub const RLR: *volatile packed struct(u32) {
        RL: u12,
        __reserved__561: u20,
    } = @ptrFromInt(1073754120);

    pub const SR: *volatile packed struct(u32) {
        PVU: u1,
        RVU: u1,
        __reserved__562: u30,
    } = @ptrFromInt(1073754124);
};

pub const WWDG = struct {
    pub const CR: *volatile packed struct(u32) {
        T: u7,
        WDGA: u1,
        __reserved__563: u24,
    } = @ptrFromInt(1073753088);

    pub const CFR: *volatile packed struct(u32) {
        W: u7,
        WDGTB0: u1,
        WDGTB1: u1,
        EWI: u1,
        __reserved__564: u22,
    } = @ptrFromInt(1073753092);

    pub const SR: *volatile packed struct(u32) {
        EWIF: u1,
        __reserved__565: u31,
    } = @ptrFromInt(1073753096);
};

pub const RTC = struct {
    pub const TR: *volatile packed struct(u32) {
        SU: u4,
        ST: u3,
        __reserved__566: u1,
        MNU: u4,
        MNT: u3,
        __reserved__567: u1,
        HU: u4,
        HT: u2,
        PM: u1,
        __reserved__568: u9,
    } = @ptrFromInt(1073752064);

    pub const DR: *volatile packed struct(u32) {
        DU: u4,
        DT: u2,
        __reserved__569: u2,
        MU: u4,
        MT: u1,
        WDU: u3,
        YU: u4,
        YT: u4,
        __reserved__570: u8,
    } = @ptrFromInt(1073752068);

    pub const CR: *volatile packed struct(u32) {
        WCKSEL: u3,
        TSEDGE: u1,
        REFCKON: u1,
        __reserved__571: u1,
        FMT: u1,
        DCE: u1,
        ALRAE: u1,
        ALRBE: u1,
        WUTE: u1,
        TSE: u1,
        ALRAIE: u1,
        ALRBIE: u1,
        WUTIE: u1,
        TSIE: u1,
        ADD1H: u1,
        SUB1H: u1,
        BKP: u1,
        __reserved__572: u1,
        POL: u1,
        OSEL: u2,
        COE: u1,
        __reserved__573: u8,
    } = @ptrFromInt(1073752072);

    pub const ISR: *volatile packed struct(u32) {
        ALRAWF: u1,
        ALRBWF: u1,
        WUTWF: u1,
        SHPF: u1,
        INITS: u1,
        RSF: u1,
        INITF: u1,
        INIT: u1,
        ALRAF: u1,
        ALRBF: u1,
        WUTF: u1,
        TSF: u1,
        TSOVF: u1,
        TAMP1F: u1,
        TAMP2F: u1,
        __reserved__574: u1,
        RECALPF: u1,
        __reserved__575: u15,
    } = @ptrFromInt(1073752076);

    pub const PRER: *volatile packed struct(u32) {
        PREDIV_S: u15,
        __reserved__576: u1,
        PREDIV_A: u7,
        __reserved__577: u9,
    } = @ptrFromInt(1073752080);

    pub const WUTR: *volatile packed struct(u32) {
        WUT: u16,
        __reserved__578: u16,
    } = @ptrFromInt(1073752084);

    pub const CALIBR: *volatile packed struct(u32) {
        DC: u5,
        __reserved__579: u2,
        DCS: u1,
        __reserved__580: u24,
    } = @ptrFromInt(1073752088);

    pub const ALRMAR: *volatile packed struct(u32) {
        SU: u4,
        ST: u3,
        MSK1: u1,
        MNU: u4,
        MNT: u3,
        MSK2: u1,
        HU: u4,
        HT: u2,
        PM: u1,
        MSK3: u1,
        DU: u4,
        DT: u2,
        WDSEL: u1,
        MSK4: u1,
    } = @ptrFromInt(1073752092);

    pub const ALRMBR: *volatile packed struct(u32) {
        SU: u4,
        ST: u3,
        MSK1: u1,
        MNU: u4,
        MNT: u3,
        MSK2: u1,
        HU: u4,
        HT: u2,
        PM: u1,
        MSK3: u1,
        DU: u4,
        DT: u2,
        WDSEL: u1,
        MSK4: u1,
    } = @ptrFromInt(1073752096);

    pub const WPR: *volatile packed struct(u32) {
        KEY: u8,
        __reserved__581: u24,
    } = @ptrFromInt(1073752100);

    pub const SSR: *volatile packed struct(u32) {
        SS: u16,
        __reserved__582: u16,
    } = @ptrFromInt(1073752104);

    pub const SHIFTR: *volatile packed struct(u32) {
        SUBFS: u15,
        __reserved__583: u16,
        ADD1S: u1,
    } = @ptrFromInt(1073752108);

    pub const TSTR: *volatile packed struct(u32) {
        TAMP1E: u1,
        TAMP1TRG: u1,
        TAMPIE: u1,
        __reserved__584: u13,
        TAMP1INSEL: u1,
        TSINSEL: u1,
        ALARMOUTTYPE: u1,
        __reserved__585: u13,
    } = @ptrFromInt(1073752112);

    pub const TSDR: *volatile packed struct(u32) {
        DU: u4,
        DT: u2,
        __reserved__586: u2,
        MU: u4,
        MT: u1,
        WDU: u3,
        __reserved__587: u16,
    } = @ptrFromInt(1073752116);

    pub const TSSSR: *volatile packed struct(u32) {
        SS: u16,
        __reserved__588: u16,
    } = @ptrFromInt(1073752120);

    pub const CALR: *volatile packed struct(u32) {
        CALM: u9,
        __reserved__589: u4,
        CALW16: u1,
        CALW8: u1,
        CALP: u1,
        __reserved__590: u16,
    } = @ptrFromInt(1073752124);

    pub const TAFCR: *volatile packed struct(u32) {
        TAMP1E: u1,
        TAMP1TRG: u1,
        TAMPIE: u1,
        TAMP2E: u1,
        TAMP2TRG: u1,
        __reserved__591: u2,
        TAMPTS: u1,
        TAMPFREQ: u3,
        TAMPFLT: u2,
        TAMPPRCH: u2,
        TAMPPUDIS: u1,
        TAMP1INSEL: u1,
        TSINSEL: u1,
        ALARMOUTTYPE: u1,
        __reserved__592: u13,
    } = @ptrFromInt(1073752128);

    pub const ALRMASSR: *volatile packed struct(u32) {
        SS: u15,
        __reserved__593: u9,
        MASKSS: u4,
        __reserved__594: u4,
    } = @ptrFromInt(1073752132);

    pub const ALRMBSSR: *volatile packed struct(u32) {
        SS: u15,
        __reserved__595: u9,
        MASKSS: u4,
        __reserved__596: u4,
    } = @ptrFromInt(1073752136);

    pub const BKP0R: *volatile packed struct(u32) {
        BKP: u32,
    } = @ptrFromInt(1073752144);

    pub const BKP1R: *volatile packed struct(u32) {
        BKP: u32,
    } = @ptrFromInt(1073752148);

    pub const BKP2R: *volatile packed struct(u32) {
        BKP: u32,
    } = @ptrFromInt(1073752152);

    pub const BKP3R: *volatile packed struct(u32) {
        BKP: u32,
    } = @ptrFromInt(1073752156);

    pub const BKP4R: *volatile packed struct(u32) {
        BKP: u32,
    } = @ptrFromInt(1073752160);

    pub const BKP5R: *volatile packed struct(u32) {
        BKP: u32,
    } = @ptrFromInt(1073752164);

    pub const BKP6R: *volatile packed struct(u32) {
        BKP: u32,
    } = @ptrFromInt(1073752168);

    pub const BKP7R: *volatile packed struct(u32) {
        BKP: u32,
    } = @ptrFromInt(1073752172);

    pub const BKP8R: *volatile packed struct(u32) {
        BKP: u32,
    } = @ptrFromInt(1073752176);

    pub const BKP9R: *volatile packed struct(u32) {
        BKP: u32,
    } = @ptrFromInt(1073752180);

    pub const BKP10R: *volatile packed struct(u32) {
        BKP: u32,
    } = @ptrFromInt(1073752184);

    pub const BKP11R: *volatile packed struct(u32) {
        BKP: u32,
    } = @ptrFromInt(1073752188);

    pub const BKP12R: *volatile packed struct(u32) {
        BKP: u32,
    } = @ptrFromInt(1073752192);

    pub const BKP13R: *volatile packed struct(u32) {
        BKP: u32,
    } = @ptrFromInt(1073752196);

    pub const BKP14R: *volatile packed struct(u32) {
        BKP: u32,
    } = @ptrFromInt(1073752200);

    pub const BKP15R: *volatile packed struct(u32) {
        BKP: u32,
    } = @ptrFromInt(1073752204);

    pub const BKP16R: *volatile packed struct(u32) {
        BKP: u32,
    } = @ptrFromInt(1073752208);

    pub const BKP17R: *volatile packed struct(u32) {
        BKP: u32,
    } = @ptrFromInt(1073752212);

    pub const BKP18R: *volatile packed struct(u32) {
        BKP: u32,
    } = @ptrFromInt(1073752216);

    pub const BKP19R: *volatile packed struct(u32) {
        BKP: u32,
    } = @ptrFromInt(1073752220);
};

pub const UART4 = struct {
    pub const SR: *volatile packed struct(u32) {
        PE: u1,
        FE: u1,
        NF: u1,
        ORE: u1,
        IDLE: u1,
        RXNE: u1,
        TC: u1,
        TXE: u1,
        LBD: u1,
        __reserved__597: u23,
    } = @ptrFromInt(1073761280);

    pub const DR: *volatile packed struct(u32) {
        DR: u9,
        __reserved__598: u23,
    } = @ptrFromInt(1073761284);

    pub const BRR: *volatile packed struct(u32) {
        DIV_Fraction: u4,
        DIV_Mantissa: u12,
        __reserved__599: u16,
    } = @ptrFromInt(1073761288);

    pub const CR1: *volatile packed struct(u32) {
        SBK: u1,
        RWU: u1,
        RE: u1,
        TE: u1,
        IDLEIE: u1,
        RXNEIE: u1,
        TCIE: u1,
        TXEIE: u1,
        PEIE: u1,
        PS: u1,
        PCE: u1,
        WAKE: u1,
        M: u1,
        UE: u1,
        __reserved__600: u1,
        OVER8: u1,
        __reserved__601: u16,
    } = @ptrFromInt(1073761292);

    pub const CR2: *volatile packed struct(u32) {
        ADD: u4,
        __reserved__602: u1,
        LBDL: u1,
        LBDIE: u1,
        __reserved__603: u5,
        STOP: u2,
        LINEN: u1,
        __reserved__604: u17,
    } = @ptrFromInt(1073761296);

    pub const CR3: *volatile packed struct(u32) {
        EIE: u1,
        IREN: u1,
        IRLP: u1,
        HDSEL: u1,
        __reserved__605: u2,
        DMAR: u1,
        DMAT: u1,
        __reserved__606: u3,
        ONEBIT: u1,
        __reserved__607: u20,
    } = @ptrFromInt(1073761300);
};

pub const UART5 = struct {
    pub const SR: *volatile packed struct(u32) {
        PE: u1,
        FE: u1,
        NF: u1,
        ORE: u1,
        IDLE: u1,
        RXNE: u1,
        TC: u1,
        TXE: u1,
        LBD: u1,
        __reserved__608: u23,
    } = @ptrFromInt(1073762304);

    pub const DR: *volatile packed struct(u32) {
        DR: u9,
        __reserved__609: u23,
    } = @ptrFromInt(1073762308);

    pub const BRR: *volatile packed struct(u32) {
        DIV_Fraction: u4,
        DIV_Mantissa: u12,
        __reserved__610: u16,
    } = @ptrFromInt(1073762312);

    pub const CR1: *volatile packed struct(u32) {
        SBK: u1,
        RWU: u1,
        RE: u1,
        TE: u1,
        IDLEIE: u1,
        RXNEIE: u1,
        TCIE: u1,
        TXEIE: u1,
        PEIE: u1,
        PS: u1,
        PCE: u1,
        WAKE: u1,
        M: u1,
        UE: u1,
        __reserved__611: u1,
        OVER8: u1,
        __reserved__612: u16,
    } = @ptrFromInt(1073762316);

    pub const CR2: *volatile packed struct(u32) {
        ADD: u4,
        __reserved__613: u1,
        LBDL: u1,
        LBDIE: u1,
        __reserved__614: u5,
        STOP: u2,
        LINEN: u1,
        __reserved__615: u17,
    } = @ptrFromInt(1073762320);

    pub const CR3: *volatile packed struct(u32) {
        EIE: u1,
        IREN: u1,
        IRLP: u1,
        HDSEL: u1,
        __reserved__616: u2,
        DMAR: u1,
        DMAT: u1,
        __reserved__617: u3,
        ONEBIT: u1,
        __reserved__618: u20,
    } = @ptrFromInt(1073762324);
};

pub const C_ADC = struct {
    pub const CSR: *volatile packed struct(u32) {
        AWD1: u1,
        EOC1: u1,
        JEOC1: u1,
        JSTRT1: u1,
        STRT1: u1,
        OVR1: u1,
        __reserved__619: u2,
        AWD2: u1,
        EOC2: u1,
        JEOC2: u1,
        JSTRT2: u1,
        STRT2: u1,
        OVR2: u1,
        __reserved__620: u2,
        AWD3: u1,
        EOC3: u1,
        JEOC3: u1,
        JSTRT3: u1,
        STRT3: u1,
        OVR3: u1,
        __reserved__621: u10,
    } = @ptrFromInt(1073816320);

    pub const CCR: *volatile packed struct(u32) {
        MULT: u5,
        __reserved__622: u3,
        DELAY: u4,
        __reserved__623: u1,
        DDS: u1,
        DMA: u2,
        ADCPRE: u2,
        __reserved__624: u4,
        VBATE: u1,
        TSVREFE: u1,
        __reserved__625: u8,
    } = @ptrFromInt(1073816324);

    pub const CDR: *volatile packed struct(u32) {
        DATA1: u16,
        DATA2: u16,
    } = @ptrFromInt(1073816328);
};

pub const TIM1 = struct {
    pub const CR1: *volatile packed struct(u32) {
        CEN: u1,
        UDIS: u1,
        URS: u1,
        OPM: u1,
        DIR: u1,
        CMS: u2,
        ARPE: u1,
        CKD: u2,
        __reserved__626: u22,
    } = @ptrFromInt(1073807360);

    pub const CR2: *volatile packed struct(u32) {
        CCPC: u1,
        __reserved__627: u1,
        CCUS: u1,
        CCDS: u1,
        MMS: u3,
        TI1S: u1,
        OIS1: u1,
        OIS1N: u1,
        OIS2: u1,
        OIS2N: u1,
        OIS3: u1,
        OIS3N: u1,
        OIS4: u1,
        __reserved__628: u17,
    } = @ptrFromInt(1073807364);

    pub const SMCR: *volatile packed struct(u32) {
        SMS: u3,
        __reserved__629: u1,
        TS: u3,
        MSM: u1,
        ETF: u4,
        ETPS: u2,
        ECE: u1,
        ETP: u1,
        __reserved__630: u16,
    } = @ptrFromInt(1073807368);

    pub const DIER: *volatile packed struct(u32) {
        UIE: u1,
        CC1IE: u1,
        CC2IE: u1,
        CC3IE: u1,
        CC4IE: u1,
        COMIE: u1,
        TIE: u1,
        BIE: u1,
        UDE: u1,
        CC1DE: u1,
        CC2DE: u1,
        CC3DE: u1,
        CC4DE: u1,
        COMDE: u1,
        TDE: u1,
        __reserved__631: u17,
    } = @ptrFromInt(1073807372);

    pub const SR: *volatile packed struct(u32) {
        UIF: u1,
        CC1IF: u1,
        CC2IF: u1,
        CC3IF: u1,
        CC4IF: u1,
        COMIF: u1,
        TIF: u1,
        BIF: u1,
        __reserved__632: u1,
        CC1OF: u1,
        CC2OF: u1,
        CC3OF: u1,
        CC4OF: u1,
        __reserved__633: u19,
    } = @ptrFromInt(1073807376);

    pub const EGR: *volatile packed struct(u32) {
        UG: u1,
        CC1G: u1,
        CC2G: u1,
        CC3G: u1,
        CC4G: u1,
        COMG: u1,
        TG: u1,
        BG: u1,
        __reserved__634: u24,
    } = @ptrFromInt(1073807380);

    pub const CCMR1_Output: *volatile packed struct(u32) {
        CC1S: u2,
        OC1FE: u1,
        OC1PE: u1,
        OC1M: u3,
        OC1CE: u1,
        CC2S: u2,
        OC2FE: u1,
        OC2PE: u1,
        OC2M: u3,
        OC2CE: u1,
        __reserved__635: u16,
    } = @ptrFromInt(1073807384);

    pub const CCMR1_Input: *volatile packed struct(u32) {
        CC1S: u2,
        ICPCS: u2,
        IC1F: u4,
        CC2S: u2,
        IC2PCS: u2,
        IC2F: u4,
        __reserved__636: u16,
    } = @ptrFromInt(1073807384);

    pub const CCMR2_Output: *volatile packed struct(u32) {
        CC3S: u2,
        OC3FE: u1,
        OC3PE: u1,
        OC3M: u3,
        OC3CE: u1,
        CC4S: u2,
        OC4FE: u1,
        OC4PE: u1,
        OC4M: u3,
        OC4CE: u1,
        __reserved__637: u16,
    } = @ptrFromInt(1073807388);

    pub const CCMR2_Input: *volatile packed struct(u32) {
        CC3S: u2,
        IC3PSC: u2,
        IC3F: u4,
        CC4S: u2,
        IC4PSC: u2,
        IC4F: u4,
        __reserved__638: u16,
    } = @ptrFromInt(1073807388);

    pub const CCER: *volatile packed struct(u32) {
        CC1E: u1,
        CC1P: u1,
        CC1NE: u1,
        CC1NP: u1,
        CC2E: u1,
        CC2P: u1,
        CC2NE: u1,
        CC2NP: u1,
        CC3E: u1,
        CC3P: u1,
        CC3NE: u1,
        CC3NP: u1,
        CC4E: u1,
        CC4P: u1,
        __reserved__639: u18,
    } = @ptrFromInt(1073807392);

    pub const CNT: *volatile packed struct(u32) {
        CNT: u16,
        __reserved__640: u16,
    } = @ptrFromInt(1073807396);

    pub const PSC: *volatile packed struct(u32) {
        PSC: u16,
        __reserved__641: u16,
    } = @ptrFromInt(1073807400);

    pub const ARR: *volatile packed struct(u32) {
        ARR: u16,
        __reserved__642: u16,
    } = @ptrFromInt(1073807404);

    pub const CCR1: *volatile packed struct(u32) {
        CCR1: u16,
        __reserved__643: u16,
    } = @ptrFromInt(1073807412);

    pub const CCR2: *volatile packed struct(u32) {
        CCR2: u16,
        __reserved__644: u16,
    } = @ptrFromInt(1073807416);

    pub const CCR3: *volatile packed struct(u32) {
        CCR3: u16,
        __reserved__645: u16,
    } = @ptrFromInt(1073807420);

    pub const CCR4: *volatile packed struct(u32) {
        CCR4: u16,
        __reserved__646: u16,
    } = @ptrFromInt(1073807424);

    pub const DCR: *volatile packed struct(u32) {
        DBA: u5,
        __reserved__647: u3,
        DBL: u5,
        __reserved__648: u19,
    } = @ptrFromInt(1073807432);

    pub const DMAR: *volatile packed struct(u32) {
        DMAB: u16,
        __reserved__649: u16,
    } = @ptrFromInt(1073807436);

    pub const RCR: *volatile packed struct(u32) {
        REP: u8,
        __reserved__650: u24,
    } = @ptrFromInt(1073807408);

    pub const BDTR: *volatile packed struct(u32) {
        DTG: u8,
        LOCK: u2,
        OSSI: u1,
        OSSR: u1,
        BKE: u1,
        BKP: u1,
        AOE: u1,
        MOE: u1,
        __reserved__651: u16,
    } = @ptrFromInt(1073807428);
};

pub const TIM8 = struct {
    pub const CR1: *volatile packed struct(u32) {
        CEN: u1,
        UDIS: u1,
        URS: u1,
        OPM: u1,
        DIR: u1,
        CMS: u2,
        ARPE: u1,
        CKD: u2,
        __reserved__652: u22,
    } = @ptrFromInt(1073808384);

    pub const CR2: *volatile packed struct(u32) {
        CCPC: u1,
        __reserved__653: u1,
        CCUS: u1,
        CCDS: u1,
        MMS: u3,
        TI1S: u1,
        OIS1: u1,
        OIS1N: u1,
        OIS2: u1,
        OIS2N: u1,
        OIS3: u1,
        OIS3N: u1,
        OIS4: u1,
        __reserved__654: u17,
    } = @ptrFromInt(1073808388);

    pub const SMCR: *volatile packed struct(u32) {
        SMS: u3,
        __reserved__655: u1,
        TS: u3,
        MSM: u1,
        ETF: u4,
        ETPS: u2,
        ECE: u1,
        ETP: u1,
        __reserved__656: u16,
    } = @ptrFromInt(1073808392);

    pub const DIER: *volatile packed struct(u32) {
        UIE: u1,
        CC1IE: u1,
        CC2IE: u1,
        CC3IE: u1,
        CC4IE: u1,
        COMIE: u1,
        TIE: u1,
        BIE: u1,
        UDE: u1,
        CC1DE: u1,
        CC2DE: u1,
        CC3DE: u1,
        CC4DE: u1,
        COMDE: u1,
        TDE: u1,
        __reserved__657: u17,
    } = @ptrFromInt(1073808396);

    pub const SR: *volatile packed struct(u32) {
        UIF: u1,
        CC1IF: u1,
        CC2IF: u1,
        CC3IF: u1,
        CC4IF: u1,
        COMIF: u1,
        TIF: u1,
        BIF: u1,
        __reserved__658: u1,
        CC1OF: u1,
        CC2OF: u1,
        CC3OF: u1,
        CC4OF: u1,
        __reserved__659: u19,
    } = @ptrFromInt(1073808400);

    pub const EGR: *volatile packed struct(u32) {
        UG: u1,
        CC1G: u1,
        CC2G: u1,
        CC3G: u1,
        CC4G: u1,
        COMG: u1,
        TG: u1,
        BG: u1,
        __reserved__660: u24,
    } = @ptrFromInt(1073808404);

    pub const CCMR1_Output: *volatile packed struct(u32) {
        CC1S: u2,
        OC1FE: u1,
        OC1PE: u1,
        OC1M: u3,
        OC1CE: u1,
        CC2S: u2,
        OC2FE: u1,
        OC2PE: u1,
        OC2M: u3,
        OC2CE: u1,
        __reserved__661: u16,
    } = @ptrFromInt(1073808408);

    pub const CCMR1_Input: *volatile packed struct(u32) {
        CC1S: u2,
        ICPCS: u2,
        IC1F: u4,
        CC2S: u2,
        IC2PCS: u2,
        IC2F: u4,
        __reserved__662: u16,
    } = @ptrFromInt(1073808408);

    pub const CCMR2_Output: *volatile packed struct(u32) {
        CC3S: u2,
        OC3FE: u1,
        OC3PE: u1,
        OC3M: u3,
        OC3CE: u1,
        CC4S: u2,
        OC4FE: u1,
        OC4PE: u1,
        OC4M: u3,
        OC4CE: u1,
        __reserved__663: u16,
    } = @ptrFromInt(1073808412);

    pub const CCMR2_Input: *volatile packed struct(u32) {
        CC3S: u2,
        IC3PSC: u2,
        IC3F: u4,
        CC4S: u2,
        IC4PSC: u2,
        IC4F: u4,
        __reserved__664: u16,
    } = @ptrFromInt(1073808412);

    pub const CCER: *volatile packed struct(u32) {
        CC1E: u1,
        CC1P: u1,
        CC1NE: u1,
        CC1NP: u1,
        CC2E: u1,
        CC2P: u1,
        CC2NE: u1,
        CC2NP: u1,
        CC3E: u1,
        CC3P: u1,
        CC3NE: u1,
        CC3NP: u1,
        CC4E: u1,
        CC4P: u1,
        __reserved__665: u18,
    } = @ptrFromInt(1073808416);

    pub const CNT: *volatile packed struct(u32) {
        CNT: u16,
        __reserved__666: u16,
    } = @ptrFromInt(1073808420);

    pub const PSC: *volatile packed struct(u32) {
        PSC: u16,
        __reserved__667: u16,
    } = @ptrFromInt(1073808424);

    pub const ARR: *volatile packed struct(u32) {
        ARR: u16,
        __reserved__668: u16,
    } = @ptrFromInt(1073808428);

    pub const CCR1: *volatile packed struct(u32) {
        CCR1: u16,
        __reserved__669: u16,
    } = @ptrFromInt(1073808436);

    pub const CCR2: *volatile packed struct(u32) {
        CCR2: u16,
        __reserved__670: u16,
    } = @ptrFromInt(1073808440);

    pub const CCR3: *volatile packed struct(u32) {
        CCR3: u16,
        __reserved__671: u16,
    } = @ptrFromInt(1073808444);

    pub const CCR4: *volatile packed struct(u32) {
        CCR4: u16,
        __reserved__672: u16,
    } = @ptrFromInt(1073808448);

    pub const DCR: *volatile packed struct(u32) {
        DBA: u5,
        __reserved__673: u3,
        DBL: u5,
        __reserved__674: u19,
    } = @ptrFromInt(1073808456);

    pub const DMAR: *volatile packed struct(u32) {
        DMAB: u16,
        __reserved__675: u16,
    } = @ptrFromInt(1073808460);

    pub const RCR: *volatile packed struct(u32) {
        REP: u8,
        __reserved__676: u24,
    } = @ptrFromInt(1073808432);

    pub const BDTR: *volatile packed struct(u32) {
        DTG: u8,
        LOCK: u2,
        OSSI: u1,
        OSSR: u1,
        BKE: u1,
        BKP: u1,
        AOE: u1,
        MOE: u1,
        __reserved__677: u16,
    } = @ptrFromInt(1073808452);
};

pub const TIM2 = struct {
    pub const CR1: *volatile packed struct(u32) {
        CEN: u1,
        UDIS: u1,
        URS: u1,
        OPM: u1,
        DIR: u1,
        CMS: u2,
        ARPE: u1,
        CKD: u2,
        __reserved__678: u22,
    } = @ptrFromInt(1073741824);

    pub const CR2: *volatile packed struct(u32) {
        __reserved__679: u3,
        CCDS: u1,
        MMS: u3,
        TI1S: u1,
        __reserved__680: u24,
    } = @ptrFromInt(1073741828);

    pub const SMCR: *volatile packed struct(u32) {
        SMS: u3,
        __reserved__681: u1,
        TS: u3,
        MSM: u1,
        ETF: u4,
        ETPS: u2,
        ECE: u1,
        ETP: u1,
        __reserved__682: u16,
    } = @ptrFromInt(1073741832);

    pub const DIER: *volatile packed struct(u32) {
        UIE: u1,
        CC1IE: u1,
        CC2IE: u1,
        CC3IE: u1,
        CC4IE: u1,
        __reserved__683: u1,
        TIE: u1,
        __reserved__684: u1,
        UDE: u1,
        CC1DE: u1,
        CC2DE: u1,
        CC3DE: u1,
        CC4DE: u1,
        __reserved__685: u1,
        TDE: u1,
        __reserved__686: u17,
    } = @ptrFromInt(1073741836);

    pub const SR: *volatile packed struct(u32) {
        UIF: u1,
        CC1IF: u1,
        CC2IF: u1,
        CC3IF: u1,
        CC4IF: u1,
        __reserved__687: u1,
        TIF: u1,
        __reserved__688: u2,
        CC1OF: u1,
        CC2OF: u1,
        CC3OF: u1,
        CC4OF: u1,
        __reserved__689: u19,
    } = @ptrFromInt(1073741840);

    pub const EGR: *volatile packed struct(u32) {
        UG: u1,
        CC1G: u1,
        CC2G: u1,
        CC3G: u1,
        CC4G: u1,
        __reserved__690: u1,
        TG: u1,
        __reserved__691: u25,
    } = @ptrFromInt(1073741844);

    pub const CCMR1_Output: *volatile packed struct(u32) {
        CC1S: u2,
        OC1FE: u1,
        OC1PE: u1,
        OC1M: u3,
        OC1CE: u1,
        CC2S: u2,
        OC2FE: u1,
        OC2PE: u1,
        OC2M: u3,
        OC2CE: u1,
        __reserved__692: u16,
    } = @ptrFromInt(1073741848);

    pub const CCMR1_Input: *volatile packed struct(u32) {
        CC1S: u2,
        ICPCS: u2,
        IC1F: u4,
        CC2S: u2,
        IC2PCS: u2,
        IC2F: u4,
        __reserved__693: u16,
    } = @ptrFromInt(1073741848);

    pub const CCMR2_Output: *volatile packed struct(u32) {
        CC3S: u2,
        OC3FE: u1,
        OC3PE: u1,
        OC3M: u3,
        OC3CE: u1,
        CC4S: u2,
        OC4FE: u1,
        OC4PE: u1,
        OC4M: u3,
        OC4CE: u1,
        __reserved__694: u16,
    } = @ptrFromInt(1073741852);

    pub const CCMR2_Input: *volatile packed struct(u32) {
        CC3S: u2,
        IC3PSC: u2,
        IC3F: u4,
        CC4S: u2,
        IC4PSC: u2,
        IC4F: u4,
        __reserved__695: u16,
    } = @ptrFromInt(1073741852);

    pub const CCER: *volatile packed struct(u32) {
        CC1E: u1,
        CC1P: u1,
        __reserved__696: u1,
        CC1NP: u1,
        CC2E: u1,
        CC2P: u1,
        __reserved__697: u1,
        CC2NP: u1,
        CC3E: u1,
        CC3P: u1,
        __reserved__698: u1,
        CC3NP: u1,
        CC4E: u1,
        CC4P: u1,
        __reserved__699: u1,
        CC4NP: u1,
        __reserved__700: u16,
    } = @ptrFromInt(1073741856);

    pub const CNT: *volatile packed struct(u32) {
        CNT_L: u16,
        CNT_H: u16,
    } = @ptrFromInt(1073741860);

    pub const PSC: *volatile packed struct(u32) {
        PSC: u16,
        __reserved__701: u16,
    } = @ptrFromInt(1073741864);

    pub const ARR: *volatile packed struct(u32) {
        ARR_L: u16,
        ARR_H: u16,
    } = @ptrFromInt(1073741868);

    pub const CCR1: *volatile packed struct(u32) {
        CCR1_L: u16,
        CCR1_H: u16,
    } = @ptrFromInt(1073741876);

    pub const CCR2: *volatile packed struct(u32) {
        CCR2_L: u16,
        CCR2_H: u16,
    } = @ptrFromInt(1073741880);

    pub const CCR3: *volatile packed struct(u32) {
        CCR3_L: u16,
        CCR3_H: u16,
    } = @ptrFromInt(1073741884);

    pub const CCR4: *volatile packed struct(u32) {
        CCR4_L: u16,
        CCR4_H: u16,
    } = @ptrFromInt(1073741888);

    pub const DCR: *volatile packed struct(u32) {
        DBA: u5,
        __reserved__702: u3,
        DBL: u5,
        __reserved__703: u19,
    } = @ptrFromInt(1073741896);

    pub const DMAR: *volatile packed struct(u32) {
        DMAB: u16,
        __reserved__704: u16,
    } = @ptrFromInt(1073741900);

    pub const OR: *volatile packed struct(u32) {
        __reserved__705: u10,
        ITR1_RMP: u2,
        __reserved__706: u20,
    } = @ptrFromInt(1073741904);
};

pub const TIM3 = struct {
    pub const CR1: *volatile packed struct(u32) {
        CEN: u1,
        UDIS: u1,
        URS: u1,
        OPM: u1,
        DIR: u1,
        CMS: u2,
        ARPE: u1,
        CKD: u2,
        __reserved__707: u22,
    } = @ptrFromInt(1073742848);

    pub const CR2: *volatile packed struct(u32) {
        __reserved__708: u3,
        CCDS: u1,
        MMS: u3,
        TI1S: u1,
        __reserved__709: u24,
    } = @ptrFromInt(1073742852);

    pub const SMCR: *volatile packed struct(u32) {
        SMS: u3,
        __reserved__710: u1,
        TS: u3,
        MSM: u1,
        ETF: u4,
        ETPS: u2,
        ECE: u1,
        ETP: u1,
        __reserved__711: u16,
    } = @ptrFromInt(1073742856);

    pub const DIER: *volatile packed struct(u32) {
        UIE: u1,
        CC1IE: u1,
        CC2IE: u1,
        CC3IE: u1,
        CC4IE: u1,
        __reserved__712: u1,
        TIE: u1,
        __reserved__713: u1,
        UDE: u1,
        CC1DE: u1,
        CC2DE: u1,
        CC3DE: u1,
        CC4DE: u1,
        __reserved__714: u1,
        TDE: u1,
        __reserved__715: u17,
    } = @ptrFromInt(1073742860);

    pub const SR: *volatile packed struct(u32) {
        UIF: u1,
        CC1IF: u1,
        CC2IF: u1,
        CC3IF: u1,
        CC4IF: u1,
        __reserved__716: u1,
        TIF: u1,
        __reserved__717: u2,
        CC1OF: u1,
        CC2OF: u1,
        CC3OF: u1,
        CC4OF: u1,
        __reserved__718: u19,
    } = @ptrFromInt(1073742864);

    pub const EGR: *volatile packed struct(u32) {
        UG: u1,
        CC1G: u1,
        CC2G: u1,
        CC3G: u1,
        CC4G: u1,
        __reserved__719: u1,
        TG: u1,
        __reserved__720: u25,
    } = @ptrFromInt(1073742868);

    pub const CCMR1_Output: *volatile packed struct(u32) {
        CC1S: u2,
        OC1FE: u1,
        OC1PE: u1,
        OC1M: u3,
        OC1CE: u1,
        CC2S: u2,
        OC2FE: u1,
        OC2PE: u1,
        OC2M: u3,
        OC2CE: u1,
        __reserved__721: u16,
    } = @ptrFromInt(1073742872);

    pub const CCMR1_Input: *volatile packed struct(u32) {
        CC1S: u2,
        ICPCS: u2,
        IC1F: u4,
        CC2S: u2,
        IC2PCS: u2,
        IC2F: u4,
        __reserved__722: u16,
    } = @ptrFromInt(1073742872);

    pub const CCMR2_Output: *volatile packed struct(u32) {
        CC3S: u2,
        OC3FE: u1,
        OC3PE: u1,
        OC3M: u3,
        OC3CE: u1,
        CC4S: u2,
        OC4FE: u1,
        OC4PE: u1,
        OC4M: u3,
        OC4CE: u1,
        __reserved__723: u16,
    } = @ptrFromInt(1073742876);

    pub const CCMR2_Input: *volatile packed struct(u32) {
        CC3S: u2,
        IC3PSC: u2,
        IC3F: u4,
        CC4S: u2,
        IC4PSC: u2,
        IC4F: u4,
        __reserved__724: u16,
    } = @ptrFromInt(1073742876);

    pub const CCER: *volatile packed struct(u32) {
        CC1E: u1,
        CC1P: u1,
        __reserved__725: u1,
        CC1NP: u1,
        CC2E: u1,
        CC2P: u1,
        __reserved__726: u1,
        CC2NP: u1,
        CC3E: u1,
        CC3P: u1,
        __reserved__727: u1,
        CC3NP: u1,
        CC4E: u1,
        CC4P: u1,
        __reserved__728: u1,
        CC4NP: u1,
        __reserved__729: u16,
    } = @ptrFromInt(1073742880);

    pub const CNT: *volatile packed struct(u32) {
        CNT_L: u16,
        CNT_H: u16,
    } = @ptrFromInt(1073742884);

    pub const PSC: *volatile packed struct(u32) {
        PSC: u16,
        __reserved__730: u16,
    } = @ptrFromInt(1073742888);

    pub const ARR: *volatile packed struct(u32) {
        ARR_L: u16,
        ARR_H: u16,
    } = @ptrFromInt(1073742892);

    pub const CCR1: *volatile packed struct(u32) {
        CCR1_L: u16,
        CCR1_H: u16,
    } = @ptrFromInt(1073742900);

    pub const CCR2: *volatile packed struct(u32) {
        CCR2_L: u16,
        CCR2_H: u16,
    } = @ptrFromInt(1073742904);

    pub const CCR3: *volatile packed struct(u32) {
        CCR3_L: u16,
        CCR3_H: u16,
    } = @ptrFromInt(1073742908);

    pub const CCR4: *volatile packed struct(u32) {
        CCR4_L: u16,
        CCR4_H: u16,
    } = @ptrFromInt(1073742912);

    pub const DCR: *volatile packed struct(u32) {
        DBA: u5,
        __reserved__731: u3,
        DBL: u5,
        __reserved__732: u19,
    } = @ptrFromInt(1073742920);

    pub const DMAR: *volatile packed struct(u32) {
        DMAB: u16,
        __reserved__733: u16,
    } = @ptrFromInt(1073742924);
};

pub const TIM4 = struct {
    pub const CR1: *volatile packed struct(u32) {
        CEN: u1,
        UDIS: u1,
        URS: u1,
        OPM: u1,
        DIR: u1,
        CMS: u2,
        ARPE: u1,
        CKD: u2,
        __reserved__734: u22,
    } = @ptrFromInt(1073743872);

    pub const CR2: *volatile packed struct(u32) {
        __reserved__735: u3,
        CCDS: u1,
        MMS: u3,
        TI1S: u1,
        __reserved__736: u24,
    } = @ptrFromInt(1073743876);

    pub const SMCR: *volatile packed struct(u32) {
        SMS: u3,
        __reserved__737: u1,
        TS: u3,
        MSM: u1,
        ETF: u4,
        ETPS: u2,
        ECE: u1,
        ETP: u1,
        __reserved__738: u16,
    } = @ptrFromInt(1073743880);

    pub const DIER: *volatile packed struct(u32) {
        UIE: u1,
        CC1IE: u1,
        CC2IE: u1,
        CC3IE: u1,
        CC4IE: u1,
        __reserved__739: u1,
        TIE: u1,
        __reserved__740: u1,
        UDE: u1,
        CC1DE: u1,
        CC2DE: u1,
        CC3DE: u1,
        CC4DE: u1,
        __reserved__741: u1,
        TDE: u1,
        __reserved__742: u17,
    } = @ptrFromInt(1073743884);

    pub const SR: *volatile packed struct(u32) {
        UIF: u1,
        CC1IF: u1,
        CC2IF: u1,
        CC3IF: u1,
        CC4IF: u1,
        __reserved__743: u1,
        TIF: u1,
        __reserved__744: u2,
        CC1OF: u1,
        CC2OF: u1,
        CC3OF: u1,
        CC4OF: u1,
        __reserved__745: u19,
    } = @ptrFromInt(1073743888);

    pub const EGR: *volatile packed struct(u32) {
        UG: u1,
        CC1G: u1,
        CC2G: u1,
        CC3G: u1,
        CC4G: u1,
        __reserved__746: u1,
        TG: u1,
        __reserved__747: u25,
    } = @ptrFromInt(1073743892);

    pub const CCMR1_Output: *volatile packed struct(u32) {
        CC1S: u2,
        OC1FE: u1,
        OC1PE: u1,
        OC1M: u3,
        OC1CE: u1,
        CC2S: u2,
        OC2FE: u1,
        OC2PE: u1,
        OC2M: u3,
        OC2CE: u1,
        __reserved__748: u16,
    } = @ptrFromInt(1073743896);

    pub const CCMR1_Input: *volatile packed struct(u32) {
        CC1S: u2,
        ICPCS: u2,
        IC1F: u4,
        CC2S: u2,
        IC2PCS: u2,
        IC2F: u4,
        __reserved__749: u16,
    } = @ptrFromInt(1073743896);

    pub const CCMR2_Output: *volatile packed struct(u32) {
        CC3S: u2,
        OC3FE: u1,
        OC3PE: u1,
        OC3M: u3,
        OC3CE: u1,
        CC4S: u2,
        OC4FE: u1,
        OC4PE: u1,
        OC4M: u3,
        OC4CE: u1,
        __reserved__750: u16,
    } = @ptrFromInt(1073743900);

    pub const CCMR2_Input: *volatile packed struct(u32) {
        CC3S: u2,
        IC3PSC: u2,
        IC3F: u4,
        CC4S: u2,
        IC4PSC: u2,
        IC4F: u4,
        __reserved__751: u16,
    } = @ptrFromInt(1073743900);

    pub const CCER: *volatile packed struct(u32) {
        CC1E: u1,
        CC1P: u1,
        __reserved__752: u1,
        CC1NP: u1,
        CC2E: u1,
        CC2P: u1,
        __reserved__753: u1,
        CC2NP: u1,
        CC3E: u1,
        CC3P: u1,
        __reserved__754: u1,
        CC3NP: u1,
        CC4E: u1,
        CC4P: u1,
        __reserved__755: u1,
        CC4NP: u1,
        __reserved__756: u16,
    } = @ptrFromInt(1073743904);

    pub const CNT: *volatile packed struct(u32) {
        CNT_L: u16,
        CNT_H: u16,
    } = @ptrFromInt(1073743908);

    pub const PSC: *volatile packed struct(u32) {
        PSC: u16,
        __reserved__757: u16,
    } = @ptrFromInt(1073743912);

    pub const ARR: *volatile packed struct(u32) {
        ARR_L: u16,
        ARR_H: u16,
    } = @ptrFromInt(1073743916);

    pub const CCR1: *volatile packed struct(u32) {
        CCR1_L: u16,
        CCR1_H: u16,
    } = @ptrFromInt(1073743924);

    pub const CCR2: *volatile packed struct(u32) {
        CCR2_L: u16,
        CCR2_H: u16,
    } = @ptrFromInt(1073743928);

    pub const CCR3: *volatile packed struct(u32) {
        CCR3_L: u16,
        CCR3_H: u16,
    } = @ptrFromInt(1073743932);

    pub const CCR4: *volatile packed struct(u32) {
        CCR4_L: u16,
        CCR4_H: u16,
    } = @ptrFromInt(1073743936);

    pub const DCR: *volatile packed struct(u32) {
        DBA: u5,
        __reserved__758: u3,
        DBL: u5,
        __reserved__759: u19,
    } = @ptrFromInt(1073743944);

    pub const DMAR: *volatile packed struct(u32) {
        DMAB: u16,
        __reserved__760: u16,
    } = @ptrFromInt(1073743948);
};

pub const TIM5 = struct {
    pub const CR1: *volatile packed struct(u32) {
        CEN: u1,
        UDIS: u1,
        URS: u1,
        OPM: u1,
        DIR: u1,
        CMS: u2,
        ARPE: u1,
        CKD: u2,
        __reserved__761: u22,
    } = @ptrFromInt(1073744896);

    pub const CR2: *volatile packed struct(u32) {
        __reserved__762: u3,
        CCDS: u1,
        MMS: u3,
        TI1S: u1,
        __reserved__763: u24,
    } = @ptrFromInt(1073744900);

    pub const SMCR: *volatile packed struct(u32) {
        SMS: u3,
        __reserved__764: u1,
        TS: u3,
        MSM: u1,
        ETF: u4,
        ETPS: u2,
        ECE: u1,
        ETP: u1,
        __reserved__765: u16,
    } = @ptrFromInt(1073744904);

    pub const DIER: *volatile packed struct(u32) {
        UIE: u1,
        CC1IE: u1,
        CC2IE: u1,
        CC3IE: u1,
        CC4IE: u1,
        __reserved__766: u1,
        TIE: u1,
        __reserved__767: u1,
        UDE: u1,
        CC1DE: u1,
        CC2DE: u1,
        CC3DE: u1,
        CC4DE: u1,
        __reserved__768: u1,
        TDE: u1,
        __reserved__769: u17,
    } = @ptrFromInt(1073744908);

    pub const SR: *volatile packed struct(u32) {
        UIF: u1,
        CC1IF: u1,
        CC2IF: u1,
        CC3IF: u1,
        CC4IF: u1,
        __reserved__770: u1,
        TIF: u1,
        __reserved__771: u2,
        CC1OF: u1,
        CC2OF: u1,
        CC3OF: u1,
        CC4OF: u1,
        __reserved__772: u19,
    } = @ptrFromInt(1073744912);

    pub const EGR: *volatile packed struct(u32) {
        UG: u1,
        CC1G: u1,
        CC2G: u1,
        CC3G: u1,
        CC4G: u1,
        __reserved__773: u1,
        TG: u1,
        __reserved__774: u25,
    } = @ptrFromInt(1073744916);

    pub const CCMR1_Output: *volatile packed struct(u32) {
        CC1S: u2,
        OC1FE: u1,
        OC1PE: u1,
        OC1M: u3,
        OC1CE: u1,
        CC2S: u2,
        OC2FE: u1,
        OC2PE: u1,
        OC2M: u3,
        OC2CE: u1,
        __reserved__775: u16,
    } = @ptrFromInt(1073744920);

    pub const CCMR1_Input: *volatile packed struct(u32) {
        CC1S: u2,
        ICPCS: u2,
        IC1F: u4,
        CC2S: u2,
        IC2PCS: u2,
        IC2F: u4,
        __reserved__776: u16,
    } = @ptrFromInt(1073744920);

    pub const CCMR2_Output: *volatile packed struct(u32) {
        CC3S: u2,
        OC3FE: u1,
        OC3PE: u1,
        OC3M: u3,
        OC3CE: u1,
        CC4S: u2,
        OC4FE: u1,
        OC4PE: u1,
        OC4M: u3,
        OC4CE: u1,
        __reserved__777: u16,
    } = @ptrFromInt(1073744924);

    pub const CCMR2_Input: *volatile packed struct(u32) {
        CC3S: u2,
        IC3PSC: u2,
        IC3F: u4,
        CC4S: u2,
        IC4PSC: u2,
        IC4F: u4,
        __reserved__778: u16,
    } = @ptrFromInt(1073744924);

    pub const CCER: *volatile packed struct(u32) {
        CC1E: u1,
        CC1P: u1,
        __reserved__779: u1,
        CC1NP: u1,
        CC2E: u1,
        CC2P: u1,
        __reserved__780: u1,
        CC2NP: u1,
        CC3E: u1,
        CC3P: u1,
        __reserved__781: u1,
        CC3NP: u1,
        CC4E: u1,
        CC4P: u1,
        __reserved__782: u1,
        CC4NP: u1,
        __reserved__783: u16,
    } = @ptrFromInt(1073744928);

    pub const CNT: *volatile packed struct(u32) {
        CNT_L: u16,
        CNT_H: u16,
    } = @ptrFromInt(1073744932);

    pub const PSC: *volatile packed struct(u32) {
        PSC: u16,
        __reserved__784: u16,
    } = @ptrFromInt(1073744936);

    pub const ARR: *volatile packed struct(u32) {
        ARR_L: u16,
        ARR_H: u16,
    } = @ptrFromInt(1073744940);

    pub const CCR1: *volatile packed struct(u32) {
        CCR1_L: u16,
        CCR1_H: u16,
    } = @ptrFromInt(1073744948);

    pub const CCR2: *volatile packed struct(u32) {
        CCR2_L: u16,
        CCR2_H: u16,
    } = @ptrFromInt(1073744952);

    pub const CCR3: *volatile packed struct(u32) {
        CCR3_L: u16,
        CCR3_H: u16,
    } = @ptrFromInt(1073744956);

    pub const CCR4: *volatile packed struct(u32) {
        CCR4_L: u16,
        CCR4_H: u16,
    } = @ptrFromInt(1073744960);

    pub const DCR: *volatile packed struct(u32) {
        DBA: u5,
        __reserved__785: u3,
        DBL: u5,
        __reserved__786: u19,
    } = @ptrFromInt(1073744968);

    pub const DMAR: *volatile packed struct(u32) {
        DMAB: u16,
        __reserved__787: u16,
    } = @ptrFromInt(1073744972);

    pub const OR: *volatile packed struct(u32) {
        __reserved__788: u6,
        IT4_RMP: u2,
        __reserved__789: u24,
    } = @ptrFromInt(1073744976);
};

pub const TIM9 = struct {
    pub const CR1: *volatile packed struct(u32) {
        CEN: u1,
        UDIS: u1,
        URS: u1,
        OPM: u1,
        __reserved__790: u3,
        ARPE: u1,
        CKD: u2,
        __reserved__791: u22,
    } = @ptrFromInt(1073823744);

    pub const CR2: *volatile packed struct(u32) {
        __reserved__792: u4,
        MMS: u3,
        __reserved__793: u25,
    } = @ptrFromInt(1073823748);

    pub const SMCR: *volatile packed struct(u32) {
        SMS: u3,
        __reserved__794: u1,
        TS: u3,
        MSM: u1,
        __reserved__795: u24,
    } = @ptrFromInt(1073823752);

    pub const DIER: *volatile packed struct(u32) {
        UIE: u1,
        CC1IE: u1,
        CC2IE: u1,
        __reserved__796: u3,
        TIE: u1,
        __reserved__797: u25,
    } = @ptrFromInt(1073823756);

    pub const SR: *volatile packed struct(u32) {
        UIF: u1,
        CC1IF: u1,
        CC2IF: u1,
        __reserved__798: u3,
        TIF: u1,
        __reserved__799: u2,
        CC1OF: u1,
        CC2OF: u1,
        __reserved__800: u21,
    } = @ptrFromInt(1073823760);

    pub const EGR: *volatile packed struct(u32) {
        UG: u1,
        CC1G: u1,
        CC2G: u1,
        __reserved__801: u3,
        TG: u1,
        __reserved__802: u25,
    } = @ptrFromInt(1073823764);

    pub const CCMR1_Output: *volatile packed struct(u32) {
        CC1S: u2,
        OC1FE: u1,
        OC1PE: u1,
        OC1M: u3,
        __reserved__803: u1,
        CC2S: u2,
        OC2FE: u1,
        OC2PE: u1,
        OC2M: u3,
        __reserved__804: u17,
    } = @ptrFromInt(1073823768);

    pub const CCMR1_Input: *volatile packed struct(u32) {
        CC1S: u2,
        ICPCS: u2,
        IC1F: u3,
        __reserved__805: u1,
        CC2S: u2,
        IC2PCS: u2,
        IC2F: u3,
        __reserved__806: u17,
    } = @ptrFromInt(1073823768);

    pub const CCER: *volatile packed struct(u32) {
        CC1E: u1,
        CC1P: u1,
        __reserved__807: u1,
        CC1NP: u1,
        CC2E: u1,
        CC2P: u1,
        __reserved__808: u1,
        CC2NP: u1,
        __reserved__809: u24,
    } = @ptrFromInt(1073823776);

    pub const CNT: *volatile packed struct(u32) {
        CNT: u16,
        __reserved__810: u16,
    } = @ptrFromInt(1073823780);

    pub const PSC: *volatile packed struct(u32) {
        PSC: u16,
        __reserved__811: u16,
    } = @ptrFromInt(1073823784);

    pub const ARR: *volatile packed struct(u32) {
        ARR: u16,
        __reserved__812: u16,
    } = @ptrFromInt(1073823788);

    pub const CCR1: *volatile packed struct(u32) {
        CCR1: u16,
        __reserved__813: u16,
    } = @ptrFromInt(1073823796);

    pub const CCR2: *volatile packed struct(u32) {
        CCR2: u16,
        __reserved__814: u16,
    } = @ptrFromInt(1073823800);
};

pub const TIM12 = struct {
    pub const CR1: *volatile packed struct(u32) {
        CEN: u1,
        UDIS: u1,
        URS: u1,
        OPM: u1,
        __reserved__815: u3,
        ARPE: u1,
        CKD: u2,
        __reserved__816: u22,
    } = @ptrFromInt(1073747968);

    pub const CR2: *volatile packed struct(u32) {
        __reserved__817: u4,
        MMS: u3,
        __reserved__818: u25,
    } = @ptrFromInt(1073747972);

    pub const SMCR: *volatile packed struct(u32) {
        SMS: u3,
        __reserved__819: u1,
        TS: u3,
        MSM: u1,
        __reserved__820: u24,
    } = @ptrFromInt(1073747976);

    pub const DIER: *volatile packed struct(u32) {
        UIE: u1,
        CC1IE: u1,
        CC2IE: u1,
        __reserved__821: u3,
        TIE: u1,
        __reserved__822: u25,
    } = @ptrFromInt(1073747980);

    pub const SR: *volatile packed struct(u32) {
        UIF: u1,
        CC1IF: u1,
        CC2IF: u1,
        __reserved__823: u3,
        TIF: u1,
        __reserved__824: u2,
        CC1OF: u1,
        CC2OF: u1,
        __reserved__825: u21,
    } = @ptrFromInt(1073747984);

    pub const EGR: *volatile packed struct(u32) {
        UG: u1,
        CC1G: u1,
        CC2G: u1,
        __reserved__826: u3,
        TG: u1,
        __reserved__827: u25,
    } = @ptrFromInt(1073747988);

    pub const CCMR1_Output: *volatile packed struct(u32) {
        CC1S: u2,
        OC1FE: u1,
        OC1PE: u1,
        OC1M: u3,
        __reserved__828: u1,
        CC2S: u2,
        OC2FE: u1,
        OC2PE: u1,
        OC2M: u3,
        __reserved__829: u17,
    } = @ptrFromInt(1073747992);

    pub const CCMR1_Input: *volatile packed struct(u32) {
        CC1S: u2,
        ICPCS: u2,
        IC1F: u3,
        __reserved__830: u1,
        CC2S: u2,
        IC2PCS: u2,
        IC2F: u3,
        __reserved__831: u17,
    } = @ptrFromInt(1073747992);

    pub const CCER: *volatile packed struct(u32) {
        CC1E: u1,
        CC1P: u1,
        __reserved__832: u1,
        CC1NP: u1,
        CC2E: u1,
        CC2P: u1,
        __reserved__833: u1,
        CC2NP: u1,
        __reserved__834: u24,
    } = @ptrFromInt(1073748000);

    pub const CNT: *volatile packed struct(u32) {
        CNT: u16,
        __reserved__835: u16,
    } = @ptrFromInt(1073748004);

    pub const PSC: *volatile packed struct(u32) {
        PSC: u16,
        __reserved__836: u16,
    } = @ptrFromInt(1073748008);

    pub const ARR: *volatile packed struct(u32) {
        ARR: u16,
        __reserved__837: u16,
    } = @ptrFromInt(1073748012);

    pub const CCR1: *volatile packed struct(u32) {
        CCR1: u16,
        __reserved__838: u16,
    } = @ptrFromInt(1073748020);

    pub const CCR2: *volatile packed struct(u32) {
        CCR2: u16,
        __reserved__839: u16,
    } = @ptrFromInt(1073748024);
};

pub const TIM10 = struct {
    pub const CR1: *volatile packed struct(u32) {
        CEN: u1,
        UDIS: u1,
        URS: u1,
        __reserved__840: u4,
        ARPE: u1,
        CKD: u2,
        __reserved__841: u22,
    } = @ptrFromInt(1073824768);

    pub const DIER: *volatile packed struct(u32) {
        UIE: u1,
        CC1IE: u1,
        __reserved__842: u30,
    } = @ptrFromInt(1073824780);

    pub const SR: *volatile packed struct(u32) {
        UIF: u1,
        CC1IF: u1,
        __reserved__843: u7,
        CC1OF: u1,
        __reserved__844: u22,
    } = @ptrFromInt(1073824784);

    pub const EGR: *volatile packed struct(u32) {
        UG: u1,
        CC1G: u1,
        __reserved__845: u30,
    } = @ptrFromInt(1073824788);

    pub const CCMR1_Output: *volatile packed struct(u32) {
        CC1S: u2,
        OC1FE: u1,
        OC1PE: u1,
        OC1M: u3,
        __reserved__846: u25,
    } = @ptrFromInt(1073824792);

    pub const CCMR1_Input: *volatile packed struct(u32) {
        CC1S: u2,
        ICPCS: u2,
        IC1F: u4,
        __reserved__847: u24,
    } = @ptrFromInt(1073824792);

    pub const CCER: *volatile packed struct(u32) {
        CC1E: u1,
        CC1P: u1,
        __reserved__848: u1,
        CC1NP: u1,
        __reserved__849: u28,
    } = @ptrFromInt(1073824800);

    pub const CNT: *volatile packed struct(u32) {
        CNT: u16,
        __reserved__850: u16,
    } = @ptrFromInt(1073824804);

    pub const PSC: *volatile packed struct(u32) {
        PSC: u16,
        __reserved__851: u16,
    } = @ptrFromInt(1073824808);

    pub const ARR: *volatile packed struct(u32) {
        ARR: u16,
        __reserved__852: u16,
    } = @ptrFromInt(1073824812);

    pub const CCR1: *volatile packed struct(u32) {
        CCR1: u16,
        __reserved__853: u16,
    } = @ptrFromInt(1073824820);
};

pub const TIM13 = struct {
    pub const CR1: *volatile packed struct(u32) {
        CEN: u1,
        UDIS: u1,
        URS: u1,
        __reserved__854: u4,
        ARPE: u1,
        CKD: u2,
        __reserved__855: u22,
    } = @ptrFromInt(1073748992);

    pub const DIER: *volatile packed struct(u32) {
        UIE: u1,
        CC1IE: u1,
        __reserved__856: u30,
    } = @ptrFromInt(1073749004);

    pub const SR: *volatile packed struct(u32) {
        UIF: u1,
        CC1IF: u1,
        __reserved__857: u7,
        CC1OF: u1,
        __reserved__858: u22,
    } = @ptrFromInt(1073749008);

    pub const EGR: *volatile packed struct(u32) {
        UG: u1,
        CC1G: u1,
        __reserved__859: u30,
    } = @ptrFromInt(1073749012);

    pub const CCMR1_Output: *volatile packed struct(u32) {
        CC1S: u2,
        OC1FE: u1,
        OC1PE: u1,
        OC1M: u3,
        __reserved__860: u25,
    } = @ptrFromInt(1073749016);

    pub const CCMR1_Input: *volatile packed struct(u32) {
        CC1S: u2,
        ICPCS: u2,
        IC1F: u4,
        __reserved__861: u24,
    } = @ptrFromInt(1073749016);

    pub const CCER: *volatile packed struct(u32) {
        CC1E: u1,
        CC1P: u1,
        __reserved__862: u1,
        CC1NP: u1,
        __reserved__863: u28,
    } = @ptrFromInt(1073749024);

    pub const CNT: *volatile packed struct(u32) {
        CNT: u16,
        __reserved__864: u16,
    } = @ptrFromInt(1073749028);

    pub const PSC: *volatile packed struct(u32) {
        PSC: u16,
        __reserved__865: u16,
    } = @ptrFromInt(1073749032);

    pub const ARR: *volatile packed struct(u32) {
        ARR: u16,
        __reserved__866: u16,
    } = @ptrFromInt(1073749036);

    pub const CCR1: *volatile packed struct(u32) {
        CCR1: u16,
        __reserved__867: u16,
    } = @ptrFromInt(1073749044);
};

pub const TIM14 = struct {
    pub const CR1: *volatile packed struct(u32) {
        CEN: u1,
        UDIS: u1,
        URS: u1,
        __reserved__868: u4,
        ARPE: u1,
        CKD: u2,
        __reserved__869: u22,
    } = @ptrFromInt(1073750016);

    pub const DIER: *volatile packed struct(u32) {
        UIE: u1,
        CC1IE: u1,
        __reserved__870: u30,
    } = @ptrFromInt(1073750028);

    pub const SR: *volatile packed struct(u32) {
        UIF: u1,
        CC1IF: u1,
        __reserved__871: u7,
        CC1OF: u1,
        __reserved__872: u22,
    } = @ptrFromInt(1073750032);

    pub const EGR: *volatile packed struct(u32) {
        UG: u1,
        CC1G: u1,
        __reserved__873: u30,
    } = @ptrFromInt(1073750036);

    pub const CCMR1_Output: *volatile packed struct(u32) {
        CC1S: u2,
        OC1FE: u1,
        OC1PE: u1,
        OC1M: u3,
        __reserved__874: u25,
    } = @ptrFromInt(1073750040);

    pub const CCMR1_Input: *volatile packed struct(u32) {
        CC1S: u2,
        ICPCS: u2,
        IC1F: u4,
        __reserved__875: u24,
    } = @ptrFromInt(1073750040);

    pub const CCER: *volatile packed struct(u32) {
        CC1E: u1,
        CC1P: u1,
        __reserved__876: u1,
        CC1NP: u1,
        __reserved__877: u28,
    } = @ptrFromInt(1073750048);

    pub const CNT: *volatile packed struct(u32) {
        CNT: u16,
        __reserved__878: u16,
    } = @ptrFromInt(1073750052);

    pub const PSC: *volatile packed struct(u32) {
        PSC: u16,
        __reserved__879: u16,
    } = @ptrFromInt(1073750056);

    pub const ARR: *volatile packed struct(u32) {
        ARR: u16,
        __reserved__880: u16,
    } = @ptrFromInt(1073750060);

    pub const CCR1: *volatile packed struct(u32) {
        CCR1: u16,
        __reserved__881: u16,
    } = @ptrFromInt(1073750068);
};

pub const TIM11 = struct {
    pub const CR1: *volatile packed struct(u32) {
        CEN: u1,
        UDIS: u1,
        URS: u1,
        __reserved__882: u4,
        ARPE: u1,
        CKD: u2,
        __reserved__883: u22,
    } = @ptrFromInt(1073825792);

    pub const DIER: *volatile packed struct(u32) {
        UIE: u1,
        CC1IE: u1,
        __reserved__884: u30,
    } = @ptrFromInt(1073825804);

    pub const SR: *volatile packed struct(u32) {
        UIF: u1,
        CC1IF: u1,
        __reserved__885: u7,
        CC1OF: u1,
        __reserved__886: u22,
    } = @ptrFromInt(1073825808);

    pub const EGR: *volatile packed struct(u32) {
        UG: u1,
        CC1G: u1,
        __reserved__887: u30,
    } = @ptrFromInt(1073825812);

    pub const CCMR1_Output: *volatile packed struct(u32) {
        CC1S: u2,
        OC1FE: u1,
        OC1PE: u1,
        OC1M: u3,
        __reserved__888: u25,
    } = @ptrFromInt(1073825816);

    pub const CCMR1_Input: *volatile packed struct(u32) {
        CC1S: u2,
        ICPCS: u2,
        IC1F: u4,
        __reserved__889: u24,
    } = @ptrFromInt(1073825816);

    pub const CCER: *volatile packed struct(u32) {
        CC1E: u1,
        CC1P: u1,
        __reserved__890: u1,
        CC1NP: u1,
        __reserved__891: u28,
    } = @ptrFromInt(1073825824);

    pub const CNT: *volatile packed struct(u32) {
        CNT: u16,
        __reserved__892: u16,
    } = @ptrFromInt(1073825828);

    pub const PSC: *volatile packed struct(u32) {
        PSC: u16,
        __reserved__893: u16,
    } = @ptrFromInt(1073825832);

    pub const ARR: *volatile packed struct(u32) {
        ARR: u16,
        __reserved__894: u16,
    } = @ptrFromInt(1073825836);

    pub const CCR1: *volatile packed struct(u32) {
        CCR1: u16,
        __reserved__895: u16,
    } = @ptrFromInt(1073825844);

    pub const OR: *volatile packed struct(u32) {
        RMP: u2,
        __reserved__896: u30,
    } = @ptrFromInt(1073825872);
};

pub const TIM6 = struct {
    pub const CR1: *volatile packed struct(u32) {
        CEN: u1,
        UDIS: u1,
        URS: u1,
        OPM: u1,
        __reserved__897: u3,
        ARPE: u1,
        __reserved__898: u24,
    } = @ptrFromInt(1073745920);

    pub const CR2: *volatile packed struct(u32) {
        __reserved__899: u4,
        MMS: u3,
        __reserved__900: u25,
    } = @ptrFromInt(1073745924);

    pub const DIER: *volatile packed struct(u32) {
        UIE: u1,
        __reserved__901: u7,
        UDE: u1,
        __reserved__902: u23,
    } = @ptrFromInt(1073745932);

    pub const SR: *volatile packed struct(u32) {
        UIF: u1,
        __reserved__903: u31,
    } = @ptrFromInt(1073745936);

    pub const EGR: *volatile packed struct(u32) {
        UG: u1,
        __reserved__904: u31,
    } = @ptrFromInt(1073745940);

    pub const CNT: *volatile packed struct(u32) {
        CNT: u16,
        __reserved__905: u16,
    } = @ptrFromInt(1073745956);

    pub const PSC: *volatile packed struct(u32) {
        PSC: u16,
        __reserved__906: u16,
    } = @ptrFromInt(1073745960);

    pub const ARR: *volatile packed struct(u32) {
        ARR: u16,
        __reserved__907: u16,
    } = @ptrFromInt(1073745964);
};

pub const TIM7 = struct {
    pub const CR1: *volatile packed struct(u32) {
        CEN: u1,
        UDIS: u1,
        URS: u1,
        OPM: u1,
        __reserved__908: u3,
        ARPE: u1,
        __reserved__909: u24,
    } = @ptrFromInt(1073746944);

    pub const CR2: *volatile packed struct(u32) {
        __reserved__910: u4,
        MMS: u3,
        __reserved__911: u25,
    } = @ptrFromInt(1073746948);

    pub const DIER: *volatile packed struct(u32) {
        UIE: u1,
        __reserved__912: u7,
        UDE: u1,
        __reserved__913: u23,
    } = @ptrFromInt(1073746956);

    pub const SR: *volatile packed struct(u32) {
        UIF: u1,
        __reserved__914: u31,
    } = @ptrFromInt(1073746960);

    pub const EGR: *volatile packed struct(u32) {
        UG: u1,
        __reserved__915: u31,
    } = @ptrFromInt(1073746964);

    pub const CNT: *volatile packed struct(u32) {
        CNT: u16,
        __reserved__916: u16,
    } = @ptrFromInt(1073746980);

    pub const PSC: *volatile packed struct(u32) {
        PSC: u16,
        __reserved__917: u16,
    } = @ptrFromInt(1073746984);

    pub const ARR: *volatile packed struct(u32) {
        ARR: u16,
        __reserved__918: u16,
    } = @ptrFromInt(1073746988);
};

pub const Ethernet_MAC = struct {
    pub const MACCR: *volatile packed struct(u32) {
        __reserved__919: u2,
        RE: u1,
        TE: u1,
        DC: u1,
        BL: u2,
        APCS: u1,
        __reserved__920: u1,
        RD: u1,
        IPCO: u1,
        DM: u1,
        LM: u1,
        ROD: u1,
        FES: u1,
        __reserved__921: u1,
        CSD: u1,
        IFG: u3,
        __reserved__922: u2,
        JD: u1,
        WD: u1,
        __reserved__923: u1,
        CSTF: u1,
        __reserved__924: u6,
    } = @ptrFromInt(1073905664);

    pub const MACFFR: *volatile packed struct(u32) {
        PM: u1,
        HU: u1,
        HM: u1,
        DAIF: u1,
        RAM: u1,
        BFD: u1,
        PCF: u1,
        SAIF: u1,
        SAF: u1,
        HPF: u1,
        __reserved__925: u21,
        RA: u1,
    } = @ptrFromInt(1073905668);

    pub const MACHTHR: *volatile packed struct(u32) {
        HTH: u32,
    } = @ptrFromInt(1073905672);

    pub const MACHTLR: *volatile packed struct(u32) {
        HTL: u32,
    } = @ptrFromInt(1073905676);

    pub const MACMIIAR: *volatile packed struct(u32) {
        MB: u1,
        MW: u1,
        CR: u3,
        __reserved__926: u1,
        MR: u5,
        PA: u5,
        __reserved__927: u16,
    } = @ptrFromInt(1073905680);

    pub const MACMIIDR: *volatile packed struct(u32) {
        TD: u16,
        __reserved__928: u16,
    } = @ptrFromInt(1073905684);

    pub const MACFCR: *volatile packed struct(u32) {
        FCB: u1,
        TFCE: u1,
        RFCE: u1,
        UPFD: u1,
        PLT: u2,
        __reserved__929: u1,
        ZQPD: u1,
        __reserved__930: u8,
        PT: u16,
    } = @ptrFromInt(1073905688);

    pub const MACVLANTR: *volatile packed struct(u32) {
        VLANTI: u16,
        VLANTC: u1,
        __reserved__931: u15,
    } = @ptrFromInt(1073905692);

    pub const MACPMTCSR: *volatile packed struct(u32) {
        PD: u1,
        MPE: u1,
        WFE: u1,
        __reserved__932: u2,
        MPR: u1,
        WFR: u1,
        __reserved__933: u2,
        GU: u1,
        __reserved__934: u21,
        WFFRPR: u1,
    } = @ptrFromInt(1073905708);

    pub const MACDBGR: *volatile packed struct(u32) {
        CR: u1,
        CSR: u1,
        ROR: u1,
        MCF: u1,
        MCP: u1,
        MCFHP: u1,
        __reserved__935: u26,
    } = @ptrFromInt(1073905716);

    pub const MACSR: *volatile packed struct(u32) {
        __reserved__936: u3,
        PMTS: u1,
        MMCS: u1,
        MMCRS: u1,
        MMCTS: u1,
        __reserved__937: u2,
        TSTS: u1,
        __reserved__938: u22,
    } = @ptrFromInt(1073905720);

    pub const MACIMR: *volatile packed struct(u32) {
        __reserved__939: u3,
        PMTIM: u1,
        __reserved__940: u5,
        TSTIM: u1,
        __reserved__941: u22,
    } = @ptrFromInt(1073905724);

    pub const MACA0HR: *volatile packed struct(u32) {
        MACA0H: u16,
        __reserved__942: u15,
        MO: u1,
    } = @ptrFromInt(1073905728);

    pub const MACA0LR: *volatile packed struct(u32) {
        MACA0L: u32,
    } = @ptrFromInt(1073905732);

    pub const MACA1HR: *volatile packed struct(u32) {
        MACA1H: u16,
        __reserved__943: u8,
        MBC: u6,
        SA: u1,
        AE: u1,
    } = @ptrFromInt(1073905736);

    pub const MACA1LR: *volatile packed struct(u32) {
        MACA1LR: u32,
    } = @ptrFromInt(1073905740);

    pub const MACA2HR: *volatile packed struct(u32) {
        MAC2AH: u16,
        __reserved__944: u8,
        MBC: u6,
        SA: u1,
        AE: u1,
    } = @ptrFromInt(1073905744);

    pub const MACA2LR: *volatile packed struct(u32) {
        MACA2L: u31,
        __reserved__945: u1,
    } = @ptrFromInt(1073905748);

    pub const MACA3HR: *volatile packed struct(u32) {
        MACA3H: u16,
        __reserved__946: u8,
        MBC: u6,
        SA: u1,
        AE: u1,
    } = @ptrFromInt(1073905752);

    pub const MACA3LR: *volatile packed struct(u32) {
        MBCA3L: u32,
    } = @ptrFromInt(1073905756);
};

pub const Ethernet_MMC = struct {
    pub const MMCCR: *volatile packed struct(u32) {
        CR: u1,
        CSR: u1,
        ROR: u1,
        MCF: u1,
        MCP: u1,
        MCFHP: u1,
        __reserved__947: u26,
    } = @ptrFromInt(1073905920);

    pub const MMCRIR: *volatile packed struct(u32) {
        __reserved__948: u5,
        RFCES: u1,
        RFAES: u1,
        __reserved__949: u10,
        RGUFS: u1,
        __reserved__950: u14,
    } = @ptrFromInt(1073905924);

    pub const MMCTIR: *volatile packed struct(u32) {
        __reserved__951: u14,
        TGFSCS: u1,
        TGFMSCS: u1,
        __reserved__952: u5,
        TGFS: u1,
        __reserved__953: u10,
    } = @ptrFromInt(1073905928);

    pub const MMCRIMR: *volatile packed struct(u32) {
        __reserved__954: u5,
        RFCEM: u1,
        RFAEM: u1,
        __reserved__955: u10,
        RGUFM: u1,
        __reserved__956: u14,
    } = @ptrFromInt(1073905932);

    pub const MMCTIMR: *volatile packed struct(u32) {
        __reserved__957: u14,
        TGFSCM: u1,
        TGFMSCM: u1,
        TGFM: u1,
        __reserved__958: u15,
    } = @ptrFromInt(1073905936);

    pub const MMCTGFSCCR: *volatile packed struct(u32) {
        TGFSCC: u32,
    } = @ptrFromInt(1073905996);

    pub const MMCTGFMSCCR: *volatile packed struct(u32) {
        TGFMSCC: u32,
    } = @ptrFromInt(1073906000);

    pub const MMCTGFCR: *volatile packed struct(u32) {
        TGFC: u32,
    } = @ptrFromInt(1073906024);

    pub const MMCRFCECR: *volatile packed struct(u32) {
        RFCFC: u32,
    } = @ptrFromInt(1073906068);

    pub const MMCRFAECR: *volatile packed struct(u32) {
        RFAEC: u32,
    } = @ptrFromInt(1073906072);

    pub const MMCRGUFCR: *volatile packed struct(u32) {
        RGUFC: u32,
    } = @ptrFromInt(1073906116);
};

pub const Ethernet_PTP = struct {
    pub const PTPTSCR: *volatile packed struct(u32) {
        TSE: u1,
        TSFCU: u1,
        TSSTI: u1,
        TSSTU: u1,
        TSITE: u1,
        TTSARU: u1,
        __reserved__959: u2,
        TSSARFE: u1,
        TSSSR: u1,
        TSPTPPSV2E: u1,
        TSSPTPOEFE: u1,
        TSSIPV6FE: u1,
        TSSIPV4FE: u1,
        TSSEME: u1,
        TSSMRME: u1,
        TSCNT: u2,
        TSPFFMAE: u1,
        __reserved__960: u13,
    } = @ptrFromInt(1073907456);

    pub const PTPSSIR: *volatile packed struct(u32) {
        STSSI: u8,
        __reserved__961: u24,
    } = @ptrFromInt(1073907460);

    pub const PTPTSHR: *volatile packed struct(u32) {
        STS: u32,
    } = @ptrFromInt(1073907464);

    pub const PTPTSLR: *volatile packed struct(u32) {
        STSS: u31,
        STPNS: u1,
    } = @ptrFromInt(1073907468);

    pub const PTPTSHUR: *volatile packed struct(u32) {
        TSUS: u32,
    } = @ptrFromInt(1073907472);

    pub const PTPTSLUR: *volatile packed struct(u32) {
        TSUSS: u31,
        TSUPNS: u1,
    } = @ptrFromInt(1073907476);

    pub const PTPTSAR: *volatile packed struct(u32) {
        TSA: u32,
    } = @ptrFromInt(1073907480);

    pub const PTPTTHR: *volatile packed struct(u32) {
        TTSH: u32,
    } = @ptrFromInt(1073907484);

    pub const PTPTTLR: *volatile packed struct(u32) {
        TTSL: u32,
    } = @ptrFromInt(1073907488);

    pub const PTPTSSR: *volatile packed struct(u32) {
        TSSO: u1,
        TSTTR: u1,
        __reserved__962: u30,
    } = @ptrFromInt(1073907496);

    pub const PTPPPSCR: *volatile packed struct(u32) {
        TSSO: u1,
        TSTTR: u1,
        __reserved__963: u30,
    } = @ptrFromInt(1073907500);
};

pub const Ethernet_DMA = struct {
    pub const DMABMR: *volatile packed struct(u32) {
        SR: u1,
        DA: u1,
        DSL: u5,
        EDFE: u1,
        PBL: u6,
        RTPR: u2,
        FB: u1,
        RDP: u6,
        USP: u1,
        FPM: u1,
        AAB: u1,
        MB: u1,
        __reserved__964: u5,
    } = @ptrFromInt(1073909760);

    pub const DMATPDR: *volatile packed struct(u32) {
        TPD: u32,
    } = @ptrFromInt(1073909764);

    pub const DMARPDR: *volatile packed struct(u32) {
        RPD: u32,
    } = @ptrFromInt(1073909768);

    pub const DMARDLAR: *volatile packed struct(u32) {
        SRL: u32,
    } = @ptrFromInt(1073909772);

    pub const DMATDLAR: *volatile packed struct(u32) {
        STL: u32,
    } = @ptrFromInt(1073909776);

    pub const DMASR: *volatile packed struct(u32) {
        TS: u1,
        TPSS: u1,
        TBUS: u1,
        TJTS: u1,
        ROS: u1,
        TUS: u1,
        RS: u1,
        RBUS: u1,
        RPSS: u1,
        PWTS: u1,
        ETS: u1,
        __reserved__965: u2,
        FBES: u1,
        ERS: u1,
        AIS: u1,
        NIS: u1,
        RPS: u3,
        TPS: u3,
        EBS: u3,
        __reserved__966: u1,
        MMCS: u1,
        PMTS: u1,
        TSTS: u1,
        __reserved__967: u2,
    } = @ptrFromInt(1073909780);

    pub const DMAOMR: *volatile packed struct(u32) {
        __reserved__968: u1,
        SR: u1,
        OSF: u1,
        RTC: u2,
        __reserved__969: u1,
        FUGF: u1,
        FEF: u1,
        __reserved__970: u5,
        ST: u1,
        TTC: u3,
        __reserved__971: u3,
        FTF: u1,
        TSF: u1,
        __reserved__972: u2,
        DFRF: u1,
        RSF: u1,
        DTCEFD: u1,
        __reserved__973: u5,
    } = @ptrFromInt(1073909784);

    pub const DMAIER: *volatile packed struct(u32) {
        TIE: u1,
        TPSIE: u1,
        TBUIE: u1,
        TJTIE: u1,
        ROIE: u1,
        TUIE: u1,
        RIE: u1,
        RBUIE: u1,
        RPSIE: u1,
        RWTIE: u1,
        ETIE: u1,
        __reserved__974: u2,
        FBEIE: u1,
        ERIE: u1,
        AISE: u1,
        NISE: u1,
        __reserved__975: u15,
    } = @ptrFromInt(1073909788);

    pub const DMAMFBOCR: *volatile packed struct(u32) {
        MFC: u16,
        OMFC: u1,
        MFA: u11,
        OFOC: u1,
        __reserved__976: u3,
    } = @ptrFromInt(1073909792);

    pub const DMARSWTR: *volatile packed struct(u32) {
        RSWTC: u8,
        __reserved__977: u24,
    } = @ptrFromInt(1073909796);

    pub const DMACHTDR: *volatile packed struct(u32) {
        HTDAP: u32,
    } = @ptrFromInt(1073909832);

    pub const DMACHRDR: *volatile packed struct(u32) {
        HRDAP: u32,
    } = @ptrFromInt(1073909836);

    pub const DMACHTBAR: *volatile packed struct(u32) {
        HTBAP: u32,
    } = @ptrFromInt(1073909840);

    pub const DMACHRBAR: *volatile packed struct(u32) {
        HRBAP: u32,
    } = @ptrFromInt(1073909844);
};

pub const CRC = struct {
    pub const DR: *volatile packed struct(u32) {
        DR: u32,
    } = @ptrFromInt(1073885184);

    pub const IDR: *volatile packed struct(u32) {
        IDR: u8,
        __reserved__978: u24,
    } = @ptrFromInt(1073885188);

    pub const CR: *volatile packed struct(u32) {
        CR: u1,
        __reserved__979: u31,
    } = @ptrFromInt(1073885192);
};

pub const OTG_FS_GLOBAL = struct {
    pub const FS_GOTGCTL: *volatile packed struct(u32) {
        SRQSCS: u1,
        SRQ: u1,
        __reserved__980: u6,
        HNGSCS: u1,
        HNPRQ: u1,
        HSHNPEN: u1,
        DHNPEN: u1,
        __reserved__981: u4,
        CIDSTS: u1,
        DBCT: u1,
        ASVLD: u1,
        BSVLD: u1,
        __reserved__982: u12,
    } = @ptrFromInt(1342177280);

    pub const FS_GOTGINT: *volatile packed struct(u32) {
        __reserved__983: u2,
        SEDET: u1,
        __reserved__984: u5,
        SRSSCHG: u1,
        HNSSCHG: u1,
        __reserved__985: u7,
        HNGDET: u1,
        ADTOCHG: u1,
        DBCDNE: u1,
        __reserved__986: u12,
    } = @ptrFromInt(1342177284);

    pub const FS_GAHBCFG: *volatile packed struct(u32) {
        GINT: u1,
        __reserved__987: u6,
        TXFELVL: u1,
        PTXFELVL: u1,
        __reserved__988: u23,
    } = @ptrFromInt(1342177288);

    pub const FS_GUSBCFG: *volatile packed struct(u32) {
        TOCAL: u3,
        __reserved__989: u3,
        PHYSEL: u1,
        __reserved__990: u1,
        SRPCAP: u1,
        HNPCAP: u1,
        TRDT: u4,
        __reserved__991: u15,
        FHMOD: u1,
        FDMOD: u1,
        CTXPKT: u1,
    } = @ptrFromInt(1342177292);

    pub const FS_GRSTCTL: *volatile packed struct(u32) {
        CSRST: u1,
        HSRST: u1,
        FCRST: u1,
        __reserved__992: u1,
        RXFFLSH: u1,
        TXFFLSH: u1,
        TXFNUM: u5,
        __reserved__993: u20,
        AHBIDL: u1,
    } = @ptrFromInt(1342177296);

    pub const FS_GINTSTS: *volatile packed struct(u32) {
        CMOD: u1,
        MMIS: u1,
        OTGINT: u1,
        SOF: u1,
        RXFLVL: u1,
        NPTXFE: u1,
        GINAKEFF: u1,
        GOUTNAKEFF: u1,
        __reserved__994: u2,
        ESUSP: u1,
        USBSUSP: u1,
        USBRST: u1,
        ENUMDNE: u1,
        ISOODRP: u1,
        EOPF: u1,
        __reserved__995: u2,
        IEPINT: u1,
        OEPINT: u1,
        IISOIXFR: u1,
        IPXFR_INCOMPISOOUT: u1,
        __reserved__996: u2,
        HPRTINT: u1,
        HCINT: u1,
        PTXFE: u1,
        __reserved__997: u1,
        CIDSCHG: u1,
        DISCINT: u1,
        SRQINT: u1,
        WKUPINT: u1,
    } = @ptrFromInt(1342177300);

    pub const FS_GINTMSK: *volatile packed struct(u32) {
        __reserved__998: u1,
        MMISM: u1,
        OTGINT: u1,
        SOFM: u1,
        RXFLVLM: u1,
        NPTXFEM: u1,
        GINAKEFFM: u1,
        GONAKEFFM: u1,
        __reserved__999: u2,
        ESUSPM: u1,
        USBSUSPM: u1,
        USBRST: u1,
        ENUMDNEM: u1,
        ISOODRPM: u1,
        EOPFM: u1,
        __reserved__1000: u1,
        EPMISM: u1,
        IEPINT: u1,
        OEPINT: u1,
        IISOIXFRM: u1,
        IPXFRM_IISOOXFRM: u1,
        __reserved__1001: u2,
        PRTIM: u1,
        HCIM: u1,
        PTXFEM: u1,
        __reserved__1002: u1,
        CIDSCHGM: u1,
        DISCINT: u1,
        SRQIM: u1,
        WUIM: u1,
    } = @ptrFromInt(1342177304);

    pub const FS_GRXSTSR_Device: *volatile packed struct(u32) {
        EPNUM: u4,
        BCNT: u11,
        DPID: u2,
        PKTSTS: u4,
        FRMNUM: u4,
        __reserved__1003: u7,
    } = @ptrFromInt(1342177308);

    pub const FS_GRXSTSR_Host: *volatile packed struct(u32) {
        EPNUM: u4,
        BCNT: u11,
        DPID: u2,
        PKTSTS: u4,
        FRMNUM: u4,
        __reserved__1004: u7,
    } = @ptrFromInt(1342177308);

    pub const FS_GRXFSIZ: *volatile packed struct(u32) {
        RXFD: u16,
        __reserved__1005: u16,
    } = @ptrFromInt(1342177316);

    pub const FS_GNPTXFSIZ_Device: *volatile packed struct(u32) {
        TX0FSA: u16,
        TX0FD: u16,
    } = @ptrFromInt(1342177320);

    pub const FS_GNPTXFSIZ_Host: *volatile packed struct(u32) {
        NPTXFSA: u16,
        NPTXFD: u16,
    } = @ptrFromInt(1342177320);

    pub const FS_GNPTXSTS: *volatile packed struct(u32) {
        NPTXFSAV: u16,
        NPTQXSAV: u8,
        NPTXQTOP: u7,
        __reserved__1006: u1,
    } = @ptrFromInt(1342177324);

    pub const FS_GCCFG: *volatile packed struct(u32) {
        __reserved__1007: u16,
        PWRDWN: u1,
        __reserved__1008: u1,
        VBUSASEN: u1,
        VBUSBSEN: u1,
        SOFOUTEN: u1,
        __reserved__1009: u11,
    } = @ptrFromInt(1342177336);

    pub const FS_CID: *volatile packed struct(u32) {
        PRODUCT_ID: u32,
    } = @ptrFromInt(1342177340);

    pub const FS_HPTXFSIZ: *volatile packed struct(u32) {
        PTXSA: u16,
        PTXFSIZ: u16,
    } = @ptrFromInt(1342177536);

    pub const FS_DIEPTXF1: *volatile packed struct(u32) {
        INEPTXSA: u16,
        INEPTXFD: u16,
    } = @ptrFromInt(1342177540);

    pub const FS_DIEPTXF2: *volatile packed struct(u32) {
        INEPTXSA: u16,
        INEPTXFD: u16,
    } = @ptrFromInt(1342177544);

    pub const FS_DIEPTXF3: *volatile packed struct(u32) {
        INEPTXSA: u16,
        INEPTXFD: u16,
    } = @ptrFromInt(1342177548);
};

pub const OTG_FS_HOST = struct {
    pub const FS_HCFG: *volatile packed struct(u32) {
        FSLSPCS: u2,
        FSLSS: u1,
        __reserved__1010: u29,
    } = @ptrFromInt(1342178304);

    pub const HFIR: *volatile packed struct(u32) {
        FRIVL: u16,
        __reserved__1011: u16,
    } = @ptrFromInt(1342178308);

    pub const FS_HFNUM: *volatile packed struct(u32) {
        FRNUM: u16,
        FTREM: u16,
    } = @ptrFromInt(1342178312);

    pub const FS_HPTXSTS: *volatile packed struct(u32) {
        PTXFSAVL: u16,
        PTXQSAV: u8,
        PTXQTOP: u8,
    } = @ptrFromInt(1342178320);

    pub const HAINT: *volatile packed struct(u32) {
        HAINT: u16,
        __reserved__1012: u16,
    } = @ptrFromInt(1342178324);

    pub const HAINTMSK: *volatile packed struct(u32) {
        HAINTM: u16,
        __reserved__1013: u16,
    } = @ptrFromInt(1342178328);

    pub const FS_HPRT: *volatile packed struct(u32) {
        PCSTS: u1,
        PCDET: u1,
        PENA: u1,
        PENCHNG: u1,
        POCA: u1,
        POCCHNG: u1,
        PRES: u1,
        PSUSP: u1,
        PRST: u1,
        __reserved__1014: u1,
        PLSTS: u2,
        PPWR: u1,
        PTCTL: u4,
        PSPD: u2,
        __reserved__1015: u13,
    } = @ptrFromInt(1342178368);

    pub const FS_HCCHAR0: *volatile packed struct(u32) {
        MPSIZ: u11,
        EPNUM: u4,
        EPDIR: u1,
        __reserved__1016: u1,
        LSDEV: u1,
        EPTYP: u2,
        MCNT: u2,
        DAD: u7,
        ODDFRM: u1,
        CHDIS: u1,
        CHENA: u1,
    } = @ptrFromInt(1342178560);

    pub const FS_HCCHAR1: *volatile packed struct(u32) {
        MPSIZ: u11,
        EPNUM: u4,
        EPDIR: u1,
        __reserved__1017: u1,
        LSDEV: u1,
        EPTYP: u2,
        MCNT: u2,
        DAD: u7,
        ODDFRM: u1,
        CHDIS: u1,
        CHENA: u1,
    } = @ptrFromInt(1342178592);

    pub const FS_HCCHAR2: *volatile packed struct(u32) {
        MPSIZ: u11,
        EPNUM: u4,
        EPDIR: u1,
        __reserved__1018: u1,
        LSDEV: u1,
        EPTYP: u2,
        MCNT: u2,
        DAD: u7,
        ODDFRM: u1,
        CHDIS: u1,
        CHENA: u1,
    } = @ptrFromInt(1342178624);

    pub const FS_HCCHAR3: *volatile packed struct(u32) {
        MPSIZ: u11,
        EPNUM: u4,
        EPDIR: u1,
        __reserved__1019: u1,
        LSDEV: u1,
        EPTYP: u2,
        MCNT: u2,
        DAD: u7,
        ODDFRM: u1,
        CHDIS: u1,
        CHENA: u1,
    } = @ptrFromInt(1342178656);

    pub const FS_HCCHAR4: *volatile packed struct(u32) {
        MPSIZ: u11,
        EPNUM: u4,
        EPDIR: u1,
        __reserved__1020: u1,
        LSDEV: u1,
        EPTYP: u2,
        MCNT: u2,
        DAD: u7,
        ODDFRM: u1,
        CHDIS: u1,
        CHENA: u1,
    } = @ptrFromInt(1342178688);

    pub const FS_HCCHAR5: *volatile packed struct(u32) {
        MPSIZ: u11,
        EPNUM: u4,
        EPDIR: u1,
        __reserved__1021: u1,
        LSDEV: u1,
        EPTYP: u2,
        MCNT: u2,
        DAD: u7,
        ODDFRM: u1,
        CHDIS: u1,
        CHENA: u1,
    } = @ptrFromInt(1342178720);

    pub const FS_HCCHAR6: *volatile packed struct(u32) {
        MPSIZ: u11,
        EPNUM: u4,
        EPDIR: u1,
        __reserved__1022: u1,
        LSDEV: u1,
        EPTYP: u2,
        MCNT: u2,
        DAD: u7,
        ODDFRM: u1,
        CHDIS: u1,
        CHENA: u1,
    } = @ptrFromInt(1342178752);

    pub const FS_HCCHAR7: *volatile packed struct(u32) {
        MPSIZ: u11,
        EPNUM: u4,
        EPDIR: u1,
        __reserved__1023: u1,
        LSDEV: u1,
        EPTYP: u2,
        MCNT: u2,
        DAD: u7,
        ODDFRM: u1,
        CHDIS: u1,
        CHENA: u1,
    } = @ptrFromInt(1342178784);

    pub const FS_HCINT0: *volatile packed struct(u32) {
        XFRC: u1,
        CHH: u1,
        __reserved__1024: u1,
        STALL: u1,
        NAK: u1,
        ACK: u1,
        __reserved__1025: u1,
        TXERR: u1,
        BBERR: u1,
        FRMOR: u1,
        DTERR: u1,
        __reserved__1026: u21,
    } = @ptrFromInt(1342178568);

    pub const FS_HCINT1: *volatile packed struct(u32) {
        XFRC: u1,
        CHH: u1,
        __reserved__1027: u1,
        STALL: u1,
        NAK: u1,
        ACK: u1,
        __reserved__1028: u1,
        TXERR: u1,
        BBERR: u1,
        FRMOR: u1,
        DTERR: u1,
        __reserved__1029: u21,
    } = @ptrFromInt(1342178600);

    pub const FS_HCINT2: *volatile packed struct(u32) {
        XFRC: u1,
        CHH: u1,
        __reserved__1030: u1,
        STALL: u1,
        NAK: u1,
        ACK: u1,
        __reserved__1031: u1,
        TXERR: u1,
        BBERR: u1,
        FRMOR: u1,
        DTERR: u1,
        __reserved__1032: u21,
    } = @ptrFromInt(1342178632);

    pub const FS_HCINT3: *volatile packed struct(u32) {
        XFRC: u1,
        CHH: u1,
        __reserved__1033: u1,
        STALL: u1,
        NAK: u1,
        ACK: u1,
        __reserved__1034: u1,
        TXERR: u1,
        BBERR: u1,
        FRMOR: u1,
        DTERR: u1,
        __reserved__1035: u21,
    } = @ptrFromInt(1342178664);

    pub const FS_HCINT4: *volatile packed struct(u32) {
        XFRC: u1,
        CHH: u1,
        __reserved__1036: u1,
        STALL: u1,
        NAK: u1,
        ACK: u1,
        __reserved__1037: u1,
        TXERR: u1,
        BBERR: u1,
        FRMOR: u1,
        DTERR: u1,
        __reserved__1038: u21,
    } = @ptrFromInt(1342178696);

    pub const FS_HCINT5: *volatile packed struct(u32) {
        XFRC: u1,
        CHH: u1,
        __reserved__1039: u1,
        STALL: u1,
        NAK: u1,
        ACK: u1,
        __reserved__1040: u1,
        TXERR: u1,
        BBERR: u1,
        FRMOR: u1,
        DTERR: u1,
        __reserved__1041: u21,
    } = @ptrFromInt(1342178728);

    pub const FS_HCINT6: *volatile packed struct(u32) {
        XFRC: u1,
        CHH: u1,
        __reserved__1042: u1,
        STALL: u1,
        NAK: u1,
        ACK: u1,
        __reserved__1043: u1,
        TXERR: u1,
        BBERR: u1,
        FRMOR: u1,
        DTERR: u1,
        __reserved__1044: u21,
    } = @ptrFromInt(1342178760);

    pub const FS_HCINT7: *volatile packed struct(u32) {
        XFRC: u1,
        CHH: u1,
        __reserved__1045: u1,
        STALL: u1,
        NAK: u1,
        ACK: u1,
        __reserved__1046: u1,
        TXERR: u1,
        BBERR: u1,
        FRMOR: u1,
        DTERR: u1,
        __reserved__1047: u21,
    } = @ptrFromInt(1342178792);

    pub const FS_HCINTMSK0: *volatile packed struct(u32) {
        XFRCM: u1,
        CHHM: u1,
        __reserved__1048: u1,
        STALLM: u1,
        NAKM: u1,
        ACKM: u1,
        NYET: u1,
        TXERRM: u1,
        BBERRM: u1,
        FRMORM: u1,
        DTERRM: u1,
        __reserved__1049: u21,
    } = @ptrFromInt(1342178572);

    pub const FS_HCINTMSK1: *volatile packed struct(u32) {
        XFRCM: u1,
        CHHM: u1,
        __reserved__1050: u1,
        STALLM: u1,
        NAKM: u1,
        ACKM: u1,
        NYET: u1,
        TXERRM: u1,
        BBERRM: u1,
        FRMORM: u1,
        DTERRM: u1,
        __reserved__1051: u21,
    } = @ptrFromInt(1342178604);

    pub const FS_HCINTMSK2: *volatile packed struct(u32) {
        XFRCM: u1,
        CHHM: u1,
        __reserved__1052: u1,
        STALLM: u1,
        NAKM: u1,
        ACKM: u1,
        NYET: u1,
        TXERRM: u1,
        BBERRM: u1,
        FRMORM: u1,
        DTERRM: u1,
        __reserved__1053: u21,
    } = @ptrFromInt(1342178636);

    pub const FS_HCINTMSK3: *volatile packed struct(u32) {
        XFRCM: u1,
        CHHM: u1,
        __reserved__1054: u1,
        STALLM: u1,
        NAKM: u1,
        ACKM: u1,
        NYET: u1,
        TXERRM: u1,
        BBERRM: u1,
        FRMORM: u1,
        DTERRM: u1,
        __reserved__1055: u21,
    } = @ptrFromInt(1342178668);

    pub const FS_HCINTMSK4: *volatile packed struct(u32) {
        XFRCM: u1,
        CHHM: u1,
        __reserved__1056: u1,
        STALLM: u1,
        NAKM: u1,
        ACKM: u1,
        NYET: u1,
        TXERRM: u1,
        BBERRM: u1,
        FRMORM: u1,
        DTERRM: u1,
        __reserved__1057: u21,
    } = @ptrFromInt(1342178700);

    pub const FS_HCINTMSK5: *volatile packed struct(u32) {
        XFRCM: u1,
        CHHM: u1,
        __reserved__1058: u1,
        STALLM: u1,
        NAKM: u1,
        ACKM: u1,
        NYET: u1,
        TXERRM: u1,
        BBERRM: u1,
        FRMORM: u1,
        DTERRM: u1,
        __reserved__1059: u21,
    } = @ptrFromInt(1342178732);

    pub const FS_HCINTMSK6: *volatile packed struct(u32) {
        XFRCM: u1,
        CHHM: u1,
        __reserved__1060: u1,
        STALLM: u1,
        NAKM: u1,
        ACKM: u1,
        NYET: u1,
        TXERRM: u1,
        BBERRM: u1,
        FRMORM: u1,
        DTERRM: u1,
        __reserved__1061: u21,
    } = @ptrFromInt(1342178764);

    pub const FS_HCINTMSK7: *volatile packed struct(u32) {
        XFRCM: u1,
        CHHM: u1,
        __reserved__1062: u1,
        STALLM: u1,
        NAKM: u1,
        ACKM: u1,
        NYET: u1,
        TXERRM: u1,
        BBERRM: u1,
        FRMORM: u1,
        DTERRM: u1,
        __reserved__1063: u21,
    } = @ptrFromInt(1342178796);

    pub const FS_HCTSIZ0: *volatile packed struct(u32) {
        XFRSIZ: u19,
        PKTCNT: u10,
        DPID: u2,
        __reserved__1064: u1,
    } = @ptrFromInt(1342178576);

    pub const FS_HCTSIZ1: *volatile packed struct(u32) {
        XFRSIZ: u19,
        PKTCNT: u10,
        DPID: u2,
        __reserved__1065: u1,
    } = @ptrFromInt(1342178608);

    pub const FS_HCTSIZ2: *volatile packed struct(u32) {
        XFRSIZ: u19,
        PKTCNT: u10,
        DPID: u2,
        __reserved__1066: u1,
    } = @ptrFromInt(1342178640);

    pub const FS_HCTSIZ3: *volatile packed struct(u32) {
        XFRSIZ: u19,
        PKTCNT: u10,
        DPID: u2,
        __reserved__1067: u1,
    } = @ptrFromInt(1342178672);

    pub const FS_HCTSIZ4: *volatile packed struct(u32) {
        XFRSIZ: u19,
        PKTCNT: u10,
        DPID: u2,
        __reserved__1068: u1,
    } = @ptrFromInt(1342178704);

    pub const FS_HCTSIZ5: *volatile packed struct(u32) {
        XFRSIZ: u19,
        PKTCNT: u10,
        DPID: u2,
        __reserved__1069: u1,
    } = @ptrFromInt(1342178736);

    pub const FS_HCTSIZ6: *volatile packed struct(u32) {
        XFRSIZ: u19,
        PKTCNT: u10,
        DPID: u2,
        __reserved__1070: u1,
    } = @ptrFromInt(1342178768);

    pub const FS_HCTSIZ7: *volatile packed struct(u32) {
        XFRSIZ: u19,
        PKTCNT: u10,
        DPID: u2,
        __reserved__1071: u1,
    } = @ptrFromInt(1342178800);
};

pub const OTG_FS_DEVICE = struct {
    pub const FS_DCFG: *volatile packed struct(u32) {
        DSPD: u2,
        NZLSOHSK: u1,
        __reserved__1072: u1,
        DAD: u7,
        PFIVL: u2,
        __reserved__1073: u19,
    } = @ptrFromInt(1342179328);

    pub const FS_DCTL: *volatile packed struct(u32) {
        RWUSIG: u1,
        SDIS: u1,
        GINSTS: u1,
        GONSTS: u1,
        TCTL: u3,
        SGINAK: u1,
        CGINAK: u1,
        SGONAK: u1,
        CGONAK: u1,
        POPRGDNE: u1,
        __reserved__1074: u20,
    } = @ptrFromInt(1342179332);

    pub const FS_DSTS: *volatile packed struct(u32) {
        SUSPSTS: u1,
        ENUMSPD: u2,
        EERR: u1,
        __reserved__1075: u4,
        FNSOF: u14,
        __reserved__1076: u10,
    } = @ptrFromInt(1342179336);

    pub const FS_DIEPMSK: *volatile packed struct(u32) {
        XFRCM: u1,
        EPDM: u1,
        __reserved__1077: u1,
        TOM: u1,
        ITTXFEMSK: u1,
        INEPNMM: u1,
        INEPNEM: u1,
        __reserved__1078: u25,
    } = @ptrFromInt(1342179344);

    pub const FS_DOEPMSK: *volatile packed struct(u32) {
        XFRCM: u1,
        EPDM: u1,
        __reserved__1079: u1,
        STUPM: u1,
        OTEPDM: u1,
        __reserved__1080: u27,
    } = @ptrFromInt(1342179348);

    pub const FS_DAINT: *volatile packed struct(u32) {
        IEPINT: u16,
        OEPINT: u16,
    } = @ptrFromInt(1342179352);

    pub const FS_DAINTMSK: *volatile packed struct(u32) {
        IEPM: u16,
        OEPINT: u16,
    } = @ptrFromInt(1342179356);

    pub const DVBUSDIS: *volatile packed struct(u32) {
        VBUSDT: u16,
        __reserved__1081: u16,
    } = @ptrFromInt(1342179368);

    pub const DVBUSPULSE: *volatile packed struct(u32) {
        DVBUSP: u12,
        __reserved__1082: u20,
    } = @ptrFromInt(1342179372);

    pub const DIEPEMPMSK: *volatile packed struct(u32) {
        INEPTXFEM: u16,
        __reserved__1083: u16,
    } = @ptrFromInt(1342179380);

    pub const FS_DIEPCTL0: *volatile packed struct(u32) {
        MPSIZ: u2,
        __reserved__1084: u13,
        USBAEP: u1,
        __reserved__1085: u1,
        NAKSTS: u1,
        EPTYP: u2,
        __reserved__1086: u1,
        STALL: u1,
        TXFNUM: u4,
        CNAK: u1,
        SNAK: u1,
        __reserved__1087: u2,
        EPDIS: u1,
        EPENA: u1,
    } = @ptrFromInt(1342179584);

    pub const DIEPCTL1: *volatile packed struct(u32) {
        MPSIZ: u11,
        __reserved__1088: u4,
        USBAEP: u1,
        EONUM_DPID: u1,
        NAKSTS: u1,
        EPTYP: u2,
        __reserved__1089: u1,
        Stall: u1,
        TXFNUM: u4,
        CNAK: u1,
        SNAK: u1,
        SD0PID_SEVNFRM: u1,
        SODDFRM_SD1PID: u1,
        EPDIS: u1,
        EPENA: u1,
    } = @ptrFromInt(1342179616);

    pub const DIEPCTL2: *volatile packed struct(u32) {
        MPSIZ: u11,
        __reserved__1090: u4,
        USBAEP: u1,
        EONUM_DPID: u1,
        NAKSTS: u1,
        EPTYP: u2,
        __reserved__1091: u1,
        Stall: u1,
        TXFNUM: u4,
        CNAK: u1,
        SNAK: u1,
        SD0PID_SEVNFRM: u1,
        SODDFRM: u1,
        EPDIS: u1,
        EPENA: u1,
    } = @ptrFromInt(1342179648);

    pub const DIEPCTL3: *volatile packed struct(u32) {
        MPSIZ: u11,
        __reserved__1092: u4,
        USBAEP: u1,
        EONUM_DPID: u1,
        NAKSTS: u1,
        EPTYP: u2,
        __reserved__1093: u1,
        Stall: u1,
        TXFNUM: u4,
        CNAK: u1,
        SNAK: u1,
        SD0PID_SEVNFRM: u1,
        SODDFRM: u1,
        EPDIS: u1,
        EPENA: u1,
    } = @ptrFromInt(1342179680);

    pub const DOEPCTL0: *volatile packed struct(u32) {
        MPSIZ: u2,
        __reserved__1094: u13,
        USBAEP: u1,
        __reserved__1095: u1,
        NAKSTS: u1,
        EPTYP: u2,
        SNPM: u1,
        Stall: u1,
        __reserved__1096: u4,
        CNAK: u1,
        SNAK: u1,
        __reserved__1097: u2,
        EPDIS: u1,
        EPENA: u1,
    } = @ptrFromInt(1342180096);

    pub const DOEPCTL1: *volatile packed struct(u32) {
        MPSIZ: u11,
        __reserved__1098: u4,
        USBAEP: u1,
        EONUM_DPID: u1,
        NAKSTS: u1,
        EPTYP: u2,
        SNPM: u1,
        Stall: u1,
        __reserved__1099: u4,
        CNAK: u1,
        SNAK: u1,
        SD0PID_SEVNFRM: u1,
        SODDFRM: u1,
        EPDIS: u1,
        EPENA: u1,
    } = @ptrFromInt(1342180128);

    pub const DOEPCTL2: *volatile packed struct(u32) {
        MPSIZ: u11,
        __reserved__1100: u4,
        USBAEP: u1,
        EONUM_DPID: u1,
        NAKSTS: u1,
        EPTYP: u2,
        SNPM: u1,
        Stall: u1,
        __reserved__1101: u4,
        CNAK: u1,
        SNAK: u1,
        SD0PID_SEVNFRM: u1,
        SODDFRM: u1,
        EPDIS: u1,
        EPENA: u1,
    } = @ptrFromInt(1342180160);

    pub const DOEPCTL3: *volatile packed struct(u32) {
        MPSIZ: u11,
        __reserved__1102: u4,
        USBAEP: u1,
        EONUM_DPID: u1,
        NAKSTS: u1,
        EPTYP: u2,
        SNPM: u1,
        Stall: u1,
        __reserved__1103: u4,
        CNAK: u1,
        SNAK: u1,
        SD0PID_SEVNFRM: u1,
        SODDFRM: u1,
        EPDIS: u1,
        EPENA: u1,
    } = @ptrFromInt(1342180192);

    pub const DIEPINT0: *volatile packed struct(u32) {
        XFRC: u1,
        EPDISD: u1,
        __reserved__1104: u1,
        TOC: u1,
        ITTXFE: u1,
        __reserved__1105: u1,
        INEPNE: u1,
        TXFE: u1,
        __reserved__1106: u24,
    } = @ptrFromInt(1342179592);

    pub const DIEPINT1: *volatile packed struct(u32) {
        XFRC: u1,
        EPDISD: u1,
        __reserved__1107: u1,
        TOC: u1,
        ITTXFE: u1,
        __reserved__1108: u1,
        INEPNE: u1,
        TXFE: u1,
        __reserved__1109: u24,
    } = @ptrFromInt(1342179624);

    pub const DIEPINT2: *volatile packed struct(u32) {
        XFRC: u1,
        EPDISD: u1,
        __reserved__1110: u1,
        TOC: u1,
        ITTXFE: u1,
        __reserved__1111: u1,
        INEPNE: u1,
        TXFE: u1,
        __reserved__1112: u24,
    } = @ptrFromInt(1342179656);

    pub const DIEPINT3: *volatile packed struct(u32) {
        XFRC: u1,
        EPDISD: u1,
        __reserved__1113: u1,
        TOC: u1,
        ITTXFE: u1,
        __reserved__1114: u1,
        INEPNE: u1,
        TXFE: u1,
        __reserved__1115: u24,
    } = @ptrFromInt(1342179688);

    pub const DOEPINT0: *volatile packed struct(u32) {
        XFRC: u1,
        EPDISD: u1,
        __reserved__1116: u1,
        STUP: u1,
        OTEPDIS: u1,
        __reserved__1117: u1,
        B2BSTUP: u1,
        __reserved__1118: u25,
    } = @ptrFromInt(1342180104);

    pub const DOEPINT1: *volatile packed struct(u32) {
        XFRC: u1,
        EPDISD: u1,
        __reserved__1119: u1,
        STUP: u1,
        OTEPDIS: u1,
        __reserved__1120: u1,
        B2BSTUP: u1,
        __reserved__1121: u25,
    } = @ptrFromInt(1342180136);

    pub const DOEPINT2: *volatile packed struct(u32) {
        XFRC: u1,
        EPDISD: u1,
        __reserved__1122: u1,
        STUP: u1,
        OTEPDIS: u1,
        __reserved__1123: u1,
        B2BSTUP: u1,
        __reserved__1124: u25,
    } = @ptrFromInt(1342180168);

    pub const DOEPINT3: *volatile packed struct(u32) {
        XFRC: u1,
        EPDISD: u1,
        __reserved__1125: u1,
        STUP: u1,
        OTEPDIS: u1,
        __reserved__1126: u1,
        B2BSTUP: u1,
        __reserved__1127: u25,
    } = @ptrFromInt(1342180200);

    pub const DIEPTSIZ0: *volatile packed struct(u32) {
        XFRSIZ: u7,
        __reserved__1128: u12,
        PKTCNT: u2,
        __reserved__1129: u11,
    } = @ptrFromInt(1342179600);

    pub const DOEPTSIZ0: *volatile packed struct(u32) {
        XFRSIZ: u7,
        __reserved__1130: u12,
        PKTCNT: u1,
        __reserved__1131: u9,
        STUPCNT: u2,
        __reserved__1132: u1,
    } = @ptrFromInt(1342180112);

    pub const DIEPTSIZ1: *volatile packed struct(u32) {
        XFRSIZ: u19,
        PKTCNT: u10,
        MCNT: u2,
        __reserved__1133: u1,
    } = @ptrFromInt(1342179632);

    pub const DIEPTSIZ2: *volatile packed struct(u32) {
        XFRSIZ: u19,
        PKTCNT: u10,
        MCNT: u2,
        __reserved__1134: u1,
    } = @ptrFromInt(1342179664);

    pub const DIEPTSIZ3: *volatile packed struct(u32) {
        XFRSIZ: u19,
        PKTCNT: u10,
        MCNT: u2,
        __reserved__1135: u1,
    } = @ptrFromInt(1342179696);

    pub const DTXFSTS0: *volatile packed struct(u32) {
        INEPTFSAV: u16,
        __reserved__1136: u16,
    } = @ptrFromInt(1342179608);

    pub const DTXFSTS1: *volatile packed struct(u32) {
        INEPTFSAV: u16,
        __reserved__1137: u16,
    } = @ptrFromInt(1342179640);

    pub const DTXFSTS2: *volatile packed struct(u32) {
        INEPTFSAV: u16,
        __reserved__1138: u16,
    } = @ptrFromInt(1342179672);

    pub const DTXFSTS3: *volatile packed struct(u32) {
        INEPTFSAV: u16,
        __reserved__1139: u16,
    } = @ptrFromInt(1342179704);

    pub const DOEPTSIZ1: *volatile packed struct(u32) {
        XFRSIZ: u19,
        PKTCNT: u10,
        RXDPID_STUPCNT: u2,
        __reserved__1140: u1,
    } = @ptrFromInt(1342180144);

    pub const DOEPTSIZ2: *volatile packed struct(u32) {
        XFRSIZ: u19,
        PKTCNT: u10,
        RXDPID_STUPCNT: u2,
        __reserved__1141: u1,
    } = @ptrFromInt(1342180176);

    pub const DOEPTSIZ3: *volatile packed struct(u32) {
        XFRSIZ: u19,
        PKTCNT: u10,
        RXDPID_STUPCNT: u2,
        __reserved__1142: u1,
    } = @ptrFromInt(1342180208);
};

pub const OTG_FS_PWRCLK = struct {
    pub const FS_PCGCCTL: *volatile packed struct(u32) {
        STPPCLK: u1,
        GATEHCLK: u1,
        __reserved__1143: u2,
        PHYSUSP: u1,
        __reserved__1144: u27,
    } = @ptrFromInt(1342180864);
};

pub const CAN1 = struct {
    pub const MCR: *volatile packed struct(u32) {
        INRQ: u1,
        SLEEP: u1,
        TXFP: u1,
        RFLM: u1,
        NART: u1,
        AWUM: u1,
        ABOM: u1,
        TTCM: u1,
        __reserved__1145: u7,
        RESET: u1,
        DBF: u1,
        __reserved__1146: u15,
    } = @ptrFromInt(1073767424);

    pub const MSR: *volatile packed struct(u32) {
        INAK: u1,
        SLAK: u1,
        ERRI: u1,
        WKUI: u1,
        SLAKI: u1,
        __reserved__1147: u3,
        TXM: u1,
        RXM: u1,
        SAMP: u1,
        RX: u1,
        __reserved__1148: u20,
    } = @ptrFromInt(1073767428);

    pub const TSR: *volatile packed struct(u32) {
        RQCP0: u1,
        TXOK0: u1,
        ALST0: u1,
        TERR0: u1,
        __reserved__1149: u3,
        ABRQ0: u1,
        RQCP1: u1,
        TXOK1: u1,
        ALST1: u1,
        TERR1: u1,
        __reserved__1150: u3,
        ABRQ1: u1,
        RQCP2: u1,
        TXOK2: u1,
        ALST2: u1,
        TERR2: u1,
        __reserved__1151: u3,
        ABRQ2: u1,
        CODE: u2,
        TME0: u1,
        TME1: u1,
        TME2: u1,
        LOW0: u1,
        LOW1: u1,
        LOW2: u1,
    } = @ptrFromInt(1073767432);

    pub const RF0R: *volatile packed struct(u32) {
        FMP0: u2,
        __reserved__1152: u1,
        FULL0: u1,
        FOVR0: u1,
        RFOM0: u1,
        __reserved__1153: u26,
    } = @ptrFromInt(1073767436);

    pub const RF1R: *volatile packed struct(u32) {
        FMP1: u2,
        __reserved__1154: u1,
        FULL1: u1,
        FOVR1: u1,
        RFOM1: u1,
        __reserved__1155: u26,
    } = @ptrFromInt(1073767440);

    pub const IER: *volatile packed struct(u32) {
        TMEIE: u1,
        FMPIE0: u1,
        FFIE0: u1,
        FOVIE0: u1,
        FMPIE1: u1,
        FFIE1: u1,
        FOVIE1: u1,
        __reserved__1156: u1,
        EWGIE: u1,
        EPVIE: u1,
        BOFIE: u1,
        LECIE: u1,
        __reserved__1157: u3,
        ERRIE: u1,
        WKUIE: u1,
        SLKIE: u1,
        __reserved__1158: u14,
    } = @ptrFromInt(1073767444);

    pub const ESR: *volatile packed struct(u32) {
        EWGF: u1,
        EPVF: u1,
        BOFF: u1,
        __reserved__1159: u1,
        LEC: u3,
        __reserved__1160: u9,
        TEC: u8,
        REC: u8,
    } = @ptrFromInt(1073767448);

    pub const BTR: *volatile packed struct(u32) {
        BRP: u10,
        __reserved__1161: u6,
        TS1: u4,
        TS2: u3,
        __reserved__1162: u1,
        SJW: u2,
        __reserved__1163: u4,
        LBKM: u1,
        SILM: u1,
    } = @ptrFromInt(1073767452);

    pub const TI0R: *volatile packed struct(u32) {
        TXRQ: u1,
        RTR: u1,
        IDE: u1,
        EXID: u18,
        STID: u11,
    } = @ptrFromInt(1073767808);

    pub const TDT0R: *volatile packed struct(u32) {
        DLC: u4,
        __reserved__1164: u4,
        TGT: u1,
        __reserved__1165: u7,
        TIME: u16,
    } = @ptrFromInt(1073767812);

    pub const TDL0R: *volatile packed struct(u32) {
        DATA0: u8,
        DATA1: u8,
        DATA2: u8,
        DATA3: u8,
    } = @ptrFromInt(1073767816);

    pub const TDH0R: *volatile packed struct(u32) {
        DATA4: u8,
        DATA5: u8,
        DATA6: u8,
        DATA7: u8,
    } = @ptrFromInt(1073767820);

    pub const TI1R: *volatile packed struct(u32) {
        TXRQ: u1,
        RTR: u1,
        IDE: u1,
        EXID: u18,
        STID: u11,
    } = @ptrFromInt(1073767824);

    pub const TDT1R: *volatile packed struct(u32) {
        DLC: u4,
        __reserved__1166: u4,
        TGT: u1,
        __reserved__1167: u7,
        TIME: u16,
    } = @ptrFromInt(1073767828);

    pub const TDL1R: *volatile packed struct(u32) {
        DATA0: u8,
        DATA1: u8,
        DATA2: u8,
        DATA3: u8,
    } = @ptrFromInt(1073767832);

    pub const TDH1R: *volatile packed struct(u32) {
        DATA4: u8,
        DATA5: u8,
        DATA6: u8,
        DATA7: u8,
    } = @ptrFromInt(1073767836);

    pub const TI2R: *volatile packed struct(u32) {
        TXRQ: u1,
        RTR: u1,
        IDE: u1,
        EXID: u18,
        STID: u11,
    } = @ptrFromInt(1073767840);

    pub const TDT2R: *volatile packed struct(u32) {
        DLC: u4,
        __reserved__1168: u4,
        TGT: u1,
        __reserved__1169: u7,
        TIME: u16,
    } = @ptrFromInt(1073767844);

    pub const TDL2R: *volatile packed struct(u32) {
        DATA0: u8,
        DATA1: u8,
        DATA2: u8,
        DATA3: u8,
    } = @ptrFromInt(1073767848);

    pub const TDH2R: *volatile packed struct(u32) {
        DATA4: u8,
        DATA5: u8,
        DATA6: u8,
        DATA7: u8,
    } = @ptrFromInt(1073767852);

    pub const RI0R: *volatile packed struct(u32) {
        __reserved__1170: u1,
        RTR: u1,
        IDE: u1,
        EXID: u18,
        STID: u11,
    } = @ptrFromInt(1073767856);

    pub const RDT0R: *volatile packed struct(u32) {
        DLC: u4,
        __reserved__1171: u4,
        FMI: u8,
        TIME: u16,
    } = @ptrFromInt(1073767860);

    pub const RDL0R: *volatile packed struct(u32) {
        DATA0: u8,
        DATA1: u8,
        DATA2: u8,
        DATA3: u8,
    } = @ptrFromInt(1073767864);

    pub const RDH0R: *volatile packed struct(u32) {
        DATA4: u8,
        DATA5: u8,
        DATA6: u8,
        DATA7: u8,
    } = @ptrFromInt(1073767868);

    pub const RI1R: *volatile packed struct(u32) {
        __reserved__1172: u1,
        RTR: u1,
        IDE: u1,
        EXID: u18,
        STID: u11,
    } = @ptrFromInt(1073767872);

    pub const RDT1R: *volatile packed struct(u32) {
        DLC: u4,
        __reserved__1173: u4,
        FMI: u8,
        TIME: u16,
    } = @ptrFromInt(1073767876);

    pub const RDL1R: *volatile packed struct(u32) {
        DATA0: u8,
        DATA1: u8,
        DATA2: u8,
        DATA3: u8,
    } = @ptrFromInt(1073767880);

    pub const RDH1R: *volatile packed struct(u32) {
        DATA4: u8,
        DATA5: u8,
        DATA6: u8,
        DATA7: u8,
    } = @ptrFromInt(1073767884);

    pub const FMR: *volatile packed struct(u32) {
        FINIT: u1,
        __reserved__1174: u7,
        CAN2SB: u6,
        __reserved__1175: u18,
    } = @ptrFromInt(1073767936);

    pub const FM1R: *volatile packed struct(u32) {
        FBM0: u1,
        FBM1: u1,
        FBM2: u1,
        FBM3: u1,
        FBM4: u1,
        FBM5: u1,
        FBM6: u1,
        FBM7: u1,
        FBM8: u1,
        FBM9: u1,
        FBM10: u1,
        FBM11: u1,
        FBM12: u1,
        FBM13: u1,
        FBM14: u1,
        FBM15: u1,
        FBM16: u1,
        FBM17: u1,
        FBM18: u1,
        FBM19: u1,
        FBM20: u1,
        FBM21: u1,
        FBM22: u1,
        FBM23: u1,
        FBM24: u1,
        FBM25: u1,
        FBM26: u1,
        FBM27: u1,
        __reserved__1176: u4,
    } = @ptrFromInt(1073767940);

    pub const FS1R: *volatile packed struct(u32) {
        FSC0: u1,
        FSC1: u1,
        FSC2: u1,
        FSC3: u1,
        FSC4: u1,
        FSC5: u1,
        FSC6: u1,
        FSC7: u1,
        FSC8: u1,
        FSC9: u1,
        FSC10: u1,
        FSC11: u1,
        FSC12: u1,
        FSC13: u1,
        FSC14: u1,
        FSC15: u1,
        FSC16: u1,
        FSC17: u1,
        FSC18: u1,
        FSC19: u1,
        FSC20: u1,
        FSC21: u1,
        FSC22: u1,
        FSC23: u1,
        FSC24: u1,
        FSC25: u1,
        FSC26: u1,
        FSC27: u1,
        __reserved__1177: u4,
    } = @ptrFromInt(1073767948);

    pub const FFA1R: *volatile packed struct(u32) {
        FFA0: u1,
        FFA1: u1,
        FFA2: u1,
        FFA3: u1,
        FFA4: u1,
        FFA5: u1,
        FFA6: u1,
        FFA7: u1,
        FFA8: u1,
        FFA9: u1,
        FFA10: u1,
        FFA11: u1,
        FFA12: u1,
        FFA13: u1,
        FFA14: u1,
        FFA15: u1,
        FFA16: u1,
        FFA17: u1,
        FFA18: u1,
        FFA19: u1,
        FFA20: u1,
        FFA21: u1,
        FFA22: u1,
        FFA23: u1,
        FFA24: u1,
        FFA25: u1,
        FFA26: u1,
        FFA27: u1,
        __reserved__1178: u4,
    } = @ptrFromInt(1073767956);

    pub const FA1R: *volatile packed struct(u32) {
        FACT0: u1,
        FACT1: u1,
        FACT2: u1,
        FACT3: u1,
        FACT4: u1,
        FACT5: u1,
        FACT6: u1,
        FACT7: u1,
        FACT8: u1,
        FACT9: u1,
        FACT10: u1,
        FACT11: u1,
        FACT12: u1,
        FACT13: u1,
        FACT14: u1,
        FACT15: u1,
        FACT16: u1,
        FACT17: u1,
        FACT18: u1,
        FACT19: u1,
        FACT20: u1,
        FACT21: u1,
        FACT22: u1,
        FACT23: u1,
        FACT24: u1,
        FACT25: u1,
        FACT26: u1,
        FACT27: u1,
        __reserved__1179: u4,
    } = @ptrFromInt(1073767964);

    pub const F0R1: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073768000);

    pub const F0R2: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073768004);

    pub const F1R1: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073768008);

    pub const F1R2: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073768012);

    pub const F2R1: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073768016);

    pub const F2R2: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073768020);

    pub const F3R1: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073768024);

    pub const F3R2: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073768028);

    pub const F4R1: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073768032);

    pub const F4R2: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073768036);

    pub const F5R1: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073768040);

    pub const F5R2: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073768044);

    pub const F6R1: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073768048);

    pub const F6R2: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073768052);

    pub const F7R1: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073768056);

    pub const F7R2: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073768060);

    pub const F8R1: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073768064);

    pub const F8R2: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073768068);

    pub const F9R1: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073768072);

    pub const F9R2: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073768076);

    pub const F10R1: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073768080);

    pub const F10R2: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073768084);

    pub const F11R1: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073768088);

    pub const F11R2: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073768092);

    pub const F12R1: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073768096);

    pub const F12R2: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073768100);

    pub const F13R1: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073768104);

    pub const F13R2: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073768108);

    pub const F14R1: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073768112);

    pub const F14R2: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073768116);

    pub const F15R1: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073768120);

    pub const F15R2: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073768124);

    pub const F16R1: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073768128);

    pub const F16R2: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073768132);

    pub const F17R1: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073768136);

    pub const F17R2: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073768140);

    pub const F18R1: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073768144);

    pub const F18R2: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073768148);

    pub const F19R1: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073768152);

    pub const F19R2: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073768156);

    pub const F20R1: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073768160);

    pub const F20R2: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073768164);

    pub const F21R1: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073768168);

    pub const F21R2: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073768172);

    pub const F22R1: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073768176);

    pub const F22R2: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073768180);

    pub const F23R1: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073768184);

    pub const F23R2: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073768188);

    pub const F24R1: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073768192);

    pub const F24R2: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073768196);

    pub const F25R1: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073768200);

    pub const F25R2: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073768204);

    pub const F26R1: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073768208);

    pub const F26R2: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073768212);

    pub const F27R1: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073768216);

    pub const F27R2: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073768220);
};

pub const CAN2 = struct {
    pub const MCR: *volatile packed struct(u32) {
        INRQ: u1,
        SLEEP: u1,
        TXFP: u1,
        RFLM: u1,
        NART: u1,
        AWUM: u1,
        ABOM: u1,
        TTCM: u1,
        __reserved__1180: u7,
        RESET: u1,
        DBF: u1,
        __reserved__1181: u15,
    } = @ptrFromInt(1073768448);

    pub const MSR: *volatile packed struct(u32) {
        INAK: u1,
        SLAK: u1,
        ERRI: u1,
        WKUI: u1,
        SLAKI: u1,
        __reserved__1182: u3,
        TXM: u1,
        RXM: u1,
        SAMP: u1,
        RX: u1,
        __reserved__1183: u20,
    } = @ptrFromInt(1073768452);

    pub const TSR: *volatile packed struct(u32) {
        RQCP0: u1,
        TXOK0: u1,
        ALST0: u1,
        TERR0: u1,
        __reserved__1184: u3,
        ABRQ0: u1,
        RQCP1: u1,
        TXOK1: u1,
        ALST1: u1,
        TERR1: u1,
        __reserved__1185: u3,
        ABRQ1: u1,
        RQCP2: u1,
        TXOK2: u1,
        ALST2: u1,
        TERR2: u1,
        __reserved__1186: u3,
        ABRQ2: u1,
        CODE: u2,
        TME0: u1,
        TME1: u1,
        TME2: u1,
        LOW0: u1,
        LOW1: u1,
        LOW2: u1,
    } = @ptrFromInt(1073768456);

    pub const RF0R: *volatile packed struct(u32) {
        FMP0: u2,
        __reserved__1187: u1,
        FULL0: u1,
        FOVR0: u1,
        RFOM0: u1,
        __reserved__1188: u26,
    } = @ptrFromInt(1073768460);

    pub const RF1R: *volatile packed struct(u32) {
        FMP1: u2,
        __reserved__1189: u1,
        FULL1: u1,
        FOVR1: u1,
        RFOM1: u1,
        __reserved__1190: u26,
    } = @ptrFromInt(1073768464);

    pub const IER: *volatile packed struct(u32) {
        TMEIE: u1,
        FMPIE0: u1,
        FFIE0: u1,
        FOVIE0: u1,
        FMPIE1: u1,
        FFIE1: u1,
        FOVIE1: u1,
        __reserved__1191: u1,
        EWGIE: u1,
        EPVIE: u1,
        BOFIE: u1,
        LECIE: u1,
        __reserved__1192: u3,
        ERRIE: u1,
        WKUIE: u1,
        SLKIE: u1,
        __reserved__1193: u14,
    } = @ptrFromInt(1073768468);

    pub const ESR: *volatile packed struct(u32) {
        EWGF: u1,
        EPVF: u1,
        BOFF: u1,
        __reserved__1194: u1,
        LEC: u3,
        __reserved__1195: u9,
        TEC: u8,
        REC: u8,
    } = @ptrFromInt(1073768472);

    pub const BTR: *volatile packed struct(u32) {
        BRP: u10,
        __reserved__1196: u6,
        TS1: u4,
        TS2: u3,
        __reserved__1197: u1,
        SJW: u2,
        __reserved__1198: u4,
        LBKM: u1,
        SILM: u1,
    } = @ptrFromInt(1073768476);

    pub const TI0R: *volatile packed struct(u32) {
        TXRQ: u1,
        RTR: u1,
        IDE: u1,
        EXID: u18,
        STID: u11,
    } = @ptrFromInt(1073768832);

    pub const TDT0R: *volatile packed struct(u32) {
        DLC: u4,
        __reserved__1199: u4,
        TGT: u1,
        __reserved__1200: u7,
        TIME: u16,
    } = @ptrFromInt(1073768836);

    pub const TDL0R: *volatile packed struct(u32) {
        DATA0: u8,
        DATA1: u8,
        DATA2: u8,
        DATA3: u8,
    } = @ptrFromInt(1073768840);

    pub const TDH0R: *volatile packed struct(u32) {
        DATA4: u8,
        DATA5: u8,
        DATA6: u8,
        DATA7: u8,
    } = @ptrFromInt(1073768844);

    pub const TI1R: *volatile packed struct(u32) {
        TXRQ: u1,
        RTR: u1,
        IDE: u1,
        EXID: u18,
        STID: u11,
    } = @ptrFromInt(1073768848);

    pub const TDT1R: *volatile packed struct(u32) {
        DLC: u4,
        __reserved__1201: u4,
        TGT: u1,
        __reserved__1202: u7,
        TIME: u16,
    } = @ptrFromInt(1073768852);

    pub const TDL1R: *volatile packed struct(u32) {
        DATA0: u8,
        DATA1: u8,
        DATA2: u8,
        DATA3: u8,
    } = @ptrFromInt(1073768856);

    pub const TDH1R: *volatile packed struct(u32) {
        DATA4: u8,
        DATA5: u8,
        DATA6: u8,
        DATA7: u8,
    } = @ptrFromInt(1073768860);

    pub const TI2R: *volatile packed struct(u32) {
        TXRQ: u1,
        RTR: u1,
        IDE: u1,
        EXID: u18,
        STID: u11,
    } = @ptrFromInt(1073768864);

    pub const TDT2R: *volatile packed struct(u32) {
        DLC: u4,
        __reserved__1203: u4,
        TGT: u1,
        __reserved__1204: u7,
        TIME: u16,
    } = @ptrFromInt(1073768868);

    pub const TDL2R: *volatile packed struct(u32) {
        DATA0: u8,
        DATA1: u8,
        DATA2: u8,
        DATA3: u8,
    } = @ptrFromInt(1073768872);

    pub const TDH2R: *volatile packed struct(u32) {
        DATA4: u8,
        DATA5: u8,
        DATA6: u8,
        DATA7: u8,
    } = @ptrFromInt(1073768876);

    pub const RI0R: *volatile packed struct(u32) {
        __reserved__1205: u1,
        RTR: u1,
        IDE: u1,
        EXID: u18,
        STID: u11,
    } = @ptrFromInt(1073768880);

    pub const RDT0R: *volatile packed struct(u32) {
        DLC: u4,
        __reserved__1206: u4,
        FMI: u8,
        TIME: u16,
    } = @ptrFromInt(1073768884);

    pub const RDL0R: *volatile packed struct(u32) {
        DATA0: u8,
        DATA1: u8,
        DATA2: u8,
        DATA3: u8,
    } = @ptrFromInt(1073768888);

    pub const RDH0R: *volatile packed struct(u32) {
        DATA4: u8,
        DATA5: u8,
        DATA6: u8,
        DATA7: u8,
    } = @ptrFromInt(1073768892);

    pub const RI1R: *volatile packed struct(u32) {
        __reserved__1207: u1,
        RTR: u1,
        IDE: u1,
        EXID: u18,
        STID: u11,
    } = @ptrFromInt(1073768896);

    pub const RDT1R: *volatile packed struct(u32) {
        DLC: u4,
        __reserved__1208: u4,
        FMI: u8,
        TIME: u16,
    } = @ptrFromInt(1073768900);

    pub const RDL1R: *volatile packed struct(u32) {
        DATA0: u8,
        DATA1: u8,
        DATA2: u8,
        DATA3: u8,
    } = @ptrFromInt(1073768904);

    pub const RDH1R: *volatile packed struct(u32) {
        DATA4: u8,
        DATA5: u8,
        DATA6: u8,
        DATA7: u8,
    } = @ptrFromInt(1073768908);

    pub const FMR: *volatile packed struct(u32) {
        FINIT: u1,
        __reserved__1209: u7,
        CAN2SB: u6,
        __reserved__1210: u18,
    } = @ptrFromInt(1073768960);

    pub const FM1R: *volatile packed struct(u32) {
        FBM0: u1,
        FBM1: u1,
        FBM2: u1,
        FBM3: u1,
        FBM4: u1,
        FBM5: u1,
        FBM6: u1,
        FBM7: u1,
        FBM8: u1,
        FBM9: u1,
        FBM10: u1,
        FBM11: u1,
        FBM12: u1,
        FBM13: u1,
        FBM14: u1,
        FBM15: u1,
        FBM16: u1,
        FBM17: u1,
        FBM18: u1,
        FBM19: u1,
        FBM20: u1,
        FBM21: u1,
        FBM22: u1,
        FBM23: u1,
        FBM24: u1,
        FBM25: u1,
        FBM26: u1,
        FBM27: u1,
        __reserved__1211: u4,
    } = @ptrFromInt(1073768964);

    pub const FS1R: *volatile packed struct(u32) {
        FSC0: u1,
        FSC1: u1,
        FSC2: u1,
        FSC3: u1,
        FSC4: u1,
        FSC5: u1,
        FSC6: u1,
        FSC7: u1,
        FSC8: u1,
        FSC9: u1,
        FSC10: u1,
        FSC11: u1,
        FSC12: u1,
        FSC13: u1,
        FSC14: u1,
        FSC15: u1,
        FSC16: u1,
        FSC17: u1,
        FSC18: u1,
        FSC19: u1,
        FSC20: u1,
        FSC21: u1,
        FSC22: u1,
        FSC23: u1,
        FSC24: u1,
        FSC25: u1,
        FSC26: u1,
        FSC27: u1,
        __reserved__1212: u4,
    } = @ptrFromInt(1073768972);

    pub const FFA1R: *volatile packed struct(u32) {
        FFA0: u1,
        FFA1: u1,
        FFA2: u1,
        FFA3: u1,
        FFA4: u1,
        FFA5: u1,
        FFA6: u1,
        FFA7: u1,
        FFA8: u1,
        FFA9: u1,
        FFA10: u1,
        FFA11: u1,
        FFA12: u1,
        FFA13: u1,
        FFA14: u1,
        FFA15: u1,
        FFA16: u1,
        FFA17: u1,
        FFA18: u1,
        FFA19: u1,
        FFA20: u1,
        FFA21: u1,
        FFA22: u1,
        FFA23: u1,
        FFA24: u1,
        FFA25: u1,
        FFA26: u1,
        FFA27: u1,
        __reserved__1213: u4,
    } = @ptrFromInt(1073768980);

    pub const FA1R: *volatile packed struct(u32) {
        FACT0: u1,
        FACT1: u1,
        FACT2: u1,
        FACT3: u1,
        FACT4: u1,
        FACT5: u1,
        FACT6: u1,
        FACT7: u1,
        FACT8: u1,
        FACT9: u1,
        FACT10: u1,
        FACT11: u1,
        FACT12: u1,
        FACT13: u1,
        FACT14: u1,
        FACT15: u1,
        FACT16: u1,
        FACT17: u1,
        FACT18: u1,
        FACT19: u1,
        FACT20: u1,
        FACT21: u1,
        FACT22: u1,
        FACT23: u1,
        FACT24: u1,
        FACT25: u1,
        FACT26: u1,
        FACT27: u1,
        __reserved__1214: u4,
    } = @ptrFromInt(1073768988);

    pub const F0R1: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073769024);

    pub const F0R2: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073769028);

    pub const F1R1: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073769032);

    pub const F1R2: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073769036);

    pub const F2R1: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073769040);

    pub const F2R2: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073769044);

    pub const F3R1: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073769048);

    pub const F3R2: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073769052);

    pub const F4R1: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073769056);

    pub const F4R2: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073769060);

    pub const F5R1: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073769064);

    pub const F5R2: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073769068);

    pub const F6R1: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073769072);

    pub const F6R2: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073769076);

    pub const F7R1: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073769080);

    pub const F7R2: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073769084);

    pub const F8R1: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073769088);

    pub const F8R2: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073769092);

    pub const F9R1: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073769096);

    pub const F9R2: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073769100);

    pub const F10R1: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073769104);

    pub const F10R2: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073769108);

    pub const F11R1: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073769112);

    pub const F11R2: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073769116);

    pub const F12R1: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073769120);

    pub const F12R2: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073769124);

    pub const F13R1: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073769128);

    pub const F13R2: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073769132);

    pub const F14R1: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073769136);

    pub const F14R2: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073769140);

    pub const F15R1: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073769144);

    pub const F15R2: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073769148);

    pub const F16R1: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073769152);

    pub const F16R2: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073769156);

    pub const F17R1: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073769160);

    pub const F17R2: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073769164);

    pub const F18R1: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073769168);

    pub const F18R2: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073769172);

    pub const F19R1: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073769176);

    pub const F19R2: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073769180);

    pub const F20R1: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073769184);

    pub const F20R2: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073769188);

    pub const F21R1: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073769192);

    pub const F21R2: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073769196);

    pub const F22R1: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073769200);

    pub const F22R2: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073769204);

    pub const F23R1: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073769208);

    pub const F23R2: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073769212);

    pub const F24R1: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073769216);

    pub const F24R2: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073769220);

    pub const F25R1: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073769224);

    pub const F25R2: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073769228);

    pub const F26R1: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073769232);

    pub const F26R2: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073769236);

    pub const F27R1: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073769240);

    pub const F27R2: *volatile packed struct(u32) {
        FB0: u1,
        FB1: u1,
        FB2: u1,
        FB3: u1,
        FB4: u1,
        FB5: u1,
        FB6: u1,
        FB7: u1,
        FB8: u1,
        FB9: u1,
        FB10: u1,
        FB11: u1,
        FB12: u1,
        FB13: u1,
        FB14: u1,
        FB15: u1,
        FB16: u1,
        FB17: u1,
        FB18: u1,
        FB19: u1,
        FB20: u1,
        FB21: u1,
        FB22: u1,
        FB23: u1,
        FB24: u1,
        FB25: u1,
        FB26: u1,
        FB27: u1,
        FB28: u1,
        FB29: u1,
        FB30: u1,
        FB31: u1,
    } = @ptrFromInt(1073769244);
};

pub const FLASH = struct {
    pub const ACR: *volatile packed struct(u32) {
        LATENCY: u3,
        __reserved__1215: u5,
        PRFTEN: u1,
        ICEN: u1,
        DCEN: u1,
        ICRST: u1,
        DCRST: u1,
        __reserved__1216: u19,
    } = @ptrFromInt(1073888256);

    pub const KEYR: *volatile packed struct(u32) {
        KEY: u32,
    } = @ptrFromInt(1073888260);

    pub const OPTKEYR: *volatile packed struct(u32) {
        OPTKEY: u32,
    } = @ptrFromInt(1073888264);

    pub const SR: *volatile packed struct(u32) {
        EOP: u1,
        OPERR: u1,
        __reserved__1217: u2,
        WRPERR: u1,
        PGAERR: u1,
        PGPERR: u1,
        PGSERR: u1,
        __reserved__1218: u8,
        BSY: u1,
        __reserved__1219: u15,
    } = @ptrFromInt(1073888268);

    pub const CR: *volatile packed struct(u32) {
        PG: u1,
        SER: u1,
        MER: u1,
        SNB: u4,
        __reserved__1220: u1,
        PSIZE: u2,
        __reserved__1221: u6,
        STRT: u1,
        __reserved__1222: u7,
        EOPIE: u1,
        ERRIE: u1,
        __reserved__1223: u5,
        LOCK: u1,
    } = @ptrFromInt(1073888272);

    pub const OPTCR: *volatile packed struct(u32) {
        OPTLOCK: u1,
        OPTSTRT: u1,
        BOR_LEV: u2,
        __reserved__1224: u1,
        WDG_SW: u1,
        nRST_STOP: u1,
        nRST_STDBY: u1,
        RDP: u8,
        nWRP: u12,
        __reserved__1225: u4,
    } = @ptrFromInt(1073888276);
};

pub const EXTI = struct {
    pub const IMR: *volatile packed struct(u32) {
        MR0: u1,
        MR1: u1,
        MR2: u1,
        MR3: u1,
        MR4: u1,
        MR5: u1,
        MR6: u1,
        MR7: u1,
        MR8: u1,
        MR9: u1,
        MR10: u1,
        MR11: u1,
        MR12: u1,
        MR13: u1,
        MR14: u1,
        MR15: u1,
        MR16: u1,
        MR17: u1,
        MR18: u1,
        MR19: u1,
        MR20: u1,
        MR21: u1,
        MR22: u1,
        __reserved__1226: u9,
    } = @ptrFromInt(1073822720);

    pub const EMR: *volatile packed struct(u32) {
        MR0: u1,
        MR1: u1,
        MR2: u1,
        MR3: u1,
        MR4: u1,
        MR5: u1,
        MR6: u1,
        MR7: u1,
        MR8: u1,
        MR9: u1,
        MR10: u1,
        MR11: u1,
        MR12: u1,
        MR13: u1,
        MR14: u1,
        MR15: u1,
        MR16: u1,
        MR17: u1,
        MR18: u1,
        MR19: u1,
        MR20: u1,
        MR21: u1,
        MR22: u1,
        __reserved__1227: u9,
    } = @ptrFromInt(1073822724);

    pub const RTSR: *volatile packed struct(u32) {
        TR0: u1,
        TR1: u1,
        TR2: u1,
        TR3: u1,
        TR4: u1,
        TR5: u1,
        TR6: u1,
        TR7: u1,
        TR8: u1,
        TR9: u1,
        TR10: u1,
        TR11: u1,
        TR12: u1,
        TR13: u1,
        TR14: u1,
        TR15: u1,
        TR16: u1,
        TR17: u1,
        TR18: u1,
        TR19: u1,
        TR20: u1,
        TR21: u1,
        TR22: u1,
        __reserved__1228: u9,
    } = @ptrFromInt(1073822728);

    pub const FTSR: *volatile packed struct(u32) {
        TR0: u1,
        TR1: u1,
        TR2: u1,
        TR3: u1,
        TR4: u1,
        TR5: u1,
        TR6: u1,
        TR7: u1,
        TR8: u1,
        TR9: u1,
        TR10: u1,
        TR11: u1,
        TR12: u1,
        TR13: u1,
        TR14: u1,
        TR15: u1,
        TR16: u1,
        TR17: u1,
        TR18: u1,
        TR19: u1,
        TR20: u1,
        TR21: u1,
        TR22: u1,
        __reserved__1229: u9,
    } = @ptrFromInt(1073822732);

    pub const SWIER: *volatile packed struct(u32) {
        SWIER0: u1,
        SWIER1: u1,
        SWIER2: u1,
        SWIER3: u1,
        SWIER4: u1,
        SWIER5: u1,
        SWIER6: u1,
        SWIER7: u1,
        SWIER8: u1,
        SWIER9: u1,
        SWIER10: u1,
        SWIER11: u1,
        SWIER12: u1,
        SWIER13: u1,
        SWIER14: u1,
        SWIER15: u1,
        SWIER16: u1,
        SWIER17: u1,
        SWIER18: u1,
        SWIER19: u1,
        SWIER20: u1,
        SWIER21: u1,
        SWIER22: u1,
        __reserved__1230: u9,
    } = @ptrFromInt(1073822736);

    pub const PR: *volatile packed struct(u32) {
        PR0: u1,
        PR1: u1,
        PR2: u1,
        PR3: u1,
        PR4: u1,
        PR5: u1,
        PR6: u1,
        PR7: u1,
        PR8: u1,
        PR9: u1,
        PR10: u1,
        PR11: u1,
        PR12: u1,
        PR13: u1,
        PR14: u1,
        PR15: u1,
        PR16: u1,
        PR17: u1,
        PR18: u1,
        PR19: u1,
        PR20: u1,
        PR21: u1,
        PR22: u1,
        __reserved__1231: u9,
    } = @ptrFromInt(1073822740);
};

pub const OTG_HS_GLOBAL = struct {
    pub const OTG_HS_GOTGCTL: *volatile packed struct(u32) {
        SRQSCS: u1,
        SRQ: u1,
        __reserved__1232: u6,
        HNGSCS: u1,
        HNPRQ: u1,
        HSHNPEN: u1,
        DHNPEN: u1,
        __reserved__1233: u4,
        CIDSTS: u1,
        DBCT: u1,
        ASVLD: u1,
        BSVLD: u1,
        __reserved__1234: u12,
    } = @ptrFromInt(1074003968);

    pub const OTG_HS_GOTGINT: *volatile packed struct(u32) {
        __reserved__1235: u2,
        SEDET: u1,
        __reserved__1236: u5,
        SRSSCHG: u1,
        HNSSCHG: u1,
        __reserved__1237: u7,
        HNGDET: u1,
        ADTOCHG: u1,
        DBCDNE: u1,
        __reserved__1238: u12,
    } = @ptrFromInt(1074003972);

    pub const OTG_HS_GAHBCFG: *volatile packed struct(u32) {
        GINT: u1,
        HBSTLEN: u4,
        DMAEN: u1,
        __reserved__1239: u1,
        TXFELVL: u1,
        PTXFELVL: u1,
        __reserved__1240: u23,
    } = @ptrFromInt(1074003976);

    pub const OTG_HS_GUSBCFG: *volatile packed struct(u32) {
        TOCAL: u3,
        __reserved__1241: u3,
        PHYSEL: u1,
        __reserved__1242: u1,
        SRPCAP: u1,
        HNPCAP: u1,
        TRDT: u4,
        __reserved__1243: u1,
        PHYLPCS: u1,
        __reserved__1244: u1,
        ULPIFSLS: u1,
        ULPIAR: u1,
        ULPICSM: u1,
        ULPIEVBUSD: u1,
        ULPIEVBUSI: u1,
        TSDPS: u1,
        PCCI: u1,
        PTCI: u1,
        ULPIIPD: u1,
        __reserved__1245: u3,
        FHMOD: u1,
        FDMOD: u1,
        CTXPKT: u1,
    } = @ptrFromInt(1074003980);

    pub const OTG_HS_GRSTCTL: *volatile packed struct(u32) {
        CSRST: u1,
        HSRST: u1,
        FCRST: u1,
        __reserved__1246: u1,
        RXFFLSH: u1,
        TXFFLSH: u1,
        TXFNUM: u5,
        __reserved__1247: u19,
        DMAREQ: u1,
        AHBIDL: u1,
    } = @ptrFromInt(1074003984);

    pub const OTG_HS_GINTSTS: *volatile packed struct(u32) {
        CMOD: u1,
        MMIS: u1,
        OTGINT: u1,
        SOF: u1,
        RXFLVL: u1,
        NPTXFE: u1,
        GINAKEFF: u1,
        BOUTNAKEFF: u1,
        __reserved__1248: u2,
        ESUSP: u1,
        USBSUSP: u1,
        USBRST: u1,
        ENUMDNE: u1,
        ISOODRP: u1,
        EOPF: u1,
        __reserved__1249: u2,
        IEPINT: u1,
        OEPINT: u1,
        IISOIXFR: u1,
        PXFR_INCOMPISOOUT: u1,
        DATAFSUSP: u1,
        __reserved__1250: u1,
        HPRTINT: u1,
        HCINT: u1,
        PTXFE: u1,
        __reserved__1251: u1,
        CIDSCHG: u1,
        DISCINT: u1,
        SRQINT: u1,
        WKUINT: u1,
    } = @ptrFromInt(1074003988);

    pub const OTG_HS_GINTMSK: *volatile packed struct(u32) {
        __reserved__1252: u1,
        MMISM: u1,
        OTGINT: u1,
        SOFM: u1,
        RXFLVLM: u1,
        NPTXFEM: u1,
        GINAKEFFM: u1,
        GONAKEFFM: u1,
        __reserved__1253: u2,
        ESUSPM: u1,
        USBSUSPM: u1,
        USBRST: u1,
        ENUMDNEM: u1,
        ISOODRPM: u1,
        EOPFM: u1,
        __reserved__1254: u1,
        EPMISM: u1,
        IEPINT: u1,
        OEPINT: u1,
        IISOIXFRM: u1,
        PXFRM_IISOOXFRM: u1,
        FSUSPM: u1,
        __reserved__1255: u1,
        PRTIM: u1,
        HCIM: u1,
        PTXFEM: u1,
        __reserved__1256: u1,
        CIDSCHGM: u1,
        DISCINT: u1,
        SRQIM: u1,
        WUIM: u1,
    } = @ptrFromInt(1074003992);

    pub const OTG_HS_GRXSTSR_Host: *volatile packed struct(u32) {
        CHNUM: u4,
        BCNT: u11,
        DPID: u2,
        PKTSTS: u4,
        __reserved__1257: u11,
    } = @ptrFromInt(1074003996);

    pub const OTG_HS_GRXSTSP_Host: *volatile packed struct(u32) {
        CHNUM: u4,
        BCNT: u11,
        DPID: u2,
        PKTSTS: u4,
        __reserved__1258: u11,
    } = @ptrFromInt(1074004000);

    pub const OTG_HS_GRXFSIZ: *volatile packed struct(u32) {
        RXFD: u16,
        __reserved__1259: u16,
    } = @ptrFromInt(1074004004);

    pub const OTG_HS_GNPTXFSIZ_Host: *volatile packed struct(u32) {
        NPTXFSA: u16,
        NPTXFD: u16,
    } = @ptrFromInt(1074004008);

    pub const OTG_HS_TX0FSIZ_Peripheral: *volatile packed struct(u32) {
        TX0FSA: u16,
        TX0FD: u16,
    } = @ptrFromInt(1074004008);

    pub const OTG_HS_GNPTXSTS: *volatile packed struct(u32) {
        NPTXFSAV: u16,
        NPTQXSAV: u8,
        NPTXQTOP: u7,
        __reserved__1260: u1,
    } = @ptrFromInt(1074004012);

    pub const OTG_HS_GCCFG: *volatile packed struct(u32) {
        __reserved__1261: u16,
        PWRDWN: u1,
        I2CPADEN: u1,
        VBUSASEN: u1,
        VBUSBSEN: u1,
        SOFOUTEN: u1,
        NOVBUSSENS: u1,
        __reserved__1262: u10,
    } = @ptrFromInt(1074004024);

    pub const OTG_HS_CID: *volatile packed struct(u32) {
        PRODUCT_ID: u32,
    } = @ptrFromInt(1074004028);

    pub const OTG_HS_HPTXFSIZ: *volatile packed struct(u32) {
        PTXSA: u16,
        PTXFD: u16,
    } = @ptrFromInt(1074004224);

    pub const OTG_HS_DIEPTXF1: *volatile packed struct(u32) {
        INEPTXSA: u16,
        INEPTXFD: u16,
    } = @ptrFromInt(1074004228);

    pub const OTG_HS_DIEPTXF2: *volatile packed struct(u32) {
        INEPTXSA: u16,
        INEPTXFD: u16,
    } = @ptrFromInt(1074004232);

    pub const OTG_HS_DIEPTXF3: *volatile packed struct(u32) {
        INEPTXSA: u16,
        INEPTXFD: u16,
    } = @ptrFromInt(1074004252);

    pub const OTG_HS_DIEPTXF4: *volatile packed struct(u32) {
        INEPTXSA: u16,
        INEPTXFD: u16,
    } = @ptrFromInt(1074004256);

    pub const OTG_HS_DIEPTXF5: *volatile packed struct(u32) {
        INEPTXSA: u16,
        INEPTXFD: u16,
    } = @ptrFromInt(1074004260);

    pub const OTG_HS_DIEPTXF6: *volatile packed struct(u32) {
        INEPTXSA: u16,
        INEPTXFD: u16,
    } = @ptrFromInt(1074004264);

    pub const OTG_HS_DIEPTXF7: *volatile packed struct(u32) {
        INEPTXSA: u16,
        INEPTXFD: u16,
    } = @ptrFromInt(1074004268);

    pub const OTG_HS_GRXSTSR_Peripheral: *volatile packed struct(u32) {
        EPNUM: u4,
        BCNT: u11,
        DPID: u2,
        PKTSTS: u4,
        FRMNUM: u4,
        __reserved__1263: u7,
    } = @ptrFromInt(1074003996);

    pub const OTG_HS_GRXSTSP_Peripheral: *volatile packed struct(u32) {
        EPNUM: u4,
        BCNT: u11,
        DPID: u2,
        PKTSTS: u4,
        FRMNUM: u4,
        __reserved__1264: u7,
    } = @ptrFromInt(1074004000);
};

pub const OTG_HS_HOST = struct {
    pub const OTG_HS_HCFG: *volatile packed struct(u32) {
        FSLSPCS: u2,
        FSLSS: u1,
        __reserved__1265: u29,
    } = @ptrFromInt(1074004992);

    pub const OTG_HS_HFIR: *volatile packed struct(u32) {
        FRIVL: u16,
        RLDCTRL: u1,
        __reserved__1266: u15,
    } = @ptrFromInt(1074004996);

    pub const OTG_HS_HFNUM: *volatile packed struct(u32) {
        FRNUM: u16,
        FTREM: u16,
    } = @ptrFromInt(1074005000);

    pub const OTG_HS_HPTXSTS: *volatile packed struct(u32) {
        PTXFSAVL: u16,
        PTXQSAV: u8,
        PTXQTOP: u8,
    } = @ptrFromInt(1074005008);

    pub const OTG_HS_HAINT: *volatile packed struct(u32) {
        HAINT: u16,
        __reserved__1267: u16,
    } = @ptrFromInt(1074005012);

    pub const OTG_HS_HAINTMSK: *volatile packed struct(u32) {
        HAINTM: u16,
        __reserved__1268: u16,
    } = @ptrFromInt(1074005016);

    pub const OTG_HS_HPRT: *volatile packed struct(u32) {
        PCSTS: u1,
        PCDET: u1,
        PENA: u1,
        PENCHNG: u1,
        POCA: u1,
        POCCHNG: u1,
        PRES: u1,
        PSUSP: u1,
        PRST: u1,
        __reserved__1269: u1,
        PLSTS: u2,
        PPWR: u1,
        PTCTL: u4,
        PSPD: u2,
        __reserved__1270: u13,
    } = @ptrFromInt(1074005056);

    pub const OTG_HS_HCCHAR0: *volatile packed struct(u32) {
        MPSIZ: u11,
        EPNUM: u4,
        EPDIR: u1,
        __reserved__1271: u1,
        LSDEV: u1,
        EPTYP: u2,
        MCNT: u2,
        DAD: u7,
        ODDFRM: u1,
        CHDIS: u1,
        CHENA: u1,
    } = @ptrFromInt(1074005248);

    pub const OTG_HS_HCCHAR1: *volatile packed struct(u32) {
        MPSIZ: u11,
        EPNUM: u4,
        EPDIR: u1,
        __reserved__1272: u1,
        LSDEV: u1,
        EPTYP: u2,
        MCNT: u2,
        DAD: u7,
        ODDFRM: u1,
        CHDIS: u1,
        CHENA: u1,
    } = @ptrFromInt(1074005280);

    pub const OTG_HS_HCCHAR2: *volatile packed struct(u32) {
        MPSIZ: u11,
        EPNUM: u4,
        EPDIR: u1,
        __reserved__1273: u1,
        LSDEV: u1,
        EPTYP: u2,
        MCNT: u2,
        DAD: u7,
        ODDFRM: u1,
        CHDIS: u1,
        CHENA: u1,
    } = @ptrFromInt(1074005312);

    pub const OTG_HS_HCCHAR3: *volatile packed struct(u32) {
        MPSIZ: u11,
        EPNUM: u4,
        EPDIR: u1,
        __reserved__1274: u1,
        LSDEV: u1,
        EPTYP: u2,
        MCNT: u2,
        DAD: u7,
        ODDFRM: u1,
        CHDIS: u1,
        CHENA: u1,
    } = @ptrFromInt(1074005344);

    pub const OTG_HS_HCCHAR4: *volatile packed struct(u32) {
        MPSIZ: u11,
        EPNUM: u4,
        EPDIR: u1,
        __reserved__1275: u1,
        LSDEV: u1,
        EPTYP: u2,
        MCNT: u2,
        DAD: u7,
        ODDFRM: u1,
        CHDIS: u1,
        CHENA: u1,
    } = @ptrFromInt(1074005376);

    pub const OTG_HS_HCCHAR5: *volatile packed struct(u32) {
        MPSIZ: u11,
        EPNUM: u4,
        EPDIR: u1,
        __reserved__1276: u1,
        LSDEV: u1,
        EPTYP: u2,
        MCNT: u2,
        DAD: u7,
        ODDFRM: u1,
        CHDIS: u1,
        CHENA: u1,
    } = @ptrFromInt(1074005408);

    pub const OTG_HS_HCCHAR6: *volatile packed struct(u32) {
        MPSIZ: u11,
        EPNUM: u4,
        EPDIR: u1,
        __reserved__1277: u1,
        LSDEV: u1,
        EPTYP: u2,
        MCNT: u2,
        DAD: u7,
        ODDFRM: u1,
        CHDIS: u1,
        CHENA: u1,
    } = @ptrFromInt(1074005440);

    pub const OTG_HS_HCCHAR7: *volatile packed struct(u32) {
        MPSIZ: u11,
        EPNUM: u4,
        EPDIR: u1,
        __reserved__1278: u1,
        LSDEV: u1,
        EPTYP: u2,
        MCNT: u2,
        DAD: u7,
        ODDFRM: u1,
        CHDIS: u1,
        CHENA: u1,
    } = @ptrFromInt(1074005472);

    pub const OTG_HS_HCCHAR8: *volatile packed struct(u32) {
        MPSIZ: u11,
        EPNUM: u4,
        EPDIR: u1,
        __reserved__1279: u1,
        LSDEV: u1,
        EPTYP: u2,
        MCNT: u2,
        DAD: u7,
        ODDFRM: u1,
        CHDIS: u1,
        CHENA: u1,
    } = @ptrFromInt(1074005504);

    pub const OTG_HS_HCCHAR9: *volatile packed struct(u32) {
        MPSIZ: u11,
        EPNUM: u4,
        EPDIR: u1,
        __reserved__1280: u1,
        LSDEV: u1,
        EPTYP: u2,
        MCNT: u2,
        DAD: u7,
        ODDFRM: u1,
        CHDIS: u1,
        CHENA: u1,
    } = @ptrFromInt(1074005536);

    pub const OTG_HS_HCCHAR10: *volatile packed struct(u32) {
        MPSIZ: u11,
        EPNUM: u4,
        EPDIR: u1,
        __reserved__1281: u1,
        LSDEV: u1,
        EPTYP: u2,
        MCNT: u2,
        DAD: u7,
        ODDFRM: u1,
        CHDIS: u1,
        CHENA: u1,
    } = @ptrFromInt(1074005568);

    pub const OTG_HS_HCCHAR11: *volatile packed struct(u32) {
        MPSIZ: u11,
        EPNUM: u4,
        EPDIR: u1,
        __reserved__1282: u1,
        LSDEV: u1,
        EPTYP: u2,
        MCNT: u2,
        DAD: u7,
        ODDFRM: u1,
        CHDIS: u1,
        CHENA: u1,
    } = @ptrFromInt(1074005600);

    pub const OTG_HS_HCCHAR12: *volatile packed struct(u32) {
        MPSIZ: u11,
        EPNUM: u4,
        EPDIR: u1,
        __reserved__1283: u1,
        LSDEV: u1,
        EPTYP: u2,
        MCNT: u2,
        DAD: u7,
        ODDFRM: u1,
        CHDIS: u1,
        CHENA: u1,
    } = @ptrFromInt(1074005632);

    pub const OTG_HS_HCCHAR13: *volatile packed struct(u32) {
        MPSIZ: u11,
        EPNUM: u4,
        EPDIR: u1,
        __reserved__1284: u1,
        LSDEV: u1,
        EPTYP: u2,
        MCNT: u2,
        DAD: u7,
        ODDFRM: u1,
        CHDIS: u1,
        CHENA: u1,
    } = @ptrFromInt(1074005664);

    pub const OTG_HS_HCCHAR14: *volatile packed struct(u32) {
        MPSIZ: u11,
        EPNUM: u4,
        EPDIR: u1,
        __reserved__1285: u1,
        LSDEV: u1,
        EPTYP: u2,
        MCNT: u2,
        DAD: u7,
        ODDFRM: u1,
        CHDIS: u1,
        CHENA: u1,
    } = @ptrFromInt(1074005696);

    pub const OTG_HS_HCCHAR15: *volatile packed struct(u32) {
        MPSIZ: u11,
        EPNUM: u4,
        EPDIR: u1,
        __reserved__1286: u1,
        LSDEV: u1,
        EPTYP: u2,
        MCNT: u2,
        DAD: u7,
        ODDFRM: u1,
        CHDIS: u1,
        CHENA: u1,
    } = @ptrFromInt(1074005728);

    pub const OTG_HS_HCSPLT0: *volatile packed struct(u32) {
        PRTADDR: u7,
        HUBADDR: u7,
        XACTPOS: u2,
        COMPLSPLT: u1,
        __reserved__1287: u14,
        SPLITEN: u1,
    } = @ptrFromInt(1074005252);

    pub const OTG_HS_HCSPLT1: *volatile packed struct(u32) {
        PRTADDR: u7,
        HUBADDR: u7,
        XACTPOS: u2,
        COMPLSPLT: u1,
        __reserved__1288: u14,
        SPLITEN: u1,
    } = @ptrFromInt(1074005284);

    pub const OTG_HS_HCSPLT2: *volatile packed struct(u32) {
        PRTADDR: u7,
        HUBADDR: u7,
        XACTPOS: u2,
        COMPLSPLT: u1,
        __reserved__1289: u14,
        SPLITEN: u1,
    } = @ptrFromInt(1074005316);

    pub const OTG_HS_HCSPLT3: *volatile packed struct(u32) {
        PRTADDR: u7,
        HUBADDR: u7,
        XACTPOS: u2,
        COMPLSPLT: u1,
        __reserved__1290: u14,
        SPLITEN: u1,
    } = @ptrFromInt(1074005348);

    pub const OTG_HS_HCSPLT4: *volatile packed struct(u32) {
        PRTADDR: u7,
        HUBADDR: u7,
        XACTPOS: u2,
        COMPLSPLT: u1,
        __reserved__1291: u14,
        SPLITEN: u1,
    } = @ptrFromInt(1074005380);

    pub const OTG_HS_HCSPLT5: *volatile packed struct(u32) {
        PRTADDR: u7,
        HUBADDR: u7,
        XACTPOS: u2,
        COMPLSPLT: u1,
        __reserved__1292: u14,
        SPLITEN: u1,
    } = @ptrFromInt(1074005412);

    pub const OTG_HS_HCSPLT6: *volatile packed struct(u32) {
        PRTADDR: u7,
        HUBADDR: u7,
        XACTPOS: u2,
        COMPLSPLT: u1,
        __reserved__1293: u14,
        SPLITEN: u1,
    } = @ptrFromInt(1074005444);

    pub const OTG_HS_HCSPLT7: *volatile packed struct(u32) {
        PRTADDR: u7,
        HUBADDR: u7,
        XACTPOS: u2,
        COMPLSPLT: u1,
        __reserved__1294: u14,
        SPLITEN: u1,
    } = @ptrFromInt(1074005476);

    pub const OTG_HS_HCSPLT8: *volatile packed struct(u32) {
        PRTADDR: u7,
        HUBADDR: u7,
        XACTPOS: u2,
        COMPLSPLT: u1,
        __reserved__1295: u14,
        SPLITEN: u1,
    } = @ptrFromInt(1074005508);

    pub const OTG_HS_HCSPLT9: *volatile packed struct(u32) {
        PRTADDR: u7,
        HUBADDR: u7,
        XACTPOS: u2,
        COMPLSPLT: u1,
        __reserved__1296: u14,
        SPLITEN: u1,
    } = @ptrFromInt(1074005540);

    pub const OTG_HS_HCSPLT10: *volatile packed struct(u32) {
        PRTADDR: u7,
        HUBADDR: u7,
        XACTPOS: u2,
        COMPLSPLT: u1,
        __reserved__1297: u14,
        SPLITEN: u1,
    } = @ptrFromInt(1074005572);

    pub const OTG_HS_HCSPLT11: *volatile packed struct(u32) {
        PRTADDR: u7,
        HUBADDR: u7,
        XACTPOS: u2,
        COMPLSPLT: u1,
        __reserved__1298: u14,
        SPLITEN: u1,
    } = @ptrFromInt(1074005604);

    pub const OTG_HS_HCSPLT12: *volatile packed struct(u32) {
        PRTADDR: u7,
        HUBADDR: u7,
        XACTPOS: u2,
        COMPLSPLT: u1,
        __reserved__1299: u14,
        SPLITEN: u1,
    } = @ptrFromInt(1074005636);

    pub const OTG_HS_HCSPLT13: *volatile packed struct(u32) {
        PRTADDR: u7,
        HUBADDR: u7,
        XACTPOS: u2,
        COMPLSPLT: u1,
        __reserved__1300: u14,
        SPLITEN: u1,
    } = @ptrFromInt(1074005668);

    pub const OTG_HS_HCSPLT14: *volatile packed struct(u32) {
        PRTADDR: u7,
        HUBADDR: u7,
        XACTPOS: u2,
        COMPLSPLT: u1,
        __reserved__1301: u14,
        SPLITEN: u1,
    } = @ptrFromInt(1074005700);

    pub const OTG_HS_HCSPLT15: *volatile packed struct(u32) {
        PRTADDR: u7,
        HUBADDR: u7,
        XACTPOS: u2,
        COMPLSPLT: u1,
        __reserved__1302: u14,
        SPLITEN: u1,
    } = @ptrFromInt(1074005732);

    pub const OTG_HS_HCINT0: *volatile packed struct(u32) {
        XFRC: u1,
        CHH: u1,
        __reserved__1303: u1,
        STALL: u1,
        NAK: u1,
        ACK: u1,
        __reserved__1304: u1,
        TXERR: u1,
        BBERR: u1,
        FRMOR: u1,
        DTERR: u1,
        __reserved__1305: u21,
    } = @ptrFromInt(1074005256);

    pub const OTG_HS_HCINT1: *volatile packed struct(u32) {
        XFRC: u1,
        CHH: u1,
        AHBERR: u1,
        STALL: u1,
        NAK: u1,
        ACK: u1,
        NYET: u1,
        TXERR: u1,
        BBERR: u1,
        FRMOR: u1,
        DTERR: u1,
        __reserved__1306: u21,
    } = @ptrFromInt(1074005288);

    pub const OTG_HS_HCINT2: *volatile packed struct(u32) {
        XFRC: u1,
        CHH: u1,
        AHBERR: u1,
        STALL: u1,
        NAK: u1,
        ACK: u1,
        NYET: u1,
        TXERR: u1,
        BBERR: u1,
        FRMOR: u1,
        DTERR: u1,
        __reserved__1307: u21,
    } = @ptrFromInt(1074005320);

    pub const OTG_HS_HCINT3: *volatile packed struct(u32) {
        XFRC: u1,
        CHH: u1,
        AHBERR: u1,
        STALL: u1,
        NAK: u1,
        ACK: u1,
        NYET: u1,
        TXERR: u1,
        BBERR: u1,
        FRMOR: u1,
        DTERR: u1,
        __reserved__1308: u21,
    } = @ptrFromInt(1074005352);

    pub const OTG_HS_HCINT4: *volatile packed struct(u32) {
        XFRC: u1,
        CHH: u1,
        AHBERR: u1,
        STALL: u1,
        NAK: u1,
        ACK: u1,
        NYET: u1,
        TXERR: u1,
        BBERR: u1,
        FRMOR: u1,
        DTERR: u1,
        __reserved__1309: u21,
    } = @ptrFromInt(1074005384);

    pub const OTG_HS_HCINT5: *volatile packed struct(u32) {
        XFRC: u1,
        CHH: u1,
        AHBERR: u1,
        STALL: u1,
        NAK: u1,
        ACK: u1,
        NYET: u1,
        TXERR: u1,
        BBERR: u1,
        FRMOR: u1,
        DTERR: u1,
        __reserved__1310: u21,
    } = @ptrFromInt(1074005416);

    pub const OTG_HS_HCINT6: *volatile packed struct(u32) {
        XFRC: u1,
        CHH: u1,
        AHBERR: u1,
        STALL: u1,
        NAK: u1,
        ACK: u1,
        NYET: u1,
        TXERR: u1,
        BBERR: u1,
        FRMOR: u1,
        DTERR: u1,
        __reserved__1311: u21,
    } = @ptrFromInt(1074005448);

    pub const OTG_HS_HCINT7: *volatile packed struct(u32) {
        XFRC: u1,
        CHH: u1,
        AHBERR: u1,
        STALL: u1,
        NAK: u1,
        ACK: u1,
        NYET: u1,
        TXERR: u1,
        BBERR: u1,
        FRMOR: u1,
        DTERR: u1,
        __reserved__1312: u21,
    } = @ptrFromInt(1074005480);

    pub const OTG_HS_HCINT8: *volatile packed struct(u32) {
        XFRC: u1,
        CHH: u1,
        AHBERR: u1,
        STALL: u1,
        NAK: u1,
        ACK: u1,
        NYET: u1,
        TXERR: u1,
        BBERR: u1,
        FRMOR: u1,
        DTERR: u1,
        __reserved__1313: u21,
    } = @ptrFromInt(1074005512);

    pub const OTG_HS_HCINT9: *volatile packed struct(u32) {
        XFRC: u1,
        CHH: u1,
        AHBERR: u1,
        STALL: u1,
        NAK: u1,
        ACK: u1,
        NYET: u1,
        TXERR: u1,
        BBERR: u1,
        FRMOR: u1,
        DTERR: u1,
        __reserved__1314: u21,
    } = @ptrFromInt(1074005544);

    pub const OTG_HS_HCINT10: *volatile packed struct(u32) {
        XFRC: u1,
        CHH: u1,
        AHBERR: u1,
        STALL: u1,
        NAK: u1,
        ACK: u1,
        NYET: u1,
        TXERR: u1,
        BBERR: u1,
        FRMOR: u1,
        DTERR: u1,
        __reserved__1315: u21,
    } = @ptrFromInt(1074005576);

    pub const OTG_HS_HCINT11: *volatile packed struct(u32) {
        XFRC: u1,
        CHH: u1,
        AHBERR: u1,
        STALL: u1,
        NAK: u1,
        ACK: u1,
        NYET: u1,
        TXERR: u1,
        BBERR: u1,
        FRMOR: u1,
        DTERR: u1,
        __reserved__1316: u21,
    } = @ptrFromInt(1074005608);

    pub const OTG_HS_HCINT12: *volatile packed struct(u32) {
        XFRC: u1,
        CHH: u1,
        AHBERR: u1,
        STALL: u1,
        NAK: u1,
        ACK: u1,
        NYET: u1,
        TXERR: u1,
        BBERR: u1,
        FRMOR: u1,
        DTERR: u1,
        __reserved__1317: u21,
    } = @ptrFromInt(1074005640);

    pub const OTG_HS_HCINT13: *volatile packed struct(u32) {
        XFRC: u1,
        CHH: u1,
        AHBERR: u1,
        STALL: u1,
        NAK: u1,
        ACK: u1,
        NYET: u1,
        TXERR: u1,
        BBERR: u1,
        FRMOR: u1,
        DTERR: u1,
        __reserved__1318: u21,
    } = @ptrFromInt(1074005672);

    pub const OTG_HS_HCINT14: *volatile packed struct(u32) {
        XFRC: u1,
        CHH: u1,
        AHBERR: u1,
        STALL: u1,
        NAK: u1,
        ACK: u1,
        NYET: u1,
        TXERR: u1,
        BBERR: u1,
        FRMOR: u1,
        DTERR: u1,
        __reserved__1319: u21,
    } = @ptrFromInt(1074005704);

    pub const OTG_HS_HCINT15: *volatile packed struct(u32) {
        XFRC: u1,
        CHH: u1,
        AHBERR: u1,
        STALL: u1,
        NAK: u1,
        ACK: u1,
        NYET: u1,
        TXERR: u1,
        BBERR: u1,
        FRMOR: u1,
        DTERR: u1,
        __reserved__1320: u21,
    } = @ptrFromInt(1074005736);

    pub const OTG_HS_HCINTMSK0: *volatile packed struct(u32) {
        XFRCM: u1,
        CHHM: u1,
        AHBERRM: u1,
        STALLM: u1,
        NAKM: u1,
        ACKM: u1,
        NYET: u1,
        TXERRM: u1,
        BBERRM: u1,
        FRMORM: u1,
        DTERRM: u1,
        __reserved__1321: u21,
    } = @ptrFromInt(1074005260);

    pub const OTG_HS_HCINTMSK1: *volatile packed struct(u32) {
        XFRCM: u1,
        CHHM: u1,
        AHBERRM: u1,
        STALLM: u1,
        NAKM: u1,
        ACKM: u1,
        NYET: u1,
        TXERRM: u1,
        BBERRM: u1,
        FRMORM: u1,
        DTERRM: u1,
        __reserved__1322: u21,
    } = @ptrFromInt(1074005292);

    pub const OTG_HS_HCINTMSK2: *volatile packed struct(u32) {
        XFRCM: u1,
        CHHM: u1,
        AHBERRM: u1,
        STALLM: u1,
        NAKM: u1,
        ACKM: u1,
        NYET: u1,
        TXERRM: u1,
        BBERRM: u1,
        FRMORM: u1,
        DTERRM: u1,
        __reserved__1323: u21,
    } = @ptrFromInt(1074005324);

    pub const OTG_HS_HCINTMSK3: *volatile packed struct(u32) {
        XFRCM: u1,
        CHHM: u1,
        AHBERRM: u1,
        STALLM: u1,
        NAKM: u1,
        ACKM: u1,
        NYET: u1,
        TXERRM: u1,
        BBERRM: u1,
        FRMORM: u1,
        DTERRM: u1,
        __reserved__1324: u21,
    } = @ptrFromInt(1074005356);

    pub const OTG_HS_HCINTMSK4: *volatile packed struct(u32) {
        XFRCM: u1,
        CHHM: u1,
        AHBERRM: u1,
        STALLM: u1,
        NAKM: u1,
        ACKM: u1,
        NYET: u1,
        TXERRM: u1,
        BBERRM: u1,
        FRMORM: u1,
        DTERRM: u1,
        __reserved__1325: u21,
    } = @ptrFromInt(1074005388);

    pub const OTG_HS_HCINTMSK5: *volatile packed struct(u32) {
        XFRCM: u1,
        CHHM: u1,
        AHBERRM: u1,
        STALLM: u1,
        NAKM: u1,
        ACKM: u1,
        NYET: u1,
        TXERRM: u1,
        BBERRM: u1,
        FRMORM: u1,
        DTERRM: u1,
        __reserved__1326: u21,
    } = @ptrFromInt(1074005420);

    pub const OTG_HS_HCINTMSK6: *volatile packed struct(u32) {
        XFRCM: u1,
        CHHM: u1,
        AHBERRM: u1,
        STALLM: u1,
        NAKM: u1,
        ACKM: u1,
        NYET: u1,
        TXERRM: u1,
        BBERRM: u1,
        FRMORM: u1,
        DTERRM: u1,
        __reserved__1327: u21,
    } = @ptrFromInt(1074005452);

    pub const OTG_HS_HCINTMSK7: *volatile packed struct(u32) {
        XFRCM: u1,
        CHHM: u1,
        AHBERRM: u1,
        STALLM: u1,
        NAKM: u1,
        ACKM: u1,
        NYET: u1,
        TXERRM: u1,
        BBERRM: u1,
        FRMORM: u1,
        DTERRM: u1,
        __reserved__1328: u21,
    } = @ptrFromInt(1074005484);

    pub const OTG_HS_HCINTMSK8: *volatile packed struct(u32) {
        XFRCM: u1,
        CHHM: u1,
        AHBERRM: u1,
        STALLM: u1,
        NAKM: u1,
        ACKM: u1,
        NYET: u1,
        TXERRM: u1,
        BBERRM: u1,
        FRMORM: u1,
        DTERRM: u1,
        __reserved__1329: u21,
    } = @ptrFromInt(1074005516);

    pub const OTG_HS_HCINTMSK9: *volatile packed struct(u32) {
        XFRCM: u1,
        CHHM: u1,
        AHBERRM: u1,
        STALLM: u1,
        NAKM: u1,
        ACKM: u1,
        NYET: u1,
        TXERRM: u1,
        BBERRM: u1,
        FRMORM: u1,
        DTERRM: u1,
        __reserved__1330: u21,
    } = @ptrFromInt(1074005548);

    pub const OTG_HS_HCINTMSK10: *volatile packed struct(u32) {
        XFRCM: u1,
        CHHM: u1,
        AHBERRM: u1,
        STALLM: u1,
        NAKM: u1,
        ACKM: u1,
        NYET: u1,
        TXERRM: u1,
        BBERRM: u1,
        FRMORM: u1,
        DTERRM: u1,
        __reserved__1331: u21,
    } = @ptrFromInt(1074005580);

    pub const OTG_HS_HCINTMSK11: *volatile packed struct(u32) {
        XFRCM: u1,
        CHHM: u1,
        AHBERRM: u1,
        STALLM: u1,
        NAKM: u1,
        ACKM: u1,
        NYET: u1,
        TXERRM: u1,
        BBERRM: u1,
        FRMORM: u1,
        DTERRM: u1,
        __reserved__1332: u21,
    } = @ptrFromInt(1074005612);

    pub const OTG_HS_HCINTMSK12: *volatile packed struct(u32) {
        XFRCM: u1,
        CHHM: u1,
        AHBERRM: u1,
        STALLM: u1,
        NAKM: u1,
        ACKM: u1,
        NYET: u1,
        TXERRM: u1,
        BBERRM: u1,
        FRMORM: u1,
        DTERRM: u1,
        __reserved__1333: u21,
    } = @ptrFromInt(1074005644);

    pub const OTG_HS_HCINTMSK13: *volatile packed struct(u32) {
        XFRCM: u1,
        CHHM: u1,
        AHBERRM: u1,
        STALLM: u1,
        NAKM: u1,
        ACKM: u1,
        NYET: u1,
        TXERRM: u1,
        BBERRM: u1,
        FRMORM: u1,
        DTERRM: u1,
        __reserved__1334: u21,
    } = @ptrFromInt(1074005676);

    pub const OTG_HS_HCINTMSK14: *volatile packed struct(u32) {
        XFRCM: u1,
        CHHM: u1,
        AHBERRM: u1,
        STALLM: u1,
        NAKM: u1,
        ACKM: u1,
        NYET: u1,
        TXERRM: u1,
        BBERRM: u1,
        FRMORM: u1,
        DTERRM: u1,
        __reserved__1335: u21,
    } = @ptrFromInt(1074005708);

    pub const OTG_HS_HCINTMSK15: *volatile packed struct(u32) {
        XFRCM: u1,
        CHHM: u1,
        AHBERRM: u1,
        STALLM: u1,
        NAKM: u1,
        ACKM: u1,
        NYET: u1,
        TXERRM: u1,
        BBERRM: u1,
        FRMORM: u1,
        DTERRM: u1,
        __reserved__1336: u21,
    } = @ptrFromInt(1074005740);

    pub const OTG_HS_HCTSIZ0: *volatile packed struct(u32) {
        XFRSIZ: u19,
        PKTCNT: u10,
        DPID: u2,
        __reserved__1337: u1,
    } = @ptrFromInt(1074005264);

    pub const OTG_HS_HCTSIZ1: *volatile packed struct(u32) {
        XFRSIZ: u19,
        PKTCNT: u10,
        DPID: u2,
        __reserved__1338: u1,
    } = @ptrFromInt(1074005296);

    pub const OTG_HS_HCTSIZ2: *volatile packed struct(u32) {
        XFRSIZ: u19,
        PKTCNT: u10,
        DPID: u2,
        __reserved__1339: u1,
    } = @ptrFromInt(1074005328);

    pub const OTG_HS_HCTSIZ3: *volatile packed struct(u32) {
        XFRSIZ: u19,
        PKTCNT: u10,
        DPID: u2,
        __reserved__1340: u1,
    } = @ptrFromInt(1074005360);

    pub const OTG_HS_HCTSIZ4: *volatile packed struct(u32) {
        XFRSIZ: u19,
        PKTCNT: u10,
        DPID: u2,
        __reserved__1341: u1,
    } = @ptrFromInt(1074005392);

    pub const OTG_HS_HCTSIZ5: *volatile packed struct(u32) {
        XFRSIZ: u19,
        PKTCNT: u10,
        DPID: u2,
        __reserved__1342: u1,
    } = @ptrFromInt(1074005424);

    pub const OTG_HS_HCTSIZ6: *volatile packed struct(u32) {
        XFRSIZ: u19,
        PKTCNT: u10,
        DPID: u2,
        __reserved__1343: u1,
    } = @ptrFromInt(1074005456);

    pub const OTG_HS_HCTSIZ7: *volatile packed struct(u32) {
        XFRSIZ: u19,
        PKTCNT: u10,
        DPID: u2,
        __reserved__1344: u1,
    } = @ptrFromInt(1074005488);

    pub const OTG_HS_HCTSIZ8: *volatile packed struct(u32) {
        XFRSIZ: u19,
        PKTCNT: u10,
        DPID: u2,
        __reserved__1345: u1,
    } = @ptrFromInt(1074005520);

    pub const OTG_HS_HCTSIZ9: *volatile packed struct(u32) {
        XFRSIZ: u19,
        PKTCNT: u10,
        DPID: u2,
        __reserved__1346: u1,
    } = @ptrFromInt(1074005552);

    pub const OTG_HS_HCTSIZ10: *volatile packed struct(u32) {
        XFRSIZ: u19,
        PKTCNT: u10,
        DPID: u2,
        __reserved__1347: u1,
    } = @ptrFromInt(1074005584);

    pub const OTG_HS_HCTSIZ11: *volatile packed struct(u32) {
        XFRSIZ: u19,
        PKTCNT: u10,
        DPID: u2,
        __reserved__1348: u1,
    } = @ptrFromInt(1074005616);

    pub const OTG_HS_HCTSIZ12: *volatile packed struct(u32) {
        XFRSIZ: u19,
        PKTCNT: u10,
        DPID: u2,
        __reserved__1349: u1,
    } = @ptrFromInt(1074005648);

    pub const OTG_HS_HCTSIZ13: *volatile packed struct(u32) {
        XFRSIZ: u19,
        PKTCNT: u10,
        DPID: u2,
        __reserved__1350: u1,
    } = @ptrFromInt(1074005680);

    pub const OTG_HS_HCTSIZ14: *volatile packed struct(u32) {
        XFRSIZ: u19,
        PKTCNT: u10,
        DPID: u2,
        __reserved__1351: u1,
    } = @ptrFromInt(1074005712);

    pub const OTG_HS_HCTSIZ15: *volatile packed struct(u32) {
        XFRSIZ: u19,
        PKTCNT: u10,
        DPID: u2,
        __reserved__1352: u1,
    } = @ptrFromInt(1074005744);

    pub const OTG_HS_HCDMA0: *volatile packed struct(u32) {
        DMAADDR: u32,
    } = @ptrFromInt(1074005268);

    pub const OTG_HS_HCDMA1: *volatile packed struct(u32) {
        DMAADDR: u32,
    } = @ptrFromInt(1074005300);

    pub const OTG_HS_HCDMA2: *volatile packed struct(u32) {
        DMAADDR: u32,
    } = @ptrFromInt(1074005332);

    pub const OTG_HS_HCDMA3: *volatile packed struct(u32) {
        DMAADDR: u32,
    } = @ptrFromInt(1074005364);

    pub const OTG_HS_HCDMA4: *volatile packed struct(u32) {
        DMAADDR: u32,
    } = @ptrFromInt(1074005396);

    pub const OTG_HS_HCDMA5: *volatile packed struct(u32) {
        DMAADDR: u32,
    } = @ptrFromInt(1074005428);

    pub const OTG_HS_HCDMA6: *volatile packed struct(u32) {
        DMAADDR: u32,
    } = @ptrFromInt(1074005460);

    pub const OTG_HS_HCDMA7: *volatile packed struct(u32) {
        DMAADDR: u32,
    } = @ptrFromInt(1074005492);

    pub const OTG_HS_HCDMA8: *volatile packed struct(u32) {
        DMAADDR: u32,
    } = @ptrFromInt(1074005524);

    pub const OTG_HS_HCDMA9: *volatile packed struct(u32) {
        DMAADDR: u32,
    } = @ptrFromInt(1074005556);

    pub const OTG_HS_HCDMA10: *volatile packed struct(u32) {
        DMAADDR: u32,
    } = @ptrFromInt(1074005588);

    pub const OTG_HS_HCDMA11: *volatile packed struct(u32) {
        DMAADDR: u32,
    } = @ptrFromInt(1074005620);

    pub const OTG_HS_HCDMA12: *volatile packed struct(u32) {
        DMAADDR: u32,
    } = @ptrFromInt(1074005652);

    pub const OTG_HS_HCDMA13: *volatile packed struct(u32) {
        DMAADDR: u32,
    } = @ptrFromInt(1074005684);

    pub const OTG_HS_HCDMA14: *volatile packed struct(u32) {
        DMAADDR: u32,
    } = @ptrFromInt(1074005716);

    pub const OTG_HS_HCDMA15: *volatile packed struct(u32) {
        DMAADDR: u32,
    } = @ptrFromInt(1074005748);
};

pub const OTG_HS_DEVICE = struct {
    pub const OTG_HS_DCFG: *volatile packed struct(u32) {
        DSPD: u2,
        NZLSOHSK: u1,
        __reserved__1353: u1,
        DAD: u7,
        PFIVL: u2,
        __reserved__1354: u11,
        PERSCHIVL: u2,
        __reserved__1355: u6,
    } = @ptrFromInt(1074006016);

    pub const OTG_HS_DCTL: *volatile packed struct(u32) {
        RWUSIG: u1,
        SDIS: u1,
        GINSTS: u1,
        GONSTS: u1,
        TCTL: u3,
        SGINAK: u1,
        CGINAK: u1,
        SGONAK: u1,
        CGONAK: u1,
        POPRGDNE: u1,
        __reserved__1356: u20,
    } = @ptrFromInt(1074006020);

    pub const OTG_HS_DSTS: *volatile packed struct(u32) {
        SUSPSTS: u1,
        ENUMSPD: u2,
        EERR: u1,
        __reserved__1357: u4,
        FNSOF: u14,
        __reserved__1358: u10,
    } = @ptrFromInt(1074006024);

    pub const OTG_HS_DIEPMSK: *volatile packed struct(u32) {
        XFRCM: u1,
        EPDM: u1,
        __reserved__1359: u1,
        TOM: u1,
        ITTXFEMSK: u1,
        INEPNMM: u1,
        INEPNEM: u1,
        __reserved__1360: u1,
        TXFURM: u1,
        BIM: u1,
        __reserved__1361: u22,
    } = @ptrFromInt(1074006032);

    pub const OTG_HS_DOEPMSK: *volatile packed struct(u32) {
        XFRCM: u1,
        EPDM: u1,
        __reserved__1362: u1,
        STUPM: u1,
        OTEPDM: u1,
        __reserved__1363: u1,
        B2BSTUP: u1,
        __reserved__1364: u1,
        OPEM: u1,
        BOIM: u1,
        __reserved__1365: u22,
    } = @ptrFromInt(1074006036);

    pub const OTG_HS_DAINT: *volatile packed struct(u32) {
        IEPINT: u16,
        OEPINT: u16,
    } = @ptrFromInt(1074006040);

    pub const OTG_HS_DAINTMSK: *volatile packed struct(u32) {
        IEPM: u16,
        OEPM: u16,
    } = @ptrFromInt(1074006044);

    pub const OTG_HS_DVBUSDIS: *volatile packed struct(u32) {
        VBUSDT: u16,
        __reserved__1366: u16,
    } = @ptrFromInt(1074006056);

    pub const OTG_HS_DVBUSPULSE: *volatile packed struct(u32) {
        DVBUSP: u12,
        __reserved__1367: u20,
    } = @ptrFromInt(1074006060);

    pub const OTG_HS_DTHRCTL: *volatile packed struct(u32) {
        NONISOTHREN: u1,
        ISOTHREN: u1,
        TXTHRLEN: u9,
        __reserved__1368: u5,
        RXTHREN: u1,
        RXTHRLEN: u9,
        __reserved__1369: u1,
        ARPEN: u1,
        __reserved__1370: u4,
    } = @ptrFromInt(1074006064);

    pub const OTG_HS_DIEPEMPMSK: *volatile packed struct(u32) {
        INEPTXFEM: u16,
        __reserved__1371: u16,
    } = @ptrFromInt(1074006068);

    pub const OTG_HS_DEACHINT: *volatile packed struct(u32) {
        __reserved__1372: u1,
        IEP1INT: u1,
        __reserved__1373: u15,
        OEP1INT: u1,
        __reserved__1374: u14,
    } = @ptrFromInt(1074006072);

    pub const OTG_HS_DEACHINTMSK: *volatile packed struct(u32) {
        __reserved__1375: u1,
        IEP1INTM: u1,
        __reserved__1376: u15,
        OEP1INTM: u1,
        __reserved__1377: u14,
    } = @ptrFromInt(1074006076);

    pub const OTG_HS_DIEPEACHMSK1: *volatile packed struct(u32) {
        XFRCM: u1,
        EPDM: u1,
        __reserved__1378: u1,
        TOM: u1,
        ITTXFEMSK: u1,
        INEPNMM: u1,
        INEPNEM: u1,
        __reserved__1379: u1,
        TXFURM: u1,
        BIM: u1,
        __reserved__1380: u3,
        NAKM: u1,
        __reserved__1381: u18,
    } = @ptrFromInt(1074006084);

    pub const OTG_HS_DOEPEACHMSK1: *volatile packed struct(u32) {
        XFRCM: u1,
        EPDM: u1,
        __reserved__1382: u1,
        TOM: u1,
        ITTXFEMSK: u1,
        INEPNMM: u1,
        INEPNEM: u1,
        __reserved__1383: u1,
        TXFURM: u1,
        BIM: u1,
        __reserved__1384: u2,
        BERRM: u1,
        NAKM: u1,
        NYETM: u1,
        __reserved__1385: u17,
    } = @ptrFromInt(1074006148);

    pub const OTG_HS_DIEPCTL0: *volatile packed struct(u32) {
        MPSIZ: u11,
        __reserved__1386: u4,
        USBAEP: u1,
        EONUM_DPID: u1,
        NAKSTS: u1,
        EPTYP: u2,
        __reserved__1387: u1,
        Stall: u1,
        TXFNUM: u4,
        CNAK: u1,
        SNAK: u1,
        SD0PID_SEVNFRM: u1,
        SODDFRM: u1,
        EPDIS: u1,
        EPENA: u1,
    } = @ptrFromInt(1074006272);

    pub const OTG_HS_DIEPCTL1: *volatile packed struct(u32) {
        MPSIZ: u11,
        __reserved__1388: u4,
        USBAEP: u1,
        EONUM_DPID: u1,
        NAKSTS: u1,
        EPTYP: u2,
        __reserved__1389: u1,
        Stall: u1,
        TXFNUM: u4,
        CNAK: u1,
        SNAK: u1,
        SD0PID_SEVNFRM: u1,
        SODDFRM: u1,
        EPDIS: u1,
        EPENA: u1,
    } = @ptrFromInt(1074006304);

    pub const OTG_HS_DIEPCTL2: *volatile packed struct(u32) {
        MPSIZ: u11,
        __reserved__1390: u4,
        USBAEP: u1,
        EONUM_DPID: u1,
        NAKSTS: u1,
        EPTYP: u2,
        __reserved__1391: u1,
        Stall: u1,
        TXFNUM: u4,
        CNAK: u1,
        SNAK: u1,
        SD0PID_SEVNFRM: u1,
        SODDFRM: u1,
        EPDIS: u1,
        EPENA: u1,
    } = @ptrFromInt(1074006336);

    pub const OTG_HS_DIEPCTL3: *volatile packed struct(u32) {
        MPSIZ: u11,
        __reserved__1392: u4,
        USBAEP: u1,
        EONUM_DPID: u1,
        NAKSTS: u1,
        EPTYP: u2,
        __reserved__1393: u1,
        Stall: u1,
        TXFNUM: u4,
        CNAK: u1,
        SNAK: u1,
        SD0PID_SEVNFRM: u1,
        SODDFRM: u1,
        EPDIS: u1,
        EPENA: u1,
    } = @ptrFromInt(1074006368);

    pub const OTG_HS_DIEPCTL4: *volatile packed struct(u32) {
        MPSIZ: u11,
        __reserved__1394: u4,
        USBAEP: u1,
        EONUM_DPID: u1,
        NAKSTS: u1,
        EPTYP: u2,
        __reserved__1395: u1,
        Stall: u1,
        TXFNUM: u4,
        CNAK: u1,
        SNAK: u1,
        SD0PID_SEVNFRM: u1,
        SODDFRM: u1,
        EPDIS: u1,
        EPENA: u1,
    } = @ptrFromInt(1074006400);

    pub const OTG_HS_DIEPCTL5: *volatile packed struct(u32) {
        MPSIZ: u11,
        __reserved__1396: u4,
        USBAEP: u1,
        EONUM_DPID: u1,
        NAKSTS: u1,
        EPTYP: u2,
        __reserved__1397: u1,
        Stall: u1,
        TXFNUM: u4,
        CNAK: u1,
        SNAK: u1,
        SD0PID_SEVNFRM: u1,
        SODDFRM: u1,
        EPDIS: u1,
        EPENA: u1,
    } = @ptrFromInt(1074006432);

    pub const OTG_HS_DIEPCTL6: *volatile packed struct(u32) {
        MPSIZ: u11,
        __reserved__1398: u4,
        USBAEP: u1,
        EONUM_DPID: u1,
        NAKSTS: u1,
        EPTYP: u2,
        __reserved__1399: u1,
        Stall: u1,
        TXFNUM: u4,
        CNAK: u1,
        SNAK: u1,
        SD0PID_SEVNFRM: u1,
        SODDFRM: u1,
        EPDIS: u1,
        EPENA: u1,
    } = @ptrFromInt(1074006464);

    pub const OTG_HS_DIEPCTL7: *volatile packed struct(u32) {
        MPSIZ: u11,
        __reserved__1400: u4,
        USBAEP: u1,
        EONUM_DPID: u1,
        NAKSTS: u1,
        EPTYP: u2,
        __reserved__1401: u1,
        Stall: u1,
        TXFNUM: u4,
        CNAK: u1,
        SNAK: u1,
        SD0PID_SEVNFRM: u1,
        SODDFRM: u1,
        EPDIS: u1,
        EPENA: u1,
    } = @ptrFromInt(1074006496);

    pub const OTG_HS_DIEPINT0: *volatile packed struct(u32) {
        XFRC: u1,
        EPDISD: u1,
        __reserved__1402: u1,
        TOC: u1,
        ITTXFE: u1,
        __reserved__1403: u1,
        INEPNE: u1,
        TXFE: u1,
        TXFIFOUDRN: u1,
        BNA: u1,
        __reserved__1404: u1,
        PKTDRPSTS: u1,
        BERR: u1,
        NAK: u1,
        __reserved__1405: u18,
    } = @ptrFromInt(1074006280);

    pub const OTG_HS_DIEPINT1: *volatile packed struct(u32) {
        XFRC: u1,
        EPDISD: u1,
        __reserved__1406: u1,
        TOC: u1,
        ITTXFE: u1,
        __reserved__1407: u1,
        INEPNE: u1,
        TXFE: u1,
        TXFIFOUDRN: u1,
        BNA: u1,
        __reserved__1408: u1,
        PKTDRPSTS: u1,
        BERR: u1,
        NAK: u1,
        __reserved__1409: u18,
    } = @ptrFromInt(1074006312);

    pub const OTG_HS_DIEPINT2: *volatile packed struct(u32) {
        XFRC: u1,
        EPDISD: u1,
        __reserved__1410: u1,
        TOC: u1,
        ITTXFE: u1,
        __reserved__1411: u1,
        INEPNE: u1,
        TXFE: u1,
        TXFIFOUDRN: u1,
        BNA: u1,
        __reserved__1412: u1,
        PKTDRPSTS: u1,
        BERR: u1,
        NAK: u1,
        __reserved__1413: u18,
    } = @ptrFromInt(1074006344);

    pub const OTG_HS_DIEPINT3: *volatile packed struct(u32) {
        XFRC: u1,
        EPDISD: u1,
        __reserved__1414: u1,
        TOC: u1,
        ITTXFE: u1,
        __reserved__1415: u1,
        INEPNE: u1,
        TXFE: u1,
        TXFIFOUDRN: u1,
        BNA: u1,
        __reserved__1416: u1,
        PKTDRPSTS: u1,
        BERR: u1,
        NAK: u1,
        __reserved__1417: u18,
    } = @ptrFromInt(1074006376);

    pub const OTG_HS_DIEPINT4: *volatile packed struct(u32) {
        XFRC: u1,
        EPDISD: u1,
        __reserved__1418: u1,
        TOC: u1,
        ITTXFE: u1,
        __reserved__1419: u1,
        INEPNE: u1,
        TXFE: u1,
        TXFIFOUDRN: u1,
        BNA: u1,
        __reserved__1420: u1,
        PKTDRPSTS: u1,
        BERR: u1,
        NAK: u1,
        __reserved__1421: u18,
    } = @ptrFromInt(1074006408);

    pub const OTG_HS_DIEPINT5: *volatile packed struct(u32) {
        XFRC: u1,
        EPDISD: u1,
        __reserved__1422: u1,
        TOC: u1,
        ITTXFE: u1,
        __reserved__1423: u1,
        INEPNE: u1,
        TXFE: u1,
        TXFIFOUDRN: u1,
        BNA: u1,
        __reserved__1424: u1,
        PKTDRPSTS: u1,
        BERR: u1,
        NAK: u1,
        __reserved__1425: u18,
    } = @ptrFromInt(1074006440);

    pub const OTG_HS_DIEPINT6: *volatile packed struct(u32) {
        XFRC: u1,
        EPDISD: u1,
        __reserved__1426: u1,
        TOC: u1,
        ITTXFE: u1,
        __reserved__1427: u1,
        INEPNE: u1,
        TXFE: u1,
        TXFIFOUDRN: u1,
        BNA: u1,
        __reserved__1428: u1,
        PKTDRPSTS: u1,
        BERR: u1,
        NAK: u1,
        __reserved__1429: u18,
    } = @ptrFromInt(1074006472);

    pub const OTG_HS_DIEPINT7: *volatile packed struct(u32) {
        XFRC: u1,
        EPDISD: u1,
        __reserved__1430: u1,
        TOC: u1,
        ITTXFE: u1,
        __reserved__1431: u1,
        INEPNE: u1,
        TXFE: u1,
        TXFIFOUDRN: u1,
        BNA: u1,
        __reserved__1432: u1,
        PKTDRPSTS: u1,
        BERR: u1,
        NAK: u1,
        __reserved__1433: u18,
    } = @ptrFromInt(1074006504);

    pub const OTG_HS_DIEPTSIZ0: *volatile packed struct(u32) {
        XFRSIZ: u7,
        __reserved__1434: u12,
        PKTCNT: u2,
        __reserved__1435: u11,
    } = @ptrFromInt(1074006288);

    pub const OTG_HS_DIEPDMA1: *volatile packed struct(u32) {
        DMAADDR: u32,
    } = @ptrFromInt(1074006292);

    pub const OTG_HS_DIEPDMA2: *volatile packed struct(u32) {
        DMAADDR: u32,
    } = @ptrFromInt(1074006324);

    pub const OTG_HS_DIEPDMA3: *volatile packed struct(u32) {
        DMAADDR: u32,
    } = @ptrFromInt(1074006356);

    pub const OTG_HS_DIEPDMA4: *volatile packed struct(u32) {
        DMAADDR: u32,
    } = @ptrFromInt(1074006388);

    pub const OTG_HS_DIEPDMA5: *volatile packed struct(u32) {
        DMAADDR: u32,
    } = @ptrFromInt(1074006420);

    pub const OTG_HS_DTXFSTS0: *volatile packed struct(u32) {
        INEPTFSAV: u16,
        __reserved__1436: u16,
    } = @ptrFromInt(1074006296);

    pub const OTG_HS_DTXFSTS1: *volatile packed struct(u32) {
        INEPTFSAV: u16,
        __reserved__1437: u16,
    } = @ptrFromInt(1074006328);

    pub const OTG_HS_DTXFSTS2: *volatile packed struct(u32) {
        INEPTFSAV: u16,
        __reserved__1438: u16,
    } = @ptrFromInt(1074006360);

    pub const OTG_HS_DTXFSTS3: *volatile packed struct(u32) {
        INEPTFSAV: u16,
        __reserved__1439: u16,
    } = @ptrFromInt(1074006392);

    pub const OTG_HS_DTXFSTS4: *volatile packed struct(u32) {
        INEPTFSAV: u16,
        __reserved__1440: u16,
    } = @ptrFromInt(1074006424);

    pub const OTG_HS_DTXFSTS5: *volatile packed struct(u32) {
        INEPTFSAV: u16,
        __reserved__1441: u16,
    } = @ptrFromInt(1074006456);

    pub const OTG_HS_DIEPTSIZ1: *volatile packed struct(u32) {
        XFRSIZ: u19,
        PKTCNT: u10,
        MCNT: u2,
        __reserved__1442: u1,
    } = @ptrFromInt(1074006320);

    pub const OTG_HS_DIEPTSIZ2: *volatile packed struct(u32) {
        XFRSIZ: u19,
        PKTCNT: u10,
        MCNT: u2,
        __reserved__1443: u1,
    } = @ptrFromInt(1074006352);

    pub const OTG_HS_DIEPTSIZ3: *volatile packed struct(u32) {
        XFRSIZ: u19,
        PKTCNT: u10,
        MCNT: u2,
        __reserved__1444: u1,
    } = @ptrFromInt(1074006384);

    pub const OTG_HS_DIEPTSIZ4: *volatile packed struct(u32) {
        XFRSIZ: u19,
        PKTCNT: u10,
        MCNT: u2,
        __reserved__1445: u1,
    } = @ptrFromInt(1074006416);

    pub const OTG_HS_DIEPTSIZ5: *volatile packed struct(u32) {
        XFRSIZ: u19,
        PKTCNT: u10,
        MCNT: u2,
        __reserved__1446: u1,
    } = @ptrFromInt(1074006448);

    pub const OTG_HS_DOEPCTL0: *volatile packed struct(u32) {
        MPSIZ: u2,
        __reserved__1447: u13,
        USBAEP: u1,
        __reserved__1448: u1,
        NAKSTS: u1,
        EPTYP: u2,
        SNPM: u1,
        Stall: u1,
        __reserved__1449: u4,
        CNAK: u1,
        SNAK: u1,
        __reserved__1450: u2,
        EPDIS: u1,
        EPENA: u1,
    } = @ptrFromInt(1074006784);

    pub const OTG_HS_DOEPCTL1: *volatile packed struct(u32) {
        MPSIZ: u11,
        __reserved__1451: u4,
        USBAEP: u1,
        EONUM_DPID: u1,
        NAKSTS: u1,
        EPTYP: u2,
        SNPM: u1,
        Stall: u1,
        __reserved__1452: u4,
        CNAK: u1,
        SNAK: u1,
        SD0PID_SEVNFRM: u1,
        SODDFRM: u1,
        EPDIS: u1,
        EPENA: u1,
    } = @ptrFromInt(1074006816);

    pub const OTG_HS_DOEPCTL2: *volatile packed struct(u32) {
        MPSIZ: u11,
        __reserved__1453: u4,
        USBAEP: u1,
        EONUM_DPID: u1,
        NAKSTS: u1,
        EPTYP: u2,
        SNPM: u1,
        Stall: u1,
        __reserved__1454: u4,
        CNAK: u1,
        SNAK: u1,
        SD0PID_SEVNFRM: u1,
        SODDFRM: u1,
        EPDIS: u1,
        EPENA: u1,
    } = @ptrFromInt(1074006848);

    pub const OTG_HS_DOEPCTL3: *volatile packed struct(u32) {
        MPSIZ: u11,
        __reserved__1455: u4,
        USBAEP: u1,
        EONUM_DPID: u1,
        NAKSTS: u1,
        EPTYP: u2,
        SNPM: u1,
        Stall: u1,
        __reserved__1456: u4,
        CNAK: u1,
        SNAK: u1,
        SD0PID_SEVNFRM: u1,
        SODDFRM: u1,
        EPDIS: u1,
        EPENA: u1,
    } = @ptrFromInt(1074006880);

    pub const OTG_HS_DOEPINT0: *volatile packed struct(u32) {
        XFRC: u1,
        EPDISD: u1,
        __reserved__1457: u1,
        STUP: u1,
        OTEPDIS: u1,
        __reserved__1458: u1,
        B2BSTUP: u1,
        __reserved__1459: u7,
        NYET: u1,
        __reserved__1460: u17,
    } = @ptrFromInt(1074006792);

    pub const OTG_HS_DOEPINT1: *volatile packed struct(u32) {
        XFRC: u1,
        EPDISD: u1,
        __reserved__1461: u1,
        STUP: u1,
        OTEPDIS: u1,
        __reserved__1462: u1,
        B2BSTUP: u1,
        __reserved__1463: u7,
        NYET: u1,
        __reserved__1464: u17,
    } = @ptrFromInt(1074006824);

    pub const OTG_HS_DOEPINT2: *volatile packed struct(u32) {
        XFRC: u1,
        EPDISD: u1,
        __reserved__1465: u1,
        STUP: u1,
        OTEPDIS: u1,
        __reserved__1466: u1,
        B2BSTUP: u1,
        __reserved__1467: u7,
        NYET: u1,
        __reserved__1468: u17,
    } = @ptrFromInt(1074006856);

    pub const OTG_HS_DOEPINT3: *volatile packed struct(u32) {
        XFRC: u1,
        EPDISD: u1,
        __reserved__1469: u1,
        STUP: u1,
        OTEPDIS: u1,
        __reserved__1470: u1,
        B2BSTUP: u1,
        __reserved__1471: u7,
        NYET: u1,
        __reserved__1472: u17,
    } = @ptrFromInt(1074006888);

    pub const OTG_HS_DOEPINT4: *volatile packed struct(u32) {
        XFRC: u1,
        EPDISD: u1,
        __reserved__1473: u1,
        STUP: u1,
        OTEPDIS: u1,
        __reserved__1474: u1,
        B2BSTUP: u1,
        __reserved__1475: u7,
        NYET: u1,
        __reserved__1476: u17,
    } = @ptrFromInt(1074006920);

    pub const OTG_HS_DOEPINT5: *volatile packed struct(u32) {
        XFRC: u1,
        EPDISD: u1,
        __reserved__1477: u1,
        STUP: u1,
        OTEPDIS: u1,
        __reserved__1478: u1,
        B2BSTUP: u1,
        __reserved__1479: u7,
        NYET: u1,
        __reserved__1480: u17,
    } = @ptrFromInt(1074006952);

    pub const OTG_HS_DOEPINT6: *volatile packed struct(u32) {
        XFRC: u1,
        EPDISD: u1,
        __reserved__1481: u1,
        STUP: u1,
        OTEPDIS: u1,
        __reserved__1482: u1,
        B2BSTUP: u1,
        __reserved__1483: u7,
        NYET: u1,
        __reserved__1484: u17,
    } = @ptrFromInt(1074006984);

    pub const OTG_HS_DOEPINT7: *volatile packed struct(u32) {
        XFRC: u1,
        EPDISD: u1,
        __reserved__1485: u1,
        STUP: u1,
        OTEPDIS: u1,
        __reserved__1486: u1,
        B2BSTUP: u1,
        __reserved__1487: u7,
        NYET: u1,
        __reserved__1488: u17,
    } = @ptrFromInt(1074007016);

    pub const OTG_HS_DOEPTSIZ0: *volatile packed struct(u32) {
        XFRSIZ: u7,
        __reserved__1489: u12,
        PKTCNT: u1,
        __reserved__1490: u9,
        STUPCNT: u2,
        __reserved__1491: u1,
    } = @ptrFromInt(1074006800);

    pub const OTG_HS_DOEPTSIZ1: *volatile packed struct(u32) {
        XFRSIZ: u19,
        PKTCNT: u10,
        RXDPID_STUPCNT: u2,
        __reserved__1492: u1,
    } = @ptrFromInt(1074006832);

    pub const OTG_HS_DOEPTSIZ2: *volatile packed struct(u32) {
        XFRSIZ: u19,
        PKTCNT: u10,
        RXDPID_STUPCNT: u2,
        __reserved__1493: u1,
    } = @ptrFromInt(1074006864);

    pub const OTG_HS_DOEPTSIZ3: *volatile packed struct(u32) {
        XFRSIZ: u19,
        PKTCNT: u10,
        RXDPID_STUPCNT: u2,
        __reserved__1494: u1,
    } = @ptrFromInt(1074006896);

    pub const OTG_HS_DOEPTSIZ4: *volatile packed struct(u32) {
        XFRSIZ: u19,
        PKTCNT: u10,
        RXDPID_STUPCNT: u2,
        __reserved__1495: u1,
    } = @ptrFromInt(1074006928);
};

pub const OTG_HS_PWRCLK = struct {
    pub const OTG_HS_PCGCR: *volatile packed struct(u32) {
        STPPCLK: u1,
        GATEHCLK: u1,
        __reserved__1496: u2,
        PHYSUSP: u1,
        __reserved__1497: u27,
    } = @ptrFromInt(1074007552);
};

pub const HASH = struct {
    pub const CR: *volatile packed struct(u32) {
        __reserved__1498: u2,
        INIT: u1,
        DMAE: u1,
        DATATYPE: u2,
        MODE: u1,
        ALGO0: u1,
        NBW: u4,
        DINNE: u1,
        MDMAT: u1,
        __reserved__1499: u2,
        LKEY: u1,
        __reserved__1500: u1,
        ALGO1: u1,
        __reserved__1501: u13,
    } = @ptrFromInt(1342571520);

    pub const DIN: *volatile packed struct(u32) {
        DATAIN: u32,
    } = @ptrFromInt(1342571524);

    pub const STR: *volatile packed struct(u32) {
        NBLW: u5,
        __reserved__1502: u3,
        DCAL: u1,
        __reserved__1503: u23,
    } = @ptrFromInt(1342571528);

    pub const HR0: *volatile packed struct(u32) {
        H0: u32,
    } = @ptrFromInt(1342571532);

    pub const HR1: *volatile packed struct(u32) {
        H1: u32,
    } = @ptrFromInt(1342571536);

    pub const HR2: *volatile packed struct(u32) {
        H2: u32,
    } = @ptrFromInt(1342571540);

    pub const HR3: *volatile packed struct(u32) {
        H3: u32,
    } = @ptrFromInt(1342571544);

    pub const HR4: *volatile packed struct(u32) {
        H4: u32,
    } = @ptrFromInt(1342571548);

    pub const IMR: *volatile packed struct(u32) {
        DINIE: u1,
        DCIE: u1,
        __reserved__1504: u30,
    } = @ptrFromInt(1342571552);

    pub const SR: *volatile packed struct(u32) {
        DINIS: u1,
        DCIS: u1,
        DMAS: u1,
        BUSY: u1,
        __reserved__1505: u28,
    } = @ptrFromInt(1342571556);

    pub const CSR0: *volatile packed struct(u32) {
        CSR0: u32,
    } = @ptrFromInt(1342571768);

    pub const CSR1: *volatile packed struct(u32) {
        CSR1: u32,
    } = @ptrFromInt(1342571772);

    pub const CSR2: *volatile packed struct(u32) {
        CSR2: u32,
    } = @ptrFromInt(1342571776);

    pub const CSR3: *volatile packed struct(u32) {
        CSR3: u32,
    } = @ptrFromInt(1342571780);

    pub const CSR4: *volatile packed struct(u32) {
        CSR4: u32,
    } = @ptrFromInt(1342571784);

    pub const CSR5: *volatile packed struct(u32) {
        CSR5: u32,
    } = @ptrFromInt(1342571788);

    pub const CSR6: *volatile packed struct(u32) {
        CSR6: u32,
    } = @ptrFromInt(1342571792);

    pub const CSR7: *volatile packed struct(u32) {
        CSR7: u32,
    } = @ptrFromInt(1342571796);

    pub const CSR8: *volatile packed struct(u32) {
        CSR8: u32,
    } = @ptrFromInt(1342571800);

    pub const CSR9: *volatile packed struct(u32) {
        CSR9: u32,
    } = @ptrFromInt(1342571804);

    pub const CSR10: *volatile packed struct(u32) {
        CSR10: u32,
    } = @ptrFromInt(1342571808);

    pub const CSR11: *volatile packed struct(u32) {
        CSR11: u32,
    } = @ptrFromInt(1342571812);

    pub const CSR12: *volatile packed struct(u32) {
        CSR12: u32,
    } = @ptrFromInt(1342571816);

    pub const CSR13: *volatile packed struct(u32) {
        CSR13: u32,
    } = @ptrFromInt(1342571820);

    pub const CSR14: *volatile packed struct(u32) {
        CSR14: u32,
    } = @ptrFromInt(1342571824);

    pub const CSR15: *volatile packed struct(u32) {
        CSR15: u32,
    } = @ptrFromInt(1342571828);

    pub const CSR16: *volatile packed struct(u32) {
        CSR16: u32,
    } = @ptrFromInt(1342571832);

    pub const CSR17: *volatile packed struct(u32) {
        CSR17: u32,
    } = @ptrFromInt(1342571836);

    pub const CSR18: *volatile packed struct(u32) {
        CSR18: u32,
    } = @ptrFromInt(1342571840);

    pub const CSR19: *volatile packed struct(u32) {
        CSR19: u32,
    } = @ptrFromInt(1342571844);

    pub const CSR20: *volatile packed struct(u32) {
        CSR20: u32,
    } = @ptrFromInt(1342571848);

    pub const CSR21: *volatile packed struct(u32) {
        CSR21: u32,
    } = @ptrFromInt(1342571852);

    pub const CSR22: *volatile packed struct(u32) {
        CSR22: u32,
    } = @ptrFromInt(1342571856);

    pub const CSR23: *volatile packed struct(u32) {
        CSR23: u32,
    } = @ptrFromInt(1342571860);

    pub const CSR24: *volatile packed struct(u32) {
        CSR24: u32,
    } = @ptrFromInt(1342571864);

    pub const CSR25: *volatile packed struct(u32) {
        CSR25: u32,
    } = @ptrFromInt(1342571868);

    pub const CSR26: *volatile packed struct(u32) {
        CSR26: u32,
    } = @ptrFromInt(1342571872);

    pub const CSR27: *volatile packed struct(u32) {
        CSR27: u32,
    } = @ptrFromInt(1342571876);

    pub const CSR28: *volatile packed struct(u32) {
        CSR28: u32,
    } = @ptrFromInt(1342571880);

    pub const CSR29: *volatile packed struct(u32) {
        CSR29: u32,
    } = @ptrFromInt(1342571884);

    pub const CSR30: *volatile packed struct(u32) {
        CSR30: u32,
    } = @ptrFromInt(1342571888);

    pub const CSR31: *volatile packed struct(u32) {
        CSR31: u32,
    } = @ptrFromInt(1342571892);

    pub const CSR32: *volatile packed struct(u32) {
        CSR32: u32,
    } = @ptrFromInt(1342571896);

    pub const CSR33: *volatile packed struct(u32) {
        CSR33: u32,
    } = @ptrFromInt(1342571900);

    pub const CSR34: *volatile packed struct(u32) {
        CSR34: u32,
    } = @ptrFromInt(1342571904);

    pub const CSR35: *volatile packed struct(u32) {
        CSR35: u32,
    } = @ptrFromInt(1342571908);

    pub const CSR36: *volatile packed struct(u32) {
        CSR36: u32,
    } = @ptrFromInt(1342571912);

    pub const CSR37: *volatile packed struct(u32) {
        CSR37: u32,
    } = @ptrFromInt(1342571916);

    pub const CSR38: *volatile packed struct(u32) {
        CSR38: u32,
    } = @ptrFromInt(1342571920);

    pub const CSR39: *volatile packed struct(u32) {
        CSR39: u32,
    } = @ptrFromInt(1342571924);

    pub const CSR40: *volatile packed struct(u32) {
        CSR40: u32,
    } = @ptrFromInt(1342571928);

    pub const CSR41: *volatile packed struct(u32) {
        CSR41: u32,
    } = @ptrFromInt(1342571932);

    pub const CSR42: *volatile packed struct(u32) {
        CSR42: u32,
    } = @ptrFromInt(1342571936);

    pub const CSR43: *volatile packed struct(u32) {
        CSR43: u32,
    } = @ptrFromInt(1342571940);

    pub const CSR44: *volatile packed struct(u32) {
        CSR44: u32,
    } = @ptrFromInt(1342571944);

    pub const CSR45: *volatile packed struct(u32) {
        CSR45: u32,
    } = @ptrFromInt(1342571948);

    pub const CSR46: *volatile packed struct(u32) {
        CSR46: u32,
    } = @ptrFromInt(1342571952);

    pub const CSR47: *volatile packed struct(u32) {
        CSR47: u32,
    } = @ptrFromInt(1342571956);

    pub const CSR48: *volatile packed struct(u32) {
        CSR48: u32,
    } = @ptrFromInt(1342571960);

    pub const CSR49: *volatile packed struct(u32) {
        CSR49: u32,
    } = @ptrFromInt(1342571964);

    pub const CSR50: *volatile packed struct(u32) {
        CSR50: u32,
    } = @ptrFromInt(1342571968);

    pub const CSR51: *volatile packed struct(u32) {
        CSR51: u32,
    } = @ptrFromInt(1342571972);

    pub const CSR52: *volatile packed struct(u32) {
        CSR52: u32,
    } = @ptrFromInt(1342571976);

    pub const CSR53: *volatile packed struct(u32) {
        CSR53: u32,
    } = @ptrFromInt(1342571980);

    pub const HASH_HR0: *volatile packed struct(u32) {
        H0: u32,
    } = @ptrFromInt(1342572304);

    pub const HASH_HR1: *volatile packed struct(u32) {
        H1: u32,
    } = @ptrFromInt(1342572308);

    pub const HASH_HR2: *volatile packed struct(u32) {
        H2: u32,
    } = @ptrFromInt(1342572312);

    pub const HASH_HR3: *volatile packed struct(u32) {
        H3: u32,
    } = @ptrFromInt(1342572316);

    pub const HASH_HR4: *volatile packed struct(u32) {
        H4: u32,
    } = @ptrFromInt(1342572320);

    pub const HASH_HR5: *volatile packed struct(u32) {
        H5: u32,
    } = @ptrFromInt(1342572324);

    pub const HASH_HR6: *volatile packed struct(u32) {
        H6: u32,
    } = @ptrFromInt(1342572328);

    pub const HASH_HR7: *volatile packed struct(u32) {
        H7: u32,
    } = @ptrFromInt(1342572332);
};

pub const CRYP = struct {
    pub const CR: *volatile packed struct(u32) {
        __reserved__1506: u2,
        ALGODIR: u1,
        ALGOMODE0: u3,
        DATATYPE: u2,
        KEYSIZE: u2,
        __reserved__1507: u4,
        FFLUSH: u1,
        CRYPEN: u1,
        GCM_CCMPH: u2,
        __reserved__1508: u1,
        ALGOMODE3: u1,
        __reserved__1509: u12,
    } = @ptrFromInt(1342570496);

    pub const SR: *volatile packed struct(u32) {
        IFEM: u1,
        IFNF: u1,
        OFNE: u1,
        OFFU: u1,
        BUSY: u1,
        __reserved__1510: u27,
    } = @ptrFromInt(1342570500);

    pub const DIN: *volatile packed struct(u32) {
        DATAIN: u32,
    } = @ptrFromInt(1342570504);

    pub const DOUT: *volatile packed struct(u32) {
        DATAOUT: u32,
    } = @ptrFromInt(1342570508);

    pub const DMACR: *volatile packed struct(u32) {
        DIEN: u1,
        DOEN: u1,
        __reserved__1511: u30,
    } = @ptrFromInt(1342570512);

    pub const IMSCR: *volatile packed struct(u32) {
        INIM: u1,
        OUTIM: u1,
        __reserved__1512: u30,
    } = @ptrFromInt(1342570516);

    pub const RISR: *volatile packed struct(u32) {
        INRIS: u1,
        OUTRIS: u1,
        __reserved__1513: u30,
    } = @ptrFromInt(1342570520);

    pub const MISR: *volatile packed struct(u32) {
        INMIS: u1,
        OUTMIS: u1,
        __reserved__1514: u30,
    } = @ptrFromInt(1342570524);

    pub const K0LR: *volatile packed struct(u32) {
        b224: u1,
        b225: u1,
        b226: u1,
        b227: u1,
        b228: u1,
        b229: u1,
        b230: u1,
        b231: u1,
        b232: u1,
        b233: u1,
        b234: u1,
        b235: u1,
        b236: u1,
        b237: u1,
        b238: u1,
        b239: u1,
        b240: u1,
        b241: u1,
        b242: u1,
        b243: u1,
        b244: u1,
        b245: u1,
        b246: u1,
        b247: u1,
        b248: u1,
        b249: u1,
        b250: u1,
        b251: u1,
        b252: u1,
        b253: u1,
        b254: u1,
        b255: u1,
    } = @ptrFromInt(1342570528);

    pub const K0RR: *volatile packed struct(u32) {
        b192: u1,
        b193: u1,
        b194: u1,
        b195: u1,
        b196: u1,
        b197: u1,
        b198: u1,
        b199: u1,
        b200: u1,
        b201: u1,
        b202: u1,
        b203: u1,
        b204: u1,
        b205: u1,
        b206: u1,
        b207: u1,
        b208: u1,
        b209: u1,
        b210: u1,
        b211: u1,
        b212: u1,
        b213: u1,
        b214: u1,
        b215: u1,
        b216: u1,
        b217: u1,
        b218: u1,
        b219: u1,
        b220: u1,
        b221: u1,
        b222: u1,
        b223: u1,
    } = @ptrFromInt(1342570532);

    pub const K1LR: *volatile packed struct(u32) {
        b160: u1,
        b161: u1,
        b162: u1,
        b163: u1,
        b164: u1,
        b165: u1,
        b166: u1,
        b167: u1,
        b168: u1,
        b169: u1,
        b170: u1,
        b171: u1,
        b172: u1,
        b173: u1,
        b174: u1,
        b175: u1,
        b176: u1,
        b177: u1,
        b178: u1,
        b179: u1,
        b180: u1,
        b181: u1,
        b182: u1,
        b183: u1,
        b184: u1,
        b185: u1,
        b186: u1,
        b187: u1,
        b188: u1,
        b189: u1,
        b190: u1,
        b191: u1,
    } = @ptrFromInt(1342570536);

    pub const K1RR: *volatile packed struct(u32) {
        b128: u1,
        b129: u1,
        b130: u1,
        b131: u1,
        b132: u1,
        b133: u1,
        b134: u1,
        b135: u1,
        b136: u1,
        b137: u1,
        b138: u1,
        b139: u1,
        b140: u1,
        b141: u1,
        b142: u1,
        b143: u1,
        b144: u1,
        b145: u1,
        b146: u1,
        b147: u1,
        b148: u1,
        b149: u1,
        b150: u1,
        b151: u1,
        b152: u1,
        b153: u1,
        b154: u1,
        b155: u1,
        b156: u1,
        b157: u1,
        b158: u1,
        b159: u1,
    } = @ptrFromInt(1342570540);

    pub const K2LR: *volatile packed struct(u32) {
        b96: u1,
        b97: u1,
        b98: u1,
        b99: u1,
        b100: u1,
        b101: u1,
        b102: u1,
        b103: u1,
        b104: u1,
        b105: u1,
        b106: u1,
        b107: u1,
        b108: u1,
        b109: u1,
        b110: u1,
        b111: u1,
        b112: u1,
        b113: u1,
        b114: u1,
        b115: u1,
        b116: u1,
        b117: u1,
        b118: u1,
        b119: u1,
        b120: u1,
        b121: u1,
        b122: u1,
        b123: u1,
        b124: u1,
        b125: u1,
        b126: u1,
        b127: u1,
    } = @ptrFromInt(1342570544);

    pub const K2RR: *volatile packed struct(u32) {
        b64: u1,
        b65: u1,
        b66: u1,
        b67: u1,
        b68: u1,
        b69: u1,
        b70: u1,
        b71: u1,
        b72: u1,
        b73: u1,
        b74: u1,
        b75: u1,
        b76: u1,
        b77: u1,
        b78: u1,
        b79: u1,
        b80: u1,
        b81: u1,
        b82: u1,
        b83: u1,
        b84: u1,
        b85: u1,
        b86: u1,
        b87: u1,
        b88: u1,
        b89: u1,
        b90: u1,
        b91: u1,
        b92: u1,
        b93: u1,
        b94: u1,
        b95: u1,
    } = @ptrFromInt(1342570548);

    pub const K3LR: *volatile packed struct(u32) {
        b32: u1,
        b33: u1,
        b34: u1,
        b35: u1,
        b36: u1,
        b37: u1,
        b38: u1,
        b39: u1,
        b40: u1,
        b41: u1,
        b42: u1,
        b43: u1,
        b44: u1,
        b45: u1,
        b46: u1,
        b47: u1,
        b48: u1,
        b49: u1,
        b50: u1,
        b51: u1,
        b52: u1,
        b53: u1,
        b54: u1,
        b55: u1,
        b56: u1,
        b57: u1,
        b58: u1,
        b59: u1,
        b60: u1,
        b61: u1,
        b62: u1,
        b63: u1,
    } = @ptrFromInt(1342570552);

    pub const K3RR: *volatile packed struct(u32) {
        b0: u1,
        b1: u1,
        b2: u1,
        b3: u1,
        b4: u1,
        b5: u1,
        b6: u1,
        b7: u1,
        b8: u1,
        b9: u1,
        b10: u1,
        b11: u1,
        b12: u1,
        b13: u1,
        b14: u1,
        b15: u1,
        b16: u1,
        b17: u1,
        b18: u1,
        b19: u1,
        b20: u1,
        b21: u1,
        b22: u1,
        b23: u1,
        b24: u1,
        b25: u1,
        b26: u1,
        b27: u1,
        b28: u1,
        b29: u1,
        b30: u1,
        b31: u1,
    } = @ptrFromInt(1342570556);

    pub const IV0LR: *volatile packed struct(u32) {
        IV31: u1,
        IV30: u1,
        IV29: u1,
        IV28: u1,
        IV27: u1,
        IV26: u1,
        IV25: u1,
        IV24: u1,
        IV23: u1,
        IV22: u1,
        IV21: u1,
        IV20: u1,
        IV19: u1,
        IV18: u1,
        IV17: u1,
        IV16: u1,
        IV15: u1,
        IV14: u1,
        IV13: u1,
        IV12: u1,
        IV11: u1,
        IV10: u1,
        IV9: u1,
        IV8: u1,
        IV7: u1,
        IV6: u1,
        IV5: u1,
        IV4: u1,
        IV3: u1,
        IV2: u1,
        IV1: u1,
        IV0: u1,
    } = @ptrFromInt(1342570560);

    pub const IV0RR: *volatile packed struct(u32) {
        IV63: u1,
        IV62: u1,
        IV61: u1,
        IV60: u1,
        IV59: u1,
        IV58: u1,
        IV57: u1,
        IV56: u1,
        IV55: u1,
        IV54: u1,
        IV53: u1,
        IV52: u1,
        IV51: u1,
        IV50: u1,
        IV49: u1,
        IV48: u1,
        IV47: u1,
        IV46: u1,
        IV45: u1,
        IV44: u1,
        IV43: u1,
        IV42: u1,
        IV41: u1,
        IV40: u1,
        IV39: u1,
        IV38: u1,
        IV37: u1,
        IV36: u1,
        IV35: u1,
        IV34: u1,
        IV33: u1,
        IV32: u1,
    } = @ptrFromInt(1342570564);

    pub const IV1LR: *volatile packed struct(u32) {
        IV95: u1,
        IV94: u1,
        IV93: u1,
        IV92: u1,
        IV91: u1,
        IV90: u1,
        IV89: u1,
        IV88: u1,
        IV87: u1,
        IV86: u1,
        IV85: u1,
        IV84: u1,
        IV83: u1,
        IV82: u1,
        IV81: u1,
        IV80: u1,
        IV79: u1,
        IV78: u1,
        IV77: u1,
        IV76: u1,
        IV75: u1,
        IV74: u1,
        IV73: u1,
        IV72: u1,
        IV71: u1,
        IV70: u1,
        IV69: u1,
        IV68: u1,
        IV67: u1,
        IV66: u1,
        IV65: u1,
        IV64: u1,
    } = @ptrFromInt(1342570568);

    pub const IV1RR: *volatile packed struct(u32) {
        IV127: u1,
        IV126: u1,
        IV125: u1,
        IV124: u1,
        IV123: u1,
        IV122: u1,
        IV121: u1,
        IV120: u1,
        IV119: u1,
        IV118: u1,
        IV117: u1,
        IV116: u1,
        IV115: u1,
        IV114: u1,
        IV113: u1,
        IV112: u1,
        IV111: u1,
        IV110: u1,
        IV109: u1,
        IV108: u1,
        IV107: u1,
        IV106: u1,
        IV105: u1,
        IV104: u1,
        IV103: u1,
        IV102: u1,
        IV101: u1,
        IV100: u1,
        IV99: u1,
        IV98: u1,
        IV97: u1,
        IV96: u1,
    } = @ptrFromInt(1342570572);

    pub const CSGCMCCM0R: *volatile packed struct(u32) {
        CSGCMCCM0R: u32,
    } = @ptrFromInt(1342570576);

    pub const CSGCMCCM1R: *volatile packed struct(u32) {
        CSGCMCCM1R: u32,
    } = @ptrFromInt(1342570580);

    pub const CSGCMCCM2R: *volatile packed struct(u32) {
        CSGCMCCM2R: u32,
    } = @ptrFromInt(1342570584);

    pub const CSGCMCCM3R: *volatile packed struct(u32) {
        CSGCMCCM3R: u32,
    } = @ptrFromInt(1342570588);

    pub const CSGCMCCM4R: *volatile packed struct(u32) {
        CSGCMCCM4R: u32,
    } = @ptrFromInt(1342570592);

    pub const CSGCMCCM5R: *volatile packed struct(u32) {
        CSGCMCCM5R: u32,
    } = @ptrFromInt(1342570596);

    pub const CSGCMCCM6R: *volatile packed struct(u32) {
        CSGCMCCM6R: u32,
    } = @ptrFromInt(1342570600);

    pub const CSGCMCCM7R: *volatile packed struct(u32) {
        CSGCMCCM7R: u32,
    } = @ptrFromInt(1342570604);

    pub const CSGCM0R: *volatile packed struct(u32) {
        CSGCM0R: u32,
    } = @ptrFromInt(1342570608);

    pub const CSGCM1R: *volatile packed struct(u32) {
        CSGCM1R: u32,
    } = @ptrFromInt(1342570612);

    pub const CSGCM2R: *volatile packed struct(u32) {
        CSGCM2R: u32,
    } = @ptrFromInt(1342570616);

    pub const CSGCM3R: *volatile packed struct(u32) {
        CSGCM3R: u32,
    } = @ptrFromInt(1342570620);

    pub const CSGCM4R: *volatile packed struct(u32) {
        CSGCM4R: u32,
    } = @ptrFromInt(1342570624);

    pub const CSGCM5R: *volatile packed struct(u32) {
        CSGCM5R: u32,
    } = @ptrFromInt(1342570628);

    pub const CSGCM6R: *volatile packed struct(u32) {
        CSGCM6R: u32,
    } = @ptrFromInt(1342570632);

    pub const CSGCM7R: *volatile packed struct(u32) {
        CSGCM7R: u32,
    } = @ptrFromInt(1342570636);
};
