ENTRY(reset)
MEMORY {
    flash (rx) : ORIGIN = 0, LENGTH = 1M
    ram (rw) : ORIGIN = 0x1fff0000, LENGTH = 256K
}
stack_top = ORIGIN(ram) + LENGTH(ram);
SECTIONS {
    .vectors 0 : { KEEP(*(.vectors)) } >flash
    /* K64 RM 29.3.1: no protection, FSEC=0xfe (unsecured), FOPT=0xff. */
    .config 0x400 : {
        LONG(0xffffffff) LONG(0xffffffff) LONG(0xffffffff) LONG(0xfffffffe)
    } >flash
    .text : { *(.text*) *(.rodata*) } >flash
    .data : { *(.data*) } >ram
    ASSERT(SIZEOF(.data) == 0, "startup does not copy initialized data")
    .bss (NOLOAD) : { *(.bss*) } >ram
    /DISCARD/ : { *(.ARM.exidx*) *(.ARM.extab*) }
}
