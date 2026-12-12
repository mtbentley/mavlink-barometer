.section .text.boot, "ax"
.global _start
_start:
    msr daifset, #0xf
    mrs x0, mpidr_el1
    and x0, x0, #0xff
    cbnz x0, park
    // The firmware loads kernel8.img at 0x80000. Stack grows below it.
    mov sp, #0x80000
    mrs x0, CurrentEL
    cmp x0, #8
    b.ne 1f
    mov x0, #0x33ff
    msr cptr_el2, x0
1:  mov x0, #(3 << 20)
    msr cpacr_el1, x0
    isb
    ldr x0, =__bss_start
    ldr x1, =__bss_end
2:  cmp x0, x1
    b.hs 3f
    str xzr, [x0], #8
    b 2b
3:  bl firmware
park:
    wfe
    b park
