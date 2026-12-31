@ =============================================================================
@ scb.s — Phase-7a software test: SCB control registers end-to-end.
@
@ Exercises the SCS SCB control block (0xE000ED04-0xED24, 0xED88) through
@ the SoC bus: ICSR pend set/clear/both policy (clear wins) and the live
@ ISRPENDING, VTOR TBLOFF, AIRCR VECTKEY gating + VECTKEYSTAT + PRIGROUP,
@ SCR/CCR/SHPR/SHCSR field masking, and CPACR RAZ/WI.  Prints PASS /
@ FAIL to the UART.
@
@ Register discipline: r0 = SCS base (0xE000E000), r4 = zero (preserved
@ for the whole run), r1/r2/r3/r5 = scratch.
@
@ Note: AIRCR.SYSRESETREQ is deliberately NOT exercised here — a keyed
@ write really resets the SoC (the testbenches gate rst_n with it), which
@ would restart this test mid-run.  tb_bus section 11 covers the pulse.
@ The fault-status registers (CFSR/HFSR/...) land with the exception
@ model (phase 7b) and are not touched here.
@ =============================================================================
    .syntax unified

    @ Print one character (low byte of \ch) on the UART. Clobbers r0/r1 and
    @ the flags. 0x40000000 = 1 << 30, built with movs+lsls (16-bit subset).
    .macro PUTC ch
        movs r0, #1
        lsls r0, #30
        movs r1, #\ch
        strb r1, [r0]
    .endm

    @ Offsets within the SCS base (0xE000E000), all word accesses.
    .equ OFF_ICSR,  0xD04
    .equ OFF_VTOR,  0xD08
    .equ OFF_AIRCR, 0xD0C
    .equ OFF_SCR,   0xD10
    .equ OFF_CCR,   0xD14
    .equ OFF_SHPR1, 0xD18
    .equ OFF_SHCSR, 0xD24
    .equ OFF_CPACR, 0xD88
    .equ OFF_ISPR0, 0x200
    .equ OFF_ICPR0, 0x280

    .section .vectors, "a"
    .word __stack_top            @ initial MSP = top of the 64K SRAM
    .word reset + 1              @ reset vector (Thumb bit set)

    .section .text
    .align 2
    .global reset
    .type reset, function
reset:
    movw  r0, #0xE000
    movt  r0, #0xE000
    movs  r4, #0                 @ zero, preserved for the whole run

    @ ---- ICSR reset ----
    ldr.w r1, [r0, #OFF_ICSR]
    cmp   r1, r4
    bne   fail

    @ ---- ICSR PendSV: set, clear, set+clr (clear wins) ----
    movw  r2, #0x0000
    movt  r2, #0x1000            @ 0x10000000 PENDSVSET
    str.w r2, [r0, #OFF_ICSR]
    ldr.w r1, [r0, #OFF_ICSR]
    cmp   r1, r2                 @ reads back 0x10000000
    bne   fail
    movw  r2, #0x0000
    movt  r2, #0x0800            @ 0x08000000 PENDSVCLR
    str.w r2, [r0, #OFF_ICSR]
    ldr.w r1, [r0, #OFF_ICSR]
    cmp   r1, r4                 @ cleared -> 0
    bne   fail
    movw  r2, #0x0000
    movt  r2, #0x1800            @ set + clear in one write
    str.w r2, [r0, #OFF_ICSR]
    ldr.w r1, [r0, #OFF_ICSR]
    cmp   r1, r4                 @ clear wins -> 0
    bne   fail

    @ ---- ICSR SysTick pend: same policy ----
    movw  r2, #0x0000
    movt  r2, #0x0400            @ 0x04000000 PENDSTSET
    str.w r2, [r0, #OFF_ICSR]
    ldr.w r1, [r0, #OFF_ICSR]
    cmp   r1, r2
    bne   fail
    movw  r2, #0x0000
    movt  r2, #0x0600            @ set + clear
    str.w r2, [r0, #OFF_ICSR]
    ldr.w r1, [r0, #OFF_ICSR]
    cmp   r1, r4
    bne   fail

    @ ---- ISRPENDING reads the live NVIC pending state ----
    movs  r2, #1
    str.w r2, [r0, #OFF_ISPR0]   @ pend irq 0
    ldr.w r1, [r0, #OFF_ICSR]
    lsrs  r1, r1, #22
    cmp   r1, #1
    bne   fail
    movw  r2, #0xFFFF
    movt  r2, #0xFFFF
    str.w r2, [r0, #OFF_ICPR0]   @ clear all pending
    ldr.w r1, [r0, #OFF_ICSR]
    lsrs  r1, r1, #22
    cmp   r1, #0
    bne   fail

    @ ---- NMIPENDSET stores; writing 0 has no effect.  Last ICSR op:
    @      there is no way to clear it without the exception model. ----
    movw  r2, #0x0000
    movt  r2, #0x8000            @ 0x80000000 NMIPENDSET
    str.w r2, [r0, #OFF_ICSR]
    ldr.w r1, [r0, #OFF_ICSR]
    cmp   r1, r2
    bne   fail
    movs  r2, #0
    str.w r2, [r0, #OFF_ICSR]    @ write 0: no effect
    ldr.w r1, [r0, #OFF_ICSR]
    movw  r3, #0x0000
    movt  r3, #0x8000
    cmp   r1, r3                 @ still 0x80000000
    bne   fail

    @ ---- VTOR: TBLOFF[31:7] read/write, bits[6:0] RAZ/WI ----
    movw  r2, #0xFF80
    movt  r2, #0x1FFF            @ 0x1FFFFF80 (bits[6:0] clear)
    str.w r2, [r0, #OFF_VTOR]
    ldr.w r1, [r0, #OFF_VTOR]
    cmp   r1, r2
    bne   fail
    movs  r2, #0x7F
    str.w r2, [r0, #OFF_VTOR]    @ bits[6:0] only
    ldr.w r1, [r0, #OFF_VTOR]
    cmp   r1, r4                 @ reads 0
    bne   fail

    @ ---- AIRCR: VECTKEYSTAT, unkeyed writes ignored, keyed PRIGROUP ----
    ldr.w r1, [r0, #OFF_AIRCR]
    movw  r2, #0x0000
    movt  r2, #0xFA05            @ 0xFA050000: keystat + LE + PRIGROUP 0
    cmp   r1, r2
    bne   fail
    movw  r2, #0x0700            @ PRIGROUP=7, NO key
    str.w r2, [r0, #OFF_AIRCR]
    ldr.w r1, [r0, #OFF_AIRCR]
    movw  r3, #0x0000
    movt  r3, #0xFA05            @ 0xFA050000 — write ignored
    cmp   r1, r3
    bne   fail
    movw  r2, #0x0700
    movt  r2, #0x05FA            @ keyed write
    str.w r2, [r0, #OFF_AIRCR]
    ldr.w r1, [r0, #OFF_AIRCR]
    movw  r3, #0x0700
    movt  r3, #0xFA05            @ 0xFA050700
    cmp   r1, r3
    bne   fail

    @ ---- SCR: implemented bits 0x16, rest RAZ/WI ----
    movw  r2, #0xFFFF
    movt  r2, #0xFFFF
    str.w r2, [r0, #OFF_SCR]
    ldr.w r1, [r0, #OFF_SCR]
    movs  r3, #0x16
    cmp   r1, r3
    bne   fail

    @ ---- CCR: reset 0x200 (STKALIGN), implemented mask 0x319 ----
    ldr.w r1, [r0, #OFF_CCR]
    movw  r3, #0x0200
    cmp   r1, r3
    bne   fail
    movw  r2, #0xFFFF
    movt  r2, #0xFFFF
    str.w r2, [r0, #OFF_CCR]
    ldr.w r1, [r0, #OFF_CCR]
    movw  r3, #0x0319
    cmp   r1, r3
    bne   fail

    @ ---- SHPR1: 3 priority bits per field ----
    movw  r2, #0x5678
    movt  r2, #0x1234            @ 0x12345678
    str.w r2, [r0, #OFF_SHPR1]
    ldr.w r1, [r0, #OFF_SHPR1]
    movw  r2, #0x4060
    movt  r2, #0x0020            @ 0x00204060
    cmp   r1, r2
    bne   fail

    @ ---- SHCSR: enables/pendings/actives, reserved RAZ/WI ----
    movw  r2, #0xFFFF
    movt  r2, #0xFFFF
    str.w r2, [r0, #OFF_SHCSR]
    ldr.w r1, [r0, #OFF_SHCSR]
    movw  r2, #0xFD8B
    movt  r2, #0x0007            @ 0x0007FD8B
    cmp   r1, r2
    bne   fail

    @ ---- CPACR: RAZ/WI (no coprocessor) ----
    movw  r2, #0xFFFF
    movt  r2, #0xFFFF
    str.w r2, [r0, #OFF_CPACR]
    ldr.w r1, [r0, #OFF_CPACR]
    cmp   r1, r4                 @ 0
    bne   fail

    @ ---- PASS ----
    PUTC 80
    PUTC 65
    PUTC 83
    PUTC 83
    b    done
fail:
    PUTC 70
    PUTC 65
    PUTC 73
    PUTC 76
done:
    svc  #0