@ =============================================================================
@ nvic.s — Phase-6c software test: NVIC register file end-to-end.
@
@ Exercises the SCS NVIC block (32 interrupt lines, ICTR.INTLINESNUM=0)
@ through the SoC bus: reset/RO state (ICTR, ACTLR, IABR, STIR reads),
@ the write-1-to-set / write-1-to-clear enable and pending policy with a
@ byte-lane write, STIR pends (and ignores unimplemented lines), ICPR
@ clears, and the IPR priority-bit masking (3 implemented bits per
@ field).  Prints PASS / FAIL to the UART.
@
@ Note: the *effects* of enable/pending (interrupt delivery) belong to
@ the exception model (phase 7); this test covers the register file.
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

    .section .vectors, "a"
    .word __stack_top            @ initial MSP = top of the 64K SRAM
    .word reset + 1              @ reset vector (Thumb bit set)

    .section .text
    .align 2
    .global reset
    .type reset, function
reset:
    movw r0, #0xE000
    movt r0, #0xE000

    @ ---- reset / read-only state ----
    movs r2, #0
    ldr  r1, [r0, #4]           @ ICTR: INTLINESNUM=0 -> 32 lines
    cmp  r1, r2
    bne  fail
    ldr  r1, [r0, #8]           @ ACTLR reads zero (RAZ/WI)
    cmp  r1, r2
    bne  fail
    movw r3, #0xE100            @ ISER0 base
    movt r3, #0xE000
    ldr  r1, [r3]
    cmp  r1, r2
    bne  fail
    movw r4, #0xE200            @ ISPR0 base
    movt r4, #0xE000
    ldr  r1, [r4]
    cmp  r1, r2
    bne  fail
    movw r5, #0xE300            @ IABR0 (active: phase 7)
    movt r5, #0xE000
    ldr  r1, [r5]
    cmp  r1, r2
    bne  fail
    movw r6, #0xE400            @ IPR0 base
    movt r6, #0xE000
    ldr  r1, [r6]
    cmp  r1, r2
    bne  fail
    movw r7, #0xEF00            @ STIR (WO: reads zero)
    movt r7, #0xE000
    ldr  r1, [r7]
    cmp  r1, r2
    bne  fail

    @ ---- ACTLR write ignored ----
    movw r1, #0xFFFF
    movt r1, #0xFFFF
    str  r1, [r0, #8]
    ldr  r1, [r0, #8]
    cmp  r1, r2
    bne  fail

    @ ---- ISER write-1-to-set, byte lane, ICER write-1-to-clear ----
    movs r1, #5
    str  r1, [r3]
    movs r1, #0x30
    strb r1, [r3]               @ byte lane 0 of ISER0
    ldr  r1, [r3]
    movs r2, #0x35
    cmp  r1, r2
    bne  fail
    movw r5, #0xE180            @ ICER0 base
    movt r5, #0xE000
    movs r1, #0x35
    str  r1, [r5]
    ldr  r1, [r3]
    movs r2, #0
    cmp  r1, r2
    bne  fail

    @ ---- STIR pends; unimplemented lines ignored; ICPR clears ----
    movs r1, #3
    str  r1, [r7]
    ldr  r1, [r4]
    movs r2, #8
    cmp  r1, r2
    bne  fail
    movs r1, #32
    str  r1, [r7]               @ INTID >= 32: ignored
    ldr  r1, [r4]
    cmp  r1, r2
    bne  fail
    movw r5, #0xE280            @ ICPR0 base
    movt r5, #0xE000
    movw r1, #0xFFFF
    movt r1, #0xFFFF
    str  r1, [r5]
    ldr  r1, [r4]
    movs r2, #0
    cmp  r1, r2
    bne  fail

    @ ---- IPR: 3 implemented priority bits per field (bits[7:5]) ----
    movw r1, #0x5678
    movt r1, #0x1234
    str  r1, [r6]
    ldr  r1, [r6]
    movw r2, #0x4060
    movt r2, #0x0020
    cmp  r1, r2
    bne  fail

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