@ =============================================================================
@ systick.s — Phase-6b software test: SysTick timer end-to-end.
@
@ Exercises the SCS SysTick block (0xE000E010-0xE000E01C) through the SoC
@ bus: reset values, CSR control-bit behaviour (including the forced
@ CLKSOURCE), RVR/CVR field behaviour (CVR is clear-on-write: ANY write
@ clears the counter), counter decrement, COUNTFLAG set / read-clear /
@ clear-by-CVR-write, and the RVR=0 hold.  Prints PASS / FAIL to the UART.
@
@ Timing note: the counter runs on every processor clock, so every check
@ is written to be robust to cycle-accurate timing — bounded polling
@ loops for COUNTFLAG, inequality checks for the decrement.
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

    .equ SYST_BASE, 0xE000E010

    .section .vectors, "a"
    .word __stack_top            @ initial MSP = top of the 64K SRAM
    .word reset + 1              @ reset vector (Thumb bit set)

    .section .text
    .align 2
    .global reset
    .type reset, function
reset:
    movw r0, #:lower16:SYST_BASE
    movt r0, #:upper16:SYST_BASE

    @ ---- reset state ----
    ldr  r1, [r0]               @ CSR: CLKSOURCE forced 1, rest 0
    movw r2, #0x0004
    cmp  r1, r2
    bne  fail
    ldr  r2, [r0, #4]           @ RVR = 0
    movs r3, #0
    cmp  r2, r3
    bne  fail
    ldr  r2, [r0, #8]           @ CVR = 0
    cmp  r2, r3
    bne  fail
    ldr  r1, [r0, #12]          @ CALIB: NOREF=1, SKEW=0, TENMS=0
    movw r2, #0x0000
    movt r2, #0x8000
    cmp  r1, r2
    bne  fail

    @ ---- CSR control bits; CLKSOURCE forced ----
    movs r2, #7                 @ ENABLE|TICKINT|CLKSOURCE(write)
    str  r2, [r0]
    ldr  r1, [r0]
    cmp  r1, r2
    bne  fail
    movw r2, #0xFFFF
    movt r2, #0xFFFF
    str  r2, [r0]               @ all ones
    ldr  r1, [r0]
    movs r3, #7
    cmp  r1, r3                 @ reserved RAZ, COUNTFLAG RO, clksource forced
    bne  fail
    movs r2, #0
    str  r2, [r0]               @ disable
    ldr  r1, [r0]
    movs r3, #4
    cmp  r1, r3                 @ CLKSOURCE cannot clear
    bne  fail

    @ ---- RVR write/read; CVR clear-on-write (any value) ----
    movs r2, #0x3F
    str  r2, [r0, #4]
    movw r2, #0xDEAD
    movt r2, #0xBEEF
    str  r2, [r0, #8]           @ any write clears the counter
    ldr  r1, [r0, #8]
    movs r3, #0
    cmp  r1, r3
    bne  fail
    ldr  r1, [r0, #4]
    movs r3, #0x3F
    cmp  r1, r3
    bne  fail

    @ ---- counter decrements ----
    movs r2, #5                 @ ENABLE, TICKINT=0
    str  r2, [r0]
    ldr  r4, [r0, #8]
    ldr  r5, [r0, #8]
    cmp  r5, r4
    bhs  fail                   @ v2 >= v1: counter not decrementing

    @ ---- COUNTFLAG set by count-to-zero, cleared by CSR read ----
    movs r9, #60
poll:
    ldr  r1, [r0]
    lsrs r3, r1, #16
    cmp  r3, #1
    beq  gotflag
    subs r9, #1
    bne  poll
    b    fail
gotflag:
    ldr  r1, [r0]               @ the read cleared it
    lsrs r3, r1, #16
    cmp  r3, #0
    bne  fail

    @ ---- COUNTFLAG cleared by CVR write ----
    movs r9, #60
poll2:
    ldr  r1, [r0]
    lsrs r3, r1, #16
    cmp  r3, #1
    beq  gotflag2
    subs r9, #1
    bne  poll2
    b    fail
gotflag2:
    movs r2, #0
    str  r2, [r0, #8]           @ CVR write clears COUNTFLAG (and counter)
    ldr  r1, [r0]
    lsrs r3, r1, #16
    cmp  r3, #0
    bne  fail

    @ ---- RVR=0 holds the counter at zero ----
    movs r2, #0
    str  r2, [r0, #4]
    movs r2, #0
    str  r2, [r0, #8]
    ldr  r1, [r0, #8]
    movs r3, #0
    cmp  r1, r3
    bne  fail
    ldr  r1, [r0]
    lsrs r3, r1, #16
    cmp  r3, #0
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