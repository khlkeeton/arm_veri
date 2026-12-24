@ =============================================================================
@ alu_flags.s — Phase-3 data-processing test.
@
@ Covers the 16-bit Thumb ALU subset against hand-computed expectations:
@ MOV/ADD/SUB/CMP/CMN immediates and registers, N/Z/C/V flag rules, shifts
@ (LSL/LSR/ASR imm), MUL, extend (SXTB/SXTH/UXTB/UXTH), reverse (REV/REV16/
@ REVSH), logical ops (ANDS/EORS/ORRS/BICS/MVNS/TST) and LDR-literal.
@
@ Protocol: prints "PASS" (or "FAIL") to the UART data register, then
@ SVC-halts / spins. See tb_soc.v.
@
@ 16-bit-subset notes (gas unified syntax):
@   * 3-operand ADD/SUB registers need the S suffix to stay 16-bit
@     (adds r4, r2, r3); bare 3-op add/sub are emitted as .W.
@   * logical/shift/mvn/rsb/mul ops need the S suffix for their 16-bit
@     encodings (ands/eors/orrs/bics/mvns/rsbs/muls).
@   * comparisons against values > 255 go through the literal pool.
@ =============================================================================
    .syntax unified

    .macro PUTC ch
        movs r0, #1
        lsls r0, #30          @ r0 = 0x40000000 (UART data)
        movs r1, #\ch
        strb r1, [r0]
    .endm

    .section .vectors, "a"
    .word __stack_top
    .word reset + 1

    .section .text
    .align 2
    .global reset
    .type reset, function
reset:
    @ [1] basic arithmetic + Z flag
    movs r0, #100
    adds r0, #27          @ 127
    cmp  r0, #127
    bne  fail
    subs r0, #100         @ 27
    cmp  r0, #27
    bne  fail

    @ [2] N flag
    movs r0, #1
    subs r0, #3           @ -2 -> N=1
    bpl  fail             @ MI expected: PL not taken

    @ [3] C flag: cmp/subs without borrow -> C=1; with borrow -> C=0
    movs r0, #5
    cmp  r0, #5
    bcc  fail             @ C=1: not taken
    movs r0, #5
    subs r0, #6           @ borrow -> C=0
    bcs  fail             @ not taken
    movs r0, #6
    subs r0, #5           @ no borrow -> C=1
    bcc  fail             @ not taken

    @ [4] V flag: signed overflow sets V. Note 100+100=200 does NOT
    @     overflow 32-bit signed; a real overflow needs INT_MIN-1:
    movs r0, #1
    lsls r0, #31          @ r0 = 0x80000000 (N=1)
    subs r0, #1           @ INT_MIN - 1 = 0x7FFFFFFF -> V=1
    bvc  fail             @ VC must NOT be taken
    movs r0, #50
    adds r0, #50          @ 100: no overflow -> V=0
    bvs  fail             @ VS not taken

    @ [5] register ADD/SUB (16-bit T1 via S suffix)
    movs r2, #7
    movs r3, #5
    adds r4, r2, r3       @ 12
    cmp  r4, #12
    bne  fail
    subs r5, r4, r3       @ 7
    cmp  r5, #7
    bne  fail

    @ [6] shifts (immediate)
    movs r0, #1
    lsls r0, #4           @ 16
    cmp  r0, #16
    bne  fail
    movs r0, #128
    asrs r1, r0, #4       @ 8 (positive: arithmetic == logical)
    cmp  r1, #8
    bne  fail
    lsrs r1, r0, #4       @ 8
    cmp  r1, #8
    bne  fail
    rsbs r0, r0, #0       @ -128 = 0xFFFFFF80
    asrs r1, r0, #4       @ -8 = 0xFFFFFFF8
    ldr  r2, .Ln8
    cmp  r1, r2
    bne  fail
    lsrs r1, r0, #4       @ logical: 0x0FFFFFF8
    ldr  r2, .Llsrneg
    cmp  r1, r2
    bne  fail

    @ [7] logical ops (16-bit S forms; 2-operand destructive)
    movs r0, #0xF0
    mvns r0, r0           @ 0xFFFFFF0F
    ldr  r1, .Lw3
    cmp  r0, r1
    bne  fail
    movs r2, #15
    ands r2, r0           @ 15 & 0xFFFFFF0F = 15
    cmp  r2, #15
    bne  fail
    movs r0, #48
    movs r2, #4
    orrs r2, r0           @ 4 | 48 = 52
    cmp  r2, #52
    bne  fail
    movs r2, #60
    eors r2, r0           @ 60 ^ 48 = 12
    cmp  r2, #12
    bne  fail
    movs r2, #63
    bics r2, r0           @ 63 & ~48 = 15
    cmp  r2, #15
    bne  fail
    tst  r2, r0           @ 15 & 48 = 0 -> Z=1
    bne  fail             @ not taken

    @ [8] MUL
    movs r2, #9
    movs r3, #6
    muls r2, r3           @ 54
    cmp  r2, #54
    bne  fail

    @ [9] extend / reverse
    ldr  r0, .Lw1         @ 0x12345678
    rev  r1, r0           @ 0x78563412
    ldr  r2, .Lwrev
    cmp  r1, r2
    bne  fail
    rev16 r1, r0          @ 0x34127856
    ldr  r2, .Lwrev16
    cmp  r1, r2
    bne  fail
    revsh r1, r0          @ SignExtend(0x5678 reversed) = 0x00007856
    ldr  r2, .Lw7856
    cmp  r1, r2
    bne  fail
    movs r0, #128
    sxtb r0, r0           @ 0xFFFFFF80
    ldr  r1, .Lwff80
    cmp  r0, r1
    bne  fail
    ldr  r0, .Lw8000
    sxth r0, r0           @ 0xFFFF8000
    ldr  r1, .Lwff8000
    cmp  r0, r1
    bne  fail
    ldr  r0, .Lwff80
    uxtb r0, r0           @ 0x80
    cmp  r0, #128
    bne  fail
    ldr  r0, .Lw1
    uxth r0, r0           @ 0x5678
    ldr  r1, .Lw5678
    cmp  r0, r1
    bne  fail

pass:
    PUTC 80               @ 'P'
    PUTC 65               @ 'A'
    PUTC 83               @ 'S'
    PUTC 83               @ 'S'
    svc  #0

fail:
    PUTC 70               @ 'F'
    PUTC 65               @ 'A'
    PUTC 73               @ 'I'
    PUTC 76               @ 'L'
    b    .

    @ ---- literal pool (4-byte aligned for LDR-literal base) ----
    .align 2
.Ln8:       .word 0xFFFFFFF8
.Llsrneg:   .word 0x0FFFFFF8
.Lw1:       .word 0x12345678
.Lwrev:     .word 0x78563412
.Lwrev16:   .word 0x34127856
.Lw7856:    .word 0x00007856
.Lwff80:    .word 0xFFFFFF80
.Lw8000:    .word 0x00008000
.Lwff8000:  .word 0xFFFF8000
.Lw5678:    .word 0x00005678
.Lw3:       .word 0xFFFFFF0F
