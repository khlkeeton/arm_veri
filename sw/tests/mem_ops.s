@ =============================================================================
@ mem_ops.s — Phase-3 load/store test.
@
@ Covers single-data-item transfers and block transfers against SRAM
@ scratch at 0x20000000:
@   * word/halfword/byte stores and loads, all four byte lanes
@   * LDRSB / LDRSH sign extension, LDRH/LDRB zero extension
@   * register-offset LDR/STR
@   * SP-relative STR/LDR (imm8 form) after PUSH lowers SP
@   * PUSH/POP round trip (pop without PC)
@   * STMIA/LDMIA with writeback (base-in-list-free, wback only)
@   * byte-lane steering regression: STRH at addr%4==2 and STRB at lane 3
@     must land on the right bytes (tb_core s13 mirror)
@
@ Protocol: prints "PASS" (or "FAIL") to the UART, then SVC-halts / spins.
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
    ldr  r7, .Lbase         @ r7 = 0x20000000 (SRAM scratch)

    @ [1] word round trip
    ldr  r0, .Lw1           @ 0x12345678
    str  r0, [r7, #0]
    ldr  r1, [r7, #0]
    cmp  r1, r0
    bne  fail

    @ [2] halfword/byte stores + loads, lanes and sign extension
    movs r0, #52            @ 0x34
    strh r0, [r7, #4]       @ bytes 4,5 = 34 00
    strb r0, [r7, #6]       @ byte 6 = 34
    ldrh r1, [r7, #4]       @ halfword at bytes 4,5 = 0x0034
    cmp  r1, #52
    bne  fail
    ldrb r1, [r7, #6]       @ byte 6 = 0x34
    cmp  r1, #52
    bne  fail
    movs r0, #128           @ 0x80
    strb r0, [r7, #6]       @ byte 6 = 0x80
    movs r2, #6
    ldrsb r1, [r7, r2]      @ sign-extended: 0xFFFFFF80
    ldr  r3, .Lwff80
    cmp  r1, r3
    bne  fail

    @ [3] LDRSH of 0x8000 and STRH at an addr%4==2 address
    ldr  r0, .Lw8000        @ 0x00008000
    strh r0, [r7, #8]       @ bytes 8,9 = 00 80
    movs r2, #8
    ldrsh r1, [r7, r2]      @ 0xFFFF8000
    ldr  r3, .Lwff8000
    cmp  r1, r3
    bne  fail
    strh r0, [r7, #10]      @ bytes 10,11 = 00 80 (lanes 2,3 of word 2)
    ldrh r1, [r7, #10]      @ 0x8000
    cmp  r1, r0
    bne  fail

    @ [4] register-offset word load
    movs r2, #0
    ldr  r1, [r7, r2]       @ word0 = 0x12345678
    ldr  r3, .Lw1
    cmp  r1, r3
    bne  fail

    @ [5] SP-relative store + PUSH/POP round trip
    @     MSP = __stack_top = 0x20010000; push lowers SP into SRAM.
    movs r4, #17
    movs r5, #34
    push {r4, r5}           @ SP = 0x20000FF8
    movs r6, #85
    str  r6, [sp, #0]       @ overwrite the r4 slot
    pop  {r4, r5}           @ r4 = 85, r5 = 34; SP back to top
    cmp  r4, #85
    bne  fail
    cmp  r5, #34
    bne  fail

    @ [6] STMIA/LDMIA with writeback
    @     word2 currently holds 0x80008000 (from [3]); word3 = 0.
    movs r2, #34
    movs r3, #51
    stmia r7!, {r2, r3}     @ word0=34, word1=51; r7 -> 0x20000008
    ldmia r7!, {r4, r5}     @ r4 = word2, r5 = word3 = 0; r7 -> 0x20000010
    cmp  r5, #0
    bne  fail
    ldr  r3, .Lw80008000
    cmp  r4, r3
    bne  fail
    @ prove the r7 writeback: [r7,#0] must hit 0x20000010 (word 4)
    movs r0, #99
    str  r0, [r7, #0]
    ldr  r3, .Lbase
    adds r3, #16
    ldr  r2, [r3, #0]
    cmp  r2, #99
    bne  fail

    @ [7] byte-lane steering regression (tb_core s13 mirror):
    @     STRH at [r7,#2] (lanes 2,3 of word 4) + STRB at [r7,#3].
    @     word4 was 99 (0x63); after the stores it must read back as
    @     0x34340063 and the halfword at [r7,#2] as 0x3434.
    movs r0, #52
    strh r0, [r7, #2]
    strb r0, [r7, #3]
    ldrh r1, [r7, #2]
    ldr  r3, .Lw3434
    cmp  r1, r3
    bne  fail
    ldr  r1, [r7, #0]       @ word4 = 0x34340063
    ldr  r3, .Lw34340063
    cmp  r1, r3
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
.Lbase:       .word 0x20000000
.Lw1:         .word 0x12345678
.Lwff80:      .word 0xFFFFFF80
.Lw8000:      .word 0x00008000
.Lwff8000:    .word 0xFFFF8000
.Lw80008000:  .word 0x80008000
.Lw3434:      .word 0x00003434
.Lw34340063:  .word 0x34340063
