@ =============================================================================
@ coverage16.s — Phase 4: comprehensive 16-bit Thumb coverage.
@
@ Fills the gaps left by smoke/alu_flags/mem_ops/ctrl_flow, exercising the
@ remaining 16-bit encoding classes against hand-computed expectations:
@   [1]  MOVS (register) T2 (movs rd, rm; 0x00xx): N/Z set, C/V preserved
@   [2]  MOV (register) T1 high regs + SP round trip (0x46xx)
@   [3]  ADD/SUB (register) T1 (0x18xx/0x1Axx), signed overflow
@   [4]  ADC/SBC (register) T1 in place (0x414x/0x418x), carry chains
@   [5]  TST/CMN/CMP (register) T1/T2: C passthrough, V corners
@   [6]  register shifts LSL/LSR/ASR/ROR (0x40xx/0x41xx), amount 32/33 edges
@   [7]  ADD/SUB SP imm7 (0xB0xx): no flags
@   [8]  ADR T1 (0xA0xx; gas needs .code 16 + multiple-of-4 offset)
@   [9]  IT 4-slot block (iteee) both polarities + ITSTATE clear
@   [10] CBZ/CBNZ taken/not-taken (forward-only per spec A4-103)
@   [11] PUSH {r4,lr} / POP {r4,pc} / POP {pc} LoadWritePC returns
@
@ Protocol: prints "PASS"/"FAIL" to UART 0x40000000, then SVC-halts/spins.
@ Every encoding verified 16-bit against arm-none-eabi-as (docs/ENCODINGS.md).
@ NOTE: block [8] switches to .code 16 and it stays in effect for the rest of
@ the file — everything after it must remain 16-bit encodable (it is).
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
    @ [1] MOVS (register) T2: movs rd, rm sets N/Z, preserves C/V.
    movs r1, #0
    movs r2, r1          @ 0x000A: r2 = 0; Z=1, N=0
    bne  .Le1            @ Z=1 -> not taken
    bmi  .Le1            @ N=0 -> not taken
    movs r1, #128
    lsls r1, #24         @ r1 = 0x80000000
    movs r2, r1          @ N=1, Z=0
    bpl  .Le1            @ N=1 -> not taken
    movs r4, #7
    movs r5, r4          @ 0x002C: Z=0, N=0
    beq  .Le1
    @ C preserved (C=1 via non-borrowing subs)
    movs r3, #5
    subs r3, #3          @ C=1
    movs r2, r1          @ movs must not touch C
    bcc  .Le1
    @ V preserved (V=1 via signed overflow)
    movs r6, #64
    lsls r6, #24         @ r6 = 0x40000000
    adds r6, r6          @ 0x80000000: V=1 (pos+pos=neg)
    movs r2, r1          @ movs must not touch V
    bvc  .Le1
    b    .L2
.Le1:
    b    fail

    @ [2] MOV (register) T1: high regs and SP round trip (0x46xx, no flags).
.L2:
    movs r0, #205
    mov  r9, r0          @ 0x4681
    mov  r8, r9          @ 0x46C8
    mov  r0, r8          @ 0x4640
    cmp  r0, #205
    bne  .Le2
    mov  r1, sp          @ 0x4669: r1 = SP
    mov  r4, sp          @ 0x466C
    sub  sp, #4          @ 0xB081
    mov  sp, r4          @ 0x46A5
    mov  r0, sp          @ 0x4668
    cmp  r0, r1
    bne  .Le2
    b    .L3
.Le2:
    b    fail

    @ [3] ADD/SUB (register) T1 (0x18xx/0x1Axx): sets N/Z/C/V outside IT.
.L3:
    movs r0, #5
    movs r1, #7
    adds r0, r1          @ 0x1840: r0 = 12; C=0, V=0
    bcs  .Le3            @ fail if C==1 (wrong state)
    bvs  .Le3            @ fail if V==1 (wrong state)
    cmp  r0, #12
    bne  .Le3
    movs r0, #10
    subs r0, r1          @ 0x1A40: r0 = 3 (no borrow: C=1)
    bcc  .Le3
    cmp  r0, #3
    bne  .Le3
    movs r0, #64         @ 0x40000000 + 0x40000000 = 0x80000000
    lsls r0, #24
    movs r1, #64
    lsls r1, #24
    adds r0, r1          @ V=1
    bvc  .Le3
    b    .L4
.Le3:
    b    fail

    @ [4] ADC/SBC (register) T1 in place: Rd = Rd +/- Rm +/- C.
    @     SBC subtracts NOT(C): C=1 -> no extra subtract, C=0 -> one more.
.L4:
    movs r2, #10
    movs r1, #5
    movs r3, #5
    subs r3, #3          @ C=1
    adcs r2, r1          @ 0x414A: r2 = 10+5+1 = 16; no carry out
    cmp  r2, #16
    bne  .Le4
    movs r2, #0
    subs r2, #1          @ r2 = 0xFFFFFFFF (C=0 from borrow)
    movs r1, #1
    adcs r2, r1          @ r2 = 0xFFFFFFFF+1+0 = 0; C=1
    bcc  .Le4
    cmp  r2, #0
    bne  .Le4
    @ SBC with C=1: r2 = 10 - 3 = 7
    movs r2, #10
    movs r1, #3
    movs r3, #5
    subs r3, #3          @ C=1
    sbcs r2, r1          @ 0x418A
    cmp  r2, #7
    bne  .Le4
    @ SBC with C=0: r2 = 10 - 3 - 1 = 6
    movs r2, #10
    movs r3, #5
    subs r3, #7          @ 5-7 borrows -> C=0
    sbcs r2, r1          @ r1 still 3
    cmp  r2, #6
    bne  .Le4
    @ SBC borrow: 0 - 1 - 1 = 0xFFFFFFFE with C=0
    movs r2, #0
    movs r1, #1
    movs r3, #3
    subs r3, #5          @ C=0
    sbcs r2, r1          @ N=1, C=0
    bpl  .Le4
    bcs  .Le4
    b    .L5
.Le4:
    b    fail

    @ [5] TST/CMN/CMP (register): TST C passthrough (Shift_C LSL#0), CMN/CMP
    @     full NVCC, CMP T2 (0x45xx) with one high operand.
.L5:
    movs r3, #5
    subs r3, #3          @ C=1
    movs r0, #240        @ 0xF0
    movs r1, #51         @ 0x33
    tst  r0, r1          @ 0x4208: 0x30 -> N=0, Z=0; C stays 1
    bcc  .Le5
    bmi  .Le5
    beq  .Le5
    movs r1, #15         @ 0xF0 & 0x0F = 0 -> Z=1
    tst  r0, r1
    bne  .Le5
    movs r0, #5          @ CMN: 5+7 = 12 -> N=0, Z=0, C=0, V=0
    movs r1, #7
    cmn  r0, r1          @ 0x42C8
    beq  .Le5            @ fail if Z==1 (wrong state)
    bcs  .Le5            @ fail if C==1 (wrong state)
    bvs  .Le5            @ fail if V==1 (wrong state)
    bmi  .Le5            @ fail if N==1 (wrong state)
    movs r0, #64         @ CMN overflow: 0x40000000*2 = 0x80000000 -> V=1
    lsls r0, #24
    movs r1, #64
    lsls r1, #24
    cmn  r0, r1
    bvc  .Le5
    movs r0, #5          @ CMP T1: 5-7 -> N=1, C=0 (borrow), V=0
    movs r1, #7
    cmp  r0, r1          @ 0x4288
    bpl  .Le5            @ fail if N==0 (wrong state)
    bcs  .Le5            @ fail if C==1 (wrong state)
    bvs  .Le5            @ fail if V==1 (wrong state)
    movs r0, #1          @ CMP T2 (0x45C8): r8 == r9 -> Z=1
    mov  r8, r0          @ 0x4640
    movs r0, #1
    mov  r9, r0          @ 0x4681
    cmp  r8, r9
    bne  .Le5
    b    .L6
.Le5:
    b    fail

    @ [6] Register shifts (in place, amount from Rm): LSL/LSR/ASR/ROR T2
    @     (0x40xx/0x41xx) incl. Shift_C edges: amount 0<x<32, x==32, x>32.
.L6:
    movs r0, #1
    movs r1, #4
    lsls r0, r1          @ 0x4088: r0 = 16; C = x[28] = 0
    bcs  .Le6            @ fail if C==1 (check before cmp clobbers C)
    movs r2, #16
    cmp  r0, r2
    bne  .Le6
    movs r0, #1          @ LSL by 32: result 0, C = x[0] = 1 (LSL_C)
    movs r1, #32
    lsls r0, r1
    bne  .Le6            @ Z=1
    bcc  .Le6            @ C=1
    movs r0, #1          @ LSL by 33: result 0, C = 0
    movs r1, #33
    lsls r0, r1
    bne  .Le6
    bcs  .Le6
    movs r0, #128        @ 0x80000000
    lsls r0, #24
    movs r1, #4
    lsrs r0, r1          @ 0x40C8: r0 = 0x08000000; C = x[3] = 0
    bcs  .Le6            @ fail if C==1 (check before cmp clobbers C)
    movs r2, #8
    lsls r2, #24
    cmp  r0, r2
    bne  .Le6
    movs r0, #128        @ LSR by 32: result 0, C = x[31] = 1
    lsls r0, #24
    movs r1, #32
    lsrs r0, r1
    bne  .Le6
    bcc  .Le6
    movs r0, #128        @ ASR by 32: result 0xFFFFFFFF, C = x[31] = 1
    lsls r0, #24
    movs r1, #32
    asrs r0, r1          @ 0x4108
    bpl  .Le6            @ N=1
    bcc  .Le6            @ C=1
    movs r0, #128        @ ASR by 1: 0x80000000 -> 0xC0000000; C = x[0] = 0
    lsls r0, #24
    movs r1, #1
    asrs r0, r1
    bpl  .Le6
    bcs  .Le6
    movs r0, #1          @ ROR by 32: unchanged, C = result[31] = 0 (ROR_C)
    movs r1, #32
    rors r0, r1          @ 0x41C8
    bcs  .Le6            @ fail if C==1 (check before cmp clobbers C)
    movs r2, #1
    cmp  r0, r2
    bne  .Le6
    movs r0, #1          @ ROR by 4: 1 -> 0x10000000; C = result[31] = 0
    movs r1, #4
    rors r0, r1
    bcs  .Le6            @ fail if C==1 (check before cmp clobbers C)
    movs r2, #16
    lsls r2, #24
    cmp  r0, r2
    bne  .Le6
    b    .L7
.Le6:
    b    fail

    @ [7] ADD/SUB SP imm7 (0xB0xx): no flags written.
.L7:
    mov  r1, sp
    add  sp, #8          @ 0xB002
    add  sp, #124        @ 0xB01F
    sub  sp, #128        @ 0xB0A0
    sub  sp, #4          @ 0xB081 — net 0, SP restored
    mov  r0, sp
    cmp  r0, r1
    bne  .Le7
    movs r2, #0          @ Z=1; SP arithmetic must leave flags alone
    add  sp, #4
    bne  .Le7
    sub  sp, #4
    b    .L8
.Le7:
    b    fail

    @ [8] ADR T1 (0xA0xx): Rd = Align(PC+4, 4) + 4*imm8. gas only emits the
    @     16-bit form under .code 16 with a multiple-of-4 forward offset, so
    @     the block is 4-byte aligned and the target sits exactly at
    @     Align(PC+4,4) -> imm8 = 0 (0xA000). The target byte is proven via
    @     ldrb. .code 16 stays in effect for the rest of the file.
.L8:
    .align 2
    .code 16
    adr  r0, .L8t        @ 0xA000: r0 = Align(A+4,4) = A+4
    b    .L8c            @ skip the literal byte below
.L8t:
    .byte 90             @ 'Z' — the byte ADR must point at
    .byte 0              @ pad so .L8c stays halfword-aligned
.L8c:
    ldrb r1, [r0]
    cmp  r1, #90
    bne  .Le8
    b    .L9
.Le8:
    b    fail

    @ [9] IT 4-slot block (iteee: first=eq, slots 2-4=ne) + ITSTATE clear.
.L9:
    movs r4, #17
    movs r5, #34
    movs r6, #51
    movs r2, #0          @ init: slot 2 must skip (r2 stays 0)
    movs r3, #0          @ init: slot 3 must skip (r3 stays 0)
    movs r0, #0          @ Z=1: slot 1 (eq) runs, slots 2-4 (ne) skip
    iteee eq
    moveq r1, r4         @ slot 1: r1 = 17
    movne r2, r5         @ slot 2: skip
    movne r3, r6         @ slot 3: skip
    movne r2, r6         @ slot 4: skip (r2 stays 0)
    cmp  r1, #17
    bne  .Le9
    cmp  r2, #0
    bne  .Le9
    cmp  r3, #0
    bne  .Le9
    movs r2, #99         @ ITSTATE cleared: this runs unconditionally
    cmp  r2, #99
    bne  .Le9
    movs r1, #0          @ clear stale r1 (sets Z=1, fixed by the next movs)
    movs r0, #1          @ Z=0: slot 1 (eq) skips, slots 2-4 (ne) run
    iteee eq
    moveq r1, r5         @ slot 1: skip -> r1 stays 0
    movne r2, r4         @ slot 2: r2 = 17
    movne r3, r5         @ slot 3: r3 = 34
    movne r1, r6         @ slot 4: r1 = 51
    cmp  r1, #51
    bne  .Le9
    cmp  r2, #17
    bne  .Le9
    cmp  r3, #34
    bne  .Le9
    b    .L10
.Le9:
    b    fail

    @ [10] CBZ/CBNZ forward, taken and not-taken (0xB1/0xB9, i:imm5 << 1).
    @      Taken cases must branch forward; not-taken cases must fall through.
.L10:
    movs r0, #0
    cbz  r0, .L10a       @ taken (r0 == 0)
    b    .Le10           @ reached only if cbz failed to branch
.L10a:
    movs r0, #1
    cbz  r0, .Le10       @ must NOT branch (r0 == 1); falls through when not:
    movs r2, #1
    cbnz r2, .L10b       @ taken (r2 == 1)
    b    .Le10           @ reached only if cbnz failed to branch
.L10b:
    movs r2, #0
    cbnz r2, .Le10       @ must NOT branch (r2 == 0); falls through when not:
    b    .L11
.Le10:
    b    fail

    @ [11] PUSH {r0} / POP {pc} and PUSH {r4,lr} / POP {r4,pc}: LoadWritePC
    @      returns (literal pool carries target|1).
.L11:
    mov  r1, sp
    ldr  r0, .Lret1      @ r0 = .Lret1t + 1
    push {r0}            @ 0xB401
    pop  {pc}            @ 0xBD00 -> .Lret1t
    b    .Le11           @ must not reach
.Lret1t:
    mov  r0, sp
    cmp  r0, r1
    bne  .Le11
    movs r4, #77
    mov  r1, sp
    ldr  r0, .Lret2      @ r0 = .Lret2t + 1
    mov  lr, r0          @ 0x4686
    push {r4, lr}        @ 0xB510
    pop  {r4, pc}        @ 0xBD10 -> .Lret2t, r4 restored
    b    .Le11
.Lret2t:
    cmp  r4, #77
    bne  .Le11
    mov  r0, sp
    cmp  r0, r1
    bne  .Le11
    b    pass            @ all blocks passed
.Le11:
    b    fail

pass:
    PUTC 80              @ 'P'
    PUTC 65              @ 'A'
    PUTC 83              @ 'S'
    PUTC 83              @ 'S'
    svc  #0

fail:
    PUTC 70              @ 'F'
    PUTC 65              @ 'A'
    PUTC 73              @ 'I'
    PUTC 76              @ 'L'
    b    .

    @ ---- literal pool (4-byte aligned for LDR-literal base) ----
    .align 2
.Lret1:  .word .Lret1t + 1
.Lret2:  .word .Lret2t + 1