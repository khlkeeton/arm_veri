@ =============================================================================
@ unit1.s — instruction image for tb_core scenario 1 (reset vectors + mixed
@ datapath program ending in SVC). Assembled with:
@   arm-none-eabi-as -mcpu=cortex-m3 -mthumb -EL
@   arm-none-eabi-ld -T scripts/test.ld -e 0
@   arm-none-eabi-objcopy -O binary
@   python3 scripts/bin2memh.py -> tb/data/core_unit.hex
@
@ Every instruction must stay 16-bit (Phase 3 subset). Wrong-path branches
@ loop forever (`b .`) so the testbench cycle cap turns any flow error into
@ a timeout failure. Survivor registers are never clobbered after their
@ assignment; intermediate results are checkpointed to SRAM words 14..29.
@ =============================================================================
    .syntax unified

    .section .vectors, "a"
    .word 0x20001000            @ initial MSP (inside the 8K SRAM of tb_core)
    .word 0x00000009            @ reset vector -> start (0x08 | Thumb bit)

    .section .text
    .align 2
    .global start
    .type start, function
start:
    @ [1] ALU + flags + conditional flow
    movs    r0, #1              @ r0 = 1
    movs    r1, #0              @ r1 = 0, Z=1
    adds    r2, r0, #7          @ r2 = 8
    subs    r3, r2, #3          @ r3 = 5
    adds    r4, r2, r3          @ r4 = 13 (S suffix: gas emits 16-bit T1;
    subs    r5, r4, r3          @ r5 = 8   @ bare 3-op add/sub force .W)
    cmp     r5, #8              @ Z=1
    beq     .L1t                @ taken
    b       .                   @ hang if not taken
.L1t:
    movs    r6, #0xEE           @ r6 = 238 (survivor)
    cmp     r6, #0xEE           @ Z=1
    bne     .                   @ hang if taken

    @ [2] base pointer for SRAM checkpoints
    ldr     r7, .Lbase          @ r7 = 0x20000000

    @ [3] shifts
    movs    r0, #1
    lsls    r0, #4              @ r0 = 16
    str     r0, [r7, #0x6C]     @ w27 = 16
    movs    r0, #1
    lsls    r0, #7              @ r0 = 128
    rsbs    r0, r0, #0          @ r0 = -128 (0xFFFFFF80)
    asrs    r1, r0, #4          @ r1 = -8
    str     r1, [r7, #0x70]     @ w28 = 0xFFFFFFF8
    lsrs    r2, r0, #4          @ r2 = 0x0FFFFFF8
    str     r2, [r7, #0x74]     @ w29 = 0x0FFFFFF8

    @ [4] extend / reverse (literals)
    ldr     r3, .Lw             @ r3 = 0x12345678
    rev     r0, r3              @ 0x78563412
    str     r0, [r7, #0x68]     @ w26
    rev16   r1, r3              @ 0x34127856
    str     r1, [r7, #0x64]     @ w25
    revsh   r2, r3              @ 0x00007856
    str     r2, [r7, #0x60]     @ w24
    ldr     r3, .Lw2            @ r3 = 0xFFFF8000
    sxth    r0, r3              @ 0xFFFF8000
    str     r0, [r7, #0x5C]     @ w23
    uxth    r1, r3              @ 0x00008000
    str     r1, [r7, #0x58]     @ w22
    movs    r2, #0x80           @ r2 = 128
    sxtb    r2, r2              @ r2 = -128
    str     r2, [r7, #0x54]     @ w21 = 0xFFFFFF80
    uxtb    r1, r2              @ r1 = 128
    str     r1, [r7, #0x50]     @ w20 = 0x80

    @ [5] load / store single
    movs    r0, #0x12
    lsls    r0, #8              @ 0x1200
    adds    r0, #0x34           @ r0 = 0x1234
    str     r0, [r7, #0]        @ word0 = 0x1234
    ldr     r4, [r7, #0]        @ r4 = 0x1234
    str     r4, [r7, #0x4C]     @ w19 = 0x1234
    movs    r1, #0x80           @ r1 = 128
    strh    r1, [r7, #4]        @ word1 bytes[4:5] = 0x0080
    strb    r1, [r7, #6]        @ word1 byte[6] = 0x80 -> word1 = 0x00800080
    ldrh    r4, [r7, #4]        @ r4 = 0x80
    str     r4, [r7, #0x48]     @ w18 = 0x80
    ldrb    r4, [r7, #6]        @ r4 = 0x80
    str     r4, [r7, #0x44]     @ w17 = 0x80
    movs    r1, #6              @ (LDRSB has no 16-bit immediate form)
    ldrsb   r4, [r7, r1]        @ r4 = -128
    str     r4, [r7, #0x40]     @ w16 = 0xFFFFFF80
    movs    r1, #4
    ldr     r4, [r7, r1]        @ r4 = word1 = 0x00800080
    str     r4, [r7, #0x3C]     @ w15 = 0x00800080

    @ [6] SP-relative
    movs    r3, #0x55
    str     r3, [sp, #0]        @ 0x20001000 = 0x55 (word 0x400)
    str     r3, [sp, #4]        @ 0x20001004 = 0x55 (word 0x401)
    ldr     r5, [sp, #4]        @ r5 = 0x55

    @ [7] PUSH / POP
    push    {r4, r5}            @ SP=0x20000FF8: w3FE=r4, w3FF=r5
    pop     {r0, r1}            @ r0=word3FE, r1=0x55; SP=0x20001000

    @ [8] STM / LDM with writeback
    movs    r2, #0x22
    movs    r3, #0x33
    stmia   r7!, {r2, r3}       @ word0=0x22, word1=0x33; r7=0x20000008
    ldmia   r7!, {r4, r5}       @ r4=word2=0, r5=word3=0; r7=0x20000010

    @ [9] IT block (ITE eq: THEN taken, ELSE skipped)
    movs    r0, #5
    cmp     r0, #5              @ Z=1
    ite     eq
    addeq   r1, r1, #1          @ THEN: r1 = 0x55+1 = 0x56 (survivor)
    subne   r2, r2, #1          @ ELSE: skipped (r2 stays 0x22)
    str     r2, [r7, #0]        @ word4 = 0x22 (r7=0x20000010 here; proof
                                @ that subne did not run)

    @ [10] MUL
    movs    r3, #6
    movs    r4, #7
    muls    r3, r4              @ r3 = 42 (survivor)

    @ [11] CBZ / CBNZ
    movs    r0, #0
    cbz     r0, .Lcbz_ok        @ taken (r0 == 0)
    b       .                   @ hang if not taken
.Lcbz_ok:
    cbnz    r1, .Lcbnz_ok       @ taken (r1 = 0x56 != 0)
    b       .                   @ hang if not taken
.Lcbnz_ok:

    @ [12] BX round trip (LR set via MOV register — LDR-literal cannot
    @      target LR in the 16-bit subset)
    ldr     r0, .Lretlit        @ r0 = .Lretcode | 1
    mov     lr, r0              @ lr = return address | 1
    b       .Lsub
.Lretcode:
    movs    r2, #0xCD           @ survivor: BX returned here
    @ [13] BLX round trip (BLX sets LR = (epc+2)|1 itself)
    ldr     r0, .Lsub2lit       @ r0 = .Lsub2code | 1
    blx     r0                  @ lr = (blx+2)|1, pc = .Lsub2code
blxret:
    movs    r5, #0x99           @ survivor: BLX returned here (blx+2)
    @ [14] final flags + SVC halt
    movs    r0, #0
    cmp     r0, #0              @ N=0 Z=1 C=1 V=0
svcaddr:
    svc     #0                  @ HALT_SVC

    @ ---- unreachable out-of-line subroutines ----
.Lsub:
    movs    r0, #0x11
    bx      lr
.Lsub2code:
    movs    r4, #0xEF           @ survivor: BLX target body ran
    bx      lr                  @ return to blx+2 (blxret)

    @ ---- literals (4-byte aligned for LDR-literal base) ----
    .align 2
.Lw:
    .word 0x12345678
.Lw2:
    .word 0xFFFF8000
.Lbase:
    .word 0x20000000
.Lretlit:
    .word .Lretcode + 1
.Lsub2lit:
    .word .Lsub2code + 1