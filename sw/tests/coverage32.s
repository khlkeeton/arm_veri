@ =============================================================================
@ coverage32.s — Phase 5: 32-bit Thumb-2 coverage.
@
@ Exercises the 32-bit dispatch path (hw1[15:11] in {11101,11110,11111} ->
@ second halfword fetch) and the decoders built on it:
@   [A] b.w  forward, ~4100 offset  (imm10 path; the entry jump into main)
@   [1] b.w  forward, small offset   (imm11 path, S=0)
@   [2] b.w  backward loop           (S=1 sign path)
@   [3] bl.w forward + bx lr         (LR = (branch base)|1, return)
@   [4] movw / movt                  (imm16 = imm4:i:imm3:imm8, MOVT keeps
@                                     the low halfword; checked against
@                                     literal-pool ground truth)
@   [5] ldr.w literal                (forward small, backward, offset > 1020
@                                     proving imm12, and LoadWritePC via
@                                     ldr.w pc)
@
@ Only UNCONDITIONAL B/BL .W are decoded among branches, so every conditional
@ branch below targets a label within 16-bit range; the far entry jump is the
@ only 32-bit branch besides the .W forms under test.
@
@ imm32 = SignExtend(S:I1:I2:imm10:imm11:'0'), S=ir[10], imm10=ir[9:0],
@ J1=ir2[13], J2=ir2[11], imm11=ir2[10:0], I1=~(J1^S), I2=~(J2^S).
@ Branch base = epc+4 (PC of the instruction after the .W).
@ LDR literal .W base = Align(epc+4, 4), offset = +-ZeroExtend(imm12).
@
@ Protocol: prints "PASS"/"FAIL" to UART 0x40000000, then SVC-halts/spins.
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
    @ [A] b.w forward over a ~4100-byte gap: exercises imm10 (offset bit 12).
    b.w  .Lmain
    .space 4100           @ jumped over; keeps the entry offset >= 4096

.Lmain:
    @ [1] b.w forward, small offset: must land on .Lb1t and skip the movs.
    movs r0, #1
    b.w  .Lb1t
    movs r0, #99          @ skipped by the branch
.Lb1t:
    cmp  r0, #1
    bne  fail

    @ [2] b.w backward loop: subs/beq exit, b.w loops while r1 != 0.
    movs r1, #3
.Lb2l:
    subs r1, #1
    beq  .Lb2d            @ r1 == 0 -> exit
    b.w  .Lb2l            @ backward b.w (S=1)
.Lb2d:
    cmp  r1, #0
    bne  fail

    @ [3] bl.w forward into a subroutine that returns via bx lr.
    movs r0, #0
    bl.w .Lb3s
    cmp  r0, #42          @ subroutine must have set r0 = 42
    bne  fail
    b    .Lb3n
.Lb3s:
    movs r0, #42
    bx   lr               @ LR = (branch base)|1 -> back to the cmp above
.Lb3n:

    @ [4] MOVW / MOVT: imm16 = imm4:i:imm3:imm8; MOVT writes the top halfword
    @ and keeps the bottom. Ground truth comes from the literal pool so the
    @ check is independent of how the value was built.
    movw r0, #0x1234
    movt r0, #0xABCD      @ r0 = 0xABCD1234 (low halfword overwritten)
    ldr.w r1, .Lexp4
    cmp  r0, r1
    bne  fail
    movw r2, #0x005A
    movt r2, #0x00FF      @ r2 = 0x00FF005A (low halfword preserved)
    ldr.w r3, .Lexp4b
    cmp  r2, r3
    bne  fail

    @ [5] LDR (literal) .W: forward small, backward, far (> 1020 bytes, so
    @ the offset must be imm12, not imm8*4), then LoadWritePC.
    b    .Lw5ent          @ skip the backward pool below
    .align 2
.Lw5pool:
    .long 0xA5            @ backward literal value (165)
.Lw5ent:
    ldr.w r0, .Lw5a       @ forward, small offset
    cmp  r0, #0x5A
    bne  fail
    ldr.w r0, .Lw5pool    @ backward (negative offset, U=0)
    cmp  r0, #0xA5
    bne  fail
    ldr.w r0, .Lw5far     @ forward offset > 1020 (imm12 path)
    cmp  r0, #0x3C
    bne  fail
    ldr.w pc, .Lw5pc      @ LoadWritePC: PC = word|1 -> .Lw5tgt
    movs r0, #99          @ skipped by the loaded branch
.Lw5tgt:
    movs r2, #7
    cmp  r2, #7
    bne  fail

    b    pass

fail:
    PUTC 70               @ 'F'
    PUTC 65               @ 'A'
    PUTC 73               @ 'I'
    PUTC 76               @ 'L'
    b    .

pass:
    PUTC 80               @ 'P'
    PUTC 65               @ 'A'
    PUTC 83               @ 'S'
    PUTC 83               @ 'S'
    svc  #0

    @ ---- literal pools (never reached: pass halts via SVC first) ----
    .align 2
.Lexp4:
    .long 0xABCD1234
.Lexp4b:
    .long 0x00FF005A
.Lw5a:
    .long 0x5A
.Lw5pc:
    .long .Lw5tgt + 1     @ Thumb bit set, per interworking rules
    .space 2000           @ keeps .Lw5far beyond the 1020-byte imm8*4 range
.Lw5far:
    .long 0x3C
