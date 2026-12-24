@ =============================================================================
@ coverage32.s — Phase 5: 32-bit Thumb-2 coverage (branches first).
@
@ Exercises the 32-bit dispatch path (hw1[15:11] in {11101,11110,11111} ->
@ second halfword fetch) and the unconditional B/BL .W decoders:
@   [A] b.w  forward, ~4100 offset  (imm10 path; the entry jump into main)
@   [1] b.w  forward, small offset   (imm11 path, S=0)
@   [2] b.w  backward loop           (S=1 sign path)
@   [3] bl.w forward + bx lr         (LR = (branch base)|1, return)
@
@ Only UNCONDITIONAL B/BL .W are decoded in this phase, so every conditional
@ branch below targets a label within 16-bit range; the far entry jump is the
@ only 32-bit branch besides the .W forms under test.
@
@ imm32 = SignExtend(S:I1:I2:imm10:imm11:'0'), S=ir[10], imm10=ir[9:0],
@ J1=ir2[13], J2=ir2[11], imm11=ir2[10:0], I1=~(J1^S), I2=~(J2^S).
@ Branch base = epc+4 (PC of the instruction after the .W).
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
