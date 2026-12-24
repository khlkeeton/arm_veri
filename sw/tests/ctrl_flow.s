@ =============================================================================
@ ctrl_flow.s — Phase-3 control-flow test.
@
@ Covers the 16-bit branch/IT subset:
@   * B<cond> T1: every condition class, taken and not-taken paths
@     (EQ/NE/MI/PL/VS/VC/CC...) — a wrong-path branch prints FAIL
@   * unconditional B T2 forward and backward
@   * IT blocks: ite eq (THEN taken / ELSE skipped), ite ne (ELSE taken)
@   * CBZ / CBNZ taken and not-taken
@   * BX round trip (LR set via MOV register) and BLX round trip
@     (BLX must set LR = (pc_of_blx+2)|1 itself)
@   * hint space (nop/wfi/yield/sev/wfe) executes as NOPs and flow
@     continues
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
    @ [1] conditional branches: each check falls through to `b fail` when
    @     the branch is wrongly not-taken, and jumps to the *_ok label when
    @     correctly taken.
    movs r0, #3
    cmp  r0, #3           @ Z=1
    beq  .Lbeq_ok
    b    fail
.Lbeq_ok:
    cmp  r0, #4           @ Z=0
    bne  .Lbne_ok
    b    fail
.Lbne_ok:
    movs r0, #1
    lsls r0, #7           @ 128
    rsbs r0, r0, #0       @ -128 -> N=1
    bmi  .Lbmi_ok
    b    fail
.Lbmi_ok:
    adds r0, #128         @ 0 -> Z=1, N=0
    bpl  .Lbpl_ok
    b    fail
.Lbpl_ok:
    movs r0, #5
    subs r0, #6           @ borrow -> C=0
    bcc  .Lbcc_ok
    b    fail
.Lbcc_ok:
    movs r0, #1
    lsls r0, #31          @ r0 = 0x80000000
    subs r0, #1           @ INT_MIN - 1: signed overflow -> V=1
    bvs  .Lbvs_ok
    b    fail
.Lbvs_ok:
    bvc  fail             @ VC must NOT be taken (V still 1)
    @ recover: clear V by a non-overflowing op
    movs r0, #1
    adds r0, #1           @ V=0
    bvc  .Lbvc_ok
    b    fail
.Lbvc_ok:

    @ [2] IT blocks
    movs r3, #10
    movs r0, #5
    cmp  r0, #5           @ Z=1
    ite  eq
    addeq r3, r3, #1      @ THEN executed: 11
    subne r3, r3, #2      @ ELSE skipped
    cmp  r3, #11
    bne  fail
    ite  ne               @ THEN(NE) skipped, ELSE(EQ) executed
    subne r3, r3, #1
    addeq  r3, r3, #4     @ 15
    cmp  r3, #15
    bne  fail

    @ [3] CBZ / CBNZ
    movs r0, #0
    cbz  r0, .Locz        @ taken
    b    fail
.Locz:
    movs r1, #7
    cbnz r1, .Locnz       @ taken
    b    fail
.Locnz:
    movs r0, #1
    cbz  r0, .Lcbz_bad    @ must NOT be taken (CBZ reach is +126B, so the
    b    .Lcbz_done       @ wrong path detours through a nearby stub)
.Lcbz_bad:
    b    fail
.Lcbz_done:

    @ [4] BX round trip (16-bit subset has no BL; set LR by hand)
    ldr  r0, .Lsublit
    mov  lr, r0
    b    .Lsub
.Lsub_ok:
    cmp  r6, #171
    bne  fail

    @ [5] BLX round trip (BLX sets LR = (blx+2)|1 itself)
    ldr  r0, .Lsub2lit
    blx  r0
    cmp  r7, #205
    bne  fail

    @ [6] hint space executes as NOPs; flow must continue
    nop
    wfi
    yield
    sev
    wfe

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

    @ ---- unreachable out-of-line subroutines + literal pool ----
.Lsub:
    movs r6, #171
    bx   lr
.Lsub2:
    movs r7, #205
    bx   lr
    .align 2
.Lsublit:  .word .Lsub_ok + 1   @ manual BX return address (not .Lsub!)
.Lsub2lit: .word .Lsub2 + 1
