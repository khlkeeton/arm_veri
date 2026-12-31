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
@   [6] data processing (modified immediate): the ten Table A5-10 ops with
@                                     the MOV/MVN/TST/TEQ/CMN/CMP aliases,
@                                     all four expansion pattern classes +
@                                     rotations, flag rules (expansion carry
@                                     for logicals, AddWithCarry for
@                                     arithmetic) and the ADD/SUB SP forms.
@                                     Ground truth from the literal pool.
@   [7] data processing (plain binary immediate): ADDW/SUBW imm12 packing
@                                     (i bit, imm3 != 0), the no-flags rule,
@                                     the SP form and high Rd, plus the
@                                     32-bit ADR (ADD form forward, SUB form
@                                     backward) checked against the pool.
@   [8] LDR/STR (immediate) .W: Rn-base word load/store with imm12 up to
@                                     4092, the SP-relative (Rn==13) form,
@                                     and LoadWritePC via ldr.w pc.
@   [9] data processing (shifted register): the five logical ops with pool
@                                     ground truth plus shifted operand2,
@                                     all four shift types and rrx (after a
@                                     C=1 setup), the arithmetic flag forms,
@                                     the TST/TEQ/CMP/CMN aliases, the
@                                     MOV/MVN shells and the ADD/SUB SP
@                                     forms with an SP read-back.
@   [10] byte/halfword immediate .W: LDRB/LDRH/STRB/STRH .W (byte-lane and
@                                     halfword steering, zero extension),
@                                     LDRSB/LDRSH .W (sign extension), the
@                                     SP-relative and imm12-maximum forms,
@                                     and the PC-relative literal forms of
@                                     all four sizes.
@   [11] load/store indexing forms: the 32-bit register offsets (Rm LSL
@                                     #0-3 with zero/sign extension), the
@                                     T3 unindexed negative offsets (no
@                                     writeback), post-indexed pointer
@                                     walks, pre-indexed push/pop stacks
@                                     and the SP-relative / imm8-extreme
@                                     forms.
@   [12] 32-bit multiply/divide family: MUL (the MLA-slot Ra==1111
@                                     redirect), MLA/MLS, UMULL/SMULL
@                                     (the signed/unsigned high-word
@                                     distinction), SDIV/UDIV (truncate
@                                     toward zero, divisor-zero and
@                                     overflow corners) and the proof
@                                     that none of them writes flags.
@   [13] 32-bit LDM/STM family: LDM/LDMIA, STM/STMIA, LDMDB, STMDB
@                                     (IA/DB addressing, writeback
@                                     rules, push.w/pop.w, the
@                                     LDM-with-PC branch and flag
@                                     immunity).
@   [14] conditional B<c>.W (T3): the own-cond-field rule (NE taken /
@                                     not taken, LT vs GE on live
@                                     flags) and a backward bne.w loop.
@   [15] bit-field data processing: SBFX/UBFX/BFI/BFC (sign/zero
@                                     extension, mid-register
@                                     insert/clear, flag immunity).
@   [16] SSAT/USAT saturating data processing (signed/unsigned clamp
@                                     corners, the #1/#32 and #0
@                                     extremes, the optional LSL
@                                     shift, and flag immunity — no
@                                     N/Z/C/V writes).
@   [17] 32-bit hints and miscellaneous control: NOP/YIELD/WFE/WFI/
@                                     SEV/CSDB/DBG and CLREX/DSB/DMB/
@                                     ISB/SSBB/PSSBB all execute as
@                                     NOPs here (no event register,
@                                     power management or observable
@                                     barrier ordering), the
@                                     unallocated-hint NOP rule and
@                                     the A5-143 don't-care corners.
@   [18] T-variant (unprivileged) load/store family: LDRBT/LDRHT/LDRT/
@                                     LDRSBT/LDRSHT/STRT/STRBT/STRHT
@                                     (hw2 = Rt 1110 imm8: unindexed
@                                     add of imm8, no writeback) on the
@                                     SoC 32-bit fetch path, with value,
@                                     lane-steering and flag-immunity
@                                     checks.
@
@ Unconditional B/BL .W (T4) are decoded since step [A]; conditional
@ B<cond>.W (T3) joined in step [14].  Blocks [1]-[13] predate T3 and
@ keep the +-256 trampoline pattern for their 16-bit conditional
@ branches: blocks [1]-[5] share .Lfailtr, block [6] uses local
@ .L6a/.L6b/.L6c, block [9] uses .L9ta-.L9tf and block [10] uses
@ .L10ta-.L10te. Each trampoline hops to fail with a plain 16-bit B
@ (11-bit offset, +-2048).  Blocks [14]-[18] postdate T3 and branch to
@ fail with .w (T3) directly, so no trampolines.  The far entry jump
@ (b.w .Lmain) is the only other pre-step-14 32-bit branch.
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
    bne  .Lfailtr

    @ [2] b.w backward loop: subs/beq exit, b.w loops while r1 != 0.
    movs r1, #3
.Lb2l:
    subs r1, #1
    beq  .Lb2d            @ r1 == 0 -> exit
    b.w  .Lb2l            @ backward b.w (S=1)
.Lb2d:
    cmp  r1, #0
    bne  .Lfailtr

    @ [3] bl.w forward into a subroutine that returns via bx lr.
    movs r0, #0
    bl.w .Lb3s
    cmp  r0, #42          @ subroutine must have set r0 = 42
    bne  .Lfailtr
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
    bne  .Lfailtr
    movw r2, #0x005A
    movt r2, #0x00FF      @ r2 = 0x00FF005A (low halfword preserved)
    ldr.w r3, .Lexp4b
    cmp  r2, r3
    bne  .Lfailtr

    @ [5] LDR (literal) .W: forward small, backward, far (> 1020 bytes, so
    @ the offset must be imm12, not imm8*4), then LoadWritePC.
    b    .Lw5ent          @ skip the backward pool below
    .align 2
.Lw5pool:
    .long 0xA5            @ backward literal value (165)
.Lw5ent:
    ldr.w r0, .Lw5a       @ forward, small offset
    cmp  r0, #0x5A
    bne  .Lfailtr
    ldr.w r0, .Lw5pool    @ backward (negative offset, U=0)
    cmp  r0, #0xA5
    bne  .Lfailtr
    ldr.w r0, .Lw5far     @ forward offset > 1020 (imm12 path)
    cmp  r0, #0x3C
    bne  .Lfailtr
    ldr.w pc, .Lw5pc      @ LoadWritePC: PC = word|1 -> .Lw5tgt
    movs r0, #99          @ skipped by the loaded branch
.Lw5tgt:
    movs r2, #7
    cmp  r2, #7
    bne  .Lfailtr

    @ Shared fail trampoline for blocks [1]-[5]. A conditional B<cond> carries
    @ only an 8-bit offset (+-256 bytes), and block [6] pushes fail past that,
    @ so those conditionals branch here and this single instruction hops on to
    @ fail. Block [6]'s own conditionals use the same trick with their local
    @ trampolines (.L6a/.L6b/.L6c below). The plain 16-bit unconditional B has
    @ an 11-bit offset (+-2048), so 'b fail' (~262 bytes) is comfortably in range.
    b      .Ltrskip
.Lfailtr:
    b      fail
.Ltrskip:

    @ ---- [6] Data processing (modified immediate), Table A5-10 ----
    @ hw1 = 11110 i op S Rn, hw2 = 0 imm3 Rd imm8; imm12 = i:imm3:imm8.
    @ Every conditional branch below stays within 16-bit range and targets a
    @ local trampoline (b fail): gas would otherwise promote far conditional
    @ branches to the undecoded .W form.
    @ 6a: logical ops (S=0), '00'-pattern immediates.
    movw r0, #0x00F0
    and.w  r1, r0, #0x003C
    cmp    r1, #0x30
    bne    .L6ta
    orr.w  r1, r0, #0x000F
    cmp    r1, #0xFF
    bne    .L6ta
    eor.w  r1, r0, #0x003C
    cmp    r1, #0xCC
    bne    .L6ta
    bic.w  r1, r0, #0x00F0
    cmp    r1, #0
    bne    .L6ta
    orn.w  r1, r0, #0x000F
    ldr.w  r2, .Lexp6orn
    cmp    r1, r2
    bne    .L6ta
    b      .L6b
.L6ta:
    b      fail
.L6b:
    @ 6b: MOV/MVN aliases + expansion patterns (constants movw cannot hold).
    mov.w  r1, #0x77777777
    ldr.w  r2, .Lexp6a
    cmp    r1, r2
    bne    .L6tb
    mov.w  r1, #0x00770077
    ldr.w  r2, .Lexp6b
    cmp    r1, r2
    bne    .L6tb
    mov.w  r1, #0x77007700
    ldr.w  r2, .Lexp6c
    cmp    r1, r2
    bne    .L6tb
    mvn.w  r1, #0
    cmp    r1, #-1
    bne    .L6tb
    b      .L6c
.L6tb:
    b      fail
.L6c:
    @ 6c: flag-setting forms.  Logical: C from the expansion (rot 8 -> 1,
    @ rot 31 -> 0, '00'-pattern -> carry-in passthrough), V unchanged.
    movs.w r1, #0x80000000     @ rot 8: N=1 Z=0 C=1
    bpl    .L6tc               @ fail if N=0
    beq    .L6tc               @ fail if Z=1
    bcc    .L6tc               @ fail if C=0
    movs.w r1, #0x00000100     @ rot 31: C=0 (rotation carry-out)
    bcs    .L6tc
    movs.w r2, #0x00000080     @ '00' pattern: C passes through (stays 0)
    bcs    .L6tc
    movw   r3, #0x0030
    tst.w  r3, #0x00C0         @ 0x30 & 0xC0 = 0 -> Z=1
    bne    .L6tc
    teq.w  r3, #0x0030         @ 0x30 ^ 0x30 = 0 -> Z=1
    bne    .L6tc
    @ 6d: arithmetic: C/V from AddWithCarry; CMN overflow, CMP borrow.
    mov.w  r3, #0x80000000
    cmn.w  r3, #0x80000000     @ wraps to 0: Z=1 C=1 V=1 N=0
    bne    .L6tc
    bcc    .L6tc
    bvc    .L6tc
    movw   r3, #0x0030
    cmp.w  r3, #0x0031         @ borrow: N=1 C=0 V=0
    bcs    .L6tc               @ fail if C=1
    bvs    .L6tc               @ fail if V=1
    @ 6e: plain arithmetic + carry chain.
    movw   r3, #0x000A
    add.w  r4, r3, #0x0005
    cmp    r4, #15
    bne    .L6tc
    sub.w  r4, r3, #0x0003
    cmp    r4, #7
    bne    .L6tc
    rsb.w  r4, r3, #0x0003     @ 3 - 10 = -7
    cmp    r4, #-7
    bne    .L6tc
    mvn.w  r4, #0              @ 0xFFFFFFFF
    adds.w r4, r4, #1          @ wraps: 0, C=1, Z=1
    bne    .L6tc
    bcc    .L6tc
    adcs.w r5, r4, #0x0001     @ 0 + 1 + 1 = 2
    cmp    r5, #2
    bne    .L6tc
    movs.w r4, #0x00000001     @ '00' pattern: C passthrough (1 from the cmp)
    sbcs.w r5, r4, #0x0002     @ 1 - 2 - !1 = -1; borrow-out C=0
    bcs    .L6tc
    cmp    r5, #-1             @ gas rewrites to cmn.w r5, #1 -> 0, Z=1
    bne    .L6tc
    @ 6f: ADD/SUB (SP +- immediate) T3 — d==13 is legal in this form.
    add.w  r5, sp, #8          @ r5 = sp+8
    sub.w  sp, sp, #8          @ sp -= 8 (legal d==13)
    add.w  r6, sp, #8          @ r6 = original sp
    add.w  r7, r6, #8          @ r7 = orig_sp + 8 == r5
    cmp    r5, r7              @ 16-bit CMP reg (gas keeps it 2 bytes; a
                               @ 2-operand sub would promote to an undecoded
                               @ SUB .W, so the compare is done via add.w+cmp)
    bne    .L6tc
    add.w  sp, sp, #8          @ restore sp
    b      .L6end
.L6tc:
    b      fail
.L6end:

    @ ---- [7] Data processing (plain binary immediate), Table A5-12 ----
    @ hw1 = 11110 i op Rn (op = ir[8:4]: 00000 = Add Wide, 01010 = Subtract
    @ Wide), hw2 = 0 imm3 Rd imm8; imm32 = ZeroExtend(imm12).  The T4 forms
    @ carry no S bit: no flags, no IT restrictions.  Rn == 1111 redirects to
    @ the 32-bit ADR (Align(PC,4) base).
    @ 7a: ADDW/SUBW arithmetic + imm12 packing (i bit, imm3 != 0).
    movw r0, #5
    addw r1, r0, #3              @ r1 = 8
    cmp  r1, #8
    bne  .L7ta
    subw r2, r0, #3              @ r2 = 2
    cmp  r2, #2
    bne  .L7ta
    addw r3, r0, #0x123          @ r3 = 0x128 (imm12 > 255, .W form)
    movw r4, #0x128
    cmp  r3, r4
    bne  .L7ta
    addw r5, r0, #0x800          @ r5 = 0x805 (i=1)
    movw r4, #0x805
    cmp  r5, r4
    bne  .L7ta
    addw r6, r0, #0xFFF          @ r6 = 0x1004 (i=1, imm3=111)
    movw r4, #0x1004
    cmp  r6, r4
    bne  .L7ta
    subw r7, r0, #0x123          @ r7 = 5 - 0x123 = -286
    ldr.w r4, .Lexp7neg
    cmp  r7, r4
    bne  .L7ta
    b    .L7b
.L7ta:
    b    fail
.L7b:
    @ 7b: the no-flags rule.  movs sets Z=1; addw/subw must leave it alone
    @ (their results would flip Z/N if flags were written).
    movs r0, #0                  @ Z=1
    addw r1, r0, #1              @ r1 = 1
    subw r2, r0, #1              @ r2 = -1
    bne  .L7tb                   @ fail if Z != 1
    b    .L7c
.L7tb:
    b    fail
.L7c:
    @ 7c: SP form (Rn==13 legal) + high Rd.
    addw r3, sp, #16             @ r3 = sp+16
    addw sp, sp, #16             @ sp += 16 (legal Rn==13)
    cmp  r3, sp
    bne  .L7tc
    subw sp, sp, #16             @ restore sp
    addw r12, r0, #8             @ r12 = 8 (high Rd, Rn==r0==0)
    cmp  r12, #8
    bne  .L7tc
    b    .L7d
.L7tc:
    b    fail
.L7d:
    @ 7d: 32-bit ADR.  ADD form (forward label) and SUB form (backward).
.L7back:
    nop                          @ backward target (address only)
    adr.w r2, .L7back            @ SUB form: r2 = Align(pc+4,4) - offset
    adr.w r1, .L7tgt             @ ADD form: r1 = Align(pc+4,4) + offset
    nop                          @ gap so the forward offset is non-zero
.L7tgt:
    nop                          @ forward target (address only)
    ldr.w r3, .Laddr7tgt
    cmp  r1, r3
    bne  .L7td
    ldr.w r3, .Laddr7back
    cmp  r2, r3
    bne  .L7td
    b    .L7end
.L7td:
    b    fail
.L7end:

    @ ---- [8] LDR/STR (immediate) .W, Table A5-5/T3 ----
    @ hw1 = 11111 000 1101 Rn (LDR) / 11111 000 1100 Rn (STR), hw2 = Rt
    @ imm12; address = Rn + ZeroExtend(imm12).  Rn==13 is the SP-relative
    @ form; LDR Rn==1111 is the literal form (block [5]); STR Rn==1111 is
    @ UNDEFINED.
    @ 8a: Rn-base word load/store, imm12 up to 4092 (> the 16-bit limit).
    movw r0, #0x0800
    movt r0, #0x2000             @ r0 = 0x20000800
    movw r1, #0xABCD
    movt r1, #0x1234             @ r1 = 0x1234ABCD
    str.w r1, [r0, #0]           @ mem[0x20000800] = 0x1234ABCD
    ldr.w r2, [r0, #0]           @ read back
    cmp  r2, r1
    bne  .L8ta
    str.w r1, [r0, #4092]        @ imm12 = 0xFFC (> 1020), mem[0x200017FC]
    ldr.w r3, [r0, #4092]        @ read back
    cmp  r3, r1
    bne  .L8ta
    b    .L8b
.L8ta:
    b    fail
.L8b:
    @ 8c: SP-relative .W (Rn==13).  sp = 0x20010000 (top of the 64K SRAM),
    @ so move it down first to keep [sp,#imm12] inside SRAM.
    subw sp, sp, #0x800          @ sp = 0x2000F800
    movw r1, #0xABCD
    movt r1, #0x1234             @ r1 = 0x1234ABCD
    str.w r1, [sp, #8]           @ store at 0x2000F808
    ldr.w r2, [sp, #8]           @ load back
    cmp  r2, r1
    bne  .L8tc
    addw sp, sp, #0x800          @ restore sp
    b    .L9
.L8tc:
    b    fail
.L9:
    @ ---- [9] Data processing (shifted register), Table A5-22 ----
    @ hw1 = 11101 0 op S Rn, hw2 = 0 imm3 Rd imm2 type Rm; operand2 =
    @ Shift(Rm, type, imm3:imm2) through the ALU shifter.  Aliases: Rd==15
    @ with S -> TST/TEQ (logical) / CMP/CMN (arithmetic), flags only; Rn==15
    @ with ORR/ORN -> the MOV/MVN shells (operand1 fed zero); Rn==13 with
    @ ADD/SUB -> the SP +- register forms (Rd==13 requires LSL <= 3).
    @ 9a: the five logical ops against pool ground truth, plus two shifted
    @     operand2 variants proving the shifter is in the datapath.
    ldr.w r0, .Lexp9op1        @ 0x0F0F0F0F
    ldr.w r1, .Lexp9op2        @ 0x00FF00FF
    and.w  r2, r0, r1          @ 0x000F000F
    ldr.w  r3, .Lexp9and
    cmp    r2, r3
    bne    .L9ta
    orr.w  r2, r0, r1          @ 0x0FFF0FFF
    ldr.w  r3, .Lexp9orr
    cmp    r2, r3
    bne    .L9ta
    eor.w  r2, r0, r1          @ 0x0FF00FF0
    ldr.w  r3, .Lexp9eor
    cmp    r2, r3
    bne    .L9ta
    bic.w  r2, r0, r1          @ 0x0F000F00
    ldr.w  r3, .Lexp9bic
    cmp    r2, r3
    bne    .L9ta
    orn.w  r2, r0, r1          @ 0xFF0FFF0F
    ldr.w  r3, .Lexp9orn
    cmp    r2, r3
    bne    .L9ta
    bic.w  r2, r0, r1, lsr #8  @ 0x0F0F0F0F & ~0x0000FF00 = 0x0F0F000F
    ldr.w  r3, .Lexp9biclsr
    cmp    r2, r3
    bne    .L9ta
    eor.w  r2, r0, r1, ror #4  @ 0x0F0F0F0F ^ 0xF00FF00F = 0xFF00FF00
    ldr.w  r3, .Lexp9eorr
    cmp    r2, r3
    bne    .L9ta
    b      .L9b
.L9ta:
    b      fail
.L9b:
    @ 9b: rrx after a C=1 setup (movs.w rot-8 expansion carry) and the
    @     asr #31 shifter carry.  C for the logical ops is the shifter
    @     carry, so the orrs carry S=1 (gas spelling: orrs.w, S before the
    @     width suffix): rrx of 1 with C=1 carries out 1; asr #31 of 1
    @     carries r0[30] = 0.  (An S=0 orr would leave the stale movs carry
    @     in place and prove nothing.)
    movs.w r1, #0x80000000     @ C=1 (expansion carry-out)
    movw   r0, #1              @ movw leaves flags alone
    orrs.w r2, r0, r0, rrx     @ r2 = 1 | 0x80000000 = 0x80000001, C=1
    bcc    .L9tb               @ fail if C=0
    ldr.w  r3, .Lexp9rrx
    cmp    r2, r3
    bne    .L9tb
    orrs.w r2, r0, r0, asr #31 @ operand2 = 0 -> r2 = 1, C=0 (r0[30])
    bcs    .L9tb               @ fail if C=1
    cmp    r2, #1
    bne    .L9tb
    b      .L9c
.L9tb:
    b      fail
.L9c:
    @ 9c: arithmetic flag forms (AddWithCarry): carry-out, the adc chain,
    @     signed overflow and the subtract borrow.
    movw   r1, #0xFFFF
    movt   r1, #0xFFFF         @ r1 = 0xFFFFFFFF
    movw   r0, #1
    adds.w r2, r1, r0          @ 0xFFFFFFFF + 1 = 0: Z=1 C=1
    bne    .L9tc               @ fail if Z=0
    bcc    .L9tc               @ fail if C=0
    adcs.w r3, r0, r0          @ 1 + 1 + C(1) = 3: Z=0 C=0
    beq    .L9tc               @ fail if Z=1
    bcs    .L9tc               @ fail if C=1
    cmp    r3, #3
    bne    .L9tc
    movw   r1, #0xFFFF
    movt   r1, #0x7FFF         @ r1 = 0x7FFFFFFF
    adds.w r2, r1, r0          @ 0x80000000: N=1 V=1 C=0
    bpl    .L9tc               @ fail if N=0
    bvc    .L9tc               @ fail if V=0
    bcs    .L9tc               @ fail if C=1
    movw   r1, #1
    movw   r2, #2
    subs.w r3, r1, r2          @ -1: N=1 C=0 (borrow) V=0
    bpl    .L9tc               @ fail if N=0
    bcs    .L9tc               @ fail if C=1
    bvs    .L9tc               @ fail if V=1
    b      .L9d
.L9tc:
    b      fail
.L9d:
    @ 9d: the compare/test aliases (Rd==15 && S): result discarded, flags
    @     set; TST/TEQ leave V unchanged and C passes through the LSL #0
    @     shifter; CMP/CMN set all four.
    movw   r1, #0x00F0
    tst.w  r1, r1, lsr #4      @ 0xF0 & (0xF0 >> 4) = 0 -> Z=1
    bne    .L9td               @ fail if Z=0
    movw   r1, #0xFFFF
    movt   r1, #0x7FFF         @ r1 = 0x7FFFFFFF
    movw   r0, #1
    adds.w r2, r1, r0          @ 0x80000000: V=1 C=0
    bvc    .L9td               @ fail if V=0
    teq.w  r2, r2              @ 0 -> Z=1; V stays 1; C stays 0
    bne    .L9td               @ fail if Z=0
    bvc    .L9td               @ fail if V=0 (unchanged)
    bcs    .L9td               @ fail if C=1 (passthrough of 0)
    movw   r1, #10
    movw   r2, #3
    cmp.w  r1, r2, lsl #1      @ 10 - 6 = 4: N=0 Z=0 C=1 V=0
    bmi    .L9td               @ fail if N=1
    beq    .L9td               @ fail if Z=1 (expect the not-equal Z=0)
    bcc    .L9td               @ fail if C=0
    movw   r1, #0xFFFF
    movt   r1, #0xFFFF         @ r1 = 0xFFFFFFFF
    movw   r2, #1
    cmn.w  r1, r2, lsl #28     @ -1 + 0x10000000 = 0x0FFFFFFF: Z=0 C=1 V=0
    bmi    .L9td               @ fail if N=1
    beq    .L9td               @ fail if Z=1 (expect the not-equal Z=0)
    bcc    .L9td               @ fail if C=0
    bvs    .L9td               @ fail if V=1
    b      .L9e
.L9td:
    b      fail
.L9e:
    @ 9e: MOV/MVN shells (Rn==15): operand1 is fed zero and the shell
    @     honours the shift field; movs.w sets N/Z from the value.
    movw   r1, #0x0078
    movt   r1, #0x5634         @ r1 = 0x56340078
    mov.w  r2, r1, lsr #4      @ 0x05634007
    ldr.w  r3, .Lexp9movlsr
    cmp    r2, r3
    bne    .L9te
    mvn.w  r2, r1, lsl #28     @ ~(0x56340078 << 28) = ~0x80000000
    ldr.w  r3, .Lexp9mvnlsl
    cmp    r2, r3
    bne    .L9te
    movw   r1, #0x8000
    movt   r1, #0x8000         @ r1 = 0x80000000 (bit 31 set — 0x8000
                               @ alone would leave N=0 and trip bpl)
    movs.w r2, r1              @ r2 = 0x80000000: N=1 Z=0
    bpl    .L9te               @ fail if N=0
    beq    .L9te               @ fail if Z=1
    b      .L9f
.L9te:
    b      fail
.L9f:
    @ 9f: ADD/SUB (SP +- register), Rn==13.  Rd==13 with LSL #2 is the
    @     legal SP-form corner; mov.w r0,sp reads SP back through the MOV
    @     shell (Rm==13 is legal there).
    movw   r1, #4
    add.w  r2, sp, r1, lsl #2  @ r2 = sp + 16
    sub.w  sp, sp, r1, lsl #2  @ sp -= 16 (Rd==13, LSL #2: legal)
    add.w  sp, sp, r1, lsl #2  @ restore sp
    mov.w  r0, sp              @ r0 = sp (MOV shell, Rm==13)
    add.w  r3, sp, r1, lsl #2  @ r3 = sp + 16
    cmp    r2, r3              @ both sp+16 -> equal
    bne    .L9tf
    mov.w  r3, sp              @ r3 = sp
    cmp    r0, r3
    bne    .L9tf
    b      .L10
.L9tf:
    b      fail
.L10:
    @ ---- [10] Byte/halfword immediate .W family (step 7), T2 forms ----
    @ LDRB/LDRH/STRB/STRH .W (hw1 = 11111 000 1001/1011/1000/1010 Rn) and
    @ LDRSB/LDRSH .W (hw1 = 11111 001 1001/1011 Rn); hw2 = Rt imm12;
    @ address = Rn + ZeroExtend(imm12) — negative offsets use the separate
    @ T3 encoding and are not generated here.  The Rt==13/15 load corners
    @ (UNPREDICTABLE/PLD) and the store Rn==15 (UNDEFINED) corners gas
    @ rejects; tb_core s42/s53/s54 cover them.
    @ 10a: STRB/LDRB all four byte lanes — lane steering must leave the
    @     other lanes untouched; loads zero-extend a 0x88 byte.
    movw r0, #0x0800
    movt r0, #0x2000             @ r0 = 0x20000800
    movw r1, #0xFFFF
    movt r1, #0xFFFF             @ r1 = 0xFFFFFFFF
    str.w r1, [r0, #0]           @ seed mem[0x20000800] = 0xFFFFFFFF
    movw r2, #0x88
    strb.w r2, [r0, #0]          @ byte 0 <- 0x88
    strb.w r2, [r0, #1]          @ byte 1 <- 0x88
    strb.w r2, [r0, #2]          @ byte 2 <- 0x88
    strb.w r2, [r0, #3]          @ byte 3 <- 0x88
    ldrb.w r3, [r0, #0]
    cmp   r3, #0x88
    bne   .L10ta
    ldrb.w r3, [r0, #1]
    cmp   r3, #0x88
    bne   .L10ta
    ldrb.w r3, [r0, #2]
    cmp   r3, #0x88
    bne   .L10ta
    ldrb.w r3, [r0, #3]
    cmp   r3, #0x88
    bne   .L10ta
    ldr.w r4, [r0, #0]           @ whole word: all four lanes 0x88
    movw  r5, #0x8888
    movt  r5, #0x8888
    cmp   r4, r5
    bne   .L10ta
    b     .L10b
.L10ta:
    b     fail
.L10b:
    @ 10b: STRH/LDRH both aligned halfwords — the other halfword untouched;
    @     loads zero-extend.
    str.w r1, [r0, #4]           @ seed mem[0x20000804] = 0xFFFFFFFF
    movw  r2, #0x8899
    movt  r2, #0x1122            @ r2 = 0x11228899
    strh.w r2, [r0, #4]          @ halfword@4 <- 0x8899
    strh.w r2, [r0, #6]          @ halfword@6 <- 0x8899
    ldrh.w r3, [r0, #4]
    movw  r5, #0x8899
    cmp   r3, r5
    bne   .L10tb
    ldrh.w r3, [r0, #6]
    movw  r5, #0x8899
    cmp   r3, r5
    bne   .L10tb
    ldr.w r4, [r0, #4]           @ whole word: both halfwords 0x8899
    movw  r5, #0x8899
    movt  r5, #0x8899
    cmp   r4, r5
    bne   .L10tb
    b     .L10c
.L10tb:
    b     fail
.L10c:
    @ 10c: LDRSB/LDRSH sign extension (0x99 -> 0xFFFFFF99, 0x8899 ->
    @     0xFFFF8899) from an Rn base.
    strb.w r2, [r0, #8]          @ byte@8 <- 0x99
    strh.w r2, [r0, #10]         @ halfword@10 <- 0x8899
    ldrsb.w r3, [r0, #8]
    movw  r5, #0xFF99
    movt  r5, #0xFFFF
    cmp   r3, r5
    bne   .L10tc
    ldrsh.w r3, [r0, #10]
    movw  r5, #0x8899
    movt  r5, #0xFFFF
    cmp   r3, r5
    bne   .L10tc
    b     .L10d
.L10tc:
    b     fail
.L10d:
    @ 10d: SP-relative (Rn==13) and the imm12 maxima (4095 byte / 4094
    @     halfword).  sp = 0x20010000; move it down to keep [sp,#imm]
    @     inside the 64K SRAM (block [8c] pattern).
    subw  sp, sp, #0x800         @ sp = 0x2000F800
    strb.w r2, [sp, #8]          @ 0x2000F808 <- 0x99
    ldrb.w r3, [sp, #8]
    movw  r5, #0x99
    cmp   r3, r5
    bne   .L10td
    strh.w r2, [sp, #10]         @ 0x2000F80A <- 0x8899
    ldrh.w r3, [sp, #10]
    movw  r5, #0x8899
    cmp   r3, r5
    bne   .L10td
    strb.w r2, [r0, #4095]       @ 0x200017FF <- 0x99 (imm12 = 0xFFF)
    ldrb.w r3, [r0, #4095]
    movw  r5, #0x99
    cmp   r3, r5
    bne   .L10td
    strh.w r2, [r0, #4094]       @ 0x200017FE <- 0x8899 (imm12 = 0xFFE)
    ldrh.w r3, [r0, #4094]
    movw  r5, #0x8899
    cmp   r3, r5
    bne   .L10td
    addw  sp, sp, #0x800         @ restore sp
    b     .L10e
.L10td:
    b     fail
.L10e:
    @ 10e: PC-relative literal .W forms (Rn==1111): base = Align(PC+4,4),
    @     U = ir[7] selects add/sub.  All four sizes read the pool word
    @     .L10pl = 0x11228899 (byte 0x99, halfword 0x8899).
    ldrb.w r3, .L10pl
    movw  r5, #0x99
    cmp   r3, r5
    bne   .L10te
    ldrh.w r3, .L10pl
    movw  r5, #0x8899
    cmp   r3, r5
    bne   .L10te
    ldrsb.w r3, .L10pl
    movw  r5, #0xFF99
    movt  r5, #0xFFFF
    cmp   r3, r5
    bne   .L10te
    ldrsh.w r3, .L10pl
    movw  r5, #0x8899
    movt  r5, #0xFFFF
    cmp   r3, r5
    bne   .L10te
    b     .L11
.L10te:
    b     fail
.L11:
    @ ---- [11] Load/store indexing forms (step 8) ----
    @ The ir[7]==0 spaces of the 11111 group: the 32-bit (register) forms
    @ (hw2 = Rt 6'b0 imm2 Rm, offset = Rm LSL #imm2) and the T3 immediate
    @ forms (hw2 = Rt 1 P U W imm8: unindexed / post-indexed / pre-indexed
    @ with base writeback).  The unallocated markers and the Rn/Rt/Rm
    @ corners gas rejects; tb_core s54/s59/s60 cover them.
    @ 11a: register offset with LSL #0-3 — byte/halfword/word stores and
    @     zero/sign-extend loads at Rn + (Rm << imm2).
    movw r0, #0x0800
    movt r0, #0x2000             @ r0 = 0x20000800
    movw r1, #2                  @ index register
    movw r2, #0x8899
    movw r3, #0x4433
    movt r3, #0x2211             @ r3 = 0x22114433
    str.w r3, [r0, r1, lsl #2]   @ word@8 <- 0x22114433
    ldr.w r4, [r0, r1, lsl #2]
    cmp   r4, r3
    bne   .L11ta
    strb.w r2, [r0, r1]          @ byte@2 <- 0x99
    ldrb.w r4, [r0, r1]
    movw  r5, #0x99
    cmp   r4, r5
    bne   .L11ta
    ldrsb.w r4, [r0, r1]
    movw  r5, #0xFF99
    movt  r5, #0xFFFF
    cmp   r4, r5
    bne   .L11ta
    strh.w r2, [r0, r1, lsl #1]  @ halfword@4 <- 0x8899
    ldrh.w r4, [r0, r1, lsl #1]
    movw  r5, #0x8899
    cmp   r4, r5
    bne   .L11ta
    ldrsh.w r4, [r0, r1, lsl #1]
    movw  r5, #0x8899
    movt  r5, #0xFFFF
    cmp   r4, r5
    bne   .L11ta
    strb.w r2, [r0, r1, lsl #3]  @ byte@16 <- 0x99
    ldrb.w r4, [r0, r1, lsl #3]
    movw  r5, #0x99
    cmp   r4, r5
    bne   .L11ta
    b     .L11b
.L11ta:
    b     fail
.L11b:
    @ 11b: T3 unindexed negative offsets — address = Rn - imm8, NO
    @     writeback (r0 is checked against a re-materialized base at the
    @     end).  The seed word sits at [r0,#-4] so the negative offsets
    @     read across the word boundary below r0.
    movw r0, #0x0800
    movt r0, #0x2000             @ r0 = 0x20000800
    movw r1, #0x2211
    movt r1, #0x9933             @ r1 = 0x99332211 (bytes 11 22 33 99)
    str.w r1, [r0, #-4]          @ seed word@0x200007FC
    ldrb.w r2, [r0, #-1]         @ byte@-1 = 0x99
    movw  r3, #0x99
    cmp   r2, r3
    bne   .L11tb
    ldrh.w r2, [r0, #-2]         @ halfword@-2 = 0x9933
    movw  r3, #0x9933
    cmp   r2, r3
    bne   .L11tb
    ldrsb.w r2, [r0, #-1]
    movw  r3, #0xFF99
    movt  r3, #0xFFFF
    cmp   r2, r3
    bne   .L11tb
    ldrsh.w r2, [r0, #-2]        @ 0x9933 is negative
    movw  r3, #0x9933
    movt  r3, #0xFFFF
    cmp   r2, r3
    bne   .L11tb
    movw  r5, #0x77
    strb.w r5, [r0, #-4]         @ byte@-4 <- 0x77
    ldrb.w r2, [r0, #-4]
    movw  r3, #0x77
    cmp   r2, r3
    bne   .L11tb
    movw  r5, #0x6655
    strh.w r5, [r0, #-6]         @ halfword@-6 <- 0x6655
    ldrh.w r2, [r0, #-6]
    movw  r3, #0x6655
    cmp   r2, r3
    bne   .L11tb
    movw  r6, #0x0800
    movt  r6, #0x2000
    cmp   r0, r6                 @ r0 unchanged: no writeback
    bne   .L11tb
    b     .L11c
.L11tb:
    b     fail
.L11c:
    @ 11c: post-indexed pointer walk — the transfer uses the OLD base and
    @     Rn is updated afterwards.  Four byte reads step the cursor, then
    @     a post-indexed subtract steps it back.
    movw r0, #0x0800
    movt r0, #0x2000             @ r0 = 0x20000800
    movw r1, #0x4433
    movt r1, #0x2211             @ r1 = 0x22114433 (bytes 33 44 11 22)
    str.w r1, [r0, #0]           @ seed word@0
    mov   r2, r0                 @ r2 = cursor
    ldrb.w r3, [r2], #1          @ 0x33
    movw  r4, #0x33
    cmp   r3, r4
    bne   .L11tc
    ldrb.w r3, [r2], #1          @ 0x44
    movw  r4, #0x44
    cmp   r3, r4
    bne   .L11tc
    ldrb.w r3, [r2], #1          @ 0x11
    movw  r4, #0x11
    cmp   r3, r4
    bne   .L11tc
    ldrb.w r3, [r2], #1          @ 0x22
    movw  r4, #0x22
    cmp   r3, r4
    bne   .L11tc
    movw  r4, #4
    add   r4, r0, r4
    cmp   r2, r4                 @ cursor advanced by four
    bne   .L11tc
    strb.w r1, [r2], #-2         @ byte@cursor <- 0x33; cursor -= 2
    movw  r4, #2
    add   r4, r0, r4
    cmp   r2, r4
    bne   .L11tc
    ldrb.w r3, [r0, #4]          @ the post-indexed store landed at +4
    movw  r4, #0x33
    cmp   r3, r4
    bne   .L11tc
    b     .L11d
.L11tc:
    b     fail
.L11d:
    @ 11d: pre-indexed push / post-indexed pop stack discipline — the push
    @     updates Rn BEFORE the transfer (the transfer uses the NEW
    @     address); the pop reads the top-of-stack word and then updates
    @     Rn.  sp starts at 0x20010000 (the top of the 64K SRAM).
    movw r2, #0xAAAA
    movt r2, #0xAAAA             @ r2 = 0xAAAAAAAA
    movw r3, #0x5555
    movt r3, #0x5555             @ r3 = 0x55555555
    str.w r2, [sp, #-4]!         @ push r2
    str.w r3, [sp, #-4]!         @ push r3
    ldr.w r4, [sp], #4           @ pop -> r4 = r3 (last pushed)
    cmp   r4, r3
    bne   .L11td
    ldr.w r4, [sp], #4           @ pop -> r4 = r2
    cmp   r4, r2
    bne   .L11td
    movw  r4, #0
    movt  r4, #0x2001
    cmp   sp, r4                 @ sp restored to 0x20010000
    bne   .L11td
    b     .L11e
.L11td:
    b     fail
.L11e:
    @ 11e: SP-relative T3 forms and the imm8 extremes (255 / -255).
    subw sp, sp, #0x800          @ sp = 0x2000F800 (keep [sp,#255] in SRAM)
    movw r0, #0x0800
    movt r0, #0x2000             @ r0 = 0x20000800
    movw r2, #0x8899
    str.w r2, [sp, #0]           @ seed word@sp
    ldrh.w r3, [sp], #4          @ post-indexed: halfword@sp, sp += 4
    movw  r4, #0x8899
    cmp   r3, r4
    bne   .L11te
    strh.w r2, [sp, #-2]!        @ pre-indexed sub: sp -= 2, halfword@sp <- 0x8899
    ldrh.w r3, [sp], #2          @ post-indexed: read the halfword AT sp, sp += 2
    cmp   r3, r4
    bne   .L11te
    strb.w r2, [r0, #255]        @ 0x200008FF <- 0x99 (imm8 = 255)
    ldrb.w r3, [r0, #255]
    movw  r4, #0x99
    cmp   r3, r4
    bne   .L11te
    strb.w r2, [r0, #-255]       @ 0x20000702 <- 0x99 (imm8 = -255)
    ldrb.w r3, [r0, #-255]
    cmp   r3, r4
    bne   .L11te
    addw  sp, sp, #0x7FC         @ restore sp to 0x20010000
    b     .L12
.L11te:
    b     fail
.L12:
    @ ---- [12] 32-bit multiply/divide family (step 9) ----
    @ hw1 = 11111 011 op Rn: op 0000 = MLA/MLS/MUL slot (Ra==1111 in
    @ the MLA slot redirects to MUL T2), 1000 SMULL, 1001 SDIV, 1010
    @ UMULL, 1011 UDIV.  None of the family writes flags.  The UNDEF
    @ corners (d/n/m/a in {13,15}, dHi==dLo, unallocated MLA-slot x)
    @ are gas-rejected; tb_core s62 guards them.
    @ 12a: MUL/MLA/MLS with negative operands.
    movw r1, #0xFFFF
    movt r1, #0xFFFF             @ r1 = -1
    movw r2, #3
    mul.w r3, r1, r2             @ r3 = -3 (low word)
    movw r4, #0xFFFD
    movt r4, #0xFFFF             @ r4 = -3
    cmp   r3, r4
    bne   .L12ta
    movw r3, #0x100
    mla   r4, r1, r2, r3         @ r4 = -3 + 0x100 = 0xFD
    movw  r5, #0xFD
    cmp   r4, r5
    bne   .L12ta
    mls   r4, r1, r2, r3         @ r4 = 0x100 - (-3) = 0x103
    movw  r5, #0x103
    cmp   r4, r5
    bne   .L12ta
    b     .L12b
.L12ta:
    b     fail
.L12b:
    @ 12b: UMULL — the unsigned 64-bit product of 0xFFFFFFFF^2.
    movw r1, #0xFFFF
    movt r1, #0xFFFF
    movw r2, #0xFFFF
    movt r2, #0xFFFF             @ r2 = -1 = 0xFFFFFFFF
    umull r3, r4, r1, r2         @ 0xFFFFFFFE_00000001
    movw  r5, #1
    cmp   r3, r5
    bne   .L12tb
    movw  r5, #0xFFFE
    movt  r5, #0xFFFF
    cmp   r4, r5
    bne   .L12tb
    b     .L12c
.L12tb:
    b     fail
.L12c:
    @ 12c: SMULL — the signed high word of +6 is zero (the unsigned
    @ product of the same operand bits would give 0xFFFFFFFB).
    movw r1, #0xFFFE
    movt r1, #0xFFFF             @ r1 = -2
    movw r2, #0xFFFD
    movt r2, #0xFFFF             @ r2 = -3
    smull r3, r4, r1, r2         @ (-2)*(-3) = +6
    movw  r5, #6
    cmp   r3, r5
    bne   .L12tc
    cmp   r4, #0                 @ high word of +6 is zero
    bne   .L12tc
    smull r3, r4, r1, r1         @ (-2)*(-2) = +4
    movw  r5, #4
    cmp   r3, r5
    bne   .L12tc
    cmp   r4, #0
    bne   .L12tc
    b     .L12d
.L12tc:
    b     fail
.L12d:
    @ 12d: SDIV — truncate toward zero.
    movw r1, #0xFFF9
    movt r1, #0xFFFF             @ r1 = -7
    movw r2, #2
    sdiv r3, r1, r2              @ -7/2 = -3 (not -4)
    movw  r5, #0xFFFD
    movt  r5, #0xFFFF
    cmp   r3, r5
    bne   .L12td
    b     .L12e
.L12td:
    b     fail
.L12e:
    @ 12e: SDIV corners — the 0x80000000 / -1 overflow wraps to
    @ 0x80000000 and a zero divisor gives 0.
    movw r1, #0
    movt r1, #0x8000             @ r1 = 0x80000000
    movw r2, #0xFFFF
    movt r2, #0xFFFF             @ r2 = -1
    sdiv r3, r1, r2              @ overflow -> 0x80000000
    cmp   r3, r1
    bne   .L12te
    movw  r2, #0
    sdiv  r3, r1, r2             @ divisor zero -> 0
    cmp   r3, #0
    bne   .L12te
    b     .L12f
.L12te:
    b     fail
.L12f:
    @ 12f: UDIV — quotient and the divisor-zero corner.
    movw r1, #0xFFFF
    movt r1, #0xFFFF
    movw r2, #3
    udiv r3, r1, r2              @ 0xFFFFFFFF/3 = 0x55555555
    movw  r5, #0x5555
    movt  r5, #0x5555
    cmp   r3, r5
    bne   .L12tf
    movw  r2, #0
    udiv  r3, r1, r2             @ divisor zero -> 0
    cmp   r3, #0
    bne   .L12tf
    b     .L12g
.L12tf:
    b     fail
.L12g:
    @ 12g: the family never writes flags — cmp sets N=0 Z=0 C=1 V=1,
    @ six family instructions run, and bmi/beq/bcc/bvc must all stay
    @ NOT taken.
    movw r1, #0
    movt r1, #0x8000             @ r1 = 0x80000000
    movw r2, #1
    cmp.w r1, r2                 @ N=0 Z=0 C=1 V=1
    sdiv r3, r1, r2
    mul.w r3, r1, r2
    umull r3, r4, r1, r2
    mla   r3, r1, r2, r2
    mls   r3, r1, r2, r2
    bmi   .L12tg
    beq   .L12tg
    bcc   .L12tg
    bvc   .L12tg
    b     .L13
.L12tg:
    b     fail
.L13:
    @ ---- [13] 32-bit LDM/STM family (step 10) ----
    @ hw1 = 11101 000 1 0 W L Rn (LDM/STM, IA) / 11101 001 0 0 W L Rn
    @ (LDMDB/STMDB); hw2 = P M (0) list[12:0] with the PC/LR slots.
    @ IA transfers ascend from Rn (writeback +4*count), DB from
    @ Rn-4*count (writeback -4*count).  The UNDEF corners (Rn==15,
    @ count<2, PC&&LR, W&&base, the fixed-0 bit, PC-in-STM,
    @ PC-in-non-last-IT) are gas-rejected or rewritten; tb_core s64
    @ guards them.
    @ 13a: STMIA/LDMIA with writeback and a general base.
    movw r0, #0x0800
    movt r0, #0x2000             @ r0 = 0x20000800 (scratch)
    movw r1, #0x1234
    movt r1, #0x5678             @ r1 = 0x56781234
    movw r2, #0x9ABC
    movt r2, #0xDEFF             @ r2 = 0xDEFF9ABC
    stmia.w r0!, {r1, r2}        @ mem[800]=r1, mem[804]=r2, r0=808
    movw r3, #0x0808
    movt r3, #0x2000
    cmp   r0, r3                 @ writeback: r0 = 0x808
    bne   .L13ta
    movw  r3, #0x0800            @ base = where the stores landed
    movt  r3, #0x2000
    ldmia.w r3, {r4, r5}         @ W=0: r4=mem[800], r5=mem[804]
    movw  r6, #0x0800
    movt  r6, #0x2000
    cmp   r3, r6                 @ W=0: the base r3 is unchanged
    bne   .L13ta
    cmp   r4, r1
    bne   .L13ta
    cmp   r5, r2
    bne   .L13ta
    b     .L13b
.L13ta:
    b     fail
.L13b:
    @ 13b: STMDB/LDMDB — transfers below the base, writeback down.
    movw r0, #0x0810
    movt r0, #0x2000             @ r0 = 0x20000810
    stmdb.w r0!, {r1, r2}        @ mem[808]=r1, mem[80C]=r2, r0=808
    movw r3, #0x0808
    movt r3, #0x2000
    cmp   r0, r3
    bne   .L13tb
    movw  r0, #0x0810
    movt  r0, #0x2000
    ldmdb.w r0!, {r4, r5}        @ reads mem[808]/mem[80C], r0=808
    cmp   r4, r1
    bne   .L13tb
    cmp   r5, r2
    bne   .L13tb
    movw  r3, #0x0808
    movt  r3, #0x2000
    cmp   r0, r3
    bne   .L13tb
    b     .L13c
.L13tb:
    b     fail
.L13c:
    @ 13c: push.w / pop.w round-trip through SP (0x20010000).
    push.w {r4, r5}              @ mem[FFF8]=r4, mem[FFFC]=r5, sp-=8
    pop.w {r6, r7}               @ r6=old r4, r7=old r5, sp restored
    cmp   r6, r4
    bne   .L13tc
    cmp   r7, r5
    bne   .L13tc
    movw  r0, #0xFFF8
    movt  r0, #0x2000
    ldr   r1, [r0]               @ the pushed r4 word
    cmp   r1, r4
    bne   .L13tc
    b     .L13d
.L13tc:
    b     fail
.L13d:
    @ 13d: LDM with PC in the list — LoadWritePC branches through the
    @ loaded word (the filler below must NOT execute).
    movw  r2, #0x3333
    movt  r2, #0x3333
    movw  r0, #0x0820
    movt  r0, #0x2000
    str   r2, [r0]               @ mem[820] = 0x33333333 (the r2 slot)
    adr   r8, .L13td
    add.w r8, r8, #1             @ Thumb bit
    str   r8, [r0, #4]           @ mem[824] = target|1 (the PC slot)
    ldmia.w r0!, {r2, pc}        @ r2=mem[820], pc=mem[824] -> branch
    movw  r8, #0xDEAD
    movt  r8, #0xDEAD
    b     fail                   @ filler: reached only if the branch failed
.L13td:
    movw  r9, #0x3333
    movt  r9, #0x3333
    cmp   r2, r9
    bne   .L13te
    b     .L13e
.L13te:
    b     fail
.L13e:
    @ 13e: the family never writes flags — cmp sets N=0 Z=0 C=1 V=1,
    @ four family instructions run, and bmi/beq/bcc/bvc stay not-taken.
    movw  r1, #0
    movt  r1, #0x8000            @ r1 = 0x80000000
    movw  r2, #1
    cmp.w r1, r2                 @ N=0 Z=0 C=1 V=1
    movw  r0, #0x0830
    movt  r0, #0x2000
    stmia.w r0!, {r1, r2}
    ldmia.w r0!, {r3, r4}
    stmdb.w r0!, {r3, r4}
    ldmdb.w r0!, {r3, r4}
    bmi   .L13tf
    beq   .L13tf
    bcc   .L13tf
    bvc   .L13tf
    b     .L14
.L13tf:
    b     fail
.L14:
    @ ---- [14] conditional B<c>.W (T3, step 11) ----
    @ hw1 = 11110 S cond[3:0] imm6[5:0], hw2 = 1 0 J1 0 J2 imm11[10:0];
    @ imm32 = SignExtend(S:J2:J1:imm6:imm11:'0', 32).  T3 is conditional
    @ in its own right (its own cond field, no IT block needed) but is
    @ UNDEF inside ANY IT block; cond 111x redirects to the UDF/SVC/
    @ hints space.  tb_core s65/s66 cover the flag matrix and the UNDEF
    @ corners; this block proves the taken/not-taken paths at SoC level.
    @ 14a: NE forward taken.
    movs r0, #1
    movs r1, #2
    cmp  r0, r1                 @ Z=0 -> NE true
    bne.w .L14a
    b     fail                  @ not taken: wrong
.L14a:
    @ 14b: NE forward NOT taken (Z=1).
    movs r0, #5
    movs r1, #5
    cmp  r0, r1                 @ Z=1 -> NE false
    bne.w .L14b
    b     .L14c                 @ correctly not taken
.L14b:
    b     fail                  @ wrongly taken
.L14c:
    @ 14c: backward bne.w loop — taken twice, exits on Z=1.
    movs r2, #3
.L14d:
    subs r2, #1
    bne.w .L14d
    cmp  r2, #0
    bne  fail
    @ 14d: LT taken / GE not taken on the same live flags (cmp 1,2 ->
    @ N=1, V=0: same-sign operands cannot overflow).  Branches and
    @ movw never write flags, so the pair sees identical conditions.
    movs r0, #1
    movs r1, #2
    cmp  r0, r1                 @ N=1, V=0 -> LT true, GE false
    blt.w .L14e
    b     fail
.L14e:
    bge.w .L14f
    b     .L15                  @ correctly not taken -> [15]
.L14f:
    b     fail
.L15:
    @ ---- [15] bit-field data processing: SBFX/UBFX/BFI/BFC (step 12) ----
    @ hw1 op codes (ir[8:4], with ir[10]==0 and ir[9]==1): 10100 SBFX,
    @ 10110 BFI (Rn==1111 redirects to BFC), 11100 UBFX; hw2 = 0
    @ lsb[4:2] Rd lsb[1:0] 0 F[4:0], F = msb for BFI/BFC or width-1 for
    @ the extract pair.  tb_core s67/s68 cover the full functional matrix
    @ and every UNDEF corner; this block proves the decode on the SoC
    @ 32-bit fetch path.  Fail branches use .w (T3) so range is a non-
    @ issue, consistent with the post-step-11 blocks.
    @ 15a: SBFX sign-extends a negative 16-bit field to -1.
    movw  r1, #0x8001
    movt  r1, #0xFFFF            @ r1 = 0xFFFF8001
    sbfx  r2, r1, #16, #16       @ field r1[31:16]=0xFFFF, sign 1 -> -1
    movw  r3, #0xFFFF
    movt  r3, #0xFFFF            @ r3 = 0xFFFFFFFF
    cmp   r2, r3
    bne.w fail
    @ 15b: UBFX zero-extends the same field.
    ubfx  r4, r1, #16, #16       @ r4 = 0x0000FFFF
    movw  r5, #0xFFFF            @ r5 = 0x0000FFFF
    cmp   r4, r5
    bne.w fail
    @ 15c: BFI inserts r1's low byte into r6[15:8].
    movw  r6, #0x25A5
    movt  r6, #0x25A5            @ r6 = 0x25A525A5
    bfi   r6, r1, #8, #8         @ r6[15:8] = r1[7:0] = 0x01
    movw  r7, #0x01A5
    movt  r7, #0x25A5            @ r7 = 0x25A501A5
    cmp   r6, r7
    bne.w fail
    @ 15d: BFC clears r6[15:8] back out.
    bfc   r6, #8, #8             @ r6 = 0x25A500A5
    movw  r7, #0x00A5
    movt  r7, #0x25A5            @ r7 = 0x25A500A5
    cmp   r6, r7
    bne.w fail
    @ 15e: the family never writes flags — cmp 5,5 sets Z=1 (NE false),
    @ a full-width BFI runs, and bne stays not-taken.
    movs  r0, #5
    movs  r1, #5
    cmp   r0, r1                 @ Z=1 -> NE false
    bfi   r2, r1, #0, #32        @ r2 = 5, flags untouched
    bne.w fail                   @ NE still false -> not taken (correct)
    b     .L16
.L16:
    @ ---- [16] SSAT/USAT: saturating data processing (step 13) ----
    @ hw1 = 11110 0 1 1 u 0 s 0 Rn, hw2 = 0 imm3 Rd imm2 0 sat_imm, with
    @ usat=u=ir[7], sh=s=ir[5].  saturate_to = sat_imm+1 for SSAT (user
    @ imm 1-32) and sat_imm for USAT (user imm 0-31); the shift is
    @ imm3:imm2 as LSL/ASR (ASR #0 is UNDEF — the HaveDSPExt SSAT16/
    @ USAT16 redirect).  No N/Z/C/V writes, only the sticky APSR.Q on
    @ saturation (tb_core s69/s69b/s70 cover Q and the UNDEF corners via
    @ q_flag); this block proves the decode and result paths on the SoC
    @ 32-bit fetch path.  Fail branches use .w (T3), per step 11+.
    @ 16a: SSAT clamps a positive overflow to 2^(N-1)-1.
    movw  r1, #0xFFFF
    movt  r1, #0x7FFF            @ r1 = 0x7FFFFFFF
    ssat  r2, #8, r1             @ clamp to [-128,127] -> 127
    movw  r3, #0x7F
    cmp   r2, r3
    bne.w fail
    @ 16b: SSAT clamps a negative overflow to -2^(N-1).
    movw  r4, #0
    movt  r4, #0x8000            @ r4 = 0x80000000 = -2^31
    ssat  r5, #8, r4             @ -> -128
    movw  r3, #0xFF80
    movt  r3, #0xFFFF            @ r3 = 0xFFFFFF80
    cmp   r5, r3
    bne.w fail
    @ 16c: USAT clamps a negative operand to 0.
    usat  r7, #8, r4             @ -2^31 -> 0
    cmp   r7, #0
    bne.w fail
    @ 16d: USAT clamps a positive overflow to 2^N-1.
    usat  r7, #8, r1             @ 0x7FFFFFFF -> 255
    cmp   r7, #255
    bne.w fail
    @ 16e: SSAT #32 is the identity (full signed range).
    ssat  r8, #32, r1            @ -> 0x7FFFFFFF unchanged
    cmp   r8, r1
    bne.w fail
    @ 16f: USAT #0 saturates everything to 0.
    usat  r9, #0, r1             @ -> 0
    cmp   r9, #0
    bne.w fail
    @ 16g: the optional shift applies before saturating (lsl #1).
    movw  r10, #0x4000           @ r10 = 16384
    ssat  r11, #8, r10, lsl #1   @ 32768 -> 127
    cmp   r11, #127
    bne.w fail
    @ 16h: no N/Z/C/V writes — cmp 7,7 sets Z=1 (NE false), an in-range
    @ SSAT runs, and bne.w stays not-taken.
    movs  r0, #7
    cmp   r0, #7                 @ Z=1 -> NE false
    ssat  r2, #8, r0             @ result 7, flags untouched
    bne.w fail                   @ NE still false -> not taken (correct)
    b     .L17
.L17:
    @ ---- [17] 32-bit hints and miscellaneous control (step 14) ----
    @ Group = ir[15:11]==11110, hw2[15]==1; inside the op1=0x0 control
    @ space (hw2[14:12]=0x0) op=ir[10:4] picks hints (0111010, hw2[10:8]
    @ =op1 guard) or misc control (0111011, opc=hw2[7:4]).  No event
    @ register, power management or observable barrier ordering exists in
    @ this model, so every allocated member executes as a NOP (same
    @ convention as the 16-bit hints); tb_core s71/s71b/s72 cover the
    @ register/Q immunity and every UNDEF corner.  This block proves the
    @ decode on the SoC 32-bit fetch path.  Fail branches use .w (T3).
    @ 17a: the whole allocated group runs between two live-flag checks —
    @ cmp 4,4 sets Z=1 (NE false) and bne.w must stay not-taken across
    @ all thirteen encodings.
    movs  r0, #4
    cmp   r0, r0                 @ Z=1 -> NE false
    nop.w
    yield.w
    wfe.w
    wfi.w
    sev.w
    csdb
    dbg   #3
    clrex
    dsb
    dmb
    isb
    ssbb
    pssbb
    bne.w fail                   @ NE still false -> not taken (correct)
    @ 17b: unallocated hint op2 (0x05) executes as a NOP per the A5.2
    @ hint rule; gas rejects unallocated hints, so hand-encode.
    .hword 0xF3AF
    .hword 0x8005
    @ 17c: don't-care corners of the A5-143 diagrams (hint hw2[11]=1,
    @ misc hw2[13]=1, misc hw2[11:8]=0000) decode as allocated members.
    .hword 0xF3AF
    .hword 0x8800
    .hword 0xF3BF
    .hword 0xA02F
    .hword 0xF3BF
    .hword 0x802F
    @ 17d: flags survived the entire group.
    cmp   r0, #4                 @ Z=1 -> NE false
    bne.w fail                   @ not taken (correct)
    b     .L18
.L18:
    @ ---- [18] T-variant (unprivileged) load/store family (step 15) ----
    @ hw1 = 11111 G 0 {op} Rn with hw2 = Rt 1110 imm8: LDRBT/LDRHT/LDRT/
    @ LDRSBT/LDRSHT/STRT/STRBT/STRHT — unindexed add of imm8, no
    @ writeback, no post-index.  No MPU in this model, so MemU_unpriv is
    @ the privileged path.  tb_core s73/s73a-m cover the t/Rn guards.
    @ This block proves the decode on the SoC 32-bit fetch path.  Fail
    @ branches use .w (T3).
    @ 18a: stores land at Rn+imm8 (word/byte/halfword lanes) and loads
    @     return the seeded bytes with the right zero/sign extension,
    @     including an SP-relative form (Rn==13 is permitted).
    movw r0, #0x0800
    movt r0, #0x2000             @ r0 = 0x20000800
    movw r1, #0x8899
    movt r1, #0x2211             @ r1 = 0x22118899 (bytes 99 88 11 22)
    str.w r1, [r0, #0]           @ seed word@0
    strt r1, [r0, #4]            @ word@4 <- 0x22118899
    ldrbt r2, [r0, #0]           @ byte@0 = 0x99, zero-extended
    movw r3, #0x99
    cmp  r2, r3
    bne.w fail
    ldrht r2, [r0, #0]           @ halfword@0 = 0x8899
    movw r3, #0x8899
    cmp  r2, r3
    bne.w fail
    ldrt r2, [r0, #4]            @ word@4 = 0x22118899 (strt round trip)
    cmp  r2, r1
    bne.w fail
    ldrbt r2, [r0, #1]           @ byte@1 = 0x88
    movw r3, #0x88
    cmp  r2, r3
    bne.w fail
    ldrsbt r2, [r0, #1]          @ 0x88 -> 0xFFFFFF88 (sign-extended)
    movw r3, #0xFF88
    movt r3, #0xFFFF
    cmp  r2, r3
    bne.w fail
    ldrsht r2, [r0, #0]          @ 0x8899 -> 0xFFFF8899 (sign-extended)
    movw r3, #0x8899
    movt r3, #0xFFFF
    cmp  r2, r3
    bne.w fail
    @ strbt/strht land at Rn+imm8 with the right lane steering
    movw r1, #0x66
    strbt r1, [r0, #8]           @ byte@8 <- 0x66
    ldrb.w r2, [r0, #8]
    movw r3, #0x66
    cmp  r2, r3
    bne.w fail
    movw r1, #0x7744
    strht r1, [r0, #10]          @ halfword@10 <- 0x7744
    ldrh.w r2, [r0, #10]
    movw r3, #0x7744
    cmp  r2, r3
    bne.w fail
    @ SP-relative form: drop sp so [sp,#imm8] stays inside SRAM
    subw sp, sp, #0x800          @ sp = 0x2000F800
    str.w r1, [sp, #0]           @ seed word@sp
    ldrbt r2, [sp, #0]           @ byte@sp = 0x44 (low byte of 0x7744)
    movw r3, #0x44
    cmp  r2, r3
    bne.w fail
    addw sp, sp, #0x800          @ restore sp
.L18b:
    @ 18b: flag immunity — the whole family runs between two live-flag
    @ checks: cmp 4,4 sets Z=1 (NE false) and bne.w must stay not-taken
    @ across all eight encodings.
    movw r0, #0x0800
    movt r0, #0x2000
    movs r4, #4
    cmp  r4, r4                  @ Z=1 -> NE false
    strt r5, [r0, #4]
    strbt r5, [r0, #5]
    strht r5, [r0, #6]
    ldrbt r5, [r0, #0]
    ldrht r5, [r0, #0]
    ldrt r5, [r0, #0]
    ldrsbt r5, [r0, #0]
    ldrsht r5, [r0, #0]
    bne.w fail                   @ NE still false -> not taken (correct)
    cmp  r4, #4                  @ Z=1 -> NE false
    bne.w fail                   @ not taken (correct)
    @ ---- [19] Exclusive memory family (step 16) ----
    @ SoC 32-bit fetch path for LDREX/STREX/CLREX: a matching store
    @ round-trips (status 0), a stale store fails (status 1, no write), and
    @ CLREX clears the local tag so the next store fails.  tb_core
    @ s74/s74b/s74c-t/s75/s75b cover the full monitor lifecycle, the
    @ byte/halfword forms and every UNDEF guard; this block proves the
    @ decode and bus path on the SoC.  Fail branches use .w (T3).
    movw r0, #0x0800
    movt r0, #0x2000             @ r0 = 0x20000800 (scratch)
    movw r1, #0x1234
    movt r1, #0xABCD             @ r1 = 0xABCD1234
    str  r1, [r0]                @ seed word@0
    ldrex r2, [r0]               @ r2 = 0xABCD1234, tag word@0
    cmp  r2, r1
    bne.w fail
    strex r3, r2, [r0]           @ hit -> status 0
    cmp  r3, #0
    bne.w fail
    strex r4, r2, [r0]           @ stale (monitor Open) -> status 1
    cmp  r4, #1
    bne.w fail
    ldrex r5, [r0]               @ re-tag, r5 = 0xABCD1234
    clrex                        @ ClearExclusiveLocal
    strex r6, r5, [r0]           @ Open after CLREX -> status 1
    cmp  r6, #1
    bne.w fail
    b     .L8d
.L8d:
    @ 8d: LoadWritePC via ldr.w pc (Rt==15): the loaded word carries the
    @ Thumb bit, so PC redirects to pass — the .W load-to-PC path.
    movw r0, #0x0800
    movt r0, #0x2000             @ r0 = 0x20000800
    ldr.w r1, .Laddr8pass        @ r1 = pass|1 (32-bit literal, far pool)
    str.w r1, [r0, #0]           @ store it at 0x20000800
    ldr.w pc, [r0, #0]           @ LoadWritePC: PC = (pass|1)&~1 = pass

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
    .space 940            @ keeps .Lw5far beyond the 1020-byte imm8*4
                          @ range but inside the imm12 4095 limit
                          @ (trimmed from 1500 -> 1248 -> 1008 -> 940 as
                          @ blocks [15], [18] and [19] added code; kept a
                          @ multiple of 4 so .Lw5far stays aligned)
.Lw5far:
    .long 0x3C
    .align 2
.Lexp6orn:
    .long 0xFFFFFFF0
.Lexp6a:
    .long 0x77777777
.Lexp6b:
    .long 0x00770077
.Lexp6c:
    .long 0x77007700
.Lexp7neg:
    .long -286            @ 5 - 0x123 (subw ground truth)
.Laddr7tgt:
    .long .L7tgt          @ forward ADR target address
.Laddr7back:
    .long .L7back         @ backward ADR target address
.Laddr8pass:
    .long pass + 1        @ LoadWritePC target for block [8d]
.Lexp9op1:
    .long 0x0F0F0F0F      @ block [9a] operand 1
.Lexp9op2:
    .long 0x00FF00FF      @ block [9a] operand 2
.Lexp9and:
    .long 0x000F000F      @ 9a: op1 & op2
.Lexp9orr:
    .long 0x0FFF0FFF      @ 9a: op1 | op2
.Lexp9eor:
    .long 0x0FF00FF0      @ 9a: op1 ^ op2
.Lexp9bic:
    .long 0x0F000F00      @ 9a: op1 & ~op2
.Lexp9biclsr:
    .long 0x0F0F000F      @ 9a: op1 & ~(op2 lsr #8)
.Lexp9orn:
    .long 0xFF0FFF0F      @ 9a: op1 | ~op2
.Lexp9eorr:
    .long 0xFF00FF00      @ 9a: op1 ^ (op2 ror #4)
.Lexp9rrx:
    .long 0x80000001      @ 9b: 1 | rrx(1) with C=1
.Lexp9movlsr:
    .long 0x05634007      @ 9e: 0x56340078 lsr #4
.Lexp9mvnlsl:
    .long 0x7FFFFFFF      @ 9e: ~(0x56340078 << 28)
.L10pl:
    .long 0x11228899      @ block [10e] literal pool word (byte 0x99,
                          @ halfword 0x8899)
