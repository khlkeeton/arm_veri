// =============================================================================
// arm_core.v
//
// Multi-cycle ARMv7-M (Cortex-M0-style) CPU core — Phase 3: the 16-bit Thumb
// instruction subset, extended in Phase 5 with the first 32-bit Thumb-2 (.W)
// encodings (B/BL, MOVW/MOVT, LDR literal).
//
// Ground truth: docs/ENCODINGS.md (every encoding cross-checked against
// DDI0403E.e §A5.2/§A7.7 and arm-none-eabi-as 13.2.Rel1), plus the spec
// pseudocode for ConditionPassed()/CurrentCond()/ITAdvance() (§A7.3) and the
// per-instruction Operation blocks (§A7.7).
//
// Implemented:
//   * Data processing: MOV/CMP/ADD/SUB (imm & reg), AND/EOR/ORR/BIC/MVN/TST,
//     shifts (LSL/LSR/ASR imm & reg, ROR reg), ADC/SBC/RSB#0/CMN/MUL,
//     SXTB/SXTH/UXTB/UXTH, REV/REV16/REVSH.
//   * Loads/stores: LDR/STR/LDRH/STRH/LDRB/STRB/LDRSB/LDRSH — immediate,
//     SP-relative, register-offset and PC-relative (literal) forms.
//   * Stack/multiple: PUSH, POP, STM, LDM (T1 forms) and the 32-bit .W
//     family — LDM/LDMIA, STM/STMIA, LDMDB, STMDB with the PC/LR list
//     slots and LoadWritePC.
//   * Branches: B, B<cond>, CBZ, CBNZ, BX, BLX (reg), MOV/ADD-to-PC;
//     32-bit unconditional B/BL .W (T4) and conditional B<c>.W (T3)
//     (Phase 5).
//   * 32-bit Thumb-2 (.W, Phase 5, partial): MOVW/MOVT, LDR (literal) .W,
//     LDR/STR (immediate) .W (incl. the SP-relative Rn==13 form), the
//     byte/halfword immediate family — LDRB/LDRH/STRB/STRH .W plus
//     LDRSB/LDRSH .W and their PC-relative literal forms — the
//     data-processing (shifted register) family — AND/BIC/ORR/ORN/EOR/
//     ADD/ADC/SBC/SUB/RSB with the TST/TEQ/CMP/CMN and MOV/MVN aliases —
//     the data-processing (modified immediate) family with its aliases and
//     the ADD/SUB SP forms, and the data-processing (plain binary immediate)
//     ADDW/SUBW plus the 32-bit ADR, and the load/store indexing forms —
//     the 32-bit (register) offsets (Rm LSL #0-3) and the T3 immediate
//     post-/pre-indexed and negative-offset forms with base writeback,
//     the multiply/divide family — MUL (T2 redirect), MLA/MLS,
//     UMULL/SMULL and SDIV/UDIV — the 32-bit LDM/STM family
//     (LDM/LDMIA, STM/STMIA, LDMDB, STMDB, with the PC/LR list slots)
//     and the bit-field family SBFX/UBFX/BFI/BFC; every other 32-bit
//     encoding halts UNDEFINED until a later step.
//   * IT blocks: full ITSTATE semantics; B<cond> uses its own condition field,
//     every other instruction in a block uses IT[7:4] (CurrentCond(), §A7.3.1).
//   * Reset: architectural vector fetch — SP from 0x00000000, PC from
//     0x00000004 (bit[0] masked; vector entries carry the Thumb bit).
//
// PC convention during execute of the instruction at epc:
//   * regs[15] holds epc+2 (incremented when the fetch completes).
//   * Reading R15 as an operand sees regs[15]+2 == epc+4 (Thumb PC-read rule).
//   * Branch base is epc+4; literal-load base is Align(epc+4, 4).
//   * BLX sets LR = regs[15]<31:1>:'1' == (epc+2)|1 (the return address).
//   * 32-bit instructions: regs[15] is advanced only once (epc+2) across both
//     halfword fetches; a sticky was32 flag makes the NEXT fetch start at
//     epc+4 (it is cleared by anything that redirects PC).
//
// PC-write semantics (§A7.7):
//   * MOV/ADD with d==15 -> ALUWritePC: PC = result & ~1, no flags, no fault.
//   * BX / BLX            -> BXWritePC:  target bit[0]==0 halts (HALT_PCFAULT).
//   * POP / LDM with PC   -> LoadWritePC: bit[0]==0 halts (HALT_PCFAULT).
//   * B / B<cond> / CBZ / CBNZ branch to the computed (even) target directly.
//
// Deliberate simplifications (documented deviations):
//   * Most 32-bit (.W) encodings (see docs/ENCODINGS.md for the decoded set),
//     MPU, NVIC and the exception model are later phases. SVC/BKPT/UDF and
//     UNDEFINED/reserved encodings latch a halt cause and stop the core
//     (observable via halted/halt_cause) instead of raising an exception. Bus
//     errors halt with HALT_BUSERR (BusFault is phase 6/7).
//   * APSR.Q (saturation) is a sticky flag: SSAT/USAT set it when they
//     saturate (step 13); nothing reads it yet (MRS/MSR arrive in phase 8).
//   * STMEA-with-base-not-lowest-in-list stores the base register's OLD value
//     (architecturally UNKNOWN; deterministic choice).
//   * R0-R12 are cleared by reset (simulation convenience; real hardware leaves
//     them UNKNOWN). R13/R15 come from the vector fetch.
//   * An IT instruction inside an active IT block is treated as UNDEFINED.
//   * Every 16-bit hint (allocated NOP-compatible hints and unallocated hint
//     encodings, Table A5-7) executes as a NOP: this model has no event
//     register, power management, or barrier side effects to model.
//
// Bus master protocol (matches arm_bus.v): m_req/m_addr/m_we/m_wdata/m_strb are
// registered and held for one clock; the single-cycle slaves return
// m_rvalid/m_rdata/m_error on the following clock.
// =============================================================================
`timescale 1ns / 1ps
`default_nettype none

module arm_core (
    input  wire        clk,
    input  wire        rst_n,

    // ---- bus master port (arm_bus m_*) ----
    output reg         m_req,
    output reg  [31:0] m_addr,
    output reg         m_we,
    output reg  [31:0] m_wdata,
    output reg  [3:0]  m_strb,
    input  wire [31:0] m_rdata,
    input  wire        m_rvalid,
    input  wire        m_error,

    // ---- core status ----
    output wire        halted,
    output wire [2:0]  halt_cause,   // HALT_* below

    // ---- trace / debug ----
    output wire [31:0] dbg_pc,       // address of the instruction in flight
    output wire [15:0] dbg_ir,       // last fetched halfword
    output wire [3:0]  dbg_state     // FSM state (debug)
);

    // ---- halt causes ----
    localparam [2:0] HALT_NONE   = 3'b000,
                     HALT_SVC    = 3'b001,
                     HALT_BKPT   = 3'b010,
                     HALT_UDF    = 3'b011,
                     HALT_PCFAULT = 3'b100,   // BX/POP/LDM PC target bit[0]==0
                     HALT_UNDEF  = 3'b101,   // undefined / reserved encoding
                     HALT_BUSERR = 3'b110;   // bus error response

    // ---- FSM states ----
    // (5-bit: the 32-bit Thumb path adds a second halfword fetch, S_FETCH2 /
    //  S_FETCH2_W, after S_FETCH_W detects ir[15:11] in {11101,11110,11111}.)
    localparam [4:0] S_RST_SP    = 5'd0,
                     S_RST_SP_W  = 5'd1,
                     S_RST_PC    = 5'd2,
                     S_RST_PC_W  = 5'd3,
                     S_FETCH     = 5'd4,
                     S_FETCH_W   = 5'd5,
                     S_EXEC      = 5'd6,
                     S_LDR_REQ   = 5'd7,
                     S_LDR_W     = 5'd8,
                     S_STR_REQ   = 5'd9,
                     S_STR_W     = 5'd10,
                     S_BT_REQ    = 5'd11,
                     S_BT_W      = 5'd12,
                     S_BT_WB     = 5'd13,
                     S_HALT      = 5'd14,
                     S_DEC       = 5'd15,
                     S_FETCH2    = 5'd16,   // 32-bit: request second halfword
                     S_FETCH2_W  = 5'd17;   // 32-bit: sample second halfword

    // ---- instruction classes (decode result) ----
    localparam [2:0] CLS_ALU    = 3'd0,  // single-cycle ALU / branch / misc
                     CLS_LDR    = 3'd1,  // load via bus
                     CLS_STR    = 3'd2,  // store via bus
                     CLS_BT     = 3'd3,  // block transfer (PUSH/POP/STM/LDM)
                     CLS_HALT   = 3'd4,  // SVC / BKPT / UDF
                     CLS_UNDEF  = 3'd5;  // undefined / reserved encoding

    // ---- ALU op codes (match arm_alu.v localparams) ----
    localparam [3:0] ALU_AND = 4'd0, ALU_EOR = 4'd1, ALU_SUB = 4'd2,
                     ALU_RSB = 4'd3, ALU_ADD = 4'd4, ALU_ADC = 4'd5,
                     ALU_SBC = 4'd6, ALU_ORR = 4'd7, ALU_BIC = 4'd8,
                     ALU_ORN = 4'd9;

    // =========================================================================
    // Register file (R0-R15). R15 is the PC. A read of R15 as an operand sees
    // regs[15]+2 (== epc+4). Single write port; three asynchronous read ports
    // (register-offset stores need base, offset and data simultaneously).
    // =========================================================================
    reg  [31:0] regs [0:15];
    reg  [3:0]  rd_a, rd_b, rd_c;        // read addresses (driven by decoder)
    wire [31:0] ra_data = (rd_a == 4'd15) ? (regs[15] + 32'd2) : regs[rd_a];
    wire [31:0] rb_data = (rd_b == 4'd15) ? (regs[15] + 32'd2) : regs[rd_b];
    wire [31:0] rc_data = (rd_c == 4'd15) ? (regs[15] + 32'd2) : regs[rd_c];

    // PC views during execute (regs[15] == epc+2).
    wire [31:0] pc_plus4 = regs[15] + 32'd2;             // epc+4
    wire [31:0] pc_op    = pc_plus4;                     // branch base
    wire [31:0] pc_aln   = {pc_plus4[31:2], 2'b00};      // Align(epc+4, 4)

    // =========================================================================
    // Flags (APSR N/Z/C/V/Q). Q is sticky: SSAT/USAT set it on saturation.
    // =========================================================================
    reg n_flag, z_flag, c_flag, v_flag, q_flag;

    // =========================================================================
    // Instruction register (the fetched halfword) and decoded control.
    // =========================================================================
    reg  [15:0] ir_r;
    wire [15:0] ir = ir_r;
    // Second halfword of a 32-bit Thumb instruction (ir[15:11] in
    // {11101,11110,11111}). Only meaningful after S_FETCH2_W; stale otherwise
    // (16-bit decodes never read it).
    reg  [15:0] ir2_r;
    wire [15:0] ir2 = ir2_r;
    // Set by S_FETCH_W when the instruction just sampled is 32 bits, so the
    // NEXT fetch skips the halfword that is already in ir2.  regs[15] is only
    // ever advanced once (epc+2) for a 32-bit instruction, so without this
    // flag the second halfword would be re-fetched and executed as the
    // following instruction.  Cleared whenever an instruction redirects PC
    // (branch taken, ALUWritePC, LoadWritePC, POP into PC): the new stream is
    // a fresh instruction sequence starting at the target.
    reg         was32_r;
    wire        was32 = was32_r;

    // Halfword currently presented by the bus (lane-select per §A3.3), and the
    // 32-bit dispatch predicate on it (DDI0403E.e §A5.1: hw1[15:11] in
    // {11101,11110,11111} => first halfword of a 32-bit instruction).
    wire [15:0] fetch_hw   = m_addr[1] ? m_rdata[31:16] : m_rdata[15:0];
    wire        fetch_is32 = (fetch_hw[15:11] == 5'b11101) ||
                             (fetch_hw[15:11] == 5'b11110) ||
                             (fetch_hw[15:11] == 5'b11111);

    // 32-bit B/BL .W branch offset (Table A5-13 / B/BL encoding T4):
    //   imm32 = SignExtend(S:I1:I2:imm10:imm11:'0', 25)
    //   S = ir[10], imm10 = ir[9:0], J1 = ir2[13], J2 = ir2[11],
    //   imm11 = ir2[10:0], I1 = ~(J1^S), I2 = ~(J2^S).
    wire [24:0] br32_imm25 = {ir[10], ~(ir2[13] ^ ir[10]), ~(ir2[11] ^ ir[10]),
                              ir[9:0], ir2[10:0], 1'b0};
    wire [31:0] br32_imm   = {{7{br32_imm25[24]}}, br32_imm25};

    // 32-bit B<c>.W branch offset (A7.7.12 encoding T3):
    //   imm32 = SignExtend(S:J2:J1:imm6:imm11:'0', 32)
    //   S = ir[10], J1 = ir2[13], J2 = ir2[11], imm6 = ir[5:0],
    //   imm11 = ir2[10:0].  hw1 = 11110 S cond[3:0] imm6; hw2 = 1 0 J1 0
    //   J2 imm11 — hw2[12]==0 (with hw2[15]==1) is what separates T3 from
    //   the T4 B/BL .W forms (hw2[12]==1).
    wire [20:0] br3_imm21 = {ir[10], ir2[11], ir2[13], ir[5:0], ir2[10:0], 1'b0};
    wire [31:0] br3_imm   = {{11{br3_imm21[20]}}, br3_imm21};

    // 32-bit MOVW / MOVT immediate (DDI0403E.e A7.7.76 encoding T3, A7.7.79):
    //   imm16 = imm4:i:imm3:imm8 = ir[3:0] : ir[10] : ir2[14:12] : ir2[7:0].
    // MOVW writes ZeroExtend(imm16); MOVT writes imm16 to Rd<31:16 and leaves
    // Rd<15:0> unchanged.
    wire [15:0] mov_imm16 = {ir[3:0], ir[10], ir2[14:12], ir2[7:0]};

    // 32-bit modified immediate (DDI0403E.e A5.3.1 Table A5-10, expansion
    // A5.3.2 / ThumbExpandImm_C).  hw1 = 11110 i op[4:0] S Rn, hw2 = 0 imm3
    // Rd imm8;  imm12 = i:imm3:imm8.  Ten ops are allocated (AND BIC ORR ORN
    // EOR ADD ADC SBC SUB RSB); every other op in the space stays UNDEFINED.
    // Aliases/redirects share the shell (same bits, different semantics):
    //   ORR/ORN with Rn==1111   -> MOV / MVN  (result = imm32 / ~imm32)
    //   AND/EOR with Rd==1111&&S -> TST / TEQ (flags only, result discarded)
    //   ADD/SUB with Rd==1111&&S -> CMN / CMP (flags only, result discarded)
    //   ADD/SUB with Rn==1101   -> ADD/SUB (SP +- immediate) T3 (d==13 legal)
    // All modified-imm ops have op[4]=0, so they cannot collide with the
    // MOVW/MOVT/ADDW/SUBW shells (op[5]=1) or the branch arm (ir2[15]==1).
    wire [4:0]  mi_op    = ir[9:5];
    wire        mi_S     = ir[4];
    wire [3:0]  mi_Rn    = ir[3:0];
    wire [3:0]  mi_Rd    = ir2[11:8];
    wire        mi_op_ok = (mi_op == 5'b00000) || (mi_op == 5'b00001) ||
                           (mi_op == 5'b00010) || (mi_op == 5'b00011) ||
                           (mi_op == 5'b00100) || (mi_op == 5'b01000) ||
                           (mi_op == 5'b01010) || (mi_op == 5'b01011) ||
                           (mi_op == 5'b01101) || (mi_op == 5'b01110);
    // ThumbExpandImm_C: imm12<11:10> == '00' selects one of four byte-pattern
    // constants (imm8 == 0 with imm3 != 000 is UNPREDICTABLE); otherwise
    // ROR(ZeroExtend('1':imm12<6:0>), imm12<11:7>) — the rotate amount is
    // 8..31 in that branch.  Carry-out: '00' patterns pass the carry-in
    // (APSR.C) through unchanged; the rotation yields imm32<31> (ROR_C:
    // carry_out = result<31>).
    wire [11:0] mi_imm12  = {ir[10], ir2[14:12], ir2[7:0]};
    wire        mi_rot    = (mi_imm12[11:10] != 2'b00);
    wire [31:0] mi_imm_b0 = {24'd0, mi_imm12[7:0]};                      // 0x000000XX
    wire [31:0] mi_imm_b1 = {8'd0, mi_imm12[7:0], 8'd0, mi_imm12[7:0]};  // 0x00XX00XX
    wire [31:0] mi_imm_b2 = {mi_imm12[7:0], 8'd0, mi_imm12[7:0], 8'd0};  // 0xXX00XX00
    wire [31:0] mi_imm_b3 = {4{mi_imm12[7:0]}};                          // 0xXXXXXXXX
    wire [31:0] mi_imm_norot = (mi_imm12[9:8] == 2'b00) ? mi_imm_b0 :
                               (mi_imm12[9:8] == 2'b01) ? mi_imm_b1 :
                               (mi_imm12[9:8] == 2'b10) ? mi_imm_b2 :
                                                             mi_imm_b3;
    wire [31:0] mi_unrot = {24'd0, 1'b1, mi_imm12[6:0]};
    wire [4:0]  mi_rotam = mi_imm12[11:7];
    // Wrap-around shift: (5'd0 - mi_rotam) == 32 - mi_rotam; for the unused
    // amount-0 case this degenerates to a plain passthrough (x>>0 | x<<0).
    wire [31:0] mi_ror   = (mi_unrot >> mi_rotam) | (mi_unrot << (5'd0 - mi_rotam));
    wire [31:0] mi_imm32 = mi_rot ? mi_ror : mi_imm_norot;
    wire        mi_carry = mi_rot ? mi_ror[31] : c_flag;
    // UNPREDICTABLE expansion corner: imm12 in {0x100, 0x200, 0x300}.
    wire        mi_exp_undef = !mi_rot && (mi_imm12[7:0] == 8'd0) &&
                               (mi_imm12[9:8] != 2'b00);

    // 32-bit plain binary immediate (DDI0403E.e A5.3.3 Table A5-12).  Same
    // imm12 packing as the modified immediate (i:imm3:imm8 = ir[10]:ir2[14:12]:
    // ir2[7:0]), but used as a plain zero-extended 12-bit value.  The class is
    // ir[15:11]==11110 with ir[9]==1; op = ir[8:4] (00000 = Add Wide / ADDW,
    // 01010 = Subtract Wide / SUBW), and Rn == 1111 redirects either to ADR
    // (Align(PC,4) base).  The T4 forms carry NO S bit: no flags, no IT
    // restrictions.
    wire [31:0] pb_imm32 = {20'd0, ir[10], ir2[14:12], ir2[7:0]};

    // 32-bit data processing (shifted register) (DDI0403E.e A5.3.1 Table
    // A5-22).  hw1 = 11101 0 op[4:0] S Rn, hw2 = 0 imm3 Rd imm2 type Rm;
    // operand1 = Rn, operand2 = Shift(Rm, type, imm3:imm2) through the ALU
    // shifter (shift_n = imm3:imm2, shift_t = type).  Ten ops are allocated
    // (AND BIC ORR ORN EOR ADD ADC SBC SUB RSB); op 0110 is the v7E-M PKHBT
    // (out of scope) and every other op stays UNDEFINED.  Aliases/redirects
    // share the shell (same bits, different semantics):
    //   AND/EOR with Rd==1111&&S -> TST / TEQ (flags only, result discarded)
    //   ADD/SUB with Rd==1111&&S -> CMN / CMP (flags only, result discarded)
    //   ORR/ORN with Rn==1111   -> MOV / MVN; the shell honours the shift
    //     field (gas: mov.w r0,r1,lsl #5 = ea4f 1041), so operand1 is fed
    //     zero and the ALU computes 0|shifted / 0|~shifted.  Carry-out is
    //     the shifter carry; for the only gas-encodable movs.w form (LSL #0)
    //     that passes C through, matching the MOV section's "C unchanged".
    //   ADD/SUB with Rn==1101   -> ADD/SUB (SP +- register): Rd==13 requires
    //     LSL with shift <= 3 (gas rejects anything else).
    wire [4:0] sr_op    = ir[9:5];
    wire       sr_S     = ir[4];
    wire [3:0] sr_Rn    = ir[3:0];
    wire [3:0] sr_Rd    = ir2[11:8];
    wire [3:0] sr_Rm    = ir2[3:0];
    wire [1:0] sr_type  = ir2[5:4];
    wire [4:0] sr_imm5  = {ir2[14:12], ir2[7:6]};
    // SP-form corner: Rd==13 requires LSL (type 00) with amount <= 3.
    wire       sr_sp_bad = (sr_Rd == 4'd13) &&
                           (sr_type != 2'b00 || sr_imm5 > 5'd3);

    // ---- decoded ALU / operand control (combinational, from ir) ----
    reg  [2:0]  cls;              // instruction class
    reg  [3:0]  d_rd;             // destination register index (writes)
    reg         d_wr_en;          // 1: write d_rd (register-writing instrs)
    reg  [1:0]  d_op1_sel;        // 0: ra_data  1: zero  2: ones  3: Align(PC,4)
    reg         d_op2_imm;        // 1: op2 = d_imm  0: op2 = rb_data
    reg  [31:0] d_imm;            // immediate operand (zero/sign extended)
    reg  [3:0]  d_rm;             // shift-amount / offset register (shift_reg)
    reg  [3:0]  d_mul_a, d_mul_b; // multiplier operand register indices
    reg  [2:0]  d_mul_mode;       // step 9: 000 MUL low word, 001 MLA,
                                  //   010 MLS, 011 UMULL, 100 SDIV,
                                  //   101 UDIV, 110 SMULL (UMULL/SMULL
                                  //   write the RdLo/RdHi pair)
    reg  [3:0]  d_mul_ra;         // MLA/MLS addend register (Ra)
    reg  [3:0]  d_mul_rdhi;       // UMULL/SMULL RdHi
    reg  [3:0]  d_alu_op;
    reg  [1:0]  d_stype;          // shifter type (00 LSL,01 LSR,10 ASR,11 ROR)
    reg  [4:0]  d_simm;           // immediate shift amount
    reg         d_use_reg;        // 1: shift amount from d_rm
    reg         d_setflags;       // instruction updates flags at all
    reg         d_wN, d_wZ, d_wC, d_wV;  // which flags to write
    reg         d_c_exp;         // 1: C flag comes from the modified-immediate
                                 //    expansion carry (mi_carry) instead of the
                                 //    ALU carry (logical ops / MOV / MVN /
                                 //    TST / TEQ; arithmetic keeps the ALU)
    reg         d_pc_write;       // destination is PC (ALUWritePC). Only the
                                  // 4-bit-dest forms (ADD/MOV reg T2/T1 at
                                  // 0x44xx/0x46xx, d = {ir[7],ir[2:0]}) can
                                  // encode d==15; every 3-bit Rd form
                                  // addresses r0-r7 only, never PC.
    reg  [3:0]  d_res_cls;        // writeback result source: 0 ALU, 1 MUL, 2 EXT,
                                  // 3 MOVW imm16, 4 MOVT {imm16, old[15:0]},
                                  // 5 mod-imm MOV (imm32), 6 mod-imm MVN (~imm32),
                                  // 7 bit-field (SBFX/UBFX/BFI/BFC),
                                  // 8 saturate (SSAT/USAT)
    reg         d_sat_en;         // SSAT/USAT: set sticky APSR.Q on saturation
    reg  [2:0]  d_ext_op;         // extend/reverse select (d_res_cls==2)
    reg  [1:0]  d_bf_sel;         // bit-field select (d_res_cls==7):
                                  // 0 SBFX, 1 UBFX, 2 BFI, 3 BFC
    // ---- load/store control ----
    reg  [1:0]  d_ls_size;        // 00 word, 01 half, 10 byte
    reg         d_ls_sign;        // sign-extend on load
    reg  [3:0]  d_ls_rt;          // load destination
    reg         d_ls_literal;     // PC-relative literal load
    reg         d_ls_sp;          // SP-relative (base forced to R13)
    reg         d_ls_regoff;      // register offset (op2 = rb_data = Rm)
    reg  [1:0]  d_ls_rshift;      // 32-bit register form: LSL #0-3 on Rm
    reg         d_ls_post;        // T3: post-indexed (address = base, the
                                  //     writeback value is base +/- imm8)
    reg         d_ls_wb;          // T3: W==1 — write base back after the
                                  //     transfer (target = Rn = rd_a)
    reg         d_ls_excl;        // step 16: exclusive transfer (LDREX*/
                                  //   STREX*): tag/check the local monitor
    // ---- branch control ----
    reg  [2:0]  d_br_kind;        // 0 none,1 B/B<cond>,2 CBZ,3 CBNZ,4 BX,5 BLX,
                                  // 6 BL .W (32-bit, links LR)
    reg  [31:0] d_br_target;      // computed branch target
    reg         d_br_taken;       // branch condition holds
    // ---- block transfer control ----
    reg  [15:0] d_bt_list;        // register list (bit i = register i)
    reg  [1:0]  d_bt_mode;        // 0 PUSH, 1 POP, 2 STM, 3 LDM
    reg         d_bt_store;       // 1: store (PUSH/STM), 0: load (POP/LDM)
    reg  [3:0]  d_bt_base;        // base register index (13 for PUSH/POP)
    reg         d_bt_wb;          // write base back after transfers
    reg         d_bt_db;          // step 10: 1 = DB (STMDB/LDMDB .W): the
                                  //   transfers start 4*count below the base
    // ---- misc instruction control ----
    reg         d_it_en;          // IT instruction: load ITSTATE from ir[7:0]
    reg         d_nop;            // NOP hint
    reg         d_clr_excl;       // step 16: CLREX — ClearExclusiveLocal()
    // ---- halt control ----
    reg  [2:0]  d_halt_cause;

    // sign-extend helpers for immediates
    wire [31:0] imm8_z  = {24'd0, ir[7:0]};
    wire [31:0] imm8_s  = {{24{ir[7]}}, ir[7:0]};
    wire [31:0] imm5_z  = {27'd0, ir[10:6]};

    // =========================================================================
    // ALU / shifter instantiation. operand2 is the shifted operand; operand1 is
    // used unshifted. carry_in is APSR.C.
    // =========================================================================
    wire [31:0] alu_op1 = (d_op1_sel == 2'd1) ? 32'd0 :
                          (d_op1_sel == 2'd2) ? 32'hFFFF_FFFF :
                          (d_op1_sel == 2'd3) ? pc_aln :            // ADR
                          ra_data;
    wire [31:0] alu_op2 = d_op2_imm ? d_imm : rb_data;

    wire [31:0] alu_result;
    wire        alu_carry;
    wire        alu_ovf;

    arm_alu u_alu (
        .operand1   (alu_op1),
        .operand2   (alu_op2),
        .shift_type (d_stype),
        .shift_imm  (d_simm),
        .shift_reg  (rm_data),
        .use_reg    (d_use_reg),
        .carry_in   (c_flag),
        .alu_op     (d_alu_op),
        .result     (alu_result),
        .carry_out  (alu_carry),
        .overflow   (alu_ovf)
    );

    // Shift-amount register view (R15 reads as epc+4, consistent with operands).
    wire [31:0] rm_data = (d_rm == 4'd15) ? (regs[15] + 32'd2) : regs[d_rm];

    // Multiplier: combinational 32x32 -> low 32 bits (Phase-3 choice).
    // Step 9 adds the 64-bit products (UMULL unsigned, SMULL sign-
    // extended signed — the LOW word is identical either way, the high
    // word is not) and a combinational divider for SDIV/UDIV.  The whole
    // family never writes flags.
    wire [31:0] mul_a = regs[d_mul_a];
    wire [31:0] mul_b = regs[d_mul_b];
    wire [63:0] mul_prod64 = {32'd0, mul_a} * {32'd0, mul_b};
    wire signed [63:0] smul_prod64 =
        $signed({{32{mul_a[31]}}, mul_a}) *
        $signed({{32{mul_b[31]}}, mul_b});
    wire [31:0] mul_addend = regs[d_mul_ra];
    // SDIV: RoundTowardsZero of the signed quotient.  The division lives
    // in its own signed wire — inside the mixed-sign ternary below the
    // expression context would coerce it back to unsigned.  Divisor 0
    // gives 0 (no trap); 0x80000000 / -1 wraps to 0x80000000 per the
    // spec note.
    wire        div_zero = (mul_b == 32'd0);
    wire        div_ovf  = (mul_a == 32'h8000_0000) &&
                           (mul_b == 32'hFFFF_FFFF);
    wire signed [31:0] div_a_s = mul_a;
    wire signed [31:0] div_b_s = mul_b;
    wire signed [31:0] div_q_s_raw = div_a_s / div_b_s;
    wire [31:0] div_q_s  = div_zero ? 32'd0 :
                           div_ovf  ? 32'h8000_0000 :
                                      div_q_s_raw;
    wire [31:0] div_q_u  = div_zero ? 32'd0 : (mul_a / mul_b);
    wire [31:0] mul_result =
        (d_mul_mode == 3'd1) ? (mul_prod64[31:0] + mul_addend) : // MLA
        (d_mul_mode == 3'd2) ? (mul_addend - mul_prod64[31:0]) : // MLS
        (d_mul_mode == 3'd4) ? div_q_s :                         // SDIV
        (d_mul_mode == 3'd5) ? div_q_u :                         // UDIV
                               mul_prod64[31:0];                 // MUL/pair lo

    // Extend / byte-reverse results (operand = rb_data = Rm).
    wire [31:0] ext_sxtb  = {{24{rb_data[7]}},  rb_data[7:0]};
    wire [31:0] ext_sxth  = {{16{rb_data[15]}}, rb_data[15:0]};
    wire [31:0] ext_uxtb  = {24'd0, rb_data[7:0]};
    wire [31:0] ext_uxth  = {16'd0, rb_data[15:0]};
    wire [31:0] ext_rev   = {rb_data[7:0],   rb_data[15:8],
                             rb_data[23:16], rb_data[31:24]};
    wire [31:0] ext_rev16 = {rb_data[23:16], rb_data[31:24],
                             rb_data[7:0],   rb_data[15:8]};
    wire [31:0] ext_revsh = {{16{rb_data[7]}}, rb_data[7:0], rb_data[15:8]};

    wire [31:0] ext_result =
        (d_ext_op == 3'd0) ? ext_sxtb  :
        (d_ext_op == 3'd1) ? ext_sxth  :
        (d_ext_op == 3'd2) ? ext_uxtb  :
        (d_ext_op == 3'd3) ? ext_uxth  :
        (d_ext_op == 3'd4) ? ext_rev   :
        (d_ext_op == 3'd5) ? ext_rev16 :
                             ext_revsh;

    // ---- bit-field results (SBFX/UBFX/BFI/BFC, step 12) ------------------
    // hw2 = 0 lsb[4:2] Rd lsb[1:0] 0 F[4:0] with F = msb for BFI/BFC (the
    // absolute top bit of the field) and F = width-1 for the extract forms
    // (field = [lsb + width-1 : lsb]).  Operands: ra_data = Rn (source),
    // rb_data = Rd (old destination).  The decode-time UNDEF guards below
    // keep every executed field in range, so the variable shifts/masks
    // never see out-of-range amounts.
    wire [4:0]  bf_lsb  = {ir2[14:12], ir2[7:6]};
    wire [4:0]  bf_f    = ir2[4:0];
    wire [31:0] bf_low  = 32'hFFFF_FFFF >> (31 - bf_f);   // bits [bf_f:0]
    wire [31:0] bf_mins = (32'hFFFF_FFFF << bf_lsb) & bf_low; // bits [msb:lsb]
    // Extract: field = Rn[msb:lsb]; UBFX zero-extends, SBFX sign-extends
    // from the field's top bit (field[bf_f]).
    wire [31:0] bf_field = (ra_data >> bf_lsb) & bf_low;
    wire [31:0] bf_sbfx  = bf_field[bf_f] ? (bf_field | ~bf_low) : bf_field;
    // Insert: Rd[msb:lsb] = Rn[msb-lsb:0]; clear: Rd[msb:lsb] = 0.
    wire [31:0] bf_bfi   = (rb_data & ~bf_mins) |
                           ((ra_data << bf_lsb) & bf_mins);
    wire [31:0] bf_bfc   = rb_data & ~bf_mins;
    wire [31:0] bf_result =
        (d_bf_sel == 2'd0) ? bf_sbfx  :
        (d_bf_sel == 2'd1) ? bf_field :
        (d_bf_sel == 2'd2) ? bf_bfi   :
                             bf_bfc;
    // Decode-time UNDEF guards (file-header convention):
    //   bf_ovf: lsb + width-1 > 31 — extract forms only
    //   bf_inv: msb < lsb — BFI/BFC only
    wire [5:0] bf_sum = {1'b0, bf_lsb} + {1'b0, bf_f};
    wire       bf_ovf = (bf_sum > 6'd31);
    wire       bf_inv = (bf_f < bf_lsb);

    // ---- saturating ops (SSAT/USAT, step 13) ------------------------------
    // hw1 = 11110 0 1 1 usat 0 sh 0 Rn (ir[7] = USAT select, ir[5] = sh:
    // 0 LSL / 1 ASR); hw2 = 0 imm3[2:0] Rd[3:0] imm2[1:0] 0 sat_imm[4:0]; the
    // shift amount is imm3:imm2.  saturate_to = sat_imm+1 (SSAT, 1..32) or
    // sat_imm (USAT, 0..31).  operand = Shift(Rn, {sh,1'b0}, imm3:imm2) —
    // APSR.C is ignored.  SSAT writes SignExtend(result, 32), USAT
    // ZeroExtend(result, 32); both set the sticky APSR.Q when they saturate.
    // Decode-time UNDEF guards (file-header convention): d/n in {13,15}; and
    // ASR #0 (sh && amount==0 — the HaveDSPExt redirect to SSAT16/USAT16,
    // UNDEFINED here).  gas rewrites "asr #0" to "lsl #0", so the ASR-#0
    // corner is only hand-encodable.
    wire        sat_usat  = ir[7];                    // 0 SSAT, 1 USAT
    wire        sat_sh    = ir[5];                    // 0 LSL, 1 ASR
    wire [4:0]  sat_simm  = {ir2[14:12], ir2[7:6]};   // imm3:imm2
    wire [4:0]  sat_imm   = ir2[4:0];
    wire [5:0]  sat_to    = sat_usat ? {1'b0, sat_imm}
                                     : ({1'b0, sat_imm} + 6'd1);   // 0..32
    wire [1:0]  sat_stype = {sat_sh, 1'b0};           // 00 LSL, 10 ASR

    // Shift Rn by the immediate amount.  rd_a = ir[3:0] (Rn); Rn 13/15 are
    // UNDEF'd, so ra_data is always a real register on a committed path.
    // APSR.C is ignored and carry_out is unused.
    wire [31:0] sat_operand;
    arm_shifter u_sat_shifter (
        .data      (ra_data),
        .stype     (sat_stype),
        .simm      (sat_simm),
        .sreg      (32'd0),
        .use_reg   (1'b0),
        .carry_in  (c_flag),
        .q         (sat_operand),
        .carry_out (               )
    );

    // SatQ clamp helpers, each returning {sat, result[31:0]}.  The negative
    // branch of SignedSatQ flips the sign bit so every comparison is an
    // unsigned compare of same-sign values (avoids the mixed-sign coercion
    // trap that burned signed division earlier).
    function [32:0] sat_signed_q(input [31:0] x, input [5:0] bits);
        reg [31:0] maxp, minn;
        reg        neg, in_range;
        begin
            maxp     = (32'd1 << (bits - 6'd1)) - 32'd1;  // 2^(bits-1) - 1
            minn     = ~maxp;                             // -2^(bits-1)
            neg      = x[31];
            in_range = neg ? ((x ^ 32'h8000_0000) >= (minn ^ 32'h8000_0000))
                           : (x <= maxp);
            if (in_range)          sat_signed_q = {1'b0, x};
            else if (neg)          sat_signed_q = {1'b1, minn};
            else                   sat_signed_q = {1'b1, maxp};
        end
    endfunction

    function [32:0] sat_unsigned_q(input [31:0] x, input [5:0] bits);
        reg [31:0] maxu;
        begin
            maxu = (32'd1 << bits) - 32'd1;               // 2^bits - 1
            if (x <= maxu)         sat_unsigned_q = {1'b0, x};   // 0 <= x
            else if (x[31])        sat_unsigned_q = {1'b1, 32'd0}; // negative
            else                   sat_unsigned_q = {1'b1, maxu};  // too big
        end
    endfunction

    wire [32:0] sat_q      = sat_usat ? sat_unsigned_q(sat_operand, sat_to)
                                      : sat_signed_q(sat_operand, sat_to);
    wire        sat_flag   = sat_q[32];
    wire [31:0] sat_result = sat_q[31:0];

    // Execute-cycle writeback result.
    wire [31:0] exec_result = (d_res_cls == 4'd1) ? mul_result :
                              (d_res_cls == 4'd2) ? ext_result :
                              (d_res_cls == 4'd3) ? {16'd0, mov_imm16} :
                              (d_res_cls == 4'd4) ? {mov_imm16, ra_data[15:0]} :
                              (d_res_cls == 4'd5) ? mi_imm32 :
                              (d_res_cls == 4'd6) ? ~mi_imm32 :
                              (d_res_cls == 4'd7) ? bf_result :
                              (d_res_cls == 4'd8) ? sat_result :
                              alu_result;

    // Load/store address: base + offset.  The 32-bit register form shifts
    // Rm left by d_ls_rshift (LSL #0-3); post-indexed T3 accesses the base
    // itself and writes offset_addr (base +/- imm8) back to Rn.
    wire [31:0] ls_base = d_ls_literal ? pc_aln   :
                          d_ls_sp      ? regs[13] :
                                         ra_data;
    wire [31:0] ls_rm_sh = (d_ls_rshift == 2'd1) ? {rb_data[30:0], 1'b0} :
                           (d_ls_rshift == 2'd2) ? {rb_data[29:0], 2'b0} :
                           (d_ls_rshift == 2'd3) ? {rb_data[28:0], 3'b0} :
                                                   rb_data;
    wire [31:0] ls_off   = d_ls_regoff ? ls_rm_sh : d_imm;
    wire [31:0] ls_addr  = ls_base + (d_ls_post ? 32'd0 : ls_off);
    wire [31:0] ls_wbval = ls_base + ls_off;

    // ---- step 16: local exclusive monitor (A3.4 / A3.4.1) ----
    // Single processor and no shareable memory in this model, so only the
    // local monitor exists: one word-granular tag.  A successful exclusive
    // load calls SetExclusiveMonitors() (MarkExclusiveLocal) and tags
    // WordAlign(address); ExclusiveMonitorsPass() on a store hits while the
    // tag matches; ClearExclusiveLocal() (CLREX) clears it.  A3.4.1 resets
    // the monitor to Open on every Store-Exclusive attempt, pass or fail,
    // so S_STR_REQ clears it unconditionally for d_ls_excl.  The transfer
    // size passed to Mark/IsExclusiveLocal is absorbed by the IMPLEMENTATION
    // DEFINED region size (>= size, aligned to itself), so one 4-byte tag
    // block per size is a legal choice; aligned exclusive accesses never
    // straddle a word, so the tag compare alone decides the hit.
    reg         excl_valid;       // 1 = Exclusive Access state
    reg  [29:0] excl_tag;         // WordAlign(tagged address) = addr[31:2]
    wire        excl_hit  = excl_valid && (ls_addr[31:2] == excl_tag);

    // Load data extraction (size/sign from the decoder; address is stable).
    wire [15:0] ld_half = ls_addr[1] ? m_rdata[31:16] : m_rdata[15:0];
    wire [7:0]  ld_byte = (ls_addr[1:0] == 2'd0) ? m_rdata[7:0]  :
                          (ls_addr[1:0] == 2'd1) ? m_rdata[15:8] :
                          (ls_addr[1:0] == 2'd2) ? m_rdata[23:16] :
                                                   m_rdata[31:24];
    wire [31:0] ld_ext  = (d_ls_size == 2'b00) ? m_rdata :
                          (d_ls_size == 2'b01) ?
                              (d_ls_sign ? {{16{ld_half[15]}}, ld_half}
                                         : {16'd0, ld_half}) :
                              (d_ls_sign ? {{24{ld_byte[7]}}, ld_byte}
                                         : {24'd0, ld_byte});

    // =========================================================================
    // Block-transfer sequencer state.
    // =========================================================================
    reg  [31:0] bt_addr;        // address of the next/current transfer
    reg  [4:0]  bt_i;           // register-index cursor (next search starts here)
    reg  [3:0]  bt_cur_reg;     // register index of the in-flight transfer
    reg  [4:0]  bt_count;       // number of registers in the list
    reg  [31:0] bt_wb_val;      // base writeback value (computed at init)
    integer     bi;             // scan loop variable
    reg         found;          // S_BT_REQ: a list bit >= bt_i exists
    reg  [4:0]  next_b;         // S_BT_REQ: that list bit's index

    // =========================================================================
    // Latched state.
    // =========================================================================
    reg  [7:0]  itstate;        // ITSTATE (§A7.3.3): [7:5]=cond_base,
                                // [4]=current polarity, [3:0]=mask/size
    reg  [2:0]  halt_cause_r;
    reg  [31:0] epc_r;          // address of the instruction in flight (debug)
    reg  [4:0]  state;
    // =========================================================================
    // ITSTATE / condition evaluation (§A7.3, DDI0403E.e)
    //
    //   CurrentCond(): B<cond> (1101 cond imm8, cond not 1110/1111) uses its own
    //   4-bit field; every other instruction uses IT[7:4] inside an IT block,
    //   else AL (1110).
    //   ConditionPassed(): base condition from cond[3:1] (Table A7-1), inverted
    //   by cond[0] unless cond == 1111.
    //   InITBlock()  = IT[3:0] != 0000
    //   LastInITBlock() = IT[3:0] == 1000
    //   ITAdvance():  IT[2:0]==000 -> IT<=0, else IT[4:0] <= IT[4:0] << 1
    // =========================================================================
    wire in_it      = (itstate[3:0] != 4'd0);
    wire last_in_it = (itstate[3:0] == 4'b1000);

    // B<cond> T1 (1101 cond imm8, cond not 1110/1111) uses its own cond
    // field per CurrentCond(); it is UNPREDICTABLE inside an IT block
    // (turned into UNDEF by the decoder). Unconditional B T2 (11100 imm11)
    // falls under "all other instructions": inside an IT block (only
    // permitted as the last instruction) it is gated by ITSTATE.IT<7:4>.
    wire is_b_cond  = (ir[15:12] == 4'b1101) &&
                      (ir[11:8] != 4'b1111) && (ir[11:8] != 4'b1110);
    // B<c>.W (T3) is conditional in its own right as well — its cond field
    // is ir[9:6].  The decoder UNDEFs cond 111x and any use inside an IT
    // block, so is_b_cond32 only ever feeds cond_cur for a real T3 branch.
    wire is_b_cond32 = (ir[15:11] == 5'b11110) && ir2[15] && !ir2[14] &&
                       !ir2[12] && (ir[9:7] != 3'b111);
    wire [3:0] cond_cur = is_b_cond    ? ir[11:8]     :
                          is_b_cond32  ? ir[9:6]      :
                          in_it        ? itstate[7:4] :
                                         4'b1110;

    reg cond_base_pass;
    always @* begin
        case (cond_cur[3:1])
            3'b000:  cond_base_pass = z_flag;                       // EQ / NE
            3'b001:  cond_base_pass = c_flag;                       // CS / CC
            3'b010:  cond_base_pass = n_flag;                       // MI / PL
            3'b011:  cond_base_pass = v_flag;                       // VS / VC
            3'b100:  cond_base_pass = c_flag & ~z_flag;             // HI / LS
            3'b101:  cond_base_pass = (n_flag == v_flag);           // GE / LT
            3'b110:  cond_base_pass = (n_flag == v_flag) & ~z_flag; // GT / LE
            default: cond_base_pass = 1'b1;                         // AL
        endcase
    end
    wire cond_pass = (cond_cur[0] && (cond_cur != 4'b1111)) ?
                     ~cond_base_pass : cond_base_pass;

    // Popcount (used for IT mask validation and block-transfer counts).
    function [4:0] popcount5;
        input [15:0] x;
        integer i;
        begin
            popcount5 = 5'd0;
            for (i = 0; i < 16; i = i + 1)
                popcount5 = popcount5 + (x[i] ? 5'd1 : 5'd0);
        end
    endfunction

    // =========================================================================
    // Decoder (combinational, from ir).
    //
    // Top level: ir[15:11]. Verified encodings per docs/ENCODINGS.md.
    // UNPREDICTABLE encodings the spec pins down are turned into UNDEFINED
    // halts (deterministic choice, documented in the file header):
    //   * MOVS (register) T2 (0000000000 form) inside an IT block
    //   * MOV (register) T1 / LDR literal with Rt==PC inside a non-last IT slot
    //   * CBZ / CBNZ inside an IT block
    //   * IT inside an IT block
    //   * B<c>.W (T3), CSDB, ISB, SSBB, PSSBB inside an IT block
    // =========================================================================
    always @* begin
        // ---- defaults: safe single-cycle no-op ----
        cls          = CLS_ALU;
        d_rd         = 4'd0;
        d_wr_en      = 1'b0;
        d_op1_sel    = 2'd0;
        d_op2_imm    = 1'b0;
        d_imm        = 32'd0;
        d_rm         = 4'd0;
        d_mul_a      = 4'd0;
        d_mul_b      = 4'd0;
        d_mul_mode   = 3'd0;
        d_mul_ra     = 4'd0;
        d_mul_rdhi   = 4'd0;
        d_alu_op     = ALU_ADD;
        d_stype      = 2'b00;
        d_simm       = 5'd0;
        d_use_reg    = 1'b0;
        d_setflags   = 1'b0;
        d_wN         = 1'b0;
        d_wZ         = 1'b0;
        d_wC         = 1'b0;
        d_wV         = 1'b0;
        d_c_exp      = 1'b0;
        d_pc_write   = 1'b0;
        d_res_cls    = 3'd0;
        d_bf_sel     = 2'd0;
        d_sat_en     = 1'b0;
        d_ext_op     = 3'd0;
        rd_a         = 4'd0;
        rd_b         = 4'd0;
        rd_c         = 4'd0;
        d_ls_size    = 2'b00;
        d_ls_sign    = 1'b0;
        d_ls_rt      = 4'd0;
        d_ls_literal = 1'b0;
        d_ls_sp      = 1'b0;
        d_ls_regoff  = 1'b0;
        d_ls_rshift  = 2'd0;
        d_ls_post    = 1'b0;
        d_ls_wb      = 1'b0;
        d_ls_excl    = 1'b0;
        d_br_kind    = 3'd0;
        d_br_target  = 32'd0;
        d_br_taken   = 1'b0;
        d_bt_list    = 16'd0;
        d_bt_mode    = 2'd0;
        d_bt_store   = 1'b0;
        d_bt_base    = 4'd13;
        d_bt_wb      = 1'b0;
        d_bt_db      = 1'b0;
        d_it_en      = 1'b0;
        d_nop        = 1'b0;
        d_clr_excl   = 1'b0;
        d_halt_cause = HALT_NONE;

        case (ir[15:11])
        // ====================================================================
        // 000xx / 001xx — shifts and immediate data processing (Table A5-2)
        // ====================================================================
        5'b00000: begin
            // LSL (imm); imm5==0 selects MOV (register) T2 (MOVS)
            if (ir[10:6] == 5'd0) begin
                rd_b      = ir[5:3];                 // Rm
                d_op1_sel = 2'd1;                    // 0 + Rm
                d_alu_op  = ALU_ADD;
                d_rd      = {1'b0, ir[2:0]};
                d_wr_en   = 1'b1;
                if (in_it) begin
                    cls = CLS_UNDEF;                 // MOVS T2 illegal in IT
                end else begin
                    d_setflags = 1'b1;               // N/Z only, C/V unchanged
                    d_wN = 1'b1; d_wZ = 1'b1;
                end
            end else begin
                rd_b       = ir[5:3];                // Rm
                d_op1_sel  = 2'd1;                   // 0 | shifted
                d_alu_op   = ALU_ORR;                // shifter carry -> C
                d_stype    = 2'b00;
                d_simm     = ir[10:6];
                d_rd       = {1'b0, ir[2:0]};
                d_wr_en    = 1'b1;
                d_setflags = !in_it;
                d_wN = 1'b1; d_wZ = 1'b1; d_wC = 1'b1;  // V unchanged
            end
        end
        5'b00001: begin // LSR (imm)
            rd_b       = ir[5:3];
            d_op1_sel  = 2'd1;
            d_alu_op   = ALU_ORR;
            d_stype    = 2'b01;
            d_simm     = ir[10:6];
            d_rd       = {1'b0, ir[2:0]};
            d_wr_en    = 1'b1;
            d_setflags = !in_it;
            d_wN = 1'b1; d_wZ = 1'b1; d_wC = 1'b1;
        end
        5'b00010: begin // ASR (imm)
            rd_b       = ir[5:3];
            d_op1_sel  = 2'd1;
            d_alu_op   = ALU_ORR;
            d_stype    = 2'b10;
            d_simm     = ir[10:6];
            d_rd       = {1'b0, ir[2:0]};
            d_wr_en    = 1'b1;
            d_setflags = !in_it;
            d_wN = 1'b1; d_wZ = 1'b1; d_wC = 1'b1;
        end
        5'b00011: begin
            case (ir[10:9])
            2'b00: begin // ADD (reg) T1: Rd = Rn + Rm  (Rm=[8:6], Rn=[5:3])
                rd_a     = ir[5:3];                 // Rn
                rd_b     = ir[8:6];                 // Rm
                d_alu_op = ALU_ADD;
                d_rd     = {1'b0, ir[2:0]};
                d_wr_en  = 1'b1;
                d_setflags = !in_it;
                d_wN = 1'b1; d_wZ = 1'b1; d_wC = 1'b1; d_wV = 1'b1;
            end
            2'b01: begin // SUB (reg) T1: Rd = Rn - Rm
                rd_a     = ir[5:3];
                rd_b     = ir[8:6];
                d_alu_op = ALU_SUB;
                d_rd     = {1'b0, ir[2:0]};
                d_wr_en  = 1'b1;
                d_setflags = !in_it;
                d_wN = 1'b1; d_wZ = 1'b1; d_wC = 1'b1; d_wV = 1'b1;
            end
            2'b10: begin // ADD (imm3) T1: Rd = Rn + imm3
                rd_a     = ir[5:3];
                d_op2_imm = 1'b1;
                d_imm     = {29'd0, ir[8:6]};
                d_alu_op  = ALU_ADD;
                d_rd      = {1'b0, ir[2:0]};
                d_wr_en   = 1'b1;
                d_setflags = !in_it;
                d_wN = 1'b1; d_wZ = 1'b1; d_wC = 1'b1; d_wV = 1'b1;
            end
            default: begin // SUB (imm3) T1: Rd = Rn - imm3
                rd_a     = ir[5:3];
                d_op2_imm = 1'b1;
                d_imm     = {29'd0, ir[8:6]};
                d_alu_op  = ALU_SUB;
                d_rd      = {1'b0, ir[2:0]};
                d_wr_en   = 1'b1;
                d_setflags = !in_it;
                d_wN = 1'b1; d_wZ = 1'b1; d_wC = 1'b1; d_wV = 1'b1;
            end
            endcase
        end
        5'b00100: begin // MOV (imm) T1: Rd = ZeroExtend(imm8)
            rd_b       = 4'd0;
            d_op1_sel  = 2'd1;                      // 0 + imm
            d_op2_imm  = 1'b1;
            d_imm      = imm8_z;
            d_alu_op   = ALU_ADD;
            d_rd       = {1'b0, ir[10:8]};
            d_wr_en    = 1'b1;
            d_setflags = !in_it;
            d_wN = 1'b1; d_wZ = 1'b1;               // C/V unchanged
        end
        5'b00101: begin // CMP (imm) T1: flags = Rn - imm8
            rd_a      = {1'b0, ir[10:8]};
            d_op2_imm = 1'b1;
            d_imm     = imm8_z;
            d_alu_op  = ALU_SUB;
            d_setflags = 1'b1;                      // always
            d_wN = 1'b1; d_wZ = 1'b1; d_wC = 1'b1; d_wV = 1'b1;
        end
        5'b00110: begin // ADD (imm8) T2: Rd = Rdn + imm8
            rd_a      = {1'b0, ir[10:8]};
            d_op2_imm = 1'b1;
            d_imm     = imm8_z;
            d_alu_op  = ALU_ADD;
            d_rd      = {1'b0, ir[10:8]};
            d_wr_en   = 1'b1;
            d_setflags = !in_it;
            d_wN = 1'b1; d_wZ = 1'b1; d_wC = 1'b1; d_wV = 1'b1;
        end
        5'b00111: begin // SUB (imm8) T2: Rd = Rdn - imm8
            rd_a      = {1'b0, ir[10:8]};
            d_op2_imm = 1'b1;
            d_imm     = imm8_z;
            d_alu_op  = ALU_SUB;
            d_rd      = {1'b0, ir[10:8]};
            d_wr_en   = 1'b1;
            d_setflags = !in_it;
            d_wN = 1'b1; d_wZ = 1'b1; d_wC = 1'b1; d_wV = 1'b1;
        end        // ====================================================================
        // 01000 — data-processing (register) groups (Tables A5-3 / A5-4)
        // ====================================================================
        5'b01000: begin
            if (!ir[10]) begin
                // ---- Group 010000: opcode = ir[9:6], Rm=[5:3], Rn/Rd=[2:0]
                case (ir[9:6])
                4'b0000: begin // AND (reg): Rd = Rn & Rm
                    rd_a = ir[2:0]; rd_b = ir[5:3];
                    d_alu_op = ALU_AND;
                    d_rd = ir[2:0]; d_wr_en = 1'b1;
                    d_setflags = !in_it;
                    d_wN = 1'b1; d_wZ = 1'b1; d_wC = 1'b1;
                end
                4'b0001: begin // EOR (reg)
                    rd_a = ir[2:0]; rd_b = ir[5:3];
                    d_alu_op = ALU_EOR;
                    d_rd = ir[2:0]; d_wr_en = 1'b1;
                    d_setflags = !in_it;
                    d_wN = 1'b1; d_wZ = 1'b1; d_wC = 1'b1;
                end
                4'b0010: begin // LSL (reg): Rd = Rn << Rm
                    rd_b      = ir[2:0];            // value = Rn
                    d_rm      = ir[5:3];            // amount = Rm
                    d_op1_sel = 2'd1;               // 0 | shifted
                    d_alu_op  = ALU_ORR;
                    d_stype   = 2'b00;
                    d_use_reg = 1'b1;
                    d_rd      = ir[2:0];
                    d_wr_en   = 1'b1;
                    d_setflags = !in_it;
                    d_wN = 1'b1; d_wZ = 1'b1; d_wC = 1'b1;
                end
                4'b0011: begin // LSR (reg)
                    rd_b      = ir[2:0];
                    d_rm      = ir[5:3];
                    d_op1_sel = 2'd1;
                    d_alu_op  = ALU_ORR;
                    d_stype   = 2'b01;
                    d_use_reg = 1'b1;
                    d_rd      = ir[2:0];
                    d_wr_en   = 1'b1;
                    d_setflags = !in_it;
                    d_wN = 1'b1; d_wZ = 1'b1; d_wC = 1'b1;
                end
                4'b0100: begin // ASR (reg)
                    rd_b      = ir[2:0];
                    d_rm      = ir[5:3];
                    d_op1_sel = 2'd1;
                    d_alu_op  = ALU_ORR;
                    d_stype   = 2'b10;
                    d_use_reg = 1'b1;
                    d_rd      = ir[2:0];
                    d_wr_en   = 1'b1;
                    d_setflags = !in_it;
                    d_wN = 1'b1; d_wZ = 1'b1; d_wC = 1'b1;
                end
                4'b0101: begin // ADC: Rd = Rn + Rm + C
                    rd_a = ir[2:0]; rd_b = ir[5:3];
                    d_alu_op = ALU_ADC;
                    d_rd = ir[2:0]; d_wr_en = 1'b1;
                    d_setflags = !in_it;
                    d_wN = 1'b1; d_wZ = 1'b1; d_wC = 1'b1; d_wV = 1'b1;
                end
                4'b0110: begin // SBC: Rd = Rn - Rm - !C
                    rd_a = ir[2:0]; rd_b = ir[5:3];
                    d_alu_op = ALU_SBC;
                    d_rd = ir[2:0]; d_wr_en = 1'b1;
                    d_setflags = !in_it;
                    d_wN = 1'b1; d_wZ = 1'b1; d_wC = 1'b1; d_wV = 1'b1;
                end
                4'b0111: begin // ROR (reg): Rd = ROR(Rn, Rm)
                    rd_b      = ir[2:0];
                    d_rm      = ir[5:3];
                    d_op1_sel = 2'd1;
                    d_alu_op  = ALU_ORR;
                    d_stype   = 2'b11;
                    d_use_reg = 1'b1;
                    d_rd      = ir[2:0];
                    d_wr_en   = 1'b1;
                    d_setflags = !in_it;
                    d_wN = 1'b1; d_wZ = 1'b1; d_wC = 1'b1;
                end
                4'b1000: begin // TST: flags = Rn & Rm (always sets)
                    rd_a = ir[2:0]; rd_b = ir[5:3];
                    d_alu_op = ALU_AND;
                    d_setflags = 1'b1;
                    d_wN = 1'b1; d_wZ = 1'b1; d_wC = 1'b1;
                end
                4'b1001: begin // RSB (imm #0): Rd = 0 - Rn  (Rn=[5:3], Rd=[2:0])
                    rd_a      = ir[5:3];
                    d_op2_imm = 1'b1;
                    d_imm     = 32'd0;
                    d_alu_op  = ALU_RSB;
                    d_rd      = {1'b0, ir[2:0]};
                    d_wr_en   = 1'b1;
                    d_setflags = !in_it;
                    d_wN = 1'b1; d_wZ = 1'b1; d_wC = 1'b1; d_wV = 1'b1;
                end
                4'b1010: begin // CMP (reg) T1: flags = Rn - Rm (always)
                    rd_a = ir[2:0]; rd_b = ir[5:3];
                    d_alu_op = ALU_SUB;
                    d_setflags = 1'b1;
                    d_wN = 1'b1; d_wZ = 1'b1; d_wC = 1'b1; d_wV = 1'b1;
                end
                4'b1011: begin // CMN: flags = Rn + Rm (always)
                    rd_a = ir[2:0]; rd_b = ir[5:3];
                    d_alu_op = ALU_ADD;
                    d_setflags = 1'b1;
                    d_wN = 1'b1; d_wZ = 1'b1; d_wC = 1'b1; d_wV = 1'b1;
                end
                4'b1100: begin // ORR (reg)
                    rd_a = ir[2:0]; rd_b = ir[5:3];
                    d_alu_op = ALU_ORR;
                    d_rd = ir[2:0]; d_wr_en = 1'b1;
                    d_setflags = !in_it;
                    d_wN = 1'b1; d_wZ = 1'b1; d_wC = 1'b1;
                end
                4'b1101: begin // MUL: Rdm = Rdm * Rn  (Rn=[5:3], Rdm=[2:0])
                    d_mul_a  = ir[5:3];
                    d_mul_b  = ir[2:0];
                    d_rd     = ir[2:0];
                    d_wr_en  = 1'b1;
                    d_res_cls = 3'd1;
                    d_setflags = !in_it;
                    d_wN = 1'b1; d_wZ = 1'b1;        // C/V unchanged
                end
                4'b1110: begin // BIC (reg): Rd = Rn & ~Rm
                    rd_a = ir[2:0]; rd_b = ir[5:3];
                    d_alu_op = ALU_BIC;
                    d_rd = ir[2:0]; d_wr_en = 1'b1;
                    d_setflags = !in_it;
                    d_wN = 1'b1; d_wZ = 1'b1; d_wC = 1'b1;
                end
                default: begin // 4'b1111: MVN: Rd = ~Rm (Rm=[5:3], Rd=[2:0])
                    d_op1_sel = 2'd2;               // ones
                    rd_b      = ir[5:3];
                    d_alu_op  = ALU_BIC;            // ones & ~Rm
                    d_rd      = {1'b0, ir[2:0]};
                    d_wr_en   = 1'b1;
                    d_setflags = !in_it;
                    d_wN = 1'b1; d_wZ = 1'b1;       // C/V unchanged
                end
                endcase
            end else begin
                // ---- Group 010001: ir[9:7] select, high-register forms ----
                case (ir[9:7])
                3'b000, 3'b001: begin
                    // ADD (reg) T2: d = {ir[7], ir[2:0]}, m = ir[6:3], no flags.
                    // Patterns with d==13 or m==13 are redirected by the spec
                    // to ADD (SP plus register) — identical additive result,
                    // so no special casing needed. UNPREDICTABLE -> UNDEF:
                    //   d==15 in a non-last IT slot; d==15 && m==15.
                    rd_a     = {ir[7], ir[2:0]};
                    rd_b     = ir[6:3];
                    d_alu_op = ALU_ADD;
                    d_rd     = {ir[7], ir[2:0]};
                    d_wr_en  = 1'b1;
                    if ({ir[7], ir[2:0]} == 4'd15) begin
                        d_pc_write = 1'b1;           // ALUWritePC (plain branch)
                        if ((in_it && !last_in_it) || ir[6:3] == 4'd15)
                            cls = CLS_UNDEF;
                    end
                end
                3'b010, 3'b011: begin
                    // CMP (reg) T2: n = {ir[7], ir[2:0]}, m = ir[6:3], flags.
                    // Spec: UNPREDICTABLE (-> UNDEF) when n<8 && m<8 (both
                    // operands low — that is CMP T1's job), n==15, or m==15.
                    if ((ir[7] == 1'b0 && ir[6] == 1'b0) ||
                        ({ir[7], ir[2:0]} == 4'd15) ||
                        (ir[6:3] == 4'd15)) begin
                        cls = CLS_UNDEF;
                    end else begin
                        rd_a     = {ir[7], ir[2:0]};
                        rd_b     = ir[6:3];
                        d_alu_op = ALU_SUB;
                        d_setflags = 1'b1;
                        d_wN = 1'b1; d_wZ = 1'b1; d_wC = 1'b1; d_wV = 1'b1;
                    end
                end
                3'b100, 3'b101: begin
                    // MOV (reg) T1: d = {ir[7], ir[2:0]}, m = ir[6:3], no flags
                    rd_b      = ir[6:3];
                    d_op1_sel = 2'd1;               // 0 + Rm
                    d_alu_op  = ALU_ADD;
                    d_rd      = {ir[7], ir[2:0]};
                    d_wr_en   = 1'b1;
                    if ({ir[7], ir[2:0]} == 4'd15) begin
                        d_pc_write = 1'b1;
                        if (in_it && !last_in_it) cls = CLS_UNDEF;
                    end
                end
                3'b110: begin
                    // BX: target = R[ir[6:3]]; BXWritePC in FSM.
                    // Rm==PC or a non-last IT slot is UNPREDICTABLE -> UNDEF.
                    rd_b        = ir[6:3];
                    d_br_kind   = 3'd4;
                    d_br_target = regs[ir[6:3]];
                    d_br_taken  = 1'b1;
                    if (ir[6:3] == 4'b1111 || (in_it && !last_in_it))
                        cls = CLS_UNDEF;
                end
                default: begin
                    // BLX (reg): LR = (epc+2)|1, then BXWritePC.
                    // Same UNPREDICTABLE constraints as BX.
                    rd_b        = ir[6:3];
                    d_br_kind   = 3'd5;
                    d_br_target = regs[ir[6:3]];
                    d_br_taken  = 1'b1;
                    if (ir[6:3] == 4'b1111 || (in_it && !last_in_it))
                        cls = CLS_UNDEF;
                end
                endcase
            end
        end
        // ====================================================================
        // 01001 — LDR (literal): Rt=[10:8], offset = imm8*4, base Align(PC,4)
        // ====================================================================
        5'b01001: begin
            cls         = CLS_LDR;
            d_ls_literal = 1'b1;
            d_ls_rt     = {1'b0, ir[10:8]};
            d_imm       = {ir[7:0], 2'b00};
        end
        // ====================================================================
        // 0101x — LDR/STR (register offset): op=[11:9], Rm=[8:6], Rn=[5:3],
        //        Rt=[2:0]; addr = Rn + Rm
        // ====================================================================
        5'b01010, 5'b01011: begin
            case ({ir[11], ir[10], ir[9]})
            3'b000: begin // STR (word)
                cls = CLS_STR;
                rd_a = ir[5:3]; rd_b = ir[8:6]; rd_c = ir[2:0];
                d_ls_regoff = 1'b1;
            end
            3'b001: begin // STRH
                cls = CLS_STR;
                rd_a = ir[5:3]; rd_b = ir[8:6]; rd_c = ir[2:0];
                d_ls_regoff = 1'b1;
                d_ls_size = 2'b01;
            end
            3'b010: begin // STRB
                cls = CLS_STR;
                rd_a = ir[5:3]; rd_b = ir[8:6]; rd_c = ir[2:0];
                d_ls_regoff = 1'b1;
                d_ls_size = 2'b10;
            end
            3'b011: begin // LDRSB
                cls = CLS_LDR;
                rd_a = ir[5:3]; rd_b = ir[8:6];
                d_ls_regoff = 1'b1;
                d_ls_size = 2'b10;
                d_ls_sign = 1'b1;
                d_ls_rt = {1'b0, ir[2:0]};
            end
            3'b100: begin // LDR (word)
                cls = CLS_LDR;
                rd_a = ir[5:3]; rd_b = ir[8:6];
                d_ls_regoff = 1'b1;
                d_ls_rt = {1'b0, ir[2:0]};
            end
            3'b101: begin // LDRH
                cls = CLS_LDR;
                rd_a = ir[5:3]; rd_b = ir[8:6];
                d_ls_regoff = 1'b1;
                d_ls_size = 2'b01;
                d_ls_rt = {1'b0, ir[2:0]};
            end
            3'b110: begin // LDRB
                cls = CLS_LDR;
                rd_a = ir[5:3]; rd_b = ir[8:6];
                d_ls_regoff = 1'b1;
                d_ls_size = 2'b10;
                d_ls_rt = {1'b0, ir[2:0]};
            end
            default: begin // LDRSH
                cls = CLS_LDR;
                rd_a = ir[5:3]; rd_b = ir[8:6];
                d_ls_regoff = 1'b1;
                d_ls_size = 2'b01;
                d_ls_sign = 1'b1;
                d_ls_rt = {1'b0, ir[2:0]};
            end
            endcase
        end
        // ====================================================================
        // Immediate-offset LDR/STR (Tables A5-5..A5-8)
        // ====================================================================
        5'b01100: begin // STR (imm) word: imm5*4
            cls = CLS_STR;
            rd_a = ir[5:3]; rd_c = ir[2:0];
            d_imm = {ir[10:6], 2'b00};
        end
        5'b01101: begin // LDR (imm) word
            cls = CLS_LDR;
            rd_a = ir[5:3];
            d_imm = {ir[10:6], 2'b00};
            d_ls_rt = {1'b0, ir[2:0]};
        end
        5'b01110: begin // STRB (imm)
            cls = CLS_STR;
            rd_a = ir[5:3]; rd_c = ir[2:0];
            d_imm = {27'd0, ir[10:6]};
            d_ls_size = 2'b10;
        end
        5'b01111: begin // LDRB (imm)
            cls = CLS_LDR;
            rd_a = ir[5:3];
            d_imm = {27'd0, ir[10:6]};
            d_ls_size = 2'b10;
            d_ls_rt = {1'b0, ir[2:0]};
        end
        5'b10000: begin // STRH (imm): imm5*2
            cls = CLS_STR;
            rd_a = ir[5:3]; rd_c = ir[2:0];
            d_imm = {ir[10:6], 1'b0};
            d_ls_size = 2'b01;
        end
        5'b10001: begin // LDRH (imm)
            cls = CLS_LDR;
            rd_a = ir[5:3];
            d_imm = {ir[10:6], 1'b0};
            d_ls_size = 2'b01;
            d_ls_rt = {1'b0, ir[2:0]};
        end
        5'b10010: begin // STR (imm) SP: imm8*4
            cls = CLS_STR;
            rd_c = {1'b0, ir[10:8]};
            d_ls_sp = 1'b1;
            d_imm = {ir[7:0], 2'b00};
        end
        5'b10011: begin // LDR (imm) SP: imm8*4
            cls = CLS_LDR;
            d_ls_sp = 1'b1;
            d_imm = {ir[7:0], 2'b00};
            d_ls_rt = {1'b0, ir[10:8]};
        end
        // ====================================================================
        // 10100 — ADR (T1): Rd = Align(epc+4,4) + ZeroExtend(imm8:'00')
        //         Fields: Rd=[10:8], imm8=[7:0] (LDR-literal field order).
        //         Rd is 3 bits (r0-r7) — PC/SP can never be destinations in
        //         T1. No flags; no IT restrictions. gas always lowers adr
        //         to 32-bit ADD.W, so software tests hand-assemble this.
        // ====================================================================
        5'b10100: begin
            d_op1_sel  = 2'd3;                  // Align(PC,4)
            d_op2_imm  = 1'b1;
            d_imm      = {ir[7:0], 2'b00};
            d_alu_op   = ALU_ADD;
            d_rd       = {1'b0, ir[10:8]};
            d_wr_en    = 1'b1;
        end
        // ====================================================================
        // 10101 — ADD (SP plus imm8): Rd = SP + imm8*4, no flags
        // ====================================================================
        5'b10101: begin
            rd_a      = 4'd13;                  // SP
            d_op2_imm = 1'b1;
            d_imm     = {ir[7:0], 2'b00};
            d_alu_op  = ALU_ADD;
            d_rd      = {1'b0, ir[10:8]};
            d_wr_en   = 1'b1;
        end
        // ====================================================================
        // 10110 — 0xB0..0xB7: ADD/SUB SP imm7, CBZ, sign/zero extend, PUSH
        // ====================================================================
        5'b10110: begin
            case (ir[10:8])
            3'b000: begin // ADD/SUB (SP plus imm7): SP +/- imm7*4, no flags
                rd_a      = 4'd13;
                d_op2_imm = 1'b1;
                d_imm     = {23'd0, ir[6:0], 2'b00};
                d_alu_op  = ir[7] ? ALU_SUB : ALU_ADD;
                d_rd      = 4'd13;
                d_wr_en   = 1'b1;
            end
            3'b001, 3'b011: begin // CBZ (0xB1/0xB3, i = ir[9]): iff Rn == 0
                if (in_it) begin
                    cls = CLS_UNDEF;
                end else begin
                    d_br_kind   = 3'd2;
                    d_br_target = pc_op + {25'd0, ir[9], ir[7:3], 1'b0};
                    d_br_taken  = (regs[ir[2:0]] == 32'd0);
                end
            end
            3'b010: begin // SXTB / SXTH / UXTB / UXTH (no flags)
                rd_b = ir[5:3];
                d_rd = {1'b0, ir[2:0]};
                d_wr_en = 1'b1;
                d_res_cls = 3'd2;
                case (ir[7:6])
                    2'b00:   d_ext_op = 3'd1;    // SXTH
                    2'b01:   d_ext_op = 3'd0;    // SXTB
                    2'b10:   d_ext_op = 3'd3;    // UXTH
                    default: d_ext_op = 3'd2;    // UXTB
                endcase
            end
            3'b100, 3'b101: begin // PUSH (M = LR select = ir[8])
                if (ir[8] == 1'b0 && ir[7:0] == 8'd0) begin
                    cls = CLS_UNDEF;             // empty list
                end else begin
                    d_bt_mode  = 2'd0;
                    d_bt_store = 1'b1;
                    d_bt_base  = 4'd13;
                    d_bt_wb    = 1'b1;
                    d_bt_list  = {1'b0, ir[8], 6'd0, ir[7:0]};
                    cls = CLS_BT;
                end
            end
            default: cls = CLS_UNDEF;            // 110 / 111 (0xB6/0xB7):
                // 0xB660-0xB67F is CPS — a phase-8 system instruction
                // (needs the PRIMASK/BASEPRI model), UNDEF until then;
                // every other 0xB6/0xB7 encoding is unallocated (Table A5-6).
            endcase
        end
        // ====================================================================
        // 10111 — 0xB8..0xBF: CBNZ, REV family, POP, BKPT, IT/hints
        // ====================================================================
        5'b10111: begin
            case (ir[10:8])
            3'b000: cls = CLS_UNDEF;             // 0xB8: reserved
            3'b001, 3'b011: begin // CBNZ (0xB9/0xBB, i = ir[9]): iff Rn != 0
                if (in_it) begin
                    cls = CLS_UNDEF;
                end else begin
                    d_br_kind   = 3'd3;
                    d_br_target = pc_op + {25'd0, ir[9], ir[7:3], 1'b0};
                    d_br_taken  = (regs[ir[2:0]] != 32'd0);
                end
            end
            3'b010: begin // REV / REV16 / REVSH (no flags)
                rd_b = ir[5:3];
                d_rd = {1'b0, ir[2:0]};
                d_wr_en = 1'b1;
                d_res_cls = 3'd2;
                case (ir[7:6])
                    2'b00:   d_ext_op = 3'd4;    // REV
                    2'b01:   d_ext_op = 3'd5;    // REV16
                    2'b10:   cls = CLS_UNDEF;    // reserved
                    default: d_ext_op = 3'd6;    // REVSH
                endcase
            end
            3'b100, 3'b101: begin // POP (P = PC select = ir[8])
                if (ir[8] == 1'b0 && ir[7:0] == 8'd0) begin
                    cls = CLS_UNDEF;             // empty list
                end else begin
                    d_bt_mode  = 2'd1;
                    d_bt_store = 1'b0;
                    d_bt_base  = 4'd13;
                    d_bt_wb    = 1'b0;           // SP updated at init
                    d_bt_list  = {ir[8], 7'd0, ir[7:0]};
                    cls = CLS_BT;
                end
            end
            3'b110: begin // BKPT
                cls = CLS_HALT;
                d_halt_cause = HALT_BKPT;
            end
            default: begin // 3'b111 — IT and hints (0xBFxx)
                if (ir[3:0] == 4'd0) begin
                    // Hint space (Table A5-7: opB==0000). Allocated hints
                    // (NOP/YIELD/WFE/WFI/SEV) provide IMPLEMENTATION
                    // DEFINED behavior or act as a NOP; unallocated hint
                    // encodings must execute as NOPs (§A5.2). Phase 3 has
                    // no event model, power management, or observable
                    // barrier ordering (single master, single-cycle
                    // slaves), so every hint executes as a NOP.
                    d_nop = 1'b1;
                end else begin
                    // IT: ITSTATE <= ir[7:0] (= firstcond:mask).
                    // Table A7-3: mask 1000/x100/xx10/xxx1 encodes 1/2/3/4
                    // slots with the polarity bits above the marker — every
                    // nonzero mask is encodable, so no mask validity check
                    // is needed. firstcond != 1111; AL requires
                    // BitCount(mask) == 1 (no inverted slots). IT inside an
                    // IT block is UNPREDICTABLE -> UNDEF.
                    if (in_it || ir[7:4] == 4'b1111 ||
                        (ir[7:4] == 4'b1110 &&
                         popcount5({12'd0, ir[3:0]}) != 5'd1))
                        cls = CLS_UNDEF;
                    else
                        d_it_en = 1'b1;
                end
            end
            endcase
        end
        // ====================================================================
        // 11000 / 11001 — STM / LDM (T1): base and list are R0-R7 only
        // ====================================================================
        5'b11000, 5'b11001: begin
            if (ir[7:0] == 8'd0) begin
                cls = CLS_UNDEF;                 // empty list
            end else begin
                d_bt_mode  = ir[11] ? 2'd3 : 2'd2;   // 2 STM, 3 LDM
                d_bt_store = ~ir[11];                // STM stores, LDM loads
                d_bt_base  = {1'b0, ir[10:8]};
                d_bt_list  = {8'd0, ir[7:0]};
                // writeback iff base not in list (ir[8..15]==0 -> R8-R15 wb)
                d_bt_wb    = !ir[ir[10:8]];
                cls = CLS_BT;
            end
        end
        // ====================================================================
        // 1101x — B<cond> / SVC / UDF
        // ====================================================================
        5'b11010, 5'b11011: begin
            if (ir[11:8] == 4'b1111) begin       // SVC
                cls = CLS_HALT;
                d_halt_cause = HALT_SVC;
            end else if (ir[11:8] == 4'b1110) begin // UDF (permanently undefined)
                cls = CLS_HALT;
                d_halt_cause = HALT_UDF;
            end else begin                       // B<cond> T1
                // T1 is conditional in its own right and is UNPREDICTABLE
                // inside an IT block -> UNDEF here.
                if (in_it) begin
                    cls = CLS_UNDEF;
                end else begin
                    d_br_kind   = 3'd1;
                    d_br_target = pc_op + {{23{ir[7]}}, ir[7:0], 1'b0};
                    d_br_taken  = 1'b1;   // gating via cond_cur = ir[11:8]
                end
            end
        end
        // ====================================================================
        // 11100 — B (unconditional) T2
        // ====================================================================
        5'b11100: begin
            // "All other instructions": inside an IT block this is gated by
            // ITSTATE (CurrentCond), and is only permitted as the last
            // instruction of the block.
            if (in_it && !last_in_it) begin
                cls = CLS_UNDEF;
            end else begin
                d_br_kind   = 3'd1;
                d_br_target = pc_op + {{20{ir[10]}}, ir[10:0], 1'b0};
                d_br_taken  = 1'b1;
            end
        end
        // ====================================================================
        // 11101..11111 — 32-bit (.W) encodings (DDI0403E.e §A5.3)
        //
        // Phase 5 decodes so far:
        //   * data processing (shifted register) — ir[15:11]==11101 with
        //     ir[10]==0: the ten Table A5-22 ops (AND BIC ORR ORN EOR ADD
        //     ADC SBC SUB RSB) plus the TST/TEQ/CMP/CMN and MOV/MVN aliases
        //     and the ADD/SUB SP forms
        //   * B/BL .W (T4) and B<c>.W (T3) — "Branches and miscellaneous
        //     control" group (ir[15:11]==11110, branch sub-class flagged by
        //     ir2[15]; T4 vs T3 picked by ir2[12])
        //   * MOVW (MOV immediate T3) / MOVT — ir[15:11]==11110 with
        //     ir[9:4]==100100 (MOVW) / 101100 (MOVT); hw2 = 0 imm3 Rd imm8
        //   * data processing (modified immediate) — ir[15:11]==11110 with
        //     ir[9:5] in the ten allocated Table A5-10 ops (AND BIC ORR ORN
        //     EOR ADD ADC SBC SUB RSB) plus the MOV/MVN/TST/TEQ/CMN/CMP
        //     aliases and the ADD/SUB SP forms
        //   * data processing (plain binary immediate) — ir[15:11]==11110 with
        //     ir[9]==1 and ir[8:4]==00000 (Add Wide) / 01010 (Subtract Wide);
        //     Rn==1111 redirects to ADR (Align(PC,4) base)
        //   * data processing (bit-field, step 12) — ir[15:11]==11110 with
        //     ir[10]==0, ir[9]==1 and ir[8:4]==10100 (SBFX) / 10110 (BFI,
        //     Rn==1111 redirects to BFC) / 11100 (UBFX); hw2 = 0 lsb[4:2]
        //     Rd lsb[1:0] 0 F[4:0].  See the bf_* wire block.
        //   * LDR (literal) .W — ir[15:11]==11111, ir[10:8]==000, ir[7]=U,
        //     ir[6:4]==101, ir[3:0]==1111; hw2 = Rt imm12
        //   * LDR/STR (immediate) .W — ir[15:11]==11111, ir[10:8]==000,
        //     ir[7:4]==1101 (LDR) / 1100 (STR), ir[3:0]==Rn; hw2 = Rt imm12,
        //     address = Rn + ZeroExtend(imm12) (Rn==13 is the SP-relative
        //     form; LDR Rn==1111 is the literal form above, STR Rn==1111 is
        //     UNDEFINED)
        //   * byte/halfword immediate .W (step 7) — LDRB/LDRH/STRB/STRH .W
        //     (ir[10:8]==000, ir[7:4]==1001/1011/1000/1010) and LDRSB/LDRSH
        //     .W (ir[10:8]==001, ir[7:4]==1001/1011); hw2 = Rt imm12,
        //     address = Rn + ZeroExtend(imm12).  The Rn==1111 corners are
        //     the PC-relative literal forms (base Align(PC,4), U = ir[7]
        //     selects add/sub); stores with Rn==1111 are UNDEFINED.  Rt==15
        //     on a load is PLD/PLI (executes as NOP), Rt==13 on a load and
        //     Rt in {13,15} on a store are UNPREDICTABLE -> UNDEF.
        //   * load/store indexing forms (step 8) — the ir[7]==0 spaces of
        //     the same group: the 32-bit (register) forms (hw2 = Rt 6'b0
        //     imm2 Rm; offset = Rm LSL #imm2, imm2 = 0-3) and the T3
        //     immediate forms (hw2 = Rt 1 P U W imm8: offset_addr = Rn +/-
        //     ZeroExtend(imm8), address = P ? offset_addr : Rn, and Rn <=
        //     offset_addr when W).  Markers {P,U,W} = 001/011 post-indexed,
        //     100 unindexed subtract, 101/111 pre-indexed; 000/010 are
        //     UNDEFINED (P==0 && W==0); 110 is the step-15 T-variant
        //     (unprivileged) space — LDRBT/LDRHT/LDRT/LDRSBT/LDRSHT/
        //     STRT/STRBT/STRHT — which behaves as an unindexed add of
        //     imm8 with no writeback.  See docs/ENCODINGS.md.
        //   * exclusive memory family (step 16) — ir[15:11]==11101 with
        //     ir[10]==0, ir[9:8]==00 and ir[6:4] in {100, 101}: the six
        //     LDREX/LDREXB/LDREXH/STREX/STREXB/STREXH encodings, backed by a
        //     one-tag word-granular local exclusive monitor (A3.4.1), plus
        //     the CLREX misc-control hint that clears it.  IT slots gate
        //     every allocated class uniformly at S_DEC (step 16).  See
        //     docs/ENCODINGS.md.
        //   * multiply/divide family (step 9) — ir[15:11]==11111 with
        //     ir[10:8]==011 and op=ir[7:4] in {0000 (MLA/MLS/MUL slot,
        //     Ra==1111 redirects to MUL T2), 1000 SMULL, 1001 SDIV,
        //     1010 UMULL, 1011 UDIV}.  See the arm itself and
        //     docs/ENCODINGS.md.
        //   * LDM/STM .W (step 10) — ir[15:11]==11101 with ir[10]==0,
        //     ir[6]==0 and ir[9:7] in {001, 010}: the 32-bit block
        //     transfers (LDM/LDMIA, STM/STMIA, LDMDB, STMDB).  See the
        //     arm itself and docs/ENCODINGS.md.
        // Every other 32-bit encoding stays UNDEFINED until a later phase
        // (MSR/MRS system instructions — phase 8 — and the reserved or
        // unallocated rows; hints, misc control and UDF are decoded).
        // ====================================================================
        default: begin
            if (ir[15:11] == 5'b11101 && ir[10] == 1'b0 && ir[6] == 1'b0 &&
                (ir[9:7] == 3'b001 || ir[9:7] == 3'b010)) begin
                // ---- step 10: 32-bit LDM/STM family (T2) ----
                // hw1 = 11101 000 1 0 W L Rn (LDM/STM, IA) or
                //       11101 001 0 0 W L Rn (LDMDB/STMDB): W = ir[5],
                //       L = ir[4] (1 LDM, 0 STM), Rn = ir[3:0]; ir[8]
                //       picks IA (ir[9:7]==001) from DB (==010).
                // hw2 = P M (0) list[12:0]: P = ir2[15] is the PC slot
                //       (LDM only), M = ir2[14] is the LR slot, ir2[13]
                //       is a fixed 0.  IA transfers ascend from Rn and
                //       write back Rn + 4*count when W; DB transfers
                //       ascend from Rn - 4*count and write back
                //       Rn - 4*count when W.  The family never writes
                //       flags.  UNDEF corners (spec preambles): Rn==15;
                //       BitCount(registers) < 2; PC && LR in the list
                //       (LDM); W && base in the list; ir2[13] != 0; PC
                //       in the list for STM; PC in the list inside a
                //       non-last IT block.
                if (ir[3:0] == 4'd15 || ir2[13] || (!ir[4] && ir2[15]))
                    cls = CLS_UNDEF;
                else begin
                    d_bt_mode  = ir[4] ? 2'd3 : 2'd2;   // 3 LDM, 2 STM
                    d_bt_store = ~ir[4];
                    d_bt_base  = ir[3:0];
                    d_bt_db    = ir[8];                 // 001 IA, 010 DB
                    d_bt_wb    = ir[5];                 // W
                    d_bt_list  = {ir2[15] & ir[4],      // P slot -> PC (LDM)
                                  ir2[14],              // M slot -> LR
                                  1'b0,                 // bit 13 fixed 0
                                  ir2[12:0]};
                    if (popcount5(d_bt_list) < 5'd2 ||
                        (ir[4] && ir2[15] && ir2[14]) ||
                        (ir[5] && d_bt_list[ir[3:0]]) ||
                        (ir[4] && ir2[15] && in_it && !last_in_it))
                        cls = CLS_UNDEF;
                    else
                        cls = CLS_BT;
                end
            end else if (ir[15:11] == 5'b11101 && ir[10] == 1'b0 &&
                          ir[9:8] == 2'b00 &&
                          (ir[6:4] == 3'b100 || ir[6:4] == 3'b101)) begin
                // ---- step 16: exclusive memory family ----
                // A7.7.52 LDREX / A7.7.53 LDREXB / A7.7.54 LDREXH and
                // A7.7.167 STREX / A7.7.168 STREXB / A7.7.169 STREXH
                // (CLREX lives in the misc control space below).  hw1 =
                // 11101 000 {ir[7:4]} Rn with ir[7:4] in {0100 STREX, 0101
                // LDREX, 1100 STRExB/H, 1101 LDRExB/H}; the B/H forms carry
                // hw2 = Rt 1111 {0100 byte, 0101 halfword} {Rd for stores /
                // 1111 for loads} and take no offset; the word forms use
                // hw2[7:0] = imm8 (offset = imm8*4, 0-1020) with hw2[11:8]
                // = Rd (STREX) / 1111 (LDREX).  Every UNPREDICTABLE corner
                // the pages pin down becomes UNDEF: t IN {13,15} and n==15
                // for the loads, plus d IN {13,15}, d==n and d==t for the
                // stores; SP as Rn is permitted everywhere.
                cls       = CLS_UNDEF;
                rd_a      = ir[3:0];              // Rn (base, SP permitted)
                d_ls_excl = 1'b1;
                if (ir[7] == 1'b0) begin
                    // word forms: ir[7:4] = 0100 STREX / 0101 LDREX
                    d_imm     = {ir2[7:0], 2'b00};  // ZeroExtend(imm8:'00')
                    d_ls_size = 2'b00;
                    if (ir[4] == 1'b0) begin
                        // STREX: hw2 = Rt Rd imm8; Rd = rd_b is the status
                        // destination, Rt = rd_c the store source.
                        rd_b  = ir2[11:8];
                        rd_c  = ir2[15:12];
                        if (ir2[11:8] == 4'd13 || ir2[11:8] == 4'd15 ||
                            ir2[15:12] == 4'd13 || ir2[15:12] == 4'd15 ||
                            ir[3:0] == 4'd15 ||
                            ir2[11:8] == ir[3:0] ||
                            ir2[11:8] == ir2[15:12])
                            cls = CLS_UNDEF;      // d/t corners, n==15, d==n,
                                                  // d==t -> UNPREDICTABLE
                        else
                            cls = CLS_STR;
                    end else begin
                        // LDREX: hw2 = Rt 1111 imm8
                        d_ls_rt = ir2[15:12];
                        if (ir2[11:8] != 4'b1111)
                            cls = CLS_UNDEF;      // reserved hw2 nibble
                        else if (ir2[15:12] == 4'd13 || ir2[15:12] == 4'd15 ||
                                 ir[3:0] == 4'd15)
                            cls = CLS_UNDEF;      // t IN {13,15} || n == 15
                        else
                            cls = CLS_LDR;
                    end
                end else begin
                    // byte/halfword forms: ir[7:4] = 1100 STRExB/H /
                    // 1101 LDRExB/H; hw2 = Rt 1111 {size} {Rd/1111}
                    d_imm     = 32'd0;            // address = R[n]
                    d_ls_size = (ir2[7:4] == 4'b0100) ? 2'b10 : 2'b01;
                    if (ir2[11:8] != 4'b1111)
                        cls = CLS_UNDEF;          // reserved hw2 nibble
                    else if (ir2[7:4] != 4'b0100 && ir2[7:4] != 4'b0101)
                        cls = CLS_UNDEF;          // reserved size field
                    else if (ir[4] == 1'b0) begin
                        // STREXB/STREXH: hw2[3:0] = Rd
                        rd_b  = ir2[3:0];
                        rd_c  = ir2[15:12];
                        if (ir2[3:0] == 4'd13 || ir2[3:0] == 4'd15 ||
                            ir2[15:12] == 4'd13 || ir2[15:12] == 4'd15 ||
                            ir[3:0] == 4'd15 ||
                            ir2[3:0] == ir[3:0] ||
                            ir2[3:0] == ir2[15:12])
                            cls = CLS_UNDEF;      // d/t corners, n==15, d==n,
                                                  // d==t -> UNPREDICTABLE
                        else
                            cls = CLS_STR;
                    end else begin
                        // LDREXB/LDREXH: hw2[3:0] = 1111
                        d_ls_rt = ir2[15:12];
                        if (ir2[3:0] != 4'b1111)
                            cls = CLS_UNDEF;      // reserved hw2 nibble
                        else if (ir2[15:12] == 4'd13 || ir2[15:12] == 4'd15 ||
                                 ir[3:0] == 4'd15)
                            cls = CLS_UNDEF;      // t IN {13,15} || n == 15
                        else
                            cls = CLS_LDR;
                    end
                end
            end else if (ir[15:11] == 5'b11101 && ir[10] == 1'b0) begin
                // ---- data processing (shifted register), Table A5-22 ----
                // operand1 = Rn, operand2 = Shift(Rm, type, imm3:imm2) through
                // the ALU shifter.  Alias redirects and the UNPREDICTABLE
                // register corners follow Table A5-22 and the per-instruction
                // preambles (every rule cross-checked against
                // arm-none-eabi-as; see docs/ENCODINGS.md).  The 32-bit forms
                // honour S unconditionally (no InITBlock() rule in their
                // preambles), same convention as the modified immediate arm.
                cls     = CLS_ALU;
                rd_a    = sr_Rn;                    // operand1 = Rn
                rd_b    = sr_Rm;                    // operand2 = Rm (shifted)
                d_rd    = sr_Rd;                    // aliases: d_wr_en gates
                d_stype = sr_type;
                d_simm  = sr_imm5;
                case (sr_op)
                5'b10000: begin // AND;  TST when Rd==15 && S
                    d_alu_op = ALU_AND;
                    if (sr_Rd == 4'd15 && sr_S) begin   // TST: flags only
                        d_setflags = 1'b1;
                        d_wN = 1'b1; d_wZ = 1'b1; d_wC = 1'b1;  // V unchanged
                        if (sr_Rn == 4'd13 || sr_Rn == 4'd15 ||
                            sr_Rm == 4'd13 || sr_Rm == 4'd15)
                            cls = CLS_UNDEF;
                    end else begin
                        d_wr_en    = 1'b1;
                        d_setflags = sr_S;
                        d_wN = sr_S; d_wZ = sr_S; d_wC = sr_S;  // V unchanged
                        if (sr_Rd == 4'd13 || (sr_Rd == 4'd15 && !sr_S) ||
                            sr_Rn == 4'd13 || sr_Rn == 4'd15 ||
                            sr_Rm == 4'd13 || sr_Rm == 4'd15)
                            cls = CLS_UNDEF;
                    end
                end
                5'b10001: begin // BIC (no redirects: d/n/m in {13,15} -> UNDEF)
                    d_alu_op   = ALU_BIC;
                    d_wr_en    = 1'b1;
                    d_setflags = sr_S;
                    d_wN = sr_S; d_wZ = sr_S; d_wC = sr_S;  // V unchanged
                    if (sr_Rd == 4'd13 || sr_Rd == 4'd15 ||
                        sr_Rn == 4'd13 || sr_Rn == 4'd15 ||
                        sr_Rm == 4'd13 || sr_Rm == 4'd15)
                        cls = CLS_UNDEF;
                end
                5'b10010: begin // ORR;  MOV when Rn==15
                    if (sr_Rn == 4'd15) begin               // MOV shell
                        d_op1_sel  = 2'd1;                  // 0 | shifted
                        d_alu_op   = ALU_ORR;
                        d_wr_en    = 1'b1;
                        d_setflags = sr_S;
                        d_wN = sr_S; d_wZ = sr_S; d_wC = sr_S;  // V unchanged
                        if (sr_S) begin
                            // S==1: d or m in {13,15} is UNPREDICTABLE
                            if (sr_Rd == 4'd13 || sr_Rd == 4'd15 ||
                                sr_Rm == 4'd13 || sr_Rm == 4'd15)
                                cls = CLS_UNDEF;
                        end else begin
                            // S==0: d==15, m==15 or d==m==13 UNPREDICTABLE;
                            // d==13 with m!=13 (and vice versa) are legal.
                            if (sr_Rd == 4'd15 || sr_Rm == 4'd15 ||
                                (sr_Rd == 4'd13 && sr_Rm == 4'd13))
                                cls = CLS_UNDEF;
                        end
                    end else begin
                        d_alu_op   = ALU_ORR;
                        d_wr_en    = 1'b1;
                        d_setflags = sr_S;
                        d_wN = sr_S; d_wZ = sr_S; d_wC = sr_S;  // V unchanged
                        if (sr_Rd == 4'd13 || sr_Rd == 4'd15 ||
                            sr_Rn == 4'd13 ||
                            sr_Rm == 4'd13 || sr_Rm == 4'd15)
                            cls = CLS_UNDEF;
                    end
                end
                5'b10011: begin // ORN;  MVN when Rn==15
                    if (sr_Rn == 4'd15) begin               // MVN shell
                        d_op1_sel  = 2'd1;                  // 0 | ~shifted
                        d_alu_op   = ALU_ORN;
                        d_wr_en    = 1'b1;
                        d_setflags = sr_S;
                        d_wN = sr_S; d_wZ = sr_S; d_wC = sr_S;  // V unchanged
                        if (sr_Rd == 4'd13 || sr_Rd == 4'd15 ||
                            sr_Rm == 4'd13 || sr_Rm == 4'd15)
                            cls = CLS_UNDEF;
                    end else begin
                        d_alu_op   = ALU_ORN;
                        d_wr_en    = 1'b1;
                        d_setflags = sr_S;
                        d_wN = sr_S; d_wZ = sr_S; d_wC = sr_S;  // V unchanged
                        if (sr_Rd == 4'd13 || sr_Rd == 4'd15 ||
                            sr_Rn == 4'd13 ||
                            sr_Rm == 4'd13 || sr_Rm == 4'd15)
                            cls = CLS_UNDEF;
                    end
                end
                5'b10100: begin // EOR;  TEQ when Rd==15 && S
                    d_alu_op = ALU_EOR;
                    if (sr_Rd == 4'd15 && sr_S) begin   // TEQ: flags only
                        d_setflags = 1'b1;
                        d_wN = 1'b1; d_wZ = 1'b1; d_wC = 1'b1;  // V unchanged
                        if (sr_Rn == 4'd13 || sr_Rn == 4'd15 ||
                            sr_Rm == 4'd13 || sr_Rm == 4'd15)
                            cls = CLS_UNDEF;
                    end else begin
                        d_wr_en    = 1'b1;
                        d_setflags = sr_S;
                        d_wN = sr_S; d_wZ = sr_S; d_wC = sr_S;  // V unchanged
                        if (sr_Rd == 4'd13 || (sr_Rd == 4'd15 && !sr_S) ||
                            sr_Rn == 4'd13 || sr_Rn == 4'd15 ||
                            sr_Rm == 4'd13 || sr_Rm == 4'd15)
                            cls = CLS_UNDEF;
                    end
                end
                5'b11000: begin // ADD;  CMN when Rd==15 && S;  SP form Rn==13
                    d_alu_op = ALU_ADD;
                    if (sr_Rd == 4'd15 && sr_S) begin   // CMN: flags only
                        d_setflags = 1'b1;
                        d_wN = 1'b1; d_wZ = 1'b1; d_wC = 1'b1; d_wV = 1'b1;
                        if (sr_Rn == 4'd15 ||
                            sr_Rm == 4'd13 || sr_Rm == 4'd15)
                            cls = CLS_UNDEF;
                    end else if (sr_Rn == 4'd13) begin  // ADD (SP plus register)
                        d_wr_en    = 1'b1;
                        d_setflags = sr_S;
                        d_wN = sr_S; d_wZ = sr_S; d_wC = sr_S; d_wV = sr_S;
                        if (sr_sp_bad || (sr_Rd == 4'd15 && !sr_S) ||
                            sr_Rm == 4'd13 || sr_Rm == 4'd15)
                            cls = CLS_UNDEF;
                    end else begin                      // ADD (register)
                        d_wr_en    = 1'b1;
                        d_setflags = sr_S;
                        d_wN = sr_S; d_wZ = sr_S; d_wC = sr_S; d_wV = sr_S;
                        if (sr_Rd == 4'd13 || (sr_Rd == 4'd15 && !sr_S) ||
                            sr_Rn == 4'd15 ||
                            sr_Rm == 4'd13 || sr_Rm == 4'd15)
                            cls = CLS_UNDEF;
                    end
                end
                5'b11010: begin // ADC (no redirects: d/n/m in {13,15} -> UNDEF)
                    d_alu_op   = ALU_ADC;
                    d_wr_en    = 1'b1;
                    d_setflags = sr_S;
                    d_wN = sr_S; d_wZ = sr_S; d_wC = sr_S; d_wV = sr_S;
                    if (sr_Rd == 4'd13 || sr_Rd == 4'd15 ||
                        sr_Rn == 4'd13 || sr_Rn == 4'd15 ||
                        sr_Rm == 4'd13 || sr_Rm == 4'd15)
                        cls = CLS_UNDEF;
                end
                5'b11011: begin // SBC (no redirects: d/n/m in {13,15} -> UNDEF)
                    d_alu_op   = ALU_SBC;
                    d_wr_en    = 1'b1;
                    d_setflags = sr_S;
                    d_wN = sr_S; d_wZ = sr_S; d_wC = sr_S; d_wV = sr_S;
                    if (sr_Rd == 4'd13 || sr_Rd == 4'd15 ||
                        sr_Rn == 4'd13 || sr_Rn == 4'd15 ||
                        sr_Rm == 4'd13 || sr_Rm == 4'd15)
                        cls = CLS_UNDEF;
                end
                5'b11101: begin // SUB;  CMP when Rd==15 && S;  SP form Rn==13
                    d_alu_op = ALU_SUB;
                    if (sr_Rd == 4'd15 && sr_S) begin   // CMP: flags only
                        d_setflags = 1'b1;
                        d_wN = 1'b1; d_wZ = 1'b1; d_wC = 1'b1; d_wV = 1'b1;
                        if (sr_Rn == 4'd15 ||
                            sr_Rm == 4'd13 || sr_Rm == 4'd15)
                            cls = CLS_UNDEF;
                    end else if (sr_Rn == 4'd13) begin  // SUB (SP minus register)
                        d_wr_en    = 1'b1;
                        d_setflags = sr_S;
                        d_wN = sr_S; d_wZ = sr_S; d_wC = sr_S; d_wV = sr_S;
                        if (sr_sp_bad || (sr_Rd == 4'd15 && !sr_S) ||
                            sr_Rm == 4'd13 || sr_Rm == 4'd15)
                            cls = CLS_UNDEF;
                    end else begin                      // SUB (register)
                        d_wr_en    = 1'b1;
                        d_setflags = sr_S;
                        d_wN = sr_S; d_wZ = sr_S; d_wC = sr_S; d_wV = sr_S;
                        if (sr_Rd == 4'd13 || (sr_Rd == 4'd15 && !sr_S) ||
                            sr_Rn == 4'd15 ||
                            sr_Rm == 4'd13 || sr_Rm == 4'd15)
                            cls = CLS_UNDEF;
                    end
                end
                5'b11110: begin // RSB (no redirects: d/n/m in {13,15} -> UNDEF)
                    d_alu_op   = ALU_RSB;
                    d_wr_en    = 1'b1;
                    d_setflags = sr_S;
                    d_wN = sr_S; d_wZ = sr_S; d_wC = sr_S; d_wV = sr_S;
                    if (sr_Rd == 4'd13 || sr_Rd == 4'd15 ||
                        sr_Rn == 4'd13 || sr_Rn == 4'd15 ||
                        sr_Rm == 4'd13 || sr_Rm == 4'd15)
                        cls = CLS_UNDEF;
                end
                default: cls = CLS_UNDEF;  // unallocated ops (incl. v7E-M PKHBT)
                endcase
            end else if (ir[15:11] == 5'b11110 && ir2[15] == 1'b1) begin
                // "Branches and miscellaneous control" group, Table A5-13.
                // hw2[15]==1 splits the group into the branch space; inside
                // it hw2[12] picks T4 (B/BL .W) from T3 (B<c>.W).
                if (ir2[12] == 1'b1) begin
                    // ---- B / BL .W (T4) ----
                    // B: ir2[14]==0, BL: ir2[14]==1.  (MSR/MRS also live
                    // in this group but stay UNDEF via the T3-space arm
                    // below; phase 8 owns MSR/MRS.  UDF (1111111) decodes
                    // to HALT_UDF — step 17.)
                    // B/BL .W is UNPREDICTABLE inside a non-last IT slot
                    // -> UNDEF.
                    if (in_it && !last_in_it) begin
                        cls = CLS_UNDEF;
                    end else if (ir2[14] == 1'b0) begin
                        d_br_kind   = 3'd1;          // B .W
                        d_br_target = pc_op + br32_imm;
                        d_br_taken  = 1'b1;
                    end else begin
                        d_br_kind   = 3'd6;          // BL .W (links LR)
                        d_br_target = pc_op + br32_imm;
                        d_br_taken  = 1'b1;
                    end
                end else if (ir2[14] == 1'b0) begin
                    // ---- B<c>.W (T3) + op1=0x0 control space ----
                    // hw1 = 11110 S cond[3:0] imm6[5:0]; hw2 = 1 0 J1 0 J2
                    // imm11[10:0].  imm32 = SignExtend(S:J2:J1:imm6:imm11:'0',
                    // 32).  T3 is conditional in its own right (cond_cur =
                    // ir[9:6], no IT block needed) but is NOT permitted
                    // inside an IT block (bare InITBlock(), unlike T4)
                    // -> UNDEF.  cond<3:1> == 111 (cond 111x) redirects to
                    // the "Related encodings" control space (B page A7-205,
                    // Table A5-13): op = ir[10:4] then selects hints
                    // (0111010), misc control (0111011), MSR (011100x),
                    // MRS (011111x) or UDF (1111111).  UDF halts with
                    // HALT_UDF (step 17); MSR/MRS are phase 8; everything
                    // not decoded here (incl. op1=010 rows and unallocated
                    // ops) stays UNDEF.
                    if (ir[9:7] == 3'b111) begin
                        case (ir[10:4])
                        7'b0111010: begin
                            // ---- 32-bit hints (Table A5-14) ----
                            // hw2[10:8] != 000 is the 32-bit CPS row
                            // (Armv7-A/R forms, footnote a) -> UNDEF;
                            // hw2[11] is don't-care.  No event register,
                            // power management or speculation model here
                            // (same convention as the 16-bit hints): NOP /
                            // YIELD / WFE / WFI / SEV / DBG and unallocated
                            // hints all execute as NOPs.  CSDB (op2 = 20)
                            // is the exception: InITBlock() ->
                            // UNPREDICTABLE -> UNDEF.
                            if (ir2[10:8] != 3'b000)
                                cls = CLS_UNDEF;         // 32-bit CPS row
                            else if (in_it && ir2[7:0] == 8'd20)
                                cls = CLS_UNDEF;         // CSDB in IT block
                            else
                                d_nop = 1'b1;
                        end
                        7'b0111011: begin
                            // ---- miscellaneous control (Table A5-15) ----
                            // hw2 = 1 0 x 0 x x x x opc[3:0] option[3:0]
                            // (A5-143 / DMB page diagrams: bits 13 and
                            // 11:8 don't-care; bit 14 and 12 are 0, which
                            // the arm entry already enforces).  Single
                            // master, single-cycle slaves: CLREX, DSB, DMB
                            // and ISB have no observable effect beyond
                            // ordering, which this model does not expose,
                            // so they execute as NOPs (reserved option
                            // fields behave as SY, identically).  ISB and
                            // the SSBB (option 0000) / PSSBB (option 0100)
                            // DSB aliases are UNPREDICTABLE inside an IT
                            // block -> UNDEF; unassigned opc values are
                            // "UNDEFINED in Armv7-M".
                            case (ir2[7:4])
                            4'b0010: begin             // CLREX
                                d_nop      = 1'b1;
                                d_clr_excl = 1'b1;    // step 16:
                            end                        // ClearExclusiveLocal
                            4'b0100: begin             // DSB / SSBB / PSSBB
                                if (in_it && (ir2[3:0] == 4'b0000 ||
                                              ir2[3:0] == 4'b0100))
                                    cls = CLS_UNDEF;
                                else
                                    d_nop = 1'b1;     // DSB
                            end
                            4'b0101:   d_nop = 1'b1;   // DMB
                            4'b0110: begin             // ISB
                                if (in_it) cls = CLS_UNDEF;
                                else       d_nop = 1'b1;
                            end
                            default: cls = CLS_UNDEF;  // reserved opc
                            endcase
                        end
                        7'b1111111: begin           // UDF (T2 .W), step 17:
                            // Permanently Undefined — the 32-bit sibling of
                            // the 16-bit DE0x row.  imm4 = hw1[3:0] and
                            // imm12 = hw2[11:0] are for assembly only and
                            // ignored by hardware, and the row is selected
                            // by op alone, so they need no decode.  A
                            // ConditionPassed() guard applies (the uniform
                            // IT gating skips a false slot); a passed slot
                            // halts with HALT_UDF, same as 16-bit UDF.
                            d_halt_cause = HALT_UDF;
                            cls          = CLS_HALT;
                        end
                        default: cls = CLS_UNDEF;  // MSR / MRS / unalloc
                        endcase
                    end else if (in_it) begin
                        cls = CLS_UNDEF;           // T3 branch in IT block
                    end else begin
                        d_br_kind   = 3'd1;
                        d_br_target = pc_op + br3_imm;
                        d_br_taken  = 1'b1;   // gating via cond_cur = ir[9:6]
                    end
                end else begin
                    // hw2[15:12] == 1?10: unallocated in the group -> UNDEF.
                    cls = CLS_UNDEF;
                end
            end else if (ir[15:11] == 5'b11110 && ir[9:4] == 6'b100100) begin
                // MOVW (MOV immediate T3): Rd = ZeroExtend(imm4:i:imm3:imm8).
                // hw2[15] is fixed 0 (ir2[15]==1 was taken by the branch arm
                // above).  d IN {13,15} is UNPREDICTABLE -> UNDEF.
                if (ir2[11:8] == 4'd13 || ir2[11:8] == 4'd15) begin
                    cls = CLS_UNDEF;
                end else begin
                    cls       = CLS_ALU;
                    d_rd      = ir2[11:8];
                    rd_a      = ir2[11:8];
                    d_wr_en   = 1'b1;
                    d_res_cls = 3'd3;
                end
            end else if (ir[15:11] == 5'b11110 && ir[9:4] == 6'b101100) begin
                // MOVT: Rd<31:16> = imm4:i:imm3:imm8, Rd<15:0> unchanged.
                // d IN {13,15} is UNPREDICTABLE -> UNDEF.
                if (ir2[11:8] == 4'd13 || ir2[11:8] == 4'd15) begin
                    cls = CLS_UNDEF;
                end else begin
                    cls       = CLS_ALU;
                    d_rd      = ir2[11:8];
                    rd_a      = ir2[11:8];
                    d_wr_en   = 1'b1;
                    d_res_cls = 3'd4;
                end
            end else if (ir[15:11] == 5'b11110 && ir[9] == 1'b1 &&
                         (ir[8:4] == 5'b00000 || ir[8:4] == 5'b01010)) begin
                // ---- data processing (plain binary immediate), Table A5-12 ----
                // op = ir[8:4]: 00000 = Add Wide (ADDW), 01010 = Subtract Wide
                // (SUBW).  ir[3:0] = Rn; Rn == 1111 redirects either to ADR,
                // which takes Align(PC,4) as operand1 instead of Rn.  imm32 =
                // ZeroExtend(imm12), imm12 = i:imm3:imm8 (same packing as the
                // modified immediate).  These forms have NO S bit: flags are
                // never written, and there are no IT restrictions or register
                // UNPREDICTABLE corners.
                cls       = CLS_ALU;
                rd_a      = ir[3:0];
                d_rd      = ir2[11:8];
                d_op2_imm = 1'b1;
                d_imm     = pb_imm32;
                d_wr_en   = 1'b1;
                d_setflags= 1'b0;
                if (ir[3:0] == 4'd15) begin
                    d_op1_sel = 2'd3;             // ADR: Align(PC,4) base
                end
                d_alu_op = (ir[8:4] == 5'b00000) ? ALU_ADD : ALU_SUB;
            end else if (ir[15:11] == 5'b11110 && ir[10] == 1'b0 &&
                          ir[9] == 1'b1 &&
                          (ir[8:4] == 5'b10100 || ir[8:4] == 5'b10110 ||
                           ir[8:4] == 5'b11100)) begin
                // ---- data processing (bit-field), Table A5-12 ----
                // ir[8:4]: 10100 SBFX, 10110 BFI (Rn==1111 redirects to
                // BFC), 11100 UBFX.  hw2 = 0 lsb[4:2] Rd lsb[1:0] 0 F[4:0]
                // (see the bf_* wire block for the field semantics).
                // None of the family writes flags and there are no IT
                // restrictions.  UNPREDICTABLE corners become UNDEF halts
                // (file-header convention): d in {13,15}; n in {13,15}
                // for the extract forms; n==13 for BFI; msb<lsb (BFI/BFC);
                // lsb+width-1>31 (extract).  gas rejects every one of
                // them, so only hand encoding can reach them.
                cls       = CLS_ALU;
                rd_a      = ir[3:0];        // Rn: the source register
                rd_b      = ir2[11:8];      // Rd: old destination value
                d_rd      = ir2[11:8];
                d_wr_en   = 1'b1;
                d_setflags= 1'b0;
                d_res_cls = 3'd7;
                if (ir2[11:8] == 4'd13 || ir2[11:8] == 4'd15) begin
                    cls = CLS_UNDEF;                  // d in {13,15}
                end else if (ir[8:4] == 5'b10110) begin
                    if (ir[3:0] == 4'd15) begin       // BFI Rn==1111 -> BFC
                        d_bf_sel = 2'd3;
                        if (bf_inv) cls = CLS_UNDEF;  // msb < lsb
                    end else begin                    // BFI proper
                        d_bf_sel = 2'd2;
                        if (ir[3:0] == 4'd13 || bf_inv)
                            cls = CLS_UNDEF;          // n==13 or msb<lsb
                    end
                end else begin
                    d_bf_sel = (ir[8:4] == 5'b10100) ? 2'd0 : 2'd1;
                    if (ir[3:0] == 4'd13 || ir[3:0] == 4'd15 || bf_ovf)
                        cls = CLS_UNDEF;              // n in {13,15} / overflow
                end
            end else if (ir[15:11] == 5'b11110 && ir[10] == 1'b0 &&
                          ir[9] == 1'b1 && ir[8] == 1'b1 &&
                          ir[6] == 1'b0 && ir[4] == 1'b0) begin
                // ---- data processing (saturating), Table A5-12 ----
                // ir[8:4] = 1 u 0 s 0 with usat = ir[7] and sh = ir[5] both
                // free: SSAT (ir[7]=0) / USAT (ir[7]=1), each LSL (ir[5]=0)
                // or ASR (ir[5]=1) — see the sat_* wire block for the field
                // semantics.  No N/Z/C/V flags — only the sticky APSR.Q on
                // saturation — and no IT restrictions.  UNPREDICTABLE corners
                // become UNDEF halts (file-header convention): d/n in {13,15};
                // ASR #0 (sh && imm3:imm2==0 — the HaveDSPExt redirect to
                // SSAT16/USAT16, UNDEFINED here).  gas rejects d/n in {13,15}
                // and rewrites "asr #0" to "lsl #0", so only hand encoding
                // reaches the ASR-#0 corner.
                cls       = CLS_ALU;
                rd_a      = ir[3:0];        // Rn: the operand register
                d_rd      = ir2[11:8];      // Rd: destination
                d_wr_en   = 1'b1;
                d_setflags= 1'b0;
                d_res_cls = 4'd8;
                d_sat_en  = 1'b1;
                if (ir2[11:8] == 4'd13 || ir2[11:8] == 4'd15 ||
                    ir[3:0] == 4'd13 || ir[3:0] == 4'd15 ||
                    (sat_sh && sat_simm == 5'd0))
                    cls = CLS_UNDEF;
            end else if (ir[15:11] == 5'b11110 && mi_op_ok) begin
                // ---- data processing (modified immediate), Table A5-10 ----
                // Aliases share the shell (see the wire-block comment): the
                // compare/test forms run the same ALU op with the result
                // discarded; MOV/MVN take Rd straight from the expansion.
                // UNPREDICTABLE register corners become UNDEF halts
                // (file-header convention).  The 32-bit forms honour S
                // unconditionally (no !InITBlock() rule in their preambles).
                cls       = CLS_ALU;
                rd_a      = mi_Rn;
                d_rd      = mi_Rd;
                d_op2_imm = 1'b1;
                d_imm     = mi_imm32;
                case (mi_op)
                5'b00000: begin // AND;  TST when Rd==15 && S
                    d_alu_op = ALU_AND;
                    if (mi_Rd == 4'd15 && mi_S) begin       // TST: flags only
                        d_setflags = 1'b1;
                        d_wN = 1'b1; d_wZ = 1'b1; d_wC = 1'b1; d_c_exp = 1'b1;
                        if (mi_Rn == 4'd13 || mi_Rn == 4'd15 || mi_exp_undef)
                            cls = CLS_UNDEF;
                    end else begin
                        d_wr_en    = 1'b1;
                        d_setflags = mi_S;
                        d_wN = mi_S; d_wZ = mi_S; d_wC = mi_S; d_c_exp = mi_S;
                        if (mi_Rd == 4'd13 || (mi_Rd == 4'd15 && !mi_S) ||
                            mi_Rn == 4'd13 || mi_Rn == 4'd15 || mi_exp_undef)
                            cls = CLS_UNDEF;
                    end
                end
                5'b00001: begin // BIC (no redirects: d/n in {13,15} -> UNDEF)
                    d_alu_op   = ALU_BIC;
                    d_wr_en    = 1'b1;
                    d_setflags = mi_S;
                    d_wN = mi_S; d_wZ = mi_S; d_wC = mi_S; d_c_exp = mi_S;
                    if (mi_Rd == 4'd13 || mi_Rd == 4'd15 ||
                        mi_Rn == 4'd13 || mi_Rn == 4'd15 || mi_exp_undef)
                        cls = CLS_UNDEF;
                end
                5'b00010: begin // ORR;  MOV when Rn==15
                    if (mi_Rn == 4'd15) begin               // MOV: Rd = imm32
                        d_res_cls  = 3'd5;
                        d_wr_en    = 1'b1;
                        d_setflags = mi_S;
                        d_wN = mi_S; d_wZ = mi_S; d_wC = mi_S; d_c_exp = mi_S;
                        if (mi_Rd == 4'd13 || mi_Rd == 4'd15 || mi_exp_undef)
                            cls = CLS_UNDEF;
                    end else begin
                        d_alu_op   = ALU_ORR;
                        d_wr_en    = 1'b1;
                        d_setflags = mi_S;
                        d_wN = mi_S; d_wZ = mi_S; d_wC = mi_S; d_c_exp = mi_S;
                        if (mi_Rd == 4'd13 || mi_Rd == 4'd15 ||
                            mi_Rn == 4'd13 || mi_exp_undef)
                            cls = CLS_UNDEF;
                    end
                end
                5'b00011: begin // ORN;  MVN when Rn==15
                    if (mi_Rn == 4'd15) begin               // MVN: Rd = ~imm32
                        d_res_cls  = 3'd6;
                        d_wr_en    = 1'b1;
                        d_setflags = mi_S;
                        d_wN = mi_S; d_wZ = mi_S; d_wC = mi_S; d_c_exp = mi_S;
                        if (mi_Rd == 4'd13 || mi_Rd == 4'd15 || mi_exp_undef)
                            cls = CLS_UNDEF;
                    end else begin
                        d_alu_op = ALU_ORR;
                        d_imm    = ~mi_imm32;               // Rn | ~imm
                        d_wr_en    = 1'b1;
                        d_setflags = mi_S;
                        d_wN = mi_S; d_wZ = mi_S; d_wC = mi_S; d_c_exp = mi_S;
                        if (mi_Rd == 4'd13 || mi_Rd == 4'd15 ||
                            mi_Rn == 4'd13 || mi_exp_undef)
                            cls = CLS_UNDEF;
                    end
                end
                5'b00100: begin // EOR;  TEQ when Rd==15 && S
                    d_alu_op = ALU_EOR;
                    if (mi_Rd == 4'd15 && mi_S) begin       // TEQ: flags only
                        d_setflags = 1'b1;
                        d_wN = 1'b1; d_wZ = 1'b1; d_wC = 1'b1; d_c_exp = 1'b1;
                        if (mi_Rn == 4'd13 || mi_Rn == 4'd15 || mi_exp_undef)
                            cls = CLS_UNDEF;
                    end else begin
                        d_wr_en    = 1'b1;
                        d_setflags = mi_S;
                        d_wN = mi_S; d_wZ = mi_S; d_wC = mi_S; d_c_exp = mi_S;
                        if (mi_Rd == 4'd13 || (mi_Rd == 4'd15 && !mi_S) ||
                            mi_Rn == 4'd13 || mi_Rn == 4'd15 || mi_exp_undef)
                            cls = CLS_UNDEF;
                    end
                end
                5'b01000: begin // ADD;  CMN when Rd==15 && S;  SP form Rn==13
                    d_alu_op = ALU_ADD;
                    if (mi_Rd == 4'd15 && mi_S) begin       // CMN: flags only
                        d_setflags = 1'b1;
                        d_wN = 1'b1; d_wZ = 1'b1; d_wC = 1'b1; d_wV = 1'b1;
                        if (mi_Rn == 4'd15 || mi_exp_undef)
                            cls = CLS_UNDEF;
                    end else if (mi_Rn == 4'd13) begin      // ADD (SP plus imm)
                        d_wr_en    = 1'b1;
                        d_setflags = mi_S;
                        d_wN = mi_S; d_wZ = mi_S; d_wC = mi_S; d_wV = mi_S;
                        if (mi_Rd == 4'd15 || mi_exp_undef) // d==13 is legal
                            cls = CLS_UNDEF;
                    end else begin                          // ADD T3
                        d_wr_en    = 1'b1;
                        d_setflags = mi_S;
                        d_wN = mi_S; d_wZ = mi_S; d_wC = mi_S; d_wV = mi_S;
                        if (mi_Rd == 4'd13 || mi_Rd == 4'd15 ||
                            mi_Rn == 4'd15 || mi_exp_undef)
                            cls = CLS_UNDEF;
                    end
                end
                5'b01010: begin // ADC (no redirects: d/n in {13,15} -> UNDEF)
                    d_alu_op   = ALU_ADC;
                    d_wr_en    = 1'b1;
                    d_setflags = mi_S;
                    d_wN = mi_S; d_wZ = mi_S; d_wC = mi_S; d_wV = mi_S;
                    if (mi_Rd == 4'd13 || mi_Rd == 4'd15 ||
                        mi_Rn == 4'd13 || mi_Rn == 4'd15 || mi_exp_undef)
                        cls = CLS_UNDEF;
                end
                5'b01011: begin // SBC (no redirects)
                    d_alu_op   = ALU_SBC;
                    d_wr_en    = 1'b1;
                    d_setflags = mi_S;
                    d_wN = mi_S; d_wZ = mi_S; d_wC = mi_S; d_wV = mi_S;
                    if (mi_Rd == 4'd13 || mi_Rd == 4'd15 ||
                        mi_Rn == 4'd13 || mi_Rn == 4'd15 || mi_exp_undef)
                        cls = CLS_UNDEF;
                end
                5'b01101: begin // SUB;  CMP when Rd==15 && S;  SP form Rn==13
                    d_alu_op = ALU_SUB;
                    if (mi_Rd == 4'd15 && mi_S) begin       // CMP: flags only
                        d_setflags = 1'b1;
                        d_wN = 1'b1; d_wZ = 1'b1; d_wC = 1'b1; d_wV = 1'b1;
                        if (mi_Rn == 4'd15 || mi_exp_undef)
                            cls = CLS_UNDEF;
                    end else if (mi_Rn == 4'd13) begin      // SUB (SP minus imm)
                        d_wr_en    = 1'b1;
                        d_setflags = mi_S;
                        d_wN = mi_S; d_wZ = mi_S; d_wC = mi_S; d_wV = mi_S;
                        if (mi_Rd == 4'd15 || mi_exp_undef) // d==13 is legal
                            cls = CLS_UNDEF;
                    end else begin                          // SUB T3
                        d_wr_en    = 1'b1;
                        d_setflags = mi_S;
                        d_wN = mi_S; d_wZ = mi_S; d_wC = mi_S; d_wV = mi_S;
                        if (mi_Rd == 4'd13 || mi_Rd == 4'd15 ||
                            mi_Rn == 4'd15 || mi_exp_undef)
                            cls = CLS_UNDEF;
                    end
                end
                5'b01110: begin // RSB (no redirects: d/n in {13,15} -> UNDEF)
                    d_alu_op   = ALU_RSB;
                    d_wr_en    = 1'b1;
                    d_setflags = mi_S;
                    d_wN = mi_S; d_wZ = mi_S; d_wC = mi_S; d_wV = mi_S;
                    if (mi_Rd == 4'd13 || mi_Rd == 4'd15 ||
                        mi_Rn == 4'd13 || mi_Rn == 4'd15 || mi_exp_undef)
                        cls = CLS_UNDEF;
                end
                endcase
            end else if (ir[15:11] == 5'b11111 && ir[10:8] == 3'b000 &&
                         ir[6:4] == 3'b101 && ir[3:0] == 4'b1111) begin
                // LDR (literal) .W: hw1 = 11111 000 U 101 1111, hw2 = Rt imm12.
                // address = Align(PC,4) + imm32 (U=1) or - imm32 (U=0),
                // imm32 = ZeroExtend(imm12).  Rt==15 takes the existing
                // LoadWritePC path in S_LDR_W.  (The Rt==PC-in-non-last-IT-slot
                // UNPREDICTABLE corner is not gated, matching the 16-bit T1
                // arm.)
                cls          = CLS_LDR;
                d_ls_literal = 1'b1;
                d_ls_rt      = {1'b0, ir2[15:12]};
                d_imm        = ir[7] ? {20'd0, ir2[11:0]}
                                     : (32'd0 - {20'd0, ir2[11:0]});
            end else if (ir[15:11] == 5'b11111 && ir[10:8] == 3'b000 &&
                         ir[7:4] == 4'b1101 && ir[3:0] != 4'b1111) begin
                // LDR (immediate) .W (T3): hw1 = 11111 000 1101 Rn,
                // hw2 = Rt imm12.  address = Rn + ZeroExtend(imm12).
                // Rn == 1111 is the literal form (caught by the arm above);
                // Rn == 1101 is the SP-relative form.  Rt == 15 takes the
                // LoadWritePC path in S_LDR_W.  (The Rt==PC-in-non-last-IT-
                // slot UNPREDICTABLE corner is not gated, matching the
                // 16-bit T1 arm.)
                cls     = CLS_LDR;
                rd_a    = ir[3:0];
                d_imm   = {20'd0, ir2[11:0]};
                d_ls_rt = ir2[15:12];
            end else if (ir[15:11] == 5'b11111 && ir[10:8] == 3'b000 &&
                         ir[7:4] == 4'b1100) begin
                // STR (immediate) .W (T3): hw1 = 11111 000 1100 Rn,
                // hw2 = Rt imm12.  address = Rn + ZeroExtend(imm12).
                // Rn == 1111 is UNDEFINED and Rt == 15 is UNPREDICTABLE ->
                // both UNDEF halts (file-header convention).
                cls   = CLS_STR;
                rd_a  = ir[3:0];
                rd_c  = ir2[15:12];
                d_imm = {20'd0, ir2[11:0]};
                if (ir[3:0] == 4'd15 || ir2[15:12] == 4'd15)
                    cls = CLS_UNDEF;
            // ---- step 7: byte/halfword immediate .W family ----
            // The G field (ir[10:8]) selects zero- vs sign-extension:
            //   G==000: LDRB/LDRH (zero-extend) and STRB/STRH stores.
            //   G==001: LDRSB/LDRSH (sign-extend); no store counterparts.
            // Every form shares hw2 = Rt imm12 and the Rt rules below.
            end else if (ir[15:11] == 5'b11111 && ir[3:0] == 4'b1111 &&
                         (ir[10:8] == 3'b000 || ir[10:8] == 3'b001) &&
                         ir[6:4] == 3'b001) begin
                // LDRB (literal) .W / LDRSB (literal) .W:
                // hw1 = 11111 G U 001 1111 (U = ir[7]), hw2 = Rt imm12.
                // address = Align(PC,4) + (U ? +imm12 : -imm12).
                // Rt==15 is PLD/PLI (executes as NOP); Rt==13 is
                // UNPREDICTABLE -> UNDEF.
                d_ls_rt = ir2[15:12];
                if (d_ls_rt == 4'd15) begin
                    d_nop = 1'b1;
                end else if (d_ls_rt == 4'd13) begin
                    cls = CLS_UNDEF;
                end else begin
                    cls          = CLS_LDR;
                    d_ls_literal = 1'b1;
                    d_ls_size    = 2'b10;
                    d_ls_sign    = (ir[10:8] == 3'b001);
                    d_imm        = ir[7] ? {20'd0, ir2[11:0]}
                                         : (32'd0 - {20'd0, ir2[11:0]});
                end
            end else if (ir[15:11] == 5'b11111 && ir[3:0] == 4'b1111 &&
                         (ir[10:8] == 3'b000 || ir[10:8] == 3'b001) &&
                         ir[6:4] == 3'b011) begin
                // LDRH (literal) .W / LDRSH (literal) .W:
                // hw1 = 11111 G U 011 1111, hw2 = Rt imm12.  Same layout
                // and Rt rules as the byte literal arm; size = halfword.
                d_ls_rt = ir2[15:12];
                if (d_ls_rt == 4'd15) begin
                    d_nop = 1'b1;
                end else if (d_ls_rt == 4'd13) begin
                    cls = CLS_UNDEF;
                end else begin
                    cls          = CLS_LDR;
                    d_ls_literal = 1'b1;
                    d_ls_size    = 2'b01;
                    d_ls_sign    = (ir[10:8] == 3'b001);
                    d_imm        = ir[7] ? {20'd0, ir2[11:0]}
                                         : (32'd0 - {20'd0, ir2[11:0]});
                end
            end else if (ir[15:11] == 5'b11111 && ir[3:0] != 4'b1111 &&
                         (ir[10:8] == 3'b000 || ir[10:8] == 3'b001) &&
                         ir[7:4] == 4'b1001) begin
                // LDRB (immediate) .W / LDRSB (immediate) .W (T2):
                // hw1 = 11111 G 1 001 Rn, hw2 = Rt imm12.  address =
                // Rn + ZeroExtend(imm12) (Rn==13 is the SP-relative form;
                // negative offsets use the separate T3 encoding, still
                // UNDEF).  Rt==15 is PLD/PLI (NOP); Rt==13 is
                // UNPREDICTABLE -> UNDEF.
                d_ls_rt = ir2[15:12];
                if (d_ls_rt == 4'd15) begin
                    d_nop = 1'b1;
                end else if (d_ls_rt == 4'd13) begin
                    cls = CLS_UNDEF;
                end else begin
                    cls       = CLS_LDR;
                    rd_a      = ir[3:0];
                    d_ls_size = 2'b10;
                    d_ls_sign = (ir[10:8] == 3'b001);
                    d_imm     = {20'd0, ir2[11:0]};
                end
            end else if (ir[15:11] == 5'b11111 && ir[3:0] != 4'b1111 &&
                         (ir[10:8] == 3'b000 || ir[10:8] == 3'b001) &&
                         ir[7:4] == 4'b1011) begin
                // LDRH (immediate) .W / LDRSH (immediate) .W (T2):
                // hw1 = 11111 G 1 011 Rn, hw2 = Rt imm12.  Halfword size,
                // sign per G; same Rt rules as the byte offset arm.
                d_ls_rt = ir2[15:12];
                if (d_ls_rt == 4'd15) begin
                    d_nop = 1'b1;
                end else if (d_ls_rt == 4'd13) begin
                    cls = CLS_UNDEF;
                end else begin
                    cls       = CLS_LDR;
                    rd_a      = ir[3:0];
                    d_ls_size = 2'b01;
                    d_ls_sign = (ir[10:8] == 3'b001);
                    d_imm     = {20'd0, ir2[11:0]};
                end
            end else if (ir[15:11] == 5'b11111 && ir[10:8] == 3'b000 &&
                         ir[7:4] == 4'b1000) begin
                // STRB (immediate) .W (T2): hw1 = 11111 000 1000 Rn,
                // hw2 = Rt imm12.  address = Rn + ZeroExtend(imm12).
                // Rn==1111 is UNDEFINED; Rt in {13,15} is UNPREDICTABLE
                // -> both UNDEF halts (file-header convention).
                cls       = CLS_STR;
                rd_a      = ir[3:0];
                rd_c      = ir2[15:12];
                d_imm     = {20'd0, ir2[11:0]};
                d_ls_size = 2'b10;
                if (ir[3:0] == 4'd15 || ir2[15:12] == 4'd13 ||
                    ir2[15:12] == 4'd15)
                    cls = CLS_UNDEF;
            end else if (ir[15:11] == 5'b11111 && ir[10:8] == 3'b000 &&
                         ir[7:4] == 4'b1010) begin
                // STRH (immediate) .W (T2): hw1 = 11111 000 1010 Rn,
                // hw2 = Rt imm12.  Halfword store; same UNDEF rules as
                // the STRB arm.
                cls       = CLS_STR;
                rd_a      = ir[3:0];
                rd_c      = ir2[15:12];
                d_imm     = {20'd0, ir2[11:0]};
                d_ls_size = 2'b01;
                if (ir[3:0] == 4'd15 || ir2[15:12] == 4'd13 ||
                    ir2[15:12] == 4'd15)
                    cls = CLS_UNDEF;
            // ---- step 8: T3/T4 indexing forms (ir[7]==0) ----
            // hw1 = 11111 G 0 {word}{half}{load} Rn (ir[3:0] != 1111; the
            // Rn==1111 corners are the literal forms above).  The mode comes
            // from hw2:
            //   hw2[11]==0: (register) T2 — hw2 = Rt 6'b0 imm2 Rm,
            //               offset = Rm LSL #imm2 (imm2 = hw2[5:4], 0-3)
            //   hw2[11]==1: T3 immediate — hw2 = Rt 1 P U W imm8:
            //               offset_addr = Rn +/- ZeroExtend(imm8) (U),
            //               address = P ? offset_addr : Rn,
            //               wback = W (Rn <= offset_addr after the transfer)
            // Markers {P,U,W}: 001/011 post-indexed, 100 unindexed
            // subtract, 101/111 pre-indexed; 000/010 are UNDEFINED
            // (P==0 && W==0).  Marker 110 is the step-15 T-variant
            // space (LDRBT/LDRHT/LDRT/LDRSBT/LDRSHT/STRT/STRBT/STRHT):
            // unprivileged unindexed add of imm8 with no writeback and
            // no post-index, so it falls through with post/wb left at
            // their defaults.
            end else if (ir[15:11] == 5'b11111 && ir[3:0] != 4'b1111 &&
                         ir[7] == 1'b0 &&
                         ((ir[10:8] == 3'b000 &&
                           ir[6:4] != 3'b110 && ir[6:4] != 3'b111) ||
                          (ir[10:8] == 3'b001 &&
                           (ir[6:4] == 3'b001 || ir[6:4] == 3'b011)))) begin
                case ({ir[10:8], ir[6:4]})
                6'b000_000: begin cls = CLS_STR; d_ls_size = 2'b10; end // STRB
                6'b000_001: begin cls = CLS_LDR; d_ls_size = 2'b10; end // LDRB
                6'b000_010: begin cls = CLS_STR; d_ls_size = 2'b01; end // STRH
                6'b000_011: begin cls = CLS_LDR; d_ls_size = 2'b01; end // LDRH
                6'b000_100: begin cls = CLS_STR; d_ls_size = 2'b00; end // STR
                6'b000_101: begin cls = CLS_LDR; d_ls_size = 2'b00; end // LDR
                6'b001_001: begin                     // LDRSB
                    cls = CLS_LDR; d_ls_size = 2'b10; d_ls_sign = 1'b1;
                end
                default: begin                        // LDRSH
                    cls = CLS_LDR; d_ls_size = 2'b01; d_ls_sign = 1'b1;
                end
                endcase
                rd_a = ir[3:0];                        // Rn (base)
                if (cls == CLS_LDR) d_ls_rt = ir2[15:12];
                else                rd_c    = ir2[15:12];
                if (ir2[11] == 1'b0) begin
                    // (register) T2: Rm = ir2[3:0], LSL #ir2[5:4]
                    rd_b        = ir2[3:0];
                    d_ls_regoff = 1'b1;
                    d_ls_rshift = ir2[5:4];
                    if (ir2[3:0] == 4'd13 || ir2[3:0] == 4'd15)
                        cls = CLS_UNDEF;              // m IN {13,15}
                    else if (cls == CLS_LDR && ir2[15:12] == 4'd13)
                        cls = CLS_UNDEF;              // t == 13
                    else if (cls == CLS_STR &&
                             (ir2[15:12] == 4'd13 || ir2[15:12] == 4'd15))
                        cls = CLS_UNDEF;              // t IN {13,15}
                    // (a load with Rt==15 takes the LoadWritePC path in
                    //  S_LDR_W — the T2 preamble leaves t==15 unconstrained)
                end else begin
                    // T3 immediate: P = ir2[10], U = ir2[9], W = ir2[8]
                    case ({ir2[10], ir2[9], ir2[8]})
                    3'b001: begin                     // post-indexed, sub
                        d_ls_post = 1'b1; d_ls_wb = 1'b1;
                    end
                    3'b011: begin                     // post-indexed, add
                        d_ls_post = 1'b1; d_ls_wb = 1'b1;
                    end
                    3'b100: begin                     // unindexed, sub
                        d_ls_wb = 1'b0;
                    end
                    3'b101: begin                     // pre-indexed, sub
                        d_ls_wb = 1'b1;
                    end
                    3'b111: begin                     // pre-indexed, add
                        d_ls_wb = 1'b1;
                    end
                    3'b000, 3'b010: cls = CLS_UNDEF;  // P==0 && W==0
                    // 3'b110 falls through: T-variant (unprivileged)
                    // unindexed form — post/wb stay 0 and the d_imm
                    // assignment below takes the ZeroExtend(imm8) add
                    // path because ir2[9] (U) is 1 for this marker.
                    endcase
                    d_imm = ir2[9] ? {24'd0, ir2[7:0]}
                                   : (32'd0 - {24'd0, ir2[7:0]});
                    if (cls == CLS_LDR) begin
                        if (ir2[15:12] == 4'd13)
                            cls = CLS_UNDEF;          // t == 13
                        else if (ir2[15:12] == 4'd15) begin
                            if ({ir2[10], ir2[9], ir2[8]} == 3'b100) begin
                                cls   = CLS_ALU;      // PLD (immediate)
                                d_nop = 1'b1;         // redirect: executes
                            end else begin            //   as a NOP
                                cls = CLS_UNDEF;
                            end
                        end
                    end else if (cls == CLS_STR &&
                                 (ir2[15:12] == 4'd13 ||
                                  ir2[15:12] == 4'd15))
                        cls = CLS_UNDEF;              // t IN {13,15}
                    if (d_ls_wb && ir[3:0] == ir2[15:12])
                        cls = CLS_UNDEF;              // wback && n == t
                end
            end else if (ir[15:11] == 5'b11111 && ir[10:8] == 3'b011 &&
                          (ir[7:4] == 4'b0000 || ir[7:4] == 4'b1000 ||
                           ir[7:4] == 4'b1001 || ir[7:4] == 4'b1010 ||
                           ir[7:4] == 4'b1011)) begin
                // ---- step 9: 32-bit multiply/divide family ----
                // hw1 = 11111 011 op Rn, op = ir[7:4]:
                //   0000  MLA/MLS/MUL slot: hw2 = Ra Rd x Rm (x = ir2[7:4]):
                //         x==0000 -> MLA (Ra==1111 redirects to MUL T2),
                //         x==0001 -> MLS, anything else unallocated.
                //   1000  SMULL / 1010 UMULL: hw2 = RdLo RdHi 0000 Rm —
                //         64-bit product (the low word is sign-invariant,
                //         the high word is not: SMULL sign-extends).
                //   1001  SDIV / 1011 UDIV: hw2 = 1111 Rd 1111 Rm.
                // None of the family writes flags (setflags=FALSE for
                // MUL/MLA/MLS/UMULL/SMULL; SDIV/UDIV leave them alone).
                // Every UNPREDICTABLE corner the spec pins down becomes
                // UNDEF: d/n/m (and a for MLA/MLS) in {13,15}, dHi==dLo.
                d_mul_a = ir[3:0];                    // Rn
                d_mul_b = ir2[3:0];                   // Rm
                d_res_cls = 3'd1;                     // mul_result
                d_wr_en = 1'b1;
                case (ir[7:4])
                4'b0000: begin                        // MLA/MLS/MUL slot
                    d_rd = ir2[11:8];
                    d_mul_ra = ir2[15:12];
                    case (ir2[7:4])
                    4'b0000: begin                    // MLA slot
                        if (ir2[15:12] == 4'd15)
                            d_mul_mode = 3'd0;        // MUL redirect (T2)
                        else begin
                            d_mul_mode = 3'd1;        // MLA
                            if (ir2[15:12] == 4'd13)
                                cls = CLS_UNDEF;      // a == 13
                        end
                    end
                    4'b0001: begin                    // MLS
                        d_mul_mode = 3'd2;
                        if (ir2[15:12] == 4'd13 || ir2[15:12] == 4'd15)
                            cls = CLS_UNDEF;          // a IN {13,15}
                    end
                    default: cls = CLS_UNDEF;         // unallocated x
                    endcase
                    if (d_rd == 4'd13 || d_rd == 4'd15 ||
                        ir[3:0] == 4'd13 || ir[3:0] == 4'd15 ||
                        ir2[3:0] == 4'd13 || ir2[3:0] == 4'd15)
                        cls = CLS_UNDEF;              // d/n/m corners
                end
                4'b1000, 4'b1010: begin               // SMULL / UMULL
                    d_rd       = ir2[15:12];          // RdLo
                    d_mul_rdhi = ir2[11:8];           // RdHi
                    d_mul_mode = (ir[7:4] == 4'b1000) ? 3'd6 : 3'd3;
                    if (d_rd == 4'd13 || d_rd == 4'd15 ||
                        d_mul_rdhi == 4'd13 || d_mul_rdhi == 4'd15 ||
                        ir[3:0] == 4'd13 || ir[3:0] == 4'd15 ||
                        ir2[3:0] == 4'd13 || ir2[3:0] == 4'd15)
                        cls = CLS_UNDEF;              // dLo/dHi/n/m
                    else if (d_mul_rdhi == d_rd)
                        cls = CLS_UNDEF;              // dHi == dLo
                end
                default: begin                        // SDIV / UDIV
                    d_rd       = ir2[11:8];
                    d_mul_mode = (ir[7:4] == 4'b1001) ? 3'd4 : 3'd5;
                    if (d_rd == 4'd13 || d_rd == 4'd15 ||
                        ir[3:0] == 4'd13 || ir[3:0] == 4'd15 ||
                        ir2[3:0] == 4'd13 || ir2[3:0] == 4'd15)
                        cls = CLS_UNDEF;              // d/n/m
                end
                endcase
            end else begin
                cls = CLS_UNDEF;
            end
        end
        endcase
    end

    // =========================================================================
    // Main FSM.
    //
    // Bus protocol: request signals are registered in the *_REQ states and are
    // high for exactly one clock; the single-cycle slaves return rvalid/rdata/
    // error on the following clock, which the *_W states sample.
    // =========================================================================
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state        <= S_RST_SP;
            m_req        <= 1'b0;
            m_addr       <= 32'd0;
            m_we         <= 1'b0;
            m_wdata      <= 32'd0;
            m_strb       <= 4'b0000;
            itstate      <= 8'd0;
            n_flag       <= 1'b0;
            z_flag       <= 1'b0;
            c_flag       <= 1'b0;
            v_flag       <= 1'b0;
            q_flag       <= 1'b0;
            halt_cause_r <= HALT_NONE;
            epc_r        <= 32'd0;
            ir_r         <= 16'd0;
            ir2_r        <= 16'd0;
            bt_addr      <= 32'd0;
            bt_i         <= 5'd0;
            bt_cur_reg   <= 4'd0;
            bt_count     <= 5'd0;
            bt_wb_val    <= 32'd0;
            excl_valid   <= 1'b0;      // step 16: monitor starts Open
            excl_tag     <= 30'd0;
            // Simulation convenience: clear the register file (real hardware
            // leaves R0-R12 UNKNOWN; R13/R15 come from the vector fetch).
            for (bi = 0; bi < 16; bi = bi + 1)
                regs[bi] <= 32'd0;
            was32_r <= 1'b0;
        end else begin
            case (state)
            // ---- reset: architectural vector fetch ----
            S_RST_SP: begin
                m_req  <= 1'b1;
                m_addr <= 32'h0000_0000;
                m_we   <= 1'b0;
                m_strb <= 4'b0000;
                state  <= S_RST_SP_W;
            end
            S_RST_SP_W: begin
                m_req <= 1'b0;
                if (m_rvalid) begin
                    if (m_error) begin
                        halt_cause_r <= HALT_BUSERR;
                        state <= S_HALT;
                    end else begin
                        regs[13] <= m_rdata;       // initial MSP
                        state    <= S_RST_PC;
                    end
                end
            end
            S_RST_PC: begin
                m_req  <= 1'b1;
                m_addr <= 32'h0000_0004;
                m_we   <= 1'b0;
                m_strb <= 4'b0000;
                state  <= S_RST_PC_W;
            end
            S_RST_PC_W: begin
                m_req <= 1'b0;
                if (m_rvalid) begin
                    if (m_error) begin
                        halt_cause_r <= HALT_BUSERR;
                        state <= S_HALT;
                    end else begin
                        regs[15] <= {m_rdata[31:1], 1'b0}; // reset vector, bit0 masked
                        state    <= S_FETCH;
                    end
                end
            end
            // ---- fetch ----
            // was32: the instruction just executed was 32 bits, so regs[15]
            // still points at its SECOND halfword (epc_prev+2) and the next
            // instruction lives at regs[15]+2.  Advance and fetch there.
            S_FETCH: begin
                m_req  <= 1'b1;
                m_addr <= was32 ? regs[15] + 32'd2 : regs[15];
                m_we   <= 1'b0;
                m_strb <= 4'b0000;
                epc_r  <= was32 ? regs[15] + 32'd2 : regs[15];
                if (was32)
                    regs[15] <= regs[15] + 32'd2;
                state  <= S_FETCH_W;
            end
            S_FETCH_W: begin
                m_req <= 1'b0;
                if (m_rvalid) begin
                    if (m_error) begin
                        halt_cause_r <= HALT_BUSERR;
                        state <= S_HALT;
                    end else begin
                        // Halfword lane select: the ROM returns the whole
                        // word containing m_addr; a halfword at an address
                        // with bit[1]==1 lives in the upper half.
                        ir_r    <= fetch_hw;
                        regs[15] <= regs[15] + 32'd2;  // epc+2 during execute
                        // 32-bit instruction: fetch the second halfword next
                        // (at epc+2). regs[15] is NOT advanced again, so the
                        // execute-time PC view stays epc+2 (PC-read = epc+4).
                        // was32 tells the NEXT S_FETCH to skip the halfword
                        // already captured in ir2 (unless PC is redirected).
                        was32_r <= fetch_is32;
                        state   <= fetch_is32 ? S_FETCH2 : S_DEC;
                    end
                end
            end
            // ---- 32-bit instruction: second halfword fetch ----
            S_FETCH2: begin
                m_req  <= 1'b1;
                m_addr <= regs[15];               // epc+2 = second halfword
                m_we   <= 1'b0;
                m_strb <= 4'b0000;
                state  <= S_FETCH2_W;
            end
            S_FETCH2_W: begin
                m_req <= 1'b0;
                if (m_rvalid) begin
                    if (m_error) begin
                        halt_cause_r <= HALT_BUSERR;
                        state <= S_HALT;
                    end else begin
                        ir2_r <= fetch_hw;
                        state <= S_DEC;           // regs[15] unchanged (epc+2)
                    end
                end
            end
            // ---- decode dispatch ----
            S_DEC: begin
                // Step 16: uniform IT-slot gating (A7.3.3 / A4.2.1): every
                // allocated instruction decoded inside an IT block (not the
                // IT itself — IT-inside-IT is UNDEF'd by the decoder) is
                // conditional on IT[7:4]; ITSTATE advances whether the slot
                // executes or is skipped, and a skipped slot has no effect
                // at all — no transfer, no writeback, no halt.  UNDEF'd
                // encodings are not instructions the conditional-execution
                // model covers, so they keep halting unconditionally.
                // S_EXEC carries the same rule for the ALU/branch/hint
                // classes, which dispatch through it — so both the advance
                // and the skip here must exclude CLS_ALU: a skipped ALU
                // slot has to reach S_EXEC, which advances ITSTATE whether
                // the slot executes or not (skipping it here would freeze
                // the block, and advancing it here would advance twice).
                if (in_it && !d_it_en && (cls != CLS_ALU))
                    itstate <= (itstate[2:0] == 3'd0) ? 8'd0
                                                      : {itstate[7:5], itstate[4:0] << 1};
                if (in_it && !d_it_en && !cond_pass &&
                    (cls != CLS_UNDEF) && (cls != CLS_ALU)) begin
                    state <= S_FETCH;      // skipped IT slot: no effect
                end else begin
                    case (cls)
                    CLS_ALU: state <= S_EXEC;
                    CLS_LDR: state <= S_LDR_REQ;
                    CLS_STR: state <= S_STR_REQ;
                    CLS_BT: begin
                        bt_count <= popcount5(d_bt_list);
                        bt_i     <= 5'd0;
                        case (d_bt_mode)
                        2'd0: begin
                            // PUSH: SP pre-decrements; stores run up from there
                            bt_addr   <= regs[13] - {25'd0, popcount5(d_bt_list), 2'b00};
                            bt_wb_val <= regs[13] - {25'd0, popcount5(d_bt_list), 2'b00};
                        end
                        2'd1: begin
                            // POP: SP updated first; loads run up from the old SP
                            bt_addr  <= regs[13];
                            regs[13] <= regs[13] + {25'd0, popcount5(d_bt_list), 2'b00};
                        end
                        default: begin
                            // STM / LDM (T1 and T2): IA transfers start at the
                            // base value and write back base + 4*count; DB
                            // (STMDB/LDMDB .W, T2 only) transfers start 4*count
                            // below the base and write back base - 4*count.
                            bt_addr   <= d_bt_db
                                         ? (regs[d_bt_base]
                                            - {25'd0, popcount5(d_bt_list), 2'b00})
                                         :  regs[d_bt_base];
                            bt_wb_val <= d_bt_db
                                         ? (regs[d_bt_base]
                                            - {25'd0, popcount5(d_bt_list), 2'b00})
                                         : (regs[d_bt_base]
                                            + {25'd0, popcount5(d_bt_list), 2'b00});
                        end
                        endcase
                        state <= S_BT_REQ;
                    end
                    CLS_HALT: begin
                        halt_cause_r <= d_halt_cause;
                        state <= S_HALT;
                    end
                    default: begin // CLS_UNDEF
                        halt_cause_r <= HALT_UNDEF;
                        state <= S_HALT;
                    end
                    endcase
                end
            end
            // ---- single-cycle execute ----
            S_EXEC: begin : exec_state
                reg [3:0] nxt;
                nxt = S_FETCH;
                // ITAdvance for every non-IT instruction decoded in a block
                // (executed or not — the block must always progress).
                if (in_it && !d_it_en)
                    itstate <= (itstate[2:0] == 3'd0) ? 8'd0
                                                      : {itstate[7:5], itstate[4:0] << 1};
                if (cond_pass) begin
                    if (d_clr_excl)
                        excl_valid <= 1'b0;   // CLREX: ClearExclusiveLocal
                    if (d_it_en) begin
                        itstate <= ir[7:0];       // ITSTATE <= firstcond:mask
                    end else if (!d_nop && (d_br_kind != 3'd0)) begin
                        if (d_br_taken) begin
                            // PC redirected: the new stream is a fresh
                            // sequence, so drop the 32-bit skip flag.
                            was32_r <= 1'b0;
                            case (d_br_kind)
                            3'd1, 3'd2, 3'd3:
                                regs[15] <= d_br_target;
                            3'd4: begin
                                // BX: BXWritePC
                                if (d_br_target[0])
                                    regs[15] <= {d_br_target[31:1], 1'b0};
                                else begin
                                    halt_cause_r <= HALT_PCFAULT;
                                    nxt = S_HALT;
                                end
                            end
                            3'd5: begin
                                // BLX: LR = (epc+2)|1, then BXWritePC
                                regs[14] <= regs[15] | 32'd1;
                                if (d_br_target[0])
                                    regs[15] <= {d_br_target[31:1], 1'b0};
                                else begin
                                    halt_cause_r <= HALT_PCFAULT;
                                    nxt = S_HALT;
                                end
                            end
                            3'd6: begin
                                // BL .W (32-bit): LR = (branch base)|1 with
                                // branch base = epc+4 = regs[15]+2 (regs[15]
                                // holds epc+2 during execute), then branch.
                                regs[14] <= (regs[15] + 32'd2) | 32'd1;
                                regs[15] <= d_br_target;
                            end
                            default: begin
                                // Unreachable for allocated d_br_kind values.
                                regs[15] <= d_br_target;
                            end
                            endcase
                        end
                    end else begin
                        if (d_wr_en) begin
                            if (d_pc_write) begin
                                regs[15] <= {exec_result[31:1], 1'b0}; // ALUWritePC
                                was32_r <= 1'b0;   // PC redirected
                            end else begin
                                regs[d_rd] <= exec_result;
                                // UMULL/SMULL write the pair: RdHi gets the
                                // upper product word (dHi != dLo is UNDEF'd
                                // at decode, so the writes never collide).
                                if (d_mul_mode == 3'd3 || d_mul_mode == 3'd6)
                                    regs[d_mul_rdhi] <=
                                        (d_mul_mode == 3'd6) ? smul_prod64[63:32]
                                                             : mul_prod64[63:32];
                            end
                        end
                        if (d_setflags && !d_pc_write) begin
                            if (d_wN) n_flag <= exec_result[31];
                            if (d_wZ) z_flag <= (exec_result == 32'd0);
                            // Logical / MOV / MVN / TST / TEQ take C from the
                            // modified-immediate expansion; arithmetic takes
                            // the ALU carry-out.
                            if (d_wC) c_flag <= d_c_exp ? mi_carry : alu_carry;
                            if (d_wV) v_flag <= alu_ovf;
                        end
                        // SSAT/USAT saturation sets the sticky APSR.Q (step
                        // 13).  Q is only cleared by reset or MSR (phase 8).
                        if (d_sat_en && sat_flag)
                            q_flag <= 1'b1;
                    end
                end
                state <= nxt;
            end : exec_state
            // ---- load ----
            S_LDR_REQ: begin
                m_req  <= 1'b1;
                m_addr <= ls_addr;
                m_we   <= 1'b0;
                m_strb <= 4'b0000;
                state  <= S_LDR_W;
            end
            S_LDR_W: begin
                m_req <= 1'b0;
                if (m_rvalid) begin
                    if (m_error) begin
                        halt_cause_r <= HALT_BUSERR;
                        state <= S_HALT;
                    end else if (d_ls_rt == 4'd15) begin
                        // LoadWritePC (e.g. LDR literal into PC)
                        if (ld_ext[0]) begin
                            regs[15] <= {ld_ext[31:1], 1'b0};
                            was32_r  <= 1'b0;      // PC redirected
                            state    <= S_FETCH;
                        end
                        else begin
                            halt_cause_r <= HALT_PCFAULT;
                            state <= S_HALT;
                        end
                    end else begin
                        regs[d_ls_rt] <= ld_ext;
                        // step 16: SetExclusiveMonitors() — tag the word
                        // block the exclusive load landed in.
                        if (d_ls_excl) begin
                            excl_valid <= 1'b1;
                            excl_tag   <= ls_addr[31:2];
                        end
                        // T3/T4 writeback: Rn <= offset_addr.  The decoder
                        // UNDEFs wback && Rn==Rt, so the two writes never
                        // target the same register.
                        if (d_ls_wb)
                            regs[rd_a] <= ls_wbval;
                        state <= S_FETCH;
                    end
                end
            end
            // ---- store ----
            // Byte-lane convention (§A3.3 / AMBA): the stored value must be
            // presented on the wdata lanes selected by m_strb, i.e. a byte
            // store to lane L drives wdata[8*L +: 8] and a halfword store
            // to lane 2 drives wdata[31:16].
            S_STR_REQ: begin
                // step 16: A3.4.1 resets the local monitor to Open on every
                // Store-Exclusive attempt, pass or fail, so the tag dies
                // here regardless of the outcome below.
                if (d_ls_excl)
                    excl_valid <= 1'b0;
                if (d_ls_excl && !excl_hit) begin
                    // Monitor miss or Open: the store does not take place,
                    // status value 1 is returned and no bus access happens.
                    // (m_req is already low outside the _REQ states; driving
                    // it explicitly keeps the no-access intent unambiguous.)
                    m_req      <= 1'b0;
                    regs[rd_b] <= 32'd1;
                    state      <= S_FETCH;
                end else begin
                    m_req  <= 1'b1;
                    m_addr <= ls_addr;
                    m_we   <= 1'b1;
                    case (d_ls_size)
                        2'b00: begin                    // word
                            m_wdata <= rc_data;
                            m_strb  <= 4'b1111;
                        end
                        2'b01: begin                    // halfword
                            m_wdata <= ls_addr[1] ? {rc_data[15:0], 16'd0}
                                                  : {16'd0, rc_data[15:0]};
                            m_strb  <= ls_addr[1] ? 4'b1100 : 4'b0011;
                        end
                        default: begin                  // byte
                            case (ls_addr[1:0])
                                2'd0: m_wdata <= {24'd0, rc_data[7:0]};
                                2'd1: m_wdata <= {16'd0, rc_data[7:0], 8'd0};
                                2'd2: m_wdata <= {8'd0,  rc_data[7:0], 16'd0};
                                default: m_wdata <= {rc_data[7:0], 24'd0};
                            endcase
                            m_strb <= 4'b0001 << ls_addr[1:0];
                        end
                    endcase
                    state <= S_STR_W;
                end
            end
            S_STR_W: begin
                m_req <= 1'b0;
                if (m_rvalid) begin
                    if (m_error) begin
                        halt_cause_r <= HALT_BUSERR;
                        state <= S_HALT;
                    end else begin
                        // step 16: ExclusiveMonitorsPass() held — the store
                        // took place, so the status value is 0.
                        if (d_ls_excl)
                            regs[rd_b] <= 32'd0;
                        // T3/T4 writeback: Rn <= offset_addr (post-indexed
                        // stores write back after the base-address store).
                        if (d_ls_wb)
                            regs[rd_a] <= ls_wbval;
                        state <= S_FETCH;
                    end
                end
            end
            // ---- block transfer ----
            S_BT_REQ: begin
                // next set list bit >= bt_i
                found  = 1'b0;
                next_b = 5'd16;
                for (bi = 0; bi < 16; bi = bi + 1) begin
                    if (!found && (bi >= bt_i) && d_bt_list[bi]) begin
                        next_b = bi[4:0];
                        found  = 1'b1;
                    end
                end
                if (found) begin
                    m_req      <= 1'b1;
                    m_addr     <= bt_addr;
                    m_we       <= d_bt_store;
                    m_wdata    <= d_bt_store ? regs[next_b] : 32'd0;
                    m_strb     <= 4'b1111;
                    bt_cur_reg <= next_b[3:0];
                    bt_addr    <= bt_addr + 32'd4;
                    bt_i       <= next_b + 5'd1;
                    state      <= S_BT_W;
                end else begin
                    m_req <= 1'b0;
                    state <= S_BT_WB;
                end
            end
            S_BT_W: begin
                m_req <= 1'b0;
                if (m_rvalid) begin
                    if (m_error) begin
                        halt_cause_r <= HALT_BUSERR;
                        state <= S_HALT;
                    end else if (!d_bt_store && (bt_cur_reg == 4'd15)) begin
                        // LoadWritePC (POP/LDM with PC in the list)
                        if (m_rdata[0]) begin
                            regs[15] <= {m_rdata[31:1], 1'b0};
                            was32_r  <= 1'b0;      // PC redirected
                            state    <= S_BT_WB;   // PC is the last list bit
                        end else begin
                            halt_cause_r <= HALT_PCFAULT;
                            state <= S_HALT;
                        end
                    end else begin
                        if (!d_bt_store)
                            regs[bt_cur_reg] <= m_rdata;
                        state <= S_BT_REQ;
                    end
                end
            end
            S_BT_WB: begin
                if (d_bt_wb)
                    regs[d_bt_base] <= bt_wb_val;
                state <= S_FETCH;
            end
            // ---- halt ----
            S_HALT: begin
                m_req <= 1'b0;
            end
            default: state <= S_HALT;
            endcase
        end
    end

    // =========================================================================
    // Outputs.
    // =========================================================================
    assign halted     = (state == S_HALT);
    assign halt_cause = halt_cause_r;
    assign dbg_pc     = epc_r;
    assign dbg_ir     = ir_r;
    assign dbg_state  = state[3:0];   // transient S_FETCH2/W alias; debug only

endmodule