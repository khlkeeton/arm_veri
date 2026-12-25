// =============================================================================
// arm_alu.v
//
// ARMv7-M ALU: barrel shifter + adder/logic core with carry/overflow
// generation, following the pseudocode semantics of DDI0403E.e §A2.2
// (AddWithCarry, shift helpers) and §A7.4 (shifts applied to a register).
//
// operand2 is shifted before use; operand1 is used unshifted.
// carry_in is the CPSR Carry Flag (used by ADC/SBC/RRX and passed through
// when a shift amount is zero).
//
// alu_op encoding:
//   0 AND   1 EOR   2 SUB   3 RSB   4 ADD   5 ADC   6 SBC   7 ORR   8 BIC
//   9 ORN  (Rd = Rn | ~Rm_shifted; needed by ORN (register) T2 / MVN T3)
//
// Carry/overflow outputs follow the spec rules:
//   * logical ops (AND/EOR/ORR/BIC): carry_out = shifter carry
//   * ADD/ADC: carry_out = unsigned sum carry-out
//   * SUB/SBC/RSB: computed as AddWithCarry(x, NOT(y), carry_in); carry_out
//     is the NOT-borrow flag (spec §A2.2)
//   * overflow: signed overflow of the corresponding add/subtract
// =============================================================================
`timescale 1ns / 1ps
`default_nettype none

module arm_alu (
    input  wire [31:0] operand1,
    input  wire [31:0] operand2,
    input  wire [1:0]  shift_type,   // 00 LSL, 01 LSR, 10 ASR, 11 ROR/RRX
    input  wire [4:0]  shift_imm,    // immediate shift amount (encoded per §A7.4.1)
    input  wire [31:0] shift_reg,    // register shift amount (use_reg=1)
    input  wire        use_reg,      // 1: shift amount from shift_reg
    input  wire        carry_in,     // CPSR.C
    input  wire [3:0]  alu_op,
    output wire [31:0] result,
    output wire        carry_out,
    output wire        overflow
);

    localparam ALU_AND = 4'd0;
    localparam ALU_EOR = 4'd1;
    localparam ALU_SUB = 4'd2;
    localparam ALU_RSB = 4'd3;
    localparam ALU_ADD = 4'd4;
    localparam ALU_ADC = 4'd5;
    localparam ALU_SBC = 4'd6;
    localparam ALU_ORR = 4'd7;
    localparam ALU_BIC = 4'd8;
    localparam ALU_ORN = 4'd9;

    // ---- shifter -----------------------------------------------------------
    wire [31:0] op2_shifted;
    wire        shifter_carry;

    arm_shifter u_shifter (
        .data      (operand2),
        .stype     (shift_type),
        .simm      (shift_imm),
        .sreg      (shift_reg),
        .use_reg   (use_reg),
        .carry_in  (carry_in),
        .q         (op2_shifted),
        .carry_out (shifter_carry)
    );

    // ---- adder path ---------------------------------------------------------
    // All arithmetic ops reduce to AddWithCarry(a, b, cin):
    //   ADD: a=op1,        b=op2s,     cin=0
    //   ADC: a=op1,        b=op2s,     cin=C
    //   SUB: a=op1,        b=~op2s,    cin=1
    //   SBC: a=op1,        b=~op2s,    cin=C
    //   RSB: a=op2s,       b=~op1,     cin=1
    wire        is_rsb = (alu_op == ALU_RSB);
    wire        is_add = (alu_op == ALU_ADD) || (alu_op == ALU_ADC);
    wire        is_sub = (alu_op == ALU_SUB) || (alu_op == ALU_SBC) || is_rsb;

    wire [31:0] add_a = is_rsb ? op2_shifted : operand1;
    wire [31:0] add_b = is_add ? op2_shifted :
                        is_rsb ? ~operand1   : ~op2_shifted;
    // ADD: cin=0; ADC: cin=C; SUB/RSB: cin=1; SBC: cin=C.
    wire        add_cin = (alu_op == ALU_ADC) || (alu_op == ALU_SBC) ? carry_in :
                          (alu_op == ALU_SUB) || is_rsb              ? 1'b1     :
                                                                       1'b0;

    wire [32:0] unsigned_sum = {1'b0, add_a} + {1'b0, add_b} + {32'd0, add_cin};
    // Signed sum: sign-extend both operands to 33 bits. The mathematical sum
    // is in [-2^32, 2^32-1], which fits exactly in 33-bit signed.
    wire [32:0] signed_sum   = {add_a[31], add_a} + {add_b[31], add_b}
                             + {32'd0, add_cin};

    wire        arith_carry    = unsigned_sum[32];
    // overflow = (SInt(result) != signed_sum): the 33-bit signed sum does not
    // fit in 32 bits iff its top two bits differ.
    wire        arith_overflow = signed_sum[32] ^ signed_sum[31];

    // ---- logic path ---------------------------------------------------------
    wire [31:0] logic_result =
        (alu_op == ALU_AND) ? (operand1 & op2_shifted) :
        (alu_op == ALU_EOR) ? (operand1 ^ op2_shifted) :
        (alu_op == ALU_ORR) ? (operand1 | op2_shifted) :
        (alu_op == ALU_BIC) ? (operand1 & ~op2_shifted) :
                              (operand1 | ~op2_shifted);   // ORN

    // ---- output mux ----------------------------------------------------------
    assign result = is_add || is_sub ? unsigned_sum[31:0] : logic_result;

    assign carry_out = is_add || is_sub ? arith_carry : shifter_carry;

    assign overflow = is_add || is_sub ? arith_overflow : 1'b0;

endmodule

`default_nettype wire