// =============================================================================
// arm_shifter.v
//
// Barrel shifter for the ARMv7-M datapath.
//
// Implements Shift_C() from the Armv7-M Architecture Reference Manual
// (DDI0403E.e) §A7.4.2 and the underlying LSL_C / LSR_C / ASR_C / ROR_C /
// RRX_C helpers from §A2.2, including the DecodeImmShift() rules for
// immediate shift amounts.
//
// Shift type encoding (stype), per §A7.4.1:
//   2'b00 : LSL
//   2'b01 : LSR
//   2'b10 : ASR
//   2'b11 : ROR — in immediate mode, simm==0 selects RRX instead
//
// Amount sources:
//   use_reg = 0 : immediate amount decoded from (stype, simm):
//                 LSL: n = simm            (0..31; n==0 => passthrough)
//                 LSR: n = simm==0 ? 32 : simm
//                 ASR: n = simm==0 ? 32 : simm
//                 ROR: simm==0 ? RRX : n = simm (1..31)
//   use_reg = 1 : register amount, the full 32-bit value on sreg
//                 (may be 0..2^32-1; values >= 32 follow the Shift_C rules:
//                  LSL n>=33 => (0, C=0), n==32 => (0, C=x[0]);
//                  LSR n>32 => (0, C=0), n==32 => (0, C=x[31]);
//                  ASR n>=32 => (sign fill, C=x[31]);
//                  ROR m = n mod 32).
//
// carry_in is the CPSR Carry Flag; it is used by RRX and passed through
// unchanged when the effective amount is 0 (Shift_C amount==0 rule).
// =============================================================================
`timescale 1ns / 1ps
`default_nettype none

module arm_shifter (
    input  wire [31:0] data,
    input  wire [1:0]  stype,
    input  wire [4:0]  simm,
    input  wire [31:0] sreg,
    input  wire        use_reg,
    input  wire        carry_in,
    output wire [31:0] q,
    output wire        carry_out
);

    // ---- amount decode -----------------------------------------------------
    wire        is_rrx  = ~use_reg && (stype == 2'b11) && (simm == 5'd0);
    wire        is_lsr  = (stype == 2'b01);
    wire        is_asr  = (stype == 2'b10);

    // Immediate amount, 0..32. (LSR/ASR with simm==0 mean 32; LSL/ROR use
    // simm directly; RRX handled separately.)
    wire [5:0]  amt_imm = (is_lsr || is_asr) ?
                          ((simm == 5'd0) ? 6'd32 : {1'b0, simm}) :
                          {1'b0, simm};

    // Register-amount qualifiers.
    wire        reg_zero = (sreg == 32'd0);
    wire        reg_ge32 = |sreg[31:5];          // sreg >= 32
    wire        reg_eq32 = (sreg == 32'd32);
    wire [4:0]  reg_m5   = sreg[4:0];            // sreg mod 32 (for 0..31 use)

    // ---- helpers -----------------------------------------------------------
    function [31:0] asr_shift(input [31:0] x, input [4:0] n);
        // arithmetic right shift by n (1..31); n==0 returns x unchanged
        begin
            if (n == 5'd0)
                asr_shift = x;
            else
                asr_shift = (x >> n) | ({32{x[31]}} << (32 - n));
        end
    endfunction

    function [31:0] ror_shift(input [31:0] x, input [4:0] m);
        // rotate right by m (1..31); m==0 returns x unchanged
        begin
            if (m == 5'd0)
                ror_shift = x;
            else
                ror_shift = (x >> m) | (x << (32 - m));
        end
    endfunction

    // ---- shift core ---------------------------------------------------------
    reg [31:0] q_r;
    reg        c_r;

    always @* begin
        // Default: effective amount 0 => (value, carry_in) passthrough
        // (Shift_C, amount == 0 rule).
        q_r = data;
        c_r = carry_in;

        if (is_rrx) begin
            // RRX_C: result = carry_in : data[31:1]; carry = data[0]
            q_r = {carry_in, data[31:1]};
            c_r = data[0];
        end
        else if (use_reg) begin
            if (!reg_zero) begin
                case (stype)
                    2'b00: begin // LSL
                        if (reg_eq32)      begin q_r = 32'd0;          c_r = data[0];  end
                        else if (reg_ge32) begin q_r = 32'd0;          c_r = 1'b0;     end
                        else               begin q_r = data << reg_m5;
                                             c_r = data[32 - reg_m5];  end
                    end
                    2'b01: begin // LSR
                        if (reg_eq32)      begin q_r = 32'd0;          c_r = data[31]; end
                        else if (reg_ge32) begin q_r = 32'd0;          c_r = 1'b0;     end
                        else               begin q_r = data >> reg_m5;
                                             c_r = data[reg_m5 - 5'd1]; end
                    end
                    2'b10: begin // ASR
                        if (reg_ge32)      begin q_r = {32{data[31]}}; c_r = data[31]; end
                        else               begin q_r = asr_shift(data, reg_m5);
                                             c_r = data[reg_m5 - 5'd1]; end
                    end
                    default: begin // 2'b11 ROR (register mode: never RRX)
                        if (reg_m5 == 5'd0) begin // sreg == 32, 64, ...
                            q_r = data;
                            c_r = data[31];
                        end
                        else begin
                            q_r = ror_shift(data, reg_m5);
                            c_r = q_r[31];
                        end
                    end
                endcase
            end
        end
        else begin
            if (amt_imm != 6'd0) begin
                case (stype)
                    2'b00: begin // LSL, n = 1..31
                        q_r = data << amt_imm[4:0];
                        c_r = data[32 - amt_imm[4:0]];
                    end
                    2'b01: begin // LSR, n = 1..32
                        if (amt_imm == 6'd32) begin
                            q_r = 32'd0;
                            c_r = data[31];
                        end
                        else begin
                            q_r = data >> amt_imm[4:0];
                            c_r = data[amt_imm[4:0] - 5'd1];
                        end
                    end
                    2'b10: begin // ASR, n = 1..32
                        if (amt_imm == 6'd32) begin
                            q_r = {32{data[31]}};
                            c_r = data[31];
                        end
                        else begin
                            q_r = asr_shift(data, amt_imm[4:0]);
                            c_r = data[amt_imm[4:0] - 5'd1];
                        end
                    end
                    default: begin // ROR, n = 1..31
                        q_r = ror_shift(data, amt_imm[4:0]);
                        c_r = q_r[31];
                    end
                endcase
            end
        end
    end

    assign q         = q_r;
    assign carry_out = c_r;

endmodule

`default_nettype wire