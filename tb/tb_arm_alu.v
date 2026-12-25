// =============================================================================
// tb_arm_alu.v — self-checking testbench for arm_alu + arm_shifter
//
// The reference model is a direct transcription of the pseudocode in
// DDI0403E.e:
//   * DecodeImmShift / Shift_C  (§A7.4.2)
//   * LSL_C / LSR_C / ASR_C / ROR_C / RRX_C (§A2.2)
//   * AddWithCarry              (§A2.2)
// It is deliberately written in a different style from the RTL (bit loops and
// 34-bit signed sums) so shared-structure bugs are unlikely.
//
// Coverage:
//   1. Directed shifter tests: every shift type x edge amounts x data
//      patterns, immediate and register mode.
//   2. Directed ALU tests: every alu_op x operand edge cases x carry_in.
//   3. Constrained-random tests over the full input space.
// =============================================================================
`timescale 1ns / 1ps
`default_nettype none

module tb_arm_alu;

    // ---- DUT signals --------------------------------------------------------
    reg  [31:0] operand1;
    reg  [31:0] operand2;
    reg  [1:0]  shift_type;
    reg  [4:0]  shift_imm;
    reg  [31:0] shift_reg;
    reg         use_reg;
    reg         carry_in;
    reg  [3:0]  alu_op;
    wire [31:0] result;
    wire        carry_out;
    wire        overflow;

    arm_alu dut (
        .operand1   (operand1),
        .operand2   (operand2),
        .shift_type (shift_type),
        .shift_imm  (shift_imm),
        .shift_reg  (shift_reg),
        .use_reg    (use_reg),
        .carry_in   (carry_in),
        .alu_op     (alu_op),
        .result     (result),
        .carry_out  (carry_out),
        .overflow   (overflow)
    );

    // ---- ALU op encodings (must match rtl/arm_alu.v) ------------------------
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

    integer errors  = 0;
    integer checks  = 0;
    reg     done    = 1'b0;

    // ---- reference model: Shift_C (§A7.4.2, §A2.2) ---------------------------
    // Returns {carry_out, result}.
    function [32:0] ref_shift_c(input [31:0] value,
                                input [1:0]  stype_in,
                                input [4:0]  simm_in,
                                input [31:0] sreg_in,
                                input        use_reg_in,
                                input        carry_in);
        reg [2:0]  etype;    // 0 LSL, 1 LSR, 2 ASR, 3 ROR, 4 RRX
        reg [31:0] amount;
        reg [4:0]  m5;
        reg [31:0] res;
        reg        cout;
        integer    i;
        begin
            // DecodeImmShift (§A7.4.2)
            if (use_reg_in) begin
                etype  = (stype_in == 2'b11) ? 3'd3 : {1'b0, stype_in};
                amount = sreg_in;
            end
            else begin
                etype = {1'b0, stype_in};
                case (stype_in)
                    2'b01, 2'b10:
                        amount = (simm_in == 5'd0) ? 32'd32 : {27'd0, simm_in};
                    2'b11:
                        if (simm_in == 5'd0) begin
                            etype  = 3'd4;          // RRX
                            amount = 32'd1;
                        end
                        else begin
                            amount = {27'd0, simm_in};
                        end
                    default:       // 2'b00 LSL
                        amount = {27'd0, simm_in};
                endcase
            end

            if (etype == 3'd4) begin
                // RRX_C: result = carry_in : value[31:1]; carry = value[0]
                res  = {carry_in, value[31:1]};
                cout = value[0];
            end
            else if (amount == 32'd0) begin
                // Shift_C amount==0 rule: (value, carry_in)
                res  = value;
                cout = carry_in;
            end
            else begin
                case (etype)
                    3'd0: begin // LSL_C: extended = value : Zeros(amount)
                        // NOTE: if/else (not ternary) so the non-selected
                        // branch's out-of-range bit-select is never evaluated.
                        res = 32'd0;
                        for (i = 0; i < 32; i = i + 1) begin
                            if (i >= amount) res[i] = value[i - amount];
                            else             res[i] = 1'b0;
                        end
                        // carry = extended<32> of (value : Zeros(amount))
                        if (amount > 32'd32) cout = 1'b0;
                        else                 cout = value[32'd32 - amount];
                    end
                    3'd1: begin // LSR_C: extended = ZeroExtend(value, amount+32)
                        res = 32'd0;
                        for (i = 0; i < 32; i = i + 1) begin
                            if (amount <= (32'd31 - i))
                                res[i] = value[i + amount];
                            else
                                res[i] = 1'b0;
                        end
                        if (amount > 32'd32) cout = 1'b0;
                        else                 cout = value[amount - 32'd1];
                    end
                    3'd2: begin // ASR_C: extended = SignExtend(value, amount+32)
                        res = 32'd0;
                        for (i = 0; i < 32; i = i + 1) begin
                            if (amount >= (32'd32 - i))
                                res[i] = value[31];
                            else
                                res[i] = value[i + amount];
                        end
                        if (amount > 32'd32) cout = value[31];
                        else                 cout = value[amount - 32'd1];
                    end
                    default: begin // ROR_C: m = amount mod 32
                        m5 = amount[4:0];
                        if (m5 == 5'd0) begin
                            res  = value;
                            cout = value[31];
                        end
                        else begin
                            res = 32'd0;
                            for (i = 0; i < 32; i = i + 1) begin
                                if (i + m5 >= 32)
                                    res[i] = value[i + m5 - 32];
                                else
                                    res[i] = value[i + m5];
                            end
                            cout = res[31];
                        end
                    end
                endcase
            end
            ref_shift_c = {cout, res};
        end
    endfunction

    // ---- reference model: AddWithCarry (§A2.2) --------------------------------
    // Returns {overflow, carry_out, result} = 34 bits.
    function [33:0] ref_awc(input [31:0] x, input [31:0] y, input c);
        reg [32:0] usum;
        reg [33:0] ssum;
        reg [31:0] res;
        begin
            usum = {1'b0, x} + {1'b0, y} + {32'd0, c};
            // 34-bit signed sums: true range [-2^32, 2^32-1] always fits.
            ssum = {{2{x[31]}}, x} + {{2{y[31]}}, y} + {33'd0, c};
            res  = usum[31:0];
            // overflow = (SInt(res) != signed_sum)
            ref_awc = {({res[31], res[31], res} !== ssum), usum[32], res};
        end
    endfunction

    // ---- reference model: full ALU -------------------------------------------
    // Sets ref_result / ref_carry / ref_ovf from the ALU op and the already
    // shifted operand2 (op2s) plus the shifter carry (sh_carry).
    reg [31:0] ref_result;
    reg        ref_carry;
    reg        ref_ovf;

    function is_arith_op(input [3:0] op);
        begin
            is_arith_op = (op == ALU_ADD) || (op == ALU_ADC) || (op == ALU_SUB) ||
                          (op == ALU_SBC) || (op == ALU_RSB);
        end
    endfunction

    task ref_alu(input [31:0] a, input [31:0] op2s, input sh_carry);
        reg [33:0] awc;
        begin
            case (alu_op)
                ALU_AND: begin ref_result = a & op2s;      ref_carry = sh_carry; ref_ovf = 1'b0; end
                ALU_EOR: begin ref_result = a ^ op2s;      ref_carry = sh_carry; ref_ovf = 1'b0; end
                ALU_ORR: begin ref_result = a | op2s;      ref_carry = sh_carry; ref_ovf = 1'b0; end
                ALU_BIC: begin ref_result = a & ~op2s;     ref_carry = sh_carry; ref_ovf = 1'b0; end
                ALU_ORN: begin ref_result = a | ~op2s;     ref_carry = sh_carry; ref_ovf = 1'b0; end
                ALU_ADD: begin
                    awc = ref_awc(a, op2s, 1'b0);
                    {ref_ovf, ref_carry, ref_result} = awc;
                end
                ALU_ADC: begin
                    awc = ref_awc(a, op2s, carry_in);
                    {ref_ovf, ref_carry, ref_result} = awc;
                end
                ALU_SUB: begin
                    awc = ref_awc(a, ~op2s, 1'b1);
                    {ref_ovf, ref_carry, ref_result} = awc;
                end
                ALU_SBC: begin
                    awc = ref_awc(a, ~op2s, carry_in);
                    {ref_ovf, ref_carry, ref_result} = awc;
                end
                ALU_RSB: begin
                    awc = ref_awc(op2s, ~a, 1'b1);
                    {ref_ovf, ref_carry, ref_result} = awc;
                end
                default: begin ref_result = 32'bx; ref_carry = 1'bx; ref_ovf = 1'bx; end
            endcase
        end
    endtask

    // ---- check task -----------------------------------------------------------
    task do_check(input [31:0] a, input [31:0] b,
                  input [1:0] st, input [4:0] si,
                  input [31:0] sr, input ur,
                  input c, input [3:0] op);
        reg [32:0] sh;
        begin
            operand1   = a;
            operand2   = b;
            shift_type = st;
            shift_imm  = si;
            shift_reg  = sr;
            use_reg    = ur;
            carry_in   = c;
            alu_op     = op;
            #1;
            checks = checks + 1;
            sh = ref_shift_c(b, st, si, sr, ur, c);
            ref_alu(a, sh[31:0], sh[32]);
            if (result !== ref_result || carry_out !== ref_carry ||
                (is_arith_op(op) && (overflow !== ref_ovf))) begin
                errors = errors + 1;
                $display("MISMATCH op=%0d a=%h b=%h st=%b si=%02h sr=%h ur=%b c=%b",
                         op, a, b, st, si, sr, ur, c);
                $display("  DUT: res=%h c=%b v=%b | REF: res=%h c=%b v=%b",
                         result, carry_out, overflow, ref_result, ref_carry, ref_ovf);
                if (errors > 20) begin
                    $display("too many errors, aborting");
                    errors = 1000;
                end
            end
        end
    endtask
    // ---------------- hand-computed spot checks -------------------------------
    // These guard against systematic errors in the reference model itself:
    // every expected value below was computed by hand from the spec rules.
    task spot(input [31:0] a, input [31:0] b,
              input [1:0] st, input [4:0] si,
              input [31:0] sr, input ur, input c, input [3:0] op,
              input [31:0] exp_res, input exp_c, input exp_v);
        begin
            operand1   = a;
            operand2   = b;
            shift_type = st;
            shift_imm  = si;
            shift_reg  = sr;
            use_reg    = ur;
            carry_in   = c;
            alu_op     = op;
            #1;
            checks = checks + 1;
            if (result !== exp_res || carry_out !== exp_c ||
                (exp_v !== 1'bx && overflow !== exp_v)) begin
                errors = errors + 1;
                $display("SPOT MISMATCH op=%0d a=%h b=%h st=%b si=%02h sr=%h ur=%b c=%b",
                         op, a, b, st, si, sr, ur, c);
                $display("  DUT: res=%h c=%b v=%b | EXP: res=%h c=%b v=%b",
                         result, carry_out, overflow, exp_res, exp_c, exp_v);
            end
        end
    endtask

    // ---------------- main test ----------------
    reg [31:0] pats [0:7];
    reg [31:0] rvals [0:15];
    integer pi, qi, si, ri, oi, ci, k;

    initial begin : watchdog
        #5000000;
        if (!done) begin
            $display("TEST FAILED (timeout)");
            $finish;
        end
    end

    initial begin : main
        pats[0] = 32'h00000000;
        pats[1] = 32'h00000001;
        pats[2] = 32'h80000000;
        pats[3] = 32'hFFFFFFFF;
        pats[4] = 32'hDEADBEEF;
        pats[5] = 32'h12345678;
        pats[6] = 32'h0000FFFF;
        pats[7] = 32'h7FFFFFFF;

        rvals[0]  = 32'd0;
        rvals[1]  = 32'd1;
        rvals[2]  = 32'd2;
        rvals[3]  = 32'd3;
        rvals[4]  = 32'd5;
        rvals[5]  = 32'd15;
        rvals[6]  = 32'd16;
        rvals[7]  = 32'd30;
        rvals[8]  = 32'd31;
        rvals[9]  = 32'd32;
        rvals[10] = 32'd33;
        rvals[11] = 32'd63;
        rvals[12] = 32'd64;
        rvals[13] = 32'hFFFFFFE0;
        rvals[14] = 32'hFFFFFFFF;
        rvals[15] = 32'h80000000;

        // --- hand-computed spot checks (see task comment) ---
        // shifts
        spot(32'd0, 32'h00000001, 2'b00, 5'd31, 32'd0, 1'b0, 1'b0, ALU_ORR,
             32'h80000000, 1'b0, 1'bx);                          // LSL #31 of 1
        spot(32'd0, 32'h80000005, 2'b00, 5'd0, 32'd32, 1'b1, 1'b0, ALU_ORR,
             32'd0, 1'b1, 1'bx);                                  // reg LSL #32
        spot(32'd0, 32'h00000003, 2'b01, 5'd1, 32'd0, 1'b0, 1'b0, ALU_ORR,
             32'd1, 1'b1, 1'bx);                                  // LSR #1 of 3
        spot(32'd0, 32'h80000000, 2'b01, 5'd0, 32'd32, 1'b1, 1'b0, ALU_ORR,
             32'd0, 1'b1, 1'bx);                                  // reg LSR #32
        spot(32'd0, 32'h80000000, 2'b10, 5'd31, 32'd0, 1'b0, 1'b0, ALU_ORR,
             32'hFFFFFFFF, 1'b0, 1'bx);                           // ASR #31
        spot(32'd0, 32'h80000000, 2'b10, 5'd1, 32'd0, 1'b0, 1'b0, ALU_ORR,
             32'hC0000000, 1'b0, 1'bx);                           // ASR #1
        spot(32'd0, 32'h00000001, 2'b11, 5'd0, 32'd0, 1'b0, 1'b1, ALU_ORR,
             32'h80000000, 1'b1, 1'bx);                           // RRX with C=1
        spot(32'd0, 32'h00000001, 2'b11, 5'd1, 32'd0, 1'b0, 1'b0, ALU_ORR,
             32'h80000000, 1'b1, 1'bx);                           // ROR #1 of 1
        spot(32'd0, 32'hFFFFFFFF, 2'b00, 5'd0, 32'd33, 1'b1, 1'b0, ALU_ORR,
             32'd0, 1'b0, 1'bx);                                  // reg LSL #33
        spot(32'd0, 32'hFFFFFFFF, 2'b01, 5'd0, 32'd33, 1'b1, 1'b0, ALU_ORR,
             32'd0, 1'b0, 1'bx);                                  // reg LSR #33
        spot(32'd0, 32'h80000000, 2'b10, 5'd0, 32'd33, 1'b1, 1'b0, ALU_ORR,
             32'hFFFFFFFF, 1'b1, 1'bx);                           // reg ASR #33
        spot(32'd0, 32'h12345678, 2'b11, 5'd0, 32'd32, 1'b1, 1'b0, ALU_ORR,
             32'h12345678, 1'b0, 1'bx);                           // reg ROR #32 (m=0)
        spot(32'd0, 32'h00000001, 2'b11, 5'd0, 32'd33, 1'b1, 1'b0, ALU_ORR,
             32'h80000000, 1'b1, 1'bx);                           // reg ROR #33 (m=1)
        spot(32'd0, 32'h80000000, 2'b01, 5'd0, 32'd0, 1'b0, 1'b0, ALU_ORR,
             32'd0, 1'b1, 1'bx);                                  // imm LSR #0 == #32
        spot(32'd0, 32'h80000000, 2'b10, 5'd0, 32'd0, 1'b0, 1'b0, ALU_ORR,
             32'hFFFFFFFF, 1'b1, 1'bx);                           // imm ASR #0 == #32
        spot(32'd0, 32'h12345678, 2'b00, 5'd0, 32'd0, 1'b0, 1'b1, ALU_ORR,
             32'h12345678, 1'b1, 1'bx);                           // LSL #0 passthrough C
        // arithmetic
        spot(32'h7FFFFFFF, 32'd1, 2'b00, 5'd0, 32'd0, 1'b0, 1'b0, ALU_ADD,
             32'h80000000, 1'b0, 1'b1);                           // ADD overflow
        spot(32'hFFFFFFFF, 32'd1, 2'b00, 5'd0, 32'd0, 1'b0, 1'b0, ALU_ADD,
             32'd0, 1'b1, 1'b0);                                  // ADD carry
        spot(32'd5, 32'd3, 2'b00, 5'd0, 32'd0, 1'b0, 1'b0, ALU_SUB,
             32'd2, 1'b1, 1'b0);                                  // SUB 5-3
        spot(32'h80000000, 32'd1, 2'b00, 5'd0, 32'd0, 1'b0, 1'b0, ALU_SUB,
             32'h7FFFFFFF, 1'b1, 1'b1);                           // SUB overflow, no borrow
        spot(32'd5, 32'd3, 2'b00, 5'd0, 32'd0, 1'b0, 1'b0, ALU_RSB,
             32'hFFFFFFFE, 1'b0, 1'b0);                           // RSB 3-5
        spot(32'hFFFFFFFF, 32'd0, 2'b00, 5'd0, 32'd0, 1'b0, 1'b1, ALU_ADC,
             32'd0, 1'b1, 1'b0);                                  // ADC 0xFF..+0+1
        spot(32'd5, 32'd3, 2'b00, 5'd0, 32'd0, 1'b0, 1'b0, ALU_SBC,
             32'd1, 1'b1, 1'b0);                                  // SBC 5-3-1
        spot(32'd0, 32'd1, 2'b00, 5'd0, 32'd0, 1'b0, 1'b0, ALU_SBC,
             32'hFFFFFFFE, 1'b0, 1'b0);                           // SBC 0-1-1
        spot(32'hFFFFFFFF, 32'h00000001, 2'b11, 5'd1, 32'd0, 1'b0, 1'b0, ALU_SUB,
             32'h7FFFFFFF, 1'b1, 1'b0);                           // SUB, op2 ROR #1 -> 0x80000000
        spot(32'd1, 32'h80000000, 2'b01, 5'd1, 32'd0, 1'b0, 1'b0, ALU_ADD,
             32'h40000001, 1'b0, 1'b0);                           // ADD with LSR #1
        // logic
        spot(32'hF0F0F0F0, 32'h0FF00FF0, 2'b00, 5'd0, 32'd0, 1'b0, 1'b0, ALU_AND,
             32'h00F000F0, 1'b0, 1'bx);
        spot(32'hAAAAAAAA, 32'hFFFF0000, 2'b00, 5'd0, 32'd0, 1'b0, 1'b0, ALU_EOR,
             32'h5555AAAA, 1'b0, 1'bx);
        spot(32'hFFFFFFFF, 32'h0000FFFF, 2'b00, 5'd0, 32'd0, 1'b0, 1'b0, ALU_BIC,
             32'hFFFF0000, 1'b0, 1'bx);
        spot(32'hF0F0F0F0, 32'h0FF00FF0, 2'b00, 5'd0, 32'd0, 1'b0, 1'b0, ALU_ORR,
             32'hFFF0FFF0, 1'b0, 1'bx);
        spot(32'hF0F0F0F0, 32'h0FF00FF0, 2'b00, 5'd0, 32'd0, 1'b0, 1'b0, ALU_ORN,
             32'hF0FFF0FF, 1'b0, 1'bx);                          // a | ~b
        spot(32'hAAAAAAAA, 32'h0000FFFF, 2'b00, 5'd0, 32'd0, 1'b0, 1'b1, ALU_ORN,
             32'hFFFFAAAA, 1'b1, 1'bx);                          // LSL #0 C pass-through
        spot(32'h00000000, 32'h80000001, 2'b01, 5'd1, 32'd0, 1'b0, 1'b0, ALU_ORN,
             32'hBFFFFFFF, 1'b1, 1'bx);                          // ~(x LSR #1)

        // --- sweep 1: shifter, immediate mode, all types x all amounts ---
        for (pi = 0; pi < 8; pi = pi + 1)
            for (si = 0; si < 4; si = si + 1)
                for (ci = 0; ci < 2; ci = ci + 1)
                    for (ri = 0; ri < 32; ri = ri + 1)
                        do_check(32'd0, pats[pi], si, ri, 32'd0, 1'b0,
                                 ci, ALU_ORR);

        // --- sweep 2: shifter, register mode, edge amounts ---
        for (pi = 0; pi < 8; pi = pi + 1)
            for (si = 0; si < 4; si = si + 1)
                for (ci = 0; ci < 2; ci = ci + 1)
                    for (ri = 0; ri < 16; ri = ri + 1)
                        do_check(32'd0, pats[pi], si, 5'd7, rvals[ri], 1'b1,
                                 ci, ALU_ORR);

        // --- sweep 3: all ALU ops x operand patterns, unshifted ---
        for (pi = 0; pi < 8; pi = pi + 1)
            for (qi = 0; qi < 8; qi = qi + 1)
                for (oi = 0; oi < 10; oi = oi + 1)
                    for (ci = 0; ci < 2; ci = ci + 1)
                        do_check(pats[pi], pats[qi], 2'b00, 5'd0, 32'd0, 1'b0,
                                 ci, oi);

        // --- sweep 4: constrained random over the whole input space ---
        for (k = 0; k < 20000; k = k + 1)
            do_check($random, $random, $random, $random, $random, $random,
                     $random, {$random} % 10);

        $display("tb_arm_alu: %0d checks, %0d errors", checks, errors);
        if (errors == 0)
            $display("TEST PASSED");
        else
            $display("TEST FAILED (%0d errors)", errors);
        done = 1'b1;
        $finish;
    end
endmodule
`default_nettype wire