// =============================================================================
// tb_core.v — self-checking unit testbench for arm_core (Phase 3)
//
// White-box unit test: the core is wired to the real bus/ROM/SRAM/UART RTL
// through arm_bus.
//
//   Scenario  1: loads tb/data/core_unit.hex (built from tb/data/core_unit.s
//                with arm-none-eabi-as/ld/objcopy — see that file's header)
//                and checks the full datapath program end-to-end: ALU/flags,
//                conditional flow, shifts, extend/reverse, loads/stores,
//                SP-relative, PUSH/POP, STM/LDM writeback, IT block, MUL,
//                CBZ/CBNZ, BX/BLX round trips, SVC halt, plus register/flag
//                and SRAM checkpoint inspection.
//   Scenarios 2..19: tiny poked images covering every halt cause (SVC, BKPT,
//                UDF, UNDEF, PCFAULT, BUSERR), the Phase-3/4 decoder rules
//                (hint space executes as NOP, IT-in-IT, B<cond> inside IT,
//                MOVS-in-IT, ADR T1, CMP T2 UNPREDICTABLE corners, ALU to
//                PC branches) and the byte-lane steering regression (s13).
//   Scenarios 20..42: Phase-5 32-bit Thumb-2 — MOVW/MOVT field packing (low
//                and high Rd) and their Rd-in-{13,15} UNDEF corners, LDR
//                (literal) .W forward/backward, the modified-immediate family
//                (all ten ops with the MOV/MVN/TST/TEQ/CMN/CMP aliases,
//                ThumbExpandImm_C pattern classes, flag rules, ADD/SUB SP
//                forms, UNDEF register corners and 32-bit-inside-IT slots),
//                the plain-binary-immediate ADDW/SUBW family (imm12 packing,
//                SP/high-Rd forms and the no-flags rule) and the 32-bit ADR
//                (ADD and SUB forms), the LDR/STR (immediate) .W forms (Rn
//                base with imm12 up to 4092, SP-relative Rn==13, LoadWritePC
//                via ldr.w pc and its PCFAULT corner, and the STR Rn/Rt==15
//                plus unallocated .W UNDEF guards), and the unallocated .W
//                ops staying UNDEF.
//   Scenarios 43..54: Phase 5 step 6/7 — the data-processing (shifted
//                register) family (all ten ops, every shift type and edge
//                amount, flag rules, MOV/MVN shells, SP forms, register
//                corners) and the byte/halfword immediate .W family
//                (LDRB/LDRH/STRB/STRH/LDRSB/LDRSH: byte-lane and halfword
//                steering, zero/sign extension, SP-relative and imm12=4095
//                forms, the PC-relative literal forms with U=0/1, Rt==15
//                PLD/PLI-as-NOP corners and the remaining UNDEF guards).
//   Scenarios 55..60: Phase 5 step 8 — the load/store indexing forms: the
//                32-bit register offsets (Rm LSL #0-3), the T3 unindexed
//                negative offsets (no writeback), post-indexed (transfer
//                at the old base) and pre-indexed (transfer at the new
//                address) forms with base writeback, the PLD (immediate)
//                NOP corner, the register-form Rt==15 LoadWritePC path and
//                the step-8 UNDEF guards (unallocated markers, Rm/Rt
//                corners, wback with Rn==Rt).
//   Scenarios 61..62: Phase 5 step 9 — the 32-bit multiply/divide family:
//                MUL (the MLA-slot Ra==1111 redirect), MLA/MLS, UMULL/SMULL
//                (64-bit products), SDIV/UDIV (truncate-toward-zero, the
//                divisor-zero and overflow corners) and the proof that
//                none of them writes flags, plus the step-9 UNDEF guards
//                (d/n/m/a corners, dHi==dLo, unallocated MLA-slot x).
//   Scenarios 63..64: Phase 5 step 10 — the 32-bit LDM/STM family:
//                LDM/LDMIA, STM/STMIA, LDMDB, STMDB (IA/DB addressing,
//                writeback rules, the PC/LR list slots, push.w/pop.w,
//                the LDM-with-PC branch and flag immunity) plus the
//                step-10 UNDEF guards (Rn==15, count<2, PC&&LR, W&&base,
//                the fixed-0 bit, PC-in-STM, PC-in-non-last-IT).
//   Scenarios 65..66: Phase 5 step 11 — conditional B<c>.W (T3):
//                taken/not-taken across NE/GE/LT/HI, forward and
//                backward offsets, the loop form, plus the UNDEF
//                guards (IT-block use — even the last slot — and the
//                hand-encoded cond 1110/1111 redirects).
//   Scenarios 67..68: Phase 5 step 12 — the 32-bit bit-field family
//                SBFX/UBFX/BFI/BFC (sign/zero extension, width 1/16/32,
//                the lsb=31 boundary, mid-register insert/clear, the
//                BFI Rn==15 -> BFC redirect and flag immunity) plus the
//                UNDEF guards (d/n corners, msb<lsb, lsb+width-1>31).
//   Scenarios 69..70: Phase 5 step 13 — the saturating ops SSAT/USAT
//                (signed/unsigned saturation both directions, sat_to
//                0/1/32 boundaries, LSL/ASR shifts, N/Z/C/V immunity,
//                the sticky Q set on saturation and cleared when nothing
//                saturates) plus the UNDEF guards (d/n corners and the
//                hand-encoded ASR #0 redirect-to-SSAT16/USAT16 corner).
//   Scenarios 71..72: Phase 5 step 14 — 32-bit hints and miscellaneous
//                control (NOP/YIELD/WFE/WFI/SEV/CSDB/DBG and
//                CLREX/DSB/DMB/ISB/SSBB/PSSBB all execute as NOPs in this
//                model, registers/flags/Q untouched, allowed inside IT
//                blocks) plus the UNDEF guards (the 32-bit CPS row,
//                reserved opc values, MSR/MRS/UDF/unallocated ops, and
//                ISB/CSDB/SSBB/PSSBB/T3-branch inside an IT block).
//   Scenario 73: Phase 5 step 15 — unprivileged T-variant load/store
//                family (LDRBT/LDRHT/LDRT/LDRSBT/LDRSHT/STRT/STRBT/STRHT:
//                unindexed add of imm8, no writeback, no post-index;
//                MemU_unpriv is the privileged path in this MPU-less
//                model) plus the UNDEF guards (t in {13,15} on every
//                variant, stores with Rn==15, and the marker 000/010
//                regressions beside the new marker-110 fall-through).
//   Scenarios 74..75: Phase 5 step 16 — exclusive memory family
//                (LDREX/STREX/CLREX word forms, LDREXB/STREXB,
//                LDREXH/STREXH over the one-tag word-granular local
//                monitor: success/stale/mismatch status values, CLREX
//                clearing, tag survival across normal stores) plus the
//                18 hand-encoded UNDEF guards (t/d/n corners, reserved
//                hw2 nibbles and size fields) and the uniform IT-slot
//                gating across the load/store/block/halt classes
//                (skipped slots leave no trace; true-slot SVC fires).
//   Scenario 76: Phase 5 step 17 — the 32-bit UDF row (op=1111111 in the
//                op1=0x0 control space, "Permanently Undefined", the .W
//                sibling of 16-bit DE0x): imm4/imm12 are assembly-only and
//                ignored, a passed condition halts HALT_UDF, and inside an
//                IT block the uniform gating fires a true slot / skips a
//                false one (plus the s72e guard re-pointed at HALT_UDF).
//   Scenario 77: Phase 6a — SCS CPUID access through the bus: CPUID
//                (0xE000ED00) reads as the implementation ID 0x410F1232,
//                RO writes are accepted but ignored, and a load from an
//                unimplemented SCS offset halts BUSERR.
//   Scenario 78: Phase 6b — SysTick through the bus: reset values and
//                CSR/RVR/CVR/CALIB field behaviour, counter decrement,
//                and the tick pulse gated by TICKINT for the phase-7
//                NVIC.
//   Scenario 79: Phase 6c — NVIC register file through the bus: reset
//                /RO state (ICTR, ACTLR, ISER/ISPR/IABR/IPR, STIR) and
//                the write-1-to-set/clear policy plus IPR priority-bit
//                masking.
//   Scenario 80: Phase 7a — SCB control registers through the bus:
//                reset/RO state (ICSR, VTOR, AIRCR VECTKEYSTAT, SCR,
//                CCR STKALIGN, SHPR, SHCSR, CPACR) and the ICSR pend
//                set/clear policy, VTOR TBLOFF, AIRCR VECTKEY gating +
//                PRIGROUP, SCR/CCR/SHPR/SHCSR field masking.
//
// The m_req bus-master protocol (single-cycle request pulses, no rvalid
// without a request) is monitored continuously.
//
// Final line is "TEST PASSED" / "TEST FAILED (%0d errors)".
// =============================================================================
`timescale 1ns / 1ps
`default_nettype none

module tb_core;

    // ---- clock / reset ----
    reg clk   = 1'b0;
    // tb_rst_n is driven by do_reset; the SCS can also request a local
    // reset itself (AIRCR.SYSRESETREQ, phase 7a): sysreset_req pulses
    // for one cycle and gates rst_n low.
    reg  tb_rst_n = 1'b0;
    wire sysreset_req;
    wire rst_n = tb_rst_n & ~sysreset_req;
    always #5 clk = ~clk;

    // ---- core <-> bus ----
    wire        m_req, m_we;
    wire [31:0] m_addr, m_wdata;
    wire [3:0]  m_strb;
    wire [31:0] m_rdata;
    wire        m_rvalid, m_error;

    wire        halted;
    wire [2:0]  halt_cause;
    wire [31:0] dbg_pc;
    wire [15:0] dbg_ir;
    wire [3:0]  dbg_state;

    arm_core u_core (
        .clk        (clk),
        .rst_n      (rst_n),
        .m_req      (m_req),
        .m_addr     (m_addr),
        .m_we       (m_we),
        .m_wdata    (m_wdata),
        .m_strb     (m_strb),
        .m_rdata    (m_rdata),
        .m_rvalid   (m_rvalid),
        .m_error    (m_error),
        .halted     (halted),
        .halt_cause (halt_cause),
        .dbg_pc     (dbg_pc),
        .dbg_ir     (dbg_ir),
        .dbg_state  (dbg_state)
    );

    // ---- bus <-> devices ----
    wire        rom_req,  sram_req,  uart_req,  scs_req;
    wire [31:0] rom_addr, sram_addr, uart_addr, scs_addr;
    wire        rom_we,   sram_we,   uart_we,   scs_we;
    wire [31:0] rom_wdata, sram_wdata, uart_wdata, scs_wdata;
    wire [3:0]  rom_strb, sram_strb, uart_strb, scs_strb;
    wire [31:0] rom_rdata, sram_rdata, uart_rdata, scs_rdata;
    wire        rom_rvalid, sram_rvalid, uart_rvalid, scs_rvalid;
    wire        rom_error,  sram_error,  uart_error,  scs_error;
    wire        uart_tx_valid;
    wire [7:0]  uart_tx_data;
    wire        scs_tick;

    arm_bus u_bus (
        .clk         (clk),
        .m_req       (m_req),
        .m_addr      (m_addr),
        .m_we        (m_we),
        .m_wdata     (m_wdata),
        .m_strb      (m_strb),
        .m_rdata     (m_rdata),
        .m_rvalid    (m_rvalid),
        .m_error     (m_error),
        .rom_req     (rom_req),
        .rom_addr    (rom_addr),
        .rom_we      (rom_we),
        .rom_wdata   (rom_wdata),
        .rom_strb    (rom_strb),
        .rom_rdata   (rom_rdata),
        .rom_rvalid  (rom_rvalid),
        .rom_error   (rom_error),
        .sram_req    (sram_req),
        .sram_addr   (sram_addr),
        .sram_we     (sram_we),
        .sram_wdata  (sram_wdata),
        .sram_strb   (sram_strb),
        .sram_rdata  (sram_rdata),
        .sram_rvalid (sram_rvalid),
        .sram_error  (sram_error),
        .uart_req    (uart_req),
        .uart_addr   (uart_addr),
        .uart_we     (uart_we),
        .uart_wdata  (uart_wdata),
        .uart_strb   (uart_strb),
        .uart_rdata  (uart_rdata),
        .uart_rvalid (uart_rvalid),
        .uart_error  (uart_error),
        .scs_req     (scs_req),
        .scs_addr    (scs_addr),
        .scs_we      (scs_we),
        .scs_wdata   (scs_wdata),
        .scs_strb    (scs_strb),
        .scs_rdata   (scs_rdata),
        .scs_rvalid  (scs_rvalid),
        .scs_error   (scs_error)
    );

    // ROM: 4K code window; the unit-test image is preloaded from hex.
    arm_rom #(
        .BYTES     (4096),
        .INIT_FILE ("tb/data/core_unit.hex")
    ) u_rom (
        .clk (clk), .req (rom_req), .addr (rom_addr), .we (rom_we),
        .wdata (rom_wdata), .strb (rom_strb),
        .rdata (rom_rdata), .rvalid (rom_rvalid), .error (rom_error)
    );

    // SRAM: 8K so the program's initial MSP (0x20001000) and its
    // [sp, #imm] accesses stay in range.
    arm_sram #(
        .BYTES (8192),
        .BASE  (32'h2000_0000)
    ) u_sram (
        .clk (clk), .req (sram_req), .addr (sram_addr), .we (sram_we),
        .wdata (sram_wdata), .strb (sram_strb),
        .rdata (sram_rdata), .rvalid (sram_rvalid), .error (sram_error)
    );

    arm_uart u_uart (
        .clk (clk), .req (uart_req), .addr (uart_addr), .we (uart_we),
        .wdata (uart_wdata), .strb (uart_strb),
        .rdata (uart_rdata), .rvalid (uart_rvalid), .error (uart_error),
        .tx_valid (uart_tx_valid), .tx_data (uart_tx_data)
    );

    arm_scs u_scs (
        .clk (clk), .rst_n (rst_n),
        .req (scs_req), .addr (scs_addr), .we (scs_we),
        .wdata (scs_wdata), .strb (scs_strb),
        .rdata (scs_rdata), .rvalid (scs_rvalid), .error (scs_error),
        .tick (scs_tick), .sysreset_req (sysreset_req)
    );

    // Count the SysTick tick pulses (phase 7 NVIC consumes this event);
    // scenarios measure deltas so leftover state between runs is ignored.
    reg [31:0] tick_count = 0;
    reg [31:0] tick0;
    always @(negedge clk)
        if (scs_tick === 1'b1)
            tick_count <= tick_count + 32'd1;

    wire _unused = &{1'b0, uart_tx_valid, uart_tx_data, dbg_state,
                     rom_we, sram_we, uart_we, rom_strb, sram_strb,
                     uart_strb, rom_wdata, sram_wdata, uart_wdata};

    // ---- halt cause encodings (mirror arm_core localparams) ----
    localparam [2:0] HALT_NONE   = 3'b000,
                     HALT_SVC    = 3'b001,
                     HALT_BKPT   = 3'b010,
                     HALT_UDF    = 3'b011,
                     HALT_PCFAULT = 3'b100,
                     HALT_UNDEF  = 3'b101,
                     HALT_BUSERR = 3'b110;

    // ---- bookkeeping ----
    integer errors = 0;
    integer checks = 0;

    // SRAM geometry of this testbench
    localparam integer SRAM_WORDS = 2048;   // 8K / 4

    task automatic fail(input [8*72-1:0] msg);
        begin
            errors = errors + 1;
            $display("tb_core: FAIL: %0s", msg);
        end
    endtask

    task automatic check(input cond, input [8*72-1:0] msg);
        begin
            checks = checks + 1;
            if (!cond) fail(msg);
        end
    endtask

    // Compare a core register against the expected value.
    reg [31:0] got32;
    task automatic chk_reg(input integer idx, input [31:0] exp,
                           input [8*24-1:0] tag);
        begin
            checks = checks + 1;
            got32 = u_core.regs[idx];
            if (got32 !== exp) begin
                errors = errors + 1;
                $display("tb_core: FAIL: %0s r%0d = %08x, expected %08x",
                         tag, idx, got32, exp);
            end
        end
    endtask

    // Compare an SRAM word against the expected value.
    task automatic chk_word(input integer idx, input [31:0] exp,
                            input [8*24-1:0] tag);
        begin
            checks = checks + 1;
            got32 = u_sram.mem[idx];
            if (got32 !== exp) begin
                errors = errors + 1;
                $display("tb_core: FAIL: %0s sram[%0d] = %08x, expected %08x",
                         tag, idx, got32, exp);
            end
        end
    endtask

    // ---- bus-master protocol monitor ----
    // m_req must be a single-cycle pulse per access, and m_rvalid must only
    // appear in the cycle following a request.
    reg req_d1;
    initial req_d1 = 1'b0;
    always @(posedge clk) begin
        if (rst_n) begin
            if (req_d1 && m_req) begin
                errors = errors + 1;
                $display("tb_core: FAIL: m_req held high >1 cycle at %08x",
                         m_addr);
            end
            if (m_rvalid && !req_d1) begin
                errors = errors + 1;
                $display("tb_core: FAIL: m_rvalid without request at %0t",
                         $time);
            end
        end
        req_d1 <= m_req;
    end

    // ---- image / run helpers ----

    // Write one halfword at a byte address (ROM is word-addressed; a
    // halfword at addr%4==2 lives in the upper half of its word).
    task automatic poke_hw(input [31:0] hw_addr, input [15:0] data);
        begin
            if (hw_addr[1])
                u_rom.mem[hw_addr[31:2]] =
                    {data, u_rom.mem[hw_addr[31:2]][15:0]};
            else
                u_rom.mem[hw_addr[31:2]] =
                    {u_rom.mem[hw_addr[31:2]][31:16], data};
        end
    endtask

    task automatic clear_rom_head;   // first 256 bytes (vectors + code)
        integer i;
        begin
            for (i = 0; i < 64; i = i + 1)
                u_rom.mem[i] = 32'd0;
        end
    endtask

    task automatic clear_sram;
        integer i;
        begin
            for (i = 0; i < SRAM_WORDS; i = i + 1)
                u_sram.mem[i] = 32'd0;
        end
    endtask

    task automatic do_reset;
        begin
            tb_rst_n = 1'b0;
            repeat (3) @(negedge clk);
            @(negedge clk);
            tb_rst_n = 1'b1;
        end
    endtask

    // Run until the core halts or the cycle cap is hit. Returns 1 if the
    // core halted, 0 on timeout (a wrong-path `b .` in the images turns any
    // flow error into a timeout).
    integer cyc;
    task automatic run_to_halt(input integer max_cyc, output reg ok);
        begin
            ok = 1'b0;
            cyc = 0;
            while (!halted && cyc < max_cyc) begin
                @(negedge clk);
                cyc = cyc + 1;
            end
            ok = halted;
        end
    endtask

    // ------------------------------------------------------------------
    // Main
    // ------------------------------------------------------------------
    initial begin : main
        reg ok;
        integer i;

        // Zero the ROM words beyond the loaded image ($readmemh leaves
        // them x) so a stray fetch can never see x. readmemh only touches
        // words 0..55, so there is no race with the ROM's initial block.
        for (i = 56; i < 1024; i = i + 1)
            u_rom.mem[i] = 32'd0;
        clear_sram;

        // ==================================================================
        // Scenario 1: full datapath program (tb/data/core_unit.hex).
        // Expected: HALT_SVC with the core halted at 0xC0 (the svc), and
        // the register / flag / SRAM state derived instruction-by-
        // instruction in core_unit.s.
        // ==================================================================
        $display("tb_core: scenario 1: datapath program -> SVC");
        do_reset;
        run_to_halt(5000, ok);
        check(ok, "s1: core did not halt within cycle cap");
        if (ok) begin
            check(halt_cause === HALT_SVC, "s1: halt cause != SVC");
            check(dbg_pc === 32'h0000_00C0, "s1: halt pc != 0xC0");
            check(u_core.itstate === 8'd0, "s1: ITSTATE not cleared");
            check(u_core.n_flag === 1'b0, "s1: N flag");
            check(u_core.z_flag === 1'b1, "s1: Z flag");
            check(u_core.c_flag === 1'b1, "s1: C flag");
            check(u_core.v_flag === 1'b0, "s1: V flag");

            // final register state (see core_unit.s survivor notes)
            chk_reg( 0, 32'h0000_0000, "s1");  // movs r0,#0 before svc
            chk_reg( 1, 32'h0000_0056, "s1");  // 0x55 + addeq 1
            chk_reg( 2, 32'h0000_00CD, "s1");  // BX-return body
            chk_reg( 3, 32'h0000_002A, "s1");  // muls 6*7
            chk_reg( 4, 32'h0000_00EF, "s1");  // BLX target body
            chk_reg( 5, 32'h0000_0099, "s1");  // BLX return point
            chk_reg( 6, 32'h0000_00EE, "s1");  // conditional-flow survivor
            chk_reg( 7, 32'h2000_0010, "s1");  // base after two writebacks
            chk_reg( 8, 32'h0000_0000, "s1");
            chk_reg( 9, 32'h0000_0000, "s1");
            chk_reg(10, 32'h0000_0000, "s1");
            chk_reg(11, 32'h0000_0000, "s1");
            chk_reg(12, 32'h0000_0000, "s1");
            chk_reg(13, 32'h2000_1000, "s1");  // MSP, untouched by pop
            chk_reg(14, 32'h0000_00BB, "s1");  // BLX lr = (blx+2)|1
            chk_reg(15, 32'h0000_00C2, "s1");  // epc+2 of the svc

            // SRAM checkpoints written by the program
            chk_word(  0, 32'h0000_0022, "s1");  // stmia wback
            chk_word(  1, 32'h0000_0033, "s1");
            chk_word(  2, 32'h0000_0000, "s1");  // ldmia sources
            chk_word(  3, 32'h0000_0000, "s1");
            chk_word(  4, 32'h0000_0022, "s1");  // IT: subne did not run
            chk_word( 15, 32'h0080_0080, "s1");  // ldr word (strh+strb)
            chk_word( 16, 32'hFFFF_FF80, "s1");  // ldrsb
            chk_word( 17, 32'h0000_0080, "s1");  // ldrb
            chk_word( 18, 32'h0000_0080, "s1");  // ldrh
            chk_word( 19, 32'h0000_1234, "s1");  // ldr/str word round trip
            chk_word( 20, 32'h0000_0080, "s1");  // uxtb
            chk_word( 21, 32'hFFFF_FF80, "s1");  // sxtb
            chk_word( 22, 32'h0000_8000, "s1");  // uxth
            chk_word( 23, 32'hFFFF_8000, "s1");  // sxth
            chk_word( 24, 32'h0000_7856, "s1");  // revsh
            chk_word( 25, 32'h3412_7856, "s1");  // rev16
            chk_word( 26, 32'h7856_3412, "s1");  // rev
            chk_word( 27, 32'h0000_0010, "s1");  // lsls #4
            chk_word( 28, 32'hFFFF_FFF8, "s1");  // asrs #4
            chk_word( 29, 32'h0FFF_FFF8, "s1");  // lsrs #4
            chk_word(1022, 32'h0080_0080, "s1"); // push {r4,r5} slot 0 (r4=word1)
            chk_word(1023, 32'h0000_0055, "s1"); // push {r4,r5} slot 1
            chk_word(1024, 32'h0000_0055, "s1"); // [sp, #0]
            chk_word(1025, 32'h0000_0055, "s1"); // [sp, #4]

            // untouched words stay zero
            chk_word(  5, 32'h0000_0000, "s1");
            chk_word( 14, 32'h0000_0000, "s1");
            chk_word( 30, 32'h0000_0000, "s1");
            chk_word(1021, 32'h0000_0000, "s1");
            chk_word(1026, 32'h0000_0000, "s1");
        end

        // ==============================================================
        // Scenarios 2..18: halt causes, Phase-3/4 decoder rules, lanes.
        // ==============================================================
        run_small_scenarios;

        $display("tb_core: %0d checks, %0d errors", checks, errors);
        if (errors == 0)
            $display("TEST PASSED");
        else
            $display("TEST FAILED (%0d errors)", errors);
        $finish;
    end

    // Global watchdog: if anything above ever wedges, fail loudly.
    initial begin
        #5_000_000;
        $display("tb_core: FAIL: global timeout");
        $display("TEST FAILED (global timeout)");
        $finish;
    end

    // ------------------------------------------------------------------
    // Small poked-image scenarios: halt causes and Phase-3 decoder rules.
    //
    // Each image: vectors at 0x00/0x04 (initial MSP 0x20001000, reset
    // vector 0x09 -> code at 0x08), then up to five halfwords of code.
    // Every non-reserved encoding below was verified against
    // arm-none-eabi-as (docs/ENCODINGS.md); reserved encodings are UNDEF
    // by definition (Table A5-1).
    // ------------------------------------------------------------------
    task automatic run_hw_image(input [8*32-1:0] name,
                                input [15:0] h0, input [15:0] h1,
                                input [15:0] h2, input [15:0] h3,
                                input [15:0] h4,
                                input integer nhw,
                                input [2:0]  exp_cause);
        reg ok;
        begin
            clear_rom_head;
            u_rom.mem[0] = 32'h2000_1000;   // initial MSP
            u_rom.mem[1] = 32'h0000_0009;   // reset vector -> 0x08 | 1
            poke_hw(32'h08, h0);
            if (nhw > 1) poke_hw(32'h0A, h1);
            if (nhw > 2) poke_hw(32'h0C, h2);
            if (nhw > 3) poke_hw(32'h0E, h3);
            if (nhw > 4) poke_hw(32'h10, h4);
            do_reset;
            run_to_halt(300, ok);
            checks = checks + 1;
            if (!ok) begin
                errors = errors + 1;
                $display("tb_core: FAIL: %0s: no halt within cycle cap",
                         name);
            end else if (halt_cause !== exp_cause) begin
                errors = errors + 1;
                $display("tb_core: FAIL: %0s: halt_cause=%b expected %b (ir=%04x pc=%08x)",
                         name, halt_cause, exp_cause, dbg_ir, dbg_pc);
            end
        end
    endtask

    task automatic run_small_scenarios;
        reg ok;
        begin
            // Scenario 1 left data in SRAM; the pop-PC fault image relies
            // on a zeroed word just above the initial SP.
            clear_sram;

            // s2: BKPT -> halt
            run_hw_image("s2  bkpt",
                         16'hBE00, 16'h0000, 16'h0000, 16'h0000, 16'h0000,
                         1, HALT_BKPT);
            // s3: UDF -> halt
            run_hw_image("s3  udf",
                         16'hDE00, 16'h0000, 16'h0000, 16'h0000, 16'h0000,
                         1, HALT_UDF);
            // s4: SVC -> halt
            run_hw_image("s4  svc",
                         16'hDF00, 16'h0000, 16'h0000, 16'h0000, 16'h0000,
                         1, HALT_SVC);
            // s5: reserved encodings 0xB6xx / 0xB8xx -> UNDEF
            run_hw_image("s5a undef 0xB600",
                         16'hB600, 16'h0000, 16'h0000, 16'h0000, 16'h0000,
                         1, HALT_UNDEF);
            run_hw_image("s5b undef 0xB800",
                         16'hB800, 16'h0000, 16'h0000, 16'h0000, 16'h0000,
                         1, HALT_UNDEF);
            // s6: MOVS (register) T2 (0000000000 form) inside an IT block
            //     -> UNDEF. (movs r0,#0 sets Z=1 so the THEN slot executes;
            //     0x0001 = movs r1, r0.)
            run_hw_image("s6  movs-reg-in-it",
                         16'h2000, 16'hBF08, 16'h0001,
                         16'h0000, 16'h0000, 3, HALT_UNDEF);
            // s7: BX to an even address -> PCFAULT (BXWritePC)
            run_hw_image("s7  bx pc fault",
                         16'h2000, 16'h4700,
                         16'h0000, 16'h0000, 16'h0000, 2, HALT_PCFAULT);
            // s8: POP with PC loaded from a zeroed stack word -> PCFAULT
            //     (movs r0,#2; push {r0}; pop {r0,pc} -> pc = 0)
            run_hw_image("s8  pop pc fault",
                         16'h2002, 16'hB401, 16'hBD01,
                         16'h0000, 16'h0000, 3, HALT_PCFAULT);
            // s9: read of unmapped 0x80000000 -> BUSERR
            //     (movs r0,#1; lsls r0,#31; ldr r1,[r0])
            run_hw_image("s9  bus error",
                         16'h2001, 16'h07C0, 16'h6801,
                         16'h0000, 16'h0000, 3, HALT_BUSERR);
            // s10: IT inside an active IT block -> UNDEF
            run_hw_image("s10 it-in-it",
                         16'h2000, 16'hBF08, 16'hBF08,
                         16'h0000, 16'h0000, 3, HALT_UNDEF);
            // s11: B<cond> inside an IT slot -> UNDEF
            //      (movs r0,#1; cmp r0,#1 -> Z=1; ite eq; beq +0 in THEN)
            run_hw_image("s11 beq-in-it",
                         16'h2001, 16'h2801, 16'hBF0C, 16'hD000,
                         16'h0000, 4, HALT_UNDEF);
            // s12: hint space executes as NOPs (Table A5-7: opB==0000),
            //      then movs r0,#1 and SVC prove flow continued.
            run_hw_image("s12 hints are nops",
                         16'hBF50, 16'hBF00, 16'hBF30, 16'h2001, 16'hDF00,
                         5, HALT_SVC);
            checks = checks + 1;
            if (u_core.regs[0] !== 32'h0000_0001) begin
                errors = errors + 1;
                $display("tb_core: FAIL: s12: r0 = %08x, expected 1",
                         u_core.regs[0]);
            end

            // s13: byte-lane steering regression (§A3.3). The core must
            // present halfword/byte store data on the wdata lanes selected
            // by m_strb: strh at addr%4==2 drives wdata[31:16], strb at
            // lane 3 drives wdata[31:24]. Image (code at 0x08, literal at
            // 0x1C):
            //   ldr r3,[pc,#16] -> r3=0x20001000; movs r1,#0x34
            //   strh r1,[r3,#2]  -> word 1024 bytes 2,3 = 34 00
            //   strb r1,[r3,#3]  -> word 1024 = 0x34340000
            //   ldrh r4,[r3,#2]  -> r4 = 0x3434
            //   ldrb r5,[r3,#3]  -> r5 = 0x34
            //   strh r1,[r3,#6]  -> word 1025 bytes 6,7 = 34 00
            //   strb r1,[r3,#7]  -> word 1025 = 0x34340000
            //   ldrh r6,[r3,#6]  -> r6 = 0x3434
            //   svc #0
            clear_sram;
            clear_rom_head;
            u_rom.mem[0] = 32'h2000_1000;
            u_rom.mem[1] = 32'h0000_0009;
            poke_hw(32'h08, 16'h4B04);   // ldr  r3, [pc, #16]
            poke_hw(32'h0A, 16'h2134);   // movs r1, #0x34
            poke_hw(32'h0C, 16'h8059);   // strh r1, [r3, #2]
            poke_hw(32'h0E, 16'h70D9);   // strb r1, [r3, #3]
            poke_hw(32'h10, 16'h885C);   // ldrh r4, [r3, #2]
            poke_hw(32'h12, 16'h78DD);   // ldrb r5, [r3, #3]
            poke_hw(32'h14, 16'h80D9);   // strh r1, [r3, #6]
            poke_hw(32'h16, 16'h71D9);   // strb r1, [r3, #7]
            poke_hw(32'h18, 16'h88DE);   // ldrh r6, [r3, #6]
            poke_hw(32'h1A, 16'hDF00);   // svc  #0
            u_rom.mem[7] = 32'h2000_1000; // literal at 0x1C
            do_reset;
            run_to_halt(300, ok);
            checks = checks + 1;
            if (!ok) begin
                errors = errors + 1;
                $display("tb_core: FAIL: s13: no halt within cycle cap");
            end else begin
                if (halt_cause !== HALT_SVC) begin
                    errors = errors + 1;
                    $display("tb_core: FAIL: s13: halt_cause=%b expected %b",
                             halt_cause, HALT_SVC);
                end
                chk_word(1024, 32'h3434_0000, "s13");
                chk_word(1025, 32'h3434_0000, "s13");
                chk_reg(1, 32'h0000_0034, "s13");
                chk_reg(3, 32'h2000_1000, "s13");
                chk_reg(4, 32'h0000_3434, "s13");
                chk_reg(5, 32'h0000_0034, "s13");
                chk_reg(6, 32'h0000_3434, "s13");
            end

            // s14: ADR T1 (hand-assembled — gas lowers adr to 32-bit ADD.W,
            //      so the encodings come from docs/ENCODINGS.md).
            //      adr r0, #8 at 0x08 -> Align(0x08+4,4)+8 = 0x14;
            //      adr r7, #0 at 0x0A -> Align(0x0C,4)+0 = 0x0C.
            //      (Rd is 3 bits: 111 is r7, NOT pc.) svc proves flow.
            run_hw_image("s14 adr t1",
                         16'hA002, 16'hA700, 16'hDF00,
                         16'h0000, 16'h0000, 3, HALT_SVC);
            checks = checks + 1;
            if (u_core.regs[0] !== 32'h0000_0014) begin
                errors = errors + 1;
                $display("tb_core: FAIL: s14: r0 = %08x, expected 0x14",
                         u_core.regs[0]);
            end
            if (u_core.regs[7] !== 32'h0000_000C) begin
                errors = errors + 1;
                $display("tb_core: FAIL: s14: r7 = %08x, expected 0x0C",
                         u_core.regs[7]);
            end

            // s15: CMP (reg) T2 UNPREDICTABLE corners -> UNDEF:
            //      both operands low (0x4508 = "cmp r0,r1" — T1's job),
            //      n==15 (0x45C7), m==15 (0x457F).
            run_hw_image("s15a cmp-t2 both-low",
                         16'h4508, 16'h0000, 16'h0000, 16'h0000, 16'h0000,
                         1, HALT_UNDEF);
            run_hw_image("s15b cmp-t2 n==15",
                         16'h45C7, 16'h0000, 16'h0000, 16'h0000, 16'h0000,
                         1, HALT_UNDEF);
            run_hw_image("s15c cmp-t2 m==15",
                         16'h457F, 16'h0000, 16'h0000, 16'h0000, 16'h0000,
                         1, HALT_UNDEF);

            // s16: ADD (reg) T2 with d==15 && m==15 -> UNDEF (0x44FF).
            run_hw_image("s16 add pc,pc",
                         16'h44FF, 16'h0000, 16'h0000, 16'h0000, 16'h0000,
                         1, HALT_UNDEF);

            // s17: ADD (reg) T2 to PC branches (ALUWritePC — a plain branch
            //      in Armv7-M, no interworking check): "add pc, r0" at 0x0A
            //      with r0=2 -> (0x0A+4)+2 = 0x10. UDF at 0x0C traps a
            //      failed branch; SVC at 0x10 proves the branch happened.
            run_hw_image("s17 add pc,r0",
                         16'h2002, 16'h4487, 16'hDE00,
                         16'h0000, 16'hDF00, 5, HALT_SVC);

            // s18: CMP (reg) T2 valid (one high operand): r8=0 (reset),
            //      r9=1 (movs r0,#1; mov r9,r0); "cmp r8,r9" -> 0-1:
            //      N=1 Z=0 C=0 V=0.
            run_hw_image("s18 cmp-t2 valid",
                         16'h2001, 16'h4681, 16'h45C8, 16'hDF00,
                         16'h0000, 4, HALT_SVC);
            checks = checks + 1;
            if (u_core.n_flag !== 1'b1 || u_core.z_flag !== 1'b0 ||
                u_core.c_flag !== 1'b0 || u_core.v_flag !== 1'b0) begin
                errors = errors + 1;
                $display("tb_core: FAIL: s18: NVCC=%b%b%b%b expected 1000",
                         u_core.n_flag, u_core.z_flag,
                         u_core.c_flag, u_core.v_flag);
            end

            // s19: POP {pc} LoadWritePC success path (regression for the
            //      S_BT_W deadlock: the bit0==1 branch used to skip the
            //      state transition). push 0x11 (odd -> Thumb), pop {pc}
            //      must branch to 0x10; SVC there proves it, and SP must
            //      be restored. A fall-through to the SVC at 0x0E would
            //      leave dbg_pc at 0x0E.
            run_hw_image("s19 pop pc return",
                         16'h2011, 16'hB401, 16'hBD00, 16'hDF00,
                         16'hDF00, 5, HALT_SVC);
            checks = checks + 1;
            if (dbg_pc !== 32'h0000_0010) begin
                errors = errors + 1;
                $display("tb_core: FAIL: s19: pc = %08x, expected 0x10",
                          dbg_pc);
            end
            if (u_core.regs[13] !== 32'h2000_1000) begin
                errors = errors + 1;
                $display("tb_core: FAIL: s19: sp = %08x, expected 0x20001000",
                          u_core.regs[13]);
            end
            // ---- Phase 5 step 2: MOVW / MOVT / LDR (literal) .W ----

            // s20: MOVW (MOV immediate T3): Rd = ZeroExtend(imm4:i:imm3:imm8).
            //      movw r0,#0x1234 at 0x08 (f241 2034: imm4=1, i=0, imm3=2,
            //      imm8=0x34); movw r7,#0xabcd at 0x0C (f64a 37cd: the i=1
            //      path, imm4=a, imm3=3). SVC at 0x10 proves flow.
            run_hw_image("s20 movw",
                         16'hF241, 16'h2034, 16'hF64A, 16'h37CD,
                         16'hDF00, 5, HALT_SVC);
            checks = checks + 1;
            if (u_core.regs[0] !== 32'h0000_1234) begin
                errors = errors + 1;
                $display("tb_core: FAIL: s20: r0 = %08x, expected 0x1234",
                         u_core.regs[0]);
            end
            if (u_core.regs[7] !== 32'h0000_ABCD) begin
                errors = errors + 1;
                $display("tb_core: FAIL: s20: r7 = %08x, expected 0xABCD",
                         u_core.regs[7]);
            end

            // s21: MOVT keeps the bottom halfword: movs r0,#0x34 at 0x08,
            //      movt r0,#0x1234 at 0x0A (f2c1 2034) -> r0 = 0x12340034.
            run_hw_image("s21 movt",
                         16'h2034, 16'hF2C1, 16'h2034, 16'hDF00,
                         16'h0000, 4, HALT_SVC);
            checks = checks + 1;
            if (u_core.regs[0] !== 32'h1234_0034) begin
                errors = errors + 1;
                $display("tb_core: FAIL: s21: r0 = %08x, expected 0x12340034",
                         u_core.regs[0]);
            end

            // s22: MOVW/MOVT with Rd bit3 set (R8/R12): movw r8,#0x1234
            //      (f241 2834), movt r12,#0x1234 (f2c1 2c34). R12 starts at
            //      0 (reset), so MOVT must yield 0x12340000.
            run_hw_image("s22 movw/movt high Rd",
                         16'hF241, 16'h2834, 16'hF2C1, 16'h2C34,
                         16'hDF00, 5, HALT_SVC);
            checks = checks + 1;
            if (u_core.regs[8] !== 32'h0000_1234) begin
                errors = errors + 1;
                $display("tb_core: FAIL: s22: r8 = %08x, expected 0x1234",
                         u_core.regs[8]);
            end
            if (u_core.regs[12] !== 32'h1234_0000) begin
                errors = errors + 1;
                $display("tb_core: FAIL: s22: r12 = %08x, expected 0x12340000",
                         u_core.regs[12]);
            end

            // s23: LDR (literal) .W forward: ldr.w r0,[pc,#4] at 0x08
            //      (f8df 0004: U=1, imm12=4) -> base Align(0x0C,4)=0x0C,
            //      addr=0x10; the pool word there is 0x0000005A (h4 is the
            //      low halfword; 0x12 stays cleared). SVC at 0x0C.
            run_hw_image("s23 ldr lit .W fwd",
                         16'hF8DF, 16'h0004, 16'hDF00, 16'h0000,
                         16'h005A, 5, HALT_SVC);
            checks = checks + 1;
            if (u_core.regs[0] !== 32'h0000_005A) begin
                errors = errors + 1;
                $display("tb_core: FAIL: s23: r0 = %08x, expected 0x5A",
                         u_core.regs[0]);
            end

            // s24: LDR (literal) .W backward with Rt bit3 set: ldr.w
            //      r12,[pc,#-8] at 0x08 (f85f C008: U=0, imm12=8) -> base
            //      0x0C, addr=0x04, the reset-vector word 0x00000009.
            run_hw_image("s24 ldr lit .W neg",
                         16'hF85F, 16'hC008, 16'hDF00,
                         16'h0000, 16'h0000, 3, HALT_SVC);
            checks = checks + 1;
            if (u_core.regs[12] !== 32'h0000_0009) begin
                errors = errors + 1;
                $display("tb_core: FAIL: s24: r12 = %08x, expected 0x09",
                         u_core.regs[12]);
            end

            // s25: MOVW/MOVT with Rd in {13,15} is UNPREDICTABLE -> UNDEF
            //      (deterministic choice, file-header convention). Note the
            //      encodings keep hw2[15]=0 (Rd lives in hw2[11:8]).
            run_hw_image("s25a movw r13",
                         16'hF240, 16'h0D00, 16'h0000, 16'h0000,
                         16'h0000, 2, HALT_UNDEF);
            run_hw_image("s25b movw r15",
                         16'hF240, 16'h0F00, 16'h0000, 16'h0000,
                         16'h0000, 2, HALT_UNDEF);
            run_hw_image("s25c movt r13",
                         16'hF2C0, 16'h0D00, 16'h0000, 16'h0000,
                         16'h0000, 2, HALT_UNDEF);

            // s26: 32-bit encodings not decoded yet stay UNDEF — regression
            //      guards.  s26a is an unallocated plain-binary op (op=00101,
            //      ir[9]=1, f250 0008; the addw shell f20f 0008 became the
            //      32-bit ADR from step 4 on).  s26b/s26c are the two
            //      unallocated modified-immediate ops 00101 / 01100 (f0a1 /
            //      f181 0008).  (The original s26b/s26c guards, f05f/f1a1,
            //      are decoded from step 3 on and reappear as the s29 flag
            //      scenarios.)
            run_hw_image("s26a pb op 00101 undef",
                         16'hF250, 16'h0008, 16'h0000, 16'h0000,
                         16'h0000, 2, HALT_UNDEF);
            run_hw_image("s26b op 00101 undef",
                         16'hF0A1, 16'h0008, 16'h0000, 16'h0000,
                         16'h0000, 2, HALT_UNDEF);
            run_hw_image("s26c op 01100 undef",
                         16'hF181, 16'h0008, 16'h0000, 16'h0000,
                         16'h0000, 2, HALT_UNDEF);

            // ---- Phase 5 step 3: data processing (modified immediate) ----
            // hw1 = 11110 i op[4:0] S Rn, hw2 = 0 imm3 Rd imm8;
            // imm12 = i:imm3:imm8 expanded by ThumbExpandImm_C.

            // s27: logical ops, S=0.  Image at 0x08 (13 halfwords):
            //   movw r0,#0xF0; and.w r1,r0,#0x3C; orr.w r2,r0,#0x0F;
            //   eor.w r3,r0,#0x3C; bic.w r4,r0,#0xF0; orn.w r5,r0,#0x0F;
            //   svc.  All immediates are '00'-pattern byte forms.
            clear_rom_head;
            u_rom.mem[0] = 32'h2000_1000;
            u_rom.mem[1] = 32'h0000_0009;
            poke_hw(32'h08, 16'hF240); poke_hw(32'h0A, 16'h00F0);
            poke_hw(32'h0C, 16'hF000); poke_hw(32'h0E, 16'h013C);
            poke_hw(32'h10, 16'hF040); poke_hw(32'h12, 16'h020F);
            poke_hw(32'h14, 16'hF080); poke_hw(32'h16, 16'h033C);
            poke_hw(32'h18, 16'hF020); poke_hw(32'h1A, 16'h04F0);
            poke_hw(32'h1C, 16'hF060); poke_hw(32'h1E, 16'h050F);
            poke_hw(32'h20, 16'hDF00);
            do_reset;
            run_to_halt(300, ok);
            check(ok, "s27: no halt within cycle cap");
            if (ok) begin
                check(halt_cause === HALT_SVC, "s27: halt cause != SVC");
                chk_reg(0,  32'h0000_00F0, "s27 movw");
                chk_reg(1,  32'h0000_0030, "s27 and  F0&3C");
                chk_reg(2,  32'h0000_00FF, "s27 orr  F0|0F");
                chk_reg(3,  32'h0000_00CC, "s27 eor  F0^3C");
                chk_reg(4,  32'h0000_0000, "s27 bic  F0&~F0");
                chk_reg(5,  32'hFFFF_FFF0, "s27 orn  F0|~0F");
            end

            // s28: ThumbExpandImm_C pattern classes.  One mov.w per class:
            // imm12 0x377 (0xXXXXXXXX), 0x177 (0x00XX00XX), 0x277
            // (0xXX00XX00), 0x301, 0x080 (0x000000XX), then rotations
            // 0xF80 (r=31), 0xD80 (r=27), 0x400 (r=8), 0x440 (r=8).
            clear_rom_head;
            u_rom.mem[0] = 32'h2000_1000;
            u_rom.mem[1] = 32'h0000_0009;
            poke_hw(32'h08, 16'hF04F); poke_hw(32'h0A, 16'h3077);
            poke_hw(32'h0C, 16'hF04F); poke_hw(32'h0E, 16'h1177);
            poke_hw(32'h10, 16'hF04F); poke_hw(32'h12, 16'h2277);
            poke_hw(32'h14, 16'hF04F); poke_hw(32'h16, 16'h3301);
            poke_hw(32'h18, 16'hF04F); poke_hw(32'h1A, 16'h0480);
            poke_hw(32'h1C, 16'hF44F); poke_hw(32'h1E, 16'h7580);
            poke_hw(32'h20, 16'hF44F); poke_hw(32'h22, 16'h5680);
            poke_hw(32'h24, 16'hF04F); poke_hw(32'h26, 16'h4700);
            poke_hw(32'h28, 16'hF04F); poke_hw(32'h2A, 16'h4C40);
            poke_hw(32'h2C, 16'hDF00);
            do_reset;
            run_to_halt(400, ok);
            check(ok, "s28: no halt within cycle cap");
            if (ok) begin
                check(halt_cause === HALT_SVC, "s28: halt cause != SVC");
                chk_reg(0,  32'h7777_7777, "s28 0xXXXXXXXX");
                chk_reg(1,  32'h0077_0077, "s28 0x00XX00XX");
                chk_reg(2,  32'h7700_7700, "s28 0xXX00XX00");
                chk_reg(3,  32'h0101_0101, "s28 0xXXXXXXXX b");
                chk_reg(4,  32'h0000_0080, "s28 0x000000XX");
                chk_reg(5,  32'h0000_0100, "s28 rot 31");
                chk_reg(6,  32'h0000_1000, "s28 rot 27");
                chk_reg(7,  32'h8000_0000, "s28 rot 8");
                chk_reg(12, 32'hC000_0000, "s28 rot 8b");
            end

            // s29: flag behaviour.  Logical forms (MOV/MOVN/TST/TEQ and the
            // S=1 logical ops) take C from the expansion: rotation ->
            // imm32<31>, '00'-pattern -> carry-in passthrough; V is never
            // written.  Arithmetic forms take C/V from AddWithCarry.
            // s29a: movs.w r0,#0x80000000 — rot 8: N=1 Z=0 C=1, V stays 0.
            run_hw_image("s29a movs rot8",
                         16'hF05F, 16'h4000, 16'hDF00, 16'h0000,
                         16'h0000, 3, HALT_SVC);
            check(u_core.n_flag === 1'b1, "s29a: N != 1");
            check(u_core.z_flag === 1'b0, "s29a: Z != 0");
            check(u_core.c_flag === 1'b1, "s29a: C != 1 (rot-8 carry)");
            check(u_core.v_flag === 1'b0, "s29a: V != 0");
            chk_reg(0, 32'h8000_0000, "s29a");
            // s29b: '00'-pattern passthrough — the second movs keeps C=1
            // from the first (rotation) instruction.
            run_hw_image("s29b movs pass-carry",
                         16'hF05F, 16'h4000, 16'hF05F, 16'h0180,
                         16'hDF00, 5, HALT_SVC);
            check(u_core.c_flag === 1'b1, "s29b: C != 1 (passthrough)");
            check(u_core.n_flag === 1'b0, "s29b: N != 0");
            chk_reg(1, 32'h0000_0080, "s29b");
            // s29c: tst.w r0,#0xC0 with r0=0x30 -> Z=1, C passthrough (0).
            run_hw_image("s29c tst",
                         16'hF240, 16'h0030, 16'hF010, 16'h0FC0,
                         16'hDF00, 5, HALT_SVC);
            check(u_core.z_flag === 1'b1, "s29c: Z != 1");
            check(u_core.n_flag === 1'b0, "s29c: N != 0");
            check(u_core.c_flag === 1'b0, "s29c: C != 0 (passthrough)");
            check(u_core.v_flag === 1'b0, "s29c: V != 0 (unchanged)");
            // s29d: cmp.w r0,#0x31 with r0=0x30 -> borrow: N=1 C=0 V=0.
            run_hw_image("s29d cmp borrow",
                         16'hF240, 16'h0030, 16'hF1B0, 16'h0F31,
                         16'hDF00, 5, HALT_SVC);
            check(u_core.n_flag === 1'b1, "s29d: N != 1");
            check(u_core.c_flag === 1'b0, "s29d: C != 0 (borrow)");
            check(u_core.v_flag === 1'b0, "s29d: V != 0");
            // s29e: cmn.w r0,#0x80000000 with r0=0x80000000 -> wraps to 0
            // with C=1 (unsigned carry-out) and V=1 (signed overflow:
            // min-int + min-int); N=0, Z=1.
            run_hw_image("s29e cmn ovf",
                         16'hF05F, 16'h4000, 16'hF110, 16'h4F00,
                         16'hDF00, 5, HALT_SVC);
            check(u_core.z_flag === 1'b1, "s29e: Z != 1");
            check(u_core.c_flag === 1'b1, "s29e: C != 1");
            check(u_core.v_flag === 1'b1, "s29e: V != 1 (signed ovf)");
            check(u_core.n_flag === 1'b0, "s29e: N != 0");
            // s29f: mvn.w r0,#0 -> 0xFFFFFFFF; adds.w r0,r0,#1 wraps:
            // r0=0 Z=1 C=1 V=0.
            run_hw_image("s29f mvn+adds",
                         16'hF06F, 16'h0000, 16'hF110, 16'h0001,
                         16'hDF00, 5, HALT_SVC);
            check(u_core.z_flag === 1'b1, "s29f: Z != 1");
            check(u_core.c_flag === 1'b1, "s29f: C != 1");
            chk_reg(0, 32'h0000_0000, "s29f");
            // s29g: sbcs.w r2,r1,#2 with r1=1, C=0 -> r2 = 1-2-1 = -2,
            // C=0 (borrow), N=1, V=0.
            run_hw_image("s29g sbcs",
                         16'hF240, 16'h0101, 16'hF171, 16'h0202,
                         16'hDF00, 5, HALT_SVC);
            chk_reg(2, 32'hFFFF_FFFE, "s29g");
            check(u_core.c_flag === 1'b0, "s29g: C != 0 (borrow)");
            check(u_core.n_flag === 1'b1, "s29g: N != 1");
            // s29h: rsbs.w r1,r0,#3 with r0=10 -> r1 = 3-10 = -7,
            // N=1 C=0 V=0.
            run_hw_image("s29h rsbs",
                         16'hF240, 16'h000A, 16'hF1D0, 16'h0103,
                         16'hDF00, 5, HALT_SVC);
            chk_reg(1, 32'hFFFF_FFF9, "s29h");
            check(u_core.c_flag === 1'b0, "s29h: C != 0 (borrow)");
            check(u_core.v_flag === 1'b0, "s29h: V != 0");

            // s30: UNPREDICTABLE register corners -> UNDEF halts (the
            // deterministic choice documented in the file header).  gas
            // rejects every one of these encodings, so they are poked
            // directly (mnemonic comments give the source-level intent).
            run_hw_image("s30a and d13",   16'hF001, 16'h0D08, 16'h0000,
                         16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s30b and n13",   16'hF00D, 16'h0008, 16'h0000,
                         16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s30c orr n13",   16'hF04D, 16'h0008, 16'h0000,
                         16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s30d add d13",   16'hF101, 16'h0D08, 16'h0000,
                         16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s30e addsp d15", 16'hF10D, 16'h0F08, 16'h0000,
                         16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s30f mov d15",   16'hF04F, 16'h0F08, 16'h0000,
                         16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s30g movs d13",  16'hF05F, 16'h0D08, 16'h0000,
                         16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s30h exp 0x100", 16'hF04F, 16'h1000, 16'h0000,
                         16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s30h2 exp 0x200", 16'hF04F, 16'h2000, 16'h0000,
                         16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s30h3 exp 0x300", 16'hF04F, 16'h3000, 16'h0000,
                         16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s30i tst n15",   16'hF01F, 16'h0F08, 16'h0000,
                         16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s30j tst n13",   16'hF01D, 16'h0F08, 16'h0000,
                         16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s30k cmp n15",   16'hF1BF, 16'h0F08, 16'h0000,
                         16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s30l rsb n13",   16'hF1CD, 16'h0008, 16'h0000,
                         16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s30m eor d15",   16'hF081, 16'h0F08, 16'h0000,
                         16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s30n bic d15",   16'hF021, 16'h0F08, 16'h0000,
                         16'h0000, 16'h0000, 2, HALT_UNDEF);

            // s31: ADD/SUB (SP +- immediate) T3 — Rn==13 redirects here and
            // d==13 is LEGAL (unlike the plain forms).  SP starts at
            // 0x20001000 (the poked initial MSP).
            run_hw_image("s31 sp forms",
                         16'hF10D, 16'h0008, 16'hF1AD, 16'h0D08,
                         16'hDF00, 5, HALT_SVC);
            chk_reg(0,  32'h2000_1008, "s31 add sp,#8");
            chk_reg(13, 32'h2000_0FF8, "s31 sub sp,#8");

            // s32: CMP/CMN allow Rn==13 (SP) — the legal contrast to the
            // TST/TEQ n==13 UNDEF above.  0x20001000 - 8: C=1 (no borrow),
            // N=0 Z=0 V=0.
            run_hw_image("s32 cmp sp",
                         16'hF1BD, 16'h0F08, 16'hDF00, 16'h0000,
                         16'h0000, 3, HALT_SVC);
            check(u_core.c_flag === 1'b1, "s32: C != 1");
            check(u_core.z_flag === 1'b0, "s32: Z != 0");
            check(u_core.n_flag === 1'b0, "s32: N != 0");
            check(u_core.v_flag === 1'b0, "s32: V != 0");

            // s34: 32-bit modified-imm inside an IT block.  The 32-bit forms
            // honour S unconditionally (no !InITBlock() rule in their
            // preambles), so movs.w in an executing slot writes flags —
            // unlike 16-bit movs, which is UNDEF there (s6).  The setup is
            // movs r0,#0 (Z=1) so the "it eq" slot executes.
            run_hw_image("s34a mov.w in it",
                         16'h2000, 16'hBF08, 16'hF44F, 16'h7180,
                         16'hDF00, 5, HALT_SVC);
            chk_reg(1, 32'h0000_0100, "s34a");
            check(u_core.itstate === 8'd0, "s34a: ITSTATE not cleared");
            run_hw_image("s34b movs.w in it",
                         16'h2000, 16'hBF08, 16'hF05F, 16'h0100,
                         16'hDF00, 5, HALT_SVC);
            chk_reg(1, 32'h0000_0000, "s34b");
            check(u_core.z_flag === 1'b1, "s34b: Z != 1 (S in IT slot)");

            // ---- Phase 5 step 4: data processing (plain binary immediate) --
            // hw1 = 11110 i op[4:0] Rn with op = ir[8:4] (00000 = Add Wide /
            // ADDW, 01010 = Subtract Wide / SUBW); hw2 = 0 imm3 Rd imm8;
            // imm32 = ZeroExtend(imm12), imm12 = i:imm3:imm8.  The T4 forms
            // carry NO S bit (no flags, no IT restrictions); Rn == 1111
            // redirects either op to the 32-bit ADR (Align(PC,4) base).

            // s35: ADDW/SUBW arithmetic, imm12 zero-extension and the i bit,
            //      plus the no-flags rule.  movs r0,#0 sets Z=1; the following
            //      addw/subw results would flip Z/N if flags were written, so
            //      Z=1/N=0 at the end proves the T4 forms leave flags alone.
            clear_rom_head;
            u_rom.mem[0] = 32'h2000_1000;
            u_rom.mem[1] = 32'h0000_0009;
            poke_hw(32'h08, 16'h2000);                          // movs r0,#0 (Z=1)
            poke_hw(32'h0A, 16'hF200); poke_hw(32'h0C, 16'h0101); // addw r1,r0,#1
            poke_hw(32'h0E, 16'hF2A0); poke_hw(32'h10, 16'h0201); // subw r2,r0,#1 -> -1
            poke_hw(32'h12, 16'hF201); poke_hw(32'h14, 16'h1323); // addw r3,r1,#0x123
            poke_hw(32'h16, 16'hF601); poke_hw(32'h18, 16'h0400); // addw r4,r1,#0x800 (i=1)
            poke_hw(32'h1A, 16'hF601); poke_hw(32'h1C, 16'h75FF); // addw r5,r1,#0xfff (i=1)
            poke_hw(32'h1E, 16'hDF00);                          // svc
            do_reset;
            run_to_halt(300, ok);
            check(ok, "s35: no halt within cycle cap");
            if (ok) begin
                check(halt_cause === HALT_SVC, "s35: halt cause != SVC");
                chk_reg(1, 32'h0000_0001, "s35 addw r1,r0,#1");
                chk_reg(2, 32'hFFFF_FFFF, "s35 subw r2,r0,#1");
                chk_reg(3, 32'h0000_0124, "s35 addw r3,r1,#0x123");
                chk_reg(4, 32'h0000_0801, "s35 addw r4,r1,#0x800");
                chk_reg(5, 32'h0000_1000, "s35 addw r5,r1,#0xfff");
                check(u_core.z_flag === 1'b1, "s35: Z changed by addw/subw");
                check(u_core.n_flag === 1'b0, "s35: N changed by addw/subw");
            end

            // s36: ADDW/SUBW with Rn == SP (legal here, unlike the 16-bit SP
            //      forms) and high Rd (R8/R12).  SP starts at 0x20001000.
            clear_rom_head;
            u_rom.mem[0] = 32'h2000_1000;
            u_rom.mem[1] = 32'h0000_0009;
            poke_hw(32'h08, 16'hF20D); poke_hw(32'h0A, 16'h1D00); // addw sp,sp,#0x100
            poke_hw(32'h0C, 16'hF2AD); poke_hw(32'h0E, 16'h1D00); // subw sp,sp,#0x100
            poke_hw(32'h10, 16'hF200); poke_hw(32'h12, 16'h0C08); // addw r12,r0,#8
            poke_hw(32'h14, 16'hF201); poke_hw(32'h16, 16'h0808); // addw r8,r1,#8
            poke_hw(32'h18, 16'hF2A1); poke_hw(32'h1A, 16'h0108); // subw r1,r1,#8
            poke_hw(32'h1C, 16'hDF00);                           // svc
            do_reset;
            run_to_halt(300, ok);
            check(ok, "s36: no halt within cycle cap");
            if (ok) begin
                check(halt_cause === HALT_SVC, "s36: halt cause != SVC");
                chk_reg(13, 32'h2000_1000, "s36 addw/subw sp,#0x100");
                chk_reg(12, 32'h0000_0008, "s36 addw r12,r0,#8");
                chk_reg(8,  32'h0000_0008, "s36 addw r8,r1,#8");
                chk_reg(1,  32'hFFFF_FFF8, "s36 subw r1,r1,#8");
            end

            // s37: 32-bit ADR (ADD form, Rn == 1111): Rd = Align(epc+4,4) +
            //      imm12.  adr.w r0 at 0x08 (imm=4) -> 0x0C+4 = 0x10;
            //      adr.w r1 at 0x0C (imm=0x800, i=1) -> 0x10+0x800 = 0x810.
            //      The target addresses need not hold anything (ADR only
            //      computes an address).
            run_hw_image("s37 adr.w add form",
                         16'hF20F, 16'h0004, 16'hF60F, 16'h0100,
                         16'hDF00, 5, HALT_SVC);
            chk_reg(0, 32'h0000_0010, "s37 adr.w r0,+4");
            chk_reg(1, 32'h0000_0810, "s37 adr.w r1,+0x800");

            // s38: 32-bit ADR (SUB form, op == Subtract Wide with Rn == 1111):
            //      a backward label.  adr.w r1 at 0x08: base = Align(0x0C,4)
            //      = 0x0C, imm=4 -> r1 = 0x0C - 4 = 0x08.  gas emits this as
            //      subw r1,pc,#4 (f2af 0104).
            run_hw_image("s38 adr.w sub form",
                         16'hF2AF, 16'h0104, 16'hDF00,
                         16'h0000, 16'h0000, 3, HALT_SVC);
            chk_reg(1, 32'h0000_0008, "s38 adr.w r1,-4 (SUB form)");

            // ---- Phase 5 step 5: LDR/STR (immediate) .W, Table A5-5/T3 ----
            // hw1 = 11111 000 1101 Rn (LDR) / 11111 000 1100 Rn (STR);
            // hw2 = Rt imm12; address = Rn + ZeroExtend(imm12).  Rn==13 is
            // the SP-relative form; LDR Rn==1111 is the literal form (step
            // 2), STR Rn==1111 and STR Rt==15 are UNDEF.  Rt==15 on LDR
            // takes LoadWritePC (S_LDR_W), which halts PCFAULT when the
            // loaded word's bit[0] is 0.

            // s39: LDR/STR .W with an Rn base: imm12 up to 4092 (beyond the
            //      16-bit 1020-byte limit), plus the store/read-back path.
            //      Base 0x20000800 comes from a literal pool (ldr r0,[pc,#20]
            //      at 0x08 -> Align(0x0C,4)+20 = 0x20).
            clear_sram;
            u_sram.mem[32'h200] = 32'hDEAD_BEEF;   // 0x20000800
            u_sram.mem[32'h201] = 32'h1234_5678;   // 0x20000804
            u_sram.mem[32'h5FF] = 32'hFEED_FACE;   // 0x200017FC (+4092)
            clear_rom_head;
            u_rom.mem[0] = 32'h2000_1000;
            u_rom.mem[1] = 32'h0000_0009;
            poke_hw(32'h08, 16'h4805);             // ldr r0,[pc,#20]
            poke_hw(32'h0A, 16'hF8D0); poke_hw(32'h0C, 16'h1000); // ldr.w r1,[r0]
            poke_hw(32'h0E, 16'hF8D0); poke_hw(32'h10, 16'h2004); // ldr.w r2,[r0,#4]
            poke_hw(32'h12, 16'hF8C0); poke_hw(32'h14, 16'h2008); // str.w r2,[r0,#8]
            poke_hw(32'h16, 16'hF8D0); poke_hw(32'h18, 16'h3008); // ldr.w r3,[r0,#8]
            poke_hw(32'h1A, 16'hF8D0); poke_hw(32'h1C, 16'h4FFC); // ldr.w r4,[r0,#4092]
            poke_hw(32'h1E, 16'hDF00);             // svc
            u_rom.mem[8] = 32'h2000_0800;          // literal at 0x20
            do_reset;
            run_to_halt(300, ok);
            check(ok, "s39: no halt within cycle cap");
            if (ok) begin
                check(halt_cause === HALT_SVC, "s39: halt cause != SVC");
                chk_reg(0, 32'h2000_0800, "s39 base via literal");
                chk_reg(1, 32'hDEAD_BEEF, "s39 ldr.w r1,[r0]");
                chk_reg(2, 32'h1234_5678, "s39 ldr.w r2,[r0,#4]");
                chk_reg(3, 32'h1234_5678, "s39 ldr.w r3,[r0,#8] (store back)");
                chk_reg(4, 32'hFEED_FACE, "s39 ldr.w r4,[r0,#4092]");
                chk_word(32'h202, 32'h1234_5678, "s39 str.w r2,[r0,#8]");
            end

            // s40: SP-relative .W (Rn == 13): sp = 0x20001000 (the poked
            //      initial MSP).  [sp,#1024] = 0x20001400 (word 0x500),
            //      [sp,#1028] = 0x20001404 (word 0x501).
            clear_sram;
            u_sram.mem[32'h500] = 32'hCAFE_BABE;
            clear_rom_head;
            u_rom.mem[0] = 32'h2000_1000;
            u_rom.mem[1] = 32'h0000_0009;
            poke_hw(32'h08, 16'h2134);             // movs r1,#0x34
            poke_hw(32'h0A, 16'hF8DD); poke_hw(32'h0C, 16'h0400); // ldr.w r0,[sp,#1024]
            poke_hw(32'h0E, 16'hF8CD); poke_hw(32'h10, 16'h1404); // str.w r1,[sp,#1028]
            poke_hw(32'h12, 16'hF8DD); poke_hw(32'h14, 16'h2404); // ldr.w r2,[sp,#1028]
            poke_hw(32'h16, 16'hDF00);             // svc
            do_reset;
            run_to_halt(300, ok);
            check(ok, "s40: no halt within cycle cap");
            if (ok) begin
                check(halt_cause === HALT_SVC, "s40: halt cause != SVC");
                chk_reg(0, 32'hCAFE_BABE, "s40 ldr.w r0,[sp,#1024]");
                chk_reg(2, 32'h0000_0034, "s40 ldr.w r2,[sp,#1028] (store back)");
                chk_word(32'h501, 32'h0000_0034, "s40 str.w r1,[sp,#1028]");
                chk_word(32'h500, 32'hCAFE_BABE, "s40 [sp,#1024] untouched");
            end

            // s41: LoadWritePC via ldr.w pc (Rt == 15).  s41a: the loaded
            //      word (0x11, bit[0]==1) redirects PC to 0x10 — the BKPTs
            //      at 0x0A/0x0C/0x0E prove the jump happened (executing any
            //      of them would halt BKPT, not SVC).  s41b: a zero word
            //      (bit[0]==0) halts PCFAULT.
            clear_sram;
            u_sram.mem[32'h400] = 32'h0000_0011;   // 0x20001000 (sp+0)
            u_sram.mem[32'h401] = 32'h0000_0000;   // 0x20001004 (sp+4)
            clear_rom_head;
            u_rom.mem[0] = 32'h2000_1000;
            u_rom.mem[1] = 32'h0000_0009;
            poke_hw(32'h08, 16'hF8DD); poke_hw(32'h0A, 16'hF000); // ldr.w pc,[sp]
            poke_hw(32'h0C, 16'hBE00); poke_hw(32'h0E, 16'hBE00); // (skipped)
            poke_hw(32'h10, 16'hDF00);             // svc at 0x10
            do_reset;
            run_to_halt(300, ok);
            check(ok, "s41a: no halt within cycle cap");
            if (ok)
                check(halt_cause === HALT_SVC, "s41a: halt cause != SVC");
            clear_rom_head;
            u_rom.mem[0] = 32'h2000_1000;
            u_rom.mem[1] = 32'h0000_0009;
            poke_hw(32'h08, 16'hF8DD); poke_hw(32'h0A, 16'hF004); // ldr.w pc,[sp,#4]
            do_reset;
            run_to_halt(300, ok);
            check(ok, "s41b: no halt within cycle cap");
            if (ok)
                check(halt_cause === HALT_PCFAULT, "s41b: halt cause != PCFAULT");

            // s42: UNDEF guards around the new arms: STR Rn==1111 (f8cf),
            //      STR Rt==1111 (f8c0 f000), and the step-7 byte/halfword
            //      corners: STRB Rn==1111 (f88f), STRB Rt==1111 (f881
            //      f000) and LDRB Rt==1101 (f891 d000).
            run_hw_image("s42a str rn15",   16'hF8CF, 16'h0000, 16'h0000,
                         16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s42b str rt15",   16'hF8C0, 16'hF000, 16'h0000,
                         16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s42c strb rn15",  16'hF88F, 16'h0000, 16'h0000,
                         16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s42d strb rt15",  16'hF881, 16'hF000, 16'h0000,
                         16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s42e ldrb rt13",  16'hF891, 16'hD000, 16'h0000,
                         16'h0000, 16'h0000, 2, HALT_UNDEF);

            // ---- Phase 5 step 6: data processing (shifted register),
            //      Table A5-22 ----
            // hw1 = 11101 0 op[4:0] S Rn; hw2 = 0 imm3 Rd imm2 type Rm;
            // operand2 = Shift(Rm, type, imm3:imm2).  Aliases: Rd==15&&S ->
            // TST/TEQ/CMP/CMN (flags only, result discarded); Rn==15 for
            // ORR/ORN -> MOV/MVN (operand1 fed zero, the shell honours the
            // shift field); Rn==13 for ADD/SUB -> the SP +- register forms
            // (Rd==13 requires LSL <= 3).  Every byte pair below was
            // verified against arm-none-eabi-as (docs/ENCODINGS.md).

            // s43: the five logical ops (unshifted, no flags).  r0 =
            //      0x0F0F0F0F and r2 = 0x00FF00FF come from a literal pool
            //      (ldr at 0x08/0x0A -> 0x24/0x28).  svc sits at 0x20, right
            //      after the last instruction, so execution never falls into
            //      the pool (the pool words decode as shift immediates that
            //      would clobber r7).
            clear_sram;
            clear_rom_head;
            u_rom.mem[0] = 32'h2000_1000;
            u_rom.mem[1] = 32'h0000_0009;
            poke_hw(32'h08, 16'h4806);             // ldr r0,[pc,#24] -> 0x24
            poke_hw(32'h0A, 16'h4A07);             // ldr r2,[pc,#28] -> 0x28
            poke_hw(32'h0C, 16'hEA00); poke_hw(32'h0E, 16'h0302); // and.w r3,r0,r2
            poke_hw(32'h10, 16'hEA40); poke_hw(32'h12, 16'h0402); // orr.w r4,r0,r2
            poke_hw(32'h14, 16'hEA80); poke_hw(32'h16, 16'h0502); // eor.w r5,r0,r2
            poke_hw(32'h18, 16'hEA20); poke_hw(32'h1A, 16'h0602); // bic.w r6,r0,r2
            poke_hw(32'h1C, 16'hEA60); poke_hw(32'h1E, 16'h0702); // orn.w r7,r0,r2
            poke_hw(32'h20, 16'hDF00);             // svc
            u_rom.mem[9] = 32'h0F0F_0F0F;          // pool word at 0x24
            u_rom.mem[10] = 32'h00FF_00FF;         // pool word at 0x28
            do_reset;
            run_to_halt(300, ok);
            check(ok, "s43: no halt within cycle cap");
            if (ok) begin
                check(halt_cause === HALT_SVC, "s43: halt cause != SVC");
                chk_reg(0, 32'h0F0F_0F0F, "s43 r0 via literal");
                chk_reg(2, 32'h00FF_00FF, "s43 r2 via literal");
                chk_reg(3, 32'h000F_000F, "s43 and.w");
                chk_reg(4, 32'h0FFF_0FFF, "s43 orr.w");
                chk_reg(5, 32'h0FF0_0FF0, "s43 eor.w");
                chk_reg(6, 32'h0F00_0F00, "s43 bic.w");
                chk_reg(7, 32'hFF0F_FF0F, "s43 orn.w");
            end

            // s44: all four shift types plus the edge amounts: lsl #31,
            //      lsr/asr #31, ror #31 (on r2: bit31 wraps to bit0), rrx
            //      (C=0 at reset), lsr/asr #0 (== #32 per DecodeImmShift)
            //      and lsl #0 passthrough.  r1 = 1, r2 = 0x80000000 from the
            //      pool (0x30/0x34); r0 = 0.
            clear_sram;
            clear_rom_head;
            u_rom.mem[0] = 32'h2000_1000;
            u_rom.mem[1] = 32'h0000_0009;
            poke_hw(32'h08, 16'h4909);             // ldr r1,[pc,#36] -> 0x30
            poke_hw(32'h0A, 16'h4A0A);             // ldr r2,[pc,#40] -> 0x34
            poke_hw(32'h0C, 16'hEB00); poke_hw(32'h0E, 16'h73C1); // add.w r3,r0,r1,lsl #31
            poke_hw(32'h10, 16'hEB00); poke_hw(32'h12, 16'h74D2); // add.w r4,r0,r2,lsr #31
            poke_hw(32'h14, 16'hEB00); poke_hw(32'h16, 16'h75E2); // add.w r5,r0,r2,asr #31
            poke_hw(32'h18, 16'hEB00); poke_hw(32'h1A, 16'h76F2); // add.w r6,r0,r2,ror #31
            poke_hw(32'h1C, 16'hEB00); poke_hw(32'h1E, 16'h0731); // add.w r7,r0,r1,rrx
            poke_hw(32'h20, 16'hEB00); poke_hw(32'h22, 16'h0812); // add.w r8,r0,r2,lsr #0
            poke_hw(32'h24, 16'hEB00); poke_hw(32'h26, 16'h0922); // add.w r9,r0,r2,asr #0
            poke_hw(32'h28, 16'hEB01); poke_hw(32'h2A, 16'h0A01); // add.w r10,r1,r1,lsl #0
            poke_hw(32'h2C, 16'hDF00);             // svc
            u_rom.mem[12] = 32'h0000_0001;         // pool word at 0x30
            u_rom.mem[13] = 32'h8000_0000;         // pool word at 0x34
            do_reset;
            run_to_halt(300, ok);
            check(ok, "s44: no halt within cycle cap");
            if (ok) begin
                check(halt_cause === HALT_SVC, "s44: halt cause != SVC");
                chk_reg(1,  32'h0000_0001, "s44 r1 via literal");
                chk_reg(2,  32'h8000_0000, "s44 r2 via literal");
                chk_reg(3,  32'h8000_0000, "s44 lsl #31");
                chk_reg(4,  32'h0000_0001, "s44 lsr #31");
                chk_reg(5,  32'hFFFF_FFFF, "s44 asr #31");
                chk_reg(6,  32'h0000_0001, "s44 ror #31 (bit31->bit0)");
                chk_reg(7,  32'h0000_0000, "s44 rrx (C=0)");
                chk_reg(8,  32'h0000_0000, "s44 lsr #0 == #32");
                chk_reg(9,  32'hFFFF_FFFF, "s44 asr #0 == #32");
                chk_reg(10, 32'h0000_0002, "s44 lsl #0 passthrough");
            end

            // s45: flag-setting forms (AddWithCarry for the arithmetic ops,
            //      shifter carry for the logical ones, V unchanged).  Each
            //      sub-run ends at svc so the final flag state is observable.
            //      Note SBC subtracts ~C (CPSR.C is the no-borrow flag after
            //      a subtract): with C=1 set up by adds, sbcs 0,0,0 -> 0.
            // s45a: adds carry-out: 0xFFFFFFFF + 0xFFFFFFFF = 0xFFFFFFFE,
            //       N=1 Z=0 C=1 V=0.
            clear_sram;
            clear_rom_head;
            u_rom.mem[0] = 32'h2000_1000;
            u_rom.mem[1] = 32'h0000_0009;
            poke_hw(32'h08, 16'hF64F); poke_hw(32'h0A, 16'h71FF); // movw r1,#0xFFFF
            poke_hw(32'h0C, 16'hF6CF); poke_hw(32'h0E, 16'h71FF); // movt r1,#0xFFFF
            poke_hw(32'h10, 16'hEB11); poke_hw(32'h12, 16'h0201); // adds.w r2,r1,r1
            poke_hw(32'h14, 16'hDF00);             // svc
            do_reset;
            run_to_halt(300, ok);
            check(ok, "s45a: no halt within cycle cap");
            if (ok) begin
                check(halt_cause === HALT_SVC, "s45a: halt cause != SVC");
                chk_reg(2, 32'hFFFF_FFFE, "s45a adds.w result");
                check(u_core.n_flag === 1'b1 && u_core.z_flag === 1'b0 &&
                      u_core.c_flag === 1'b1 && u_core.v_flag === 1'b0,
                      "s45a adds flags N=1 Z=0 C=1 V=0");
            end

            // s45b: subs borrow: 1 - 2 = 0xFFFFFFFF, N=1 Z=0 C=0 V=0.
            clear_rom_head;
            u_rom.mem[0] = 32'h2000_1000;
            u_rom.mem[1] = 32'h0000_0009;
            poke_hw(32'h08, 16'hF240); poke_hw(32'h0A, 16'h0101); // movw r1,#1
            poke_hw(32'h0C, 16'hF240); poke_hw(32'h0E, 16'h0202); // movw r2,#2
            poke_hw(32'h10, 16'hEBB1); poke_hw(32'h12, 16'h0302); // subs.w r3,r1,r2
            poke_hw(32'h14, 16'hDF00);             // svc
            do_reset;
            run_to_halt(300, ok);
            check(ok, "s45b: no halt within cycle cap");
            if (ok) begin
                check(halt_cause === HALT_SVC, "s45b: halt cause != SVC");
                chk_reg(3, 32'hFFFF_FFFF, "s45b subs.w result");
                check(u_core.n_flag === 1'b1 && u_core.z_flag === 1'b0 &&
                      u_core.c_flag === 1'b0 && u_core.v_flag === 1'b0,
                      "s45b subs flags N=1 Z=0 C=0 V=0");
            end

            // s45c: adds signed overflow: 0x7FFFFFFF + 1 = 0x80000000,
            //       N=1 Z=0 C=0 V=1.
            clear_rom_head;
            u_rom.mem[0] = 32'h2000_1000;
            u_rom.mem[1] = 32'h0000_0009;
            poke_hw(32'h08, 16'hF64F); poke_hw(32'h0A, 16'h71FF); // movw r1,#0xFFFF
            poke_hw(32'h0C, 16'hF6C7); poke_hw(32'h0E, 16'h71FF); // movt r1,#0x7FFF
            poke_hw(32'h10, 16'hF240); poke_hw(32'h12, 16'h0201); // movw r2,#1
            poke_hw(32'h14, 16'hEB11); poke_hw(32'h16, 16'h0302); // adds.w r3,r1,r2
            poke_hw(32'h18, 16'hDF00);             // svc
            do_reset;
            run_to_halt(300, ok);
            check(ok, "s45c: no halt within cycle cap");
            if (ok) begin
                check(halt_cause === HALT_SVC, "s45c: halt cause != SVC");
                chk_reg(3, 32'h8000_0000, "s45c adds.w result");
                check(u_core.n_flag === 1'b1 && u_core.z_flag === 1'b0 &&
                      u_core.c_flag === 1'b0 && u_core.v_flag === 1'b1,
                      "s45c adds flags N=1 Z=0 C=0 V=1");
            end

            // s45d: adc with C=1 (set by adds): 0 + 0 + 1 = 1, C=0.
            // s45e: sbc with C=1: 0 - 0 - ~1 = 0, Z=1 C=1.
            // s45f: rsb: 2 - 1 = 1, C=1.
            // s45g: eors (logical S): C passes through unchanged (LSL #0),
            //       Z=1 from the zero result.
            clear_rom_head;
            u_rom.mem[0] = 32'h2000_1000;
            u_rom.mem[1] = 32'h0000_0009;
            poke_hw(32'h08, 16'hF64F); poke_hw(32'h0A, 16'h71FF); // movw r1,#0xFFFF
            poke_hw(32'h0C, 16'hF6CF); poke_hw(32'h0E, 16'h71FF); // movt r1,#0xFFFF
            poke_hw(32'h10, 16'hEB11); poke_hw(32'h12, 16'h0201); // adds.w r2,r1,r1 (C=1)
            poke_hw(32'h14, 16'hEB50); poke_hw(32'h16, 16'h0300); // adcs.w r3,r0,r0
            poke_hw(32'h18, 16'hDF00);             // svc
            do_reset;
            run_to_halt(300, ok);
            check(ok, "s45d: no halt within cycle cap");
            if (ok) begin
                check(halt_cause === HALT_SVC, "s45d: halt cause != SVC");
                chk_reg(3, 32'h0000_0001, "s45d adcs.w result");
                check(u_core.n_flag === 1'b0 && u_core.z_flag === 1'b0 &&
                      u_core.c_flag === 1'b0 && u_core.v_flag === 1'b0,
                      "s45d adcs flags N=0 Z=0 C=0 V=0");
            end
            clear_rom_head;
            u_rom.mem[0] = 32'h2000_1000;
            u_rom.mem[1] = 32'h0000_0009;
            poke_hw(32'h08, 16'hF64F); poke_hw(32'h0A, 16'h71FF); // movw r1,#0xFFFF
            poke_hw(32'h0C, 16'hF6CF); poke_hw(32'h0E, 16'h71FF); // movt r1,#0xFFFF
            poke_hw(32'h10, 16'hEB11); poke_hw(32'h12, 16'h0201); // adds.w r2,r1,r1 (C=1)
            poke_hw(32'h14, 16'hEB70); poke_hw(32'h16, 16'h0300); // sbcs.w r3,r0,r0
            poke_hw(32'h18, 16'hDF00);             // svc
            do_reset;
            run_to_halt(300, ok);
            check(ok, "s45e: no halt within cycle cap");
            if (ok) begin
                check(halt_cause === HALT_SVC, "s45e: halt cause != SVC");
                chk_reg(3, 32'h0000_0000, "s45e sbcs.w result (0-0-~1)");
                check(u_core.n_flag === 1'b0 && u_core.z_flag === 1'b1 &&
                      u_core.c_flag === 1'b1 && u_core.v_flag === 1'b0,
                      "s45e sbcs flags N=0 Z=1 C=1 V=0");
            end
            clear_rom_head;
            u_rom.mem[0] = 32'h2000_1000;
            u_rom.mem[1] = 32'h0000_0009;
            poke_hw(32'h08, 16'hF240); poke_hw(32'h0A, 16'h0101); // movw r1,#1
            poke_hw(32'h0C, 16'hF240); poke_hw(32'h0E, 16'h0202); // movw r2,#2
            poke_hw(32'h10, 16'hEBD1); poke_hw(32'h12, 16'h0302); // rsbs.w r3,r1,r2
            poke_hw(32'h14, 16'hDF00);             // svc
            do_reset;
            run_to_halt(300, ok);
            check(ok, "s45f: no halt within cycle cap");
            if (ok) begin
                check(halt_cause === HALT_SVC, "s45f: halt cause != SVC");
                chk_reg(3, 32'h0000_0001, "s45f rsbs.w result (2-1)");
                check(u_core.n_flag === 1'b0 && u_core.z_flag === 1'b0 &&
                      u_core.c_flag === 1'b1 && u_core.v_flag === 1'b0,
                      "s45f rsbs flags N=0 Z=0 C=1 V=0");
            end
            clear_rom_head;
            u_rom.mem[0] = 32'h2000_1000;
            u_rom.mem[1] = 32'h0000_0009;
            poke_hw(32'h08, 16'hF64F); poke_hw(32'h0A, 16'h71FF); // movw r1,#0xFFFF
            poke_hw(32'h0C, 16'hF6CF); poke_hw(32'h0E, 16'h71FF); // movt r1,#0xFFFF
            poke_hw(32'h10, 16'hEB11); poke_hw(32'h12, 16'h0201); // adds.w r2,r1,r1 (C=1)
            poke_hw(32'h14, 16'hEA91); poke_hw(32'h16, 16'h0301); // eors.w r3,r1,r1
            poke_hw(32'h18, 16'hDF00);             // svc
            do_reset;
            run_to_halt(300, ok);
            check(ok, "s45g: no halt within cycle cap");
            if (ok) begin
                check(halt_cause === HALT_SVC, "s45g: halt cause != SVC");
                chk_reg(3, 32'h0000_0000, "s45g eors.w result");
                check(u_core.n_flag === 1'b0 && u_core.z_flag === 1'b1 &&
                      u_core.c_flag === 1'b1 && u_core.v_flag === 1'b0,
                      "s45g eors flags N=0 Z=1 C=1(passthru) V=0");
            end

            // s46: the compare/test aliases (Rd==15 && S): result discarded,
            //      flags set, V unchanged for TST/TEQ.
            // s46a: TST keeps V=1 from a prior adds overflow; C passes
            //       through (LSL #0 shifter carry).
            clear_sram;
            clear_rom_head;
            u_rom.mem[0] = 32'h2000_1000;
            u_rom.mem[1] = 32'h0000_0009;
            poke_hw(32'h08, 16'hF64F); poke_hw(32'h0A, 16'h71FF); // movw r1,#0xFFFF
            poke_hw(32'h0C, 16'hF6C7); poke_hw(32'h0E, 16'h71FF); // movt r1,#0x7FFF
            poke_hw(32'h10, 16'hF240); poke_hw(32'h12, 16'h0201); // movw r2,#1
            poke_hw(32'h14, 16'hEB11); poke_hw(32'h16, 16'h0302); // adds.w r3,r1,r2 (V=1)
            poke_hw(32'h18, 16'hEA10); poke_hw(32'h1A, 16'h0F01); // tst.w r0,r1
            poke_hw(32'h1C, 16'hDF00);             // svc
            do_reset;
            run_to_halt(300, ok);
            check(ok, "s46a: no halt within cycle cap");
            if (ok) begin
                check(halt_cause === HALT_SVC, "s46a: halt cause != SVC");
                chk_reg(3, 32'h8000_0000, "s46a r3 unchanged by tst");
                check(u_core.n_flag === 1'b0 && u_core.z_flag === 1'b1 &&
                      u_core.c_flag === 1'b0 && u_core.v_flag === 1'b1,
                      "s46a tst flags N=0 Z=1 C=0 V=1(unchanged)");
            end

            // s46b: CMP 10 - 3 = 7: N=0 Z=0 C=1 V=0.
            // s46c: CMN 0xFFFFFFFF + 1 = 0: N=0 Z=1 C=1 V=0.
            // s46d: TEQ x^x = 0 with C=1 set up: C passes through.
            clear_rom_head;
            u_rom.mem[0] = 32'h2000_1000;
            u_rom.mem[1] = 32'h0000_0009;
            poke_hw(32'h08, 16'hF240); poke_hw(32'h0A, 16'h010A); // movw r1,#10
            poke_hw(32'h0C, 16'hF240); poke_hw(32'h0E, 16'h0203); // movw r2,#3
            poke_hw(32'h10, 16'hEBB1); poke_hw(32'h12, 16'h0F02); // cmp.w r1,r2
            poke_hw(32'h14, 16'hDF00);             // svc
            do_reset;
            run_to_halt(300, ok);
            check(ok, "s46b: no halt within cycle cap");
            if (ok) begin
                check(halt_cause === HALT_SVC, "s46b: halt cause != SVC");
                check(u_core.n_flag === 1'b0 && u_core.z_flag === 1'b0 &&
                      u_core.c_flag === 1'b1 && u_core.v_flag === 1'b0,
                      "s46b cmp flags N=0 Z=0 C=1 V=0");
            end
            clear_rom_head;
            u_rom.mem[0] = 32'h2000_1000;
            u_rom.mem[1] = 32'h0000_0009;
            poke_hw(32'h08, 16'hF64F); poke_hw(32'h0A, 16'h71FF); // movw r1,#0xFFFF
            poke_hw(32'h0C, 16'hF6CF); poke_hw(32'h0E, 16'h71FF); // movt r1,#0xFFFF
            poke_hw(32'h10, 16'hF240); poke_hw(32'h12, 16'h0201); // movw r2,#1
            poke_hw(32'h14, 16'hEB11); poke_hw(32'h16, 16'h0F02); // cmn.w r1,r2
            poke_hw(32'h18, 16'hDF00);             // svc
            do_reset;
            run_to_halt(300, ok);
            check(ok, "s46c: no halt within cycle cap");
            if (ok) begin
                check(halt_cause === HALT_SVC, "s46c: halt cause != SVC");
                chk_reg(1, 32'hFFFF_FFFF, "s46c r1 unchanged by cmn");
                check(u_core.n_flag === 1'b0 && u_core.z_flag === 1'b1 &&
                      u_core.c_flag === 1'b1 && u_core.v_flag === 1'b0,
                      "s46c cmn flags N=0 Z=1 C=1 V=0");
            end
            clear_rom_head;
            u_rom.mem[0] = 32'h2000_1000;
            u_rom.mem[1] = 32'h0000_0009;
            poke_hw(32'h08, 16'hF64F); poke_hw(32'h0A, 16'h71FF); // movw r1,#0xFFFF
            poke_hw(32'h0C, 16'hF6CF); poke_hw(32'h0E, 16'h71FF); // movt r1,#0xFFFF
            poke_hw(32'h10, 16'hEB11); poke_hw(32'h12, 16'h0201); // adds.w r2,r1,r1 (C=1)
            poke_hw(32'h14, 16'hEA91); poke_hw(32'h16, 16'h0F01); // teq.w r3,r1,r1
            poke_hw(32'h18, 16'hDF00);             // svc
            do_reset;
            run_to_halt(300, ok);
            check(ok, "s46d: no halt within cycle cap");
            if (ok) begin
                check(halt_cause === HALT_SVC, "s46d: halt cause != SVC");
                check(u_core.n_flag === 1'b0 && u_core.z_flag === 1'b1 &&
                      u_core.c_flag === 1'b1 && u_core.v_flag === 1'b0,
                      "s46d teq flags N=0 Z=1 C=1(passthru) V=0");
            end

            // s47: MOV/MVN shells and the ADD/SUB SP forms.
            // s47a: add.w sp,sp,r1,lsl #2 / sub.w sp,sp,r1,lsl #2 around the
            //       reset MSP 0x20001000, mov.w r0,sp read-back, and the
            //       legal MOV-shell corners mov.w r13,r12 / mov.w r1,sp.
            clear_sram;
            clear_rom_head;
            u_rom.mem[0] = 32'h2000_1000;
            u_rom.mem[1] = 32'h0000_0009;
            poke_hw(32'h08, 16'hF240); poke_hw(32'h0A, 16'h0104); // movw r1,#4
            poke_hw(32'h0C, 16'hEB0D); poke_hw(32'h0E, 16'h0D81); // add.w sp,sp,r1,lsl #2
            poke_hw(32'h10, 16'hEA4F); poke_hw(32'h12, 16'h000D); // mov.w r0,sp
            poke_hw(32'h14, 16'hEBAD); poke_hw(32'h16, 16'h0D81); // sub.w sp,sp,r1,lsl #2
            poke_hw(32'h18, 16'hF242); poke_hw(32'h1A, 16'h0C00); // movw r12,#0x2000
            poke_hw(32'h1C, 16'hF2C2); poke_hw(32'h1E, 16'h0C00); // movt r12,#0x2000
            poke_hw(32'h20, 16'hEA4F); poke_hw(32'h22, 16'h0D0C); // mov.w r13,r12
            poke_hw(32'h24, 16'hEA4F); poke_hw(32'h26, 16'h010D); // mov.w r1,sp
            poke_hw(32'h28, 16'hDF00);             // svc
            do_reset;
            run_to_halt(300, ok);
            check(ok, "s47a: no halt within cycle cap");
            if (ok) begin
                check(halt_cause === HALT_SVC, "s47a: halt cause != SVC");
                chk_reg(0,  32'h2000_1010, "s47a mov.w r0,sp after add");
                chk_reg(12, 32'h2000_2000, "s47a r12 via movw/movt");
                chk_reg(13, 32'h2000_2000, "s47a sp via mov.w r13,r12");
                chk_reg(1,  32'h2000_2000, "s47a mov.w r1,sp");
            end

            // s47b: MOV/MVN shells: passthrough, shifted MOV (lsl #4), MVN
            //       complement and movs.w flags (N/Z from the value, C
            //       unchanged via the LSL #0 shifter carry).
            // s47c: mov.w lr (legal: d==14), mvns.w (S=1 MVN shell) and
            //       mov.w r0,lr read-back.
            clear_sram;
            clear_rom_head;
            u_rom.mem[0] = 32'h2000_1000;
            u_rom.mem[1] = 32'h0000_0009;
            poke_hw(32'h08, 16'hF241); poke_hw(32'h0A, 16'h2134); // movw r1,#0x1234
            poke_hw(32'h0C, 16'hEA4F); poke_hw(32'h0E, 16'h0201); // mov.w r2,r1
            poke_hw(32'h10, 16'hEA4F); poke_hw(32'h12, 16'h1301); // mov.w r3,r1,lsl #4
            poke_hw(32'h14, 16'hEA6F); poke_hw(32'h16, 16'h0401); // mvn.w r4,r1
            poke_hw(32'h18, 16'hEA5F); poke_hw(32'h1A, 16'h0501); // movs.w r5,r1
            poke_hw(32'h1C, 16'hDF00);             // svc
            do_reset;
            run_to_halt(300, ok);
            check(ok, "s47b: no halt within cycle cap");
            if (ok) begin
                check(halt_cause === HALT_SVC, "s47b: halt cause != SVC");
                chk_reg(2, 32'h0000_1234, "s47b mov.w r2,r1");
                chk_reg(3, 32'h0001_2340, "s47b mov.w r3,r1,lsl #4");
                chk_reg(4, 32'hFFFF_EDCB, "s47b mvn.w r4,r1");
                chk_reg(5, 32'h0000_1234, "s47b movs.w r5,r1");
                check(u_core.n_flag === 1'b0 && u_core.z_flag === 1'b0 &&
                      u_core.c_flag === 1'b0 && u_core.v_flag === 1'b0,
                      "s47b movs flags N=0 Z=0 C=0 V=0");
            end
            clear_rom_head;
            u_rom.mem[0] = 32'h2000_1000;
            u_rom.mem[1] = 32'h0000_0009;
            poke_hw(32'h08, 16'hF241); poke_hw(32'h0A, 16'h2134); // movw r1,#0x1234
            poke_hw(32'h0C, 16'hEA4F); poke_hw(32'h0E, 16'h0E01); // mov.w lr,r1
            poke_hw(32'h10, 16'hEA7F); poke_hw(32'h12, 16'h0201); // mvns.w r2,r1
            poke_hw(32'h14, 16'hEA4F); poke_hw(32'h16, 16'h000E); // mov.w r0,lr
            poke_hw(32'h18, 16'hDF00);             // svc
            do_reset;
            run_to_halt(300, ok);
            check(ok, "s47c: no halt within cycle cap");
            if (ok) begin
                check(halt_cause === HALT_SVC, "s47c: halt cause != SVC");
                chk_reg(14, 32'h0000_1234, "s47c mov.w lr,r1");
                chk_reg(2,  32'hFFFF_EDCB, "s47c mvns.w r2,r1");
                chk_reg(0,  32'h0000_1234, "s47c mov.w r0,lr");
                check(u_core.n_flag === 1'b1 && u_core.z_flag === 1'b0 &&
                      u_core.c_flag === 1'b0 && u_core.v_flag === 1'b0,
                      "s47c mvns flags N=1 Z=0 C=0 V=0");
            end

            // s48: UNDEF guards around the new arm: the register corners
            //      (d==13, d==15&&!S, n/m in {13,15} per op), the SP-form
            //      shift rule (lsl #4 with Rd==13), the S==1 MOV-shell
            //      corner, and the unallocated / v7E-M-only ops 0101 and
            //      0110 (PKHBT).
            run_hw_image("s48a and d13",     16'hEA00, 16'h0D01, 16'h0000,
                         16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s48b add m15",     16'hEB01, 16'h000F, 16'h0000,
                         16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s48c sub n15",     16'hEBAF, 16'h0001, 16'h0000,
                         16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s48d movs d13",    16'hEA5F, 16'h0D00, 16'h0000,
                         16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s48e orr n13",     16'hEA4D, 16'h0001, 16'h0000,
                         16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s48f tst n13",     16'hEA1D, 16'h0F00, 16'h0000,
                         16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s48g sp lsl4",     16'hEB0D, 16'h1D00, 16'h0000,
                         16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s48h op 0101",     16'hEAA0, 16'h0000, 16'h0000,
                         16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s48i pkhbt",       16'hEAB0, 16'h0000, 16'h0000,
                         16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s48j cmp n15",     16'hEBBF, 16'h0F00, 16'h0000,
                         16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s48k and m15",     16'hEA01, 16'h000F, 16'h0000,
                         16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s48l mvn m13",     16'hEA6F, 16'h000D, 16'h0000,
                         16'h0000, 16'h0000, 2, HALT_UNDEF);

            // ---- Phase 5 step 7: byte/halfword immediate .W family ----
            // LDRB/LDRH/STRB/STRH .W (ir[10:8]==000, ir[7:4]==1001/1011/
            // 1000/1010) and LDRSB/LDRSH .W (ir[10:8]==001, ir[7:4]==
            // 1001/1011); hw2 = Rt imm12, address = Rn + ZeroExtend(imm12).
            // Every byte pair below was verified against arm-none-eabi-as
            // (docs/ENCODINGS.md).

            // s49: LDRB/STRB .W — all four byte lanes (lane steering must
            //      leave the other lanes untouched), zero extension of a
            //      0x88 byte, SP-relative, imm12=0 and the imm12=4095
            //      maximum.  r0 = 0x88 and r1 = 0x20000000 come from the
            //      pool words at 0x40/0x44, above the svc at 0x3C so
            //      execution never reaches them.
            clear_sram;
            clear_rom_head;
            u_rom.mem[0] = 32'h2000_1000;
            u_rom.mem[1] = 32'h0000_0009;
            u_sram.mem[0]       = 32'hFFFF_FFFF;   // 0x20000000
            u_sram.mem[16'h402] = 32'hFFFF_FFFF;   // 0x20001008 (sp+8)
            u_sram.mem[16'h3FF] = 32'hFFFF_FFFF;   // 0x20000FFC (r1+4095)
            poke_hw(32'h08, 16'h480D);             // ldr r0,[pc,#52] -> 0x40
            poke_hw(32'h0A, 16'h490E);             // ldr r1,[pc,#56] -> 0x44
            poke_hw(32'h0C, 16'hF881); poke_hw(32'h0E, 16'h0000); // strb.w r0,[r1]
            poke_hw(32'h10, 16'hF881); poke_hw(32'h12, 16'h0001); // strb.w r0,[r1,#1]
            poke_hw(32'h14, 16'hF881); poke_hw(32'h16, 16'h0002); // strb.w r0,[r1,#2]
            poke_hw(32'h18, 16'hF881); poke_hw(32'h1A, 16'h0003); // strb.w r0,[r1,#3]
            poke_hw(32'h1C, 16'hF891); poke_hw(32'h1E, 16'h2000); // ldrb.w r2,[r1]
            poke_hw(32'h20, 16'hF891); poke_hw(32'h22, 16'h3001); // ldrb.w r3,[r1,#1]
            poke_hw(32'h24, 16'hF891); poke_hw(32'h26, 16'h4002); // ldrb.w r4,[r1,#2]
            poke_hw(32'h28, 16'hF891); poke_hw(32'h2A, 16'h5003); // ldrb.w r5,[r1,#3]
            poke_hw(32'h2C, 16'hF88D); poke_hw(32'h2E, 16'h0008); // strb.w r0,[sp,#8]
            poke_hw(32'h30, 16'hF89D); poke_hw(32'h32, 16'h6008); // ldrb.w r6,[sp,#8]
            poke_hw(32'h34, 16'hF881); poke_hw(32'h36, 16'h0FFF); // strb.w r0,[r1,#4095]
            poke_hw(32'h38, 16'hF891); poke_hw(32'h3A, 16'h7FFF); // ldrb.w r7,[r1,#4095]
            poke_hw(32'h3C, 16'hDF00);             // svc at 0x3C
            u_rom.mem[16] = 32'h0000_0088;         // pool word at 0x40
            u_rom.mem[17] = 32'h2000_0000;         // pool word at 0x44
            do_reset;
            run_to_halt(300, ok);
            check(ok, "s49: no halt within cycle cap");
            if (ok) begin
                check(halt_cause === HALT_SVC, "s49: halt cause != SVC");
                chk_word(0,     32'h8888_8888, "s49 strb lanes 0-3");
                chk_word(16'h402, 32'hFFFF_FF88, "s49 strb [sp,#8] lane 2");
                chk_word(16'h3FF, 32'h88FF_FFFF, "s49 strb [r1,#4095] lane 3");
                chk_reg(2, 32'h0000_0088, "s49 ldrb lane 0 zero-extended");
                chk_reg(3, 32'h0000_0088, "s49 ldrb lane 1 zero-extended");
                chk_reg(4, 32'h0000_0088, "s49 ldrb lane 2 zero-extended");
                chk_reg(5, 32'h0000_0088, "s49 ldrb lane 3 zero-extended");
                chk_reg(6, 32'h0000_0088, "s49 ldrb [sp,#8]");
                chk_reg(7, 32'h0000_0088, "s49 ldrb [r1,#4095]");
            end

            // s50: LDRH/STRH .W — aligned halfwords at both lanes, the
            //      other halfword untouched, zero extension, SP-relative
            //      and the imm12=4094 maximum (odd offsets would be the
            //      unaligned-within-word case, out of scope here).
            clear_sram;
            clear_rom_head;
            u_rom.mem[0] = 32'h2000_1000;
            u_rom.mem[1] = 32'h0000_0009;
            u_sram.mem[0]       = 32'hFFFF_FFFF;
            u_sram.mem[16'h401] = 32'hFFFF_FFFF;   // 0x20001004 (sp+4)
            u_sram.mem[16'h3FF] = 32'hFFFF_FFFF;   // 0x20000FFC (r1+4094)
            poke_hw(32'h08, 16'h4809);             // ldr r0,[pc,#36] -> 0x30
            poke_hw(32'h0A, 16'h490A);             // ldr r1,[pc,#40] -> 0x34
            poke_hw(32'h0C, 16'hF8A1); poke_hw(32'h0E, 16'h0000); // strh.w r0,[r1]
            poke_hw(32'h10, 16'hF8A1); poke_hw(32'h12, 16'h0002); // strh.w r0,[r1,#2]
            poke_hw(32'h14, 16'hF8B1); poke_hw(32'h16, 16'h2000); // ldrh.w r2,[r1]
            poke_hw(32'h18, 16'hF8B1); poke_hw(32'h1A, 16'h3002); // ldrh.w r3,[r1,#2]
            poke_hw(32'h1C, 16'hF8AD); poke_hw(32'h1E, 16'h0004); // strh.w r0,[sp,#4]
            poke_hw(32'h20, 16'hF8BD); poke_hw(32'h22, 16'h4004); // ldrh.w r4,[sp,#4]
            poke_hw(32'h24, 16'hF8A1); poke_hw(32'h26, 16'h0FFE); // strh.w r0,[r1,#4094]
            poke_hw(32'h28, 16'hF8B1); poke_hw(32'h2A, 16'h5FFE); // ldrh.w r5,[r1,#4094]
            poke_hw(32'h2C, 16'hDF00);             // svc at 0x2C
            u_rom.mem[12] = 32'h1122_8899;         // pool word at 0x30
            u_rom.mem[13] = 32'h2000_0000;         // pool word at 0x34
            do_reset;
            run_to_halt(300, ok);
            check(ok, "s50: no halt within cycle cap");
            if (ok) begin
                check(halt_cause === HALT_SVC, "s50: halt cause != SVC");
                chk_word(0,       32'h8899_8899, "s50 strh both lanes");
                chk_word(16'h401, 32'hFFFF_8899, "s50 strh [sp,#4]");
                chk_word(16'h3FF, 32'h8899_FFFF, "s50 strh [r1,#4094] upper");
                chk_reg(2, 32'h0000_8899, "s50 ldrh low zero-extended");
                chk_reg(3, 32'h0000_8899, "s50 ldrh high zero-extended");
                chk_reg(4, 32'h0000_8899, "s50 ldrh [sp,#4]");
                chk_reg(5, 32'h0000_8899, "s50 ldrh [r1,#4094]");
            end

            // s51: LDRSB/LDRSH .W — sign extension of 0x99 / 0x8899 from
            //      both an Rn base and SP.
            clear_sram;
            clear_rom_head;
            u_rom.mem[0] = 32'h2000_1000;
            u_rom.mem[1] = 32'h0000_0009;
            u_sram.mem[0]       = 32'h0000_0000;
            u_sram.mem[16'h401] = 32'h1122_9988;   // 0x20001004 (sp+4)
            poke_hw(32'h08, 16'h4807);             // ldr r0,[pc,#28] -> 0x28
            poke_hw(32'h0A, 16'h4908);             // ldr r1,[pc,#32] -> 0x2C
            poke_hw(32'h0C, 16'hF881); poke_hw(32'h0E, 16'h0000); // strb.w r0,[r1]
            poke_hw(32'h10, 16'hF8A1); poke_hw(32'h12, 16'h0002); // strh.w r0,[r1,#2]
            poke_hw(32'h14, 16'hF991); poke_hw(32'h16, 16'h2000); // ldrsb.w r2,[r1]
            poke_hw(32'h18, 16'hF9B1); poke_hw(32'h1A, 16'h3002); // ldrsh.w r3,[r1,#2]
            poke_hw(32'h1C, 16'hF99D); poke_hw(32'h1E, 16'h4004); // ldrsb.w r4,[sp,#4]
            poke_hw(32'h20, 16'hF9BD); poke_hw(32'h22, 16'h5004); // ldrsh.w r5,[sp,#4]
            poke_hw(32'h24, 16'hDF00);             // svc at 0x24
            u_rom.mem[10] = 32'h1122_8899;         // pool word at 0x28
            u_rom.mem[11] = 32'h2000_0000;         // pool word at 0x2C
            do_reset;
            run_to_halt(300, ok);
            check(ok, "s51: no halt within cycle cap");
            if (ok) begin
                check(halt_cause === HALT_SVC, "s51: halt cause != SVC");
                chk_reg(2, 32'hFFFF_FF99, "s51 ldrsb 0x99 sign-extended");
                chk_reg(3, 32'hFFFF_8899, "s51 ldrsh 0x8899 sign-extended");
                chk_reg(4, 32'hFFFF_FF88, "s51 ldrsb [sp,#4]");
                chk_reg(5, 32'hFFFF_9988, "s51 ldrsh [sp,#4]");
            end

            // s52a: PC-relative literal .W forms (Rn==1111, U=1): base =
            //       Align(epc+4,4).  All four sizes read the same pool
            //       word at 0x28 = 0x11228899 (svc at 0x18 guards it).
            clear_sram;
            clear_rom_head;
            u_rom.mem[0] = 32'h2000_1000;
            u_rom.mem[1] = 32'h0000_0009;
            poke_hw(32'h08, 16'hF89F); poke_hw(32'h0A, 16'h001C); // ldrb.w r0,[pc,#28]
            poke_hw(32'h0C, 16'hF8BF); poke_hw(32'h0E, 16'h1018); // ldrh.w r1,[pc,#24]
            poke_hw(32'h10, 16'hF99F); poke_hw(32'h12, 16'h2014); // ldrsb.w r2,[pc,#20]
            poke_hw(32'h14, 16'hF9BF); poke_hw(32'h16, 16'h3010); // ldrsh.w r3,[pc,#16]
            poke_hw(32'h18, 16'hDF00);             // svc at 0x18
            u_rom.mem[10] = 32'h1122_8899;         // pool word at 0x28
            do_reset;
            run_to_halt(300, ok);
            check(ok, "s52a: no halt within cycle cap");
            if (ok) begin
                check(halt_cause === HALT_SVC, "s52a: halt cause != SVC");
                chk_reg(0, 32'h0000_0099, "s52a ldrb literal");
                chk_reg(1, 32'h0000_8899, "s52a ldrh literal");
                chk_reg(2, 32'hFFFF_FF99, "s52a ldrsb literal");
                chk_reg(3, 32'hFFFF_8899, "s52a ldrsh literal");
            end

            // s52b: negative literal .W forms (U = ir[7] == 0): base =
            //       Align(epc+4,4) MINUS imm12.  A 16-bit unconditional b
            //       at 0x08 jumps over the pool words at 0x10/0x14 so the
            //       negative-offset instructions at 0x24+ can reach them.
            clear_sram;
            clear_rom_head;
            u_rom.mem[0] = 32'h2000_1000;
            u_rom.mem[1] = 32'h0000_0009;
            poke_hw(32'h08, 16'hE00C);             // b #24 -> 0x24
            poke_hw(32'h24, 16'hF81F); poke_hw(32'h26, 16'h4018); // ldrb.w r4,[pc,#-24]
            poke_hw(32'h28, 16'hF83F); poke_hw(32'h2A, 16'h5018); // ldrh.w r5,[pc,#-24]
            poke_hw(32'h2C, 16'hF91F); poke_hw(32'h2E, 16'h601C); // ldrsb.w r6,[pc,#-28]
            poke_hw(32'h30, 16'hDF00);             // svc at 0x30
            u_rom.mem[4] = 32'h1122_8888;          // pool word at 0x10
            u_rom.mem[5] = 32'h3344_8899;          // pool word at 0x14
            do_reset;
            run_to_halt(300, ok);
            check(ok, "s52b: no halt within cycle cap");
            if (ok) begin
                check(halt_cause === HALT_SVC, "s52b: halt cause != SVC");
                chk_reg(4, 32'h0000_0088, "s52b ldrb literal negative");
                chk_reg(5, 32'h0000_8899, "s52b ldrh literal negative");
                chk_reg(6, 32'hFFFF_FF99, "s52b ldrsb literal negative");
            end

            // s53: Rt==15 on a load is PLD/PLI — the spec redirects to the
            //      prefetch hints, which execute as NOPs: no register
            //      write, no bus access, execution continues.  Wrongly
            //      implemented, the load would land in PC (PCFAULT or a
            //      timeout instead of the SVC below).
            clear_sram;
            clear_rom_head;
            u_rom.mem[0] = 32'h2000_1000;
            u_rom.mem[1] = 32'h0000_0009;
            poke_hw(32'h08, 16'hF891); poke_hw(32'h0A, 16'hF000); // ldrb.w r15,[r1]
            poke_hw(32'h0C, 16'hF8B1); poke_hw(32'h0E, 16'hF000); // ldrh.w r15,[r1]
            poke_hw(32'h10, 16'hF991); poke_hw(32'h12, 16'hF000); // ldrsb.w r15,[r1]
            poke_hw(32'h14, 16'hF9B1); poke_hw(32'h16, 16'hF000); // ldrsh.w r15,[r1]
            poke_hw(32'h18, 16'hF89F); poke_hw(32'h1A, 16'hF000); // ldrb.w r15,[pc]
            poke_hw(32'h1C, 16'hF8BF); poke_hw(32'h1E, 16'hF000); // ldrh.w r15,[pc]
            poke_hw(32'h20, 16'hF99F); poke_hw(32'h22, 16'hF000); // ldrsb.w r15,[pc]
            poke_hw(32'h24, 16'hF9BF); poke_hw(32'h26, 16'hF000); // ldrsh.w r15,[pc]
            poke_hw(32'h28, 16'hDF00);             // svc at 0x28
            do_reset;
            run_to_halt(300, ok);
            check(ok, "s53: no halt within cycle cap");
            if (ok) begin
                check(halt_cause === HALT_SVC, "s53: halt cause != SVC");
                chk_reg(0, 32'd0, "s53 r0 untouched by the PLD NOPs");
                chk_reg(15, 32'h0000_002A, "s53 r15 = epc+2 of the svc");
            end

            // s54: remaining step-7 UNDEF guards: STRH Rn==1111, the
            //      Rt==13 load corners and STRB/STRH Rt==13 (all T2, the
            //      step-7 space), plus the two unallocated T3 marker
            //      nibbles: {P,U,W} = 000/010 are UNDEFINED (P==0 && W==0).
            //      The third nibble 1110 was the LDRBT-redirect stub in
            //      step 8; step 15 turned it into the real T-variant
            //      space, so s54i now proves marker 110 executes.
            run_hw_image("s54a strh rn15",   16'hF8AF, 16'h0000, 16'h0000,
                         16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s54b ldrh rt13",   16'hF8B1, 16'hD000, 16'h0000,
                         16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s54c ldrsb rt13",  16'hF991, 16'hD000, 16'h0000,
                         16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s54d ldrsh rt13",  16'hF93F, 16'hD000, 16'h0000,
                         16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s54e strb rt13",   16'hF881, 16'hD000, 16'h0000,
                         16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s54f strh rt13",   16'hF8A1, 16'hD000, 16'h0000,
                         16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s54g puw 000",     16'hF811, 16'h0804, 16'h0000,
                         16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s54h puw 010",     16'hF811, 16'h0A04, 16'h0000,
                         16'h0000, 16'h0000, 2, HALT_UNDEF);
            // s54i: marker 110 is the T-variant space now (step 15) — the
            //      same bytes are a valid ldrbt r0,[r1,#4]; r1=0 so the
            //      load reads the ROM reset-vector byte 0x09 at address 4
            //      and the image reaches the svc (UNDEF would mean the
            //      fall-through regressed).
            run_hw_image("s54i puw 110 ldrbt", 16'hF811, 16'h0E04, 16'hDF00,
                         16'h0000, 16'h0000, 3, HALT_SVC);

            // ---- Phase 5 step 8: load/store indexing forms ----
            // The ir[7]==0 spaces of the 11111 group: the 32-bit
            // (register) forms (hw2 = Rt 6'b0 imm2 Rm, offset = Rm LSL
            // #imm2) and the T3 immediate forms (hw2 = Rt 1 P U W imm8:
            // post-/unindexed/pre-indexed with base writeback).  Every
            // byte pair below was verified against arm-none-eabi-as
            // (docs/ENCODINGS.md).

            // s55: register offset with LSL #0-3 — address = Rn + (Rm <<
            //      imm2); zero/sign extension; SP base.  r0 = 0x20000000,
            //      r1 = 2, r2 = 0x8899 from movw/movt; the seed word and
            //      the [sp,r1] byte come from SRAM (mem[0x400] = the SP
            //      word at 0x20001000, so [sp,#2] reads byte 0x56).
            clear_sram;
            clear_rom_head;
            u_rom.mem[0] = 32'h2000_1000;
            u_rom.mem[1] = 32'h0000_0009;
            u_sram.mem[16'h4]   = 32'h1122_3344;   // 0x20000010 (lsl #3 target)
            u_sram.mem[16'h400] = 32'h1234_5678;   // 0x20001000
            poke_hw(32'h08, 16'hF240); poke_hw(32'h0A, 16'h0000); // movw r0,#0
            poke_hw(32'h0C, 16'hF2C2); poke_hw(32'h0E, 16'h0000); // movt r0,#0x2000
            poke_hw(32'h10, 16'hF240); poke_hw(32'h12, 16'h0102); // movw r1,#2
            poke_hw(32'h14, 16'hF648); poke_hw(32'h16, 16'h0299); // movw r2,#0x8899
            poke_hw(32'h18, 16'hF64F); poke_hw(32'h1A, 16'h74FF); // movw r4,#0xffff
            poke_hw(32'h1C, 16'hF6CF); poke_hw(32'h1E, 16'h74FF); // movt r4,#0xffff
            poke_hw(32'h20, 16'hF8C0); poke_hw(32'h22, 16'h4000); // str.w r4,[r0]
            poke_hw(32'h24, 16'hF800); poke_hw(32'h26, 16'h2001); // strb.w r2,[r0,r1]
            poke_hw(32'h28, 16'hF810); poke_hw(32'h2A, 16'h5001); // ldrb.w r5,[r0,r1]
            poke_hw(32'h2C, 16'hF910); poke_hw(32'h2E, 16'h6001); // ldrsb.w r6,[r0,r1]
            poke_hw(32'h30, 16'hF820); poke_hw(32'h32, 16'h2011); // strh.w r2,[r0,r1,lsl #1]
            poke_hw(32'h34, 16'hF830); poke_hw(32'h36, 16'h7011); // ldrh.w r7,[r0,r1,lsl #1]
            poke_hw(32'h38, 16'hF930); poke_hw(32'h3A, 16'h8011); // ldrsh.w r8,[r0,r1,lsl #1]
            poke_hw(32'h3C, 16'hF840); poke_hw(32'h3E, 16'h4021); // str.w r4,[r0,r1,lsl #2]
            poke_hw(32'h40, 16'hF850); poke_hw(32'h42, 16'h9021); // ldr.w r9,[r0,r1,lsl #2]
            poke_hw(32'h44, 16'hF800); poke_hw(32'h46, 16'h2031); // strb.w r2,[r0,r1,lsl #3]
            poke_hw(32'h48, 16'hF81D); poke_hw(32'h4A, 16'hA001); // ldrb.w r10,[sp,r1]
            poke_hw(32'h4C, 16'hDF00);             // svc at 0x4C
            do_reset;
            run_to_halt(300, ok);
            check(ok, "s55: no halt within cycle cap");
            if (ok) begin
                check(halt_cause === HALT_SVC, "s55: halt cause != SVC");
                chk_reg(5,  32'h0000_0099, "s55 ldrb [r0,r1]");
                chk_reg(6,  32'hFFFF_FF99, "s55 ldrsb [r0,r1]");
                chk_reg(7,  32'h0000_8899, "s55 ldrh [r0,r1,lsl #1]");
                chk_reg(8,  32'hFFFF_8899, "s55 ldrsh [r0,r1,lsl #1]");
                chk_reg(9,  32'hFFFF_FFFF, "s55 ldr [r0,r1,lsl #2]");
                chk_reg(10, 32'h0000_0034, "s55 ldrb [sp,r1]");
                chk_word(0,     32'hFF99_FFFF, "s55 strb lane 1");
                chk_word(16'h1,  32'h0000_8899, "s55 strh lsl #1");
                chk_word(16'h2,  32'hFFFF_FFFF, "s55 str lsl #2");
                chk_word(16'h4,  32'h1122_3399, "s55 strb lsl #3");
            end

            // s56: T3 unindexed negative offsets — address = Rn - imm8,
            //      NO writeback (r10 = r0 at the end proves it).  Seeds
            //      word@0x200007FC = 0x88992211 (bytes 11 22 99 88).
            clear_sram;
            clear_rom_head;
            u_rom.mem[0] = 32'h2000_1000;
            u_rom.mem[1] = 32'h0000_0009;
            u_sram.mem[16'h1FF] = 32'h8899_2211;   // 0x200007FC
            poke_hw(32'h08, 16'hF640); poke_hw(32'h0A, 16'h0000); // movw r0,#0x800
            poke_hw(32'h0C, 16'hF2C2); poke_hw(32'h0E, 16'h0000); // movt r0,#0x2000
            poke_hw(32'h10, 16'hF648); poke_hw(32'h12, 16'h0299); // movw r2,#0x8899
            poke_hw(32'h14, 16'hF64F); poke_hw(32'h16, 16'h74FF); // movw r4,#0xffff
            poke_hw(32'h18, 16'hF6CF); poke_hw(32'h1A, 16'h74FF); // movt r4,#0xffff
            poke_hw(32'h1C, 16'hF910); poke_hw(32'h1E, 16'h6C01); // ldrsb.w r6,[r0,#-1]
            poke_hw(32'h20, 16'hF810); poke_hw(32'h22, 16'h5C01); // ldrb.w r5,[r0,#-1]
            poke_hw(32'h24, 16'hF930); poke_hw(32'h26, 16'h8C02); // ldrsh.w r8,[r0,#-2]
            poke_hw(32'h28, 16'hF830); poke_hw(32'h2A, 16'h7C02); // ldrh.w r7,[r0,#-2]
            poke_hw(32'h2C, 16'hF850); poke_hw(32'h2E, 16'h9CFC); // ldr.w r9,[r0,#-252]
            poke_hw(32'h30, 16'hF800); poke_hw(32'h32, 16'h2C04); // strb.w r2,[r0,#-4]
            poke_hw(32'h34, 16'hF820); poke_hw(32'h36, 16'h2C06); // strh.w r2,[r0,#-6]
            poke_hw(32'h38, 16'hF840); poke_hw(32'h3A, 16'h4CFC); // str.w r4,[r0,#-252]
            poke_hw(32'h3C, 16'hF820); poke_hw(32'h3E, 16'h2C08); // strh.w r2,[r0,#-8]
            poke_hw(32'h40, 16'hF800); poke_hw(32'h42, 16'h2C01); // strb.w r2,[r0,#-1]
            poke_hw(32'h44, 16'hEA4F); poke_hw(32'h46, 16'h0A00); // mov.w r10,r0
            poke_hw(32'h48, 16'hDF00);             // svc at 0x48
            do_reset;
            run_to_halt(300, ok);
            check(ok, "s56: no halt within cycle cap");
            if (ok) begin
                check(halt_cause === HALT_SVC, "s56: halt cause != SVC");
                chk_reg(5,  32'h0000_0088, "s56 ldrb [r0,#-1]");
                chk_reg(6,  32'hFFFF_FF88, "s56 ldrsb [r0,#-1]");
                chk_reg(7,  32'h0000_8899, "s56 ldrh [r0,#-2]");
                chk_reg(8,  32'hFFFF_8899, "s56 ldrsh [r0,#-2]");
                chk_reg(9,  32'd0,         "s56 ldr [r0,#-252]");
                chk_reg(10, 32'h2000_0800, "s56 r0 unchanged (no writeback)");
                chk_word(16'h1FF, 32'h9999_2299, "s56 strb/strb lanes");
                chk_word(16'h1FE, 32'h8899_8899, "s56 strh pair");
                chk_word(16'h1C1, 32'hFFFF_FFFF, "s56 str [r0,#-252]");
            end

            // s57: T3 post-indexed — the transfer uses the OLD base and Rn
            //      is updated afterwards.  Tracks r0 through six offsets
            //      and reads the SP halfword post-indexed.
            clear_sram;
            clear_rom_head;
            u_rom.mem[0] = 32'h2000_1000;
            u_rom.mem[1] = 32'h0000_0009;
            u_sram.mem[16'h201] = 32'h1122_8899;   // 0x20000804 (lo half 0x8899)
            u_sram.mem[16'h400] = 32'h1234_5678;   // 0x20001000
            poke_hw(32'h08, 16'hF640); poke_hw(32'h0A, 16'h0000); // movw r0,#0x800
            poke_hw(32'h0C, 16'hF2C2); poke_hw(32'h0E, 16'h0000); // movt r0,#0x2000
            poke_hw(32'h10, 16'hF648); poke_hw(32'h12, 16'h0299); // movw r2,#0x8899
            poke_hw(32'h14, 16'hF64F); poke_hw(32'h16, 16'h74FF); // movw r4,#0xffff
            poke_hw(32'h18, 16'hF6CF); poke_hw(32'h1A, 16'h74FF); // movt r4,#0xffff
            poke_hw(32'h1C, 16'hF8C0); poke_hw(32'h1E, 16'h4000); // str.w r4,[r0]
            poke_hw(32'h20, 16'hF800); poke_hw(32'h22, 16'h2B02); // strb.w r2,[r0],#2
            poke_hw(32'h24, 16'hF810); poke_hw(32'h26, 16'h5B02); // ldrb.w r5,[r0],#2
            poke_hw(32'h28, 16'hF930); poke_hw(32'h2A, 16'h8904); // ldrsh.w r8,[r0],#-4
            poke_hw(32'h2C, 16'hF820); poke_hw(32'h2E, 16'h2B04); // strh.w r2,[r0],#4
            poke_hw(32'h30, 16'hF840); poke_hw(32'h32, 16'h4904); // str.w r4,[r0],#-4
            poke_hw(32'h34, 16'hF850); poke_hw(32'h36, 16'h9B08); // ldr.w r9,[r0],#8
            poke_hw(32'h38, 16'hF83D); poke_hw(32'h3A, 16'h7B08); // ldrh.w r7,[sp],#8
            poke_hw(32'h3C, 16'hEA4F); poke_hw(32'h3E, 16'h0A00); // mov.w r10,r0
            poke_hw(32'h40, 16'hDF00);             // svc at 0x40
            do_reset;
            run_to_halt(300, ok);
            check(ok, "s57: no halt within cycle cap");
            if (ok) begin
                check(halt_cause === HALT_SVC, "s57: halt cause != SVC");
                chk_reg(5,  32'h0000_00FF, "s57 ldrb [r0],#2");
                chk_reg(7,  32'h0000_5678, "s57 ldrh [sp],#8");
                chk_reg(8,  32'hFFFF_8899, "s57 ldrsh [r0],#-4");
                chk_reg(9,  32'hFFFF_8899, "s57 ldr [r0],#8");
                chk_reg(10, 32'h2000_0808, "s57 r0 after six post offsets");
                chk_reg(13, 32'h2000_1008, "s57 sp post-indexed");
                chk_word(16'h200, 32'hFFFF_8899, "s57 word@0x20000800");
            end

            // s58: T3 pre-indexed — Rn is updated BEFORE the transfer and
            //      the transfer uses the NEW address.  Includes the SP
            //      forms (str [sp,#8]! / ldr [sp,#-8]!).
            clear_sram;
            clear_rom_head;
            u_rom.mem[0] = 32'h2000_1000;
            u_rom.mem[1] = 32'h0000_0009;
            u_sram.mem[16'h281] = 32'h1122_8899;   // 0x20000A04
            u_sram.mem[16'h400] = 32'h1234_5678;   // 0x20001000
            poke_hw(32'h08, 16'hF640); poke_hw(32'h0A, 16'h2000); // movw r0,#0xA00
            poke_hw(32'h0C, 16'hF2C2); poke_hw(32'h0E, 16'h0000); // movt r0,#0x2000
            poke_hw(32'h10, 16'hF648); poke_hw(32'h12, 16'h0299); // movw r2,#0x8899
            poke_hw(32'h14, 16'hF64F); poke_hw(32'h16, 16'h74FF); // movw r4,#0xffff
            poke_hw(32'h18, 16'hF6CF); poke_hw(32'h1A, 16'h74FF); // movt r4,#0xffff
            poke_hw(32'h1C, 16'hF8C0); poke_hw(32'h1E, 16'h4000); // str.w r4,[r0]
            poke_hw(32'h20, 16'hF800); poke_hw(32'h22, 16'h2F02); // strb.w r2,[r0,#2]!
            poke_hw(32'h24, 16'hF810); poke_hw(32'h26, 16'h5D01); // ldrb.w r5,[r0,#-1]!
            poke_hw(32'h28, 16'hF930); poke_hw(32'h2A, 16'h8F03); // ldrsh.w r8,[r0,#3]!
            poke_hw(32'h2C, 16'hF820); poke_hw(32'h2E, 16'h2F02); // strh.w r2,[r0,#2]!
            poke_hw(32'h30, 16'hF820); poke_hw(32'h32, 16'h2D06); // strh.w r2,[r0,#-6]!
            poke_hw(32'h34, 16'hF84D); poke_hw(32'h36, 16'h4F08); // str.w r4,[sp,#8]!
            poke_hw(32'h38, 16'hF85D); poke_hw(32'h3A, 16'h3D08); // ldr.w r3,[sp,#-8]!
            poke_hw(32'h3C, 16'hEA4F); poke_hw(32'h3E, 16'h0A00); // mov.w r10,r0
            poke_hw(32'h40, 16'hDF00);             // svc at 0x40
            do_reset;
            run_to_halt(300, ok);
            check(ok, "s58: no halt within cycle cap");
            if (ok) begin
                check(halt_cause === HALT_SVC, "s58: halt cause != SVC");
                chk_reg(3,  32'h1234_5678, "s58 ldr [sp,#-8]!");
                chk_reg(5,  32'h0000_00FF, "s58 ldrb [r0,#-1]!");
                chk_reg(8,  32'hFFFF_8899, "s58 ldrsh [r0,#3]!");
                chk_reg(10, 32'h2000_0A00, "s58 r0 after five pre offsets");
                chk_reg(13, 32'h2000_1000, "s58 sp after +8/-8");
                chk_word(16'h280, 32'hFF99_8899, "s58 word@0x20000A00");
                chk_word(16'h281, 32'h8899_8899, "s58 word@0x20000A04");
            end

            // s59: step-8 UNDEF guards: the G=001 unallocated size space,
            //      register-offset Rm in {13,15}, load Rt==13 / store
            //      Rt==15 register forms, and wback with Rn==Rt.
            run_hw_image("s59a g001 sz000",  16'hF901, 16'h0B04, 16'h0000,
                         16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s59b rm13",        16'hF811, 16'h000D, 16'h0000,
                         16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s59c rm15",        16'hF811, 16'h000F, 16'h0000,
                         16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s59d ld rt13",     16'hF811, 16'hD002, 16'h0000,
                         16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s59e st rt15",     16'hF881, 16'hF002, 16'h0000,
                         16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s59f wb n==t",     16'hF815, 16'h5B04, 16'h0000,
                         16'h0000, 16'h0000, 2, HALT_UNDEF);

            // s60a: PLD (immediate) redirect — a T3 load with {P,U,W} = 100
            //       and Rt==15 is the PLD corner: executes as NOP (no bus
            //       access, no register write).  Rn=1 holds 0 after reset,
            //       so a wrongly-implemented load would fault on 0xFFFFFFFC
            //       instead of reaching the SVC below.
            clear_sram;
            clear_rom_head;
            u_rom.mem[0] = 32'h2000_1000;
            u_rom.mem[1] = 32'h0000_0009;
            poke_hw(32'h08, 16'hF811); poke_hw(32'h0A, 16'hFC04); // ldrb.w r15,[r1,#-4]
            poke_hw(32'h0C, 16'hF831); poke_hw(32'h0E, 16'hFC04); // ldrh.w r15,[r1,#-4]
            poke_hw(32'h10, 16'hF851); poke_hw(32'h12, 16'hFC04); // ldr.w r15,[r1,#-4]
            poke_hw(32'h14, 16'hF911); poke_hw(32'h16, 16'hFC04); // ldrsb.w r15,[r1,#-4]
            poke_hw(32'h18, 16'hF931); poke_hw(32'h1A, 16'hFC04); // ldrsh.w r15,[r1,#-4]
            poke_hw(32'h1C, 16'hDF00);             // svc at 0x1C
            do_reset;
            run_to_halt(300, ok);
            check(ok, "s60a: no halt within cycle cap");
            if (ok) begin
                check(halt_cause === HALT_SVC, "s60a: halt cause != SVC");
                chk_reg(0, 32'd0, "s60a r0 untouched");
                chk_reg(1, 32'd0, "s60a r1 untouched");
                chk_reg(15, 32'h0000_001E, "s60a r15 = epc+2 of the svc");
            end

            // s60b: register-offset load with Rt==15 — the T2 preamble does
            //      NOT mark t==15 UNPREDICTABLE, so the load takes the
            //      LoadWritePC path in S_LDR_W: the byte 0x00 at
            //      0x20000000 has bit[0]==0 -> PCFAULT.
            clear_sram;
            clear_rom_head;
            u_rom.mem[0] = 32'h2000_1000;
            u_rom.mem[1] = 32'h0000_0009;
            u_sram.mem[0] = 32'h0000_0000;         // byte@0x20000000 = 0x00
            poke_hw(32'h08, 16'hF240); poke_hw(32'h0A, 16'h0010); // movw r1,#0
            poke_hw(32'h0C, 16'hF2C2); poke_hw(32'h0E, 16'h0010); // movt r1,#0x2000
            poke_hw(32'h10, 16'hF811); poke_hw(32'h12, 16'hF002); // ldrb.w r15,[r1,r2]
            poke_hw(32'h14, 16'hDF00);             // (unreached)
            do_reset;
            run_to_halt(300, ok);
            check(ok, "s60b: no halt within cycle cap");
            if (ok)
                check(halt_cause === HALT_PCFAULT, "s60b: halt cause != PCFAULT");

            // s61: 32-bit multiply/divide family (step 9) — arithmetic.
            //      Results land in SRAM words at 0x20000800+4k.  The last
            //      block proves the family never writes flags: cmp sets
            //      N=0 Z=0 C=1 V=1, then sdiv/mul/umull/mla/mls run.
            clear_sram;
            clear_rom_head;
            u_rom.mem[0] = 32'h2000_1000;
            u_rom.mem[1] = 32'h0000_0009;
            poke_hw(32'h08, 16'hF640); poke_hw(32'h0A, 16'h0000); // movw r0,#0x800
            poke_hw(32'h0C, 16'hF2C2); poke_hw(32'h0E, 16'h0000); // movt r0,#0x2000
            poke_hw(32'h10, 16'hF64F); poke_hw(32'h12, 16'h71FF); // movw r1,#0xFFFF
            poke_hw(32'h14, 16'hF6CF); poke_hw(32'h16, 16'h71FF); // movt r1,#0xFFFF
            poke_hw(32'h18, 16'hF240); poke_hw(32'h1A, 16'h0203); // movw r2,#3
            poke_hw(32'h1C, 16'hFB01); poke_hw(32'h1E, 16'hF402); // mul.w r4,r1,r2
            poke_hw(32'h20, 16'hF8C0); poke_hw(32'h22, 16'h4000); // str.w r4,[r0]
            poke_hw(32'h24, 16'hF240); poke_hw(32'h26, 16'h1300); // movw r3,#0x100
            poke_hw(32'h28, 16'hFB01); poke_hw(32'h2A, 16'h3402); // mla r4,r1,r2,r3
            poke_hw(32'h2C, 16'hF8C0); poke_hw(32'h2E, 16'h4004); // str.w r4,[r0,#4]
            poke_hw(32'h30, 16'hFB01); poke_hw(32'h32, 16'h3412); // mls r4,r1,r2,r3
            poke_hw(32'h34, 16'hF8C0); poke_hw(32'h36, 16'h4008); // str.w r4,[r0,#8]
            poke_hw(32'h38, 16'hF64F); poke_hw(32'h3A, 16'h72FF); // movw r2,#0xFFFF
            poke_hw(32'h3C, 16'hF6CF); poke_hw(32'h3E, 16'h72FF); // movt r2,#0xFFFF
            poke_hw(32'h40, 16'hFBA1); poke_hw(32'h42, 16'h4502); // umull r4,r5,r1,r2
            poke_hw(32'h44, 16'hF8C0); poke_hw(32'h46, 16'h400C); // str.w r4,[r0,#12]
            poke_hw(32'h48, 16'hF8C0); poke_hw(32'h4A, 16'h5010); // str.w r5,[r0,#16]
            poke_hw(32'h4C, 16'hF64F); poke_hw(32'h4E, 16'h71FE); // movw r1,#0xFFFE
            poke_hw(32'h50, 16'hF6CF); poke_hw(32'h52, 16'h71FF); // movt r1,#0xFFFF
            poke_hw(32'h54, 16'hF64F); poke_hw(32'h56, 16'h72FD); // movw r2,#0xFFFD
            poke_hw(32'h58, 16'hF6CF); poke_hw(32'h5A, 16'h72FF); // movt r2,#0xFFFF
            poke_hw(32'h5C, 16'hFB81); poke_hw(32'h5E, 16'h4502); // smull r4,r5,r1,r2
            poke_hw(32'h60, 16'hF8C0); poke_hw(32'h62, 16'h4014); // str.w r4,[r0,#20]
            poke_hw(32'h64, 16'hF8C0); poke_hw(32'h66, 16'h5018); // str.w r5,[r0,#24]
            poke_hw(32'h68, 16'hFB81); poke_hw(32'h6A, 16'h4501); // smull r4,r5,r1,r1
            poke_hw(32'h6C, 16'hF8C0); poke_hw(32'h6E, 16'h401C); // str.w r4,[r0,#28]
            poke_hw(32'h70, 16'hF64F); poke_hw(32'h72, 16'h71F9); // movw r1,#0xFFF9
            poke_hw(32'h74, 16'hF6CF); poke_hw(32'h76, 16'h71FF); // movt r1,#0xFFFF
            poke_hw(32'h78, 16'hF240); poke_hw(32'h7A, 16'h0202); // movw r2,#2
            poke_hw(32'h7C, 16'hFB91); poke_hw(32'h7E, 16'hF4F2); // sdiv r4,r1,r2
            poke_hw(32'h80, 16'hF8C0); poke_hw(32'h82, 16'h4020); // str.w r4,[r0,#32]
            poke_hw(32'h84, 16'hF240); poke_hw(32'h86, 16'h0100); // movw r1,#0
            poke_hw(32'h88, 16'hF2C8); poke_hw(32'h8A, 16'h0100); // movt r1,#0x8000
            poke_hw(32'h8C, 16'hF64F); poke_hw(32'h8E, 16'h72FF); // movw r2,#0xFFFF
            poke_hw(32'h90, 16'hF6CF); poke_hw(32'h92, 16'h72FF); // movt r2,#0xFFFF
            poke_hw(32'h94, 16'hFB91); poke_hw(32'h96, 16'hF4F2); // sdiv r4,r1,r2
            poke_hw(32'h98, 16'hF8C0); poke_hw(32'h9A, 16'h4024); // str.w r4,[r0,#36]
            poke_hw(32'h9C, 16'hF240); poke_hw(32'h9E, 16'h0200); // movw r2,#0
            poke_hw(32'hA0, 16'hFB91); poke_hw(32'hA2, 16'hF4F2); // sdiv r4,r1,r2
            poke_hw(32'hA4, 16'hF8C0); poke_hw(32'hA6, 16'h4028); // str.w r4,[r0,#40]
            poke_hw(32'hA8, 16'hF64F); poke_hw(32'hAA, 16'h71FF); // movw r1,#0xFFFF
            poke_hw(32'hAC, 16'hF6CF); poke_hw(32'hAE, 16'h71FF); // movt r1,#0xFFFF
            poke_hw(32'hB0, 16'hF240); poke_hw(32'hB2, 16'h0203); // movw r2,#3
            poke_hw(32'hB4, 16'hFBB1); poke_hw(32'hB6, 16'hF4F2); // udiv r4,r1,r2
            poke_hw(32'hB8, 16'hF8C0); poke_hw(32'hBA, 16'h402C); // str.w r4,[r0,#44]
            poke_hw(32'hBC, 16'hF240); poke_hw(32'hBE, 16'h0200); // movw r2,#0
            poke_hw(32'hC0, 16'hFBB1); poke_hw(32'hC2, 16'hF4F2); // udiv r4,r1,r2
            poke_hw(32'hC4, 16'hF8C0); poke_hw(32'hC6, 16'h4030); // str.w r4,[r0,#48]
            poke_hw(32'hC8, 16'hF240); poke_hw(32'hCA, 16'h0100); // movw r1,#0
            poke_hw(32'hCC, 16'hF2C8); poke_hw(32'hCE, 16'h0100); // movt r1,#0x8000
            poke_hw(32'hD0, 16'hF240); poke_hw(32'hD2, 16'h0201); // movw r2,#1
            poke_hw(32'hD4, 16'hEBB1); poke_hw(32'hD6, 16'h0F02); // cmp.w r1,r2
            poke_hw(32'hD8, 16'hFB91); poke_hw(32'hDA, 16'hF4F2); // sdiv r4,r1,r2
            poke_hw(32'hDC, 16'hFB01); poke_hw(32'hDE, 16'hF402); // mul.w r4,r1,r2
            poke_hw(32'hE0, 16'hFBA1); poke_hw(32'hE2, 16'h4502); // umull r4,r5,r1,r2
            poke_hw(32'hE4, 16'hFB01); poke_hw(32'hE6, 16'h2402); // mla r4,r1,r2,r2
            poke_hw(32'hE8, 16'hFB01); poke_hw(32'hEA, 16'h2412); // mls r4,r1,r2,r2
            poke_hw(32'hEC, 16'hDF00);             // svc at 0xEC
            do_reset;
            run_to_halt(900, ok);
            check(ok, "s61: no halt within cycle cap");
            if (ok) begin
                check(halt_cause === HALT_SVC, "s61: halt cause != SVC");
                chk_word(16'h200, 32'hFFFF_FFFD, "s61 mul (-1)*3");
                chk_word(16'h201, 32'h0000_00FD, "s61 mla (-1)*3+0x100");
                chk_word(16'h202, 32'h0000_0103, "s61 mls 0x100-(-1)*3");
                chk_word(16'h203, 32'h0000_0001, "s61 umull lo (-1)*(-1)");
                chk_word(16'h204, 32'hFFFF_FFFE, "s61 umull hi (-1)*(-1)");
                chk_word(16'h205, 32'h0000_0006, "s61 smull lo (-2)*(-3)");
                chk_word(16'h206, 32'h0000_0000, "s61 smull hi (-2)*(-3)");
                chk_word(16'h207, 32'h0000_0004, "s61 smull lo (-2)*(-2)");
                chk_word(16'h208, 32'hFFFF_FFFD, "s61 sdiv (-7)/2 trunc");
                chk_word(16'h209, 32'h8000_0000, "s61 sdiv overflow wrap");
                chk_word(16'h20A, 32'h0000_0000, "s61 sdiv x/0");
                chk_word(16'h20B, 32'h5555_5555, "s61 udiv 0xFFFFFFFF/3");
                chk_word(16'h20C, 32'h0000_0000, "s61 udiv x/0");
                check(u_core.n_flag === 1'b0, "s61 N unchanged");
                check(u_core.z_flag === 1'b0, "s61 Z unchanged");
                check(u_core.c_flag === 1'b1, "s61 C unchanged");
                check(u_core.v_flag === 1'b1, "s61 V unchanged");
            end

            // s62: step-9 UNDEF guards — every UNPREDICTABLE corner the
            //      spec pins down for the multiply/divide family (d/n/m in
            //      {13,15}, MLA a==13, MLS a in {13,15}, dHi==dLo, the
            //      unallocated MLA-slot x field).  Hand-encoded because
            //      gas rejects all of them.
            run_hw_image("s62a mla a13",     16'hFB01, 16'hD002, 16'h0000,
                         16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s62b mla d13",     16'hFB01, 16'h3D02, 16'h0000,
                         16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s62c mla n15",     16'hFB0F, 16'h3002, 16'h0000,
                         16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s62d mla m15",     16'hFB01, 16'h300F, 16'h0000,
                         16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s62e mls a15",     16'hFB01, 16'hF012, 16'h0000,
                         16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s62f mul d15",     16'hFB01, 16'hFF02, 16'h0000,
                         16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s62g um dhi==dlo", 16'hFBA1, 16'h1102, 16'h0000,
                         16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s62h um dlo13",    16'hFBA1, 16'hD002, 16'h0000,
                         16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s62i sdiv n13",    16'hFB9D, 16'hF0F2, 16'h0000,
                         16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s62j udiv d15",    16'hFBB1, 16'hFFF2, 16'h0000,
                         16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s62k mls m15",     16'hFB01, 16'h301F, 16'h0000,
                         16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s62l smull n15",   16'hFB8F, 16'h4502, 16'h0000,
                         16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s62m mla x010",    16'hFB01, 16'h3022, 16'h0000,
                         16'h0000, 16'h0000, 2, HALT_UNDEF);

            // s63: 32-bit LDM/STM family (step 10).  hw1 = 11101 000 1 0 W
            //      L Rn (IA) / 11101 001 0 0 W L Rn (DB); hw2 = P M (0)
            //      list[12:0].  IA transfers ascend from Rn (wb: +4*count),
            //      DB from Rn-4*count (wb: -4*count).  Results land in the
            //      SRAM words at 0x20000900+4k (window C) and 0x20000800+4k
            //      (window A); the pre-seeded 0x880/0x878 windows feed the
            //      loads.  The last blocks prove the family never writes
            //      flags and that LDM-with-PC branches (LoadWritePC).
            clear_sram;
            clear_rom_head;
            u_rom.mem[0] = 32'h2000_1000;   // initial MSP
            u_rom.mem[1] = 32'h0000_0009;   // reset vector -> 0x08 | 1
            u_sram.mem[16'h220] = 32'hAAAA_AAAA;   // 0x20000880
            u_sram.mem[16'h221] = 32'hBBBB_BBBB;   // 0x20000884
            u_sram.mem[16'h21E] = 32'hCCCC_CCCC;   // 0x20000878
            u_sram.mem[16'h21F] = 32'hDDDD_DDDD;   // 0x2000087C
            u_sram.mem[16'h320] = 32'h7777_7777;   // 0x20000C80
            u_sram.mem[16'h321] = 32'h0000_0107;   // 0x20000C84 = 0x106|1
            poke_hw(32'h08, 16'hF640); poke_hw(32'h0A, 16'h0000); // movw r0,#0x800
            poke_hw(32'h0C, 16'hF2C2); poke_hw(32'h0E, 16'h0000); // movt r0,#0x2000
            poke_hw(32'h10, 16'hF640); poke_hw(32'h12, 16'h1700); // movw r7,#0x900
            poke_hw(32'h14, 16'hF2C2); poke_hw(32'h16, 16'h0700); // movt r7,#0x2000
            poke_hw(32'h18, 16'hF241); poke_hw(32'h1A, 16'h1111); // movw r1,#0x1111
            poke_hw(32'h1C, 16'hF2C1); poke_hw(32'h1E, 16'h1111); // movt r1,#0x1111
            poke_hw(32'h20, 16'hF242); poke_hw(32'h22, 16'h2222); // movw r2,#0x2222
            poke_hw(32'h24, 16'hF2C2); poke_hw(32'h26, 16'h2222); // movt r2,#0x2222
            poke_hw(32'h28, 16'hF243); poke_hw(32'h2A, 16'h3333); // movw r3,#0x3333
            poke_hw(32'h2C, 16'hF2C3); poke_hw(32'h2E, 16'h3333); // movt r3,#0x3333
            poke_hw(32'h30, 16'hF244); poke_hw(32'h32, 16'h4444); // movw r4,#0x4444
            poke_hw(32'h34, 16'hF2C4); poke_hw(32'h36, 16'h4444); // movt r4,#0x4444
            poke_hw(32'h38, 16'hF245); poke_hw(32'h3A, 16'h5555); // movw r5,#0x5555
            poke_hw(32'h3C, 16'hF2C5); poke_hw(32'h3E, 16'h5555); // movt r5,#0x5555
            poke_hw(32'h40, 16'hF246); poke_hw(32'h42, 16'h6666); // movw r6,#0x6666
            poke_hw(32'h44, 16'hF2C6); poke_hw(32'h46, 16'h6666); // movt r6,#0x6666
            poke_hw(32'h48, 16'hE8A0); poke_hw(32'h4A, 16'h0006); // stmia.w r0!,{r1,r2}
            poke_hw(32'h4C, 16'hF8C7); poke_hw(32'h4E, 16'h0000); // str.w r0,[r7]
            poke_hw(32'h50, 16'hE920); poke_hw(32'h52, 16'h0018); // stmdb.w r0!,{r3,r4}
            poke_hw(32'h54, 16'hF8C7); poke_hw(32'h56, 16'h0004); // str.w r0,[r7,#4]
            poke_hw(32'h58, 16'hE880); poke_hw(32'h5A, 16'h0060); // stmia.w r0,{r5,r6}
            poke_hw(32'h5C, 16'hF8C7); poke_hw(32'h5E, 16'h0008); // str.w r0,[r7,#8]
            poke_hw(32'h60, 16'hE900); poke_hw(32'h62, 16'h0006); // stmdb.w r0,{r1,r2}
            poke_hw(32'h64, 16'hEA4F); poke_hw(32'h66, 16'h0E03); // mov.w lr,r3
            poke_hw(32'h68, 16'hE8A0); poke_hw(32'h6A, 16'h4002); // stmia.w r0!,{r1,lr}
            poke_hw(32'h6C, 16'hF8C7); poke_hw(32'h6E, 16'hE00C); // str.w lr,[r7,#12]
            poke_hw(32'h70, 16'hF640); poke_hw(32'h72, 16'h0080); // movw r0,#0x880
            poke_hw(32'h74, 16'hF2C2); poke_hw(32'h76, 16'h0000); // movt r0,#0x2000
            poke_hw(32'h78, 16'hE8B0); poke_hw(32'h7A, 16'h0060); // ldmia.w r0!,{r5,r6}
            poke_hw(32'h7C, 16'hF8C7); poke_hw(32'h7E, 16'h0010); // str.w r0,[r7,#16]
            poke_hw(32'h80, 16'hF8C7); poke_hw(32'h82, 16'h5014); // str.w r5,[r7,#20]
            poke_hw(32'h84, 16'hF8C7); poke_hw(32'h86, 16'h6018); // str.w r6,[r7,#24]
            poke_hw(32'h88, 16'hE930); poke_hw(32'h8A, 16'h0060); // ldmdb.w r0!,{r5,r6}
            poke_hw(32'h8C, 16'hF8C7); poke_hw(32'h8E, 16'h001C); // str.w r0,[r7,#28]
            poke_hw(32'h90, 16'hE890); poke_hw(32'h92, 16'h0006); // ldmia.w r0,{r1,r2}
            poke_hw(32'h94, 16'hF8C7); poke_hw(32'h96, 16'h1020); // str.w r1,[r7,#32]
            poke_hw(32'h98, 16'hE910); poke_hw(32'h9A, 16'h0006); // ldmdb.w r0,{r1,r2}
            poke_hw(32'h9C, 16'hF8C7); poke_hw(32'h9E, 16'h1024); // str.w r1,[r7,#36]
            poke_hw(32'hA0, 16'hE92D); poke_hw(32'hA2, 16'h0030); // push.w {r4,r5}
            poke_hw(32'hA4, 16'hE8BD); poke_hw(32'hA6, 16'h0006); // pop.w {r1,r2}
            poke_hw(32'hA8, 16'hF8C7); poke_hw(32'hAA, 16'h1028); // str.w r1,[r7,#40]
            poke_hw(32'hAC, 16'hF8C7); poke_hw(32'hAE, 16'h202C); // str.w r2,[r7,#44]
            poke_hw(32'hB0, 16'hF240); poke_hw(32'hB2, 16'h0100); // movw r1,#0
            poke_hw(32'hB4, 16'hF2C8); poke_hw(32'hB6, 16'h0100); // movt r1,#0x8000
            poke_hw(32'hB8, 16'hF240); poke_hw(32'hBA, 16'h0201); // movw r2,#1
            poke_hw(32'hBC, 16'hEBB1); poke_hw(32'hBE, 16'h0F02); // cmp.w r1,r2
            poke_hw(32'hC0, 16'hF640); poke_hw(32'hC2, 16'h4000); // movw r0,#0xC00
            poke_hw(32'hC4, 16'hF2C2); poke_hw(32'hC6, 16'h0000); // movt r0,#0x2000
            poke_hw(32'hC8, 16'hE8A0); poke_hw(32'hCA, 16'h0006); // stmia.w r0!,{r1,r2}
            poke_hw(32'hCC, 16'hE8B0); poke_hw(32'hCE, 16'h0018); // ldmia.w r0!,{r3,r4}
            poke_hw(32'hD0, 16'hE920); poke_hw(32'hD2, 16'h0018); // stmdb.w r0!,{r3,r4}
            poke_hw(32'hD4, 16'hE930); poke_hw(32'hD6, 16'h0018); // ldmdb.w r0!,{r3,r4}
            poke_hw(32'hD8, 16'hD403);             // bmi  (flags intact: not taken)
            poke_hw(32'hDA, 16'hD002);             // beq
            poke_hw(32'hDC, 16'hD301);             // bcc
            poke_hw(32'hDE, 16'hD700);             // bvc
            poke_hw(32'hE0, 16'hE006);             // b    .L13pc
            poke_hw(32'hE2, 16'hF64F); poke_hw(32'hE4, 16'h78FF); // movw r8,#0xFFFF
            poke_hw(32'hE6, 16'hF6CF); poke_hw(32'hE8, 16'h78FF); // movt r8,#0xFFFF
            poke_hw(32'hEA, 16'hF8C7); poke_hw(32'hEC, 16'h8030); // str.w r8,[r7,#48]
            poke_hw(32'hEE, 16'hE7FF);             // b    .L13pc
            poke_hw(32'hF0, 16'hF640); poke_hw(32'hF2, 16'h4080); // movw r0,#0xC80
            poke_hw(32'hF4, 16'hF2C2); poke_hw(32'hF6, 16'h0000); // movt r0,#0x2000
            poke_hw(32'hF8, 16'hE8B0); poke_hw(32'hFA, 16'h8002); // ldmia.w r0!,{r1,pc}
            poke_hw(32'hFC, 16'hF64D); poke_hw(32'hFE, 16'h68AD); // movw r8,#0xDEAD
            poke_hw(32'h100, 16'hF8C7); poke_hw(32'h102, 16'h8034); // str.w r8,[r7,#52]
            poke_hw(32'h104, 16'hDF00);             // svc (filler: must not run)
            poke_hw(32'h106, 16'hF8C7); poke_hw(32'h108, 16'h1038); // str.w r1,[r7,#56]
            poke_hw(32'h10A, 16'hDF00);             // svc at 0x10A
            do_reset;
            run_to_halt(900, ok);
            check(ok, "s63: no halt within cycle cap");
            if (ok) begin
                check(halt_cause === HALT_SVC, "s63: halt cause != SVC");
                chk_word(16'h240, 32'h2000_0808, "s63 r0 after stmia.w r0!");
                chk_word(16'h241, 32'h2000_0800, "s63 r0 after stmdb.w r0!");
                chk_word(16'h242, 32'h2000_0800, "s63 r0 after stmia.w (no wb)");
                chk_word(16'h243, 32'h3333_3333, "s63 lr stored via M slot");
                chk_word(16'h244, 32'h2000_0888, "s63 r0 after ldmia.w r0!");
                chk_word(16'h245, 32'hAAAA_AAAA, "s63 r5 loaded (IA)");
                chk_word(16'h246, 32'hBBBB_BBBB, "s63 r6 loaded (IA)");
                chk_word(16'h247, 32'h2000_0880, "s63 r0 after ldmdb.w r0!");
                chk_word(16'h248, 32'hAAAA_AAAA, "s63 r1 ldmia (no wb)");
                chk_word(16'h249, 32'hCCCC_CCCC, "s63 r1 ldmdb (no wb)");
                chk_word(16'h24A, 32'h4444_4444, "s63 pop r1");
                chk_word(16'h24B, 32'hAAAA_AAAA, "s63 pop r2 (r5 = loaded)");
                chk_word(16'h24C, 32'h0000_0000, "s63 flags not clobbered");
                chk_word(16'h24D, 32'h0000_0000, "s63 PC-branch filler skipped");
                chk_word(16'h24E, 32'h7777_7777, "s63 LDM-with-PC branch landed");
                chk_word(16'h200, 32'h1111_1111, "s63 word@0x800 final");
                chk_word(16'h201, 32'h3333_3333, "s63 word@0x804 final (lr)");
                chk_word(16'h1FE, 32'h1111_1111, "s63 word@0x7F8 (stmdb no wb)");
                chk_word(16'h1FF, 32'h2222_2222, "s63 word@0x7FC (stmdb no wb)");
                chk_word(16'h3FE, 32'h4444_4444, "s63 word@0xFF8 (push r4)");
                chk_word(16'h3FF, 32'hAAAA_AAAA, "s63 word@0xFFC (push r5)");
                check(u_core.n_flag === 1'b0, "s63 N unchanged");
                check(u_core.z_flag === 1'b0, "s63 Z unchanged");
                check(u_core.c_flag === 1'b1, "s63 C unchanged");
                check(u_core.v_flag === 1'b1, "s63 V unchanged");
            end

            // s64: step-10 UNDEF guards — hand-encoded because gas rejects
            //      or rewrites most of them (single-register lists become
            //      LDR/STR, SP is not allowed in a list, PC is not allowed
            //      in STM, Rn==15 is never emitted).
            run_hw_image("s64a ldm n15",      16'hE8BF, 16'h0003, 16'h0000,
                         16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s64b ldm 1-reg",    16'hE8B0, 16'h0002, 16'h0000,
                         16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s64c stm empty",    16'hE880, 16'h0000, 16'h0000,
                         16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s64d pc+lr",        16'hE8B0, 16'hC000, 16'h0000,
                         16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s64e w+base",       16'hE8A0, 16'h0003, 16'h0000,
                         16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s64f bit13",        16'hE880, 16'h2003, 16'h0000,
                         16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s64g stm+pc",       16'hE880, 16'h8003, 16'h0000,
                         16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s64h ldmd b n15",   16'hE93F, 16'h0003, 16'h0000,
                         16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s64i stmdb 1-reg",  16'hE920, 16'h0002, 16'h0000,
                         16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s64j stmdb w+b",    16'hE920, 16'h0003, 16'h0000,
                         16'h0000, 16'h0000, 2, HALT_UNDEF);
            // s64k: PC in the list inside a non-last IT block.  movs r0,#0
            //       sets Z=1 so the "it eq" slots execute; the 32-bit LDM
            //       is slot 1 of 2 (not last) -> UNDEF.
            run_hw_image("s64k ldm pc in IT", 16'h2000, 16'hBF0C, 16'hE8B0,
                         16'h8002, 16'h0000, 4, HALT_UNDEF);

            // s65: conditional B<c>.W (T3, step 11).  hw1 = 11110 S cond
            //      imm6, hw2 = 1 0 J1 0 J2 imm11; imm32 =
            //      SignExtend(S:J2:J1:imm6:imm11:'0', 32).  Six parts:
            //      P1 NE taken forward, P2 NE not-taken forward (filler
            //      runs), P3 LT taken (N!=V after cmp 1,2 — same-sign
            //      operands cannot overflow), P4 GE not taken with P3's
            //      flags still live (movw/branch write no flags), P5 a
            //      backward bne.w loop (taken twice, falls through on
            //      Z=1), P6 HI taken (C=1, Z=0).  Results:
            //      r8=0x1111 r9=0x2222 r10=0x3333 r11=0x4444 r12=0x5555
            //      r0=0x7777; the flags must survive the whole run
            //      (N=0 Z=0 C=1 V=0 — the last flag writer is P6's cmp).
            clear_sram;
            clear_rom_head;
            u_rom.mem[0] = 32'h2000_1000;   // initial MSP
            u_rom.mem[1] = 32'h0000_0009;   // reset vector -> 0x08 | 1
            poke_hw(32'h08, 16'h2001); poke_hw(32'h0A, 16'h2102); // movs r0,#1 / r1,#2
            poke_hw(32'h0C, 16'h4288);             // cmp r0, r1 (Z=0 -> NE)
            poke_hw(32'h0E, 16'hF040); poke_hw(32'h10, 16'h8003); // bne.w .L65a
            poke_hw(32'h12, 16'hF64A); poke_hw(32'h14, 16'h28AA); // movw r8,#0xAAAA
            poke_hw(32'h16, 16'hE001);             // b .L65an
            poke_hw(32'h18, 16'hF241); poke_hw(32'h1A, 16'h1811); // movw r8,#0x1111
            poke_hw(32'h1C, 16'h2005); poke_hw(32'h1E, 16'h2105); // movs r0,#5 / r1,#5
            poke_hw(32'h20, 16'h4288);             // cmp r0, r1 (Z=1 -> !NE)
            poke_hw(32'h22, 16'hF040); poke_hw(32'h24, 16'h8003); // bne.w .L65b
            poke_hw(32'h26, 16'hF242); poke_hw(32'h28, 16'h2922); // movw r9,#0x2222
            poke_hw(32'h2A, 16'hE001);             // b .L65bn
            poke_hw(32'h2C, 16'hF64B); poke_hw(32'h2E, 16'h39BB); // movw r9,#0xBBBB
            poke_hw(32'h30, 16'h2001); poke_hw(32'h32, 16'h2102); // movs r0,#1 / r1,#2
            poke_hw(32'h34, 16'h4288);             // cmp r0, r1 (N=1 V=0 -> LT)
            poke_hw(32'h36, 16'hF2C0); poke_hw(32'h38, 16'h8003); // blt.w .L65c
            poke_hw(32'h3A, 16'hF64C); poke_hw(32'h3C, 16'h4ACC); // movw r10,#0xCCCC
            poke_hw(32'h3E, 16'hE001);             // b .L65cn
            poke_hw(32'h40, 16'hF243); poke_hw(32'h42, 16'h3A33); // movw r10,#0x3333
            poke_hw(32'h44, 16'hF280); poke_hw(32'h46, 16'h8003); // bge.w .L65d
            poke_hw(32'h48, 16'hF244); poke_hw(32'h4A, 16'h4B44); // movw r11,#0x4444
            poke_hw(32'h4C, 16'hE001);             // b .L65dn
            poke_hw(32'h4E, 16'hF64D); poke_hw(32'h50, 16'h5BDD); // movw r11,#0xDDDD
            poke_hw(32'h52, 16'h2003);             // movs r0, #3
            poke_hw(32'h54, 16'h3801);             // subs r0, #1   (.L65e)
            poke_hw(32'h56, 16'hF47F); poke_hw(32'h58, 16'hAFFD); // bne.w .L65e (back)
            poke_hw(32'h5A, 16'hF245); poke_hw(32'h5C, 16'h5C55); // movw r12,#0x5555
            poke_hw(32'h5E, 16'h2005); poke_hw(32'h60, 16'h2103); // movs r0,#5 / r1,#3
            poke_hw(32'h62, 16'h4288);             // cmp r0, r1 (C=1 Z=0 -> HI)
            poke_hw(32'h64, 16'hF200); poke_hw(32'h66, 16'h8003); // bhi.w .L65f
            poke_hw(32'h68, 16'hF246); poke_hw(32'h6A, 16'h6066); // movw r0,#0x6666
            poke_hw(32'h6C, 16'hE001);             // b .L65fn
            poke_hw(32'h6E, 16'hF247); poke_hw(32'h70, 16'h7077); // movw r0,#0x7777
            poke_hw(32'h72, 16'hDF00);             // svc 0
            do_reset;
            run_to_halt(400, ok);
            check(ok, "s65: no halt within cycle cap");
            if (ok) begin
                check(halt_cause === HALT_SVC, "s65: halt cause != SVC");
                chk_reg( 8, 32'h0000_1111, "s65");  // P1: NE taken
                chk_reg( 9, 32'h0000_2222, "s65");  // P2: NE not taken
                chk_reg(10, 32'h0000_3333, "s65");  // P3: LT taken
                chk_reg(11, 32'h0000_4444, "s65");  // P4: GE not taken
                chk_reg(12, 32'h0000_5555, "s65");  // P5: backward loop exit
                chk_reg( 0, 32'h0000_7777, "s65");  // P6: HI taken
                check(u_core.n_flag === 1'b0, "s65 N unchanged");
                check(u_core.z_flag === 1'b0, "s65 Z unchanged");
                check(u_core.c_flag === 1'b1, "s65 C unchanged");
                check(u_core.v_flag === 1'b0, "s65 V unchanged");
            end

            // s66: step-11 UNDEF guards.  B<c>.W is NOT permitted inside an
            //      IT block — even as the last instruction (unlike B/BL .W
            //      T4).  gas rewrites bal.w to the T4 form, so the cond-111x
            //      redirect (UDF/SVC/hints space, phase 8) is only reachable
            //      by hand; both hand encodings keep a valid T3 target so
            //      the UNDEF must come from the cond rule, not a bad offset.
            run_hw_image("s66a b<c>.w last slot", 16'hBF0C, 16'h2000,
                         16'hF040, 16'h8002, 16'h0000, 4, HALT_UNDEF);
            run_hw_image("s66b b<c>.w slot 1/2",  16'hBF0C, 16'hF040,
                         16'h8002, 16'h2000, 16'h0000, 4, HALT_UNDEF);
            //      cond 1110/1111 pack into hw1 = 11110 S 111x imm6: the
            //      F380/F3C0 shells — the same hw1 the MRS family uses,
            //      matching the spec's "SEE Related encodings" redirect.
            run_hw_image("s66c b.w cond 1110",    16'hF380, 16'h8002,
                         16'h0000, 16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s66d b.w cond 1111",    16'hF3C0, 16'h8002,
                         16'h0000, 16'h0000, 16'h0000, 2, HALT_UNDEF);

            // s67: the 32-bit bit-field family (step 12).  hw1 op codes
            //      (ir[10]==0, ir[9]==1): 10100 SBFX, 10110 BFI (Rn==1111
            //      redirects to BFC), 11100 UBFX;  hw2 = 0 lsb[4:2] Rd
            //      lsb[1:0] 0 F[4:0] with F = msb (BFI/BFC) or width-1
            //      (extract).  Every byte below is gas-verified.  r1 =
            //      0xFFFF8001 is the source; the checks cover sign/zero
            //      extension, width 1/16/31/32, the lsb=31 boundary, mid-
            //      register insert/clear and flag immunity (cmp 5,3 left
            //      N=0 Z=0 C=1 V=0 and nothing in the family writes flags).
            clear_sram;
            clear_rom_head;
            u_rom.mem[0] = 32'h2000_1000;   // initial MSP
            u_rom.mem[1] = 32'h0000_0009;   // reset vector -> 0x08 | 1
            poke_hw(32'h08, 16'h2005);             // movs r0, #5
            poke_hw(32'h0A, 16'hF05F); poke_hw(32'h0C, 16'h0C03); // movs.w r12,#3
            poke_hw(32'h0E, 16'h4560);             // cmp r0, r12 (N=0 Z=0 C=1 V=0)
            poke_hw(32'h10, 16'hF248); poke_hw(32'h12, 16'h0101); // movw r1,#0x8001
            poke_hw(32'h14, 16'hF6CF); poke_hw(32'h16, 16'h71FF); // movt r1,#0xFFFF
            poke_hw(32'h18, 16'hF341); poke_hw(32'h1A, 16'h420F); // sbfx r2,r1,#16,#16
            poke_hw(32'h1C, 16'hF3C1); poke_hw(32'h1E, 16'h430F); // ubfx r3,r1,#16,#16
            poke_hw(32'h20, 16'hF341); poke_hw(32'h22, 16'h0400); // sbfx r4,r1,#0,#1
            poke_hw(32'h24, 16'hF3C1); poke_hw(32'h26, 16'h0540); // ubfx r5,r1,#1,#1
            poke_hw(32'h28, 16'hF341); poke_hw(32'h2A, 16'h065E); // sbfx r6,r1,#1,#31
            poke_hw(32'h2C, 16'hF3C1); poke_hw(32'h2E, 16'h071F); // ubfx r7,r1,#0,#32
            poke_hw(32'h30, 16'hF242); poke_hw(32'h32, 16'h58A5); // movw r8,#0x25A5
            poke_hw(32'h34, 16'hF2C2); poke_hw(32'h36, 16'h58A5); // movt r8,#0x25A5
            poke_hw(32'h38, 16'hF361); poke_hw(32'h3A, 16'h280F); // bfi r8,r1,#8,#8
            poke_hw(32'h3C, 16'hF361); poke_hw(32'h3E, 16'h091F); // bfi r9,r1,#0,#32
            poke_hw(32'h40, 16'hF64F); poke_hw(32'h42, 16'h7AFF); // movw r10,#0xFFFF
            poke_hw(32'h44, 16'hF6CF); poke_hw(32'h46, 16'h7AFF); // movt r10,#0xFFFF
            poke_hw(32'h48, 16'hF36F); poke_hw(32'h4A, 16'h4A1F); // bfc r10,#16,#16
            poke_hw(32'h4C, 16'hF64F); poke_hw(32'h4E, 16'h7BFF); // movw r11,#0xFFFF
            poke_hw(32'h50, 16'hF6CF); poke_hw(32'h52, 16'h7BFF); // movt r11,#0xFFFF
            poke_hw(32'h54, 16'hF36F); poke_hw(32'h56, 16'h0B0F); // bfc r11,#0,#16
            poke_hw(32'h58, 16'hF3C1); poke_hw(32'h5A, 16'h75C0); // ubfx r5,r1,#31,#1
            poke_hw(32'h5C, 16'hF361); poke_hw(32'h5E, 16'h78DF); // bfi r8,r1,#31,#1
            poke_hw(32'h60, 16'hDF00);             // svc 0
            do_reset;
            run_to_halt(400, ok);
            check(ok, "s67: no halt within cycle cap");
            if (ok) begin
                check(halt_cause === HALT_SVC, "s67: halt cause != SVC");
                chk_reg( 1, 32'hFFFF_8001, "s67");  // source
                chk_reg( 2, 32'hFFFF_FFFF, "s67");  // sbfx [31:16] sign
                chk_reg( 3, 32'h0000_FFFF, "s67");  // ubfx [31:16]
                chk_reg( 4, 32'hFFFF_FFFF, "s67");  // sbfx bit0 sign
                chk_reg( 5, 32'h0000_0001, "s67");  // ubfx bit31 (boundary)
                chk_reg( 6, 32'hFFFF_C000, "s67");  // sbfx [31:1] w31 sign
                chk_reg( 7, 32'hFFFF_8001, "s67");  // ubfx whole (width 32)
                chk_reg( 8, 32'hA5A5_01A5, "s67");  // bfi mid + bfi bit31
                chk_reg( 9, 32'hFFFF_8001, "s67");  // bfi full copy
                chk_reg(10, 32'h0000_FFFF, "s67");  // bfc high clear
                chk_reg(11, 32'hFFFF_0000, "s67");  // bfc low clear
                check(u_core.n_flag === 1'b0, "s67 N unchanged");
                check(u_core.z_flag === 1'b0, "s67 Z unchanged");
                check(u_core.c_flag === 1'b1, "s67 C unchanged");
                check(u_core.v_flag === 1'b0, "s67 V unchanged");
            end

            // s68: step-12 UNDEF guards, all hand-encoded (gas rejects
            //      every corner).  hw2 field order: 0 lsb[4:2] Rd lsb[1:0]
            //      0 F[4:0].  d in {13,15}; n in {13,15} (extract only —
            //      BFI's n==15 is the legal BFC redirect, covered by s67);
            //      msb<lsb; lsb+width-1>31 (extract).
            run_hw_image("s68a sbfx d=13", 16'hF341, 16'h0D0F,
                         16'h0000, 16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s68b sbfx d=15", 16'hF341, 16'h0F0F,
                         16'h0000, 16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s68c sbfx n=13", 16'hF34D, 16'h020F,
                         16'h0000, 16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s68d sbfx n=15", 16'hF34F, 16'h020F,
                         16'h0000, 16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s68e sbfx lsb+w>31", 16'hF341, 16'h7205,
                         16'h0000, 16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s68f ubfx d=15", 16'hF3C1, 16'h0F0F,
                         16'h0000, 16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s68g bfi d=13",  16'hF361, 16'h0D0F,
                         16'h0000, 16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s68h bfi n=13",  16'hF36D, 16'h020F,
                         16'h0000, 16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s68i bfi msb<lsb", 16'hF361, 16'h1202,
                         16'h0000, 16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s68j bfc msb<lsb", 16'hF36F, 16'h1202,
                         16'h0000, 16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s68k bfc d=15",  16'hF36F, 16'h0F0F,
                         16'h0000, 16'h0000, 16'h0000, 2, HALT_UNDEF);

            // s69: the saturating ops (step 13).  hw1 = 11110 0 1 1 usat 0
            //      sh 0 Rn (ir[7]=USAT select, ir[5]=sh: 0 LSL / 1 ASR);
            //      hw2 = 0 imm3 Rd imm2 0 sat_imm.  saturate_to = sat_imm+1
            //      (SSAT, 1..32) / sat_imm (USAT, 0..31); the user immediate
            //      #N is saturate_to, so the SSAT field is N-1 and the USAT
            //      field is N.  Sources: r1=-32767, r2=32767, r3=2^31-1,
            //      r4=-2^31.  The checks cover signed/unsigned saturation in
            //      both directions, the sat_to=0/1/32 boundaries, LSL/ASR
            //      shifts, N/Z/C/V immunity (cmp r1,r2 = -65534 leaves
            //      N=1 Z=0 C=1 V=0 and nothing in the family writes them) and
            //      the sticky Q set on saturation.  Every byte is gas-verified.
            clear_sram;
            clear_rom_head;
            u_rom.mem[0] = 32'h2000_1000;   // initial MSP
            u_rom.mem[1] = 32'h0000_0009;   // reset vector -> 0x08 | 1
            poke_hw(32'h08, 16'hF248); poke_hw(32'h0A, 16'h0101); // movw r1,#0x8001
            poke_hw(32'h0C, 16'hF6CF); poke_hw(32'h0E, 16'h71FF); // movt r1,#0xFFFF
            poke_hw(32'h10, 16'hF647); poke_hw(32'h12, 16'h72FF); // movw r2,#0x7FFF
            poke_hw(32'h14, 16'hF64F); poke_hw(32'h16, 16'h73FF); // movw r3,#0xFFFF
            poke_hw(32'h18, 16'hF6C7); poke_hw(32'h1A, 16'h73FF); // movt r3,#0x7FFF
            poke_hw(32'h1C, 16'hF240); poke_hw(32'h1E, 16'h0400); // movw r4,#0
            poke_hw(32'h20, 16'hF2C8); poke_hw(32'h22, 16'h0400); // movt r4,#0x8000
            poke_hw(32'h24, 16'h4291);             // cmp r1,r2 (N=1 Z=0 C=1 V=0)
            poke_hw(32'h26, 16'hF303); poke_hw(32'h28, 16'h0507); // ssat r5,#8,r3
            poke_hw(32'h2A, 16'hF304); poke_hw(32'h2C, 16'h0607); // ssat r6,#8,r4
            poke_hw(32'h2E, 16'hF301); poke_hw(32'h30, 16'h070F); // ssat r7,#16,r1
            poke_hw(32'h32, 16'hF301); poke_hw(32'h34, 16'h081F); // ssat r8,#32,r1
            poke_hw(32'h36, 16'hF381); poke_hw(32'h38, 16'h0908); // usat r9,#8,r1
            poke_hw(32'h3A, 16'hF383); poke_hw(32'h3C, 16'h0A08); // usat r10,#8,r3
            poke_hw(32'h3E, 16'hF382); poke_hw(32'h40, 16'h0B10); // usat r11,#16,r2
            poke_hw(32'h42, 16'hF382); poke_hw(32'h44, 16'h0C00); // usat r12,#0,r2
            poke_hw(32'h46, 16'hF324); poke_hw(32'h48, 16'h0040); // ssat r0,#1,r4,asr#1
            poke_hw(32'h4A, 16'hF303); poke_hw(32'h4C, 16'h0546); // ssat r5,#7,r3,lsl#1
            poke_hw(32'h4E, 16'hF3A3); poke_hw(32'h50, 16'h065F); // usat r6,#31,r3,asr#1
            poke_hw(32'h52, 16'hDF00);             // svc 0
            do_reset;
            run_to_halt(500, ok);
            check(ok, "s69: no halt within cycle cap");
            if (ok) begin
                check(halt_cause === HALT_SVC, "s69: halt cause != SVC");
                chk_reg( 5, 32'hFFFF_FFFE, "s69");  // ssat #7 lsl#1: -2 in range
                chk_reg( 6, 32'h3FFF_FFFF, "s69");  // usat #31 asr#1: in range
                chk_reg( 7, 32'hFFFF_8001, "s69");  // ssat #16: in range
                chk_reg( 8, 32'hFFFF_8001, "s69");  // ssat #32: identity
                chk_reg( 9, 32'h0000_0000, "s69");  // usat #8: neg -> 0
                chk_reg(10, 32'h0000_00FF, "s69");  // usat #8: pos sat -> 255
                chk_reg(11, 32'h0000_7FFF, "s69");  // usat #16: in range
                chk_reg(12, 32'h0000_0000, "s69");  // usat #0: -> 0
                chk_reg( 0, 32'hFFFF_FFFF, "s69");  // ssat #1 asr#1: neg sat -> -1
                check(u_core.n_flag === 1'b1, "s69 N unchanged");
                check(u_core.z_flag === 1'b0, "s69 Z unchanged");
                check(u_core.c_flag === 1'b1, "s69 C unchanged");
                check(u_core.v_flag === 1'b0, "s69 V unchanged");
                check(u_core.q_flag === 1'b1, "s69 Q set on saturation");
            end

            // s69b: Q stays 0 when nothing saturates (reset clears it; every
            //       op here is in range / identity, so the family must not
            //       set the sticky Q).
            clear_sram;
            clear_rom_head;
            u_rom.mem[0] = 32'h2000_1000;   // initial MSP
            u_rom.mem[1] = 32'h0000_0009;   // reset vector -> 0x08 | 1
            poke_hw(32'h08, 16'hF248); poke_hw(32'h0A, 16'h0101); // movw r1,#0x8001
            poke_hw(32'h0C, 16'hF6CF); poke_hw(32'h0E, 16'h71FF); // movt r1,#0xFFFF
            poke_hw(32'h10, 16'hF647); poke_hw(32'h12, 16'h72FF); // movw r2,#0x7FFF
            poke_hw(32'h14, 16'hF64F); poke_hw(32'h16, 16'h73FF); // movw r3,#0xFFFF
            poke_hw(32'h18, 16'hF6C7); poke_hw(32'h1A, 16'h73FF); // movt r3,#0x7FFF
            poke_hw(32'h1C, 16'hF301); poke_hw(32'h1E, 16'h050F); // ssat r5,#16,r1
            poke_hw(32'h20, 16'hF382); poke_hw(32'h22, 16'h0610); // usat r6,#16,r2
            poke_hw(32'h24, 16'hF303); poke_hw(32'h26, 16'h071F); // ssat r7,#32,r3
            poke_hw(32'h28, 16'hDF00);             // svc 0
            do_reset;
            run_to_halt(500, ok);
            check(ok, "s69b: no halt within cycle cap");
            if (ok) begin
                check(halt_cause === HALT_SVC, "s69b: halt cause != SVC");
                chk_reg( 5, 32'hFFFF_8001, "s69b"); // ssat #16 in range
                chk_reg( 6, 32'h0000_7FFF, "s69b"); // usat #16 in range
                chk_reg( 7, 32'h7FFF_FFFF, "s69b"); // ssat #32 identity
                check(u_core.q_flag === 1'b0, "s69b Q clear when no saturation");
            end

            // s70: step-13 UNDEF guards, hand-encoded.  d/n in {13,15} for
            //      both forms; ASR #0 (sh=1 && imm3:imm2==0) — the
            //      HaveDSPExt redirect to SSAT16/USAT16, UNDEFINED here.
            //      gas rejects d/n in {13,15} and rewrites "asr #0" to
            //      "lsl #0" (sh=0), so only hand encoding reaches these.
            run_hw_image("s70a ssat d=13", 16'hF305, 16'h0D06,
                         16'h0000, 16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s70b ssat d=15", 16'hF305, 16'h0F06,
                         16'h0000, 16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s70c ssat n=13", 16'hF30D, 16'h0606,
                         16'h0000, 16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s70d ssat n=15", 16'hF30F, 16'h0606,
                         16'h0000, 16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s70e usat d=13", 16'hF385, 16'h0D07,
                         16'h0000, 16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s70f usat d=15", 16'hF385, 16'h0F07,
                         16'h0000, 16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s70g usat n=13", 16'hF38D, 16'h0607,
                         16'h0000, 16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s70h usat n=15", 16'hF38F, 16'h0607,
                         16'h0000, 16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s70i ssat asr#0", 16'hF325, 16'h0606,
                         16'h0000, 16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s70j usat asr#0", 16'hF3A5, 16'h0707,
                         16'h0000, 16'h0000, 16'h0000, 2, HALT_UNDEF);

            // s71: the 32-bit hints and miscellaneous control group
            //      (step 14).  Every member executes as a NOP in this model
            //      (no event register, power management or observable
            //      barrier ordering — same convention as the 16-bit hints),
            //      so registers, flags and the sticky Q must survive
            //      untouched.  Q is set first by a saturating SSAT; cmp
            //      r0,r12 leaves N=0 Z=0 C=1 V=0.  The don't-care corners
            //      (ir2[11]=1, ir2[13]=1, ir2[11:8]=0000) are hand-encoded
            //      and permitted by the A5-143 / DMB-page diagrams.
            clear_sram;
            clear_rom_head;
            u_rom.mem[0] = 32'h2000_1000;   // initial MSP
            u_rom.mem[1] = 32'h0000_0009;   // reset vector -> 0x08 | 1
            poke_hw(32'h08, 16'h2005);             // movs r0, #5
            poke_hw(32'h0A, 16'hF05F); poke_hw(32'h0C, 16'h0C03); // movs r12,#3
            poke_hw(32'h0E, 16'h4560);             // cmp r0, r12
            poke_hw(32'h10, 16'hF647); poke_hw(32'h12, 16'h73FF); // movw r3,#0x7FFF
            poke_hw(32'h14, 16'hF6C7); poke_hw(32'h16, 16'h73FF); // movt r3,#0x7FFF
            poke_hw(32'h18, 16'hF303); poke_hw(32'h1A, 16'h0507); // ssat r5,#8,r3 -> Q=1
            poke_hw(32'h1C, 16'hF3AF); poke_hw(32'h1E, 16'h8000); // nop.w
            poke_hw(32'h20, 16'hF3AF); poke_hw(32'h22, 16'h8001); // yield.w
            poke_hw(32'h24, 16'hF3AF); poke_hw(32'h26, 16'h8002); // wfe.w
            poke_hw(32'h28, 16'hF3AF); poke_hw(32'h2A, 16'h8003); // wfi.w
            poke_hw(32'h2C, 16'hF3AF); poke_hw(32'h2E, 16'h8004); // sev.w
            poke_hw(32'h30, 16'hF3AF); poke_hw(32'h32, 16'h8014); // csdb
            poke_hw(32'h34, 16'hF3AF); poke_hw(32'h36, 16'h80F3); // dbg #3
            poke_hw(32'h38, 16'hF3AF); poke_hw(32'h3A, 16'h8005); // unallocated hint
            poke_hw(32'h3C, 16'hF3AF); poke_hw(32'h3E, 16'h8800); // hint, ir2[11]=1
            poke_hw(32'h40, 16'hF3AF); poke_hw(32'h42, 16'hA000); // hint, ir2[13]=1
            poke_hw(32'h44, 16'hF3BF); poke_hw(32'h46, 16'h8F2F); // clrex
            poke_hw(32'h48, 16'hF3BF); poke_hw(32'h4A, 16'h8F4F); // dsb
            poke_hw(32'h4C, 16'hF3BF); poke_hw(32'h4E, 16'h8F41); // dsb #1 (reserved opt)
            poke_hw(32'h50, 16'hF3BF); poke_hw(32'h52, 16'h8F5F); // dmb
            poke_hw(32'h54, 16'hF3BF); poke_hw(32'h56, 16'h8F6F); // isb
            poke_hw(32'h58, 16'hF3BF); poke_hw(32'h5A, 16'h8F40); // ssbb
            poke_hw(32'h5C, 16'hF3BF); poke_hw(32'h5E, 16'h8F44); // pssbb
            poke_hw(32'h60, 16'hF3BF); poke_hw(32'h62, 16'h802F); // clrex, ir2[11:8]=0
            poke_hw(32'h64, 16'hF3BF); poke_hw(32'h66, 16'hA02F); // clrex, ir2[13]=1
            poke_hw(32'h68, 16'hDF00);             // svc 0
            do_reset;
            run_to_halt(500, ok);
            check(ok, "s71: no halt within cycle cap");
            if (ok) begin
                check(halt_cause === HALT_SVC, "s71: halt cause != SVC");
                chk_reg( 0, 32'h0000_0005, "s71");
                chk_reg( 3, 32'h7FFF_7FFF, "s71");  // movw+movt #0x7FFF halves
                chk_reg( 5, 32'h0000_007F, "s71");  // ssat saturated to 127
                chk_reg(12, 32'h0000_0003, "s71");
                check(u_core.n_flag === 1'b0, "s71 N unchanged");
                check(u_core.z_flag === 1'b0, "s71 Z unchanged");
                check(u_core.c_flag === 1'b1, "s71 C unchanged");
                check(u_core.v_flag === 1'b0, "s71 V unchanged");
                check(u_core.q_flag === 1'b1, "s71 Q unchanged");
            end

            // s71b: hints and unrestricted misc control inside an IT block
            //       execute (or are skipped) without UNDEF; r1=7 proves the
            //       stream continued past the block.  Slot 1 (EQ, true)
            //       takes nop.w; slot 2 (NE, false) takes clrex — a decode
            //       UNDEF would fire even in a false slot, so both prove
            //       the encodings are allocated.
            clear_rom_head;
            u_rom.mem[0] = 32'h2000_1000;   // initial MSP
            u_rom.mem[1] = 32'h0000_0009;   // reset vector -> 0x08 | 1
            poke_hw(32'h08, 16'h2000);             // movs r0, #0 (Z=1)
            poke_hw(32'h0A, 16'hBF0C);             // ite eq (2 slots)
            poke_hw(32'h0C, 16'hF3AF); poke_hw(32'h0E, 16'h8000); // nop.w (slot 1)
            poke_hw(32'h10, 16'hF3BF); poke_hw(32'h12, 16'h8F2F); // clrex (slot 2)
            poke_hw(32'h14, 16'h2107);             // movs r1, #7 (after block)
            poke_hw(32'h16, 16'hDF00);             // svc 0
            do_reset;
            run_to_halt(300, ok);
            check(ok, "s71b: no halt within cycle cap");
            if (ok) begin
                check(halt_cause === HALT_SVC, "s71b: halt cause != SVC");
                chk_reg( 1, 32'h0000_0007, "s71b");
            end

            // s72: step-14 UNDEF guards, hand-encoded.  The 32-bit CPS row
            //      (hw2[10:8] != 000), reserved misc opc values, the MSR /
            //      MRS / unallocated ops of the op1=0x0 space, and the
            //      IT-block restrictions (ISB, CSDB, SSBB, PSSBB and
            //      the T3 branch — bare InITBlock(), unlike T4).  (The UDF
            //      row op=1111111 moved out of this guard set in step 17 —
            //      it now decodes to HALT_UDF; see s72e / s76.)
            run_hw_image("s72a cps row op1 001", 16'hF3AF, 16'h8100,
                         16'h0000, 16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s72b cps row 8Fx0",    16'hF3AF, 16'h8F00,
                         16'h0000, 16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s72c misc opc 0011",   16'hF3BF, 16'h8F3F,
                         16'h0000, 16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s72d misc opc 0000",   16'hF3BF, 16'h8F00,
                         16'h0000, 16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s72e udf 32-bit dec",  16'hF7F0, 16'hA0AF,
                         16'h0000, 16'h0000, 16'h0000, 2, HALT_UDF);
            run_hw_image("s72f mrs op 0111110",  16'hF3EF, 16'h8000,
                         16'h0000, 16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s72g msr op 0111000",  16'hF380, 16'h8000,
                         16'h0000, 16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s72h unalloc op 0111100", 16'hF3C0, 16'h8000,
                         16'h0000, 16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s72i T3 branch in it", 16'h2001, 16'h2801,
                         16'hBF0C, 16'hF000, 16'h8000, 5, HALT_UNDEF);
            run_hw_image("s72j csdb in it",      16'h2000, 16'hBF08,
                         16'hF3AF, 16'h8014, 16'h0000, 4, HALT_UNDEF);
            run_hw_image("s72k isb in it",       16'h2000, 16'hBF08,
                         16'hF3BF, 16'h8F6F, 16'h0000, 4, HALT_UNDEF);
            run_hw_image("s72l ssbb in it",      16'h2000, 16'hBF08,
                         16'hF3BF, 16'h8F40, 16'h0000, 4, HALT_UNDEF);
            run_hw_image("s72m pssbb in it",     16'h2000, 16'hBF08,
                         16'hF3BF, 16'h8F44, 16'h0000, 4, HALT_UNDEF);

            // s73: step-15 T-variant (unprivileged) load/store family —
            //      LDRBT/LDRHT/LDRT/LDRSBT/LDRSHT/STRT/STRBT/STRHT all
            //      decode through the same step-8 slots as their
            //      privileged base forms (MemU_unpriv is the privileged
            //      path in this MPU-less model): unindexed add of imm8,
            //      no writeback, no post-index.  Data lives at
            //      0x20001000; the flags set by cmp r11,r11 (N=0 Z=1
            //      C=1 V=0) must survive the whole cluster untouched.
            clear_sram;
            clear_rom_head;
            u_rom.mem[0] = 32'h2000_1800;   // initial MSP (clear of data)
            u_rom.mem[1] = 32'h0000_0009;   // reset vector -> 0x08 | 1
            poke_hw(32'h08, 16'hF241); poke_hw(32'h0A, 16'h0000); // movw r0,#0x1000
            poke_hw(32'h0C, 16'hF2C2); poke_hw(32'h0E, 16'h0000); // movt r0,#0x2000
            poke_hw(32'h10, 16'hF248); poke_hw(32'h12, 16'h7765); // movw r7,#0x8765
            poke_hw(32'h14, 16'hF2C1); poke_hw(32'h16, 16'h2734); // movt r7,#0x1234
            poke_hw(32'h18, 16'hF8C0); poke_hw(32'h1A, 16'h7000); // str.w r7,[r0]
            poke_hw(32'h1C, 16'hF64A); poke_hw(32'h1E, 16'h39CD); // movw r9,#0xABCD
            poke_hw(32'h20, 16'hF2C0); poke_hw(32'h22, 16'h0900); // movt r9,#0
            poke_hw(32'h24, 16'hF8C0); poke_hw(32'h26, 16'h9008); // str.w r9,[r0,#8]
            poke_hw(32'h28, 16'hF64B); poke_hw(32'h2A, 16'h68EF); // movw r8,#0xBEEF
            poke_hw(32'h2C, 16'hF6CD); poke_hw(32'h2E, 16'h68AD); // movt r8,#0xDEAD
            poke_hw(32'h30, 16'hF840); poke_hw(32'h32, 16'h8E04); // strt  r8,[r0,#4]
            poke_hw(32'h34, 16'hF800); poke_hw(32'h36, 16'h8E0C); // strbt r8,[r0,#12]
            poke_hw(32'h38, 16'hF820); poke_hw(32'h3A, 16'h8E0E); // strht r8,[r0,#14]
            poke_hw(32'h3C, 16'hF05F); poke_hw(32'h3E, 16'h0B03); // movs  r11,#3
            poke_hw(32'h40, 16'h45DB);             // cmp r11,r11 -> Z=1
            poke_hw(32'h42, 16'hF810); poke_hw(32'h44, 16'h1E00); // ldrbt r1,[r0]
            poke_hw(32'h46, 16'hF830); poke_hw(32'h48, 16'h2E00); // ldrht r2,[r0]
            poke_hw(32'h4A, 16'hF850); poke_hw(32'h4C, 16'h3E04); // ldrt  r3,[r0,#4]
            poke_hw(32'h4E, 16'hF810); poke_hw(32'h50, 16'h4E01); // ldrbt r4,[r0,#1]
            poke_hw(32'h52, 16'hF910); poke_hw(32'h54, 16'h5E01); // ldrsbt r5,[r0,#1]
            poke_hw(32'h56, 16'hF930); poke_hw(32'h58, 16'h6E08); // ldrsht r6,[r0,#8]
            poke_hw(32'h5A, 16'hF830); poke_hw(32'h5C, 16'hAE08); // ldrht r10,[r0,#8]
            poke_hw(32'h5E, 16'hF810); poke_hw(32'h60, 16'hCE0C); // ldrbt r12,[r0,#12]
            poke_hw(32'h62, 16'hDF00);             // svc 0
            do_reset;
            run_to_halt(500, ok);
            check(ok, "s73: no halt within cycle cap");
            if (ok) begin
                check(halt_cause === HALT_SVC, "s73: halt cause != SVC");
                chk_reg( 0, 32'h2000_1000, "s73");
                chk_reg( 1, 32'h0000_0065, "s73");  // ldrbt zero-extend
                chk_reg( 2, 32'h0000_8765, "s73");  // ldrht zero-extend
                chk_reg( 3, 32'hDEAD_BEEF, "s73");  // ldrt word
                chk_reg( 4, 32'h0000_0087, "s73");  // ldrbt offset 1
                chk_reg( 5, 32'hFFFF_FF87, "s73");  // ldrsbt sign-extend
                chk_reg( 6, 32'hFFFF_ABCD, "s73");  // ldrsht sign-extend
                chk_reg( 7, 32'h1234_8765, "s73");
                chk_reg( 8, 32'hDEAD_BEEF, "s73");
                chk_reg( 9, 32'h0000_ABCD, "s73");
                chk_reg(10, 32'h0000_ABCD, "s73");  // ldrht offset 8
                chk_reg(11, 32'h0000_0003, "s73");
                chk_reg(12, 32'h0000_00EF, "s73");  // ldrbt strbt round trip
                check(u_core.n_flag === 1'b0, "s73 N unchanged");
                check(u_core.z_flag === 1'b1, "s73 Z unchanged");
                check(u_core.c_flag === 1'b1, "s73 C unchanged");
                check(u_core.v_flag === 1'b0, "s73 V unchanged");
                chk_word(1024, 32'h1234_8765, "s73");  // str.w [r0]
                chk_word(1025, 32'hDEAD_BEEF, "s73");  // strt [r0,#4]
                chk_word(1026, 32'h0000_ABCD, "s73");  // str.w [r0,#8]
                chk_word(1027, 32'hBEEF_00EF, "s73");  // strbt+strht lanes
            end

            // s73b: step-15 UNDEF guards, hand-encoded.  t in {13,15} on
            //      every T-variant (a load with t==15 is NOT the PLD
            //      redirect — that needs marker 100 — and a store with
            //      t in {13,15} is UNPREDICTABLE), stores with Rn==15
            //      (UNDEFINED: no literal redirect exists for stores),
            //      and the marker 000/010 regressions beside the new
            //      marker-110 fall-through.
            run_hw_image("s73a ldrbt t13",  16'hF811, 16'hDE00,
                         16'h0000, 16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s73b ldrbt t15",  16'hF811, 16'hFE00,
                         16'h0000, 16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s73c ldrt t13",   16'hF851, 16'hDE00,
                         16'h0000, 16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s73d strt t13",   16'hF841, 16'hDE00,
                         16'h0000, 16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s73e strt t15",   16'hF841, 16'hFE00,
                         16'h0000, 16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s73f strt rn15",  16'hF84F, 16'h0E04,
                         16'h0000, 16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s73g puw 000",    16'hF851, 16'h8802,
                         16'h0000, 16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s73h puw 010",    16'hF851, 16'h8A02,
                         16'h0000, 16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s73i ldrsbt t15", 16'hF911, 16'hFE00,
                         16'h0000, 16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s73j ldrsht t13", 16'hF933, 16'hDE00,
                         16'h0000, 16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s73k strbt t15",  16'hF801, 16'hFE00,
                         16'h0000, 16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s73l strht t13",  16'hF821, 16'hDE00,
                         16'h0000, 16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s73m strbt rn15", 16'hF80F, 16'h0E04,
                         16'h0000, 16'h0000, 16'h0000, 2, HALT_UNDEF);

            // s74: step-16 word-granular exclusive family — the full local
            //      monitor lifecycle (A3.4 / A3.4.1).  LDREX tags the word
            //      block and sets Exclusive Access; a matching STREX stores
            //      and returns 0; a stale STREX (monitor back Open) returns 1
            //      without touching memory; an address mismatch returns 1
            //      without storing; CLREX clears the tag; and a normal store
            //      in between does NOT clear it (IMPLEMENTATION DEFINED
            //      choice: the one-tag word block survives).  The flags set
            //      by cmp survive the whole cluster untouched.
            clear_sram;
            clear_rom_head;
            u_rom.mem[0] = 32'h2000_1800;   // initial MSP (clear of data)
            u_rom.mem[1] = 32'h0000_0009;   // reset vector -> 0x08 | 1
            poke_hw(32'h08, 16'hF241); poke_hw(32'h0A, 16'h0000); // movw r0,#0x1000
            poke_hw(32'h0C, 16'hF2C2); poke_hw(32'h0E, 16'h0000); // movt r0,#0x2000
            poke_hw(32'h10, 16'hF248); poke_hw(32'h12, 16'h7165); // movw r1,#0x8765
            poke_hw(32'h14, 16'hF2C2); poke_hw(32'h16, 16'h1134); // movt r1,#0x2134
            poke_hw(32'h18, 16'hF64B); poke_hw(32'h1A, 16'h66EF); // movw r6,#0xBEEF
            poke_hw(32'h1C, 16'hF6CD); poke_hw(32'h1E, 16'h66AD); // movt r6,#0xDEAD
            poke_hw(32'h20, 16'hF64C); poke_hw(32'h22, 16'h5BAB); // movw r11,#0xCDAB
            poke_hw(32'h24, 16'hF05F); poke_hw(32'h26, 16'h0C05); // movs.w r12,#5
            poke_hw(32'h28, 16'hF1BC); poke_hw(32'h2A, 16'h0F05); // cmp.w r12,#5
            poke_hw(32'h2C, 16'h6001);             // str  r1,[r0]
            poke_hw(32'h2E, 16'h6046);             // str  r6,[r0,#4]
            poke_hw(32'h30, 16'hE850); poke_hw(32'h32, 16'h2F00); // ldrex r2,[r0]
            poke_hw(32'h34, 16'hE840); poke_hw(32'h36, 16'h2300); // strex r3,r2,[r0] hit
            poke_hw(32'h38, 16'hE840); poke_hw(32'h3A, 16'h2400); // strex r4,r2,[r0] Open
            poke_hw(32'h3C, 16'hE850); poke_hw(32'h3E, 16'h5F01); // ldrex r5,[r0,#4]
            poke_hw(32'h40, 16'hE840); poke_hw(32'h42, 16'h1600); // strex r6,r1,[r0] mismatch
            poke_hw(32'h44, 16'hE850); poke_hw(32'h46, 16'h7F00); // ldrex r7,[r0]
            poke_hw(32'h48, 16'hF3BF); poke_hw(32'h4A, 16'h8F2F); // clrex
            poke_hw(32'h4C, 16'hE840); poke_hw(32'h4E, 16'h2800); // strex r8,r2,[r0] Open
            poke_hw(32'h50, 16'hF8C0); poke_hw(32'h52, 16'hB008); // str.w r11,[r0,#8]
            poke_hw(32'h54, 16'hE850); poke_hw(32'h56, 16'h9F02); // ldrex r9,[r0,#8]
            poke_hw(32'h58, 16'h6081);             // str r1,[r0,#8] (tag survives)
            poke_hw(32'h5A, 16'hE840); poke_hw(32'h5C, 16'hBA02); // strex r10,r11,[r0,#8] hit
            poke_hw(32'h5E, 16'hDF00);             // svc 0
            do_reset;
            run_to_halt(500, ok);
            check(ok, "s74: no halt within cycle cap");
            if (ok) begin
                check(halt_cause === HALT_SVC, "s74: halt cause != SVC");
                chk_reg( 0, 32'h2000_1000, "s74");
                chk_reg( 1, 32'h2134_8765, "s74");
                chk_reg( 2, 32'h2134_8765, "s74");  // ldrex word0
                chk_reg( 3, 32'h0000_0000, "s74");  // strex hit
                chk_reg( 4, 32'h0000_0001, "s74");  // strex Open
                chk_reg( 5, 32'hDEAD_BEEF, "s74");  // ldrex word1
                chk_reg( 6, 32'h0000_0001, "s74");  // strex mismatch
                chk_reg( 7, 32'h2134_8765, "s74");  // ldrex word0
                chk_reg( 8, 32'h0000_0001, "s74");  // strex after clrex
                chk_reg( 9, 32'h0000_CDAB, "s74");  // ldrex word2
                chk_reg(10, 32'h0000_0000, "s74");  // strex hit (tag survived)
                chk_reg(11, 32'h0000_CDAB, "s74");
                chk_reg(12, 32'h0000_0005, "s74");
                check(u_core.n_flag === 1'b0, "s74 N unchanged");
                check(u_core.z_flag === 1'b1, "s74 Z unchanged");
                check(u_core.c_flag === 1'b1, "s74 C unchanged");
                check(u_core.v_flag === 1'b0, "s74 V unchanged");
                chk_word(1024, 32'h2134_8765, "s74");  // mem[0] never written
                chk_word(1025, 32'hDEAD_BEEF, "s74");  // mem[1] never written
                chk_word(1026, 32'h0000_CDAB, "s74");  // mem[2] restored by strex
            end

            // s74b: step-16 byte/halfword exclusive forms (LDREXB/LDREXH/
            //      STREXB/STREXH) over the word-granular monitor.  A byte
            //      load zero-extends, a halfword load zero-extends, a store
            //      to a different word fails (status 1, no access), and a
            //      store to a different byte inside the same tagged word
            //      block hits (IMPLEMENTATION DEFINED region size: one
            //      4-byte block per tag).
            clear_sram;
            clear_rom_head;
            u_rom.mem[0] = 32'h2000_1800;   // initial MSP (clear of data)
            u_rom.mem[1] = 32'h0000_0009;   // reset vector -> 0x08 | 1
            poke_hw(32'h08, 16'hF241); poke_hw(32'h0A, 16'h0110); // movw r1,#0x1010
            poke_hw(32'h0C, 16'hF2C2); poke_hw(32'h0E, 16'h0100); // movt r1,#0x2000
            poke_hw(32'h10, 16'hF241); poke_hw(32'h12, 16'h0214); // movw r2,#0x1014
            poke_hw(32'h14, 16'hF2C2); poke_hw(32'h16, 16'h0200); // movt r2,#0x2000
            poke_hw(32'h18, 16'hF64C); poke_hw(32'h1A, 16'h55EF); // movw r5,#0xCDEF
            poke_hw(32'h1C, 16'hF6C8); poke_hw(32'h1E, 16'h15AB); // movt r5,#0x89AB
            poke_hw(32'h20, 16'h600D);             // str r5,[r1]
            poke_hw(32'h22, 16'h6015);             // str r5,[r2]
            poke_hw(32'h24, 16'hE8D1); poke_hw(32'h26, 16'h3F4F); // ldrexb r3,[r1]
            poke_hw(32'h28, 16'hF240); poke_hw(32'h2A, 16'h0337); // movw r3,#0x37
            poke_hw(32'h2C, 16'hE8C1); poke_hw(32'h2E, 16'h3F46); // strexb r6,r3,[r1] hit
            poke_hw(32'h30, 16'hE8C1); poke_hw(32'h32, 16'h3F47); // strexb r7,r3,[r1] Open
            poke_hw(32'h34, 16'hE8D2); poke_hw(32'h36, 16'h4F5F); // ldrexh r4,[r2]
            poke_hw(32'h38, 16'hF240); poke_hw(32'h3A, 16'h2448); // movw r4,#0x248
            poke_hw(32'h3C, 16'hE8C2); poke_hw(32'h3E, 16'h4F58); // strexh r8,r4,[r2] hit
            poke_hw(32'h40, 16'hE8D2); poke_hw(32'h42, 16'h9F5F); // ldrexh r9,[r2]
            poke_hw(32'h44, 16'hE8C1); poke_hw(32'h46, 16'h9F4A); // strexb r10,r9,[r1] mismatch
            poke_hw(32'h48, 16'hF241); poke_hw(32'h4A, 16'h0011); // movw r0,#0x1011
            poke_hw(32'h4C, 16'hF2C2); poke_hw(32'h4E, 16'h0000); // movt r0,#0x2000
            poke_hw(32'h50, 16'hE8D1); poke_hw(32'h52, 16'hBF4F); // ldrexb r11,[r1]
            poke_hw(32'h54, 16'hE8C0); poke_hw(32'h56, 16'hBF4C); // strexb r12,r11,[r0] same word
            poke_hw(32'h58, 16'hDF00);             // svc 0
            do_reset;
            run_to_halt(500, ok);
            check(ok, "s74b: no halt within cycle cap");
            if (ok) begin
                check(halt_cause === HALT_SVC, "s74b: halt cause != SVC");
                chk_reg( 0, 32'h2000_1011, "s74b");
                chk_reg( 1, 32'h2000_1010, "s74b");
                chk_reg( 2, 32'h2000_1014, "s74b");
                chk_reg( 3, 32'h0000_0037, "s74b");  // movw r3,#0x37
                chk_reg( 4, 32'h0000_0248, "s74b");  // movw r4,#0x248
                chk_reg( 5, 32'h89AB_CDEF, "s74b");
                chk_reg( 6, 32'h0000_0000, "s74b");  // strexb hit
                chk_reg( 7, 32'h0000_0001, "s74b");  // strexb Open
                chk_reg( 8, 32'h0000_0000, "s74b");  // strexh hit
                chk_reg( 9, 32'h0000_0248, "s74b");  // ldrexh word B
                chk_reg(10, 32'h0000_0001, "s74b");  // strexb cross-word mismatch
                chk_reg(11, 32'h0000_0037, "s74b");  // ldrexb word A
                chk_reg(12, 32'h0000_0000, "s74b");  // strexb same-word hit
                chk_word(1028, 32'h89AB_3737, "s74b");  // word A: 37 37 AB 89
                chk_word(1029, 32'h89AB_0248, "s74b");  // word B: 48 02 AB 89
            end

            // s74c..s74t: step-16 UNDEF guards, hand-encoded (gas rejects
            //      every corner).  t/d in {13,15}, n==15, d==n, d==t, and
            //      the reserved hw2 nibble / size fields of the B/H forms.
            run_hw_image("s74c ldrex t13",   16'hE850, 16'hDF00, 16'h0000, 16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s74d ldrex t15",   16'hE850, 16'hFF00, 16'h0000, 16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s74e ldrex n15",   16'hE85F, 16'h1F00, 16'h0000, 16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s74f ldrex nib",   16'hE850, 16'h1E00, 16'h0000, 16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s74g strex d13",   16'hE840, 16'h1D00, 16'h0000, 16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s74h strex d15",   16'hE840, 16'h1F00, 16'h0000, 16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s74i strex t13",   16'hE840, 16'hD200, 16'h0000, 16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s74j strex t15",   16'hE840, 16'hF100, 16'h0000, 16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s74k strex n15",   16'hE84F, 16'h2100, 16'h0000, 16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s74l strex d==n",  16'hE840, 16'h1000, 16'h0000, 16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s74m strex d==t",  16'hE840, 16'h2200, 16'h0000, 16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s74n ldrexb t15",  16'hE8D0, 16'hFF4F, 16'h0000, 16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s74o ldrexb nib",  16'hE8D1, 16'h1F40, 16'h0000, 16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s74p ldrexh size", 16'hE8D1, 16'h4F0F, 16'h0000, 16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s74q strexb d13",  16'hE8C0, 16'h1F4D, 16'h0000, 16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s74r strexb size", 16'hE8C0, 16'h1F06, 16'h0000, 16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s74s strexb n15",  16'hE8CF, 16'h1F46, 16'h0000, 16'h0000, 16'h0000, 2, HALT_UNDEF);
            run_hw_image("s74t strexh d==t", 16'hE8C1, 16'h3F43, 16'h0000, 16'h0000, 16'h0000, 2, HALT_UNDEF);

            // s75: step-16 IT-slot gating across the load/store/block/UDF
            //      classes.  A slot whose IT condition is false has no
            //      effect at all (no transfer, no writeback, no halt, no
            //      monitor tag) and ITSTATE still advances; a true slot runs
            //      normally.  Phases: itt-eq runs both; ite-ne skips the
            //      LDREX (so a following STREX fails, proving no tag);
            //      itte-eq runs two and skips the E slot; itt-eq with Z=0
            //      skips a PUSH (SP untouched) and a MOV; ite-ne with Z=0
            //      runs a POP and skips a MOV; it-eq with Z=0 skips a UDF
            //      (no UNDEF halt).
            clear_sram;
            clear_rom_head;
            u_sram.mem[32'h600] = 32'h0000_55AA;  // pop source at 0x20001800
            u_rom.mem[0] = 32'h2000_1800;   // initial MSP = pop source
            u_rom.mem[1] = 32'h0000_0009;   // reset vector -> 0x08 | 1
            poke_hw(32'h08, 16'hF241); poke_hw(32'h0A, 16'h0000); // movw r0,#0x1000
            poke_hw(32'h0C, 16'hF2C2); poke_hw(32'h0E, 16'h0000); // movt r0,#0x2000
            poke_hw(32'h10, 16'hF240); poke_hw(32'h12, 16'h0177); // movw r1,#0x77
            poke_hw(32'h14, 16'h6001);             // str r1,[r0]
            poke_hw(32'h16, 16'h2505);             // movs r5,#5
            poke_hw(32'h18, 16'h2D05);             // cmp r5,#5 (Z=1)
            poke_hw(32'h1A, 16'hBF04);             // itt eq
            poke_hw(32'h1C, 16'h6802);             // ldreq r2,[r0]
            poke_hw(32'h1E, 16'h6002);             // streq r2,[r0]
            poke_hw(32'h20, 16'hBF14);             // ite ne
            poke_hw(32'h22, 16'hE850); poke_hw(32'h24, 16'h3F00); // ldrexne r3,[r0] skipped
            poke_hw(32'h26, 16'hBF00);             // nopeq
            poke_hw(32'h28, 16'hE840); poke_hw(32'h2A, 16'h1400); // strex r4,r1,[r0] Open
            poke_hw(32'h2C, 16'hE850); poke_hw(32'h2E, 16'h5F00); // ldrex r5,[r0]
            poke_hw(32'h30, 16'hE840); poke_hw(32'h32, 16'h5600); // strex r6,r5,[r0] hit
            poke_hw(32'h34, 16'hF240); poke_hw(32'h36, 16'h0A99); // movw r10,#0x99
            poke_hw(32'h38, 16'hBF06);             // itte eq
            poke_hw(32'h3A, 16'hF04F); poke_hw(32'h3C, 16'h0811); // moveq.w r8,#0x11
            poke_hw(32'h3E, 16'hF04F); poke_hw(32'h40, 16'h0922); // moveq.w r9,#0x22
            poke_hw(32'h42, 16'hF04F); poke_hw(32'h44, 16'h0A33); // movne.w r10,#0x33 skipped
            poke_hw(32'h46, 16'hF05F); poke_hw(32'h48, 16'h0B01); // movs.w r11,#1
            poke_hw(32'h4A, 16'hF1BB); poke_hw(32'h4C, 16'h0F02); // cmp.w r11,#2 (Z=0)
            poke_hw(32'h4E, 16'hF240); poke_hw(32'h50, 16'h0C77); // movw r12,#0x77
            poke_hw(32'h52, 16'hBF04);             // itt eq (Z=0: both skipped)
            poke_hw(32'h54, 16'hB404);             // pusheq {r2} skipped
            poke_hw(32'h56, 16'hF04F); poke_hw(32'h58, 16'h0C00); // moveq.w r12,#0 skipped
            poke_hw(32'h5A, 16'hBF14);             // ite ne (Z=0)
            poke_hw(32'h5C, 16'hBC08);             // popne {r3} runs
            poke_hw(32'h5E, 16'h24FF);             // moveq r4,#0xFF skipped
            poke_hw(32'h60, 16'hBF08);             // it eq (Z=0)
            poke_hw(32'h62, 16'hDE00);             // udfeq #0 skipped
            poke_hw(32'h64, 16'h21EE);             // movs r1,#0xEE
            poke_hw(32'h66, 16'hDF00);             // svc 0
            do_reset;
            run_to_halt(500, ok);
            check(ok, "s75: no halt within cycle cap");
            if (ok) begin
                check(halt_cause === HALT_SVC, "s75: halt cause != SVC");
                chk_reg( 0, 32'h2000_1000, "s75");
                chk_reg( 1, 32'h0000_00EE, "s75");  // stream continued past UDF
                chk_reg( 2, 32'h0000_0077, "s75");  // itt-eq ldreq ran
                chk_reg( 3, 32'h0000_55AA, "s75");  // ite-ne popne ran
                chk_reg( 4, 32'h0000_0001, "s75");  // strex Open; moveq skipped
                chk_reg( 5, 32'h0000_0077, "s75");  // ldrex word0
                chk_reg( 6, 32'h0000_0000, "s75");  // strex hit
                chk_reg( 8, 32'h0000_0011, "s75");  // itte-eq slot1 ran
                chk_reg( 9, 32'h0000_0022, "s75");  // itte-eq slot2 ran
                chk_reg(10, 32'h0000_0099, "s75");  // itte-eq E slot skipped
                chk_reg(11, 32'h0000_0001, "s75");  // movs r11,#1
                chk_reg(12, 32'h0000_0077, "s75");  // itt-eq moveq skipped
                chk_reg(13, 32'h2000_1804, "s75");  // popne advanced SP
                chk_word(1024, 32'h0000_0077, "s75");  // mem[0]: streq/strex hit
            end

            // s75b: step-16 IT-slot gating of a HALT-class instruction — a
            //      true-slot SVC fires (hand encoding: gas rejects SVC
            //      inside an IT block).  The movs r1,#7 after the block must
            //      NOT run, proving the SVC halted at its own address rather
            //      than being skipped.
            clear_rom_head;
            u_rom.mem[0] = 32'h2000_1000;   // initial MSP
            u_rom.mem[1] = 32'h0000_0009;   // reset vector -> 0x08 | 1
            poke_hw(32'h08, 16'h2000);             // movs r0,#0 (Z=1)
            poke_hw(32'h0A, 16'hBF08);             // it eq
            poke_hw(32'h0C, 16'hDF00);             // svc 0 (true slot -> halt)
            poke_hw(32'h0E, 16'h2107);             // movs r1,#7 (must not run)
            poke_hw(32'h10, 16'hDF00);             // svc 0
            do_reset;
            run_to_halt(300, ok);
            check(ok, "s75b: no halt within cycle cap");
            if (ok) begin
                check(halt_cause === HALT_SVC, "s75b: halt cause != SVC");
                chk_reg( 1, 32'h0000_0000, "s75b");  // movs r1,#7 never ran
            end

            // s76: step-17 — the 32-bit UDF row (op = 1111111 in the
            //      op1=0x0 control space, "Permanently Undefined", the .W
            //      sibling of the 16-bit DE0x row).  imm4 = hw1[3:0] and
            //      imm12 = hw2[11:0] are assembly-only and ignored by
            //      hardware, and the row is selected by op alone, so any
            //      imm decodes.  A passed condition halts with HALT_UDF;
            //      inside an IT block the uniform step-16 gating applies —
            //      a true slot fires, a false slot is skipped with no halt
            //      (s76d reaching the trailing SVC also proves ITSTATE
            //      advanced, else the SVC would be skipped too).  Flags
            //      reset to Z=0, so `it ne` is a true slot and `it eq` a
            //      false one with no preceding cmp.
            run_hw_image("s76a udf.w imm0",      16'hF7F0, 16'hA000,
                         16'h0000, 16'h0000, 16'h0000, 2, HALT_UDF);
            run_hw_image("s76b udf.w imm FFFF",  16'hF7FF, 16'hAFFF,
                         16'h0000, 16'h0000, 16'h0000, 2, HALT_UDF);
            run_hw_image("s76c udf.w true slot", 16'hBF18, 16'hF7F0,
                         16'hA000, 16'h0000, 16'h0000, 3, HALT_UDF);
            run_hw_image("s76d udf.w false slot",16'hBF08, 16'hF7F0,
                         16'hA000, 16'hDF00, 16'h0000, 4, HALT_SVC);

            // s77: phase 6a — SCS CPUID access through the bus.  s77a
            //      reads CPUID (0xE000ED00) into r1, scribbles 0xDEADBEEF
            //      into it (RO: the store is accepted with no bus error
            //      and ignored), reloads into r4 and SVC-halts — so the
            //      halt cause alone proves the store path was clean.
            //      s77b loads from an unimplemented SCS offset (ICSR,
            //      phase 7) and must halt BUSERR.  Encodings from
            //      gas (cortex-m3); vectors via mem[0]/mem[1] as s75b.
            clear_rom_head;
            u_rom.mem[0] = 32'h2000_1000;   // initial MSP
            u_rom.mem[1] = 32'h0000_0009;   // reset vector -> 0x08 | 1
            poke_hw(32'h08, 16'hF64E); poke_hw(32'h0A, 16'h5000); // movw r0,#0xED00
            poke_hw(32'h0C, 16'hF2CE); poke_hw(32'h0E, 16'h0000); // movt r0,#0xE000
            poke_hw(32'h10, 16'h6801);             // ldr r1,[r0] -> CPUID
            poke_hw(32'h12, 16'hF64B); poke_hw(32'h14, 16'h63EF); // movw r3,#0xBEEF
            poke_hw(32'h16, 16'hF6CD); poke_hw(32'h18, 16'h63AD); // movt r3,#0xDEAD
            poke_hw(32'h1A, 16'h6003);             // str r3,[r0] (RO: ignored)
            poke_hw(32'h1C, 16'h6804);             // ldr r4,[r0] -> unchanged
            poke_hw(32'h1E, 16'hDF00);             // svc 0
            do_reset;
            run_to_halt(300, ok);
            check(ok, "s77a: no halt within cycle cap");
            if (ok) begin
                check(halt_cause === HALT_SVC, "s77a: halt cause != SVC");
                chk_reg( 1, 32'h410F_1232, "s77a");  // CPUID
                chk_reg( 3, 32'hDEAD_BEEF, "s77a");  // register write ran
                chk_reg( 4, 32'h410F_1232, "s77a");  // RO write ignored
            end

            clear_rom_head;
            u_rom.mem[0] = 32'h2000_1000;   // initial MSP
            u_rom.mem[1] = 32'h0000_0009;   // reset vector -> 0x08 | 1
            poke_hw(32'h08, 16'hF24E); poke_hw(32'h0A, 16'h0500); // movw r5,#0xE000
            poke_hw(32'h0C, 16'hF2CE); poke_hw(32'h0E, 16'h0500); // movt r5,#0xE000
            poke_hw(32'h10, 16'h682E);             // ldr r6,[r5] -> error
            poke_hw(32'h12, 16'hDF00);             // svc 0 (unreachable)
            do_reset;
            run_to_halt(300, ok);
            check(ok, "s77b: no halt within cycle cap");
            if (ok)
                check(halt_cause === HALT_BUSERR, "s77b: halt cause != BUSERR");

            // s78: phase 6b — SysTick registers through the bus.  s78a
            //      reads the reset state (CSR=0x4 with CLKSOURCE forced,
            //      RVR/CVR=0, CALIB=0x80000000) and the CSR control bits
            //      (writable bits read back, reserved RAZ, CLKSOURCE
            //      cannot clear).  s78b enables the counter with RVR=0x3F
            //      and proves it decrements: two CVR reads separated by
            //      two edges must satisfy v2 < v1, decided in-program and
            //      reported through r8.  s78c/s78d run the counter with
            //      TICKINT=1/=0 and check the one-cycle tick pulse the
            //      slave emits for the phase-7 NVIC (delta of the tb-side
            //      pulse counter across the run).  Encodings gas-verified
            //      (cortex-m3); vectors via mem[0]/mem[1].
            clear_rom_head;
            u_rom.mem[0] = 32'h2000_1000;   // initial MSP
            u_rom.mem[1] = 32'h0000_0009;   // reset vector -> 0x08 | 1
            poke_hw(32'h08, 16'hF24E); poke_hw(32'h0A, 16'h0010); // movw r0,#0xE010
            poke_hw(32'h0C, 16'hF2CE); poke_hw(32'h0E, 16'h0000); // movt r0,#0xE000
            poke_hw(32'h10, 16'h6801);             // ldr r1,[r0]  CSR
            poke_hw(32'h12, 16'h6842);             // ldr r2,[r0,#4] RVR
            poke_hw(32'h14, 16'h6883);             // ldr r3,[r0,#8] CVR
            poke_hw(32'h16, 16'h68C4);             // ldr r4,[r0,#12] CALIB
            poke_hw(32'h18, 16'h2507);             // movs r5,#7
            poke_hw(32'h1A, 16'h6005);             // str r5,[r0]  CSR=7
            poke_hw(32'h1C, 16'h6806);             // ldr r6,[r0] -> 7
            poke_hw(32'h1E, 16'hF64F); poke_hw(32'h20, 16'h75FF); // movw r5,#0xFFFF
            poke_hw(32'h22, 16'hF6CF); poke_hw(32'h24, 16'h75FF); // movt r5,#0xFFFF
            poke_hw(32'h26, 16'h6005);             // str r5,[r0]  CSR=all-ones
            poke_hw(32'h28, 16'h6807);             // ldr r7,[r0] -> 7
            poke_hw(32'h2A, 16'hDF00);             // svc 0
            do_reset;
            run_to_halt(300, ok);
            check(ok, "s78a: no halt within cycle cap");
            if (ok) begin
                check(halt_cause === HALT_SVC, "s78a: halt cause != SVC");
                chk_reg( 1, 32'h0000_0004, "s78a");  // CSR reset (clksource forced)
                chk_reg( 2, 32'h0000_0000, "s78a");  // RVR reset
                chk_reg( 3, 32'h0000_0000, "s78a");  // CVR reset
                chk_reg( 4, 32'h8000_0000, "s78a");  // CALIB (noref=1)
                chk_reg( 6, 32'h0000_0007, "s78a");  // CSR write 7 reads back
                chk_reg( 7, 32'h0000_0007, "s78a");  // CSR write all-ones -> 7
            end

            clear_rom_head;
            u_rom.mem[0] = 32'h2000_1000;   // initial MSP
            u_rom.mem[1] = 32'h0000_0009;   // reset vector -> 0x08 | 1
            poke_hw(32'h08, 16'hF24E); poke_hw(32'h0A, 16'h0010); // movw r0,#0xE010
            poke_hw(32'h0C, 16'hF2CE); poke_hw(32'h0E, 16'h0000); // movt r0,#0xE000
            poke_hw(32'h10, 16'h213F);             // movs r1,#0x3F (RVR)
            poke_hw(32'h12, 16'h6041);             // str r1,[r0,#4]
            poke_hw(32'h14, 16'h22AB);             // movs r2,#0xAB (CVR clear)
            poke_hw(32'h16, 16'h6082);             // str r2,[r0,#8]
            poke_hw(32'h18, 16'h2305);             // movs r3,#5 (ENABLE)
            poke_hw(32'h1A, 16'h6003);             // str r3,[r0]
            poke_hw(32'h1C, 16'hF05F); poke_hw(32'h1E, 16'h0800); // movs.w r8,#0
            poke_hw(32'h20, 16'h6884);             // ldr r4,[r0,#8] v1
            poke_hw(32'h22, 16'h6885);             // ldr r5,[r0,#8] v2
            poke_hw(32'h24, 16'h42A5);             // cmp r5,r4
            poke_hw(32'h26, 16'hD201);             // bcs bad (v2 >= v1)
            poke_hw(32'h28, 16'hF05F); poke_hw(32'h2A, 16'h0801); // movs.w r8,#1
            poke_hw(32'h2C, 16'hDF00);             // svc 0 (bad)
            do_reset;
            run_to_halt(300, ok);
            check(ok, "s78b: no halt within cycle cap");
            if (ok) begin
                check(halt_cause === HALT_SVC, "s78b: halt cause != SVC");
                chk_reg( 8, 32'h0000_0001, "s78b");  // counter decremented
            end

            // s78c/s78d: tick pulses with TICKINT=1 / =0.  RVR=3 makes
            // the counter wrap every 5 edges once enabled; 24 nops span
            // far more than one wrap period.
            clear_rom_head;
            u_rom.mem[0] = 32'h2000_1000;   // initial MSP
            u_rom.mem[1] = 32'h0000_0009;   // reset vector -> 0x08 | 1
            poke_hw(32'h08, 16'hF24E); poke_hw(32'h0A, 16'h0010); // movw r0,#0xE010
            poke_hw(32'h0C, 16'hF2CE); poke_hw(32'h0E, 16'h0000); // movt r0,#0xE000
            poke_hw(32'h10, 16'h2103);             // movs r1,#3 (RVR)
            poke_hw(32'h12, 16'h6041);             // str r1,[r0,#4]
            poke_hw(32'h14, 16'h2201);             // movs r2,#1 (CVR clear)
            poke_hw(32'h16, 16'h6082);             // str r2,[r0,#8]
            poke_hw(32'h18, 16'h2307);             // movs r3,#7 (ENABLE|TICKINT)
            poke_hw(32'h1A, 16'h6003);             // str r3,[r0]
            poke_hw(32'h1C, 16'hBF00); poke_hw(32'h1E, 16'hBF00); // nops
            poke_hw(32'h20, 16'hBF00); poke_hw(32'h22, 16'hBF00);
            poke_hw(32'h24, 16'hBF00); poke_hw(32'h26, 16'hBF00);
            poke_hw(32'h28, 16'hBF00); poke_hw(32'h2A, 16'hBF00);
            poke_hw(32'h2C, 16'hBF00); poke_hw(32'h2E, 16'hBF00);
            poke_hw(32'h30, 16'hBF00); poke_hw(32'h32, 16'hBF00);
            poke_hw(32'h34, 16'hBF00); poke_hw(32'h36, 16'hBF00);
            poke_hw(32'h38, 16'hBF00); poke_hw(32'h3A, 16'hBF00);
            poke_hw(32'h3C, 16'hBF00); poke_hw(32'h3E, 16'hBF00);
            poke_hw(32'h40, 16'hBF00); poke_hw(32'h42, 16'hBF00);
            poke_hw(32'h44, 16'hBF00); poke_hw(32'h46, 16'hBF00);
            poke_hw(32'h48, 16'hDF00);             // svc 0
            do_reset;
            tick0 = tick_count;
            run_to_halt(300, ok);
            check(ok, "s78c: no halt within cycle cap");
            if (ok) begin
                check(halt_cause === HALT_SVC, "s78c: halt cause != SVC");
                check((tick_count - tick0) >= 32'd1, "s78c: no tick pulses with TICKINT=1");
            end

            clear_rom_head;
            u_rom.mem[0] = 32'h2000_1000;   // initial MSP
            u_rom.mem[1] = 32'h0000_0009;   // reset vector -> 0x08 | 1
            poke_hw(32'h08, 16'hF24E); poke_hw(32'h0A, 16'h0010); // movw r0,#0xE010
            poke_hw(32'h0C, 16'hF2CE); poke_hw(32'h0E, 16'h0000); // movt r0,#0xE000
            poke_hw(32'h10, 16'h2103);             // movs r1,#3 (RVR)
            poke_hw(32'h12, 16'h6041);             // str r1,[r0,#4]
            poke_hw(32'h14, 16'h2201);             // movs r2,#1 (CVR clear)
            poke_hw(32'h16, 16'h6082);             // str r2,[r0,#8]
            poke_hw(32'h18, 16'h2305);             // movs r3,#5 (ENABLE only)
            poke_hw(32'h1A, 16'h6003);             // str r3,[r0]
            poke_hw(32'h1C, 16'hBF00); poke_hw(32'h1E, 16'hBF00); // nops
            poke_hw(32'h20, 16'hBF00); poke_hw(32'h22, 16'hBF00);
            poke_hw(32'h24, 16'hBF00); poke_hw(32'h26, 16'hBF00);
            poke_hw(32'h28, 16'hBF00); poke_hw(32'h2A, 16'hBF00);
            poke_hw(32'h2C, 16'hBF00); poke_hw(32'h2E, 16'hBF00);
            poke_hw(32'h30, 16'hBF00); poke_hw(32'h32, 16'hBF00);
            poke_hw(32'h34, 16'hBF00); poke_hw(32'h36, 16'hBF00);
            poke_hw(32'h38, 16'hBF00); poke_hw(32'h3A, 16'hBF00);
            poke_hw(32'h3C, 16'hBF00); poke_hw(32'h3E, 16'hBF00);
            poke_hw(32'h40, 16'hBF00); poke_hw(32'h42, 16'hBF00);
            poke_hw(32'h44, 16'hBF00); poke_hw(32'h46, 16'hBF00);
            poke_hw(32'h48, 16'hDF00);             // svc 0
            do_reset;
            tick0 = tick_count;
            run_to_halt(300, ok);
            check(ok, "s78d: no halt within cycle cap");
            if (ok) begin
                check(halt_cause === HALT_SVC, "s78d: halt cause != SVC");
                check((tick_count - tick0) === 32'd0, "s78d: tick pulsed with TICKINT=0");
            end

            // s79: phase 6c — NVIC register file + ICTR/ACTLR/STIR
            //      through the bus.  s79a reads the reset/RO state
            //      (ICTR=0, ACTLR RAZ/WI, ISER0/ISPR0/IABR0/IPR0 = 0,
            //      STIR reads zero).  s79b round-trips the write-1-to-
            //      set/clear policy (ISER set+clear, STIR pend, ICPR
            //      clear-all) and the IPR priority-bit masking, deciding
            //      nothing in-program — each result lands in its own
            //      register for chk_reg.  Encodings gas-verified
            //      (cortex-m3; ldr.w/str.w forms are core-supported).
            clear_rom_head;
            u_rom.mem[0] = 32'h2000_1000;   // initial MSP
            u_rom.mem[1] = 32'h0000_0009;   // reset vector -> 0x08 | 1
            poke_hw(32'h08, 16'hF24E); poke_hw(32'h0A, 16'h0000); // movw r0,#0xE000
            poke_hw(32'h0C, 16'hF2CE); poke_hw(32'h0E, 16'h0000); // movt r0,#0xE000
            poke_hw(32'h10, 16'h6841);             // ldr r1,[r0,#4]  ICTR
            poke_hw(32'h12, 16'h6882);             // ldr r2,[r0,#8]  ACTLR
            poke_hw(32'h14, 16'hF64F); poke_hw(32'h16, 16'h75FF); // movw r5,#0xFFFF
            poke_hw(32'h18, 16'hF6CF); poke_hw(32'h1A, 16'h75FF); // movt r5,#0xFFFF
            poke_hw(32'h1C, 16'h6085);             // str r5,[r0,#8] (RAZ/WI)
            poke_hw(32'h1E, 16'h6882);             // ldr r2,[r0,#8] -> 0
            poke_hw(32'h20, 16'hF24E); poke_hw(32'h22, 16'h1800); // movw r8,#0xE100
            poke_hw(32'h24, 16'hF2CE); poke_hw(32'h26, 16'h0800); // movt r8,#0xE000
            poke_hw(32'h28, 16'hF8D8); poke_hw(32'h2A, 16'h3000); // ldr.w r3,[r8] ISER0
            poke_hw(32'h2C, 16'hF24E); poke_hw(32'h2E, 16'h2900); // movw r9,#0xE200
            poke_hw(32'h30, 16'hF2CE); poke_hw(32'h32, 16'h0900); // movt r9,#0xE000
            poke_hw(32'h34, 16'hF8D9); poke_hw(32'h36, 16'h4000); // ldr.w r4,[r9] ISPR0
            poke_hw(32'h38, 16'hF24E); poke_hw(32'h3A, 16'h3A00); // movw r10,#0xE300
            poke_hw(32'h3C, 16'hF2CE); poke_hw(32'h3E, 16'h0A00); // movt r10,#0xE000
            poke_hw(32'h40, 16'hF8DA); poke_hw(32'h42, 16'h5000); // ldr.w r5,[r10] IABR0
            poke_hw(32'h44, 16'hF24E); poke_hw(32'h46, 16'h4B00); // movw r11,#0xE400
            poke_hw(32'h48, 16'hF2CE); poke_hw(32'h4A, 16'h0B00); // movt r11,#0xE000
            poke_hw(32'h4C, 16'hF8DB); poke_hw(32'h4E, 16'h6000); // ldr.w r6,[r11] IPR0
            poke_hw(32'h50, 16'hF64E); poke_hw(32'h52, 16'h7C00); // movw r12,#0xEF00
            poke_hw(32'h54, 16'hF2CE); poke_hw(32'h56, 16'h0C00); // movt r12,#0xE000
            poke_hw(32'h58, 16'hF8DC); poke_hw(32'h5A, 16'h7000); // ldr.w r7,[r12] STIR
            poke_hw(32'h5C, 16'hDF00);             // svc 0
            do_reset;
            run_to_halt(300, ok);
            check(ok, "s79a: no halt within cycle cap");
            if (ok) begin
                check(halt_cause === HALT_SVC, "s79a: halt cause != SVC");
                chk_reg( 1, 32'h0000_0000, "s79a");  // ICTR: INTLINESNUM=0
                chk_reg( 2, 32'h0000_0000, "s79a");  // ACTLR RAZ after write
                chk_reg( 3, 32'h0000_0000, "s79a");  // ISER0 reset
                chk_reg( 4, 32'h0000_0000, "s79a");  // ISPR0 reset
                chk_reg( 5, 32'h0000_0000, "s79a");  // IABR0 reset
                chk_reg( 6, 32'h0000_0000, "s79a");  // IPR0 reset
                chk_reg( 7, 32'h0000_0000, "s79a");  // STIR reads zero
            end

            clear_rom_head;
            u_rom.mem[0] = 32'h2000_1000;   // initial MSP
            u_rom.mem[1] = 32'h0000_0009;   // reset vector -> 0x08 | 1
            poke_hw(32'h08, 16'hF24E); poke_hw(32'h0A, 16'h1800); // movw r8,#0xE100
            poke_hw(32'h0C, 16'hF2CE); poke_hw(32'h0E, 16'h0800); // movt r8,#0xE000
            poke_hw(32'h10, 16'hF24E); poke_hw(32'h12, 16'h1980); // movw r9,#0xE180
            poke_hw(32'h14, 16'hF2CE); poke_hw(32'h16, 16'h0900); // movt r9,#0xE000
            poke_hw(32'h18, 16'hF24E); poke_hw(32'h1A, 16'h2A00); // movw r10,#0xE200
            poke_hw(32'h1C, 16'hF2CE); poke_hw(32'h1E, 16'h0A00); // movt r10,#0xE000
            poke_hw(32'h20, 16'hF24E); poke_hw(32'h22, 16'h2B80); // movw r11,#0xE280
            poke_hw(32'h24, 16'hF2CE); poke_hw(32'h26, 16'h0B00); // movt r11,#0xE000
            poke_hw(32'h28, 16'hF24E); poke_hw(32'h2A, 16'h4C00); // movw r12,#0xE400
            poke_hw(32'h2C, 16'hF2CE); poke_hw(32'h2E, 16'h0C00); // movt r12,#0xE000
            poke_hw(32'h30, 16'hF64E); poke_hw(32'h32, 16'h7000); // movw r0,#0xEF00
            poke_hw(32'h34, 16'hF2CE); poke_hw(32'h36, 16'h0000); // movt r0,#0xE000
            poke_hw(32'h38, 16'h2105);             // movs r1,#5
            poke_hw(32'h3A, 16'hF8C8); poke_hw(32'h3C, 16'h1000); // str.w r1,[r8] ISER
            poke_hw(32'h3E, 16'hF8D8); poke_hw(32'h40, 16'h2000); // ldr.w r2,[r8] -> 5
            poke_hw(32'h42, 16'h2101);             // movs r1,#1
            poke_hw(32'h44, 16'hF8C9); poke_hw(32'h46, 16'h1000); // str.w r1,[r9] ICER
            poke_hw(32'h48, 16'hF8D8); poke_hw(32'h4A, 16'h3000); // ldr.w r3,[r8] -> 4
            poke_hw(32'h4C, 16'h2103);             // movs r1,#3
            poke_hw(32'h4E, 16'h6001);             // str r1,[r0]  STIR intid 3
            poke_hw(32'h50, 16'hF8DA); poke_hw(32'h52, 16'h4000); // ldr.w r4,[r10] -> 8
            poke_hw(32'h54, 16'hF64F); poke_hw(32'h56, 16'h71FF); // movw r1,#0xFFFF
            poke_hw(32'h58, 16'hF6CF); poke_hw(32'h5A, 16'h71FF); // movt r1,#0xFFFF
            poke_hw(32'h5C, 16'hF8CB); poke_hw(32'h5E, 16'h1000); // str.w r1,[r11] ICPR
            poke_hw(32'h60, 16'hF8DA); poke_hw(32'h62, 16'h5000); // ldr.w r5,[r10] -> 0
            poke_hw(32'h64, 16'h2178);             // movs r1,#0x78
            poke_hw(32'h66, 16'hF8CC); poke_hw(32'h68, 16'h1000); // str.w r1,[r12] IPR0
            poke_hw(32'h6A, 16'hF8DC); poke_hw(32'h6C, 16'h6000); // ldr.w r6,[r12] -> 0x60
            poke_hw(32'h6E, 16'hDF00);             // svc 0
            do_reset;
            run_to_halt(300, ok);
            check(ok, "s79b: no halt within cycle cap");
            if (ok) begin
                check(halt_cause === HALT_SVC, "s79b: halt cause != SVC");
                chk_reg( 2, 32'h0000_0005, "s79b");  // ISER0 set
                chk_reg( 3, 32'h0000_0004, "s79b");  // ISER0 after clear
                chk_reg( 4, 32'h0000_0008, "s79b");  // STIR pended irq 3
                chk_reg( 5, 32'h0000_0000, "s79b");  // ICPR clear-all
                chk_reg( 6, 32'h0000_0060, "s79b");  // IPR0 bits[7:5] only
            end

            // s80: phase 7a — SCB control registers through the bus.
            //      s80a reads the reset/RO state (ICSR=0, VTOR=0,
            //      AIRCR=0xFA050000 VECTKEYSTAT+little-endian+PRIGROUP0,
            //      SCR=0, CCR=0x200 STKALIGN, SHPR1=0, SHCSR=0,
            //      CPACR=0).  s80b exercises the ICSR pend set/clear/
            //      both policy (clear wins), the VTOR TBLOFF write and
            //      the AIRCR VECTKEY gating + PRIGROUP.  s80c exercises
            //      the SCR/CCR/SHPR/SHCSR field masking and CPACR
            //      RAZ/WI.  (SYSRESETREQ is not exercised here: it
            //      would reset the core mid-run — tb_bus section 11
            //      covers it.)  Encodings gas-verified (cortex-m3);
            //      vectors via mem[0]/mem[1].
            clear_rom_head;
            u_rom.mem[0] = 32'h2000_1000;   // initial MSP
            u_rom.mem[1] = 32'h0000_0009;   // reset vector -> 0x08 | 1
            poke_hw(32'h08, 16'hF24E); poke_hw(32'h0A, 16'h0900); // movw r9,#0xE000
            poke_hw(32'h0C, 16'hF2CE); poke_hw(32'h0E, 16'h0900); // movt r9,#0xE000
            poke_hw(32'h10, 16'hF8D9); poke_hw(32'h12, 16'h1D04); // ldr.w r1,[r9,#0xD04] ICSR
            poke_hw(32'h14, 16'hF8D9); poke_hw(32'h16, 16'h2D08); // ldr.w r2,[r9,#0xD08] VTOR
            poke_hw(32'h18, 16'hF8D9); poke_hw(32'h1A, 16'h3D0C); // ldr.w r3,[r9,#0xD0C] AIRCR
            poke_hw(32'h1C, 16'hF8D9); poke_hw(32'h1E, 16'h4D10); // ldr.w r4,[r9,#0xD10] SCR
            poke_hw(32'h20, 16'hF8D9); poke_hw(32'h22, 16'h5D14); // ldr.w r5,[r9,#0xD14] CCR
            poke_hw(32'h24, 16'hF8D9); poke_hw(32'h26, 16'h6D18); // ldr.w r6,[r9,#0xD18] SHPR1
            poke_hw(32'h28, 16'hF8D9); poke_hw(32'h2A, 16'h7D24); // ldr.w r7,[r9,#0xD24] SHCSR
            poke_hw(32'h2C, 16'hF8D9); poke_hw(32'h2E, 16'h8D88); // ldr.w r8,[r9,#0xD88] CPACR
            poke_hw(32'h30, 16'hDF00);             // svc 0
            do_reset;
            run_to_halt(300, ok);
            check(ok, "s80a: no halt within cycle cap");
            if (ok) begin
                check(halt_cause === HALT_SVC, "s80a: halt cause != SVC");
                chk_reg( 1, 32'h0000_0000, "s80a");  // ICSR reset
                chk_reg( 2, 32'h0000_0000, "s80a");  // VTOR reset
                chk_reg( 3, 32'hFA05_0000, "s80a");  // AIRCR: keystat+LE+grp0
                chk_reg( 4, 32'h0000_0000, "s80a");  // SCR reset
                chk_reg( 5, 32'h0000_0200, "s80a");  // CCR: STKALIGN=1
                chk_reg( 6, 32'h0000_0000, "s80a");  // SHPR1 reset
                chk_reg( 7, 32'h0000_0000, "s80a");  // SHCSR reset
                chk_reg( 8, 32'h0000_0000, "s80a");  // CPACR RAZ
            end

            clear_rom_head;
            u_rom.mem[0] = 32'h2000_1000;   // initial MSP
            u_rom.mem[1] = 32'h0000_0009;   // reset vector -> 0x08 | 1
            poke_hw(32'h08, 16'hF64E); poke_hw(32'h0A, 16'h5804); // movw r8,#0xED04
            poke_hw(32'h0C, 16'hF2CE); poke_hw(32'h0E, 16'h0800); // movt r8,#0xE000
            poke_hw(32'h10, 16'hF64E); poke_hw(32'h12, 16'h5908); // movw r9,#0xED08
            poke_hw(32'h14, 16'hF2CE); poke_hw(32'h16, 16'h0900); // movt r9,#0xE000
            poke_hw(32'h18, 16'hF64E); poke_hw(32'h1A, 16'h5A0C); // movw r10,#0xED0C
            poke_hw(32'h1C, 16'hF2CE); poke_hw(32'h1E, 16'h0A00); // movt r10,#0xE000
            poke_hw(32'h20, 16'hF240); poke_hw(32'h22, 16'h0100); // movw r1,#0
            poke_hw(32'h24, 16'hF2C1); poke_hw(32'h26, 16'h0100); // movt r1,#0x1000
            poke_hw(32'h28, 16'hF8C8); poke_hw(32'h2A, 16'h1000); // str.w r1,[r8] PENDSVSET
            poke_hw(32'h2C, 16'hF8D8); poke_hw(32'h2E, 16'h2000); // ldr.w r2,[r8] -> 0x10000000
            poke_hw(32'h30, 16'hF240); poke_hw(32'h32, 16'h0100); // movw r1,#0
            poke_hw(32'h34, 16'hF6C0); poke_hw(32'h36, 16'h0100); // movt r1,#0x0800
            poke_hw(32'h38, 16'hF8C8); poke_hw(32'h3A, 16'h1000); // str.w r1,[r8] PENDSVCLR
            poke_hw(32'h3C, 16'hF8D8); poke_hw(32'h3E, 16'h3000); // ldr.w r3,[r8] -> 0
            poke_hw(32'h40, 16'hF240); poke_hw(32'h42, 16'h0100); // movw r1,#0
            poke_hw(32'h44, 16'hF6C1); poke_hw(32'h46, 16'h0100); // movt r1,#0x1800
            poke_hw(32'h48, 16'hF8C8); poke_hw(32'h4A, 16'h1000); // str.w r1,[r8] set+clr
            poke_hw(32'h4C, 16'hF8D8); poke_hw(32'h4E, 16'h4000); // ldr.w r4,[r8] -> 0 (clear wins)
            poke_hw(32'h50, 16'hF64F); poke_hw(32'h52, 16'h7180); // movw r1,#0xFF80
            poke_hw(32'h54, 16'hF6C1); poke_hw(32'h56, 16'h71FF); // movt r1,#0x1FFF
            poke_hw(32'h58, 16'hF8C9); poke_hw(32'h5A, 16'h1000); // str.w r1,[r9] VTOR
            poke_hw(32'h5C, 16'hF8D9); poke_hw(32'h5E, 16'h5000); // ldr.w r5,[r9] -> 0x1FFFFF80
            poke_hw(32'h60, 16'hF240); poke_hw(32'h62, 16'h7100); // movw r1,#0x0700 (no key)
            poke_hw(32'h64, 16'hF8CA); poke_hw(32'h66, 16'h1000); // str.w r1,[r10] AIRCR
            poke_hw(32'h68, 16'hF8DA); poke_hw(32'h6A, 16'h6000); // ldr.w r6,[r10] -> 0xFA050000
            poke_hw(32'h6C, 16'hF240); poke_hw(32'h6E, 16'h7100); // movw r1,#0x0700
            poke_hw(32'h70, 16'hF2C0); poke_hw(32'h72, 16'h51FA); // movt r1,#0x05FA (key)
            poke_hw(32'h74, 16'hF8CA); poke_hw(32'h76, 16'h1000); // str.w r1,[r10] keyed
            poke_hw(32'h78, 16'hF8DA); poke_hw(32'h7A, 16'h7000); // ldr.w r7,[r10] -> 0xFA050700
            poke_hw(32'h7C, 16'hDF00);             // svc 0
            do_reset;
            run_to_halt(300, ok);
            check(ok, "s80b: no halt within cycle cap");
            if (ok) begin
                check(halt_cause === HALT_SVC, "s80b: halt cause != SVC");
                chk_reg( 2, 32'h1000_0000, "s80b");  // ICSR PENDSVSET
                chk_reg( 3, 32'h0000_0000, "s80b");  // cleared by PENDSVCLR
                chk_reg( 4, 32'h0000_0000, "s80b");  // set+clr: clear wins
                chk_reg( 5, 32'h1FFF_FF80, "s80b");  // VTOR TBLOFF
                chk_reg( 6, 32'hFA05_0000, "s80b");  // AIRCR unkeyed ignored
                chk_reg( 7, 32'hFA05_0700, "s80b");  // AIRCR keyed PRIGROUP=7
            end

            clear_rom_head;
            u_rom.mem[0] = 32'h2000_1000;   // initial MSP
            u_rom.mem[1] = 32'h0000_0009;   // reset vector -> 0x08 | 1
            poke_hw(32'h08, 16'hF64E); poke_hw(32'h0A, 16'h5810); // movw r8,#0xED10
            poke_hw(32'h0C, 16'hF2CE); poke_hw(32'h0E, 16'h0800); // movt r8,#0xE000
            poke_hw(32'h10, 16'hF64E); poke_hw(32'h12, 16'h5914); // movw r9,#0xED14
            poke_hw(32'h14, 16'hF2CE); poke_hw(32'h16, 16'h0900); // movt r9,#0xE000
            poke_hw(32'h18, 16'hF64E); poke_hw(32'h1A, 16'h5A18); // movw r10,#0xED18
            poke_hw(32'h1C, 16'hF2CE); poke_hw(32'h1E, 16'h0A00); // movt r10,#0xE000
            poke_hw(32'h20, 16'hF64E); poke_hw(32'h22, 16'h5B24); // movw r11,#0xED24
            poke_hw(32'h24, 16'hF2CE); poke_hw(32'h26, 16'h0B00); // movt r11,#0xE000
            poke_hw(32'h28, 16'hF64E); poke_hw(32'h2A, 16'h5C88); // movw r12,#0xED88
            poke_hw(32'h2C, 16'hF2CE); poke_hw(32'h2E, 16'h0C00); // movt r12,#0xE000
            poke_hw(32'h30, 16'hF64F); poke_hw(32'h32, 16'h71FF); // movw r1,#0xFFFF
            poke_hw(32'h34, 16'hF6CF); poke_hw(32'h36, 16'h71FF); // movt r1,#0xFFFF
            poke_hw(32'h38, 16'hF8C8); poke_hw(32'h3A, 16'h1000); // str.w r1,[r8] SCR
            poke_hw(32'h3C, 16'hF8D8); poke_hw(32'h3E, 16'h2000); // ldr.w r2,[r8] -> 0x16
            poke_hw(32'h40, 16'hF8C9); poke_hw(32'h42, 16'h1000); // str.w r1,[r9] CCR
            poke_hw(32'h44, 16'hF8D9); poke_hw(32'h46, 16'h3000); // ldr.w r3,[r9] -> 0x319
            poke_hw(32'h48, 16'hF8CA); poke_hw(32'h4A, 16'h1000); // str.w r1,[r10] SHPR1
            poke_hw(32'h4C, 16'hF8DA); poke_hw(32'h4E, 16'h4000); // ldr.w r4,[r10] -> 0xE0E0E0E0
            poke_hw(32'h50, 16'hF8CB); poke_hw(32'h52, 16'h1000); // str.w r1,[r11] SHCSR
            poke_hw(32'h54, 16'hF8DB); poke_hw(32'h56, 16'h5000); // ldr.w r5,[r11] -> 0x7FD8B
            poke_hw(32'h58, 16'hF8CC); poke_hw(32'h5A, 16'h1000); // str.w r1,[r12] CPACR
            poke_hw(32'h5C, 16'hF8DC); poke_hw(32'h5E, 16'h6000); // ldr.w r6,[r12] -> 0
            poke_hw(32'h60, 16'hDF00);             // svc 0
            do_reset;
            run_to_halt(300, ok);
            check(ok, "s80c: no halt within cycle cap");
            if (ok) begin
                check(halt_cause === HALT_SVC, "s80c: halt cause != SVC");
                chk_reg( 2, 32'h0000_0016, "s80c");  // SCR masked
                chk_reg( 3, 32'h0000_0319, "s80c");  // CCR masked
                chk_reg( 4, 32'hE0E0_E0E0, "s80c");  // SHPR1 bits[7:5]
                chk_reg( 5, 32'h0007_FD8B, "s80c");  // SHCSR masked
                chk_reg( 6, 32'h0000_0000, "s80c");  // CPACR RAZ/WI
            end
        end
    endtask

endmodule

`default_nettype wire
