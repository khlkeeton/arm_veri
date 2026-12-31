// =============================================================================
// tb_soc.v — SoC-level testbench for the Phase-3 software tests
//
// Runs a bare-metal program image on the full SoC: arm_core + arm_bus +
// arm_rom (256K code window) + arm_sram (64K) + arm_uart + arm_scs. The
// image is built by scripts/build_sw.sh from sw/tests/<name>.s into
// build/sw/<name>.hex and passed on the vvp command line:
//
//   vvp tb_soc.vvp +hexfile=build/sw/<name>.hex +testname=<name>
//
// The hex is readmemh'd hierarchically into the ROM model at time 0 (the
// ROM's own INIT_FILE parameter stays empty; tb_soc zeroes both memories
// first so no x ever reaches the core).
//
// Software test protocol (Phase 3 — the exception model arrives in phase 7):
//   * A test PASSES by printing the four bytes "PASS" to the UART data
//     register (0x40000000, one byte per store). The testbench finishes
//     the simulation the moment the fourth byte lands; the program may
//     then SVC-halt or spin.
//   * A test FAILS by printing "FAIL" (then spinning), by halting for any
//     other reason (SVC without a marker, UDF, PCFAULT, BUSERR, ...), or
//     by running past the cycle cap.
//
// Final line is "TEST PASSED" / "TEST FAILED (...)".
// =============================================================================
`timescale 1ns / 1ps
`default_nettype none

module tb_soc;

    // ---- clock / reset ----
    reg clk   = 1'b0;
    // tb_rst_n is driven by the main initial block; the SCS can also
    // request a local reset itself (AIRCR.SYSRESETREQ, phase 7a):
    // sysreset_req pulses for one cycle and gates rst_n low.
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
    wire        scs_tick;   // consumed by the NVIC in phase 7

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

    // Full-size memories matching scripts/test.ld (256K flash, 64K SRAM).
    arm_rom #(
        .BYTES     (262144),
        .INIT_FILE ("")
    ) u_rom (
        .clk (clk), .req (rom_req), .addr (rom_addr), .we (rom_we),
        .wdata (rom_wdata), .strb (rom_strb),
        .rdata (rom_rdata), .rvalid (rom_rvalid), .error (rom_error)
    );

    arm_sram #(
        .BYTES (65536),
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

    localparam integer ROM_WORDS  = 65536;   // 256K / 4
    localparam integer SRAM_WORDS = 16384;   // 64K / 4

    wire _unused = &{1'b0, dbg_state, rom_we, sram_we, uart_we,
                     rom_strb, sram_strb, m_strb};

    // ---- halt cause names (mirror arm_core localparams) ----
    localparam [2:0] HALT_NONE   = 3'b000,
                     HALT_SVC    = 3'b001,
                     HALT_BKPT   = 3'b010,
                     HALT_UDF    = 3'b011,
                     HALT_PCFAULT = 3'b100,
                     HALT_UNDEF  = 3'b101,
                     HALT_BUSERR = 3'b110;

    // ---- UART marker collection ----
    // Four bytes "PASS" (0x50 0x41 0x53 0x53) or "FAIL" (0x46 0x41 0x49
    // 0x4C); the stream register keeps the first byte in bits[31:24].
    reg  [31:0] rx_stream = 32'd0;
    integer     rx_count  = 0;
    reg         marker_hit = 1'b0;

    always @(posedge clk) begin
        if (!rst_n) begin
            rx_stream  <= 32'd0;
            rx_count   <= 0;
            marker_hit <= 1'b0;
        end else if (uart_tx_valid && !marker_hit) begin
            rx_stream <= {rx_stream[23:0], uart_tx_data};
            rx_count  <= rx_count + 1;
            if (rx_count == 3)      // this is the fourth byte
                marker_hit <= 1'b1;
        end
    end

    function [8*24-1:0] cause_name(input [2:0] c);
        begin
            case (c)
                HALT_NONE:   cause_name = "NONE";
                HALT_SVC:    cause_name = "SVC";
                HALT_BKPT:   cause_name = "BKPT";
                HALT_UDF:    cause_name = "UDF";
                HALT_PCFAULT: cause_name = "PCFAULT";
                HALT_UNDEF:  cause_name = "UNDEF";
                HALT_BUSERR: cause_name = "BUSERR";
                default:     cause_name = "???";
            endcase
        end
    endfunction

    // ---- main ----
    initial begin : main
        reg [8*256-1:0] hexfile;
        reg [8*64-1:0]  testname;
        integer i;
        integer cap;
        reg     done;

        if (!$value$plusargs("hexfile=%s", hexfile)) begin
            $display("tb_soc: FAIL: +hexfile=<path> plusarg required");
            $display("TEST FAILED (no hexfile)");
            $finish;
        end
        if ($value$plusargs("testname=%s", testname))
            $display("tb_soc: running %0s", testname);
        else
            $display("tb_soc: running (no +testname)");

        // Deterministic starting state, then load the program image.
        for (i = 0; i < ROM_WORDS; i = i + 1)
            u_rom.mem[i] = 32'd0;
        for (i = 0; i < SRAM_WORDS; i = i + 1)
            u_sram.mem[i] = 32'd0;
        $readmemh(hexfile, u_rom.mem);

        // Reset
        tb_rst_n = 1'b0;
        repeat (4) @(negedge clk);
        @(negedge clk);
        tb_rst_n = 1'b1;

        // Run until the marker lands, the core halts, or the cap is hit.
        cap  = 4_000_000;
        done = 1'b0;
        i    = 0;
        while (!done && i < cap) begin
            @(negedge clk);
            i = i + 1;
            if (marker_hit || halted)
                done = 1'b1;
        end

        if (marker_hit) begin
            if (rx_stream === 32'h5041_5353) begin        // "PASS"
                $display("tb_soc: %0s: PASS marker after %0d cycles",
                         testname, i);
                $display("TEST PASSED");
            end else begin
                $display("tb_soc: %0s: software reported failure (stream %08x)",
                         testname, rx_stream);
                $display("TEST FAILED (%0s marker)", testname);
            end
        end else if (halted) begin
            $display("tb_soc: %0s: core halted early: %0s at pc=%08x ir=%04x (no PASS marker)",
                     testname, cause_name(halt_cause), dbg_pc, dbg_ir);
            $display("TEST FAILED (early halt: %0s)", cause_name(halt_cause));
        end else begin
            $display("tb_soc: %0s: cycle cap (%0d) reached without PASS marker",
                     testname, cap);
            $display("TEST FAILED (timeout)");
        end
        $finish;
    end

    // Global watchdog (belt and braces; the cycle cap above normally hits
    // first).
    initial begin
        #200_000_000;
        $display("tb_soc: FAIL: global timeout");
        $display("TEST FAILED (global timeout)");
        $finish;
    end

endmodule

`default_nettype wire
