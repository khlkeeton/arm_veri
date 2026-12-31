// =============================================================================
// tb_bus.v — self-checking testbench for
//           arm_bus + arm_rom + arm_sram + arm_uart + arm_scs
//
// Acts as the bus master: drives requests on negedge, samples responses on
// the following negedge (slaves register on the posedge in between, so a
// response is always exactly one clock after the request).
//
// Checks:
//   1. ROM reads return the $readmemh image (tb/data/rom_init.hex).
//   2. ROM writes and out-of-range accesses return errors.
//   3. SRAM word write/read-back.
//   4. SRAM byte/halfword writes with strobes, read-back.
//   5. SRAM boundary and out-of-range behaviour.
//   6. UART character emission via tx_valid/tx_data and register reads.
//   7. Unmapped regions error (RAM/device/system outside the SCS window).
//   8. SCS window (phase 6a): CPUID read + RO write; every unimplemented
//      offset (and every system address outside the 4K window) errors.
//   9. SysTick (phase 6b): reset values, CSR/RVR/CVR/CALIB field and
//      clear-on-write behaviour, counter decrement/wrap, COUNTFLAG
//      set/read-clear, tick pulse and TICKINT gating, RVR=0 hold.
//  10. NVIC register file + ICTR/ACTLR/STIR (phase 6c): reset/RO state,
//      write-1-to-set/clear enable+pending policy with byte/halfword
//      lanes, STIR pends and ignores unimplemented lines, IPR priority
//      bit masking, unimplemented NVIC registers error.
//  11. SCB control registers (phase 7a): ICSR pend set/clear/both +
//      ISRPENDING live, VTOR TBLOFF, AIRCR VECTKEY gating + PRIGROUP +
//      SYSRESETREQ one-cycle pulse resetting the SCS, SCR/CCR/SHPR/
//      SHCSR/CPACR field behaviour; fault-status offsets error.
//  12. rvalid is asserted for exactly one cycle per request.
// =============================================================================
`timescale 1ns / 1ps
`default_nettype none

module tb_bus;

    reg clk = 1'b0;
    always #5 clk = ~clk;

    // SCS reset (tb_core/tb_soc share it with the core reset).  The SCS
    // can also request a local reset itself (AIRCR.SYSRESETREQ, phase
    // 7a): sysreset_req pulses for one cycle and gates rst_n low.
    reg  tb_rst_n = 1'b0;
    wire sysreset_req;
    wire rst_n = tb_rst_n & ~sysreset_req;

    // ---- master signals ----
    reg         m_req;
    reg  [31:0] m_addr;
    reg         m_we;
    reg  [31:0] m_wdata;
    reg  [3:0]  m_strb;
    wire [31:0] m_rdata;
    wire        m_rvalid;
    wire        m_error;

    // ---- slave signals ----
    wire        rom_req, sram_req, uart_req, scs_req;
    wire [31:0] rom_addr, sram_addr, uart_addr, scs_addr;
    wire        rom_we, sram_we, uart_we, scs_we;
    wire [31:0] rom_wdata, sram_wdata, uart_wdata, scs_wdata;
    wire [3:0]  rom_strb, sram_strb, uart_strb, scs_strb;
    wire [31:0] rom_rdata, sram_rdata, uart_rdata, scs_rdata;
    wire        rom_rvalid, sram_rvalid, uart_rvalid, scs_rvalid;
    wire        rom_error, sram_error, uart_error, scs_error;
    wire        uart_tx_valid;
    wire [7:0]  uart_tx_data;
    wire        scs_tick;

    arm_bus u_bus (
        .clk        (clk),
        .m_req      (m_req),
        .m_addr     (m_addr),
        .m_we       (m_we),
        .m_wdata    (m_wdata),
        .m_strb     (m_strb),
        .m_rdata    (m_rdata),
        .m_rvalid   (m_rvalid),
        .m_error    (m_error),
        .rom_req    (rom_req),
        .rom_addr   (rom_addr),
        .rom_we     (rom_we),
        .rom_wdata  (rom_wdata),
        .rom_strb   (rom_strb),
        .rom_rdata  (rom_rdata),
        .rom_rvalid (rom_rvalid),
        .rom_error  (rom_error),
        .sram_req   (sram_req),
        .sram_addr  (sram_addr),
        .sram_we    (sram_we),
        .sram_wdata (sram_wdata),
        .sram_strb  (sram_strb),
        .sram_rdata (sram_rdata),
        .sram_rvalid (sram_rvalid),
        .sram_error (sram_error),
        .uart_req   (uart_req),
        .uart_addr  (uart_addr),
        .uart_we    (uart_we),
        .uart_wdata (uart_wdata),
        .uart_strb  (uart_strb),
        .uart_rdata (uart_rdata),
        .uart_rvalid (uart_rvalid),
        .uart_error (uart_error),
        .scs_req   (scs_req),
        .scs_addr  (scs_addr),
        .scs_we    (scs_we),
        .scs_wdata (scs_wdata),
        .scs_strb  (scs_strb),
        .scs_rdata (scs_rdata),
        .scs_rvalid (scs_rvalid),
        .scs_error (scs_error)
    );

    arm_rom #(
        .BYTES     (262144),
        .INIT_FILE ("tb/data/rom_init.hex")
    ) u_rom (
        .clk    (clk),
        .req    (rom_req),
        .addr   (rom_addr),
        .we     (rom_we),
        .wdata  (rom_wdata),
        .strb   (rom_strb),
        .rdata  (rom_rdata),
        .rvalid (rom_rvalid),
        .error  (rom_error)
    );

    arm_sram #(
        .BYTES (65536)
    ) u_sram (
        .clk    (clk),
        .req    (sram_req),
        .addr   (sram_addr),
        .we     (sram_we),
        .wdata  (sram_wdata),
        .strb   (sram_strb),
        .rdata  (sram_rdata),
        .rvalid (sram_rvalid),
        .error  (sram_error)
    );

    arm_uart u_uart (
        .clk      (clk),
        .req      (uart_req),
        .addr     (uart_addr),
        .we       (uart_we),
        .wdata    (uart_wdata),
        .strb     (uart_strb),
        .rdata    (uart_rdata),
        .rvalid   (uart_rvalid),
        .error    (uart_error),
        .tx_valid (uart_tx_valid),
        .tx_data  (uart_tx_data)
    );

    arm_scs u_scs (
        .clk    (clk),
        .rst_n  (rst_n),
        .req    (scs_req),
        .addr   (scs_addr),
        .we     (scs_we),
        .wdata  (scs_wdata),
        .strb   (scs_strb),
        .rdata  (scs_rdata),
        .rvalid (scs_rvalid),
        .error  (scs_error),
        .tick   (scs_tick),
        .sysreset_req (sysreset_req)
    );

    // ---- bookkeeping ----
    integer errors = 0;
    integer checks = 0;
    reg     done   = 1'b0;
    reg [31:0] v1, v2;
    reg        err_t;

    task fail(input [8*40-1:0] msg);
        begin
            errors = errors + 1;
            $display("BUS TB FAIL: %0s", msg);
        end
    endtask

    // ---- master tasks (drive on negedge, sample on the next negedge) ----
    task bus_read(input [31:0] addr, output [31:0] data, output err);
        begin
            @(negedge clk);
            m_req  = 1'b1;
            m_addr = addr;
            m_we   = 1'b0;
            m_strb = 4'b0000;
            @(negedge clk);
            if (m_rvalid !== 1'b1)
                fail("rvalid not asserted for read");
            data = m_rdata;
            err  = m_error;
            m_req = 1'b0;
        end
    endtask

    task bus_write(input [31:0] addr, input [31:0] data,
                   input [3:0] strb, output err);
        begin
            @(negedge clk);
            m_req   = 1'b1;
            m_addr  = addr;
            m_we    = 1'b1;
            m_wdata = data;
            m_strb  = strb;
            @(negedge clk);
            if (m_rvalid !== 1'b1)
                fail("rvalid not asserted for write");
            err = m_error;
            m_req = 1'b0;
        end
    endtask

    task check_read(input [31:0] addr, input [31:0] exp_data,
                    input exp_err, input [8*40-1:0] msg);
        reg [31:0] data;
        reg        err;
        begin
            bus_read(addr, data, err);
            checks = checks + 1;
            if (err !== exp_err)
                fail({msg, ": error flag mismatch"});
            if (exp_err !== 1'b1 && data !== exp_data) begin
                errors = errors + 1;
                $display("BUS TB FAIL: %0s: read %h at %h, expected %h",
                         msg, data, addr, exp_data);
            end
        end
    endtask

    task check_write(input [31:0] addr, input [31:0] data,
                     input [3:0] strb, input exp_err,
                     input [8*40-1:0] msg);
        reg err;
        begin
            bus_write(addr, data, strb, err);
            checks = checks + 1;
            if (err !== exp_err) begin
                errors = errors + 1;
                $display("BUS TB FAIL: %0s: error=%b expected %b", msg, err, exp_err);
            end
        end
    endtask

    // ---- main ----
    initial begin : watchdog
        #100000;
        if (!done) begin
            $display("TEST FAILED (timeout)");
            $finish;
        end
    end

    initial begin : main
        m_req   = 1'b0;
        m_addr  = 32'd0;
        m_we    = 1'b0;
        m_wdata = 32'd0;
        m_strb  = 4'b0000;

        // Hold the SCS in reset for a few idle cycles, then release it.
        tb_rst_n = 1'b0;
        repeat (4) @(negedge clk);
        tb_rst_n = 1'b1;

        // --- 1. ROM reads (vector-table-like image) ---
        check_read(32'h00000000, 32'h20001000, 1'b0, "rom word0 (initial SP)");
        check_read(32'h00000004, 32'h00000151, 1'b0, "rom word1 (reset vector)");
        check_read(32'h00000008, 32'hDEADBEEF, 1'b0, "rom word2");
        check_read(32'h0000000C, 32'h12345678, 1'b0, "rom word3");

        // --- 2. ROM writes and out-of-range ---
        check_write(32'h00000000, 32'hA5A5A5A5, 4'hF, 1'b1, "rom write rejected");
        check_read (32'h00040000, 32'h00000000, 1'b1, "rom oob (256K boundary)");
        check_read (32'h1FFFFFFC, 32'h00000000, 1'b1, "rom oob (code region top)");
        // rom content must be unchanged after the rejected write
        check_read (32'h00000000, 32'h20001000, 1'b0, "rom unchanged after write attempt");

        // --- 3. SRAM word write/read ---
        check_write(32'h20000000, 32'hDEADBEEF, 4'hF, 1'b0, "sram word write");
        check_read (32'h20000000, 32'hDEADBEEF, 1'b0, "sram word readback");

        // --- 4. SRAM byte/halfword strobes ---
        // Word 0xAABBCCDD at 0x20000004: lanes are b0=0xDD b1=0xCC b2=0xBB b3=0xAA.
        check_write(32'h20000004, 32'hAABBCCDD, 4'hF, 1'b0, "sram preset word");
        // byte lane 1 <- 0xAB (addr 0x20000005, strb=0010; lane-aligned data
        // in wdata[15:8], AHB-style) => 0xAABBABDD
        check_write(32'h20000005, 32'h0000AB00, 4'b0010, 1'b0, "sram byte write lane1");
        check_read (32'h20000004, 32'hAABBABDD, 1'b0, "sram byte write effect");
        // lower halfword of the word at 0x20000008 (lanes 0/1, strb=0011)
        check_write(32'h20000008, 32'h00000000, 4'hF, 1'b0, "sram preset2");
        check_write(32'h20000008, 32'h0000ABCD, 4'b0011, 1'b0, "sram halfword write low");
        check_read (32'h20000008, 32'h0000ABCD, 1'b0, "sram halfword effect");
        // upper halfword (lanes 2/3, strb=1100, data in wdata[31:16])
        check_write(32'h2000000A, 32'h12340000, 4'b1100, 1'b0, "sram halfword write high");
        check_read (32'h20000008, 32'h1234ABCD, 1'b0, "sram halfword high effect");

        // --- 5. SRAM boundary + oob ---
        check_write(32'h2000FFFC, 32'h5A5AA5A5, 4'hF, 1'b0, "sram top word write");
        check_read (32'h2000FFFC, 32'h5A5AA5A5, 1'b0, "sram top word readback");
        check_read (32'h20010000, 32'h00000000, 1'b1, "sram oob above 64K");
        check_read (32'h3FFFFFFC, 32'h00000000, 1'b1, "sram region oob");

        // --- 6. UART ---
        // write 'H'
        @(negedge clk);
        m_req = 1'b1; m_addr = 32'h40000000; m_we = 1'b1;
        m_wdata = 32'h48; m_strb = 4'b0001;
        @(negedge clk);
        checks = checks + 1;
        if (m_rvalid !== 1'b1 || m_error !== 1'b0)
            fail("uart write rvalid/error");
        if (uart_tx_valid !== 1'b1 || uart_tx_data !== 8'h48) begin
            errors = errors + 1;
            $display("BUS TB FAIL: uart tx: valid=%b data=%h (expected 48)",
                     uart_tx_valid, uart_tx_data);
        end
        m_req = 1'b0;
        // write 'i', '!'
        check_write(32'h40000000, 32'h69, 4'b0001, 1'b0, "uart write 'i'");
        check_write(32'h40000000, 32'h21, 4'b0001, 1'b0, "uart write '!'");
        // status/data reads
        check_read(32'h40000000, 32'd1, 1'b0, "uart data reg read (ready)");
        check_read(32'h40000004, 32'd1, 1'b0, "uart status reg read");
        // peripheral region beyond the uart device -> error
        check_read(32'h40000100, 32'h00000000, 1'b1, "peripheral unmapped");
        check_read(32'h40000008, 32'h00000000, 1'b1, "uart device oob");

        // --- 7. unmapped regions (the SCS window is implemented — see 8) ---
        check_read(32'h60000000, 32'h00000000, 1'b1, "RAM region unmapped");
        check_read(32'hC0000000, 32'h00000000, 1'b1, "device region unmapped");

        // --- 8. SCS window (0xE000E000-0xE000EFFF, phase 6a) ---
        // CPUID (0xE000ED00): implementation ID, read-only.
        check_read(32'hE000ED00, 32'h410F1232, 1'b0, "scs cpuid read");
        check_write(32'hE000ED00, 32'hDEADBEEF, 4'hF, 1'b0,
                    "scs cpuid write (RO, ignored)");
        check_read(32'hE000ED00, 32'h410F1232, 1'b0,
                   "scs cpuid unchanged after write");
        // Unimplemented SCS offsets error: reserved-register accesses are
        // UNPREDICTABLE per spec; a bus error is this SoC's deterministic
        // choice until the phase that implements the register.
        check_read(32'hE000E000, 32'h00000000, 1'b1, "scs reserved offset 0x000");
        check_read(32'hE000EFFF, 32'h00000000, 1'b1, "scs window top");
        check_write(32'hE000E020, 32'h12345678, 4'hF, 1'b1,
                    "scs unimplemented write errors");
        // System addresses outside the 4K SCS window still error.
        check_read(32'hE0000000, 32'h00000000, 1'b1, "system region base");
        check_read(32'hE000DFFF, 32'h00000000, 1'b1, "just below SCS window");
        check_read(32'hE000F000, 32'h00000000, 1'b1, "just above SCS window");
        check_read(32'hF0000000, 32'h00000000, 1'b1, "system region top");

        // --- 9. SysTick (0xE000E010-0xE000E01C, phase 6b) ---
        // Reset state: CSR = 0x00000004 (CLKSOURCE forced to 1 because no
        // external reference clock exists — Table B3-7 note a), RVR/CVR
        // = 0 (the spec's UNKNOWN, chosen as 0), CALIB = NOREF=1.
        check_read(32'hE000E010, 32'h00000004, 1'b0, "systick csr reset");
        check_read(32'hE000E014, 32'h00000000, 1'b0, "systick rvr reset");
        check_read(32'hE000E018, 32'h00000000, 1'b0, "systick cvr reset");
        check_read(32'hE000E01C, 32'h80000000, 1'b0, "systick calib (noref=1)");
        // CSR: ENABLE/TICKINT writable; CLKSOURCE reads 1 and ignores
        // writes; reserved bits read zero; COUNTFLAG is not writable.
        check_write(32'hE000E010, 32'h00000007, 4'hF, 1'b0, "systick csr write 7");
        check_read (32'hE000E010, 32'h00000007, 1'b0, "systick csr readback 7");
        check_write(32'hE000E010, 32'hFFFFFFFF, 4'hF, 1'b0, "systick csr write all-ones");
        check_read (32'hE000E010, 32'h00000007, 1'b0, "systick csr reserved RAZ, clksource forced");
        check_write(32'hE000E010, 32'h00000000, 4'hF, 1'b0, "systick csr write 0 (disable)");
        check_read (32'hE000E010, 32'h00000004, 1'b0, "systick csr clksource cannot clear");
        // RVR: bits[31:24] RAZ/WI.
        check_write(32'hE000E014, 32'h12345678, 4'hF, 1'b0, "systick rvr write");
        check_read (32'hE000E014, 32'h00345678, 1'b0, "systick rvr readback (top byte RAZ)");
        // CVR: ANY write clears the counter to zero (not a value write).
        check_write(32'hE000E018, 32'hDEADBEEF, 4'hF, 1'b0, "systick cvr write (clears)");
        check_read (32'hE000E018, 32'h00000000, 1'b0, "systick cvr reads zero after write");

        // -- 9a. tick pulse + COUNTFLAG set/read-clear (RVR=7: the first
        //    count-to-zero edge is 8 posedges after the enable commit and
        //    repeats every 8 edges; both CSR reads land inside one period).
        check_write(32'hE000E014, 32'h00000007, 4'hF, 1'b0, "systick rvr=7 (tick seq)");
        check_write(32'hE000E018, 32'h00000000, 4'hF, 1'b0, "systick cvr clear (tick seq)");
        check_write(32'hE000E010, 32'h00000007, 4'hF, 1'b0, "systick enable+tickint (tick seq)");
        repeat (8) @(negedge clk);
        checks = checks + 1;
        if (scs_tick !== 1'b1)
            fail("systick: tick pulse missing on count-to-zero edge");
        @(negedge clk);
        checks = checks + 1;
        if (scs_tick !== 1'b0)
            fail("systick: tick pulse not one cycle wide");
        check_read(32'hE000E010, 32'h00010007, 1'b0, "systick countflag set");
        check_read(32'hE000E010, 32'h00000007, 1'b0, "systick countflag read-clear");

        // -- 9b. counter decrements: two CVR reads two edges apart must
        //    differ by exactly 2 with no wrap in between (RVR=15).
        check_write(32'hE000E010, 32'h00000000, 4'hF, 1'b0, "systick disable (dec seq)");
        check_write(32'hE000E014, 32'h0000000F, 4'hF, 1'b0, "systick rvr=15 (dec seq)");
        check_write(32'hE000E018, 32'h00000000, 4'hF, 1'b0, "systick cvr clear (dec seq)");
        check_write(32'hE000E010, 32'h00000005, 4'hF, 1'b0, "systick enable (dec seq)");
        repeat (17) @(negedge clk);
        bus_read(32'hE000E018, v1, err_t);
        bus_read(32'hE000E018, v2, err_t);
        checks = checks + 2;
        if (err_t !== 1'b0)
            fail("systick dec: read error");
        if (v1 > 32'h0F || (v1 - v2) !== 32'd2) begin
            errors = errors + 1;
            $display("BUS TB FAIL: systick dec: v1=%h v2=%h (expected delta 2, v1<=f)",
                     v1, v2);
        end

        // -- 9c. TICKINT=0: count-to-zero must not pulse tick.
        check_write(32'hE000E010, 32'h00000000, 4'hF, 1'b0, "systick disable (gate seq)");
        check_write(32'hE000E018, 32'h00000000, 4'hF, 1'b0, "systick cvr clear (gate seq)");
        check_write(32'hE000E010, 32'h00000005, 4'hF, 1'b0, "systick enable, tickint=0 (gate seq)");
        begin : gate_watch
            integer g;
            for (g = 0; g < 30; g = g + 1) begin
                @(negedge clk);
                if (scs_tick !== 1'b0) begin
                    fail("systick: tick pulsed with TICKINT=0");
                    g = 30;
                end
            end
        end
        checks = checks + 1;

        // -- 9d. RVR=0: the counter holds zero — no wrap transitions at
        //    all, so COUNTFLAG never re-sets.
        check_write(32'hE000E010, 32'h00000000, 4'hF, 1'b0, "systick disable (rvr0 seq)");
        check_write(32'hE000E014, 32'h00000000, 4'hF, 1'b0, "systick rvr=0");
        check_write(32'hE000E018, 32'h00000000, 4'hF, 1'b0, "systick cvr clear (rvr0 seq)");
        check_write(32'hE000E010, 32'h00000005, 4'hF, 1'b0, "systick enable (rvr0 seq)");
        repeat (10) @(negedge clk);
        check_read(32'hE000E018, 32'h00000000, 1'b0, "systick rvr=0 holds cvr zero");
        check_read(32'hE000E010, 32'h00000005, 1'b0, "systick rvr=0 never sets countflag");

        // --- 10. NVIC register file + ICTR/ACTLR/STIR (phase 6c) ---
        check_read(32'hE000E004, 32'h00000000, 1'b0, "nvic ictr (intl insnum=0)");
        check_read(32'hE000E008, 32'h00000000, 1'b0, "nvic actlr raz");
        check_write(32'hE000E008, 32'hFFFFFFFF, 4'hF, 1'b0, "nvic actlr write ignored");
        check_read(32'hE000E008, 32'h00000000, 1'b0, "nvic actlr still zero");
        // Reset state of the enable/pending/active/priority blocks.
        check_read(32'hE000E100, 32'h00000000, 1'b0, "nvic iser0 reset");
        check_read(32'hE000E200, 32'h00000000, 1'b0, "nvic ispr0 reset");
        check_read(32'hE000E300, 32'h00000000, 1'b0, "nvic iabr0 reset (no active)");
        check_read(32'hE000E400, 32'h00000000, 1'b0, "nvic ipr0 reset");
        // ISER/ICER: write-1-to-set / write-1-to-clear, read = state.
        check_write(32'hE000E100, 32'h00000005, 4'hF, 1'b0, "nvic iser0 set 5");
        check_read(32'hE000E100, 32'h00000005, 1'b0, "nvic iser0 reads 5");
        check_read(32'hE000E180, 32'h00000005, 1'b0, "nvic icer0 reads enable state");
        check_write(32'hE000E100, 32'h0000000A, 4'hF, 1'b0, "nvic iser0 set A (OR)");
        check_read(32'hE000E100, 32'h0000000F, 1'b0, "nvic iser0 = 0xF");
        check_write(32'hE000E180, 32'h00000001, 4'hF, 1'b0, "nvic icer0 clear 1");
        check_read(32'hE000E100, 32'h0000000E, 1'b0, "nvic iser0 = 0xE after icer");
        // Byte / halfword lanes: NVIC registers are byte/halfword
        // accessible, so writes apply lane-by-lane per m_strb.
        check_write(32'hE000E100, 32'h00000030, 4'b0001, 1'b0, "nvic iser0 byte lane0 set 0x30");
        check_read(32'hE000E100, 32'h0000003E, 1'b0, "nvic iser0 byte lane effect (0x3E)");
        check_write(32'hE000E102, 32'h00400000, 4'b1100, 1'b0, "nvic iser0 halfword lane3 set");
        check_read(32'hE000E100, 32'h0040003E, 1'b0, "nvic iser0 halfword lane effect");
        check_write(32'hE000E180, 32'h00000030, 4'b0001, 1'b0, "nvic icer0 byte lane0 clear 0x30");
        check_read(32'hE000E100, 32'h0040000E, 1'b0, "nvic iser0 = 0x0040000E");
        // ISPR/ICPR: write-1-to-set / write-1-to-clear pending.
        check_write(32'hE000E200, 32'h00000008, 4'hF, 1'b0, "nvic ispr0 set 8");
        check_read(32'hE000E200, 32'h00000008, 1'b0, "nvic ispr0 reads 8");
        check_read(32'hE000E280, 32'h00000008, 1'b0, "nvic icpr0 reads pending state");
        check_write(32'hE000E280, 32'h00000008, 4'hF, 1'b0, "nvic icpr0 clear 8");
        check_read(32'hE000E200, 32'h00000000, 1'b0, "nvic ispr0 cleared");
        // STIR: word-granular; INTID pends the line; >= 32 ignored;
        // reads return zero.
        check_read(32'hE000EF00, 32'h00000000, 1'b0, "stir reads zero (WO)");
        check_write(32'hE000EF00, 32'h00000003, 4'hF, 1'b0, "stir intid 3");
        check_read(32'hE000E200, 32'h00000008, 1'b0, "stir pended irq 3");
        check_write(32'hE000EF00, 32'h0000001F, 4'hF, 1'b0, "stir intid 31");
        check_read(32'hE000E200, 32'h80000008, 1'b0, "stir pended irq 31");
        check_write(32'hE000EF00, 32'h00000020, 4'hF, 1'b0, "stir intid 32 (ignored)");
        check_read(32'hE000E200, 32'h80000008, 1'b0, "stir intid >= 32 ignored");
        check_write(32'hE000E280, 32'hFFFFFFFF, 4'hF, 1'b0, "icpr0 clear all");
        check_read(32'hE000E200, 32'h00000000, 1'b0, "ispr0 all cleared");
        // IPR0-7: 3 implemented priority bits per field (bits[7:5]).
        check_write(32'hE000E400, 32'h12345678, 4'hF, 1'b0, "ipr0 write 0x12345678");
        check_read(32'hE000E400, 32'h00204060, 1'b0, "ipr0 masks to bits[7:5]");
        check_write(32'hE000E41C, 32'hE0E0E0E0, 4'hF, 1'b0, "ipr7 write (last register)");
        check_read(32'hE000E41C, 32'hE0E0E0E0, 1'b0, "ipr7 readback");
        check_write(32'hE000E404, 32'h000000A0, 4'b0001, 1'b0, "ipr1 byte lane0 write");
        check_read(32'hE000E404, 32'h000000A0, 1'b0, "ipr1 byte lane readback");
        // Unimplemented NVIC registers and gaps error.
        check_read(32'hE000E104, 32'h00000000, 1'b1, "nvic iser1 reserved");
        check_read(32'hE000E184, 32'h00000000, 1'b1, "nvic icer1 reserved");
        check_read(32'hE000E204, 32'h00000000, 1'b1, "nvic ispr1 reserved");
        check_read(32'hE000E284, 32'h00000000, 1'b1, "nvic icpr1 reserved");
        check_read(32'hE000E304, 32'h00000000, 1'b1, "nvic iabr1 reserved");
        check_read(32'hE000E420, 32'h00000000, 1'b1, "nvic ipr8 reserved");
        check_read(32'hE000E340, 32'h00000000, 1'b1, "nvic reserved gap 0x340");
        check_read(32'hE000E5F0, 32'h00000000, 1'b1, "nvic reserved gap 0x5F0");

        // --- 11. SCB control registers (0xE000ED04-0xED24, 0xED88,
        //        phase 7a) ---
        // ICSR: pend set/clear, both-in-one-write (clear wins), live
        // ISRPENDING, NMIPENDSET store.
        check_read(32'hE000ED04, 32'h00000000, 1'b0, "scb icsr reset");
        check_write(32'hE000ED04, 32'h10000000, 4'hF, 1'b0, "icsr pendsvset");
        check_read (32'hE000ED04, 32'h10000000, 1'b0, "icsr pendsv set (rest 0)");
        check_write(32'hE000ED04, 32'h08000000, 4'hF, 1'b0, "icsr pendsvclr");
        check_read (32'hE000ED04, 32'h00000000, 1'b0, "icsr pendsv cleared");
        check_write(32'hE000ED04, 32'h18000000, 4'hF, 1'b0, "icsr pendsv set+clr");
        check_read (32'hE000ED04, 32'h00000000, 1'b0, "icsr set+clr: clear wins");
        check_write(32'hE000ED04, 32'h04000000, 4'hF, 1'b0, "icsr pendstset");
        check_read (32'hE000ED04, 32'h04000000, 1'b0, "icsr pendst set");
        check_write(32'hE000ED04, 32'h02000000, 4'hF, 1'b0, "icsr pendstclr");
        check_read (32'hE000ED04, 32'h00000000, 1'b0, "icsr pendst cleared");
        check_write(32'hE000ED04, 32'h06000000, 4'hF, 1'b0, "icsr pendst set+clr");
        check_read (32'hE000ED04, 32'h00000000, 1'b0, "icsr pendst set+clr: clear wins");
        // ISRPENDING reads the live NVIC pending state.
        check_write(32'hE000E200, 32'h00000001, 4'hF, 1'b0, "ispr0 set 1 (isrpending)");
        check_read (32'hE000ED04, 32'h00400000, 1'b0, "icsr isrpending live");
        check_write(32'hE000E280, 32'hFFFFFFFF, 4'hF, 1'b0, "icpr0 clear all (isrpending)");
        check_read (32'hE000ED04, 32'h00000000, 1'b0, "icsr isrpending cleared");
        // NMIPENDSET stores; writing 0 has no effect.  (No way to clear
        // it without the exception model — test last.)
        check_write(32'hE000ED04, 32'h80000000, 4'hF, 1'b0, "icsr nmipendset");
        check_read (32'hE000ED04, 32'h80000000, 1'b0, "icsr nmipend set");
        check_write(32'hE000ED04, 32'h00000000, 4'hF, 1'b0, "icsr write 0 (no effect)");
        check_read (32'hE000ED04, 32'h80000000, 1'b0, "icsr nmipend unchanged by 0");
        // VTOR: TBLOFF[31:7] read/write, bits[6:0] RAZ/WI.
        check_read(32'hE000ED08, 32'h00000000, 1'b0, "vtor reset");
        check_write(32'hE000ED08, 32'h1FFFFF80, 4'hF, 1'b0, "vtor write");
        check_read (32'hE000ED08, 32'h1FFFFF80, 1'b0, "vtor readback");
        check_write(32'hE000ED08, 32'h0000007F, 4'hF, 1'b0, "vtor low bits");
        check_read (32'hE000ED08, 32'h00000000, 1'b0, "vtor bits[6:0] RAZ");
        check_write(32'hE000ED08, 32'hFFFFFFFF, 4'hF, 1'b0, "vtor all ones");
        check_read (32'hE000ED08, 32'hFFFFFF80, 1'b0, "vtor TBLOFF[31:7] only");
        // AIRCR: VECTKEYSTAT reads 0xFA05, ENDIANNESS 0, PRIGROUP reset
        // 0; unkeyed writes ignored; keyed writes update PRIGROUP.
        check_read(32'hE000ED0C, 32'hFA050000, 1'b0, "aircr reset (keystat+le+grp0)");
        check_write(32'hE000ED0C, 32'h00000700, 4'hF, 1'b0, "aircr unkeyed write");
        check_read (32'hE000ED0C, 32'hFA050000, 1'b0, "aircr unkeyed ignored");
        check_write(32'hE000ED0C, 32'h12340700, 4'hF, 1'b0, "aircr wrong key");
        check_read (32'hE000ED0C, 32'hFA050000, 1'b0, "aircr wrong key ignored");
        check_write(32'hE000ED0C, 32'h05FA0700, 4'hF, 1'b0, "aircr keyed prigroup 7");
        check_read (32'hE000ED0C, 32'hFA050700, 1'b0, "aircr prigroup set");
        check_write(32'hE000ED0C, 32'h05FA0000, 4'hF, 1'b0, "aircr keyed prigroup 0");
        check_read (32'hE000ED0C, 32'hFA050000, 1'b0, "aircr prigroup cleared");
        // SYSRESETREQ: an unkeyed write must not pulse; a keyed write
        // pulses sysreset_req for exactly one cycle and resets the SCS
        // state (ISER0 set before the write reads 0 after it).
        @(negedge clk);
        m_req   = 1'b1;
        m_addr  = 32'hE000ED0C;
        m_we    = 1'b1;
        m_wdata = 32'h00000004;
        m_strb  = 4'hF;
        @(negedge clk);                 // response cycle
        checks = checks + 1;
        if (sysreset_req !== 1'b0)
            fail("aircr: unkeyed sysresetreq pulsed");
        m_req = 1'b0;
        check_write(32'hE000E100, 32'h00000005, 4'hF, 1'b0, "iser0 set 5 (sysreset seq)");
        @(negedge clk);
        m_req   = 1'b1;
        m_addr  = 32'hE000ED0C;
        m_we    = 1'b1;
        m_wdata = 32'h05FA0004;
        m_strb  = 4'hF;
        @(negedge clk);                 // response cycle: pulse high
        checks = checks + 1;
        if (sysreset_req !== 1'b1)
            fail("aircr: sysresetreq did not pulse");
        @(negedge clk);                 // one cycle later: pulse gone
        checks = checks + 1;
        if (sysreset_req !== 1'b0)
            fail("aircr: sysresetreq pulse not one cycle wide");
        m_req = 1'b0;
        check_read(32'hE000E100, 32'h00000000, 1'b0,
                   "aircr sysresetreq reset cleared iser0");
        // SCR: SEVONPEND/SLEEPDEEP/SLEEPONEXIT stored, rest RAZ/WI.
        check_read(32'hE000ED10, 32'h00000000, 1'b0, "scr reset");
        check_write(32'hE000ED10, 32'hFFFFFFFF, 4'hF, 1'b0, "scr write all ones");
        check_read (32'hE000ED10, 32'h00000016, 1'b0, "scr masked readback 0x16");
        check_write(32'hE000ED10, 32'h00000016, 4'hF, 1'b0, "scr write 0x16");
        check_read (32'hE000ED10, 32'h00000016, 1'b0, "scr readback");
        check_write(32'hE000ED10, 32'h00000000, 4'hF, 1'b0, "scr write 0");
        check_read (32'hE000ED10, 32'h00000000, 1'b0, "scr cleared");
        // CCR: reset 0x200 (STKALIGN=1, Arm recommendation); implemented
        // bits 0x319; rest RAZ/WI.
        check_read(32'hE000ED14, 32'h00000200, 1'b0, "ccr reset (stkalign=1)");
        check_write(32'hE000ED14, 32'hFFFFFFFF, 4'hF, 1'b0, "ccr write all ones");
        check_read (32'hE000ED14, 32'h00000319, 1'b0, "ccr masked readback 0x319");
        check_write(32'hE000ED14, 32'h00000000, 4'hF, 1'b0, "ccr write 0");
        check_read (32'hE000ED14, 32'h00000000, 1'b0, "ccr cleared");
        // SHPR1-3: 3 priority bits per field, byte-lane writes.
        check_read(32'hE000ED18, 32'h00000000, 1'b0, "shpr1 reset");
        check_write(32'hE000ED18, 32'h12345678, 4'hF, 1'b0, "shpr1 write 0x12345678");
        check_read (32'hE000ED18, 32'h00204060, 1'b0, "shpr1 masks to bits[7:5]");
        check_write(32'hE000ED18, 32'h00000037, 4'b0001, 1'b0, "shpr1 byte lane0 write");
        check_read (32'hE000ED18, 32'h00204020, 1'b0, "shpr1 lane0 effect");
        check_read(32'hE000ED1C, 32'h00000000, 1'b0, "shpr2 reset");
        check_write(32'hE000ED20, 32'hE0E0E0E0, 4'hF, 1'b0, "shpr3 write");
        check_read (32'hE000ED20, 32'hE0E0E0E0, 1'b0, "shpr3 readback");
        // SHCSR: enables/pendings/actives stored, reserved RAZ/WI.
        check_read(32'hE000ED24, 32'h00000000, 1'b0, "shcsr reset");
        check_write(32'hE000ED24, 32'hFFFFFFFF, 4'hF, 1'b0, "shcsr write all ones");
        check_read (32'hE000ED24, 32'h0007FD8B, 1'b0, "shcsr masked readback");
        check_write(32'hE000ED24, 32'h00070000, 4'hF, 1'b0, "shcsr enables only");
        check_read (32'hE000ED24, 32'h00070000, 1'b0, "shcsr enables readback");
        check_write(32'hE000ED24, 32'h00000000, 4'hF, 1'b0, "shcsr write 0");
        check_read (32'hE000ED24, 32'h00000000, 1'b0, "shcsr cleared");
        // CPACR: RAZ/WI (no coprocessor).
        check_read(32'hE000ED88, 32'h00000000, 1'b0, "cpacr raz");
        check_write(32'hE000ED88, 32'hFFFFFFFF, 4'hF, 1'b0, "cpacr write ignored");
        check_read (32'hE000ED88, 32'h00000000, 1'b0, "cpacr still zero");
        // Fault-status / debug offsets: phase 7b / out of scope -> error.
        check_read(32'hE000ED28, 32'h00000000, 1'b1, "cfsr (phase 7b)");
        check_read(32'hE000ED2C, 32'h00000000, 1'b1, "hfsr (phase 7b)");
        check_read(32'hE000ED30, 32'h00000000, 1'b1, "dfsr (debug o/s)");
        check_read(32'hE000ED34, 32'h00000000, 1'b1, "mmfar (phase 7b)");
        check_read(32'hE000ED38, 32'h00000000, 1'b1, "bfar (phase 7b)");
        check_read(32'hE000ED3C, 32'h00000000, 1'b1, "afsr (phase 7b)");
        check_read(32'hE000ED40, 32'h00000000, 1'b1, "scb reserved 0xED40");
        check_read(32'hE000ED84, 32'h00000000, 1'b1, "scb reserved 0xED84");
        check_read(32'hE000ED8C, 32'h00000000, 1'b1, "scb reserved 0xED8C");

        // --- 12. rvalid single-cycle timing ---
        @(negedge clk);
        m_req = 1'b1; m_addr = 32'h20000000; m_we = 1'b0; m_strb = 4'b0000;
        @(negedge clk);
        checks = checks + 1;
        if (m_rvalid !== 1'b1) fail("timing: rvalid high in response cycle");
        m_req = 1'b0;
        @(negedge clk);
        checks = checks + 1;
        if (m_rvalid !== 1'b0) fail("timing: rvalid not deasserted after 1 cycle");

        $display("tb_bus: %0d checks, %0d errors", checks, errors);
        if (errors == 0)
            $display("TEST PASSED");
        else
            $display("TEST FAILED (%0d errors)", errors);
        done = 1'b1;
        $finish;
    end

endmodule

`default_nettype wire