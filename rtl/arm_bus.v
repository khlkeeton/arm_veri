// =============================================================================
// arm_bus.v
//
// Address decoder / multiplexer for the ARMv7-M SoC.
//
// Implements the region decode of the Armv7-M system address map
// (DDI0403E.e §B3.1, Table B3-1/B3-2):
//
//   0x00000000-0x1FFFFFFF  Code        -> arm_rom   (flash/ROM)
//   0x20000000-0x3FFFFFFF  SRAM        -> arm_sram
//   0x40000000-0x5FFFFFFF  Peripheral  -> arm_uart at 0x40000000-0x40000007
//   0xE0000000-0xFFFFFFFF  System      -> arm_scs at 0xE000E000-0xE000EFFF
//                                         (SCS; CPUID + SysTick implemented
//                                         in phases 6a/6b — other SCS
//                                         offsets error inside the slave,
//                                         and the rest of the system
//                                         region stays unmapped)
//
// Anything else (including implemented regions beyond their device size,
// which the devices themselves reject) produces an error response, which the
// core later turns into a BusFault (§B1.5.10).
//
// Bus protocol (single master, single-cycle slaves, no wait states):
//   * The master drives m_req/m_addr/m_we/m_wdata/m_strb and holds them
//     stable until m_rvalid is seen (one clock after the request).
//   * m_rdata/m_rvalid/m_error are OR-combined from the slaves; the decode
//     is exclusive so at most one slave (or the built-in error responder)
//     is active per request.
// =============================================================================
`timescale 1ns / 1ps
`default_nettype none

module arm_bus (
    input  wire        clk,

    // ---- master port ----
    input  wire        m_req,
    input  wire [31:0] m_addr,
    input  wire        m_we,
    input  wire [31:0] m_wdata,
    input  wire [3:0]  m_strb,
    output wire [31:0] m_rdata,
    output wire        m_rvalid,
    output wire        m_error,

    // ---- ROM (Code region) ----
    output wire        rom_req,
    output wire [31:0] rom_addr,
    output wire        rom_we,
    output wire [31:0] rom_wdata,
    output wire [3:0]  rom_strb,
    input  wire [31:0] rom_rdata,
    input  wire        rom_rvalid,
    input  wire        rom_error,

    // ---- SRAM ----
    output wire        sram_req,
    output wire [31:0] sram_addr,
    output wire        sram_we,
    output wire [31:0] sram_wdata,
    output wire [3:0]  sram_strb,
    input  wire [31:0] sram_rdata,
    input  wire        sram_rvalid,
    input  wire        sram_error,

    // ---- UART (Peripheral region, 0x40000000-0x40000007) ----
    output wire        uart_req,
    output wire [31:0] uart_addr,
    output wire        uart_we,
    output wire [31:0] uart_wdata,
    output wire [3:0]  uart_strb,
    input  wire [31:0] uart_rdata,
    input  wire        uart_rvalid,
    input  wire        uart_error,

    // ---- SCS (System region, 0xE000E000-0xE000EFFF) ----
    output wire        scs_req,
    output wire [31:0] scs_addr,
    output wire        scs_we,
    output wire [31:0] scs_wdata,
    output wire [3:0]  scs_strb,
    input  wire [31:0] scs_rdata,
    input  wire        scs_rvalid,
    input  wire        scs_error
);

    // ---- region decode (§B3.1) ----
    wire sel_rom  = (m_addr[31:29] == 3'b000);                  // 0x0xxxxxxx-0x1FFFFFFF
    wire sel_sram = (m_addr[31:29] == 3'b001);                  // 0x2xxxxxxx-0x3FFFFFFF
    wire sel_uart = (m_addr[31:29] == 3'b010)                   // 0x4xxxxxxx-0x5FFFFFFF
                    && (m_addr[31:3] == 30'h08000000);          //   0x40000000-0x40000007
    wire sel_scs  = (m_addr[31:12] == 20'hE000E);               // 0xE000E000-0xE000EFFF

    // ---- slave request fan-out (shared address/data, per-region req) ----
    assign rom_req   = m_req & sel_rom;
    assign rom_addr  = m_addr;
    assign rom_we    = m_we;
    assign rom_wdata = m_wdata;
    assign rom_strb  = m_strb;

    assign sram_req   = m_req & sel_sram;
    assign sram_addr  = m_addr;
    assign sram_we    = m_we;
    assign sram_wdata = m_wdata;
    assign sram_strb  = m_strb;

    assign uart_req   = m_req & sel_uart;
    assign uart_addr  = m_addr;
    assign uart_we    = m_we;
    assign uart_wdata = m_wdata;
    assign uart_strb  = m_strb;

    assign scs_req   = m_req & sel_scs;
    assign scs_addr  = m_addr;
    assign scs_we    = m_we;
    assign scs_wdata = m_wdata;
    assign scs_strb  = m_strb;

    // ---- built-in error responder for unmapped accesses ----
    wire unmapped = m_req && !(sel_rom || sel_sram || sel_uart || sel_scs);
    reg  err_rvalid;

    always @(posedge clk) begin
        err_rvalid <= unmapped;
    end

    // ---- response combine (decode is exclusive; at most one source) ----
    assign m_rvalid = rom_rvalid | sram_rvalid | uart_rvalid | scs_rvalid |
                      err_rvalid;

    assign m_rdata = rom_rvalid  ? rom_rdata  :
                     sram_rvalid ? sram_rdata :
                     uart_rvalid ? uart_rdata :
                     scs_rvalid  ? scs_rdata  :
                                   32'd0;

    assign m_error = (rom_rvalid  & rom_error)  |
                     (sram_rvalid & sram_error) |
                     (uart_rvalid & uart_error) |
                     (scs_rvalid  & scs_error)  |
                     err_rvalid;

endmodule

`default_nettype wire