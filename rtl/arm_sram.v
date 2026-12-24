// =============================================================================
// arm_sram.v
//
// SRAM model for the SRAM region (0x20000000, spec §B3.1).
//
// Single-cycle synchronous port with byte strobes (strb[3:0], little-endian
// byte lanes per §A3.3). Accesses beyond the implemented size return an
// error response.
// =============================================================================
`timescale 1ns / 1ps
`default_nettype none

module arm_sram #(
    parameter integer BYTES = 65536, // 64K, matches scripts/test.ld
    parameter integer BASE  = 32'h20000000
) (
    input  wire        clk,
    input  wire        req,
    input  wire [31:0] addr,
    input  wire        we,
    input  wire [31:0] wdata,
    input  wire [3:0]  strb,
    output reg  [31:0] rdata,
    output reg         rvalid,
    output reg         error
);

    localparam integer WORDS = BYTES / 4;

    reg [31:0] mem [0:WORDS-1];

    wire [31:0] offset = addr - BASE[31:0];
    wire        oob    = (offset >= BYTES);
    wire [31:0] raddr  = offset[31:2];

    always @(posedge clk) begin
        rvalid <= req;
        error  <= req && oob;
        if (req && !oob) begin
            if (we) begin
                if (strb[0]) mem[raddr][7:0]   <= wdata[7:0];
                if (strb[1]) mem[raddr][15:8]  <= wdata[15:8];
                if (strb[2]) mem[raddr][23:16] <= wdata[23:16];
                if (strb[3]) mem[raddr][31:24] <= wdata[31:24];
            end else begin
                rdata <= mem[raddr];
            end
        end
    end

endmodule

`default_nettype wire