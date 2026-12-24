// =============================================================================
// arm_rom.v
//
// Flash/ROM model for the Code region (0x00000000, spec §B3.1).
//
// Single-cycle synchronous read port. Writes are rejected with an error
// response (this model has no flash programming controller). Accesses beyond
// the implemented size also return an error.
//
// The memory image is loaded with $readmemh when INIT_FILE is non-empty;
// each line of the file is one 32-bit little-endian word (see
// scripts/bin2memh.py).
// =============================================================================
`timescale 1ns / 1ps
`default_nettype none

module arm_rom #(
    parameter integer BYTES     = 262144, // 256K, matches scripts/test.ld
    parameter integer BASE      = 32'h00000000,
    parameter         INIT_FILE = ""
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

    initial begin
        if (INIT_FILE != "")
            $readmemh(INIT_FILE, mem);
    end

    wire [31:0] offset = addr - BASE[31:0];
    wire        oob    = (offset >= BYTES);
    wire [31:0] raddr  = offset[31:2];

    always @(posedge clk) begin
        rvalid <= req;
        error  <= req && (we || oob);
        if (req && !we && !oob)
            rdata <= mem[raddr];
        else if (req && we)
            rdata <= 32'd0;
    end

    // Unused-port lint relief.
    wire _unused = &{1'b0, wdata, strb};

endmodule

`default_nettype wire