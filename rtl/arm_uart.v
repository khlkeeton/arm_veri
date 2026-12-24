// =============================================================================
// arm_uart.v
//
// Memory-mapped debug UART at 0x40000000 (Peripheral region, spec §B3.1).
//
// Purpose: let software tests emit characters that the testbench (or a
// waveform/log viewer) can observe. Not a functional UART — there is no
// baud generator or FIFO; a write to the data register immediately produces
// a one-cycle tx_valid pulse.
//
// Register map (byte offsets):
//   0x0  UARTDR  write: emit wdata[7:0];  read: 1 (TX ready)
//   0x4  UARTSR  read:  1 (always ready); write: ignored
// =============================================================================
`timescale 1ns / 1ps
`default_nettype none

module arm_uart (
    input  wire        clk,
    input  wire        req,
    input  wire [31:0] addr,
    input  wire        we,
    input  wire [31:0] wdata,
    input  wire [3:0]  strb,
    output reg  [31:0] rdata,
    output reg         rvalid,
    output reg         error,
    output reg         tx_valid,
    output reg  [7:0]  tx_data
);

    wire [1:0] off = addr[3:2];   // 0 = data, 1 = status

    always @(posedge clk) begin
        rvalid   <= req;
        error    <= req && (off != 2'd0) && (off != 2'd1);
        tx_valid <= req && we && (off == 2'd0);
        tx_data  <= wdata[7:0];
        case (off)
            2'd0:    rdata <= 32'd1;   // TX ready
            2'd1:    rdata <= 32'd1;   // status: ready
            default: rdata <= 32'd0;
        endcase
    end

    // Unused-port lint relief.
    wire _unused = &{1'b0, strb};

endmodule

`default_nettype wire