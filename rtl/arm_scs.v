// =============================================================================
// arm_scs.v
//
// System Control Space (SCS) slave — the 4KB register block at
// 0xE000E000-0xE000EFFF in the Private Peripheral Bus
// (DDI0403E.e §B3.2, within the §B3.1 system address map).
//
// Phase 6a implements the CPUID Base Register (§B3.2.3, offset 0xD00 —
// always implemented, word-accessible, RO).  The rest of the SCS —
// SysTick (§B3.3, phase 6b), NVIC/SCB/fault-status registers (§B3.4 /
// §B1.5, phase 7), debug (Chapter C, out of scope) — lands in later
// substeps.  Any other offset inside the window returns a bus error:
// the spec leaves accesses to reserved registers UNPREDICTABLE
// ("Instructions that are reserved or that access reserved registers
// have UNPREDICTABLE behavior"), and erroring is this SoC's
// deterministic choice — consistent with the arm_bus error responder
// for unmapped accesses, and it turns silently-wrong software into a
// visible BUSERR halt.
//
// Register map (offsets within 0xE000E000):
//   0xD00  CPUID   RO   implementation ID; writes ignored, no error
//   all
//   other offsets        bus error until the phase that implements them
//
// CPUID value (parameter CPUID_VAL, default 0x410F1232), per §B3.2.3:
//   IMPLEMENTER [31:24] = 0x41  — the Arm implementer code ("reads as
//                                 0x41 for a processor implemented by
//                                 Arm"; this SoC implements the Armv7-M
//                                 ISA and uses the conventional value)
//   VARIANT     [23:20] = 0x0   — IMPLEMENTATION DEFINED (r0)
//   ARCHITECTURE[19:16] = 0xF   — fixed by the architecture (§B4)
//   PARTNO      [15:4]  = 0x123 — IMPLEMENTATION DEFINED; project-
//                                 specific part number for this
//                                 from-scratch core (no JEDEC assignment)
//   REVISION    [3:0]   = 0x2   — IMPLEMENTATION DEFINED (r0p2)
// The distinct field values let the tests prove the field positions.
//
// Bus protocol: same single-cycle slave contract as arm_uart/arm_sram
// (response registered one clock after the request).  CPUID is word
// accessible per spec; the bus delivers strb, but reads return the
// full 32-bit register regardless of strb and writes never land (RO),
// so sub-word accesses need no special handling.
// =============================================================================
`timescale 1ns / 1ps
`default_nettype none

module arm_scs #(
    parameter [31:0] CPUID_VAL = 32'h410F_1232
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

    wire is_cpuid = (addr[11:0] == 12'hD00);

    always @(posedge clk) begin
        rvalid <= req;
        error  <= req && !is_cpuid;   // reserved offsets: deterministic error
        rdata  <= is_cpuid ? CPUID_VAL : 32'd0;
    end

    // Unused-port lint relief.
    wire _unused = &{1'b0, we, wdata, strb};

endmodule

`default_nettype wire
