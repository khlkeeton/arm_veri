// =============================================================================
// arm_scs.v
//
// System Control Space (SCS) slave — the 4KB register block at
// 0xE000E000-0xE000EFFF in the Private Peripheral Bus
// (DDI0403E.e §B3.2, within the §B3.1 system address map).
//
// Implemented so far:
//   * CPUID Base Register (§B3.2.3, offset 0xD00) — phase 6a.
//   * SysTick timer (§B3.3, offsets 0x010-0x01C) — phase 6b: CSR, RVR,
//     CVR and CALIB with the 24-bit clear-on-write, decrementing,
//     wrap-on-zero counter.
// The rest of the SCS — NVIC/SCB/fault-status registers (§B3.4 /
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
//   0x010  SYST_CSR    RW   control/status (reset 0x00000004, see below)
//   0x014  SYST_RVR    RW   reload value, bits[31:24] RAZ/WI
//   0x018  SYST_CVR    RW   current value; ANY write clears the counter
//   0x01C  SYST_CALIB  RO   calibration (NOREF/SKEW/TENMS)
//   0xD00  CPUID       RO   implementation ID; writes ignored, no error
//   all
//   other offsets      bus error until the phase that implements them
//
// SysTick semantics (§B3.3), as implemented:
//   * Counter: 24-bit, decrementing, wrap-on-zero.  When enabled it
//     counts down from CVR; at zero it reloads RVR on the next clock
//     edge.  CVR is CLEAR-ON-WRITE: any write (any value) clears the
//     counter to zero and the COUNTFLAG ("Any write to the register
//     clears the register to zero"), after which the counter reloads
//     RVR on the next timer clock.
//   * RVR=0: "Setting SYST_RVR to zero has the effect of disabling the
//     SysTick counter independently of the counter enable bit" — the
//     counter reloads zero and stays there (no further count-to-zero
//     transitions, so COUNTFLAG never re-sets).
//   * COUNTFLAG: set by the count transition from 1 to 0; cleared by a
//     software read of CSR and by any write to CVR ("A write to
//     SYST_CVR does not trigger the SysTick exception logic").
//   * CLKSOURCE is forced to 1 and ignores writes: this SoC provides
//     no external reference clock (CALIB.NOREF=1), and per §B3.3.6 "When
//     this bit is 1, the CLKSOURCE bit of the SYST_CSR register is
//     forced to 1 and cannot be cleared to 0" (equivalently §B3.3.3:
//     "If no external clock is provided, this bit reads as 1 and
//     ignores writes").  Hence CSR resets to 0x00000004: Table B3-7
//     footnote a leaves bit[2] to the register description and resets
//     "all other bits" to 0.
//   * Reset values: CSR = 0x00000004 (above).  RVR and CVR are listed
//     UNKNOWN (IMPLEMENTATION DEFINED) in Table B3-7; this design
//     chooses 0 for both (parameters RVR_RESET/CVR_RESET) — software
//     must write RVR then CVR before enabling anyway (§B3.3.1 note).
//   * tick: one-cycle pulse on each count-to-zero transition while
//     TICKINT=1.  The pending *state* of the SysTick exception is
//     owned by the exception model (ICSR PENDSTSET/PENDSTCLR, phase
//     7); this slave only emits the request event for the NVIC to
//     latch, and gates it on TICKINT per §B3.3.3.
//   * Debug note (§B3.3.1: "When the processor is halted in Debug
//     state, the counter does not decrement") — debug is out of scope;
//     this SoC's core halts are simulation end-points (SVC/UDF/...),
//     not Debug state, so the counter keeps running while halted.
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
// SYST_CALIB value (parameter CALIB_VAL, default 0x80000000), per
// §B3.3.6: NOREF=1 (no reference clock implemented), SKEW=0 and
// TENMS=0 (no 10ms calibration value; "If this field is zero, the
// calibration value is not known").  SKEW is the neutral choice: no
// calibration value is provided to be exact or inexact.
//
// Bus protocol: same single-cycle slave contract as arm_uart/arm_sram
// (response registered one clock after the request).  The SCS
// registers are word accessible per spec; the bus delivers strb, but
// reads return the full 32-bit register regardless of strb, so
// sub-word accesses need no special handling.
//
// Reset: synchronous, active low, shared with the core reset (the
// slave is instantiated beside the core in each testbench).
// =============================================================================
`timescale 1ns / 1ps
`default_nettype none

module arm_scs #(
    parameter [31:0] CPUID_VAL = 32'h410F_1232,
    parameter [31:0] CALIB_VAL = 32'h8000_0000,
    parameter [23:0] RVR_RESET = 24'h0000_00,
    parameter [23:0] CVR_RESET = 24'h0000_00
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        req,
    input  wire [31:0] addr,
    input  wire        we,
    input  wire [31:0] wdata,
    input  wire [3:0]  strb,
    output reg  [31:0] rdata,
    output reg         rvalid,
    output reg         error,
    output reg         tick        // one-cycle count-to-zero request (TICKINT)
);

    localparam [11:0] OFF_CSR   = 12'h010;
    localparam [11:0] OFF_RVR   = 12'h014;
    localparam [11:0] OFF_CVR   = 12'h018;
    localparam [11:0] OFF_CALIB = 12'h01C;
    localparam [11:0] OFF_CPUID = 12'hD00;

    wire [11:0] off = addr[11:0];
    wire is_csr   = (off == OFF_CSR);
    wire is_rvr   = (off == OFF_RVR);
    wire is_cvr   = (off == OFF_CVR);
    wire is_calib = (off == OFF_CALIB);
    wire is_cpuid = (off == OFF_CPUID);
    wire implemented = is_csr | is_rvr | is_cvr | is_calib | is_cpuid;

    wire rd = req && !we;
    wire wr = req && we;

    // CSR keeps only the writable control bits; CLKSOURCE is forced to 1
    // (no external reference clock), COUNTFLAG lives in countflag_r.
    reg [1:0]  csr_ctl;       // {TICKINT, ENABLE}
    reg [23:0] rvr_r, cvr_r;
    reg        countflag_r;

    wire count_en = csr_ctl[0];                    // ENABLE (CLKSOURCE=1)
    wire to_zero  = count_en && (cvr_r == 24'd1);  // the 1 -> 0 edge

    always @(posedge clk) begin
        if (!rst_n) begin
            rvalid     <= 1'b0;
            error      <= 1'b0;
            rdata      <= 32'd0;
            tick       <= 1'b0;
            csr_ctl    <= 2'b00;
            rvr_r      <= RVR_RESET;
            cvr_r      <= CVR_RESET;
            countflag_r<= 1'b0;
        end else begin
            // ---- bus response ----
            rvalid <= req;
            error  <= req && !implemented;   // reserved: deterministic error
            case (1'b1)
                is_csr:   rdata <= {15'd0, countflag_r, 13'd0, 1'b1, csr_ctl};
                is_rvr:   rdata <= {8'd0, rvr_r};
                is_cvr:   rdata <= {8'd0, cvr_r};
                is_calib: rdata <= CALIB_VAL;
                is_cpuid: rdata <= CPUID_VAL;
                default:  rdata <= 32'd0;
            endcase

            // ---- counter: decrementing, wrap-on-zero ----
            if (count_en) begin
                if (cvr_r == 24'd0)
                    cvr_r <= rvr_r;                 // wrap: reload next edge
                else if (to_zero) begin
                    cvr_r      <= 24'd0;            // count transition to 0
                    countflag_r<= 1'b1;
                end else
                    cvr_r <= cvr_r - 24'd1;
            end
            tick <= to_zero && csr_ctl[1];          // pend request for NVIC

            // ---- register writes (override the count on the same edge) ----
            if (wr && is_rvr)
                rvr_r <= wdata[23:0];
            if (wr && is_cvr) begin
                cvr_r       <= 24'd0;               // clear-on-write (any value)
                countflag_r <= 1'b0;
            end
            if (wr && is_csr)
                csr_ctl <= wdata[1:0];              // CLKSOURCE not writable

            // ---- a software read of CSR clears COUNTFLAG ----
            if (rd && is_csr)
                countflag_r <= 1'b0;
        end
    end

    // Unused-port lint relief.
    wire _unused = &{1'b0, strb};

endmodule

`default_nettype wire