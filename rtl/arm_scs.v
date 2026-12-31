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
//   * ICTR / ACTLR (§B3.2.24-25, offsets 0x004 / 0x008) — phase 6c.
//   * NVIC register file (§B3.4): ISER/ICER/ISPR/ICPR/IABR/IP for the
//     32 implemented interrupt lines, plus STIR (§B3.2.26) — phase 6c.
//     The *effects* of enable/pending (interrupt delivery, active
//     state, SysTick-exception pends from the tick event) belong to
//     the exception model and land in phase 7.
// The rest of the SCS — SCB/fault-status registers (§B3.2 / §B1.5,
// phase 7), debug (Chapter C, out of scope) — lands in later
// substeps.  Any other offset inside the window returns a bus error:
// the spec leaves accesses to reserved registers UNPREDICTABLE
// ("Instructions that are reserved or that access reserved registers
// have UNPREDICTABLE behavior"), and erroring is this SoC's
// deterministic choice — consistent with the arm_bus error responder
// for unmapped accesses, and it turns silently-wrong software into a
// visible BUSERR halt.  Unimplemented NVIC registers are reserved
// (§B3.4 "Implemented NVIC registers": ICTR.INTLINESNUM=0 implements
// ISER0/ICER0/ISPR0/ICPR0/IABR0 and IPR0-7 only), so they error too.
//
// Register map (offsets within 0xE000E000):
//   0x004  ICTR        RO   interrupt-controller type (INTLINESNUM=0)
//   0x008  ACTLR       RW   auxiliary control: RAZ/WI here (see below)
//   0x010  SYST_CSR    RW   control/status (reset 0x00000004, see below)
//   0x014  SYST_RVR    RW   reload value, bits[31:24] RAZ/WI
//   0x018  SYST_CVR    RW   current value; ANY write clears the counter
//   0x01C  SYST_CALIB  RO   calibration (NOREF/SKEW/TENMS)
//   0x100  NVIC_ISER0  RW   set-enable (write-1-to-set)
//   0x180  NVIC_ICER0  RW   clear-enable (write-1-to-clear)
//   0x200  NVIC_ISPR0  RW   set-pending (write-1-to-set)
//   0x280  NVIC_ICPR0  RW   clear-pending (write-1-to-clear)
//   0x300  NVIC_IABR0  RO   active bits (always 0 until phase 7)
//   0x400  NVIC_IPR0-7 RW   interrupt priorities (4 per register)
//   0xD00  CPUID       RO   implementation ID; writes ignored, no error
//   0xF00  STIR        WO   software-triggered interrupt; reads as 0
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
// ICTR / ACTLR / STIR (§B3.2.24-26):
//   * ICTR is RO with INTLINESNUM=0: 32*(0+1) = 32 interrupt lines,
//     matching the NVIC register file below; bits[31:4] reserved read
//     as zero.
//   * ACTLR's defined fields are all FP-extension defaults (AHP/DN/FZ/
//     RMode) or reserved, and the contents are IMPLEMENTATION
//     DEFINED; this SoC implements no FP extension, so ACTLR is
//     RAZ/WI: reads as zero, writes are accepted with no error and
//     ignored.
//   * STIR is write-only: wdata[8:0] = INTID (exception number minus
//     16); the write has the same effect as setting the matching ISPR
//     bit (§B3.2.26).  Writes with INTID >= 32 (unimplemented lines)
//     are ignored ("applies to implemented external interrupts
//     only").  STIR is word-granular; reads return zero.
//
// NVIC register file (§B3.4), 32 interrupt lines (ICTR.INTLINESNUM=0):
//   * ISER/ICER and ISPR/ICPR use the write-1-to-set / write-1-to-
//     clear policy; either register of a pair reads back the current
//     state.  IABR is RO; the active state is set by exception entry,
//     so it reads as zero until phase 7.
//   * IPR0-7: four 8-bit priority fields per register.  This
//     implementation provides 3 priority bits per field (bits[7:5],
//     priorities 0-7); the remaining bits[4:0] are IMPLEMENTATION
//     DEFINED not implemented and read as zero / ignore writes.
//     Reset priority for every interrupt is 0.
//   * Access sizes: the NVIC registers are "byte, aligned halfword,
//     and word accessible" (§B3.4), so writes to ISER/ICER/ISPR/ICPR/
//     IPR honour m_strb lane-by-lane.  (The SysTick/CPUID/ICTR/ACTLR/
//     STIR registers keep whole-word semantics: the spec states no
//     sub-word access model for them, and this SoC's software only
//     uses word accesses there.)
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
// (response registered one clock after the request).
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

    localparam [11:0] OFF_ICTR  = 12'h004;
    localparam [11:0] OFF_ACTLR = 12'h008;
    localparam [11:0] OFF_CSR   = 12'h010;
    localparam [11:0] OFF_RVR   = 12'h014;
    localparam [11:0] OFF_CVR   = 12'h018;
    localparam [11:0] OFF_CALIB = 12'h01C;
    localparam [11:0] OFF_CPUID = 12'hD00;
    localparam [11:0] OFF_STIR  = 12'hF00;

    // Implemented priority bits per IPR field (3 bits: priorities 0-7).
    localparam [31:0] PRI_MASK = 32'hE0E0_E0E0;

    wire [11:0] off = addr[11:0];
    wire [9:0]  wi  = off[11:2];          // word index within the page

    wire is_csr   = (off == OFF_CSR);
    wire is_rvr   = (off == OFF_RVR);
    wire is_cvr   = (off == OFF_CVR);
    wire is_calib = (off == OFF_CALIB);
    wire is_cpuid = (off == OFF_CPUID);
    wire is_ictr  = (off == OFF_ICTR);
    wire is_actlr = (off == OFF_ACTLR);
    wire is_stir  = (off == OFF_STIR);
    wire is_iser0 = (wi == 10'h040);      // 0x100
    wire is_icer0 = (wi == 10'h060);      // 0x180
    wire is_ispr0 = (wi == 10'h080);      // 0x200
    wire is_icpr0 = (wi == 10'h0A0);      // 0x280
    wire is_iabr0 = (wi == 10'h0C0);      // 0x300
    wire is_ipr   = (wi >= 10'h100) && (wi <= 10'h107);   // 0x400-0x41C

    wire implemented = is_csr | is_rvr | is_cvr | is_calib | is_ictr |
                       is_actlr | is_iser0 | is_icer0 | is_ispr0 |
                       is_icpr0 | is_iabr0 | is_ipr | is_cpuid | is_stir;

    wire rd = req && !we;
    wire wr = req && we;

    // Byte-lane mask from m_strb (NVIC registers are byte/halfword/
    // word accessible per §B3.4).
    wire [31:0] smask = (strb[0] ? 32'h0000_00FF : 32'd0) |
                        (strb[1] ? 32'h0000_FF00 : 32'd0) |
                        (strb[2] ? 32'h00FF_0000 : 32'd0) |
                        (strb[3] ? 32'hFF00_0000 : 32'd0);

    // CSR keeps only the writable control bits; CLKSOURCE is forced to 1
    // (no external reference clock), COUNTFLAG lives in countflag_r.
    reg [1:0]  csr_ctl;       // {TICKINT, ENABLE}
    reg [23:0] rvr_r, cvr_r;
    reg        countflag_r;

    // NVIC state: enable / pending per interrupt line, and the eight
    // IPR registers (four priority fields each).
    reg [31:0] enable_r, pend_r;
    reg [31:0] ipr_reg [0:7];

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
            enable_r   <= 32'd0;
            pend_r     <= 32'd0;
            begin : rst_ipr
                integer i;
                for (i = 0; i < 8; i = i + 1)
                    ipr_reg[i] <= 32'd0;
            end
        end else begin
            // ---- bus response ----
            rvalid <= req;
            error  <= req && !implemented;   // reserved: deterministic error
            case (1'b1)
                is_csr:   rdata <= {15'd0, countflag_r, 13'd0, 1'b1, csr_ctl};
                is_rvr:   rdata <= {8'd0, rvr_r};
                is_cvr:   rdata <= {8'd0, cvr_r};
                is_calib: rdata <= CALIB_VAL;
                is_ictr:  rdata <= 32'd0;                 // INTLINESNUM=0
                is_actlr: rdata <= 32'd0;                 // RAZ/WI
                is_iser0, is_icer0: rdata <= enable_r;
                is_ispr0, is_icpr0: rdata <= pend_r;
                is_iabr0: rdata <= 32'd0;                 // active: phase 7
                is_ipr:   rdata <= ipr_reg[wi - 10'h100];
                is_cpuid: rdata <= CPUID_VAL;
                is_stir:  rdata <= 32'd0;                 // WO: reads zero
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

            // ---- NVIC register file: write-1-to-set / write-1-to-clear,
            //      lane-masked by m_strb ----
            if (wr && is_iser0)
                enable_r <= enable_r | (wdata & smask);
            if (wr && is_icer0)
                enable_r <= enable_r & ~(wdata & smask);
            if (wr && is_ispr0)
                pend_r <= pend_r | (wdata & smask);
            if (wr && is_icpr0)
                pend_r <= pend_r & ~(wdata & smask);
            if (wr && is_ipr)
                ipr_reg[wi - 10'h100] <=
                    (ipr_reg[wi - 10'h100] & ~smask) |
                    (wdata & smask & PRI_MASK);
            // STIR: word-granular; INTID >= 32 ignored (unimplemented).
            if (wr && is_stir && (wdata[8:5] == 4'd0))
                pend_r <= pend_r | (32'd1 << wdata[8:0]);

            // ---- a software read of CSR clears COUNTFLAG ----
            if (rd && is_csr)
                countflag_r <= 1'b0;
        end
    end

endmodule

`default_nettype wire