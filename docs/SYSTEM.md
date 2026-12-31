# System-level implementation notes (phase 6+)

Implementation decisions for the system-level features of the ARMv7-M SoC
(DDI0403E.e Part B).  Complements [`SPEC_NOTES.md`](SPEC_NOTES.md) (spec
extraction) and [`ENCODINGS.md`](ENCODINGS.md) (instruction encodings).

## System Control Space (SCS) — §B3.2

The SCS is the 4KB register block at `0xE000E000`–`0xE000EFFF` (Private
Peripheral Bus, inside the §B3.1 system region).  `arm_bus` decodes the
whole window (`addr[31:12] == 0xE000E`) to the `arm_scs` slave; the rest
of the system region stays unmapped (bus error responder).

### Implemented registers

| Offset | Register | Access | Implemented in |
|--------|----------|--------|----------------|
| `0x004` | ICTR | RO | step 20 (phase 6c) |
| `0x008` | ACTLR | RW (RAZ/WI here) | step 20 (phase 6c) |
| `0x010` | SYST_CSR | RW | step 19 (phase 6b) |
| `0x014` | SYST_RVR | RW | step 19 (phase 6b) |
| `0x018` | SYST_CVR | RW (clear-on-write) | step 19 (phase 6b) |
| `0x01C` | SYST_CALIB | RO | step 19 (phase 6b) |
| `0x100` | NVIC_ISER0 | RW | step 20 (phase 6c) |
| `0x180` | NVIC_ICER0 | RW | step 20 (phase 6c) |
| `0x200` | NVIC_ISPR0 | RW | step 20 (phase 6c) |
| `0x280` | NVIC_ICPR0 | RW | step 20 (phase 6c) |
| `0x300` | NVIC_IABR0 | RO (always 0) | step 20 (phase 6c) |
| `0x400` | NVIC_IPR0–7 | RW | step 20 (phase 6c) |
| `0xD00` | CPUID | RO | step 18 (phase 6a) |
| `0xD04` | ICSR | RW | step 21 (phase 7a) |
| `0xD08` | VTOR | RW | step 21 (phase 7a) |
| `0xD0C` | AIRCR | RW | step 21 (phase 7a) |
| `0xD10` | SCR | RW | step 21 (phase 7a) |
| `0xD14` | CCR | RW | step 21 (phase 7a) |
| `0xD18` | SHPR1 | RW | step 21 (phase 7a) |
| `0xD1C` | SHPR2 | RW | step 21 (phase 7a) |
| `0xD20` | SHPR3 | RW | step 21 (phase 7a) |
| `0xD24` | SHCSR | RW | step 21 (phase 7a) |
| `0xD88` | CPACR | RW (RAZ/WI here) | step 21 (phase 7a) |
| `0xF00` | STIR | WO (reads 0) | step 20 (phase 6c) |
| `0xD28`–`0xD3C` | CFSR/HFSR/DFSR/MMFAR/BFAR/AFSR | — | phase 7b (fault model) / out of scope |

Every other offset inside the window returns a bus error: the spec leaves
accesses to reserved registers UNPREDICTABLE ("Instructions that are
reserved or that access reserved registers have UNPREDICTABLE behavior"),
and a deterministic error response is this SoC's choice — consistent with
the bus's error responder for unmapped accesses, and it turns
silently-wrong software into a visible BUSERR halt.  The implemented map
grows with the phases:

| Substep | Registers | Spec |
|---------|-----------|------|
| 6a (step 18) | CPUID | §B3.2.3 |
| 6b (step 19) | SysTick: CSR/RVR/CVR/CALIB at `0xE000E010`–`0xE000E01C` | §B3.3 |
| 6c (step 20) | ICTR/ACTLR, NVIC register file (ISER/ICER/ISPR/ICPR/IABR/IP), STIR | §B3.2.24–26, §B3.4 |
| 7a (step 21) | SCB control registers: ICSR, VTOR, AIRCR, SCR, CCR, SHPR1–3, SHCSR, CPACR | §B3.2.4–13, §B3.2.20 |
| 7b | Exception model: delivery, active state, SysTick pend from tick, vector fetch via VTOR, stacking; fault-status registers CFSR/HFSR/DFSR/MMFAR/BFAR/AFSR with their hardware set sources | §B1.5, §B3.2.14–19 |
| — | Debug (Chapter C), PMSAv7/MPU, floating point | out of scope |

### SysTick timer (§B3.3, step 19)

`rtl/arm_scs.v` implements the 24-bit clear-on-write, decrementing,
wrap-on-zero counter with the four registers of Table B3-7:

| Register | Behaviour |
|----------|-----------|
| SYST_CSR | bit[0] ENABLE, bit[1] TICKINT writable; bit[2] CLKSOURCE **forced to 1** (this SoC provides no external reference clock — CALIB.NOREF=1 — and §B3.3.6: "When this bit is 1, the CLKSOURCE bit of the SYST_CSR register is forced to 1 and cannot be cleared to 0"); bit[16] COUNTFLAG read-only; reserved bits RAZ. Reset `0x00000004`: Table B3-7 footnote a leaves bit[2] to the register description ("If no external clock is provided, this bit reads as 1") and resets all other bits to 0. |
| SYST_RVR | bits[23:0] reload value; bits[31:24] RAZ/WI. Reset `0` (Table B3-7 lists UNKNOWN; software must write RVR before enabling anyway, §B3.3.1 note). |
| SYST_CVR | bits[23:0] current value; bits[31:24] RAZ/WI. **Any write clears the counter to zero** (not a value write — §B3.3.4 usage constraints), also clearing COUNTFLAG; the counter then reloads RVR on the next timer clock. Reset `0` (UNKNOWN in Table B3-7). |
| SYST_CALIB | RO = `0x80000000`: NOREF=1 (no reference clock implemented), SKEW=0 and TENMS=0 (no 10ms calibration value — "If this field is zero, the calibration value is not known"; SKEW is the neutral choice since no value is provided to be exact or inexact). |

Counter semantics: when enabled it counts down from CVR; at zero it
reloads RVR on the next clock edge ("wrap"). COUNTFLAG is set by the
count transition from 1 to 0 and cleared by a software read of CSR and
by any write to CVR. RVR=0 disables counting independently of ENABLE:
the counter reloads zero and stays there, so no further count-to-zero
transitions occur. A write to CVR never pends the SysTick exception.
Debug note (§B3.3.1: the counter does not decrement in Debug state):
debug is out of scope and this SoC's core halts are simulation
end-points, not Debug state, so the counter keeps running while halted.

**tick output:** the slave emits a one-cycle `tick` pulse on each
count-to-zero transition while TICKINT=1. The *pending state* of the
SysTick exception belongs to the exception model (ICSR
PENDSTSET/PENDSTCLR, §B3.2.4 — phase 7); the slave only generates the
request event for the NVIC to latch, gated by TICKINT per §B3.3.3.

Reset: `rst_n` (synchronous, active low) is shared with the core reset
in every testbench; the SCS is the first stateful slave, so it is the
first to need it.

### NVIC register file + ICTR/ACTLR/STIR (§B3.4, §B3.2.24–26, step 20)

**ICTR** (`0x004`): RO, INTLINESNUM=0 → `32*(0+1) = 32` interrupt lines
(§B3.2.24), which is also what this SoC implements; bits[31:4] reserved
read as zero.

**ACTLR** (`0x008`): the spec's defined fields are all FP-extension
defaults (AHP/DN/FZ/RMode) or reserved, and the register's contents are
IMPLEMENTATION DEFINED.  This SoC implements no FP extension, so ACTLR
is **RAZ/WI**: reads as zero, writes accepted with no error and
ignored.

**NVIC register file** (§B3.4): 32 interrupt lines per ICTR — with
INTLINESNUM=0, Table B3-9 ("Implemented NVIC registers") implements
ISER0/ICER0/ISPR0/ICPR0/IABR0 and IPR0–7 only; every other NVIC offset
is reserved and errors.

| Block | Offset | Policy |
|-------|--------|--------|
| ISER0 | `0x100` | write-1-to-set enable; reads = current enable state |
| ICER0 | `0x180` | write-1-to-clear enable; reads = current enable state |
| ISPR0 | `0x200` | write-1-to-set pending; reads = current pending state |
| ICPR0 | `0x280` | write-1-to-clear pending; reads = current pending state |
| IABR0 | `0x300` | RO; the active state is set by exception entry → reads 0 until phase 7 |
| IPR0–7 | `0x400`–`0x41C` | 4 priority fields per register; this implementation provides **3 priority bits per field** (bits[7:5], priorities 0–7); bits[4:0] are IMPLEMENTATION DEFINED not implemented (RAZ/WI). Reset priority for every interrupt is 0 |

Access sizes: the NVIC registers are "byte, aligned halfword, and word
accessible" (§B3.4), so writes to ISER/ICER/ISPR/ICPR/IPR honour
`m_strb` lane-by-lane (each set/clear/priority operation applies only to
the lanes the strobes select).  The other SCS registers keep
whole-word semantics: the spec states no sub-word access model for
them, and this SoC's software only uses word accesses there.

**STIR** (`0xF00`, §B3.2.26): write-only — `wdata[8:0]` is the INTID
(exception number minus 16) and the write has the same effect as
setting the matching ISPR bit; INTID ≥ 32 (unimplemented lines) is
ignored ("applies to implemented external interrupts only").  STIR is
word-granular; reads return zero.

**Scope boundary:** this step implements the register *file* only.  The
*effects* of enable/pending — interrupt delivery, the active state
(IABR), and latching the SysTick `tick` event into the exception's
pending state — belong to the exception model and land in phase 7b.

### SCB control registers (§B3.2.4–13, §B3.2.20, step 21)

The System Control Block control registers, as implemented:

| Register | Behaviour |
|----------|-----------|
| ICSR | Pend bits are software-writable state: PENDSVSET[28]/PENDSTSET[26] set, PENDSVCLR[27]/PENDSTCLR[25] clear; a write that sets and clears the same exception is UNPREDICTABLE per spec — this design applies the set before the clear (**clear wins**).  NMIPENDSET[31] stores (writing 1 pends NMI; delivery lands with phase 7b).  ISRPENDING[22] reads the **live** OR of the NVIC pending state.  VECTACTIVE[8:0]/VECTPENDING[20:12]/RETTOBASE[11]/ISRPREEMPT[23] read 0: no exception is ever active or delivery-pending until phase 7b (ISRPREEMPT is a debug-halt concept — debug out of scope).  Word-granular. |
| VTOR | TBLOFF[31:7] read/write, bits[6:0] RAZ/WI; the full [31:7] range is implemented (the spec allows RAZ/WI-ing top bits to reduce the supported range — this SoC does not).  Reset 0 ("otherwise it resets to zero", §B3.2.5).  Vector fetch via VTOR lands with phase 7b.  Word-granular. |
| AIRCR | Writes honoured only with VECTKEY = `0x05FA` in bits[31:16] ("otherwise the write is ignored"); reads return VECTKEYSTAT `0xFA05`.  ENDIANNESS[15] reads 0 (little-endian only).  PRIGROUP[10:8] stored, reset `0b000` (consumed by phase 7b delivery logic).  SYSRESETREQ[2] write-only: a keyed write of 1 pulses the new `sysreset_req` output for **one cycle** — every testbench ANDs it into `rst_n`, so the write genuinely requests a local reset.  VECTCLRACTIVE[1]/VECTRESET[0] are UNPREDICTABLE outside Debug halt ("if the processor is not halted in Debug state") — this core is never in Debug state, so writes are ignored.  Word-granular. |
| SCR | SEVONPEND[4]/SLEEPDEEP[2]/SLEEPONEXIT[1] stored; rest RAZ/WI.  Sleep (WFI/WFE) is not implemented, so SLEEPDEEP is a plain stored hint (spec allows RAZ/WI when no deep sleep state exists; storing is the uniform choice).  Reset 0.  Word-granular. |
| CCR | Implemented RW bits: STKALIGN[9] (**reset 1** — "Arm recommends that this bit resets to 1"), BFHFNMIGN[8], DIV_0_TRP[4], UNALIGN_TRP[3], USERSETMPEND[1], NONBASETHRDENA[0] (mask `0x319`); the rest RAZ/WI.  BP/IC/DC are RAZ/WI: no branch predictor, no caches (spec-sanctioned).  USERSETMPEND stored although this SoC has no privilege levels (STIR unrestricted).  Reset `0x00000200`.  Word-granular. |
| SHPR1–3 | Priority byte fields; like the NVIC IPRs, **3 priority bits per field** (bits[7:5] of each byte, priorities 0–7; bits[4:0] RAZ/WI).  "Byte, aligned halfword, and word accessible" (§B3.2.10–12): writes honour `m_strb` lane-by-lane.  Reset 0 (priority 0 = highest). |
| SHCSR | Enable bits [18:16], pending bits [15:12], active bits [11:10, 8, 7, 3, 1:0] stored read/write (mask `0x7FD8B`, reset 0) — "software can write to the register to add or remove the pending or active state" (§B3.2.13).  Hardware set/clear by exception entry/exit lands with phase 7b.  Reserved RAZ/WI.  Word-granular. |
| CPACR | No coprocessor (no FP extension) → **RAZ/WI**: reads 0, writes accepted with no error and ignored. |

Field semantics consumed by the phase 7b exception model: STKALIGN
(entry stack alignment), DIV_0_TRP/UNALIGN_TRP (trap enables),
NONBASETHRDENA/BFHFNMIGN (return/fault policy), SHPR priorities +
AIRCR.PRIGROUP (grouping/preemption), SHCSR enables/pendings (fault
escalation), VTOR (vector fetch), ICSR pend bits (delivery).

**Deferred:** the fault-status registers CFSR/HFSR/DFSR/MMFAR/BFAR/AFSR
(`0xD28`–`0xD3C`) land with phase 7b — their bits need real fault
sources (bus errors, stacking faults) to be meaningful; until then the
offsets error.  DFSR is debug (out of scope).

### CPUID (§B3.2.3)

`CPUID` (parameter `CPUID_VAL` in `rtl/arm_scs.v`) reads as **`0x410F1232`**:

| Field | Bits | Value | Basis |
|-------|------|-------|-------|
| IMPLEMENTER | [31:24] | `0x41` | spec: "reads as 0x41 for a processor implemented by Arm"; this SoC implements the Armv7-M ISA and uses the conventional value |
| VARIANT | [23:20] | `0x0` | IMPLEMENTATION DEFINED (r0) |
| ARCHITECTURE | [19:16] | `0xF` | fixed by the architecture (§B4) |
| PARTNO | [15:4] | `0x123` | IMPLEMENTATION DEFINED; project-specific part number for this from-scratch core (no JEDEC assignment) |
| REVISION | [3:0] | `0x2` | IMPLEMENTATION DEFINED (r0p2) |

The distinct field values let the tests prove the field positions.  The
register is word-accessible and read-only per spec; the slave ignores
writes (no bus error) and returns the full word for any access size.

### Test coverage

* `tb_bus` (check sections 8, 9, 10 and 11): CPUID read, RO write
  ignored with read-back; unimplemented offsets (reserved/window top)
  and system addresses outside the 4K window (edges included) all
  error.  Section 9 exercises SysTick cycle-accurately: reset values,
  CSR/RVR/CVR field behaviour, the tick pulse width and TICKINT
  gating, COUNTFLAG set/read-clear, counter decrement (two reads two
  edges apart differ by exactly 2) and the RVR=0 hold.  Section 10
  exercises the NVIC register file: reset/RO state (ICTR, ACTLR
  RAZ/WI, ISER/ISPR/IABR/IPR, STIR reads), write-1-to-set/clear
  enable+pending with byte/halfword strobe lanes, STIR pends (and
  ignores INTID ≥ 32), ICPR clear-all, IPR priority-bit masking, and
  the reserved/unimplemented NVIC gaps erroring.  Section 11 exercises
  the SCB control registers: ICSR pend set/clear/both (clear wins),
  live ISRPENDING, NMIPENDSET store, VTOR TBLOFF/RAZ, AIRCR VECTKEY
  gating + VECTKEYSTAT + PRIGROUP, the SYSRESETREQ one-cycle pulse
  (unkeyed must not pulse; keyed resets the SCS — ISER0 cleared), and
  SCR/CCR/SHPR/SHCSR/CPACR field masking; the fault-status offsets
  error.
* `tb_core` s77/s78/s79/s80: CPUID, SysTick, NVIC and SCB register
  access through the core's bus path (SVC halt proves stores were
  accepted); a load from an unimplemented SCS offset halts BUSERR;
  s78c/s78d count the slave's tick pulses with TICKINT=1/=0; s80a-c
  cover the SCB reset/RO state and the ICSR/VTOR/AIRCR/SCR/CCR/SHPR/
  SHCSR/CPACR field behaviour.
* `sw/tests/cpuid.s`, `sw/tests/systick.s`, `sw/tests/nvic.s` and
  `sw/tests/scb.s`: end-to-end field and behaviour checks through the
  UART PASS/FAIL marker protocol, with bounded polling loops so every
  check is robust to cycle timing.
