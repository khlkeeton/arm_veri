# Spec notes — ARMv7-M Architecture Reference Manual (DDI0403E.e)

Working notes extracted from the specification (PDF: `DDI0403E_e_armv7m_arm.pdf`)
that drive this implementation. Section references are to the manual.

## 1. Programmers' model (§A2.3)

* 16 general-purpose registers R0–R15 (R13 = SP, R15 = PC). R16–R27 are not part
  of the application-level model (they exist only inside interrupt handlers as
  banked MSP/PSP usage per §B1.4).
* APSR flags: N, Z, C, V (§A2.3.1). Only these four flags exist; no others.
* Execution state: Thumb state only (T-bit in xPSR is always 1 for executed
  instructions; a zero T-bit in a loaded PC/branch target causes a fault).
* Data types and arithmetic (§A2.2):
  * `AddWithCarry(x, y, carry_in)`:
    `unsigned_sum = UInt(x)+UInt(y)+UInt(carry_in)`,
    `signed_sum = SInt(x)+SInt(y)+UInt(carry_in)`,
    `result = unsigned_sum<N-1:0>`,
    `carry_out = (UInt(result) != unsigned_sum)`,
    `overflow = (SInt(result) != signed_sum)`.
  * Subtraction uses `AddWithCarry(x, NOT(y), carry_in)`; with `carry_in='1'`
    this is `x-y` and `carry_out` is the *not-borrow* flag.
  * Shifts (§A2.2, §A7.4.2): `Shift_C(value, type, amount, carry_in)`:
    * `amount == 0` → `(value, carry_in)` (carry unchanged).
    * `LSL_C(x,n)` (n>0): `extended = x : Zeros(n)`; `result = extended<N-1:0>`;
      `carry = extended<N>`. ⇒ for n≥33 carry is 0; n==32 → carry = x[0].
    * `LSR_C(x,n)` (n>0): `extended = ZeroExtend(x, n+N)`;
      `result = extended<n+N-1:n>`; `carry = extended<n-1>`.
      ⇒ n≤31: carry = x[n-1]; n==32: carry = x[31]; n>32: carry = 0.
    * `ASR_C(x,n)` (n>0): `extended = SignExtend(x, n+N)`;
      `result = extended<n+N-1:n>`; `carry = extended<n-1>`.
      ⇒ n≤31: carry = x[n-1]; n≥32: carry = x[31], result = sign fill.
    * `ROR_C(x,n)` (n≠0): `m = n mod N`; `result = LSR(x,m) | LSL(x,N-m)`;
      `carry = result<N-1>`.
    * `RRX_C(x, carry_in)`: `result = carry_in : x<N-1:1>`; `carry = x<0>`.
  * Immediate shift decode (§A7.4.2 `DecodeImmShift`):
    * type `00` (LSL): n = imm5 (0..31)
    * type `01` (LSR): n = imm5==0 ? 32 : imm5
    * type `10` (ASR): n = imm5==0 ? 32 : imm5
    * type `11`: imm5==0 → RRX, else ROR n = imm5 (1..31)

## 2. Instruction set (§A4, §A5)

* Two encodings: 16-bit Thumb (§A5.2) and 32-bit Thumb-2 (§A5.3); a 32-bit
  instruction is recognised by bits[15:11] of the first halfword being
  `0b11101`, `0b11110` or `0b11111`.
* Condition encoding (§A7.3): `0000` EQ … `1110` LE, `1111` AL/always.
  `1111` in a 16-bit conditional branch is UNDEFINED (per §A5.2 notes).
* Instruction classes (§A4): branches, data-processing, status-register access,
  load/store, load/store multiple, miscellaneous (incl. `IT`, `IfThen` §A5.2),
  exception-generating (`SVC`, `BKPT`), coprocessor & floating-point
  (optional extension — out of scope here).
* `IT` blocks allow conditional execution of up to 4 following 16-bit
  instructions (§A5.2, IfThen_instrs).

## 3. Memory model (§A3)

* Little-endian by default (§A3.3); byte-invariant little-endian for halfwords
  and words.
* Alignment (§A3.2): byte accesses never fault; halfword/word accesses to
  non-halfword/word-aligned addresses raise an Alignment fault (UsageFault)
  unless SCR.ALP=1 or the access is to device memory with alignment
  permitted; LDRD/STRD, LDM/STM, PUSH/POP, LDREX/STREX, exclusive and
  load-exclusive pair accesses must be word-aligned (misalignment → fault).
* `LDREXD`/`STREXD` are **not supported** in Armv7-M (§A3.7 notes);
  `LDREXB/H`, `STREXB/H` exist.
* Memory types (§A3.5): Normal vs Device; this SoC implements a simple
  single-master interconnect where all accesses are ordered.

## 4. System address map (§B3.1, Table B3-1/B3-2)

| Region | Base | Notes |
|---|---|---|
| Code | `0x00000000`–`0x1FFFFFFF` | flash/ROM; vector table at base (or VTOR) |
| SRAM | `0x20000000`–`0x3FFFFFFF` | on-chip RAM |
| Peripheral | `0x40000000`–`0x5FFFFFFF` | on-chip peripherals (this SoC: debug UART) |
| System | `0xE0000000`–`0xFFFFFFFF` | PPB at +0x0 (SCS etc.), Vendor_SYS above |

* The first 1MB of the System region is the Private Peripheral Bus (PPB).
* PMSAv7/MPU (§B3.5) is optional; not implemented in this SoC (documented in
  README roadmap).

## 5. System Control Space (§B3.2)

SCB registers (Table B3-4, all word-accessible unless noted):

| Address | Register | Reset |
|---|---|---|
| `0xE000ED00` | CPUID | IMPLEMENTATION DEFINED |
| `0xE000ED04` | ICSR | `0x00000000` |
| `0xE000ED08` | VTOR | `0x00000000` |
| `0xE000ED0C` | AIRCR | bit[10:8] reset 0 |
| `0xE000ED10` | SCR | `0x00000000` |
| `0xE000ED14` | CCR | IMPLEMENTATION DEFINED |
| `0xE000ED18` | SHPR1 | `0x00000000` |
| `0xE000ED1C` | SHPR2 | `0x00000000` |
| `0xE000ED20` | SHPR3 | `0x00000000` |
| `0xE000ED24` | SHCSR | `0x00000000` |
| `0xE000ED28` | CFSR (MMFSR/BFSR/UFSR) | `0x00000000` |
| `0xE000ED2C` | HFSR | `0x00000000` |
| `0xE000ED30` | DFSR | `0x0000000C` (powerron) |
| `0xE000ED34` | MMFAR | UNKNOWN |
| `0xE000ED38` | BFAR | UNKNOWN |
| `0xE000ED3C` | AFSR | UNKNOWN / IMPDEF |
| `0xE000ED88` | CPACR | UNKNOWN |
| `0xE000EDF0`–`0xEEFC` | debug regs | (out of scope) |
| `0xE000EF00` | STIR | WO |
| `0xE000EFD0`–`0xEFFC` | PID/CID | RO |

Non-SCB (§B3.2, Table B3-6):

| Address | Register | Reset |
|---|---|---|
| `0xE000E000` | Reserved (ICTR baseline) | `0x00000000` |
| `0xE000E004` | ICTR | IMPDEF |
| `0xE000E008` | ACTLR | IMPDEF |

ICTR (§B3.2.24, implemented step 20): RO, INTLINESNUM bits[3:0]; total
interrupt lines = 32*(INTLINESNUM+1).  This SoC: INTLINESNUM=0 → 32
lines.  ACTLR (§B3.2.25): contents IMPDEF; the spec's defined fields are
FP-extension defaults (AHP/DN/FZ/RMode) or reserved — with no FP
extension this SoC makes it RAZ/WI.  STIR (§B3.2.26, `0xE000EF00`): WO,
wdata[8:0]=INTID (exception number − 16), same effect as setting the
matching ISPR bit; unimplemented INTIDs ignored.

SCB control registers (§B3.2.4–13 + §B3.2.20, implemented step 21,
phase 7a):

* ICSR: PENDSVSET/PENDSTSET set, PENDSVCLR/PENDSTCLR clear; set+clr in
  one write is UNPREDICTABLE — this design: clear wins (set applied
  before clear).  NMIPENDSET stores.  ISRPENDING = live OR of the NVIC
  pending state.  VECTACTIVE/VECTPENDING/RETTOBASE/ISRPREEMPT read 0
  until the exception model (phase 7b).
* VTOR: TBLOFF[31:7] RW, bits[6:0] RAZ/WI, reset 0; full [31:7] range
  implemented (spec allows RAZ/WI-ing top bits — not done here).
* AIRCR: keyed writes only (VECTKEY 0x05FA, else ignored); reads return
  VECTKEYSTAT 0xFA05; ENDIANNESS reads 0 (little-endian only);
  PRIGROUP[10:8] RW reset 0; SYSRESETREQ[2] WO → one-cycle
  sysreset_req pulse (testbenches gate rst_n with it — a real local
  reset); VECTCLRACTIVE/VECTRESET UNPREDICTABLE outside Debug halt →
  ignored (never in Debug state here).
* SCR: SEVONPEND[4]/SLEEPDEEP[2]/SLEEPONEXIT[1] stored, rest RAZ/WI
  (sleep not implemented; SLEEPDEEP is a stored hint).
* CCR: RW bits STKALIGN[9] (reset 1, Arm recommendation),
  BFHFNMIGN[8], DIV_0_TRP[4], UNALIGN_TRP[3], USERSETMPEND[1],
  NONBASETHRDENA[0] (mask 0x319, reset 0x200); BP/IC/DC RAZ/WI (no
  predictor/caches).
* SHPR1–3: 3 priority bits per field (bits[7:5] of each byte, as the
  NVIC IPRs); byte/halfword/word accessible → strobe lanes; reset 0.
* SHCSR: enables [18:16], pendings [15:12], actives [11:10,8,7,3,1:0]
  stored RW (mask 0x7FD8B, reset 0); hardware updates land with 7b.
* CPACR: RAZ/WI (no coprocessor).
* Deferred to phase 7b (with the fault model): CFSR/HFSR/DFSR/MMFAR/
  BFAR/AFSR at `0xE000ED28`–`0xE000ED3C` — error until then.

## 6. SysTick (§B3.3)

| Address | Register |
|---|---|
| `0xE000E010` | SYST_CSR (control & status) |
| `0xE000E014` | SYST_RVR (reload) |
| `0xE000E018` | SYST_CVR (current) |
| `0xE000E01C` | SYST_CALIB (calibration, IMPDEF) |

Operational facts (§B3.3.1/B3.3.3–B3.3.6), as implemented in step 19:

* 24-bit clear-on-write, decrementing, wrap-on-zero counter; enabled
  counts down from CVR, reloads RVR on the next clock edge at zero.
* SYST_CVR: ANY write clears the counter to zero (and COUNTFLAG); it is
  not a value write.  Reading returns the sampled counter value.
* COUNTFLAG: set by the count transition 1→0; cleared by a software
  read of CSR and by any write to CVR; read-only.  A CVR write never
  pends the SysTick exception.
* CSR bit[2] CLKSOURCE: forced to 1 when no external reference clock is
  provided (CALIB.NOREF=1) and ignores writes; CSR reset is therefore
  `0x00000004` (Table B3-7 note a: bit[2] per register description,
  "all other bits reset to 0").  RVR/CVR resets are UNKNOWN in
  Table B3-7 (this design: 0).
* RVR=0 disables counting independently of ENABLE: the counter holds
  zero after the wrap (no further count-to-zero transitions).
* CALIB: NOREF[31], SKEW[30], TENMS[23:0] ("if zero, calibration value
  not known").  This SoC: `0x80000000` (NOREF=1, SKEW=0, TENMS=0).
* The SysTick exception *pending state* lives in the exception model
  (ICSR PENDSTSET[26]/PENDSTCLR[25], §B3.2.4 — phase 7); the timer
  slave only emits a count-to-zero request event (gated by TICKINT).
* Counter does not decrement in Debug state (out of scope here; this
  SoC's core halts are simulation end-points, not Debug state).

## 7. NVIC (§B3.4)

| Address | Register |
|---|---|
| `0xE000E100`–`0xE000E11C` | NVIC_ISER0–15 (set-enable) |
| `0xE000E180`–`0xE000E19C` | NVIC_ICER0–15 (clear-enable) |
| `0xE000E200`–`0xE000E21C` | NVIC_ISPR0–15 (set-pending) |
| `0xE000E280`–`0xE000E29C` | NVIC_ICPR0–15 (clear-pending) |
| `0xE000E300`–`0xE000E31C` | NVIC_IABR0–15 (active) |
| `0xE000E400`–`0xE000E7DC` | NVIC_IP0–59 (priority bytes) |

Number of IRQs implemented by this SoC: 32 (ICTR.INTLINE = 0, IMPDEF).

Facts pinned from the spec, as implemented in step 20 (phase 6c):

* Registers are "byte, aligned halfword, and word accessible" (§B3.4);
  ISER/ICER/ISPR/ICPR/IPR writes honour the strobe lanes.
* ISER/ICPR/ISPR/ICPR use write-1-to-set / write-1-to-clear; either
  register of a pair reads back the current state.
* With INTLINESNUM=0, Table B3-9 ("Implemented NVIC registers", §B3.4)
  implements ISER0/ICER0/ISPR0/ICPR0/IABR0 and IPR0–7 only — every
  other NVIC offset is reserved (this SoC: bus error).
* IPR: four priority fields per register; the number of implemented
  priority bits per field is IMPDEF.  This SoC: 3 bits (bits[7:5]).
* The active (IABR) state is set by exception entry → reads 0 until
  the exception model lands (phase 7).

## 8. Exception model (§B1.5)

* Exception numbers: 1 Reset, 2 NMI, 3 HardFault, 4 MemManage, 5 BusFault,
  6 UsageFault, then SVC (negative numbers in IPSR: -1 SVC … -14? — see
  §B1.5.2 table: SVC=-1? Actually IPSR holds the exception *number*; SVC is
  1..? — the manual numbers system exceptions: Reset 1, NMI 2, HardFault 3,
  MemManage 4, BusFault 5, UsageFault 6, SVCall 7? (to be confirmed against
  §B1.5.2 when implementing), PendSV, SysTick; external IRQs ≥ 16.
* Vector table: entries are 32-bit addresses with bit[0]=1 (Thumb state);
  reset handler is entry 1 (`0x00000004`), initial MSP is entry 0.
* Exception entry hardware-stacks 8 words: R0–R3, R12, LR, PC (return address),
  xPSR (§B1.5.3). Stacking uses the active stack (MSP/PSP per CONTROL.SPSEL and
  exception's use of process stack).
* Priorities: configurable priority (SHPR) for synchronous exceptions and
  IRQs; NMI priority is fixed -2; HardFault -1; reset 0? (see §B1.5.4 —
  to be confirmed at implementation time). Lower numerical value = higher
  priority. Preemption per §B1.5.5; tail-chaining per §B1.5.6.
* Fault escalation (§B1.5.10 / §B3.2.14–B3.2.18): configurable faults
  (MemManage/BusFault/UsageFault) can be disabled → escalate to HardFault;
  HFSR records forced/hard faults; CFSR records the cause.
* `AIRCR` (§B3.2.5): SYSRESETREQ (bit 2) requests external reset;
  VECTKEY (bits[15:8]) must be `0x05FA` for writes to take effect;
  ENDIANNESS (bit 7) selects data endianness (this SoC: little-endian only).
* `SCR` (§B3.2.6): SLEEPONEXIT, Sleep-on-pending flags.
* `CCR` (§B3.2.7): STKALIGN, UNALIGN_TRP, DIV_TRP_CNTR? (implementation
  choices documented at implementation time).

## 9. CPUID scheme (§B4)

* CPUID (§B3.2.3): PARTNO bits[15:4], IMPLEMENTER bits[31:24]. Implemented
  (step 18): `CPUID = 0x410F1232` — IMPLEMENTER `0x41` (Arm, per spec),
  VARIANT `0`, ARCHITECTURE `0xF` (fixed), PARTNO `0x123` (project-specific),
  REVISION `2`; see `rtl/arm_scs.v` and `docs/SYSTEM.md`.
* ID registers at `0xE000ED40`–`0xE000ED7C` (MMFR0–4? / ISAR0–9 etc.):
  to be implemented in the CPUID phase with values matching the features
  actually implemented (ISA: Thumb + Thumb-2; no FP; etc.).

## 10. System instructions (§B5)

* `MRS`/`MSR` access APSR, IPSR, EPSR, xPSR, MSP, PSP, PRIMASK, BASEPRI,
  FAULTMASK, CONTROL, and IMPDEF registers (§B5.2).
* Hint instructions (§A7.6): NOP, YIELD, WFI, WFE, SEV, DMB, DSB, ISB —
  memory hints PLD/PLI (no-op behaviour permitted).
* Exception-generating: `SVC` (immediate, §A4.9), `BKPT` (§A4.9),
  `SMC` is UNDEFINED in Armv7-M? (to confirm), `UDF` causes UsageFault.