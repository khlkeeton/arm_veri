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
| `0xD00` | CPUID | RO | step 18 (phase 6a) |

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
| 6b | SysTick: CSR/RVR/CVR/CALIB at `0xE000E010`–`0xE000E01C` | §B3.3 |
| 6c/7 | ICTR/ACTLR, NVIC (ISER/ICER/ISPR/ICPR/IABR/IP), STIR | §B3.4 |
| 7 | SCB: ICSR, VTOR, AIRCR, SCR, CCR, SHPR*, SHCSR, CFSR/HFSR/DFSR/MMFAR/BFAR/AFSR | §B1.5, §B3.2 |
| — | Debug (Chapter C), PMSAv7/MPU, floating point | out of scope |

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

* `tb_bus` (check section 8): CPUID read, RO write ignored with read-back,
  unimplemented offsets (ICSR/SysTick/NVIC/reserved/STIR/window top) and
  system addresses outside the 4K window (edges included) all error.
* `tb_core` s77: CPUID read + RO write through the core's bus path (SVC
  halt proves the store was accepted); a load from an unimplemented SCS
  offset halts BUSERR.
* `sw/tests/cpuid.s`: end-to-end whole-word + per-field checks and the RO
  behaviour, reported through the UART PASS/FAIL marker protocol.
