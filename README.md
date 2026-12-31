# ARMv7-M SoC — Verilog Implementation & Verification

A from-scratch implementation of an **ARMv7-M (Cortex-M3-class) microcontroller SoC** in
Verilog, developed against the *Armv7-M Architecture Reference Manual*
(**ARM DDI0403E.e**, the attached spec sheet). The project is structured so that every
commit adds verified functionality: each step ships with testbenches / software tests,
keeps the full regression suite green, and is exercised by GitHub Actions.

## Spec reference

| Item | Value |
|---|---|
| Document | Armv7-M Architecture Reference Manual, ARM DDI0403E.e |
| Source | `DDI0403E_e_armv7m_arm.pdf` (858 pages) |
| Scope | Part A (application level: programers' model, memory model, instruction set), Part B (system level: exception model, address map, SCS/NVIC/SysTick, CPUID, system instructions). Part C (debug) and the optional Floating-point Extension (A2.5/A6) are **out of scope** for this implementation and tracked in the roadmap below. |

Key architectural facts extracted from the spec and used by this design are summarised in
[`docs/SPEC_NOTES.md`](docs/SPEC_NOTES.md). The 16-bit Thumb instruction encodings
cross-checked against both the spec and the GNU assembler are tabulated in
[`docs/ENCODINGS.md`](docs/ENCODINGS.md) (reproduce the byte dump with
`scripts/enc_probe.sh`). System-level implementation decisions (SCS register map,
CPUID value, unimplemented-offset policy, phase roadmap) are recorded in
[`docs/SYSTEM.md`](docs/SYSTEM.md).

## Target architecture (implemented SoC)

```
                        ┌────────────────────────────────────────────┐
                        │                arm_soc (top)              │
                        │                                            │
  clock/reset ─────────►│  ┌───────────┐         ┌────────────────┐  │
                        │  │ arm_core  │◄───────►│  arm_bus       │  │
                        │  │ (ARMv7-M  │ instr/  │  address decode│  │
                        │  │  CPU)     │ data    └──┬──┬──┬──┬──┬─┘  │
                        │  └───────────┘         ROM  SRAM UART SCS* │
                        └────────────────────────────────────────────┘
                                             * SCS/NVIC/SysTick: phase 6
```

Implemented memory system (phase 2; SCS added in phase 6):

* `arm_rom` — 256K flash model at `0x00000000`, `$readmemh`-initialized,
  single-cycle synchronous reads, writes rejected with an error response.
* `arm_sram` — 64K SRAM at `0x20000000` with AHB-style byte strobes.
* `arm_uart` — debug UART at `0x40000000` (write emits a character observed
  by the testbench; used by software tests for traceable output).
* `arm_scs` — System Control Space at `0xE000E000` (§B3.2); phases
  6a/6b/6c/7a implement the CPUID register, the SysTick timer
  (CSR/RVR/CVR/CALIB), the NVIC register file (ICTR/ACTLR,
  ISER/ICER/ISPR/ICPR/IABR/IPR, STIR) and the SCB control registers
  (ICSR/VTOR/AIRCR/SCR/CCR/SHPR/SHCSR/CPACR) — see
  [`docs/SYSTEM.md`](docs/SYSTEM.md).
* `arm_bus` — region decoder per §B3.1 with a built-in error responder for
  unmapped accesses (which the core later escalates to a BusFault, §B1.5.10).

* **Memory map** (spec §B3.1, Table B3-1):
  * `0x0000_0000` Code region — flash/ROM with the vector table at `0x0000_0000`
  * `0x2000_0000` SRAM region
  * `0x4000_0000` On-chip peripheral space (a memory-mapped debug UART is provided)
  * `0xE000_E000` System Control Space (SCS): SysTick, NVIC, SCB — spec §B3.2–B3.4
* **CPU**: ARMv7-M application-level programmers' model (§A2.3): R0–R15, APSR
  (N/Z/C/V), exception model with hardware stacking (§B1.5), Thumb (16-bit) and
  Thumb-2 (32-bit) instruction encodings (§A5).

## Repository layout

```
rtl/        Verilog sources (design units, one module per file)
tb/         Testbenches (unit testbenches + SoC-level program testbench)
sw/         Software test programs (ARM assembly) and their build output
sw/tests/   .s test sources            sw/build/   generated images (git-ignored)
scripts/    Regression runner, software build helpers, test manifest
docs/       Spec notes and design documentation
build/      Simulation build output (git-ignored)
```

## Requirements

* **Icarus Verilog** (`iverilog`, `vvp`) — simulator
* **GNU Arm Embedded Toolchain** (`arm-none-eabi-as/ld/objcopy`) — assembles the
  software tests. Detected on `PATH`, or via `$ARM_NONE_EABI_BIN`, or the default
  location `~/tools/arm/arm-gnu-toolchain-*` (downloaded tooling is never committed;
  see `.gitignore`).
* **Python 3** — binary-to-`$readmemh` conversion helper
* **GTKWave** (optional) — for viewing waveforms dumped by testbenches

## Running the tests

```sh
make test          # full regression (unit tests + software tests)
make sw            # rebuild software test images only
make clean         # remove build artifacts

# single test (handy during development):
TEST_FILTER=alu ./scripts/run_tests.sh

# run everything inside Docker (reproducible environment):
docker build -t armv7m-soc .
docker run --rm armv7m-soc
```

The regression runner (`scripts/run_tests.sh`) executes every test declared in
`scripts/tests.list`, prints a per-test PASS/FAIL summary and exits non-zero if any
test fails — the same script is used locally and in CI.

Software (`S|`) tests are Thumb programs assembled with the Arm toolchain and loaded
into the SoC ROM by `tb/tb_soc.v` (16-bit for phases 3–4; `coverage32` adds the first
32-bit Thumb-2 cases in phase 5). Each test signals its
result by printing four bytes — `PASS` or `FAIL` — to the debug UART at
`0x4000_0000`; the harness ends the simulation on the fourth byte. An early
core halt (any cause), a missing marker, or the cycle cap (4 000 000 cycles)
counts as a failure.

## Continuous integration

`.github/workflows/regression.yml` runs the full regression suite on every push and
pull request (Icarus Verilog + Arm toolchain installed on the runner). Waveform and
log artifacts are uploaded when a test fails.

## Development workflow

1. Implement/extend a feature in `rtl/` (or add a software test in `sw/tests/`).
2. Register the test in `scripts/tests.list`.
3. `make test` — the **entire** suite must pass before committing.
4. Update this README (status table below) and commit.
5. After pushing, verify **both** the local regression and the GitHub Actions
   `regression` workflow result before moving on to the next step. The workflow
   status/conclusion is public via the GitHub API
   (`/repos/khlkeeton/arm_veri/actions/runs`); failed runs additionally emit
   `::error::` annotations with log tails and upload the `build/logs/` artifact.

## Implementation status

| Phase | Feature | Spec ref | Status |
|---|---|---|---|
| 0 | Project scaffolding, regression harness, CI | — | ✅ done |
| 1 | Barrel shifter + ALU datapath primitives | A2.2, A7.4 | ✅ done |
| 2 | SoC bus, ROM/SRAM/UART memory system | B3.1 | ✅ done |
| 3 | CPU core: fetch/decode/execute, 16-bit Thumb subset | A4, A5.2 | ✅ done |
| 4 | Full 16-bit Thumb instruction set | A5.2, A7 | ✅ done |
| 5 | 32-bit Thumb-2 instruction set | A5.3, A7 | ✅ done |
| 6 | System level: SCS registers, SysTick, NVIC | B3.2–B3.4 | 🚧 in progress |
| 7 | Exception model: vectors, stacking, priorities, faults | B1.5, B3 | planned |
| 8 | System instructions (MRS/MSR, hints, SVC/BKPT), CPUID | B4, B5 | planned |
| 9 | Integration: full demo program, waveforms, docs | — | planned |

Out of scope (optional per spec): Floating-point extension (A2.5, Chapter A6),
PMSAv7/MPU (B3.5), CoreSight debug (Chapter C1). These are noted in the roadmap but
not required for a baseline ARMv7-M implementation.

## License / attribution

This is an independent educational implementation. "ARM" and "Cortex" are trademarks
of Arm Ltd. The specification is referenced for conformance only; no Arm code is
derived from the manual.