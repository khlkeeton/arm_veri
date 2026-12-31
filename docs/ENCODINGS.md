# Verified Thumb Encodings (Phases 3–5 reference)

Ground truth for the `arm_core` decoder. Every encoding below was cross-checked
two ways:

1. **Spec** — DDI0403E.e (Armv7-M) §A5.2 Tables A5-1..A5-8 and the §A7.7
   per-instruction "Encoding T1/T2" diagrams.
2. **Assembler** — `arm-none-eabi-as -mcpu=cortex-m3 -mthumb -EL` + `objdump -d`
   (GNU Toolchain 13.2.Rel1). `scripts/enc_probe.sh` reproduces the byte dump.

Where the two disagree, the assembler bytes win (they are what the software
tests actually execute). Bit numbering is `[15:0]`, MSB first.

## PC convention (critical)

In Thumb state an instruction that reads PC as an operand sees
**`PC_read = epc + 4`**, where `epc` is the address of the instruction being
executed. Verified against the assembler:

- `b` at `0xc6` (`e001`, imm11=1) targets `0xcc`: `(0xc6+4) + SignExtend(1:'0')`
  = `0xca + 2` = `0xcc`. ✓
- `ldr r2,[pc,#8]` at `0xa6` (`4a02`) reads `0xb0`:
  `Align(0xa6+4,4) + 8` = `Align(0xaa,4)+8` = `0xa8+8` = `0xb0`. ✓

So: branches use base `epc+4`; PC-relative loads use base `Align(epc+4,4)`.

## Bus lane conventions (SoC integration)

The SoC bus is word-wide with byte lanes (see `rtl/arm_bus.v` §A3.3). Two rules
keep halfword/byte accesses correct — both were regressions found by the S-tests:

1. **Fetch:** the ROM/SRAM always return the *whole word* containing `m_addr`.
   A halfword fetch at an odd halfword address (`m_addr[1] == 1`) must be taken
   from **`m_rdata[31:16]`**, not `[15:0]` (core state `S_FETCH_W`).
2. **Store:** `m_wdata` must be presented on the lanes selected by `m_strb` —
   a byte store to lane L drives `m_wdata[8*L +: 8]`, and a halfword store at
   `m_addr[1] == 1` drives `m_wdata[31:16]`. The core steers the register data
   accordingly in `S_STR_REQ`.

## Group 00xx — shift / add / sub / mov / cmp  (Table A5-2)

`bits[15:14]=00`, `opcode=bits[13:9]`. Field notes: `imm5=[10:6]`, `Rm=[5:3]`,
`Rd/Rn=[2:0]` unless stated.

| opcode (bits[13:9]) | Instruction      | Encoding                          | Operation |
|---------------------|------------------|-----------------------------------|-----------|
| `00000`             | LSL (imm)        | `00000 imm5 Rm Rd`                | Rd = Rm << imm5 |
| `00000`+`imm5=00000`| MOV (reg) T2     | `0000000000 Rm[5:3] Rd[2:0]`      | Rd = Rm (MOVS: N/Z only) |
| `00001`             | LSR (imm)        | `00001 imm5 Rm Rd`                | Rd = LSR(Rm, imm5) |
| `00010`             | ASR (imm)        | `00010 imm5 Rm Rd`                | Rd = ASR(Rm, imm5) |
| `0001100`           | ADD (reg) T1     | `0001100 Rm Rn Rd` ([8:6]=Rm)     | Rd = Rn + Rm |
| `0001101`           | SUB (reg) T1     | `0001101 Rm Rn Rd`                | Rd = Rn - Rm |
| `0001110`           | ADD (imm3) T1    | `0001110 imm3 Rn Rd` ([8:6]=imm3) | Rd = Rn + imm3 |
| `0001111`           | SUB (imm3) T1    | `0001111 imm3 Rn Rd`              | Rd = Rn - imm3 |
| `00100`             | MOV (imm) T1     | `00100 Rd[10:8] imm8[7:0]`        | Rd = ZeroExtend(imm8) |
| `00101`             | CMP (imm) T1     | `00101 Rn[10:8] imm8[7:0]`        | flags = Rn - imm8 |
| `00110`             | ADD (imm8) T2    | `00110 Rdn[10:8] imm8[7:0]`       | Rdn = Rdn + imm8 (Rd==Rn) |
| `00111`             | SUB (imm8) T2    | `00111 Rdn[10:8] imm8[7:0]`       | Rdn = Rdn - imm8 (Rd==Rn) |

All "outside IT block" forms set flags (`setflags = !InITBlock()`); inside an IT
block they do not (except CMP/CMN/TST which always set flags).

**Register-field widths (decoder trap):** every form in this table has **3-bit**
`Rd`/`Rn`/`Rm` fields — they address r0–r7 only and can *never* encode PC or SP.
In particular MOV (reg) T2 (`0000000000` form, inside the LSL-imm space) is
UNPREDICTABLE inside an IT block (the core turns this into a UNDEF halt), and
`movs r7, #imm`-style instructions must *not* be treated as PC writes. Only the
high-register group below (0x44xx/0x46xx) has a 4-bit destination `d =
{bit7, Rd[2:0]}`, and only MOV (reg) T1 there permits `d == 15` (PC).

## Group 010000 — data processing (register)  (Table A5-3)

`bits[15:10]=010000`, `opcode=bits[9:6]`, `Rm=[5:3]`, `Rdn/Rd/Rn=[2:0]`.

| op (bits[9:6]) | Instruction   | Destination | Operation |
|----------------|---------------|-------------|-----------|
| `0000` | AND (reg) | Rdn | Rdn = Rdn & Rm |
| `0001` | EOR (reg) | Rdn | Rdn = Rdn ^ Rm |
| `0010` | LSL (reg) | Rdn | Rdn = Rdn << Rm (Rd==Rn) |
| `0011` | LSR (reg) | Rdn | Rdn = LSR(Rdn, Rm) |
| `0100` | ASR (reg) | Rdn | Rdn = ASR(Rdn, Rm) |
| `0101` | ADC       | Rdn | Rdn = Rdn + Rm + C |
| `0110` | SBC       | Rdn | Rdn = Rdn - Rm - (NOT C) |
| `0111` | ROR (reg) | Rdn | Rdn = ROR(Rdn, Rm) |
| `1000` | TST       | (flags)    | flags = Rn & Rm (Rn=[2:0], Rm=[5:3]) |
| `1001` | RSB (imm #0) | Rd=[2:0] | Rd = 0 - Rn (Rn=[5:3]) |
| `1010` | CMP (reg) | (flags)    | flags = Rn - Rm |
| `1011` | CMN       | (flags)    | flags = Rn + Rm |
| `1100` | ORR (reg) | Rdn | Rdn = Rdn \| Rm |
| `1101` | MUL       | Rdm=[2:0]  | Rdm = Rdm * Rn (Rn=[5:3], Rd==Rm) |
| `1110` | BIC (reg) | Rdn | Rdn = Rdn & ~Rm |
| `1111` | MVN (reg) | Rd=[2:0]   | Rd = ~Rm (Rm=[5:3]) |

`setflags = !InITBlock()` for the destination-writing forms (except MUL which is
`MULS` outside IT). TST/CMP/CMN always set flags.

## Group 010001 — special data / high-register / branch-exchange  (Table A5-4)

`bits[15:10]=010001`. **Field layout verified against the assembler** (note the
non-obvious register-field positions):

- `bits[9:8]=00` → **ADD (reg) T2**: `01000100 DN Rm[6:3] Rdn[2:0]`,
  d = n = {DN, Rdn}, m = Rm. (no flags) — `add r8,r9` = `0x44c8`.
  **UNDEF corners** (phase 4 audit): `d == 15 && m == 15` (`0x44FF`,
  "add pc,pc") is UNPREDICTABLE → the core halts with UNDEF. `d == 15` with
  `m != 15` is a plain branch (ALUWritePC = BranchWritePC in Armv7-M: no
  interworking check) and must be the last instruction of an IT block.
- `bits[9:8]=01`, `bit7=0` → **CMP (reg) T2**: `01000101 N Rm[6:3] Rn[2:0]`,
  n = {N, Rn}, m = Rm. (flags)
  **UNDEF corners** (phase 4 audit): n < 8 && m < 8 (`0x4500`–`0x453F` —
  T1's job), n == 15, or m == 15 → UNDEF halt. Verified: `cmp r8,r9`
  (`0x45C8`) is the cheapest valid form (one high operand).
- `bits[9:8]=10` → **MOV (reg) T1**: `01000110 D Rm[6:3] Rd[2:0]`,
  d = {D, Rd}, m = Rm. (no flags) — `mov r0,r1`=`0x4608`, `mov r8,r9`=`0x46c8`,
  `mov pc,r0`=`0x4687`. This is the *only* MOV encoding that permits a PC
  destination (spec: "If <Rd> is the PC, then only encoding T1 is permitted");
  `d == 15` triggers ALUWritePC, and is UNDEF in a non-last IT slot.
- `bits[9:7]=110` → **BX**: `01000111 0 Rm[6:3] 000`, m = Rm. — `bx r0`=`0x4700`,
  `bx r7`=`0x4738`, `bx lr`=`0x4770`. Equivalent: `0x4700 | (Rm<<3)`.
- `bits[9:7]=111` → **BLX (reg)**: `01000111 1 Rm[6:3] 000`. — `blx r0`=`0x4780`,
  `blx lr`=`0x47f0`. Equivalent: `0x4780 | (Rm<<3)`. Per the spec Operation:
  `next_instr_addr = PC - 2` with the Thumb PC-read convention `PC = epc+4`, so
  BLX sets `LR = (epc+2)<31:1> : '1'` (= `(epc+2)|1`, the address of the
  instruction *after* the BLX with the Thumb bit set), then BXWritePC(Rm).
  Rm==15 or a non-last IT slot is UNPREDICTABLE (core: UNDEF).
- `bits[9:6]=0100`, `0110`, `0111` → UNPREDICTABLE / reserved.

**Gotcha:** for BX/BLX the Rm field is **4 bits at [6:3]** (not 3) — that is how
`bx lr` (Rm=14) encodes. The high-register ADD/CMP/MOV use Rm=[6:3] (4-bit) and
destination = {bit7, [2:0]}.

## Load / store single  (Tables A5-5..A5-8)

| Instruction | Encoding | Notes |
|-------------|----------|-------|
| STR (imm) word  | `01100 imm5[10:6] Rn[5:3] Rt[2:0]` | addr=Rn+ZeroExtend(imm5:'00') |
| LDR (imm) word  | `01101 imm5 Rn Rt` | addr=Rn+ZeroExtend(imm5:'00') |
| STRB (imm)      | `01110 imm5 Rn Rt` | addr=Rn+ZeroExtend(imm5) |
| LDRB (imm)      | `01111 imm5 Rn Rt` | addr=Rn+ZeroExtend(imm5) |
| STR (imm) SP    | `10010 Rt[10:8] imm8[7:0]` | n=13, addr=SP+ZeroExtend(imm8:'00') |
| LDR (imm) SP    | `10011 Rt imm8` | n=13, addr=SP+ZeroExtend(imm8:'00') |
| STRH (imm)      | `10000 imm5 Rn Rt` | addr=Rn+ZeroExtend(imm5:'0') |
| LDRH (imm)      | `10001 imm5 Rn Rt` | addr=Rn+ZeroExtend(imm5:'0') |
| LDR (literal)   | `01001 Rt[10:8] imm8[7:0]` | addr=Align(epc+4,4)+ZeroExtend(imm8:'00'); range 0..1020 bytes, pool 4-aligned. **Not** imm5 — verified `0x4801`→+4, `0x4803`→+12, `0x4F36`→+216. The 32-bit literal form (`0xF8DF` group) is decoded in phase 5 (see "LDR (literal) .W" below). |

**Register-offset forms** (`0101 op`): `bits[15:12]=0101`, `op=bits[11:9]`,
`Rm=bits[8:6]`, `Rn=bits[5:3]`, `Rt=bits[2:0]`. addr = Rn + Rm (LSL #0).

| op (bits[11:9]) | Instruction | Verified byte |
|-----------------|-------------|---------------|
| `000` | STR  (reg) | — |
| `001` | STRH (reg) | — |
| `010` | STRB (reg) | — |
| `011` | LDRSB (reg)| `ldrsb r2,[r3,r0]` = `0x561a` |
| `100` | LDR  (reg) | — |
| `101` | LDRH (reg) | — |
| `110` | LDRB (reg) | — |
| `111` | LDRSH (reg)| `ldrsh r2,[r3,r0]` = `0x5e1a` |

Immediate-form bytes confirmed by the probe: `str r2,[r3]`=`0x601a`,
`strh`=`0x801a`, `strb`=`0x701a`, `ldr`=`0x681a`, `ldrh`=`0x881a`,
`ldrb`=`0x781a`; with offsets `str [r3,#4]`=`0x605a`, `ldrb [r3,#7]`=`0x79da`,
`strh [r3,#6]`=`0x80da`, `ldrh [r3,#6]`=`0x88da`; SP forms `str [sp,#12]`=`0x9203`,
`ldr [sp,#12]`=`0x9a03`; literal `ldr [pc,#8]`=`0x4a02`. All ✓.

## ADR T1 and ADD/SUB SP imm7  (phase 4, verified)

| Instruction | Encoding | Notes |
|-------------|----------|-------|
| ADR T1 | `10100 Rd[10:8] imm8[7:0]` (0xA000–0xA7FF) | Rd = Align(epc+4,4) + ZeroExtend(imm8:'00'). **Rd is 3 bits** — r0–r7 only, never PC (gas rejects `adr r15`). Range 0..1020, step 4. |
| ADD SP imm7 | `1011000 0 imm7[6:0]` (0xB000–0xB07F) | SP += imm7*4. No flags. `add sp,#8`=`0xB002`, `#124`=`0xB01F`. |
| SUB SP imm7 | `1011000 1 imm7[6:0]` (0xB080–0xB0FF) | SP -= imm7*4. No flags. `sub sp,#4`=`0xB081`, `#128`=`0xB0A0`. |

gas ADR quirks (verified): under `.code 16` gas only emits the 16-bit ADR when
the label offset is a **multiple of 4** from Align(PC+4,4) — otherwise it
silently falls back to 32-bit `addw`. `.code 32` switches to ARM mode (errors
on cortex-m3), so it cannot be used to revert; `.force_thumb` restores mixed
assembly afterwards. `sw/tests/coverage16.s` block [8] uses the
4-aligned-target trick (`imm8 = 0` → `0xA000`).

## Stack / multiple  (verified)

| Instruction | Encoding | Notes |
|-------------|----------|-------|
| PUSH | `1011010 M[8] list[7:0]` | regs = {0, M, 000000, list}; M=LR(r14), list=r0..r7. SP-=4*count; store ascending |
| POP  | `1011110 P[8] list[7:0]` | regs = {P, 0000000, list}; P=PC(r15), list=r0..r12. load ascending; if PC loaded, branch |
| STMIA Rn!,list | `11000 Rn[10:8] list[7:0]` | regs={00000000,list}; addr=Rn; store ascending; Rn+=4*count |
| LDMIA Rn!,list | `11001 Rn[10:8] list[7:0]` | regs={00000000,list}; addr=Rn; load ascending; Rn+=4*count iff Rn not in list; if PC in list, branch |

`push {r4,r5,lr}`=`0xb530`, `pop {r4,r5,pc}`=`0xbd30`,
`stmia r1!,{r2,r3}`=`0xc10c`, `ldmia r0!,{r1,r2}`=`0xc806`. ✓

## Branches

| Instruction | Encoding | Notes |
|-------------|----------|-------|
| B (uncond) T2 | `11100 imm11[10:0]` | target=(epc+4)+SignExtend(imm11:'0',32). Inside an IT block only permitted as the last instruction; gated by IT[7:4] (CurrentCond()). gas emits this as `b.n` for short local branches. |
| B (cond) T1   | `1101 cond[11:8] imm8[7:0]` | target=(epc+4)+SignExtend(imm8:'0',32) (9-bit signed). Uses its *own* cond field (CurrentCond()); UNDEF inside any IT slot. |
| CBZ  | `1011 0 0 i[9] 1 imm5[7:3] Rn[2:0]` | target=(epc+4)+ZeroExtend(i:imm5:'0'); forward reach ≤ +126 bytes |
| CBNZ | `1011 1 0 i 1 imm5 Rn` | same, branch iff Rn!=0 |
| BX / BLX | see Group 010001 | |
| B .W / BL .W (uncond, T4) | 32-bit | **phase 5** — see "32-bit Thumb-2" below. Conditional `B<c>.W` (T3) still UNDEF. |

cond codes (Table A7-1): `0000` EQ, `0001` NE, `0010` CS/HS, `0011` CC/LO,
`0100` MI, `0101` PL, `0110` VS, `0111` VC, `1000` HI, `1001` LS, `1010` GE,
`1011` LT, `1100` GT, `1101` LE, `1110` AL, `1111` NV.

## IT / hints / misc

| Instruction | Encoding | Notes |
|-------------|----------|-------|
| IT | `10111111 firstcond[7:4] mask[3:0]` | mask!=0, firstcond!=1111. ITSTATE=firstcond:mask. Up to 3 mask chars (`ITxyz` = 4-instruction block: first + 3 slots); gas rejects 4-char masks. `iteee eq`=`0xBF0F` (mask 1111), `ite eq`=`0xBF0C`, `itete eq`=`0xBF0B`. UAL bodies need explicit per-slot conditions (`moveq`/`movne`). |
| CPS (0xB660–0xB67F) | — | **stays UNDEF** until phase 8 (no exception model yet); deliberate deferral, see rtl/arm_core.v comment. |
| Hints (NOP/WFI/WFE/SEV/YIELD/…) | `10111111 xxxx xxxx` (0xBF00-0xBFFF) | **the whole hint space executes as NOP** in this core — including unallocated encodings (no exception model / no wakeup sources yet) |
| NOP | `1011111100000000` (0xBF00) | hint |
| SVC | `11011111 imm8[7:0]` | Supervisor Call (phase 3: halts with HALT_SVC) |
| BKPT | `10111110 imm8[7:0]` | Breakpoint (phase 3: halts with HALT_BKPT) |
| UDF | `11011110 imm8[7:0]` | Permanently UNDEFINED (halts with HALT_UDF) |

**ITSTATE** (§A7.3.3): `IT<7:0> = firstcond:mask`. ITAdvance() after each normal
instruction in the block: `if IT<2:0>=='000' then IT<7:0<=0 else IT<4:0> <=
LSL(IT<4:0>,1)`. The condition of the instruction at block position p uses
`IT<7:4>` as the base condition, inverted per the mask polarity bits.
`ite eq` = `0xBF0C` (firstcond=EQ=0000, mask=1100). ✓

## Sign / zero extend & reverse  (verified)

10-bit prefix `bits[15:6]`, `Rm=[5:3]`, `Rd=[2:0]`:

| Instruction | prefix | Operation |
|-------------|--------|-----------|
| SXTB | `1011001001` | Rd = SignExtend(Rm[7:0]) |
| SXTH | `1011001000` | Rd = SignExtend(Rm[15:0]) |
| UXTB | `1011001011` | Rd = ZeroExtend(Rm[7:0]) |
| UXTH | `1011001010` | Rd = ZeroExtend(Rm[15:0]) |
| REV  | `1011101000` | Rd = bswap(Rm) |
| REV16| `1011101001` | Rd = swap bytes in each halfword |
| REVSH| `1011101011` | Rd = SignExtend(swap(Rm[15:0])) |

`sxtb r0,r1`=`0xb248`, `rev r0,r1`=`0xba08`. ✓

## 32-bit Thumb-2 encodings  (phase 5, §A5.3)

**Dispatch (§A5.1):** a halfword with `ir[15:11] ∈ {11101, 11110, 11111}` is the
*first* halfword of a 32-bit instruction; the core fetches the second halfword at
`epc+2` (states `S_FETCH2`/`S_FETCH2_W`) into `ir2` before decoding. `regs[15]` is
advanced only once (to `epc+2`), so the execute-time PC view stays `epc+2` and
PC-read / branch base remain `epc+4` — identical to the 16-bit convention. A
sticky `was32` flag (set when a 32-bit instruction is sampled, cleared whenever
an instruction redirects PC) tells the *next* fetch to start at `epc+4` instead
of re-reading the captured second halfword.

Within the 32-bit space, `op1 = ir[12:11]` and `op2 = ir[10:4]` select the class
(Table A5-9). Phase 5 decodes so far: the **Branches & miscellaneous control**
group's unconditional B/BL `.W` (`op1=10`, i.e. `ir[15:11]=11110`, branch
sub-class flagged by `ir2[15]=1`), **MOVW/MOVT** (`ir[15:11]=11110`,
`ir[9:4]=100100`/`101100`), **data processing (modified immediate)**
(`ir[15:11]=11110`, `ir[10]=i`, `ir[9:5]` = one of the ten Table A5-10 ops),
**data processing (plain binary immediate)** (`ir[15:11]=11110`, `ir[9]=1`,
`ir[8:4]` = 00000 ADDW / 01010 SUBW, with `Rn==1111` redirecting to the 32-bit
ADR), **data processing (shifted register)** (`ir[15:11]=11101`, `ir[10:9]=01`,
`ir[8:4]` = one of the ten Table A5-22 ops, `ir[4]`=S — see below),
**LDR (literal) `.W`** (`ir[15:11]=11111`,
`ir[10:8]=000`, `ir[7]=U`, `ir[6:4]=101`, `ir[3:0]=1111`), and **LDR/STR
(immediate) `.W`** (`ir[15:11]=11111`, `ir[10:8]=000`, `ir[7:4]=1101` LDR /
`1100` STR, `ir[3:0]=Rn`). Every other 32-bit encoding stays UNDEFINED.

### B .W / BL .W (unconditional, encoding T4)

Two halfwords, verified against gas and the §A7.7 B/BL "Encoding T4" diagrams:

```
ir  (hw1): 11110 S imm10[9:0]          ir[15:11]=11110, ir[10]=S, ir[9:0]=imm10
ir2 (hw2): 1  b  J1  1  J2  imm11[10:0]
           [15][14][13][12][11][10:0]   b = 0 for B, 1 for BL; [15] and [12] fixed 1
```

Offset (DDI0403E.e B/BL Operation): `I1 = NOT(J1 EOR S)`, `I2 = NOT(J2 EOR S)`,
`imm32 = SignExtend(S:I1:I2:imm10:imm11:'0', 25)`; target = `(epc+4) + imm32`.
Range −16777216 .. +16777214 (even). BL also sets `LR = (epc+4)<31:1>:'1'`
(= `(epc+4)|1`, the return address with the Thumb bit). Inside a non-last IT slot
is UNPREDICTABLE → the core halts UNDEF.

Verified bytes (gas 13.2, `coverage32.s`):

| instruction | bytes | offset check |
|-------------|-------|--------------|
| `b.w +2`    | `f000 b801` | S=0, imm11=1 → +2 |
| `b.w −8`    | `f7ff bffc` | S=1, imm10=1023, imm11=2044 → −8 |
| `b.w +4100` | `f001 b802` | imm10=1, imm11=2 → +4100 (exercises imm10) |
| `bl.w +6`   | `f000 f803` | imm11=3 → +6, LR=(base)\|1 |

### MOVW / MOVT (MOV immediate encoding T3 / A7.7.79)

```
ir  (hw1): 1111 0 i 0010 0 imm4[3:0]     MOVW: ir[9:4]=100100
           1111 0 i 1011 0 imm4[3:0]     MOVT: ir[9:4]=101100
ir2 (hw2): 0 imm3[2:0] Rd[3:0] imm8[7:0]  hw2[15] fixed 0, Rd = hw2[11:8]
```

`imm16 = imm4:i:imm3:imm8 = ir[3:0]:ir[10]:ir2[14:12]:ir2[7:0]`. MOVW writes
`Rd = ZeroExtend(imm16)`; MOVT writes `Rd<31:16> = imm16` and leaves `Rd<15:0>`
unchanged. `Rd ∈ {13,15}` is UNPREDICTABLE → the core halts UNDEF. Note MOVW's
`ir[9:4]=100100` differs from the modified-immediate MOV (`000100`), ADDW
(`100000`) and SUBW (`011010`) forms in the same `11110` group — verified
collision-free against gas.

Verified bytes (gas 13.2):

| instruction | bytes | check |
|-------------|-------|-------|
| `movw r0, #0x1234` | `f241 2034` | imm4=1, i=0, imm3=2, imm8=0x34 |
| `movw r7, #0xabcd` | `f64a 37cd` | i=1 path, imm4=a, imm3=3 |
| `movw r8, #0x1234` | `f241 2834` | Rd bit 3 (high register) |
| `movt r12, #0x1234`| `f2c1 2c34` | MOVT flag bit `ir[7]` |
| `movt r0, #0x100`  | `f2c0 1000` | imm4=0, i=1, imm3=0, imm8=0 |

### LDR (literal) .W (encoding T2)

```
ir  (hw1): 11111 000 U 101 1111     U = ir[7]: 1 add, 0 subtract
ir2 (hw2): Rt[3:0] imm12[11:0]      Rt = hw2[15:12]
```

`address = Align(PC,4) ± ZeroExtend(imm12)` (base `epc+4` aligned, same as the
16-bit T1 form; range ±4095 — note the 16-bit form's `imm8:'00'` only reaches
±1020). `Rt == 15` takes the LoadWritePC path (bit 0 must be 1 or the core
halts PCFAULT). Verified bytes: `ldr.w r4, +4` = `f8df 4000`,
`ldr.w r5, [pc,#-4]` = `f85f 5004`, `ldr.w ip, +6` = `f8df c006`,
`ldr.w pc, +2` = `f8df f002`.

### LDR/STR (immediate) .W (encoding T3)  (phase 5 step 5)

The 32-bit immediate-offset forms (spec LDR/STR (immediate) T3, §A7.7). Same
shell as the literal form but with `Rn ≠ 1111` (LDR) or any `Rn` (STR):

```
ir  (hw1): 11111 000 1101 Rn[3:0]   LDR .W  (ir[7:4]=1101)
           11111 000 1100 Rn[3:0]   STR .W  (ir[7:4]=1100)
ir2 (hw2): Rt[3:0] imm12[11:0]      Rt = hw2[15:12]
address = Rn + ZeroExtend(imm12)    (any value 0..4095, not just multiples
                                     of 4 — unlike the 16-bit imm5/imm8 forms)
```

`Rn == 1101` is the SP-relative form (the 16-bit `1001x` SP forms only reach
±1020 bytes). `Rn == 1111` on LDR is the literal form above (the two encodings
are bit-identical; the literal arm decodes it first). `Rn == 1111` on STR is
**UNDEFINED**; `Rt == 15` on STR is UNPREDICTABLE → the core halts UNDEF.
`Rt == 15` on LDR takes LoadWritePC (bit 0 must be 1 or the core halts
PCFAULT); the Rt==PC-in-non-last-IT-slot corner is not gated, matching the
16-bit T1 arm. Verified bytes (gas 13.2, probes 29/30/31):

| instruction | bytes | note |
|-------------|-------|------|
| `ldr.w r2, [r0, #1024]` | `f8d0 2400` | imm12=0x400, Rn=0 |
| `ldr.w r2, [r1, #4]`    | `f8d1 2004` | imm12=4 |
| `str.w r2, [r1, #8]`    | `f8c1 2008` | STR .W |
| `ldr.w r4, [r0, #4092]` | `f8d0 4ffc` | imm12=0xFFC (> 1020) |
| `ldr.w r2, [sp, #16]`   | `f8dd 2010` | SP-relative (Rn=13) |
| `str.w r2, [sp]`        | `f8cd 2000` | SP-relative, imm12=0 |
| `ldr.w pc, [r0]`        | `f8d0 f000` | LoadWritePC (Rt=15) |
| `ldrb.w r0, [r1, #4]`   | `f891 0004` | byte .W — still UNDEF (op 1001) |
| `strh.w r0, [r1, #4]`   | `f8a1 0004` | halfword .W — still UNDEF (op 1010) |
| `ldrh.w r0, [r1, #4]`   | `f8b1 0004` | halfword .W — still UNDEF (op 1011) |

gas notes: gas rejects `str.w r15, [...]` ("r15 not allowed here") and
`str.w r0, [pc, #0]` ("cannot use register index with PC-relative
addressing") — both UNDEF corners must be hand-encoded in tests.

### Data processing (modified immediate) — Table A5-10  (phase 5 step 3)

The `11110` group's largest sub-class: ten arithmetic/logical ops over a
12-bit "modified" immediate, plus the MOV/MVN/TST/TEQ/CMN/CMP aliases and the
ADD/SUB SP-relative forms. All share one shell:

```
ir  (hw1): 11110 i op[4:0] S Rn[3:0]     ir[15:11]=11110, ir[10]=i,
                                          ir[9:5]=op, ir[4]=S, ir[3:0]=Rn
ir2 (hw2): 0 imm3[2:0] Rd[3:0] imm8[7:0]  hw2[15] fixed 0, Rd = hw2[11:8]
imm12 = i:imm3:imm8 = ir[10] : ir2[14:12] : ir2[7:0]
```

Every allocated op has `op[4]=0` (i.e. `ir[9]=0`), so none can collide with
MOVW/MOVT/ADDW/SUBW (`ir[9]=1`) or the branch arm (`ir2[15]=1`). Decode order
inside the `11110` group: **branch** (`ir2[15]==1`) → **MOVW**
(`ir[9:4]==100100`) → **MOVT** (`ir[9:4]==101100`) → **plain binary immediate**
(`ir[9]==1`, `ir[8:4]` ∈ {00000, 01010}) → **modified immediate** (`op`
allocated below) → UNDEF.

**Allocated `op` (hw1[9:5])**. `imm32` = ThumbExpandImm_C(imm12) below; N/Z
always come from the result (`result<31>` / `IsZeroBit`); the C/V column gives
the source when `S=1` (the 32-bit forms honour S unconditionally — no
`!InITBlock()` restriction in their preambles):

| op | instruction | Rd = | C / V source |
|----|-------------|------|--------------|
| `00000` | AND | `Rn & imm32` | C = expansion carry; V unchanged |
| `00001` | BIC | `Rn & ~imm32` | C = expansion carry; V unchanged |
| `00010` | ORR | `Rn \| imm32` | C = expansion carry; V unchanged |
| `00011` | ORN | `Rn \| ~imm32` | C = expansion carry; V unchanged |
| `00100` | EOR | `Rn ^ imm32` | C = expansion carry; V unchanged |
| `01000` | ADD | `Rn + imm32` | AddWithCarry(Rn, imm32, '0') |
| `01010` | ADC | `Rn + imm32 + C` | AddWithCarry(Rn, imm32, C) |
| `01011` | SBC | `Rn − imm32 − NOT(C)` | AddWithCarry(Rn, ~imm32, C) |
| `01101` | SUB | `Rn − imm32` | AddWithCarry(Rn, ~imm32, '1') |
| `01110` | RSB | `imm32 − Rn` | AddWithCarry(~Rn, imm32, '1') |

The logical family (AND/BIC/ORR/ORN/EOR) never writes V and takes C from the
immediate expansion; the arithmetic family (ADD/ADC/SBC/SUB/RSB) and the
CMN/CMP aliases take C/V from AddWithCarry (§A7.7 pseudocode).

**Aliases & redirects** (same shell, different semantics; tested in this order
per op):

| shell op | condition | becomes | effect |
|----------|-----------|---------|--------|
| ORR `00010` | `Rn==1111` | **MOV** | `Rd = imm32` (bypasses ALU, `d_res_cls=5`) |
| ORN `00011` | `Rn==1111` | **MVN** | `Rd = ~imm32` (`d_res_cls=6`) |
| AND `00000` | `Rd==1111 && S` | **TST** | flags only, result discarded |
| EOR `00100` | `Rd==1111 && S` | **TEQ** | flags only |
| ADD `01000` | `Rd==1111 && S` | **CMN** | flags only |
| SUB `01101` | `Rd==1111 && S` | **CMP** | flags only |
| ADD `01000` | `Rn==1101` (not CMN) | **ADD (SP + imm) T3** | `Rd==13` legal |
| SUB `01101` | `Rn==1101` (not CMP) | **SUB (SP − imm) T3** | `Rd==13` legal |

The compare/test redirect (`Rd==1111 && S`) is tested *before* the SP form, so
`cmp.w sp, #8` (Rn=13) is a valid CMP with SP as the source.

**ThumbExpandImm_C(imm12)** (§A5.3.2, cross-checked against gas — probe 13/18):

- `imm12<11:10> == '00'` → a byte-pattern constant selected by `imm3<1:0>`
  (= `imm12<9:8>`, since i=0 and imm3<2>=0 in this branch), XX = imm8:

  | `imm3<1:0>` | imm32 |
  |-------------|-------|
  | `00` | `0x000000XX` |
  | `01` | `0x00XX00XX` |
  | `10` | `0xXX00XX00` |
  | `11` | `0xXXXXXXXX` |

  `imm8 == 0` with `imm3<1:0> != 00` is UNPREDICTABLE → UNDEF (imm12 ∈
  {0x100, 0x200, 0x300}; imm12=0 is legal → 0). **Carry-out = carry-in
  (APSR.C) passed through unchanged.**

- otherwise → a rotation: `imm32 = ROR(ZeroExtend('1':imm12<6:0>, 32),
  imm12<11:7>)`. The unrotated value is `0x80 | imm12<6:0>` (note
  `'1':0000000 = 0x80`, **not** 0x81); the rotate amount `imm12<11:7>` is
  8..31 in this branch. **Carry-out = imm32<31>** (ROR_C), which is 1 only
  when the rotate amount == 8.

**UNDEF corners** (UNPREDICTABLE register combinations → UNDEF halt; every
form additionally UNDEFs on the expansion corner above, `mi_exp_undef`):

| form | UNDEF when |
|------|-----------|
| AND / EOR (not TST/TEQ) | `Rd==13`, or `Rd==15 && S==0`, or `Rn∈{13,15}` |
| BIC / ADC / SBC / RSB | `Rd∈{13,15}` or `Rn∈{13,15}` |
| ORR / ORN (not MOV/MVN) | `Rd∈{13,15}` or `Rn==13` |
| MOV / MVN | `Rd∈{13,15}` |
| TST / TEQ | `Rn∈{13,15}` |
| CMN / CMP | `Rn==15` (SP as source is legal) |
| ADD / SUB (not SP form) | `Rd==13`, or `Rd==15 && S==0`, or `Rn==15` |
| ADD / SUB (SP form, Rn==13) | `Rd==15` only (`Rd==13` legal) |

Verified bytes (gas 13.2, probe 18; objdump drops the `.w` on orn/rsb/teq —
no 16-bit form exists — but the encodings are 32-bit):

| instruction | bytes | note |
|-------------|-------|------|
| `and.w r1, r1, #8` | `f001 0108` | op=00000, S=0 |
| `ands.w r2, r1, #8` | `f011 0208` | S=1, Rd=2 |
| `bic.w r1, r1, #8` | `f021 0108` | op=00001 |
| `orr.w r1, r1, #8` | `f041 0108` | op=00010 |
| `orn r1, r1, #8` | `f061 0108` | op=00011 |
| `eor.w r1, r1, #8` | `f081 0108` | op=00100 |
| `add.w r1, r1, #8` | `f101 0108` | op=01000 |
| `adc.w r1, r1, #8` | `f141 0108` | op=01010 |
| `sbc.w r1, r1, #8` | `f161 0108` | op=01011 |
| `sub.w r1, r1, #8` | `f1a1 0108` | op=01101 |
| `rsb r1, r1, #8` | `f1c1 0108` | op=01110 |
| `mov.w r1, #8` | `f04f 0108` | ORR shell, Rn=1111 |
| `movs.w r1, #8` | `f05f 0108` | S=1 |
| `mvn.w r1, #8` | `f06f 0108` | ORN shell, Rn=1111 |
| `tst.w r1, #8` | `f011 0f08` | AND shell, Rd=1111, S=1 |
| `teq r1, #8` | `f091 0f08` | EOR shell, Rd=1111 |
| `cmn.w r1, #8` | `f111 0f08` | ADD shell, Rd=1111 |
| `cmp.w r1, #8` | `f1b1 0f08` | SUB shell, Rd=1111 |
| `add.w r0, sp, #8` | `f10d 0008` | SP form, Rn=1101 |
| `sub.w sp, sp, #8` | `f1ad 0d08` | SP form, Rd=13 legal |
| `cmp.w sp, #8` | `f1bd 0f08` | CMP redirect beats SP form |
| `mov.w r1, #0x77777777` | `f04f 3177` | imm3=011 → 0xXXXXXXXX |
| `mov.w r1, #0x00770077` | `f04f 1177` | imm3=001 → 0x00XX00XX |
| `mov.w r1, #0x80000000` | `f04f 4100` | rot 8 → carry-out 1 |
| `mov.w r1, #0x100` | `f44f 7180` | i=1, rot 31 |

**gas pitfalls** (unified syntax, `-mcpu=cortex-m3`): a 2-operand `sub rX, rY`
promotes to the undecoded 32-bit `sub.w` (`0xEBxx`), while `add`/`cmp`-reg stay
16-bit — software tests must avoid promoted forms. `cmp rX, #-N` is rewritten
to `cmn.w rX, #N` (decoded). Far conditional branches promote to `b<c>.w`
(undecoded), so tests keep them within the ±256 range via trampolines.

### Data processing (plain binary immediate) — Table A5-12  (phase 5 step 4)

The `11110` group's unmodified-immediate sibling. `ir[9]=1` separates it from
the modified-immediate class (every allocated modified op has `ir[9]=0`), and
`ir[4]` is **not** an S bit — it is the low bit of the op field, so the T4 forms
carry **no flags and no IT restrictions**. Phase 5 decodes the two allocated
arithmetic ops plus the ADR redirect:

```
ir  (hw1): 11110 i 1 op[4:0] Rn[3:0]     ir[15:11]=11110, ir[10]=i, ir[9]=1,
                                           ir[8:4]=op, ir[3:0]=Rn.  No S bit.
ir2 (hw2): 0 imm3[2:0] Rd[3:0] imm8[7:0]  hw2[15] fixed 0, Rd = hw2[11:8]
imm12 = i:imm3:imm8 = ir[10] : ir2[14:12] : ir2[7:0]   (same packing as modified)
imm32 = ZeroExtend(imm12)                    (plain — NOT ThumbExpandImm_C)
```

| op (`ir[8:4]`) | instruction | Rd = |
|----------------|-------------|------|
| `00000` | **ADDW** (Add Wide) | `Rn + imm32` |
| `01010` | **SUBW** (Subtract Wide) | `Rn − imm32` |
| `00000`/`01010` with `Rn==1111` | **ADR** (32-bit) | `Align(epc+4,4) ± imm32` |

No flags are ever written (the operation is `AddWithCarry(Rn, imm32, '0')` /
`AddWithCarry(Rn, ~imm32, '1')` with `setflags=false`), there are no UNPREDICTABLE
register corners (`Rd`/`Rn` range over r0–r15; `Rn==13` (SP) is legal), and the
forms execute in any IT slot. The 32-bit **ADR** reuses the `Align(PC,4)` base of
the 16-bit ADR T1: the ADDW shell gives the forward (ADD) form, the SUBW shell
the backward (SUB) form used for labels before the instruction (spec ADR T2).

Verified bytes (gas 13.2, probes 24/26/27/28):

| instruction | bytes | note |
|-------------|-------|------|
| `addw r1, r1, #0x123` | `f201 1123` | op=00000, imm12=0x123 |
| `subw r1, r1, #0xfff` | `f6a1 71ff` | op=01010, i=1 |
| `addw r2, r1, #0x123` | `f201 1223` | Rd=2, Rn=1 |
| `addw r4, r1, #0x800` | `f601 0400` | i=1 path (imm12[11]=1) |
| `addw sp, sp, #0x100` | `f20d 1d00` | Rn=13 (SP) legal |
| `subw sp, sp, #0x100` | `f2ad 1d00` | SP form |
| `addw r12, r0, #8` | `f200 0c08` | high Rd (ip) |
| `addw r0, pc, #4` | `f20f 0004` | ADR ADD form (Rn=15) |
| `addw r0, pc, #0x800` | `f60f 0000` | ADR ADD form, i=1 |
| `subw r0, pc, #4` | `f2af 0004` | ADR SUB form (backward label) |

**gas notes** (verified): the `addw`/`subw` mnemonics always emit the plain-
binary form, even for a modified-representable constant (`addw r1,r1,#8` →
`f201 0108`, distinct from `add.w r1,r1,#8` → `f101 0108`). gas **rejects**
`adds.w`/`subs.w` with a plain-binary constant ("invalid constant after
fixup") — there is no S bit on the T4 forms. With the `add.w`/`sub.w` mnemonic
gas prefers the modified-immediate form whenever the constant is
modified-representable, so the plain-binary form appears only for non-modified
constants (or with the explicit `addw`/`subw` spelling).

### Data processing (shifted register) — Table A5-22  (phase 5 step 6)

The `11101` group (A5-9: `op1=01`, `op2=01xxxxx`): ten ops over a register
operand that passes through the barrel shifter, plus the MOV/MVN/TST/TEQ/
CMP/CMN aliases and the ADD/SUB SP forms. This is the first class decoded
under `ir[15:11]=11101`; the decode arm gates on `ir[10]=0` and every
allocated op additionally has `ir[9]=1` (op = `ir[9:5]` = `1:ir[8:4]`). The
`ir[9]=0` sub-spaces of the same group — LDM/STM `.W` (`op2=00xx0xx`) and
load/store-dual/table-branch (`00xx1xx`) — therefore force `op < 10000` and
fall through to UNDEF (both still undecoded).

```
ir  (hw1): 11101 0 op[4:0] S Rn[3:0]     ir[15:11]=11101, ir[10]=0 fixed,
                                          ir[9:5]=op, ir[4]=S, ir[3:0]=Rn
ir2 (hw2): 0 imm3[2:0] Rd[3:0] imm2[1:0] type[1:0] Rm[3:0]
                                          hw2[15] fixed 0, Rd = hw2[11:8],
                                          Rm = hw2[3:0]
shift_n = imm3:imm2 = ir2[14:12]:ir2[7:6]   DecodeImmShift input
shift_t = type     = ir2[5:4]
```

operand2 = `Shift(Rm, type, n)` through the ALU shifter; operand1 = Rn
unshifted. The shift decodes with **DecodeImmShift** (§A7.4.2) — the same
helper as the 16-bit immediate-shift group: `type=00` LSL (n = imm5), `01` LSR
/ `10` ASR with **imm5==0 → n=32** (`lsr #0`/`asr #0` really do shift: result
0 / sign-fill), `11` ROR with imm5==0 → **RRX** (rotate-right-extended through
C, n=1). LSL with n=0 is a passthrough that carries APSR.C through.

**Allocated `op` (hw1[9:5])** — the same ten ops as the modified-immediate
class. `S=1` sets flags; the 32-bit forms honour S unconditionally (no
`InITBlock()` rule in their preambles — Table A5-22 "Variant: All"):

| op | instruction | Rd = | flags when S=1 |
|----|-------------|------|----------------|
| `10000` | AND | `Rn & shifted` | N/Z/C, V unchanged |
| `10001` | BIC | `Rn & ~shifted` | N/Z/C, V unchanged |
| `10010` | ORR | `Rn \| shifted` | N/Z/C, V unchanged |
| `10011` | ORN | `Rn \| ~shifted` | N/Z/C, V unchanged |
| `10100` | EOR | `Rn ^ shifted` | N/Z/C, V unchanged |
| `11000` | ADD | `Rn + shifted` | all four (AddWithCarry) |
| `11010` | ADC | `Rn + shifted + C` | all four |
| `11011` | SBC | `Rn − shifted − NOT(C)` | all four |
| `11101` | SUB | `Rn − shifted` | all four |
| `11110` | RSB | `shifted − Rn` | all four |

`op ∈ {0101, 0111, 1001, 1100, 1111}` is unallocated and `0110` is PKHBT
(Armv7E-M only, out of scope) — all UNDEF. ORN needed a dedicated ALU path:
`ALU_ORN = 4'd9` in `rtl/arm_alu.v` (`Rd = op1 | ~op2_shifted`, carry =
shifter carry, no overflow) — this class and the MVN shell reuse it.

For the logical family C = the **shifter carry-out** (`Shift_C`): LSL #0
passes APSR.C through, RRX carries out Rm[0], LSL/LSR/ASR/ROR carry out the
last bit shifted out. **SBC** is `AddWithCarry(Rn, ~shifted, C)` — with APSR.C
the *no-borrow* flag after a subtract this computes `Rn − shifted − 1 + C`,
the multi-precision idiom (C=1: `sbcs r,r,r` → 0, Z=1, C=1).

**Aliases & redirects** (tested in this order per op):

| shell op | condition | becomes | effect |
|----------|-----------|---------|--------|
| ORR `10010` | `Rn==1111` | **MOV** | `Rd = shifted` — operand1 fed zero (`d_op1_sel=1`); the shell honours the shift field |
| ORN `10011` | `Rn==1111` | **MVN** | `Rd = ~shifted` (ALU_ORN with operand1=0) |
| AND `10000` | `Rd==1111 && S` | **TST** | flags only, result discarded |
| EOR `10100` | `Rd==1111 && S` | **TEQ** | flags only |
| ADD `11000` | `Rd==1111 && S` | **CMN** | flags only |
| SUB `11101` | `Rd==1111 && S` | **CMP** | flags only |
| ADD `11000` | `Rn==1101` (not CMN) | **ADD (SP + register)** | `Rd==13` requires LSL with n ≤ 3 |
| SUB `11101` | `Rn==1101` (not CMP) | **SUB (SP − register)** | `Rd==13` requires LSL with n ≤ 3 |

The compare/test redirect is tested before the SP form (so `cmn.w sp, ...` is
a CMN with SP as the source), and the MOV/MVN shells before the ORR/ORN
register forms. The shells *honour the shift field* — gas emits
`mov.w r0, r1, lsl #5` as the ORR shell (`ea4f 1041`) — so the core feeds
operand1 = zero and lets the ALU compute `0 | shifted` / `0 | ~shifted`.
C = the shifter carry; for the gas-encodable unshifted `movs.w` that passes
APSR.C through, matching the MOV section's "C unchanged".

**UNDEF corners** (UNPREDICTABLE register combinations → UNDEF halt;
`sp_bad` = `Rd==13 && (type != LSL || n > 3)`):

| form | UNDEF when |
|------|-----------|
| AND / EOR (not TST/TEQ) | `Rd==13`, `Rd==15 && S==0`, `Rn∈{13,15}`, `Rm∈{13,15}` |
| BIC / ADC / SBC / RSB | `Rd∈{13,15}` or `Rn∈{13,15}` or `Rm∈{13,15}` |
| ORR / ORN (not shells) | `Rd∈{13,15}` or `Rn==13` or `Rm∈{13,15}` |
| MOV shell (S=0) | `Rd==15` or `Rm==15` or `Rd==Rm==13` |
| MOV shell (S=1) / MVN shell | `Rd∈{13,15}` or `Rm∈{13,15}` |
| TST / TEQ | `Rn∈{13,15}` or `Rm∈{13,15}` |
| CMN / CMP | `Rn==15` or `Rm∈{13,15}` (SP as source is legal) |
| ADD / SUB (register form) | `Rd==13`, `Rd==15 && S==0`, `Rn==15`, `Rm∈{13,15}` |
| ADD / SUB (SP form, Rn==13) | `sp_bad`, `Rd==15 && S==0`, `Rm∈{13,15}` |

Verified bytes (gas 13.2; all from the built `coverage32` image — objdump
drops the `.w` on orn/teq but the encodings are 32-bit):

| instruction | bytes | note |
|-------------|-------|------|
| `and.w r2, r0, r1` | `ea00 0201` | op=10000, S=0 |
| `bic.w r2, r0, r1` | `ea20 0201` | op=10001 |
| `orr.w r2, r0, r1` | `ea40 0201` | op=10010 |
| `orn r2, r0, r1` | `ea60 0201` | op=10011 |
| `eor.w r2, r0, r1` | `ea80 0201` | op=10100 |
| `adds.w r2, r1, r0` | `eb11 0200` | op=11000, S=1 |
| `adcs.w r3, r0, r0` | `eb50 0300` | op=11010 |
| `subs.w r3, r1, r2` | `ebb1 0302` | op=11101 |
| `mov.w r2, r1, lsr #4` | `ea4f 1211` | ORR shell, Rn=15, honours shift |
| `mvn.w r2, r1, lsl #28` | `ea6f 7201` | ORN shell |
| `movs.w r2, r1` | `ea5f 0201` | MOV shell, S=1, unshifted |
| `mvns.w r3, r1` | `ea7f 0301` | MVN shell, S=1 |
| `tst.w r1, r1, lsr #4` | `ea11 1f11` | AND redirect, Rd=15, S=1 |
| `teq r2, r2` | `ea92 0f02` | EOR redirect |
| `cmp.w r1, r2, lsl #1` | `ebb1 0f42` | SUB redirect |
| `cmn.w r1, r2, lsl #28` | `eb11 7f02` | ADD redirect |
| `bic.w r2, r0, r1, lsr #8` | `ea20 2211` | imm3=001, imm2=00 → n=8 |
| `eor.w r2, r0, r1, ror #4` | `ea80 1231` | imm2=01 → n=4 |
| `orrs.w r2, r0, r0, rrx` | `ea50 0230` | type=11, n=0 → RRX |
| `orrs.w r2, r0, r0, asr #31` | `ea50 72e0` | imm3=111, imm2=00 → n=31 |
| `add.w r2, sp, r1, lsl #2` | `eb0d 0281` | SP form (Rn=13) |
| `sub.w sp, sp, r1, lsl #2` | `ebad 0d81` | SP form, Rd=13 legal (LSL ≤ 3) |
| `mov.w r0, sp` | `ea4f 000d` | MOV shell, Rm=13 |

**gas notes** (verified): the S suffix goes *before* `.w` (`orrs.w`, not
`orrws.w`); `ors.w` is not a mnemonic. gas rejects `movs.w rX, rY, lsr #N`
("cannot honor width suffix") — a shifted `movs` must be hand-encoded or
spelled `orrs`. gas rejects every UNDEF corner above (`add.w r13,r0,r1`,
`movs.w r13,r0`, `mvn.w r0,sp`, `add.w sp,sp,r0,lsl #4`,
`sub.w sp,sp,r0,lsr #1`, `tst.w r0,sp`, `cmn.w r0,pc`, `sub.w r0,pc,r1`,
`orr.w r0,sp,r1`, `eor.w r15,r0,r1`) and accepts the legal corners
(`mov.w r0,sp`, `mov.w r13,r12`, `mov.w lr,r1`, `cmn.w sp,r0,lsl #2`,
`add.w r0,sp,r0,lsl #4`, `sub.w r11,sp,lr`) — the rejection list matches the
spec UNDEF rules exactly.

### Byte/halfword immediate .W — LDRB/LDRH/STRB/STRH/LDRSB/LDRSH  (phase 5 step 7)

The `11111` group spaces selected by `ir[10:8]` (G) and `ir[7:4]`:

```
ir  (hw1): 11111 G[2:0] ... Rn[3:0]        ir[3:0]==1111 -> literal form,
                                           ir[3:0]!=1111 -> offset form
ir2 (hw2): Rt[3:0] imm12[11:0]             address = base + (U ? +imm12 : -imm12)
                                           (offset form: base = Rn, U=1,
                                            imm12 ZeroExtend; literal form:
                                            base = Align(PC,4), U = ir[7])
```

| G (`ir[10:8]`) | `ir[7:4]` | instruction | size / extension |
|----------------|-----------|-------------|------------------|
| `000` | `1001` | LDRB (immediate) `.W` T2 | byte, zero-extend |
| `000` | `1011` | LDRH (immediate) `.W` T2 | halfword, zero-extend |
| `000` | `1000` | STRB (immediate) `.W` T2 | byte store |
| `000` | `1010` | STRH (immediate) `.W` T2 | halfword store |
| `001` | `1001` | LDRSB (immediate) `.W` T2 | byte, sign-extend |
| `001` | `1011` | LDRSH (immediate) `.W` T2 | halfword, sign-extend |

The offset form's base is Rn (`ir[3:0]`); Rn==13 is the SP-relative form and
Rn==1111 redirects to the literal form below (the two share the `ir[3:0]==1111`
hw1 pattern with G/U/oo selecting the size). Loads with Rn==1111 use
`hw1 = 11111 G U oo1 1111` (`oo = ir[6:5]`: `00` byte, `01` halfword, U=ir[7]
selects add/sub — `f81f/f83f/f91f/f93f` are the negative literals gas emits
for e.g. `ldrb.w r3, [pc, #-4]`). Stores with Rn==1111 are **UNDEFINED**
(spec: `if Rn == '1111' then UNDEFINED` — gas rejects them too). The literal
loads reuse the existing `d_ls_literal` PC-relative datapath (base
Align(PC,4), `d_imm` signed); the offset loads reuse the step-5 Rn-base path
with `d_ls_size`/`d_ls_sign` and the existing extend + store-lane steering.

**Register corners** (UNPREDICTABLE → UNDEF halt, file-header convention):

| form | rule |
|------|------|
| loads, `Rt==13` | UNPREDICTABLE → UNDEF (gas rejects) |
| loads, `Rt==15` | PLD/PLI redirect → executes as NOP (no bus access, no register write) |
| stores, `Rt∈{13,15}` | UNPREDICTABLE → UNDEF (gas rejects) |
| stores, `Rn==1111` | UNDEFINED (gas rejects) |

**Not generated by gas in this step** (stay UNDEF, guarded in tb_core s54):
the register-offset forms (`f811/f831/f911/f931`-style with Rm — gas emits
`f831 0002 ldrh.w r0,[r1,r2]` as a *separate* T3 encoding, as does the
pre-indexed `!` writeback `f811 0f04`), the T3 negative-offset forms for
Rn-base stores/loads (`hw2[15:12]=1100`, e.g. `f811 0c04 ldrb.w r0,[r1,#-4]`)
and the T4-space LDRH. Verified bytes (gas 13.2):

| instruction | bytes | note |
|-------------|-------|------|
| `ldrb.w r0, [r1, #4]` | `f891 0004` | T2 byte load, Rn=1 |
| `ldrh.w r0, [r1, #4]` | `f8b1 0004` | T2 halfword load |
| `strb.w r0, [r1, #4]` | `f881 0004` | T2 byte store |
| `strh.w r0, [r1, #4]` | `f8a1 0004` | T2 halfword store |
| `ldrsb.w r0, [r1, #4]` | `f991 0004` | T2 signed byte load, G=001 |
| `ldrsh.w r0, [r1, #4]` | `f9b1 0004` | T2 signed halfword load |
| `ldrb.w r0, [sp, #8]` | `f89d 6008` | Rn=13 SP-relative |
| `strh.w r0, [r1, #4094]` | `f8a1 0ffe` | imm12 maximum for a halfword |
| `ldrb.w r0, [pc, #4]` | `f89f 0004` | literal, U=1 |
| `ldrh.w r0, [pc, #4]` | `f8bf 0004` | literal, halfword |
| `ldrsb.w r0, [pc, #4]` | `f99f 0004` | literal, signed |
| `ldrsh.w r0, [pc, #4]` | `f9bf 0004` | literal, signed halfword |
| `ldrb.w r0, [pc, #-4]` | `f81f 0004` | literal, U=0 (ir[7]) |
| `ldrsh.w r0, [pc, #-4]` | `f93f 0004` | literal, U=0, G=001 |

gas rejects every UNDEF corner above (`ldrb.w pc,[r1]`, `strh.w r15,[r1]`,
`ldrb.w r13,[r1]`, `strb.w r0,[pc]`) and accepts the legal forms including
the label spellings `ldrb.w r3, .Lpl` etc. The odd within-word halfword
case (an unaligned LDRH/STRH) is existing 16-bit-class behaviour and stays
out of scope until fault/alignment handling.

### Load/store indexing forms — (register) and T3 immediate  (phase 5 step 8)

The `ir[7]==0` spaces of the same `11111` group (Rn != 1111): the 32-bit
**(register)** forms and the **T3** immediate forms shared by all eight
load/store opcodes (STRB/STRH/STR/LDRB/LDRH/LDR/LDRSB/LDRSH):

```
ir  (hw1): 11111 G 0 size Rn          G = ir[10:8], size = ir[6:4]:
                                      000 STRB 001 LDRB 010 STRH 011 LDRH
                                      100 STR   101 LDR   (G=001: 001 LDRSB
                                      011 LDRSH; the G=001 000/010/110/111
                                      spaces are unallocated -> UNDEF)
ir2 (hw2): mode-select from hw2[11]:
  hw2[11]==0  (register) T2:  Rt 6'b0 imm2[1:0] Rm
                              addr = Rn + (Rm LSL #imm2),  imm2 = 0-3
  hw2[11]==1  T3 immediate:   Rt 1 P U W imm8
                              offset_addr = Rn +/- ZeroExtend(imm8)   (U)
                              addr        = P ? offset_addr : Rn
                              wback       = W  (Rn <= offset_addr)
```

The `{P,U,W}` marker nibble `hw2[11:8]` selects the addressing mode:

| `hw2[11:8]` | mode | semantics |
|-------------|------|-----------|
| `1001` / `1011` | post-indexed | transfer at Rn, then Rn +/- imm8 |
| `1100` | unindexed | address = Rn - imm8, **no** writeback |
| `1101` / `1111` | pre-indexed | Rn +/- imm8 first, transfer at the new value |
| `1000` / `1010` | — | UNDEFINED (`P==0 && W==0`) |
| `1110` | T-variant | unprivileged load/store family (step 15, see below) |

The spec pseudocode (`if P==0 && W==0 then UNDEFINED`, `wback = (W=='1')`,
`address = if P then offset_addr else R[n]`) matches the table exactly; gas
only emits the five legal markers.

**Register corners** (from the T2/T3 preambles):

| form | rule |
|------|------|
| (register), `Rm in {13,15}` | UNPREDICTABLE -> UNDEF |
| (register), load `Rt==13` | UNPREDICTABLE -> UNDEF |
| (register), store `Rt in {13,15}` | UNPREDICTABLE -> UNDEF |
| (register), load `Rt==15` | **not** constrained by the preamble — takes the LoadWritePC path in S_LDR_W (s60b: a 0x00 byte faults PCFAULT) |
| T3, load `Rt==13` | UNPREDICTABLE -> UNDEF |
| T3, load `Rt==15` + `{P,U,W}==100` | PLD (immediate) redirect -> executes as NOP |
| T3, load `Rt==15` + other marker | UNPREDICTABLE -> UNDEF |
| T3, store `Rt in {13,15}` | UNPREDICTABLE -> UNDEF |
| T3, `wback && Rn==Rt` | UNPREDICTABLE -> UNDEF (gas: "registers may not be the same") |

Rn==13 is the SP-relative form (base = R13 via `ra_data`); Rn==1111 stays
in the literal/offset spaces above. The writeback target is `rd_a` (= Rn)
in S_LDR_W/S_STR_W; since the decoder UNDEFs `wback && Rn==Rt`, the
transfer write and the writeback never collide.

Verified bytes (gas 13.2):

| instruction | bytes | note |
|-------------|-------|------|
| `ldrb.w r0, [r1, r2]` | `f811 0002` | (register), LSL #0 |
| `ldrh.w r0, [r1, r2, lsl #1]` | `f831 0012` | imm2 = 1 |
| `ldr.w r0, [r1, r2, lsl #3]` | `f851 0032` | imm2 = 3 (max) |
| `str.w r0, [r1, r2, lsl #2]` | `f841 0022` | store, G=000 size=100 |
| `ldrb.w r0, [r1, #-4]` | `f811 0c04` | T3 unindexed sub, marker `1100` |
| `ldrb.w r0, [r1], #4` | `f811 0b04` | T3 post-indexed add, marker `1011` |
| `ldrb.w r0, [r1], #-4` | `f811 0904` | T3 post-indexed sub, marker `1001` |
| `ldrb.w r0, [r1, #4]!` | `f811 0f04` | T3 pre-indexed add, marker `1111` |
| `ldrb.w r0, [r1, #-4]!` | `f811 0d04` | T3 pre-indexed sub, marker `1101` |
| `ldrsb.w r0, [r1], #-4` | `f911 0904` | G=001 signed byte |
| `ldrsh.w r0, [r1, r2]` | `f931 0002` | G=001 signed halfword, (register) |
| `strb.w r0, [r1, #-4]!` | `f801 0d04` | G=000 size=000 store |
| `ldrb.w r0, [sp, r2]` | `f81d 0002` | Rn=13, (register) |
| `strh.w r0, [sp, #8]!` | `f82d 0f08` | Rn=13, pre-indexed |
| `str.w r0, [sp], #-4` | `f84d 0904` | Rn=13, post-indexed sub |
| `ldrb.w r0, [r1, #-255]` | `f811 0cff` | imm8 minimum |
| `strb.w r2, [r0, #255]` | `f880 20ff` | gas picks T2 imm12 for positive 255 |

gas rejects `Rm in {13,15}`, `Rt in {13,15}` (load and store), `Rn==Rt`
with writeback, PC with a register index or writeback, and `LDRH` in the
G=001 size=010 space; the unallocated `{P,U,W}` markers `1000/1010` are
guarded in tb_core s54g/h (marker `1110` was a UNDEF stub here until step
15 turned it into the T-variant space — s54i now proves it executes).
Note the post-indexed transfer uses the
OLD base while the writeback value is `base +/- imm8` (s57), and the
pre-indexed transfer uses the NEW value (s58) — coverage32 [11d] pins the
stack-discipline distinction (push = pre-indexed store, pop = post-indexed
load).

### Multiply/divide family — `11111 011 op Rn`  (phase 5 step 9)

The whole family lives at `ir[15:11]==11111`, `ir[10:8]==011`; the op
nibble is `ir[7:4]` (it spans hw1 bit 7 and all of hw2's leading nibble
space, so `ir[10:7]` is *not* a clean field boundary):

```
ir  (hw1): 11111 011 op Rn        op = ir[7:4]
ir2 (hw2): operands, per op:
  op=0000  MLA/MLS/MUL slot:  Ra Rd x Rm     x = ir2[7:4]
              x==0000 -> MLA (Ra==1111 redirects to MUL T2)
              x==0001 -> MLS; all other x unallocated -> UNDEF
  op=1000  SMULL:  RdLo RdHi 4'b0000 Rm     (64-bit signed product)
  op=1001  SDIV:   4'b1111 Rd 4'b1111 Rm
  op=1010  UMULL:  RdLo RdHi 4'b0000 Rm     (64-bit unsigned product)
  op=1011  UDIV:   4'b1111 Rd 4'b1111 Rm
```

**Flags**: the family *never* writes them. MUL T1 (16-bit) sets N/Z outside
an IT block; MUL T2 / MLA / MLS / UMULL / SMULL have `setflags=FALSE`;
SDIV/UDIV's Operation block leaves the flags alone entirely (s61 /
coverage32 [12g] pin this with `cmp` + six family instructions +
`bmi/beq/bcc/bvc` staying not-taken).

**Corners** (every UNPREDICTABLE case the spec pins down is UNDEF; gas
rejects all of them, so they are hand-encoded in tb_core s62):

| form | rule |
|------|------|
| any of d/n/m in `{13,15}` (all six forms) | UNPREDICTABLE -> UNDEF |
| MLA `Ra==1111` (x==0000) | **redirect to MUL T2** (executes: Rd = Rn*Rm, no flags) |
| MLA `Ra==13` | UNDEF (the redirect wins when Ra==1111) |
| MLS `Ra in {13,15}` | UNDEF — *no* redirect, unlike MLA |
| UMULL/SMULL `RdHi==RdLo` | UNPREDICTABLE -> UNDEF |
| MLA slot x other than `0000`/`0001` | unallocated -> UNDEF |

**Datapath**: the low word of MUL/MLA/MLS and of the products is
sign-invariant (two's complement), so one unsigned 32x32 product feeds
all of them: MLA = lo + Ra, MLS = Ra − lo. SMULL needs a *separate*
sign-extended 64-bit signed product for its high word (e.g. `(-2)*(-3)`
= +6 with high word 0, while the unsigned product of the same bits is
`0xFFFFFFFB_00000006`). UMULL/SMULL write the RdLo/RdHi **pair** in one
cycle (`d_mul_rdhi`; the decoder UNDEFs `RdHi==RdLo` so the writes never
collide). SDIV rounds toward zero; divisor 0 gives **0** (no trap);
`0x80000000 / -1` wraps to **0x80000000** (the spec's overflow note).
The signed division must live in its own `$signed` wire — inside the
mixed-sign result ternary, Verilog's expression context would coerce the
division back to unsigned.

Verified bytes (gas 13.2):

| instruction | bytes | note |
|-------------|-------|------|
| `mla r0, r1, r2, r3` | `fb01 3002` | Ra=3, Rd=0, x=0000 |
| `mla r12, r1, r2, r3` | `fb01 3c02` | Ra=12 (legal, non-redirect) |
| `mls r0, r1, r2, r3` | `fb01 3012` | x=0001 |
| `mul.w r0, r1, r2` | `fb01 f002` | Ra==1111 redirect, Rd=0 |
| `mul.w r12, r1, r2` | `fb01 fc02` | redirect target with Rd=12 |
| `umull r0, r1, r2, r3` | `fba2 0103` | RdLo=0, RdHi=1 |
| `smull r4, r5, r6, r7` | `fb86 4507` | op=1000 |
| `sdiv r0, r1, r2` | `fb91 f0f2` | hw2 = 1111 Rd 1111 Rm |
| `udiv r3, r4, r5` | `fbb4 f3f5` | op=1011 |
| `smull fp, ip, r1, r2` | `fb81 bc02` | RdLo=12, RdHi=15 — legal pair |

Arithmetic ground truth (tb_core s61 + coverage32 [12]): `(-1)*3` ->
`0xFFFFFFFD`, `(-1)*3+0x100` -> `0xFD`, `0x100-(-1)*3` -> `0x103`,
`0xFFFFFFFF^2` -> `0xFFFFFFFE_00000001`, `(-2)*(-3)` -> `+6` (high word
0), `(-7)/2` -> `-3` (truncate toward zero, *not* -4), `0x80000000/-1`
-> `0x80000000`, `x/0` -> 0, `0xFFFFFFFF/3` -> `0x55555555`.

gas additionally rejects `muls`, `mlas`, `umullt`/`smullt`, `ldmda` and
any family operand in `{13,15}` — the corner rules above are therefore
only enforced by the hardware (s62).

### 32-bit LDM/STM family — `11101 0 ? ? ? 0 W L Rn`  (phase 5 step 10)

The `.W` block transfers live in the same `11101` hw1 group as the
shifted-register data processing, disambiguated by `ir[6]==0` and
`ir[9:7]` (the shifted-register ops all have `ir[9]==1`, so the two
spaces never overlap):

```
ir  (hw1): 11101 0 ir9 ir8 ir7 0 W L Rn
            ir[9:7]==001 -> IA  (LDM/LDMIA, STM/STMIA)
            ir[9:7]==010 -> DB  (LDMDB, STMDB)
            W = ir[5]: write back the base;  L = ir[4]: 1 LDM, 0 STM
ir2 (hw2): P M (0) register_list[12:0]
            P = ir2[15] is the PC slot (LDM only), M = ir2[14] is the
            LR slot, ir2[13] is a fixed 0, ir2[12:0] select R0-R12.
```

Addressing (spec Operation blocks): **IA** transfers ascend from `Rn`
and write back `Rn + 4*BitCount` when W; **DB** transfers ascend from
`Rn - 4*BitCount` and write back `Rn - 4*BitCount` when W. The PC slot
loads last (highest index) and goes through LoadWritePC — bit[0]==0 is
a UsageFault-class halt here (HALT_PCFAULT), matching the T1 POP path.
The family never writes flags.

**UNDEF corners** (every preamble rule; gas rejects or rewrites all of
them, so tb_core s64 hand-encodes each): `Rn==15`; `BitCount(registers)
< 2`; PC **and** LR both in an LDM list; `W && base in the list`;
`ir2[13] != 0`; PC in the list for STM; PC in the list inside a
non-last IT block. gas additionally refuses SP in any list, single-
register lists (it rewrites those to LDR/STR) and `ldmia sp!,{pc}`
(optimized to `ldr.w pc,[sp],#4`).

Verified bytes (gas 13.2):

| instruction | bytes | note |
|-------------|-------|------|
| `stmia.w r0!, {r1, r2}` | `e8a0 0006` | IA, W, STM |
| `stmdb.w r0!, {r1, r2}` | `e920 0006` | DB, W, STM |
| `ldmia.w r0!, {r1, r2}` | `e8b0 0006` | IA, W, LDM |
| `ldmdb.w r0!, {r1, r2}` | `e930 0006` | DB, W, LDM |
| `stmia.w r0, {r1, r2}`  | `e880 0006` | W=0 |
| `ldmia.w r3, {r4, r5}`  | `e893 0030` | IA, W=0, general base |
| `ldmia.w r0!, {r1, lr}` | `e8a0 4002` | M slot (LR) |
| `ldmia.w r0!, {r1, pc}` | `e8b0 8002` | P slot (PC) |
| `pop.w {r4, r5, pc}`    | `e8bd 8030` | = `ldmia.w sp!, {r4,r5,pc}` |
| `push.w {r4, r5}`       | `e92d 0030` | = `stmdb.w sp!, {r4,r5}` |
| `ldmia.w r0!, {r8, r12, r14}` | `e8b0 5100` | high regs + LR |

Ground truth (tb_core s63 + coverage32 [13]): IA stores ascend from the
base with `+4*count` writeback; DB stores land *below* the base with
`-4*count` writeback; W=0 leaves the base untouched in every form;
`push.w`/`pop.w` round-trip through SP; `ldmia` with PC in the list
branches through the loaded word (LoadWritePC) and the writeback still
happens; and after `cmp` + four family instructions `bmi/beq/bcc/bvc`
all stay not-taken (flags never written).

Test-authoring trap found the hard way: an `ldmia` base is the address
the transfers *start* at — after a writeback `stmia r0!, {...}` the
register points *past* the stored words, so re-loading them needs the
old base back (coverage32 [13a] initially read the wrong words and
failed its own checks; the hardware was correct).

### Conditional branches — `B<c>.W` T3 (phase 5 step 11)

The "Branches and miscellaneous control" group (`ir[15:11]==11110`)
splits on `ir2[15]==1` into the branch space, where **`ir2[12]`** picks
the encoding: `1` -> T4 (unconditional B/BL `.W`, step 5), `0` -> T3
(conditional `B<c>.W`):

```
hw1 (ir):  11110 S cond[3:0] imm6[5:0]
hw2 (ir2): 1 0 J1 0 J2 imm11[10:0]        (ir2[12]==0, ir2[15]==1)
imm32 = SignExtend(S:J2:J1:imm6:imm11:'0', 32)
```

T3 is **conditional in its own right** (like T1 `B<c>`): the condition
comes from its own `ir[9:6]` field, never from ITSTATE, so no IT block
is needed — and, unlike T4, it is **not permitted inside ANY IT
block** (the spec says "Not permitted in IT block" with no
last-in-block exemption) -> UNDEF. `cond<3:1> == 111` (i.e. cond
`1110`/`1111`) redirects via "SEE Related encodings" to the UDF/SVC/
hints space -> UNDEF here (phase 8 owns it); note gas rewrites
`bal.w` to the T4 form, so both redirects are only hand-encodable.
The offset uses the same branch base as every other B form
(epc+4); the family never writes flags.

Verified bytes (gas 13.2):

| instruction | bytes | note |
|-------------|-------|------|
| `bne.w +12`  (hw2 `8006`) | `f040 8006` | S=0, imm11=+6 -> +12 |
| `ble.w +10`  (hw2 `800a`) | `f340 800a` | S=0 (ble cond=1101) |
| `bvs.w +8`   (hw2 `8008`) | `f180 8008` | cond=0110 |
| `bhi.w +6`   (hw2 `8006`) | `f200 8006` | cond=1000 |
| `bne.w` self-loop (offset 0) | `f47f affe` | S=1, imm11=-2 -> 0... see note |
| `bne.w -30` backward loop | `f47f affd` | S=1 sign path |
| `bal.w`     | `f000 b804` | gas emits the T4 form, not T3 |

S self-loop note: `bne.w` to itself encodes imm11 = -2, because the
offset counts from epc+4 (two halfwords past the branch) while the
target is the branch itself.

Ground truth (tb_core s65 + coverage32 [14]): NE taken/not-taken
forward, LT taken vs GE not-taken on identical live flags after
`cmp 1,2` (N=1, V=0 — same-sign operands cannot overflow), a backward
`bne.w` loop that exits on Z=1, and HI taken (`cmp 5,3` -> C=1,
Z=0). movw and the branches themselves never write flags, so P4 sees
P3's conditions untouched. The cond-111x redirects are guarded by
tb_core s66c/d via the hand encodings `f380 8002` / `f3c0 8002`
(the MRS-family hw1 shells); s66a/b guard the IT-block rule (even
the last slot).

Test-authoring traps found the hard way: `cmp 1,2` yields N=1, V=0,
so LT is taken and GE is NOT (the first draft of s65 had them
backwards); and cond `1110` packs as `ir[9:6]=1110` giving hw1
`0xF380`, not `0xF0E0` — the latter silently decodes as a valid
`bcc.w` and jumps into undecoded ROM.

### Bit-field data processing — SBFX/UBFX/BFI/BFC (phase 5 step 12)

Same "plain binary immediate" group as ADDW/SUBW/ADR
(`ir[15:11]==11110`, `ir[10]==0`, `ir[9]==1`), dispatched on `ir[8:4]`:

```
ir[8:4] = 10100  SBFX     ir[3:0] = Rn (source)
          10110  BFI      ir[3:0] = Rn;  Rn==1111 redirects to BFC
          11100  UBFX     ir[3:0] = Rn (source)
hw2 (ir2) = 0  lsb[4:2]  Rd[3:0]  lsb[1:0]  0  F[4:0]
```

`F` means different things per form: for the **extract** pair
(SBFX/UBFX) `F = width-1` and the field is `Rn[lsb+F : lsb]`; for
**BFI/BFC** `F = msb` (the absolute top bit) and the field is
`Rd[msb : lsb]`. The result is selected by a new `d_res_cls==7`
writeback path fed by the `bf_*` wire block:

- **SBFX**: `field = (Rn >> lsb) & ((1<<F+1)-1)`, then sign-extend
  from `field[F]` (OR in `~mask` when set).
- **UBFX**: same field, zero-extended.
- **BFI**: `Rd[msb:lsb] = Rn[msb-lsb : 0]` — i.e.
  `(Rd_old & ~fieldmask) | ((Rn << lsb) & fieldmask)`.
- **BFC**: `Rd[msb:lsb] = 0` — `Rd_old & ~fieldmask`.

None of the family writes flags and there are no IT restrictions. The
UNPREDICTABLE corners become deterministic UNDEF halts
(file-header convention), all decode-time guards: `Rd ∈ {13,15}` for
every form; `Rn ∈ {13,15}` for the extract forms only (BFI's `Rn==15`
is the legal BFC redirect, not a corner); `msb < lsb` for BFI/BFC; and
`lsb + width-1 > 31` for the extract forms. gas rejects every one of
these, so they are only hand-encodable.

Verified bytes (gas 13.2, model cross-checked byte-for-byte):

| instruction | bytes | note |
|-------------|-------|------|
| `sbfx r2, r1, #16, #16` | `f341 420f` | op 10100, F=15 |
| `ubfx r3, r1, #16, #16` | `f3c1 430f` | op 11100 |
| `sbfx r4, r1, #0, #1`   | `f341 0400` | width 1, lsb 0 |
| `sbfx r6, r1, #1, #31`  | `f341 065e` | width 31, lsb 1 |
| `ubfx r7, r1, #0, #32`  | `f3c1 071f` | whole register, F=31 |
| `bfi r8, r1, #8, #8`    | `f361 280f` | op 10110, F=msb=15 |
| `bfi r9, r1, #0, #32`   | `f361 091f` | full-width copy |
| `bfc r10, #16, #16`     | `f36f 4a1f` | BFI shell Rn=15, F=31 |

Ground truth (tb_core s67 functional + s68 UNDEF guards). s67 runs the
table above plus the lsb=31 boundaries (`ubfx r5,r1,#31,#1`,
`bfi r8,r1,#31,#1`) against source `r1 = 0xFFFF8001`, checking
sign/zero extension, widths 1/16/31/32, mid-register insert/clear and
flag immunity (`cmp 5,3` leaves N=0 Z=0 C=1 V=0 and nothing in the
family writes flags). s68a–k hand-encode each UNDEF corner.

Test-authoring trap found the hard way: a full-width `sbfx rX, r1, #0,
#32` (and `#0, #31` when bit 31 of the source is already set) is the
**identity** — sign-extending a field whose top bit already matches the
destination leaves every bit unchanged — so it is not an observable
sign-extension test. s67 uses `#1, #31` instead, whose field
(`r1[31:1] = 0x7FFFC000`, sign 1) yields `0xFFFFC000 ≠ r1`. The lesson
for hand-computing expected bit-field results: run them through a
model, never mental hex arithmetic.

### Saturating data processing — SSAT/USAT (phase 5 step 13)

Same "plain binary immediate" group as ADDW/SUBW/ADR and the bit-field
family (`ir[15:11]==11110`, `ir[10]==0`, `ir[9]==1`), selected by
`ir[8]==1 && ir[6]==0 && ir[4]==0` — `ir[7]` and `ir[5]` are both free
bits, so the guard must NOT collapse to `ir[6:4]==000` (that forces
sh=0 and makes the ASR forms unreachable):

```
ir[8:4] = 1 u 0 s 0     u = ir[7]: 0 SSAT / 1 USAT
                        s = ir[5]: 0 LSL / 1 ASR
hw2 (ir2) = 0  imm3[2:0]  Rd[3:0]  imm2[1:0]  0  sat_imm[4:0]
shift amount = imm3:imm2 = {ir2[14:12], ir2[7:6]}, run through
DecodeImmShift({sh, 0}, imm3:imm2) (LSL for sh=0, ASR for sh=1).
```

**saturate_to field asymmetry** (spec-confirmed, the step's main trap):
the user immediate `#N` and the encoded `sat_imm` field differ between
the two mnemonics — SSAT's range is 1–32 with `saturate_to = sat_imm+1`
(field = N−1), while USAT's range is 0–31 with `saturate_to = sat_imm`
(field = N; gas rejects `#32`). Conflating them silently shifts every
boundary by one.

Per the DDI0403E.e pseudocode: operand = `Shift(R[n], stype, amount,
APSR.C)` (C ignored), then `SignedSatQ`/`UnsignedSatQ` clamps to
`[-2^(bits-1), 2^(bits-1)-1]` / `[0, 2^bits-1]`; SSAT SignExtend- and
USAT ZeroExtend-extends the clamped value into R[d], and **only the
saturation itself** sets sticky `APSR.Q = 1`. The family never writes
N/Z/C/V and has no IT restrictions. This core implements Q as a sticky
`q_flag` register (reset → 0, set on saturation, cleared only by reset
— MSR arrives in phase 8), observable from tb_core.

UNDEF corners become deterministic UNDEF halts (file-header
convention), all decode-time guards: `Rd ∈ {13,15}`, `Rn ∈ {13,15}`,
and ASR #0 (`sh && imm3:imm2 == 0` — the spec's HaveDSPExt redirect to
SSAT16/USAT16, UNDEFINED here). Note **SSAT16/USAT16 do not exist in
the Thumb space at all** (gas rejects them); the older "Still UNDEF"
list below used to list them in error. gas also silently rewrites
`asr #0` to `lsl #0` (sh=0), so the ASR-#0 corner is hand-encode-only.

Verified bytes (gas 13.2 + Python model cross-checked byte-for-byte):

| instruction | bytes | note |
|-------------|-------|------|
| `ssat r5, #8, r3`          | `f303 0507` | sat_imm = 7 (N−1), sh=0 |
| `ssat r8, #32, r1`         | `f301 081f` | sat_imm = 31 → saturate_to 32 |
| `usat r9, #0, r1`          | `f381 0900` | sat_imm = 0 → everything → 0 |
| `usat r10, #8, r3`         | `f383 0a08` | sat_imm = 8 (not 7!) |
| `ssat r0, #1, r4, asr #1`  | `f324 0040` | sh=1 → 0xF32x shell |
| `ssat r0, #1, r4, asr #0`  | `f325 0606` | hand-encoded UNDEF guard |

Ground truth: tb_core s69 functional + s69b Q-stays-0 + s70a–j UNDEF
guards; coverage32 block [16] proves the decode on the SoC 32-bit fetch
path. s69 runs 11 ops over `r1 = 0xFFFF8001`, `r2 = 0x7FFF`,
`r3 = 0x7FFFFFFF`, `r4 = 0x80000000` and places `cmp r1, r2`
(N=1 Z=0 C=1 V=0) immediately before them to prove the family leaves
flags untouched, then checks `q_flag === 1` after the saturations.
s69b runs in-range-only ops and requires `q_flag === 0`. s70a–j
hand-encode every UNDEF corner (d/n ∈ {13,15} × {ssat,usat}, plus
ASR #0 × {ssat,usat}).

Test-authoring trap: the SatQ comparisons mix signed and unsigned
magnitudes, and naive Verilog `>=` coerces the negative side into a
huge unsigned value. The SatQ functions use a sign-bit-flip offset
trick (`(x ^ 32'h8000_0000) >= (min ^ 32'h8000_0000)`) to keep the
comparisons unsigned-safe.

### 32-bit hints and miscellaneous control — Tables A5-14/A5-15  (phase 5 step 14)

The "branches and miscellaneous control" group (Table A5-13) is
`ir[15:11]==11110 && ir2[15]==1`. Inside it `ir2[12]` picks T4
(B/BL `.W`, op1 = `0x1`/`1x1`); `ir2[12]==0 && ir2[14]==0` is the T3
branch plus the op1 = `0x0` control space; `ir2[12]==0 && ir2[14]==1`
(op1 = `1x0`) is unallocated → UNDEF. `ir2[13]` (J1) is a **free bit**
for both the T3 branch and the whole control space — a T3 with J1=1 is
legal, so the dispatch must never gate on it.

In the control space `ir[9:7]==111` (cond 111x — the B page's
"Related encodings" redirect) and `op = ir[10:4]` selects:
`0111010` hints, `0111011` misc control, `011100x` MSR, `011111x` MRS
(phase 8), `1111111` UDF (step 17), anything else UNDEF. T3 branches keep their
bare `InITBlock()` guard; hints and misc have **no** IT restriction
except the four below.

**Hints (Table A5-14):** guard `hw2[10:8]==000` — anything else is the
32-bit CPS row (footnote a: the Armv7-A/R CPS forms), UNDEFINED here;
`hw2[11]` is don't-care. `op2 = hw2[7:0]`: 0 NOP, 1 YIELD, 2 WFE,
3 WFI, 4 SEV, 0x14 CSDB, `1111xxxx` DBG, everything else an
unallocated hint that executes as a NOP (§A5.2). This core has no
event register, power management or speculation model, so every
allocated member executes as a NOP — the same convention as the 16-bit
hints since phase 3. CSDB is the exception: bare `InITBlock()` →
UNPREDICTABLE → UNDEF.

**Misc control (Table A5-15):** `hw2 = 1 0 x 0 x x x x opc[3:0]
option[3:0]` — the A5-143 and DMB-page diagrams mark bits 13 and
11:8 don't-care (parenthesized), even though gas's canonical forms all
emit `8Fxx`. An earlier plan that guarded `hw2[11:8]==1111` was wrong:
it would UNDEF legal encodings like `F3BF 802F`. `opc = hw2[7:4]`:
0010 CLREX, 0100 DSB (option ≠ 0000; option 0000 is SSBB and 0100 is
PSSBB), 0101 DMB, 0110 ISB; any other opc is "UNDEFINED in Armv7-M".
Reserved option fields execute as SY, which is indistinguishable from
the NOP behaviour here. IT restrictions (spec-confirmed per section):
ISB, SSBB and PSSBB carry bare `InITBlock()` → UNDEF; DMB, DSB and
CLREX carry none. (step 16 upgrades CLREX from a plain NOP to `ClearExclusiveLocal()` — see
the exclusive memory family section).

**SEVW does not exist in DDI0403E** (Armv8-M only; gas rejects it on
cortex-m3/m4/m7), so it is out of scope. No 16-bit barrier form exists
anywhere either — even cortex-m0 gas emits the 32-bit `F3BF 8Fxx` for
`dmb`/`dsb`/`isb` — and the 16-bit hints (BF00/BF10/BF20/BF30/BF40)
have decoded as NOPs since phase 3. The DBG diagram ambiguity
(`80Fx` vs `8Fx0`) is absorbed: `80Fx` is a hint NOP either way, and
`8Fx0` has `hw2[10:8]=111` → UNDEF, consistent with the op1=000 guard.

Verified bytes (gas 13.2, cortex-m3):

| instruction | bytes | note |
|-------------|-------|------|
| `nop.w` / `yield.w` / `wfe.w` / `wfi.w` / `sev.w` | `f3af 8000`…`8004` | op2 = 0…4 |
| `csdb`      | `f3af 8014` | no `.W` needed |
| `dbg #3`    | `f3af 80f3` | op2 = `1111xxxx` |
| `clrex`     | `f3bf 8f2f` | opc = 0010 |
| `dsb` / `ssbb` / `pssbb` | `f3bf 8f4f` / `8f40` / `8f44` | opc = 0100 |
| `dmb` / `dmb #1` | `f3bf 8f5f` / `8f51` | reserved option = SY |
| `isb`       | `f3bf 8f6f` | opc = 0110 |
| unallocated hint | `f3af 8005` | hand-encoded, executes as NOP |
| CPS row / reserved opc | `f3af 8100`, `f3bf 8f3f` | hand-encoded UNDEF |

Ground truth: tb_core s71 functional (the whole group between live
flag checks, registers/N/Z/C/V and sticky Q untouched), s71b (hints
and unrestricted misc inside an IT block), s72a–m UNDEF guards (CPS
row, reserved opc, MSR/MRS/UDF/unallocated ops, and the IT-block
restrictions); coverage32 block [17] proves the decode on the SoC
32-bit fetch path.

Test-authoring traps: (1) a "CPS row" hint must keep `hw2[14:12]=000`
— `F3AF 9000` has `ir2[12]=1` and lands in the T4 B `.W` space (a real
branch, ending in BUSERR, not UNDEF); (2) MOVW/MOVT put Rd in
`ir2[11:8]`, so `F647 72FF` is `movw r2` and `movw r3,#0x7FFF` +
`movt r3,#0x7FFF` yields `0x7FFF7FFF`, not `0x7FFFFFFF`.

### Unprivileged T-variant load/store family (phase 5 step 15)

Eight instructions share the step-8 `ir[7]==0` slots with marker
`hw2[11:8] = 1110` ({P,U,W} = 110): **LDRBT, LDRHT, LDRT, LDRSBT,
LDRSHT, STRT, STRBT, STRHT**. The {G, size} slots map straight onto the
step-8 opcode table — G=000: 000 STRBT, 001 LDRBT, 010 STRHT, 011
LDRHT, 100 STRT, 101 LDRT; G=001: 001 LDRSBT, 011 LDRSHT — so the
encoding is identical to the privileged T3 form except for the marker
nibble. Each page's pseudocode is

```
if Rn == '1111' then SEE <base form> (literal);   @ loads only; stores: UNDEFINED
t = UInt(Rt);  n = UInt(Rn);
postindex = FALSE;  add = TRUE;  register_form = FALSE;
imm32 = ZeroExtend(imm8, 32);
if t IN {13,15} then UNPREDICTABLE;
```

i.e. an **unindexed add of imm8** (P=1, U=1, W=0): address = Rn + imm8,
no writeback, no post-index — exactly the marker-100 datapath with U=1,
so the RTL just lets the marker fall through with `d_ls_post`/`d_ls_wb`
at their defaults and `d_imm = ZeroExtend(imm8)`. This core has no MPU
(phase 7), so `MemU_unpriv` behaves identically to the privileged path
and every variant decodes to the same CLS_LDR/CLS_STR slots as its base
form; when the MPU lands, these eight encodings are the ones it must
gate on unprivileged access (A7-184 / B3-637).

Corners:

| form | rule |
|------|------|
| load, `Rn==15` | literal redirect — the bytes ARE the base LDRB/LDRH/LDRSB/LDRSH (literal) `.W` encodings (gas rewrites `ldrbt r0,[pc,#4]` to `F89F 0004`); existing literal arms handle them |
| store, `Rn==15` | UNDEFINED — no literal redirect exists for stores; falls to the default UNDEF |
| `t in {13,15}`, any variant | UNPREDICTABLE -> UNDEF. A load with `t==15` is **not** the PLD redirect (that needs marker `100` on the privileged form); marker `110` UNDEFs |
| markers `1000`/`1010` | unchanged UNDEFINED (`P==0 && W==0`) — s73g/h re-pin them beside the new fall-through |

Verified bytes (gas 13.2, cortex-m3):

| instruction | bytes | note |
|-------------|-------|------|
| `ldrbt r1, [r0]` | `f810 1e00` | G=000 size=001, imm8=0 |
| `ldrht r2, [r0, #8]` | `f830 2e08` | size=011 |
| `ldrt r3, [r0, #4]` | `f850 3e04` | size=101 |
| `ldrsbt r5, [r0, #1]` | `f910 5e01` | G=001 size=001, sign-extend |
| `ldrsht r6, [r0, #8]` | `f930 6e08` | G=001 size=011 |
| `strt r8, [r0, #4]` | `f840 8e04` | store word |
| `strbt r8, [r0, #12]` | `f800 8e0c` | store byte |
| `strht r8, [r0, #14]` | `f820 8e0e` | store halfword |

Ground truth: tb_core s73 functional — all eight variants between live
flag checks (N=0/Z=1/C=1/V=0 from `cmp r11,r11` must survive the whole
cluster), SRAM-based value/extension/lane checks including a
strbt/strht round trip — s73a–m UNDEF guards (t corners on every
variant, stores with Rn==15, marker 000/010 regressions) and s54i
(marker 110 now executes instead of UNDEF); coverage32 block [18]
proves the decode on the SoC 32-bit fetch path with SP-relative and
flag-immunity checks.

Test-authoring traps: (1) the mnemonic is **LDRSHT** — gas has no
`ldsht` (it rejects every spelling but `ldrsht`/`ldrsht.w`, while
objdump prints `ldrsht` for the raw `F93x` bytes); (2) gas rejects
`Rt==15` and every indexed form (register offset, writeback,
post-index) of all eight variants, so the t/Rn guards are
hand-encoded only; (3) MOVW/MOVT lane seeding — `movw r9,#0xABCD` +
`movt r9,#0` gives `0x0000ABCD`, so the halfword at `[r0,#8]` is
`0xABCD`, not `0x0000`.

### Exclusive memory family (phase 5 step 16)

Seven instructions: **LDREX / STREX** (word, A7.7.52 / A7.7.167),
**LDREXB / STREXB** (A7.7.53 / A7.7.168), **LDREXH / STREXH** (A7.7.54 /
A7.7.169) and **CLREX**.  All six memory forms live in the `11101`
group at `ir[10]==0`, `ir[9:8]==00` and `ir[6:4] in {100, 101}` — in
Table A5-22 terms the `sr_op = ir[9:5]` slots `00010` (word forms) and
`00110` (B/H forms), with `ir[4]` selecting store (0) / load (1) in
both.  Every allocated A5-22 op has `ir[9]=1`, so this subset was
unallocated there before step 16 and fell to the A5-22 arm's default
UNDEF; the dedicated arm sits before A5-22, so there is no misdecode
risk.  Note `ir[7]` is the word/B-H select (0: word with the `imm8*4`
offset, 1: B/H with the size nibble) and must NOT be constrained by the
gate — an earlier draft that required `ir[9:7]==000` silently dropped
the `E8C_`/`E8D_` forms.

| form | hw1 | hw2 | note |
|------|-----|-----|------|
| LDREX   | `11101 000 0101 Rn` | `1111 1111 imm8` | offset = imm8*4 (0–1020) |
| STREX   | `11101 000 0100 Rn` | `Rd  Rt  imm8` | offset = imm8*4 |
| LDREXB/H | `11101 000 1101 Rn` | `Rt  1111 {size} 1111` | size `0100` byte / `0101` half; no offset |
| STREXB/H | `11101 000 1100 Rn` | `Rt  1111 {size} Rd` | no offset |

CLREX is the step-14 misc-control `opc = 0010` row (`f3bf 8f2f`); step
16 keeps its NOP behaviour and adds `d_clr_excl` — `ClearExclusiveLocal()`
at `S_EXEC` on a passed condition.

**Monitor (A3.4 / A3.4.1).**  Single processor, no shareable memory in
this model, so only the *local* monitor exists: one tag,
`excl_tag[29:0] = WordAlign(addr)` plus `excl_valid`.  LDREX* runs
`SetExclusiveMonitors(address, size)` (MarkExclusiveLocal) and then the
zero-extending (B/H) load; STREX* runs `ExclusiveMonitorsPass`: tag
match → the store takes place and `Rd = 0`, otherwise **no bus access
at all** and `Rd = 1`.  A3.4.1 guarantees that "any non-aborted attempt
by the same processor to use a Store-Exclusive to modify any address"
clears the tag, so `S_STR_REQ` clears `excl_valid` on every
Store-Exclusive attempt, pass or fail.  Two IMPLEMENTATION DEFINED
choices are pinned down by tests: (1) whether the store takes place on
an address mismatch — this core stores nothing and returns status 1
(a mismatch is a software programming error; fault handling is phase
7); (2) the tagged block size — one 4-byte word per tag, so a
Store-Exclusive to a different byte of the tagged word hits.  Normal
(non-exclusive) loads and stores never clear the tag.  `LDREXD`/
`STREXD` do not exist in Armv7-M (SPEC_NOTES §3).

Corners (UNPREDICTABLE per the pages → UNDEF; gas rejects every one,
so the guards are hand-encoded):

| form | rule |
|------|------|
| loads, all sizes | `t in {13,15}` or `n == 15` |
| stores, all sizes | `d in {13,15}`, `n == 15`, `d == n` or `d == t` |
| word LDREX | hw2 `[11:8]` ≠ `1111` (reserved nibble) |
| B/H loads | hw2 low nibble ≠ `1111` (reserved) |
| B/H stores | hw2 `[11:8]` ≠ `1111`, or size nibble ∉ {`0100`, `0101`} (reserved) |

`Rn == 13` (SP) is permitted everywhere — `ldrexh r2,[sp]` assembles.

**IT-slot gating (the behavioural change of step 16).**  Before this
step only the classes dispatched through `S_EXEC` (ALU / branch / hint)
consulted the IT condition and advanced ITSTATE; LDR / STR /
block-transfer / halt slots inside an IT block executed unconditionally
and never advanced — a latent gap, since every IT-block test to date
(s71b, the s1 program) placed only ALU-class instructions inside the
block.  Step 16 makes the rule uniform (A7.3.3 / A4.2.1): every
allocated instruction decoded inside an IT block (not the IT itself —
IT-inside-IT is UNDEF'd by the decoder) is conditional on `IT[7:4]`; a
false-condition slot is skipped at `S_DEC` with no effect whatsoever
(no transfer, no writeback, no halt, no monitor tag) while ITSTATE
still advances (`IT[2:0]==000 → IT<=0`, else `IT[4:0] <= IT[4:0] << 1`
with `IT[7:5]` held — the spec's ITAdvance).  `CLS_ALU` is excluded
from both the advance and the skip at `S_DEC` because those classes
dispatch through `S_EXEC`, which advances ITSTATE unconditionally and
gates execution on `cond_pass` — skipping an ALU slot at `S_DEC` would
freeze the block (e.g. a failing `clrex` slot) and advancing it there
would advance twice.  UNDEF'd encodings keep halting unconditionally
inside IT blocks (the conditional-execution model does not cover
them); a 16-bit UDF slot that decodes cleanly is *not* an UNDEF'd
encoding — its page carries `if ConditionPassed()` — so a false-slot
`udfeq` is skipped like any other halt-class slot (s75 phase 6), and a
true-slot SVC fires (s75b, hand-encoded).  A false-slot BKPT is
skipped as a deterministic choice (the BKPT Operation has no
`ConditionPassed()` guard, but gas rejects BKPT inside IT blocks).

**IT mask ground truth (gas 13.2 + raw disassembly).**  `itstate`
loads as `{firstcond, mask}` from `ir[7:0]`; the mask bits shift up
into `IT[7:4]` as the block advances, which is what flips T/E slots:

| spelling | word | slots (firstcond EQ, Z=1) |
|----------|------|---------------------------|
| `it eq` / `it ne` | `bf08` / `bf18` | 1 slot: EQ / NE |
| `itt eq` | `bf04` | T,T |
| `ite eq` / `ite ne` | `bf0c` / `bf14` | T,E |
| `itte eq` | `bf06` | T,T,E |
| `itee eq` | `bf0e` | T,E,E |
| `itet ne` | `bf16` | T,E,T |

So `ite` is a **2-slot** block and `itte` a **3-slot** block; the mask
alone does not determine the pattern — mask `0110` is TTE with
firstcond EQ and TET with firstcond NE.  objdump annotates every
canonical IT word with "@ unpredictable <IT:eq>" — a disassembler
artifact; the gas-emitted bytes above are ground truth.

Verified bytes (gas 13.2, cortex-m3):

| instruction | bytes | note |
|-------------|-------|------|
| `ldrex r2, [r0]` | `e850 2f00` | imm8 = 0 |
| `ldrex r5, [r0, #4]` | `e850 5f01` | imm8 = 1 → offset 4 |
| `strex r3, r2, [r0]` | `e840 2300` | |
| `strex r6, r1, [r0]` | `e840 1600` | |
| `strex r10, r2, [r0, #8]` | `e840 2a02` | imm8 = 2 → offset 8 |
| `ldrexb r1, [r0]` | `e8d0 1f4f` | size nibble `0100` |
| `strexb r2, r1, [r0]` | `e8c0 1f42` | |
| `ldrexh r1, [r0]` | `e8d0 1f5f` | size nibble `0101` |
| `ldrexh r2, [sp]` | `e8dd 2f5f` | Rn = 13 |
| `strexh r2, r1, [r0]` | `e8c0 1f52` | |
| `strexh r3, r2, [sp]` | `e8cd 2f53` | |
| `clrex` | `f3bf 8f2f` | step-14 row, now clears the tag |

Ground truth: tb_core s74 word lifecycle — success / stale (monitor
back Open) / address-mismatch status values, CLREX clearing the tag, a
normal store in between leaving it intact (the following STREX hits
and visibly restores the word), and the `cmp` flags surviving the
whole cluster — s74b byte/halfword forms with zero-extension, a
cross-word mismatch (status 1, no access) and a same-word
different-byte hit — s74c..s74t the 18 hand-encoded UNDEF guards — s75
IT-slot gating across six phases (LDR/STR slots, a skipped LDREX
leaving the monitor Open, `itte` running two slots and skipping the
third, a skipped PUSH leaving SP untouched, a true-slot POP, a
false-slot UDF skipped without halting) and s75b the true-slot SVC
halt — coverage32 block [19] round-trip / stale / CLREX on the SoC
32-bit fetch path.

Test-authoring traps: (1) the mnemonics are **`ldrexb`/`strexb`/
`ldrexh`/`strexh`** — gas rejects `ldrexbs`/`ldrexhs` (the Armv7-A
spellings); (2) `svceq` does not exist ("missing expression") and bare
`svc` is rejected inside IT blocks, so the true-slot SVC image is
hand-encoded; (3) inside an IT block every instruction must carry the
matching condition suffix (`ldrexeq`, `strex ne`, `ldreq`, `streq`,
`ldreqb`, `popeq`, `pusheq`, `ldmeqia` all assemble; bare
unconditioned instructions after `it` are rejected) — and note slot 2
of `ite eq` is the **NE** slot, so "both slots run" needs `itt eq`;
(4) LDREX/STREX/CLREX are permitted in IT blocks — none of the seven
pages carries a bare `InITBlock()` restriction.

### 32-bit UDF row — op `1111111` (phase 5 step 17)

The op1 = `0x0` control space (step 14) allocates `1111111` to **UDF**
("Permanently Undefined", A7.7.194) — the 32-bit `.W` sibling of the
16-bit `DE0x` row, already decoded.  Step 14 left it UNDEF; step 17
decodes it.  Encoding T2: `hw1 = 11110 1 111 11 imm4[3:0]` (`F7F0 |
imm4`), `hw2 = 1010 imm12[11:0]` (`A000 | imm12`), with
`imm32 = ZeroExtend(imm4:imm12, 32)`.  The immediate is **for assembly
and disassembly only and ignored by hardware**, and the row is selected
by `op = ir[10:4] == 1111111` alone (the `ir[9:7]==111` control-space
redirect is automatic), so `imm4`/`imm12` need no decode and any value
of either decodes.  There is no `Rd`/`Rn`/`Rm`; the instruction touches
no register and no flag.

Operation: `if ConditionPassed() then EncodingSpecificOperations();
UNDEFINED;` — a passed condition raises the Undefined Instruction
exception.  This core models SVC/BKPT/UDF as halt causes (phase 7 turns
them into real exceptions), so a passed UDF halts with `HALT_UDF`,
exactly like the 16-bit row.  There is **no bare `InITBlock()` rule** —
the `ConditionPassed()` guard applies, so the uniform step-16 IT gating
skips a false-condition slot (no halt) and fires a true one.

Verified bytes (gas 13.2, cortex-m3):

| instruction | bytes | note |
|-------------|-------|------|
| `udf #0` / `udf #0x5a` | `de00` / `de5a` | 16-bit T1, imm8 (already decoded) |
| `udf.w #0` | `f7f0 a000` | imm4=0, imm12=0 |
| `udf.w #0x1234` | `f7f1 a234` | imm4=1 → hw1[3:0], imm12=0x234 → hw2[11:0] |
| `udf #0x1234` | `f7f1 a234` | gas picks the 32-bit form for imm16 without `.W` |
| `udf.w #0xFFFF` | `f7ff afff` | imm4=0xF, imm12=0xFFF |
| `udfeq #0` (in `it eq`) | `de00` | gas emits the 16-bit form inside IT blocks |

Ground truth: tb_core s72e (the step-14 "udf 32-bit" guard, re-pointed
from HALT_UNDEF to HALT_UDF), s76a/b (standalone decode, imm ignored —
`#0` and `#0xFFFF` both HALT_UDF), s76c (`it ne` true slot fires) and
s76d (`it eq` false slot skipped — the trailing SVC halts with HALT_SVC,
which also proves ITSTATE advanced, since a stale `in_it` would skip the
SVC too).  The 16-bit row stays covered by s3.

Test-authoring traps: (1) gas auto-selects the 32-bit form for any
imm16 operand — `udf #0x1234` needs no `.W` — but emits the 16-bit
`de00` for imm8 and inside IT blocks, so the in-IT 32-bit images are
hand-encoded; (2) the row is selected by `op` alone, so a "wrong" imm
(e.g. `F7F0 A0AF`, imm12=0xAF) still decodes — s72e relies on this;
(3) MSR (`011100x`) and MRS (`011111x`) remain UNDEF (phase 8), so the
control-space `default` arm now reads "MSR / MRS / unalloc".

### Still UNDEF in the 32-bit space (later phase-5 steps)

Plain binary immediate ops other than ADDW/SUBW/ADR, the bit-field
family and SSAT/USAT — the remaining unallocated `ir[8:4]` values —
plus MSR/MRS and the unallocated ops of the op1 = `0x0` control
space (op `011100x`, `011111x` and everything else; the UDF row
`1111111` decoded in step 17) and the
`1?10` unallocated `ir2` values in the `ir2[15]==1` branch space. The
decoder's `default` arm UNDEFs all of these.

## Deferred (later phases)

- Remaining 32-bit (`.W`) encodings — see "32-bit Thumb-2 encodings" above for
  what phase 5 decoded so far (unconditional B/BL `.W`, MOVW/MOVT, modified
  immediate, plain binary immediate ADDW/SUBW + 32-bit ADR, data processing
  (shifted register), LDR literal `.W`, LDR/STR immediate `.W`, the
  byte/halfword immediate family LDRB/LDRH/STRB/STRH/LDRSB/LDRSH `.W`, the
  load/store indexing forms — (register) offsets and T3 immediate
  post-/pre-indexed, the multiply/divide family MUL/MLA/MLS/UMULL/
  SMULL/SDIV/UDIV, the 32-bit LDM/STM family LDM/LDMIA/STM/STMIA/
  LDMDB/STMDB, the conditional branch B<c>.W T3, the bit-field
  family SBFX/UBFX/BFI/BFC, the saturating ops SSAT/USAT, the
  32-bit hints / miscellaneous control group (NOP.W/YIELD/WFE/WFI/
  SEV/CSDB/DBG and CLREX/DSB/DMB/ISB/SSBB/PSSBB), the 32-bit UDF row
  (step 17), the unprivileged
  T-variant family LDRBT/LDRHT/LDRT/LDRSBT/LDRSHT/STRT/STRBT/STRHT,
  the exclusive memory family LDREX/LDREXB/LDREXH/STREX/STREXB/STREXH/CLREX with the
  one-tag local exclusive monitor and the uniform IT-slot gating,
  and what is still UNDEF.
- Exception model (SVC/BKPT become real exceptions), NVIC, MPU. The
  MPU must gate the eight T-variant encodings on unprivileged access
  (they are the only instruction-driven `MemU_unpriv` accesses; until
  phase 7 they are identical to the privileged base forms).