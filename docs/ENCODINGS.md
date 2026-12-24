# Verified 16-bit Thumb Encodings (Phase 3 reference)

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

## Group 00xx — shift / add / sub / mov / cmp  (Table A5-2)

`bits[15:14]=00`, `opcode=bits[13:9]`. Field notes: `imm5=[10:6]`, `Rm=[5:3]`,
`Rd/Rn=[2:0]` unless stated.

| opcode (bits[13:9]) | Instruction      | Encoding                          | Operation |
|---------------------|------------------|-----------------------------------|-----------|
| `00000`             | LSL (imm)        | `00000 imm5 Rm Rd`                | Rd = Rm << imm5 |
| `00000`+`[8:6]=000` | MOV (reg) T1     | `0000000000 0 dma` (5-bit)        | Rd = Rm (sets flags) |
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
- `bits[9:8]=01`, `bit7=0` → **CMP (reg) T2**: `01000101 N Rm[6:3] Rn[2:0]`,
  n = {N, Rn}, m = Rm. (flags)
- `bits[9:8]=10` → **MOV (reg) T2**: `01000110 D Rm[6:3] Rd[2:0]`,
  d = {D, Rd}, m = Rm. (no flags) — `mov r0,r1`=`0x4608`, `mov r8,r9`=`0x46c8`.
- `bits[9:7]=110` → **BX**: `01000111 0 Rm[6:3] 000`, m = Rm. — `bx r0`=`0x4700`,
  `bx r7`=`0x4738`, `bx lr`=`0x4770`. Equivalent: `0x4700 | (Rm<<3)`.
- `bits[9:7]=111` → **BLX (reg)**: `01000111 1 Rm[6:3] 000`. — `blx r0`=`0x4780`,
  `blx lr`=`0x47f0`. Equivalent: `0x4780 | (Rm<<3)`. BLX sets
  `LR = (epc+4)<31:1> : '1'` then branches to Rm.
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
| LDR (literal)   | `01001 Rt[10:8] imm8[7:0]` | addr=Align(epc+4,4)+ZeroExtend(imm8:'00') |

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
| B (uncond) T1 | `11100 imm11[10:0]` | target=(epc+4)+SignExtend(imm11:'0',32) |
| B (cond) T1   | `1101 cond[11:8] imm8[7:0]` | target=(epc+4)+SignExtend(imm8:'0',32) (9-bit signed) |
| CBZ  | `1011 0 0 i[9] 1 imm5[7:3] Rn[2:0]` | target=(epc+4)+ZeroExtend(i:imm5:'0') |
| CBNZ | `1011 1 0 i 1 imm5 Rn` | same, branch iff Rn!=0 |
| BX / BLX | see Group 010001 | |

cond codes (Table A7-1): `0000` EQ, `0001` NE, `0010` CS/HS, `0011` CC/LO,
`0100` MI, `0101` PL, `0110` VS, `0111` VC, `1000` HI, `1001` LS, `1010` GE,
`1011` LT, `1100` GT, `1101` LE, `1110` AL, `1111` NV.

## IT / hints / misc

| Instruction | Encoding | Notes |
|-------------|----------|-------|
| IT | `10111111 firstcond[7:4] mask[3:0]` | mask!=0, firstcond!=1111. ITSTATE=firstcond:mask |
| NOP | `1011111100000000` (0xBF00) | hint |
| SVC | `11011111 imm8[7:0]` | Supervisor Call |
| BKPT | `10111110 imm8[7:0]` | Breakpoint |
| UDF | `11011110 imm8[7:0]` | Permanently UNDEFINED |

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

## Deferred (later phases)

- 32-bit (`.W`) encodings (T2/T3/T4 forms) — require a second fetch half.
- ADR (PC-relative, `Align(PC,4)` base) — rare; software uses LDR literal.
- Coprocessor / barrier hints other than NOP.