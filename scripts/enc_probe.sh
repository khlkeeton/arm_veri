#!/bin/bash
# Definitive byte-level ground truth: assemble each instruction, disassemble to
# show raw bytes + mnemonic. Resolves ambiguous field positions.
export PATH=$HOME/tools/arm/arm-gnu-toolchain-13.2.Rel1-x86_64-arm-none-eabi/bin:$PATH
W=$(mktemp -d)
cd $W

cat > p.s <<'EOF'
    .syntax unified
    .text
    .thumb
    .global start
start:
    @ --- BX / BLX register field width ---
    bx    r0
    bx    r7
    bx    r14
    bx    lr
    blx   r0
    blx   r14
    blx   lr
    @ --- SXTB family Rm/Rd positions ---
    sxtb  r0, r1
    sxtb  r3, r5
    sxth  r0, r1
    uxtb  r0, r1
    uxth  r0, r1
    rev   r0, r1
    rev16 r0, r1
    revsh r0, r1
    @ --- register data-proc (overlap forms) ---
    and   r0, r1, r0
    eor   r0, r1, r0
    orr   r0, r1, r0
    bic   r0, r0, r1
    mvn   r0, r1
    mul   r0, r2, r0
    rsb   r0, r1, #0
    lsl   r0, r0, r1
    lsr   r0, r0, r1
    asr   r0, r0, r1
    adc   r0, r1
    sbc   r0, r1
    tst   r0, r1
    teq   r0, r1
    cmn   r0, r1
    @ --- ADD/SUB/MOV register T1 vs T2 ---
    add   r0, r1
    add   r8, r9
    sub   r0, r1
    mov   r0, r1
    mov   r8, r9
    cmp   r0, r1
    @ --- immediate data-proc ---
    lsl   r0, r1, #3
    lsr   r0, r1, #3
    asr   r0, r1, #3
    mov   r0, #255
    cmp   r0, #7
    add   r0, #3
    sub   r0, #3
    add   r0, #100
    sub   r0, #100
    @ --- loads/stores ---
    str   r2, [r3]
    strh  r2, [r3]
    strb  r2, [r3]
    ldrsb r2, [r3, r0]
    ldr   r2, [r3]
    ldrh  r2, [r3]
    ldrb  r2, [r3]
    ldrsh r2, [r3, r0]
    str   r2, [r3, #4]
    ldr   r2, [r3, #4]
    strb  r2, [r3, #7]
    ldrb  r2, [r3, #7]
    strh  r2, [r3, #6]
    ldrh  r2, [r3, #6]
    str   r2, [sp, #12]
    ldr   r2, [sp, #12]
    ldr   r2, [pc, #8]
    add   r0, sp, #12
    sub   sp, #12
    add   sp, #12
    @ --- misc 16-bit ---
    cbz   r0, tgt
    cbnz  r0, tgt
    push  {r4, r5, lr}
    pop   {r4, r5, pc}
    stmia r1!, {r2, r3}
    ldmia r0!, {r1, r2}
    nop
    bkpt  1
    svc   1
    @ --- IT ---
    ite   eq
    moveq r0, #1
    movne r0, #2
    @ --- branches ---
    b     tgt
    bne   tgt
    beq   tgt
    .align 2
tgt:
    b     tgt
EOF

arm-none-eabi-as -mcpu=cortex-m3 -mthumb -EL -o p.o p.s 2>err.log
echo "=== assembler messages ==="
cat err.log
echo "=== disassembly (bytes + mnemonic) ==="
arm-none-eabi-objdump -d p.o
rm -rf $W