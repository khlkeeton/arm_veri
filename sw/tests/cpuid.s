@ =============================================================================
@ cpuid.s — Phase-6a software test: SCS CPUID register end-to-end.
@
@ Reads CPUID (0xE000ED00) through the SoC bus (core -> arm_bus -> arm_scs),
@ checks the implementation ID word and its individual fields, verifies the
@ register is read-only (a write is accepted with no bus error and ignored),
@ and prints PASS / FAIL to the UART.
@
@ Expected CPUID = 0x410F1232 (parameter CPUID_VAL in rtl/arm_scs.v):
@   IMPLEMENTER[31:24] = 0x41 (Arm), VARIANT[23:20] = 0,
@   ARCHITECTURE[19:16] = 0xF (fixed), PARTNO[15:4] = 0x123 (project-
@   specific), REVISION[3:0] = 2.
@ =============================================================================
    .syntax unified

    @ Print one character (low byte of \ch) on the UART. Clobbers r0/r1 and
    @ the flags. 0x40000000 = 1 << 30, built with movs+lsls (16-bit subset).
    .macro PUTC ch
        movs r0, #1
        lsls r0, #30
        movs r1, #\ch
        strb r1, [r0]
    .endm

    .equ CPUID_ADDR, 0xE000ED00
    .equ CPUID_VAL,  0x410F1232

    .section .vectors, "a"
    .word __stack_top            @ initial MSP = top of the 64K SRAM
    .word reset + 1              @ reset vector (Thumb bit set)

    .section .text
    .align 2
    .global reset
    .type reset, function
reset:
    @ r0 = &CPUID
    movw r0, #:lower16:CPUID_ADDR
    movt r0, #:upper16:CPUID_ADDR
    ldr  r1, [r0]               @ r1 = CPUID

    @ whole word == expected
    movw r2, #:lower16:CPUID_VAL
    movt r2, #:upper16:CPUID_VAL
    cmp  r1, r2
    bne  fail

    @ IMPLEMENTER field [31:24] == 0x41
    lsrs r3, r1, #24
    cmp  r3, #0x41
    bne  fail

    @ ARCHITECTURE field [19:16] == 0xF
    lsrs r3, r1, #16
    and  r3, r3, #0xF
    cmp  r3, #0xF
    bne  fail

    @ PARTNO field [15:4] == 0x123 — compare the whole [31:4] span
    @ (IMPLEMENTER/VARIANT/ARCHITECTURE/PARTNO) shifted down, against a
    @ register-built constant: 0x123 is not an encodable immediate
    @ (neither T1 nor the .W modified-immediate form), so a bare
    @ "cmp r3, #0x123" does not assemble.
    lsrs r3, r1, #4
    movw r6, #:lower16:0x0410F123
    movt r6, #:upper16:0x0410F123
    cmp  r3, r6
    bne  fail

    @ REVISION field [3:0] == 2
    and  r3, r1, #0xF
    cmp  r3, #2
    bne  fail

    @ RO behaviour: scribble the register, reload — must be unchanged
    movw r4, #:lower16:0xDEADBEEF
    movt r4, #:upper16:0xDEADBEEF
    str  r4, [r0]
    ldr  r5, [r0]
    cmp  r5, r2
    bne  fail

    @ PASS
    PUTC 80
    PUTC 65
    PUTC 83
    PUTC 83
    b    done
fail:
    PUTC 70
    PUTC 65
    PUTC 73
    PUTC 76
done:
    svc  #0
