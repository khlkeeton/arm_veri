@ =============================================================================
@ smoke.s — Phase-3 software smoke test.
@
@ Verifies the whole S-test pipeline: build_sw.sh (as/ld/objcopy/bin2memh),
@ tb_soc.v (image load, reset vectors, core fetch of halfwords at both lane
@ positions), the UART byte-store path, and the PASS-marker protocol.
@
@ Prints "PASS" to the UART data register (0x40000000) and SVC-halts.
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

    .section .vectors, "a"
    .word __stack_top            @ initial MSP = top of the 64K SRAM
    .word reset + 1              @ reset vector (Thumb bit set)

    .section .text
    .align 2
    .global reset
    .type reset, function
reset:
    PUTC 80                      @ 'P'
    PUTC 65                      @ 'A'
    PUTC 83                      @ 'S'
    PUTC 83                      @ 'S'
    svc  #0                      @ tb_soc finishes on the 4th byte
