/* Linker script for ARMv7-M software test programs.
 *
 * Memory layout follows the Armv7-M system address map (spec §B3.1):
 *   flash/ROM at 0x00000000 (vector table + code)
 *   SRAM      at 0x20000000
 *
 * Test programs place their vector table in the .vectors section so it lands
 * at address 0. Scratch data lives in SRAM.
 */
MEMORY
{
    FLASH (rx)  : ORIGIN = 0x00000000, LENGTH = 256K
    SRAM  (rwx) : ORIGIN = 0x20000000, LENGTH = 64K
}

/* Top of the 64K SRAM: default initial MSP for test vector tables. */
__stack_top = ORIGIN(SRAM) + LENGTH(SRAM);

SECTIONS
{
    .text : {
        KEEP(*(.vectors))
        *(.text*)
        *(.rodata*)
        . = ALIGN(4);
    } > FLASH = 0

    /* Initialized data: stored in flash (LMA), copied to SRAM (VMA) by
     * startup code once the exception/reset phase exists. */
    _sidata = LOADADDR(.data);
    .data : {
        . = ALIGN(4);
        _sdata = .;
        *(.data*)
        . = ALIGN(4);
        _edata = .;
    } > SRAM AT > FLASH

    .bss (NOLOAD) : {
        . = ALIGN(4);
        _sbss = .;
        *(.bss*)
        *(COMMON)
        . = ALIGN(4);
        _ebss = .;
    } > SRAM

    /DISCARD/ : {
        *(.comment)
        *(.note*)
        *(.ARM.attributes)
        *(.ARM.exidx*)
    }
}