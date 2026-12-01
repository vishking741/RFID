/*
 * PicoSoC linker script - Phase 4 periodic RFID scanner
 *
 * CPU reset PC : 0x0028_0000
 * CPU IRQ PC   : 0x0028_0010
 * Main text    : 0x0028_0020
 * SRAM         : 16 KiB, 0x0000_0000 .. 0x0000_3FFF
 *
 * Program text is executed directly from the CPU-visible XIP address space.
 * Initialized .data is copied from its FLASH load address into SRAM by
 * start.S. .bss resides only in SRAM.
 */

OUTPUT_ARCH(riscv)
ENTRY(start)

MEMORY
{
    RAM   (rwx) : ORIGIN = 0x00000000, LENGTH = 0x00004000
    FLASH (rx)  : ORIGIN = 0x00280000, LENGTH = 0x00180000
}

SECTIONS
{
    /* ------------------------------------------------------------------ */
    /* Fixed PicoRV32 reset vector: exactly 0x0028_0000.                  */
    /* ------------------------------------------------------------------ */
    .text.start 0x00280000 : ALIGN(4)
    {
        KEEP(*(.text.start))
    } > FLASH

    /* ------------------------------------------------------------------ */
    /* Fixed PicoRV32 IRQ vector: exactly 0x0028_0010.                   */
    /* ------------------------------------------------------------------ */
    .text.irq 0x00280010 : ALIGN(4)
    {
        KEEP(*(.text.irq))
    } > FLASH

    /* ------------------------------------------------------------------ */
    /* Normal program text starts immediately after the vector area.      */
    /* ------------------------------------------------------------------ */
    .text 0x00280020 : ALIGN(4)
    {
        *(.text)
        *(.text.*)
        *(.rodata)
        *(.rodata.*)
        *(.srodata)
        *(.srodata.*)
        . = ALIGN(4);
        _etext = .;
    } > FLASH

    /* ------------------------------------------------------------------ */
    /* Initialized data: VMA in SRAM, LMA in XIP FLASH.                  */
    /* ------------------------------------------------------------------ */
    .data : ALIGN(4)
    {
        _sdata = .;
        *(.data)
        *(.data.*)
        *(.sdata)
        *(.sdata.*)
        . = ALIGN(4);
        _edata = .;
    } > RAM AT > FLASH

    _sidata = LOADADDR(.data);

    /* GCC small-data anchor. */
    __global_pointer$ = _sdata + 0x800;

    /* ------------------------------------------------------------------ */
    /* Uninitialized data in SRAM.                                        */
    /* ------------------------------------------------------------------ */
    .bss (NOLOAD) : ALIGN(4)
    {
        _sbss = .;
        *(.bss)
        *(.bss.*)
        *(.sbss)
        *(.sbss.*)
        *(COMMON)
        . = ALIGN(4);
        _ebss = .;
    } > RAM

    /* Remaining RAM is available conceptually for heap/stack.            */
    .heap (NOLOAD) : ALIGN(4)
    {
        _heap_start = .;
        _heap_end = ORIGIN(RAM) + LENGTH(RAM);
    } > RAM

    /* Down-growing stack begins at the top of SRAM. */
    _stack_top = ORIGIN(RAM) + LENGTH(RAM);

    /* ------------------------------------------------------------------ */
    /* Required layout checks.                                            */
    /* ------------------------------------------------------------------ */
    ASSERT(ADDR(.text.start) == 0x00280000,
           "Reset vector is not at 0x00280000")

    ASSERT(ADDR(.text.irq) == 0x00280010,
           "IRQ vector is not at 0x00280010")

    ASSERT(SIZEOF(.text.start) == 16,
           "Reset stub must be exactly 16 bytes")

    ASSERT(SIZEOF(.text.irq) == 16,
           "IRQ stub must be exactly 16 bytes")

    ASSERT(ADDR(.text.irq) + SIZEOF(.text.irq) <= ADDR(.text),
           "IRQ stub overlaps main text")

    ASSERT(_ebss <= _stack_top,
           "RAM overflow: .data/.bss exceed 16 KiB SRAM")
}
