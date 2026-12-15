/* tiny-gpu v0.1 device linker script
 * Kernel image region: 0x80000000 - 0x80FFFFFF (read/execute only)
 * First word (0x80000000) is reserved for the fixed tg.exit stub (0x0000000b).
 */

OUTPUT_ARCH(riscv)
ENTRY(_exit_stub)

MEMORY
{
    IMAGE (rx) : ORIGIN = 0x80000000, LENGTH = 16M
}

SECTIONS
{
    . = ORIGIN(IMAGE);

    .text.exit_stub : ALIGN(4)
    {
        KEEP(*(.text.exit_stub))
    } > IMAGE

    .text : ALIGN(4)
    {
        *(.text.startup*)
        *(.text*)
    } > IMAGE

    .rodata : ALIGN(16)
    {
        *(.rodata*)
        *(.srodata*)
    } > IMAGE

    /* Device images have no writable image data per docs/architecture.md Section 3. */
    .data : ALIGN(4)
    {
        *(.data*)
        *(.sdata*)
    } > IMAGE
    ASSERT(SIZEOF(.data) == 0, "tiny-gpu kernel image must not contain writable .data")

    .bss (NOLOAD) : ALIGN(4)
    {
        *(.bss*)
        *(.sbss*)
        *(COMMON)
    } > IMAGE
    ASSERT(SIZEOF(.bss) == 0, "tiny-gpu kernel image must not contain writable .bss")

    /DISCARD/ :
    {
        *(.comment)
        *(.eh_frame*)
        *(.note*)
        *(.riscv.attributes)
    }
}
