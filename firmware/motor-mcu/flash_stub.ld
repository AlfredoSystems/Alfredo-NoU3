/* The flash loader stub runs from the bottom of PY32 RAM while the core is
   halted and the real firmware is not running. See flash_stub.c. */

ENTRY(stub_entry)

MEMORY
{
    RAM (rwx) : ORIGIN = 0x20000000, LENGTH = 1K
}

SECTIONS
{
    .text :
    {
        KEEP(*(.entry))   /* stub_entry must be at 0x20000000 */
        *(.text*)
        *(.rodata*)
        . = ALIGN(4);
    } > RAM

    /DISCARD/ :
    {
        *(.ARM.exidx*)
        *(.ARM.attributes)
        *(.comment)
    }
}
