/* PY32F030K28: 64 KB flash, 8 KB RAM */

ENTRY(Reset_Handler)

MEMORY
{
    FLASH (rx)  : ORIGIN = 0x08000000, LENGTH = 64K
    RAM   (rwx) : ORIGIN = 0x20000000, LENGTH = 8K
}

_estack = ORIGIN(RAM) + LENGTH(RAM);

SECTIONS
{
    .text :
    {
        KEEP(*(.vectors))    /* 0x08000000 */
        KEEP(*(.fwheader))   /* 0x080000C0 = NOU3_MCU_FW_HEADER_ADDR */
        *(.text*)
        *(.rodata*)
        . = ALIGN(4);
    } > FLASH

    _sidata = LOADADDR(.data);

    /* The ESP32 link block must be the first thing in RAM
       (NOU3_MCU_LINK_ADDR). It is cleared by main(), not by the bss loop. */
    .link (NOLOAD) :
    {
        KEEP(*(.link))
        . = ALIGN(4);
    } > RAM

    .data :
    {
        _sdata = .;
        *(.data*)
        . = ALIGN(4);
        _edata = .;
    } > RAM AT > FLASH

    .bss (NOLOAD) :
    {
        _sbss = .;
        *(.bss*)
        *(COMMON)
        . = ALIGN(4);
        _ebss = .;
    } > RAM

    /DISCARD/ :
    {
        *(.ARM.exidx*)
        *(.ARM.attributes)
        *(.comment)
    }
}
