/*
 * Atmel ATSAMG55J19 / ATSAMG55G19 Linker Script
 * Strictly compatible with Valve Watchman v3 Partition Table @ 0x0047E000:
 *   0x00400000 - 0x00411FFF ( 72 KB): bootloader   (PRESERVED!)
 *   0x00412000 - 0x00443FFF (200 KB): application  (THIS FIRMWARE)
 *   0x00444000 - 0x00457FFF ( 80 KB): ice40_image  (PRESERVED!)
 *   0x00458000 - 0x00479FFF (136 KB): scratchpad   (reserved for OTA)
 *   0x0047A000 - 0x0047BFFF (  8 KB): trackpad     (reused on Tracker 3.0 for Lightroom base poses!)
 *   0x0047C000 - 0x0047DFFF (  8 KB): stored_conf  (PRESERVED - factory sensor & IMU JSON!)
 *   0x0047E000 - 0x0047FFFF (  8 KB): descriptors  (PRESERVED - partition table!)
 */

MEMORY
{
    FLASH (rx)  : ORIGIN = 0x00412000, LENGTH = 200K
    SRAM  (rwx) : ORIGIN = 0x20000000, LENGTH = 159K
}

ENTRY(Reset_Handler)

_estack = ORIGIN(SRAM) + LENGTH(SRAM);

SECTIONS
{
    .isr_vector :
    {
        . = ALIGN(256);
        KEEP(*(.isr_vector))
        . = ALIGN(4);
    } > FLASH

    .text :
    {
        . = ALIGN(4);
        *(.text*)
        *(.rodata*)
        . = ALIGN(4);
        _etext = .;
    } > FLASH

    _sidata = LOADADDR(.data);

    .data :
    {
        . = ALIGN(4);
        _sdata = .;
        *(.data*)
        *(.ramfunc*)
        . = ALIGN(4);
        _edata = .;
    } > SRAM AT > FLASH

    .bss (NOLOAD) :
    {
        . = ALIGN(4);
        _sbss = .;
        *(.bss*)
        *(COMMON)
        . = ALIGN(4);
        _ebss = .;
    } > SRAM

    . = ALIGN(8);
    _end = .;
    PROVIDE(end = _end);
}



