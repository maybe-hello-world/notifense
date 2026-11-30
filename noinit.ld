/* Based on framework-arduinoadafruitnrf52-seeed's nrf52840_s140_v6.ld with an
 * added .noinit (NOLOAD) RAM section after .bss (and before .heap) for the
 * retained crash/freeze flight recorder.
 */

SEARCH_DIR(.)
GROUP(-lgcc -lc -lnosys)

MEMORY
{
    FLASH (rx) : ORIGIN = 0x26000, LENGTH = 0xED000 - 0x26000
    RAM (rwx)  : ORIGIN = 0x20006000, LENGTH = 0x20040000 - 0x20006000
}

SECTIONS
{
    . = ALIGN(4);
    .svc_data :
    {
        PROVIDE(__start_svc_data = .);
        KEEP(*(.svc_data))
        PROVIDE(__stop_svc_data = .);
    } > RAM

    .fs_data :
    {
        PROVIDE(__start_fs_data = .);
        KEEP(*(.fs_data))
        PROVIDE(__stop_fs_data = .);
    } > RAM
} INSERT AFTER .data;

SECTIONS
{
    .noinit (NOLOAD) :
    {
        . = ALIGN(4);
        __noinit_start__ = .;
        KEEP(*(.noinit*))
        . = ALIGN(4);
        __noinit_end__ = .;
    } > RAM
} INSERT AFTER .bss;

INCLUDE "nrf52_common.ld"
