/* Based on framework-arduinoadafruitnrf52-seeed's nrf52840_s140_v7.ld with a
 * fixed top-of-RAM RETAINED region for the .noinit (NOLOAD) crash/freeze
 * flight recorder and boot-loop guard.
 *
 * SRAM map (256 KB: 0x20000000..0x20040000):
 *   0x20000000..0x20006000 : S140 SoftDevice RAM (24 KB)
 *   0x20006000..0x2003B000 : App .data/.bss/heap + 2 KB MSP stack (212 KB)
 *   0x2003B000..0x2003C000 : RETAINED .noinit (NOLOAD) (4 KB, safely above
 *                            bootloader 0x20008000 .data/.bss)
 *   0x2003C000..0x20040000 : Reserved for bootloader MSP stack (16 KB)
 */

SEARCH_DIR(.)
GROUP(-lgcc -lc -lnosys)

MEMORY
{
    FLASH (rx)     : ORIGIN = 0x27000,    LENGTH = 0xED000 - 0x27000
    RAM (rwx)      : ORIGIN = 0x20006000, LENGTH = 0x2003B000 - 0x20006000
    RETAINED (rwx) : ORIGIN = 0x2003B000, LENGTH = 0x1000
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
    } > RETAINED

    ASSERT(__StackTop <= ORIGIN(RETAINED), "App stack overlaps RETAINED region")
    ASSERT(__noinit_end__ <= ORIGIN(RETAINED) + LENGTH(RETAINED), "RETAINED region overflowed")
} INSERT AFTER .heap;

INCLUDE "nrf52_common.ld"
