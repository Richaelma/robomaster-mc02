#ifndef BSP_FLASH_H
#define BSP_FLASH_H

#include "main.h"

/* STM32H723VGT6: one 1 MiB bank, eight 128 KiB sectors. */
#define ADDR_FLASH_SECTOR_0 0x08000000u
#define ADDR_FLASH_SECTOR_1 0x08020000u
#define ADDR_FLASH_SECTOR_2 0x08040000u
#define ADDR_FLASH_SECTOR_3 0x08060000u
#define ADDR_FLASH_SECTOR_4 0x08080000u
#define ADDR_FLASH_SECTOR_5 0x080a0000u
#define ADDR_FLASH_SECTOR_6 0x080c0000u
#define ADDR_FLASH_SECTOR_7 0x080e0000u
#define FLASH_END_ADDR     0x08100000u

extern volatile uint32_t mc02_flash_error;
/* Reserve complete sectors in the linker script before using write/erase.
 * The firmware image is protected. Calls are synchronous, outside control tasks.
 * All len arguments for read/write count uint32_t words. Erase len counts sectors.
 * Write starts must be 32-byte aligned and use previously erased flash words.
 */
void flash_erase_address(uint32_t address, uint16_t len);
int8_t flash_write_single_address(uint32_t address, uint32_t *buf, uint32_t len);
/* end_address is inclusive, preserving the original API. */
int8_t flash_write_muli_address(uint32_t address, uint32_t end_address, uint32_t *buf, uint32_t len);
void flash_read(uint32_t address, uint32_t *buf, uint32_t len);
uint32_t get_next_flash_address(uint32_t address);

#endif
