#include "bsp_flash.h"
#include <string.h>

volatile uint32_t mc02_flash_error;
extern uint32_t _sidata, _sdata, _edata;

static uint32_t ImageEnd(void)
{
    return (uint32_t)(uintptr_t)&_sidata +
           (uint32_t)((uintptr_t)&_edata - (uintptr_t)&_sdata);
}

uint32_t get_next_flash_address(uint32_t address)
{
    if (address < FLASH_BASE || address >= FLASH_END_ADDR)
        return 0;
    return FLASH_BASE + (((address - FLASH_BASE) / FLASH_SECTOR_SIZE) + 1u) * FLASH_SECTOR_SIZE;
}

void flash_erase_address(uint32_t address, uint16_t len)
{
    mc02_flash_error = HAL_ERROR;
    if (address < ImageEnd() || address >= FLASH_END_ADDR ||
        (address - FLASH_BASE) % FLASH_SECTOR_SIZE != 0 || !len ||
        len > (FLASH_END_ADDR - address) / FLASH_SECTOR_SIZE)
        return;
    FLASH_EraseInitTypeDef erase = {
        .TypeErase = FLASH_TYPEERASE_SECTORS,
        .Banks = FLASH_BANK_1,
        .Sector = (address - FLASH_BASE) / FLASH_SECTOR_SIZE,
        .NbSectors = len,
        .VoltageRange = FLASH_VOLTAGE_RANGE_3,
    };
    uint32_t sector_error;
    if (HAL_FLASH_Unlock() != HAL_OK)
        return;
    HAL_StatusTypeDef status = HAL_FLASHEx_Erase(&erase, &sector_error);
    mc02_flash_error = status == HAL_OK ? 0 : HAL_FLASH_GetError();
    HAL_FLASH_Lock();
}

int8_t flash_write_muli_address(uint32_t address, uint32_t end_address, uint32_t *buf, uint32_t len)
{
    mc02_flash_error = HAL_ERROR;
    if (address < ImageEnd() || address >= FLASH_END_ADDR || address % 32u != 0 ||
        end_address < address || end_address >= FLASH_END_ADDR || !len ||
        len > (end_address - address + 1u) / 4u ||
        ((len + 7u) / 8u) > (end_address - address + 1u) / 32u)
        return -1;
    if (HAL_FLASH_Unlock() != HAL_OK)
        return -1;
    HAL_StatusTypeDef status = HAL_OK;
    while (len && status == HAL_OK)
    {
        uint32_t word[8] __attribute__((aligned(32)));
        const uint32_t count = len < 8u ? len : 8u;
        memset(word, 0xff, sizeof(word));
        memcpy(word, buf, count * sizeof(uint32_t));
        status = HAL_FLASH_Program(FLASH_TYPEPROGRAM_FLASHWORD, address, (uint32_t)(uintptr_t)word);
        address += sizeof(word);
        buf += count;
        len -= count;
    }
    mc02_flash_error = status == HAL_OK ? 0 : HAL_FLASH_GetError();
    HAL_FLASH_Lock();
    return status == HAL_OK ? 0 : -1;
}

int8_t flash_write_single_address(uint32_t address, uint32_t *buf, uint32_t len)
{
    uint32_t next = get_next_flash_address(address);
    if (!next)
        return -1;
    return flash_write_muli_address(address, next - 1u, buf, len);
}

void flash_read(uint32_t address, uint32_t *buf, uint32_t len)
{
    mc02_flash_error = HAL_ERROR;
    if (address < FLASH_BASE || address >= FLASH_END_ADDR || address % 4u ||
        len > (FLASH_END_ADDR - address) / 4u)
        return;
    memcpy(buf, (const void *)(uintptr_t)address, len * sizeof(uint32_t));
    mc02_flash_error = 0;
}
