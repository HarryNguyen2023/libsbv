#include <string.h>

#include "sbv.h"
#include "sbv_log.h"
#include "sbv_flash_stm32f4xx.h"

int
sbv_flash_stm32f4xx_erase_page(uint32_t page_addr, uint16_t pages_num) {
    FLASH_EraseInitTypeDef erase = {0};
    uint32_t erase_error = 0;
    int ret;

    if (page_addr != SBV_FLASH_LOG_BASE_ADDR || pages_num != 1) {
        LOG_ERROR("Unsupported F4 flash erase range");
        return SBV_ERROR;
    }

    ret = HAL_FLASH_Unlock();
    if (ret != HAL_OK) {
        LOG_ERROR("Failed to unlock flash");
        return ret;
    }

    erase.TypeErase = FLASH_TYPEERASE_SECTORS;
    erase.Sector = FLASH_SECTOR_7;
    erase.NbSectors = 1;
    erase.VoltageRange = FLASH_VOLTAGE_RANGE_3;
    ret = HAL_FLASHEx_Erase(&erase, &erase_error);
    HAL_FLASH_Lock();

    if (ret != HAL_OK) {
        LOG_ERROR("Failed to erase flash sector 7, error %lu", erase_error);
        return ret;
    }

    return SBV_OK;
}

int
sbv_flash_stm32f4xx_write_page(uint8_t *data, uint32_t data_length, uint32_t page_addr) {
    uint32_t address;
    int ret;

    if (!data || data_length == 0 || data_length > SBV_FLASH_PAGE_SIZE
        || page_addr != SBV_FLASH_LOG_BASE_ADDR) {
        LOG_ERROR("Invalid F4 flash write range");
        return SBV_ERROR;
    }

    ret = HAL_FLASH_Unlock();
    if (ret != HAL_OK) {
        LOG_ERROR("Failed to unlock flash");
        return ret;
    }

    for (address = 0; address < data_length; address += sizeof(uint32_t)) {
        uint32_t word = 0xFFFFFFFFu;
        uint32_t bytes = data_length - address;
        if (bytes > sizeof(word)) {
            bytes = sizeof(word);
        }
        memcpy(&word, &data[address], bytes);

        ret = HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD,
                                SBV_FLASH_LOG_BASE_ADDR + address, word);
        if (ret != HAL_OK) {
            LOG_ERROR("Failed to program flash at address 0x%08lx",
                      SBV_FLASH_LOG_BASE_ADDR + address);
            HAL_FLASH_Lock();
            return ret;
        }
    }

    HAL_FLASH_Lock();
    return SBV_OK;
}
