#ifndef SBV_FLASH_STM32F4XX_H
#define SBV_FLASH_STM32F4XX_H

#include "sbv.h"

#define SBV_FLASH_PAGE_SIZE       (1024u)
#define SBV_FLASH_LOG_BASE_ADDR   (0x08060000u)

int
sbv_flash_stm32f4xx_erase_page(uint32_t page_addr, uint16_t pages_num);
int
sbv_flash_stm32f4xx_write_page (uint8_t *data, uint32_t data_length, uint32_t page_addr);

#endif /* SBV_FLASH_STM32F4XX_H */