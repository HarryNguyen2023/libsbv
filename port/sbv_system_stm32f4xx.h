#ifndef SBV_SYSTEM_STM32F4XX_H
#define SBV_SYSTEM_STM32F4XX_H

#include "stm32f4xx_hal_rtc.h"

int
sbv_system_stm32f4xx_get_uid (uint32_t uid[]);
void
sbv_system_stm32f4xx_reset (void);
void
sbv_system_stm32f4xx_application_shift_to_addr (uint32_t new_app_addr);
void
sbv_system_stm32f4xx_delay (uint32_t delay_ms);
int
sbv_system_stm32f4xx_set_time(sbv_rtc_date_t *date, sbv_rtc_time_t *time);
int
sbv_system_stm32f4xx_get_time(sbv_rtc_date_t *date, sbv_rtc_time_t *time);

#endif /* SBV_SYSTEM_STM32F4XX_H */