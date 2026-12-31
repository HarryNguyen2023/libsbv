#include <stdio.h>
#include <string.h>

#include "sbv.h"
#include "sbv_system.h"
#ifdef STM32F1xx
#include "sbv_system_stm32f1xx.h"
#elif defined STM32F4xx
#include "sbv_system_stm32f4xx.h"
#endif /* STM32F1xx */

sbv_system_hw_cb_t sbv_system_hw_cb = {
#ifdef STM32F1xx
    .sbv_system_get_uid     = sbv_system_stm32f1xx_get_uid,
    .sbv_system_reset       = sbv_system_stm32f1xx_reset,
    .sbv_system_application_shift_to_addr = sbv_system_stm32f1xx_application_shift_to_addr,
    .sbv_system_delay       = sbv_system_stm32f1xx_delay,
    .sbv_system_set_time    = sbv_system_stm32f1xx_set_time,
    .sbv_system_get_time    = sbv_system_stm32f1xx_get_time,
#elif defined STM32F4xx
    .sbv_system_get_uid     = sbv_system_stm32f4xx_get_uid,
    .sbv_system_reset       = sbv_system_stm32f4xx_reset,
    .sbv_system_application_shift_to_addr = sbv_system_stm32f4xx_application_shift_to_addr,
    .sbv_system_delay       = sbv_system_stm32f4xx_delay,
    .sbv_system_set_time    = sbv_system_stm32f4xx_set_time,
    .sbv_system_get_time    = sbv_system_stm32f4xx_get_time,
#endif /* STM32F1xx */
};

int
sbv_system_get_uid (uint32_t uid[]) {
    if (sbv_system_hw_cb.sbv_system_get_uid) {
        return (sbv_system_hw_cb.sbv_system_get_uid) (uid);
    }

    return SBV_ERROR;
}

void
sbv_system_reset (void) {
    if (sbv_system_hw_cb.sbv_system_reset) {
        return (sbv_system_hw_cb.sbv_system_reset) ();
    }
}

void
sbv_system_application_shift_to_addr (uint32_t new_app_addr) {
    if (sbv_system_hw_cb.sbv_system_application_shift_to_addr) {
        return (sbv_system_hw_cb.sbv_system_application_shift_to_addr) (new_app_addr);
    }
}

void
sbv_system_delay (uint32_t delay_ms) {
    if (sbv_system_hw_cb.sbv_system_delay) {
        return (sbv_system_hw_cb.sbv_system_delay) (delay_ms);
    }
}

int
sbv_system_set_time (sbv_rtc_date_t *date, sbv_rtc_time_t *time) {
    if (sbv_system_hw_cb.sbv_system_set_time) {
        return (sbv_system_hw_cb.sbv_system_set_time) (date, time);
    }

    return SBV_ERROR;
}

int
sbv_system_get_time (sbv_rtc_date_t *date, sbv_rtc_time_t *time) {
    if (sbv_system_hw_cb.sbv_system_get_time) {
        return (sbv_system_hw_cb.sbv_system_get_time) (date, time);
    }

    return SBV_ERROR;
}
