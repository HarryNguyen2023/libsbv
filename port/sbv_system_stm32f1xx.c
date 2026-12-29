#include <stdio.h>
#include <string.h>
#include <stdlib.h>

#include "sbv.h"
#include "sbv_log.h"
#include "sbv_system.h"
#include "sbv_system_stm32f1xx.h"

// extern RTC_HandleTypeDef hrtc;

int
sbv_system_stm32f1xx_get_uid (uint32_t uid[]) {
    uid[0] = HAL_GetUIDw0();
    uid[1] = HAL_GetUIDw1();
    uid[2] = HAL_GetUIDw2();
    return 0;
}

void
sbv_system_stm32f1xx_reset (void) {
    LOG_INFO ("Shutting down the STM32 system");

    HAL_NVIC_SystemReset ();
}

void
sbv_system_stm32f1xx_application_shift_to_addr (uint32_t new_app_addr) {
    /* Disable all interrupts */
    __disable_irq();

    /* Reset the Clock */
    HAL_RCC_DeInit();
    HAL_DeInit();

    /* Clear all pending interrupts */
    NVIC_ClearPendingIRQ((IRQn_Type)0);

    /* Set new Vector Table Offset */
    SCB->VTOR = new_app_addr;

    /* Set the main stack pointer to the application slot */
    __set_MSP(*(volatile uint32_t*) new_app_addr);

    /* Disable Systick interrupt */
    SysTick->CTRL   = 0;
    SysTick->LOAD   = 0;
    SysTick->VAL    = 0;

    LOG_INFO ("Loading SP and VTOR to new application addr %x", new_app_addr);
}

void
sbv_system_stm32f1xx_delay (uint32_t delay_ms) {
    HAL_Delay (delay_ms);
}

int
sbv_system_stm32f1xx_set_time(sbv_rtc_date_t *date, sbv_rtc_time_t *time) {
    int ret_date, ret_time;

    if (! date || ! time) {
        return SBV_ERROR;
    }

    // ret_time = HAL_RTC_SetTime(&hrtc, time, RTC_FORMAT_BIN);
    // ret_date = HAL_RTC_SetDate(&hrtc, date, RTC_FORMAT_BIN);

    return (ret_time == HAL_OK && ret_date == HAL_OK) ? SBV_OK : SBV_ERROR;
}

int
sbv_system_stm32f1xx_get_time(sbv_rtc_date_t *date, sbv_rtc_time_t *time) {
    int ret_date, ret_time;

    if (! date || ! time) {
        return SBV_ERROR;
    }

    // ret_time = HAL_RTC_GetTime(&hrtc, time, RTC_FORMAT_BIN);
    // ret_date = HAL_RTC_GetDate(&hrtc, date, RTC_FORMAT_BIN);

    return (ret_time == HAL_OK && ret_date == HAL_OK) ? SBV_OK : SBV_ERROR;
}