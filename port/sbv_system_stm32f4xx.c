#include <stdio.h>
#include <string.h>
#include <stdlib.h>

#include "sbv.h"
#include "sbv_log.h"
#include "sbv_system.h"
#include "sbv_system_stm32f4xx.h"

extern RTC_HandleTypeDef hrtc;

int
sbv_system_stm32f4xx_get_uid (uint32_t uid[]) {
    const volatile uint32_t *uid_registers = (const volatile uint32_t *)0x1FFF7A10u;

    if (!uid) {
        return SBV_ERROR;
    }

    uid[0] = uid_registers[0];
    uid[1] = uid_registers[1];
    uid[2] = uid_registers[2];
    return 0;
}

void
sbv_system_stm32f4xx_reset (void) {
    LOG_INFO ("Shutting down the STM32 system");

    HAL_NVIC_SystemReset ();
}

void
sbv_system_stm32f4xx_application_shift_to_addr (uint32_t new_app_addr) {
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
sbv_system_stm32f4xx_delay (uint32_t delay_ms) {
    HAL_Delay (delay_ms);
}

int
sbv_system_stm32f4xx_set_time(sbv_rtc_date_t *date, sbv_rtc_time_t *time) {
    RTC_DateTypeDef hal_date = {0};
    RTC_TimeTypeDef hal_time = {0};
    int ret_date, ret_time;

    if (! date || ! time) {
        return SBV_ERROR;
    }

    hal_time.Hours = time->hours;
    hal_time.Minutes = time->minutes;
    hal_time.Seconds = time->seconds;
    hal_date.WeekDay = date->week_day;
    hal_date.Month = date->month;
    hal_date.Date = date->date;
    hal_date.Year = date->year;

    ret_time = HAL_RTC_SetTime(&hrtc, &hal_time, RTC_FORMAT_BIN);
    ret_date = HAL_RTC_SetDate(&hrtc, &hal_date, RTC_FORMAT_BIN);

    return (ret_time == HAL_OK && ret_date == HAL_OK) ? SBV_OK : SBV_ERROR;
}

int
sbv_system_stm32f4xx_get_time(sbv_rtc_date_t *date, sbv_rtc_time_t *time) {
    RTC_DateTypeDef hal_date = {0};
    RTC_TimeTypeDef hal_time = {0};
    int ret_date, ret_time;

    if (! date || ! time) {
        return SBV_ERROR;
    }

    ret_time = HAL_RTC_GetTime(&hrtc, &hal_time, RTC_FORMAT_BIN);
    ret_date = HAL_RTC_GetDate(&hrtc, &hal_date, RTC_FORMAT_BIN);

    if (ret_time == HAL_OK && ret_date == HAL_OK) {
        time->hours = hal_time.Hours;
        time->minutes = hal_time.Minutes;
        time->seconds = hal_time.Seconds;
        date->week_day = hal_date.WeekDay;
        date->month = hal_date.Month;
        date->date = hal_date.Date;
        date->year = hal_date.Year;
    }

    return (ret_time == HAL_OK && ret_date == HAL_OK) ? SBV_OK : SBV_ERROR;
}