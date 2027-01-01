#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "sbv.h"
#include "sbv_rtos.h"
#include "sbv_task.h"
#include "sbv_device_model.h"
#include "sbv_queue.h"
#include "sbv_system.h"
#include "sbv_log.h"
#include "sbv_common_types.h"
#include "sbv_cqbuff.h"
#include "sbv_can.h"
#include "sbv_uart.h"
#include "sbv_debugger.h"
#include "sbv_pid.h"
#include "sbv_gpio.h"
#include "sbv_motor.h"
#include "sbv_i2c.h"
#include "sbv_imu.h"
#include "sbv_control_speed.h"
#include "sbv_control_balance.h"
#include "sbv_logger.h"
#include "sbv_can_proxy.h"
#ifdef ESP32xx_IDF
#include "sbv_ota_common.h"
#include "sbv_ota.h"
#include "sbv_ota_msg.h"
#include "sbv_ota_slave_fsm.h"
#include "sbv_ota_master_fsm.h"
#endif /* ESP32xx_IDF */

/************************ Gloabal variables declaration ***************************/
#define SBV_TASK_LOGGER_STACK_SIZE          (STACK_SIZE_BASE*2)
#define SBV_TASK_CONTROL_STACK_SIZE         (STACK_SIZE_BASE*4)
#define SBV_TASK_DEBUGGER_STACK_SIZE        (STACK_SIZE_BASE*2)
#define SBV_TASK_CAN_PROXY_STACK_SIZE       (STACK_SIZE_BASE*4)
#define SBV_TASK_INIT_STACK_SIZE            (STACK_SIZE_BASE)

#define SBV_TASK_LOGGER_PRIORITY            (2)
#define SBV_TASK_CONTROL_PRIORITY           (4)
#define SBV_TASK_DEBUGGER_PRIORITY          (1)
#define SBV_TASK_CAN_PROXY_PRIORITY         (3)
#define SBV_TASK_INIT_PRIORITY              (4)

/* Static task objects */
#if defined(STM32F1xx) || defined(STM32F4xx)
#ifdef SBV_DEVELOPER_MODE
static sbv_rtos_stack_type_t debug_stack[SBV_TASK_DEBUGGER_STACK_SIZE];
#endif /* SBV_DEVELOPER_MODE */
static sbv_rtos_stack_type_t balance_control_stack[SBV_TASK_CONTROL_STACK_SIZE];
#endif /* STM32F1xx */

static sbv_rtos_stack_type_t logger_stack[SBV_TASK_LOGGER_STACK_SIZE];

static sbv_rtos_stack_type_t can_proxy_stack[SBV_TASK_CAN_PROXY_STACK_SIZE];

sbv_rtos_task_handle_t sbv_default_init_handle;
sbv_device_model_t self_device_id;

/* Debug task's objects */
#ifdef SBV_DEVELOPER_MODE
extern sbv_uart_handle_t     huart2;
extern sbv_uart_dma_handle_t hdma_usart2_rx;
sbv_gpio_num_t               debug_uart_pin[2] = {SBV_GPIO_NUM_5, SBV_GPIO_NUM_6};
#endif /* SBV_DEVELOPER_MODE */

// Logger task's objects
extern sbv_uart_handle_t     huart1;
extern sbv_uart_dma_handle_t hdma_usart1_rx;
sbv_gpio_num_t               log_uart_pin[2] = {SBV_GPIO_NUM_3, SBV_GPIO_NUM_4};

// CAN proxy task's object
#ifdef STM32F1xx
extern sbv_can_handle_t     hcan;
#define SBV_CAN_HANDLE      hcan
#elif defined STM32F4xx
extern sbv_can_handle_t     hcan1;
#define SBV_CAN_HANDLE      hcan1
#endif

#ifdef ESP32xx_IDF
sbv_ota_ipc_t               sbv_ota_queues;
#endif /* ESP32xx_IDF */

char sbv_task_names[SBV_TASK_MAX][SBV_MAX_TASK_NAME_LEN] = {
    "Unknown",
    "Init",
    "Logger",
    "Telemetry",
    "Sysmon",
    "Control",
    "OTA Master",
    "OTA Slave",
    "OTA Update",
    "Wifi",
    "Debugger",
    "Can Proxy",
    "Tmr Svc"
};

int
sbv_task_is_valid_task_id (sbv_task_id_t task_id) {
    return (task_id > SBV_TASK_UNKNOWN && task_id < SBV_TASK_MAX);
}

char*
sbv_task_get_name_from_id(sbv_task_id_t task_id) {
    if (! sbv_task_is_valid_task_id(task_id)) {
        return "";
    }

    return sbv_task_names[task_id];
}

sbv_task_id_t
sbv_task_get_id_from_name(const char* task_name) {
    sbv_task_id_t i;

    if (task_name == NULL) {
        return SBV_TASK_UNKNOWN;
    }

    for (i = SBV_TASK_UNKNOWN + 1; i < SBV_TASK_MAX; ++i) {
        if (strcmp (sbv_task_names[i], task_name) == 0) {
            return i;
        }
    }

    return SBV_TASK_UNKNOWN;
}

void
sbv_led_init_blink(void) {
    uint16_t blink_time_ms          = 5000;
    uint16_t blink_toggle_time_ms   = 250;

    for (uint8_t i = 0; i < (blink_time_ms / blink_toggle_time_ms); ++i) {
        sbv_gpio_toggle_pin (SBV_GPIO_BUILT_IN_LED_TYPE, SBV_GPIO_BUILT_IN_LED, blink_toggle_time_ms);
    }
}

void
sbv_led_blink_loop(void) {
    uint16_t blink_toggle_time_ms   = 1000;

    for (;;) {
        sbv_gpio_toggle_pin (SBV_GPIO_BUILT_IN_LED_TYPE, SBV_GPIO_BUILT_IN_LED, blink_toggle_time_ms);
    }
}

int
sbv_task_init(void) {
    int ret;

    ret = SBV_OK;

    // Logger task must be always init first but acceptable to the robot if it failed
    sbv_logger_init(SBV_TASK_LOGGER_STACK_SIZE, logger_stack, SBV_TASK_LOGGER_PRIORITY, &huart1, &hdma_usart1_rx, log_uart_pin);

#if defined(STM32F1xx) || defined(STM32F4xx)
    ret = sbv_control_balance_controller_init(SBV_TASK_CONTROL_STACK_SIZE, balance_control_stack, SBV_TASK_CONTROL_PRIORITY);
    if (ret != SBV_OK) {
        return ret;
    }

#ifdef SBV_DEVELOPER_MODE
    sbv_debugger_init(SBV_TASK_DEBUGGER_STACK_SIZE, debug_stack, SBV_TASK_DEBUGGER_PRIORITY, &huart2, &hdma_usart2_rx, debug_uart_pin);
#endif /* SBV_DEVELOPER_MODE */
#endif /* STM32F1xx || STM32F4xx */

    sbv_can_proxy_server_init(SBV_TASK_CAN_PROXY_STACK_SIZE, can_proxy_stack, SBV_TASK_CAN_PROXY_PRIORITY, &SBV_CAN_HANDLE);

    return ret;
}

void
sbv_device_model_init(void) {
#if defined(STM32F1xx) || defined(STM32F4xx)
    self_device_id = SBV_DEVICE_SLAVE_STM32;
#elif defined ESP32xx_IDF
    self_device_id = SBV_DEVICE_MASTER_ESP32;
#endif /* ESP32xx_IDF */
}

void
sbv_default_init_task (void *param) {
    int ret;

    (void)param;

    sbv_device_model_init();

    /* Built-in LED initialization */
    sbv_gpio_init(SBV_GPIO_BUILT_IN_LED_TYPE, SBV_GPIO_BUILT_IN_LED, SBV_GPIO_MODE_OUTPUT);

    /* Blink LED and wait for hardware system to stablize before starting software tasks */
    sbv_led_init_blink();

    ret = sbv_task_init();
    if (ret != SBV_OK) {
        goto BLINK_LOOP;
    }

#ifdef ESP32xx_IDF
    sbv_task_ota_init (SBV_TRUE);
#endif /* ESP32xx_IDF */

    LOG_INFO("SBV system initialized!");

    sbv_rtos_task_delete (sbv_default_init_handle);

BLINK_LOOP:
    sbv_led_blink_loop();
}

#ifdef ESP32xx_IDF
void
sbv_task_ota_init (uint8_t is_master) {
    int ret;

    ret = sbv_ota_ipc_queue_init (&sbv_ota_queues, is_master);
    if (ret != SBV_OK) {
        LOG_ERROR ("Failed to initiate IPC queue for OTA tasks");
        return;
    }

    sbv_ota_update_init (&sbv_ota_queues);
    sbv_ota_slave_fsm_init (&sbv_ota_queues);

    if (is_master) {
        sbv_ota_master_fsm_init (&sbv_ota_queues);
    }
}
#endif /* ESP32xx_IDF */

void
sbv_init(void) {
    sbv_task_id_t init_id;
    char *init_name;

    init_id     = SBV_TASK_INIT;
    init_name   = sbv_task_get_name_from_id(init_id);

    // Set log level for our init task and the default enabled software timer service task
    sbv_log_set_task_log_level(SBV_TASK_INIT, LOG_LEVEL_INFO);
    sbv_log_set_task_log_level(SBV_TASK_TIMER, LOG_LEVEL_INFO);

    sbv_rtos_task_create(sbv_default_init_task, init_name, SBV_TASK_INIT_STACK_SIZE,
                         NULL, SBV_TASK_INIT_PRIORITY, &sbv_default_init_handle);

    sbv_rtos_start_task_scheduler();
}