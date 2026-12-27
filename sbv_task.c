#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "sbv.h"
#include "sbv_rtos.h"
#include "sbv_task.h"
#include "sbv_queue.h"
#include "sbv_system.h"
#include "sbv_log.h"
#include "sbv_common_types.h"
#include "sbv_cqbuff.h"
#include "sbv_can.h"
#include "sbv_uart.h"
#include "sbv_debug.h"
#include "sbv_pid.h"
#include "sbv_gpio.h"
#include "sbv_motor.h"
#include "sbv_control_speed.h"
#include "sbv_control_balance.h"
#include "sbv_logger.h"
#ifdef ESP32xx_IDF
#include "sbv_ota_common.h"
#include "sbv_ota.h"
#include "sbv_ota_msg.h"
#include "sbv_ota_slave_fsm.h"
#include "sbv_ota_master_fsm.h"
#endif /* ESP32xx_IDF */

/************************ Gloabal variables declaration ***************************/
/* Static task objects */
static sbv_rtos_stack_type_t debug_stack[STACK_SIZE_BASE];
#ifdef STM32F1xx
static sbv_rtos_stack_type_t balance_crtl_stack[STACK_SIZE_BASE * 4];
#endif /* STM32F1xx */

static sbv_rtos_stack_type_t logger_stack[STACK_SIZE_BASE * 2];


sbv_rtos_task_handle_t sbv_default_init_handle;
sbv_rtos_static_task_t sbv_debug_handle;
#ifdef STM32F1xx
sbv_rtos_static_task_t sbv_balance_ctrl_handle;
#endif /* STM32F1xx */

/* Control task's obbjects */
sbv_control_balance_t   sbv_control_balance;
sbv_imu_instance_t      sbv_imu_instance;
sbv_i2c_instance_t      sbv_i2c_1;
extern sbv_i2c_handle_t hi2c1;

/* Debug task's objects */
extern sbv_uart_handle_t     huart1;
extern sbv_uart_dma_handle_t hdma_usart1_rx;
sbv_gpio_num_t               uart_pin[2] = {SBV_GPIO_NUM_3, SBV_GPIO_NUM_4};
sbv_uart_instance_t          sbv_uart_1 = {};

// Logger task's objects
extern sbv_uart_handle_t     huart2;
extern sbv_uart_dma_handle_t hdma_usart2_rx;
sbv_gpio_num_t               log_uart_pin[2] = {SBV_GPIO_NUM_5, SBV_GPIO_NUM_6};

/* CAN router task's object */
extern sbv_can_handle_t     hcan;
sbv_can_instance_t          sbv_can_instance;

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
    "OTA master",
    "OTA slave",
    "OTA update",
    "Wifi"
};

int
sbv_task_is_valid_task_id (sbv_task_id_t task_id) {
    return (task_id > SBV_TASK_UNKONWN && task_id < SBV_TASK_MAX);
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
        return SBV_TASK_UNKONWN;
    }

    for (i = SBV_TASK_UNKONWN + 1; i < SBV_TASK_MAX; ++i) {
        if (strcmp (sbv_task_names[i], task_name) == 0) {
            return i;
        }
    }

    return SBV_TASK_UNKONWN;
}

void sbv_led_init_blink (void);
void sbv_task_init(void);
void sbv_task_balance_control(void *param);
void sbv_task_debug_console_task(void *param);
void sbv_task_ota_init (uint8_t is_master);

void
sbv_default_init_task (void *param) {

    /* Built-in LED initialization */
    sbv_gpio_init(SBV_GPIO_BUILT_IN_LED_TYPE, SBV_GPIO_BUILT_IN_LED, SBV_GPIO_MODE_OUTPUT);

    /* UART serial initialization */
    sbv_uart_init(&sbv_uart_1, &huart1, &hdma_usart1_rx, SBV_UART_BAUDRATE_115200, uart_pin);

    /* CAN interface initialization */
    sbv_can_init(&sbv_can_instance, &hcan);

#ifdef STM32F1xx
    /* Initialize the robot control system */
    sbv_control_balance_init(&sbv_control_balance, &sbv_imu_instance, &sbv_i2c_1, &hi2c1);
#endif /* STM32F1xx */

    /* Blink LED and wait for hardware system to stablize before starting software tasks */
    sbv_led_init_blink();

#ifdef ESP32xx_IDF
    sbv_task_ota_init (SBV_TRUE);
#endif /* ESP32xx_IDF */

    sbv_task_init();

    sbv_rtos_task_delete (sbv_default_init_handle);
}

void
sbv_init(void)
{
    sbv_rtos_task_create(sbv_default_init_task, "Starter", STACK_SIZE_BASE, NULL, 4, &sbv_default_init_handle);

    sbv_rtos_start_task_scheduler();
}
 
void
sbv_led_init_blink (void)
{
    uint16_t blink_time_ms          = 5000;
    uint16_t blink_toggle_time_ms   = 250;

    for (uint8_t i = 0; i < (blink_time_ms / blink_toggle_time_ms); ++i) {
        sbv_gpio_toggle_pin (SBV_GPIO_BUILT_IN_LED_TYPE, SBV_GPIO_BUILT_IN_LED, blink_toggle_time_ms);
    }
}

void
sbv_task_init(void)
{
    LOG_INFO ("SBV system starting up... !");

    sbv_logger_init(STACK_SIZE_BASE * 2, logger_stack, 2, &huart2, &hdma_usart2_rx, log_uart_pin);

    sbv_rtos_task_create_static(sbv_task_debug_console_task, "debug", STACK_SIZE_BASE,
                                NULL, 2, debug_stack, &sbv_debug_handle);
#ifdef STM32F1xx
    sbv_rtos_task_create_static(sbv_task_balance_control, "balance_ctrl", STACK_SIZE_BASE * 4,
                                NULL, 4, balance_crtl_stack, &sbv_balance_ctrl_handle);
#endif /* STM32F1xx */
    LOG_INFO ("SBV system has finished inialization!");
}

/*
 * Task for control of the robot
 */
void
sbv_task_balance_control(void *param)
{
    sbv_rtos_tick_type_t balance_update_period_ticks, balance_deadline_tick;
    sbv_rtos_tick_type_t speed_update_delay_ticks, speed_wake_tick;

    /* Use the balance controller sampling period as the main update interval. */
    balance_update_period_ticks = sbv_rtos_ms_to_tick(sbv_control_balance_get_balance_sampling_time_ms(&sbv_control_balance));
    /* Delay between speed/twist updates follows the steering PID sampling period. */
    speed_update_delay_ticks = sbv_rtos_ms_to_tick(sbv_control_balance_get_speed_sampling_time_ms(&sbv_control_balance));

    LOG_INFO ("SBV task balance control starting up... !");

    for(;;)
    {
        /* 
         * Outer slower PID balance control loop: sample IMU and held balance term,
         * then feedforward the control value into inner faster speed and twist
         * control loop to apply the balance held term in every actuator update
         */
        sbv_control_balance_update(&sbv_control_balance);

        balance_deadline_tick = sbv_rtos_get_tick() + balance_update_period_ticks;
        speed_wake_tick = sbv_rtos_get_tick();

        /* Run the speed/twist controller on a fixed cadence until the balance window expires. */
        while (sbv_rtos_get_tick() < balance_deadline_tick)
        {
            sbv_control_balance_update_speed_twist_control (&sbv_control_balance);
            sbv_rtos_task_delay_until(&speed_wake_tick, speed_update_delay_ticks);
        }
    }
}

/*
 * Task for debugging via UART
 */
void
sbv_task_debug_console_task(void *param)
{
    uint16_t rcv_size;
    uint32_t start_tick;
    uint16_t debug_streaming_delay_ms = 500;
    uint8_t uart_rcv_sampling_ms      = 10;
    uint8_t uart_rx_timeout_ms        = 90;

    /* Record the initial tick so the control loop can run at a fixed sample interval. */
    start_tick = sbv_rtos_get_tick();
    /* Register callback function to handle UART rx */
    sbv_debug_set_uart_interface (&sbv_uart_1);

    LOG_INFO ("SBV task debug console starting up... !");

    for(;;)
    {
        // Check for UART reception new message
        while (sbv_rtos_get_tick() - start_tick < sbv_rtos_ms_to_tick(debug_streaming_delay_ms))
        {
            sbv_uart_rcv_data (&sbv_uart_1, NULL, 0, &rcv_size, uart_rx_timeout_ms);

            sbv_rtos_task_delay (sbv_rtos_ms_to_tick (uart_rcv_sampling_ms));
        }

        // Send logging data over UART to console for debugging
        sbv_debug_tx_logging ();
        start_tick = sbv_rtos_get_tick();
    }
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