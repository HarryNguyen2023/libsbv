#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "sbv.h"
#include "sbv_rtos.h"
#include "sbv_task.h"
#include "sbv_log.h"
#include "sbv_common_types.h"
#include "sbv_uart.h"
#include "sbv_imu.h"
#include "sbv_gpio.h"
#include "sbv_motor.h"
#include "sbv_pid.h"
#include "sbv_control_balance.h"
#include "sbv_debugger.h"

#ifdef SBV_DEVELOPER_MODE

#define SBV_DEBUG_TX_TIMEOUT_MS     (5)
#define SBV_DEBUG_COMMAND_MAX_LEN   (22)
#define SBV_DEBUG_MAX_COMMAND_SLOT  (7)
#define SBV_DEBUG_MAX_LEN_PER_SLOT  (4)
#define SBV_DEBUG_TX_MAX_DATA_LEN   (100)

char rcv_command[SBV_DEBUG_MAX_COMMAND_SLOT][SBV_DEBUG_MAX_LEN_PER_SLOT + 1];
sbv_debug_tx_t sbv_tx_debug_command = SBV_DEBUG_TX_NONE;
char tx_logging_buffer[SBV_DEBUG_TX_MAX_DATA_LEN];
char rx_command_buffer[SBV_DEBUG_COMMAND_MAX_LEN + 1];

extern sbv_control_balance_t sbv_control_balance;

sbv_debugger_t sbv_debugger = {0};
sbv_uart_instance_t sbv_uart_debug_terminal = {0};
sbv_rtos_static_task_t sbv_debugger_handle_buff;

static void
sbv_debug_set_command_handle(void);
static void
sbv_debug_get_command_handle(void);
static void
sbv_debug_reset_command_handle(void);
int
sbv_debug_command_handle(uint8_t* rcv_buffer, const uint16_t size);
void
sbv_debug_tx_logging(void);
void
sbv_debugger_deinit(void);

/*
 * Task for debugging and helping devloper to tune controller via UART terminal
 */
void
sbv_debugger_main_loop(void *param) {
    uint16_t rcv_size;
    uint32_t start_tick;
    uint8_t uart_rcv_placeholder;
    uint16_t debug_streaming_delay_ms = 200;
    uint8_t uart_rcv_sampling_ms      = 10;
    uint8_t uart_rx_timeout_ms        = 90;

    /* Record the initial tick so the control loop can run at a fixed sample interval. */
    start_tick = sbv_rtos_get_tick();
    /* Register callback function to handle UART rx */
    sbv_uart_register_rx_cb(sbv_debugger.uart_terminal, sbv_debug_command_handle);

    LOG_INFO ("Debugger task starting up...");

    for(;;) {
        // Check for UART reception new message
        while (sbv_rtos_get_tick() - start_tick < sbv_rtos_ms_to_tick(debug_streaming_delay_ms)) {
            sbv_uart_rcv_data(sbv_debugger.uart_terminal, &uart_rcv_placeholder,
                              sizeof(uart_rcv_placeholder), &rcv_size, uart_rx_timeout_ms);

            sbv_rtos_task_delay(sbv_rtos_ms_to_tick(uart_rcv_sampling_ms));
        }

        // Send logging data over UART to console for debugging if requested by user
        sbv_debug_tx_logging();
        start_tick = sbv_rtos_get_tick();
    }
}

int
sbv_debugger_uart_init(sbv_uart_handle_t* uart_handle, sbv_uart_dma_handle_t* uart_dma_handle, sbv_gpio_num_t uart_pin[2]) {
    int ret;

    if (! uart_handle || ! uart_dma_handle) {
        return SBV_ERROR;
    }

    ret = sbv_uart_init(&sbv_uart_debug_terminal, uart_handle, uart_dma_handle, SBV_UART_BAUDRATE_115200, uart_pin);
    if (ret != SBV_OK) {
        return ret;
    }

    sbv_debugger.uart_terminal = &sbv_uart_debug_terminal;
    return SBV_OK;
}

int
sbv_debugger_init(uint32_t stack_depth, uint32_t* stack_buffer, uint32_t priority,
                  sbv_uart_handle_t* uart_handle, sbv_uart_dma_handle_t* uart_dma_handle, sbv_gpio_num_t uart_pin[2]) {
    int ret;

    // Avoid re-init task that finished initialized
    if (SBV_TASK_DEBUGGER == sbv_debugger.task.id)
        return SBV_ERROR;

    sbv_debugger.task.id     = SBV_TASK_DEBUGGER;
    sbv_debugger.task.name   = sbv_task_get_name_from_id(SBV_TASK_DEBUGGER);

    sbv_debugger.task.stack_depth = stack_depth;
    sbv_debugger.task.priority    = priority;

    // Set default log level
    sbv_log_set_task_log_level(SBV_TASK_DEBUGGER, LOG_LEVEL_WARN);

    // TODO: check if we need to create the queue for debugger task

    // Initiate the uart terminal instance
    ret = sbv_debugger_uart_init(uart_handle, uart_dma_handle, uart_pin);
    if (ret != SBV_OK) {
        LOG_ERROR("Fail init debugger UART, ret=%d", ret);
        goto DE_INIT;
    }

    sbv_debugger.task.handle = sbv_rtos_task_create_static(sbv_debugger_main_loop, sbv_debugger.task.name,
                                                           stack_depth, NULL, priority, stack_buffer,
                                                           &sbv_debugger_handle_buff);
    if (sbv_debugger.task.handle == NULL) {
        LOG_ERROR("Failed create debugger task");
        goto DE_INIT;
    }

    return SBV_OK;


DE_INIT:
    sbv_debugger_deinit();
    return SBV_ERROR;
}

void
sbv_debugger_deinit(void) {
    if (sbv_debugger.uart_terminal) {
        sbv_uart_deinit(sbv_debugger.uart_terminal);
        sbv_debugger.uart_terminal = NULL;
    }
    sbv_debugger.task.id = SBV_TASK_UNKONWN;
}

/*
 * Strip trailing characters introduces by console applications
 */
static uint16_t
sbv_debug_strip_line_ending (char *buffer, uint16_t len) {
    while (len > 0) {
        char trailing = buffer[len - 1];

        if (trailing == '\r' || trailing == '\n'
            || trailing == ' ' || trailing == '\t') {
            buffer[--len] = '\0';
            continue;
        }

        break;
    }

    return len;
}

static int
sbv_debug_break_command(char* rcv_buffer, uint16_t size) {
    uint8_t i = 0, max_idx;
    char *token;
    char *saveptr;

    if(!rcv_buffer || size == 0)
        return SBV_ERROR;

    max_idx = sizeof(rcv_command) / sizeof(rcv_command[0]);
    memset(rcv_command, 0, sizeof(rcv_command));

    token = strtok_r(rcv_buffer, " ", &saveptr);

    while (token != NULL) {
        if (strlen(token) > SBV_DEBUG_MAX_LEN_PER_SLOT) {
            LOG_ERROR ("Debug cmd len%d > maximum allowable len per slot=%d",
                       strlen(token), SBV_DEBUG_MAX_LEN_PER_SLOT);
            return SBV_ERROR;
        }
        strcpy(rcv_command[i], token);
        rcv_command[i][SBV_DEBUG_MAX_LEN_PER_SLOT] = '\0';
        token = strtok_r(NULL, " ", &saveptr);

        /* Avoid buffer overflow */
        if(++i == max_idx)
            break;
    }

    return SBV_OK;
}

int
sbv_debug_command_handle(uint8_t* rcv_buffer, const uint16_t size) {
    uint8_t first_command, command_size;

    if(!rcv_buffer || size == 0)
        return SBV_ERROR;

    command_size = (size < SBV_DEBUG_COMMAND_MAX_LEN) ? size : SBV_DEBUG_COMMAND_MAX_LEN;
    memcpy(rx_command_buffer, rcv_buffer, command_size);
    rx_command_buffer[SBV_DEBUG_COMMAND_MAX_LEN] = '\0';

    command_size = sbv_debug_strip_line_ending(rx_command_buffer, command_size);
    if (command_size == 0) {
        LOG_WARN("Debug cmd size=0 after strip line ending");
        return SBV_ERROR;
    }

    if (sbv_debug_break_command(rx_command_buffer, command_size) != SBV_OK) {
        sbv_tx_debug_command = SBV_DEBUG_TX_NONE;
        return SBV_ERROR;
    }

    if((strlen(rcv_command[0]) != 1) || (strlen(rcv_command[1]) != 1)) {
        sbv_tx_debug_command = SBV_DEBUG_TX_NONE;
        return SBV_ERROR;
    }

    first_command = rcv_command[0][0];

    switch (first_command) {
    case SBV_SET_VALUE:
        sbv_debug_set_command_handle();
        break;

    case SBV_GET_VALUE:
        sbv_debug_get_command_handle();
        break;

    case SBV_RESET_VALUE:
        sbv_debug_reset_command_handle();
        break;

    default:
        break;
    }

    return 0;
}

static void
sbv_debug_set_pid_gain(char pid) {
    char motor_name;
    float pid_gains[3];
    uint8_t i;

    switch (pid) {
    case SBV_STEERING_PID:
        /* Get 3 of the gains */
        for(i = 0; i < 3; ++i)
            pid_gains[i] = strtof(rcv_command[3 + i], NULL);

        sbv_control_balance_set_steering_pid_gain(&(sbv_control_balance),
                                                  pid_gains[0], pid_gains[1], pid_gains[2]);
        break;

    case SBV_BALANCE_PID:
        /* Get 3 of the gains */
        for(i = 0; i < 3; ++i)
            pid_gains[i] = strtof(rcv_command[3 + i], NULL);

        sbv_control_balance_set_balance_pid_gain (&sbv_control_balance,
                                                  pid_gains[0], pid_gains[1], pid_gains[2]);
        break;

    case SBV_SPEED_PID:
        /* Get the name of motor */
        motor_name = rcv_command[3][0];

        /* Get 3 of the gains */
        for(i = 0; i < 3; ++i)
            pid_gains[i] = strtof(rcv_command[4 + i], NULL);

        if(motor_name == SBV_DEBUG_MOTOR_LEFT)
            sbv_control_balance_set_speed_pid_gain(&(sbv_control_balance), SBV_MOTOR_LEFT,
                                                   pid_gains[0], pid_gains[1], pid_gains[2]);
        else if(motor_name == SBV_DEBUG_MOTOR_RIGHT)
            sbv_control_balance_set_speed_pid_gain(&(sbv_control_balance), SBV_MOTOR_RIGHT,
                                                   pid_gains[0], pid_gains[1], pid_gains[2]);
        break;

    default:
        break;
    }
}

static void
sbv_debug_set_pid_target(char pid) {
    char motor_name;
    float pid_target;

    switch (pid) {
    case SBV_STEERING_PID:
        pid_target = strtof(rcv_command[3], NULL);

        sbv_control_balance_set_robot_twist_target(&(sbv_control_balance), pid_target);
        break;

    case SBV_BALANCE_PID:
        pid_target = strtof(rcv_command[3], NULL);

        sbv_control_balance_set_balance_control_target(&(sbv_control_balance), pid_target);
        break;

    case SBV_SPEED_PID:
        /* Get the name of motor */
        motor_name = rcv_command[3][0];

        pid_target = strtof(rcv_command[4], NULL);

        if(motor_name == SBV_DEBUG_MOTOR_LEFT)
            sbv_control_balance_set_motor_speed_target(&(sbv_control_balance), SBV_MOTOR_LEFT, pid_target);
        else if(motor_name == SBV_DEBUG_MOTOR_RIGHT)
            sbv_control_balance_set_motor_speed_target(&(sbv_control_balance), SBV_MOTOR_RIGHT, pid_target);
        break;

    default:
        break;
    }
}

static void
sbv_debug_set_command_handle(void) {
    char second_command, third_command;

    if((strlen(rcv_command[2]) != 1))
        return;

    second_command  = rcv_command[1][0];
    third_command   = rcv_command[2][0];

    switch (second_command) {
    case SBV_PID_GAIN:
        sbv_debug_set_pid_gain(third_command);
        break;

    case SBV_PID_TARGET:
        sbv_debug_set_pid_target(third_command);
        break;

    default:
        break;
    }
}

static void
sbv_debug_get_pid_command_handle(char pid) {
    char motor_name;

    switch (pid) {
    case SBV_STEERING_PID:
        sbv_tx_debug_command = SBV_DEBUG_TX_STEERING_PID;
        break;

    case SBV_BALANCE_PID:
        sbv_tx_debug_command = SBV_DEBUG_TX_BALANCE_PID;
        break;

    case SBV_SPEED_PID:
        motor_name = rcv_command[3][0];
        if(motor_name == SBV_DEBUG_MOTOR_LEFT)
            sbv_tx_debug_command = SBV_DEBUG_TX_SPEED_PID_LEFT;
        else if(motor_name == SBV_DEBUG_MOTOR_RIGHT)
            sbv_tx_debug_command = SBV_DEBUG_TX_SPEED_PID_RIGHT;
        break;

    default:
        sbv_tx_debug_command = SBV_DEBUG_TX_NONE;
        break;
    }
}

static void
sbv_debug_get_command_handle(void) {
    char second_command, third_command;

    second_command = rcv_command[1][0]; 

    switch (second_command) {
    case SBV_ENCODER:
        sbv_tx_debug_command = SBV_DEBUG_TX_ENCODER;
        break;

    case SBV_PID_GAIN:
        third_command = rcv_command[2][0];
        sbv_debug_get_pid_command_handle(third_command);
        break;

    case SBV_IMU:
        sbv_tx_debug_command = SBV_DEBUG_TX_IMU;
        break;

    default:
        sbv_tx_debug_command = SBV_DEBUG_TX_NONE;
        break;
    }
}

static void
sbv_debug_reset_pid_command_handle(char pid) {
    char motor_name;

    switch (pid) {
    case SBV_STEERING_PID:
        sbv_control_balance_reset_steering_pid(&(sbv_control_balance));
        break;

    case SBV_BALANCE_PID:
        sbv_control_balance_reset_balance_pid(&(sbv_control_balance));
        break;

    case SBV_SPEED_PID:
        motor_name = rcv_command[3][0];
        if(motor_name == SBV_DEBUG_MOTOR_LEFT)
            sbv_control_balance_reset_speed_pid(&(sbv_control_balance), SBV_MOTOR_LEFT);
        else if(motor_name == SBV_DEBUG_MOTOR_RIGHT)
            sbv_control_balance_reset_speed_pid(&(sbv_control_balance), SBV_MOTOR_RIGHT);
        break;

    default:
        break;
    }
}

static void
sbv_debug_reset_command_handle(void) {
    char second_command, third_command;

    second_command = rcv_command[1][0]; 

    switch (second_command) {
    case SBV_ENCODER:
        sbv_control_balance_reset_encoder(&(sbv_control_balance));
        break;

    case SBV_PID_GAIN:
        third_command = rcv_command[2][0];
        sbv_debug_reset_pid_command_handle(third_command);
        break;

    default:
        break;
    }
}

static void
sbv_debug_tx_encoder(void) {
    memset(tx_logging_buffer, 0, sizeof(tx_logging_buffer));

    sbv_control_balance_get_encoder(&(sbv_control_balance), tx_logging_buffer, SBV_DEBUG_TX_MAX_DATA_LEN);

    sbv_uart_send_data(sbv_debugger.uart_terminal, (uint8_t*)tx_logging_buffer,
                       strlen(tx_logging_buffer), SBV_DEBUG_TX_TIMEOUT_MS);
}

static void
sbv_debug_tx_imu(void) {
    memset(tx_logging_buffer, 0, sizeof(tx_logging_buffer));

    sbv_control_balance_get_imu (&(sbv_control_balance), tx_logging_buffer, SBV_DEBUG_TX_MAX_DATA_LEN);

    sbv_uart_send_data(sbv_debugger.uart_terminal, (uint8_t*)tx_logging_buffer,
                       strlen(tx_logging_buffer), SBV_DEBUG_TX_TIMEOUT_MS);
}

static void
sbv_debug_tx_pid(void) {
    sbv_pid_t *pid = NULL;

    memset(tx_logging_buffer, 0, sizeof(tx_logging_buffer));

    switch (sbv_tx_debug_command) {
    case SBV_DEBUG_TX_STEERING_PID:
        pid = &(sbv_control_balance.sbv_control_speed.steering_pid);
        break;
    case SBV_DEBUG_TX_SPEED_PID_LEFT:
        pid = &(sbv_control_balance.sbv_control_speed.motor_left.motor_pid);
        break;
    case SBV_DEBUG_TX_SPEED_PID_RIGHT:
        pid = &(sbv_control_balance.sbv_control_speed.motor_right.motor_pid);
        break;
    case SBV_DEBUG_TX_BALANCE_PID:
        pid = &(sbv_control_balance.balance_pid);
        break;
    default:
        break;
    }

    if(pid == NULL)
        return;

    sbv_control_balance_get_pid (&(sbv_control_balance), pid,
                                tx_logging_buffer, SBV_DEBUG_TX_MAX_DATA_LEN);

    sbv_uart_send_data(sbv_debugger.uart_terminal, (uint8_t*)tx_logging_buffer,
                       strlen(tx_logging_buffer), SBV_DEBUG_TX_TIMEOUT_MS);
}

void
sbv_debug_tx_logging(void) {
    switch (sbv_tx_debug_command) {
    case SBV_DEBUG_TX_ENCODER:
        sbv_debug_tx_encoder();
        break;

    case SBV_DEBUG_TX_IMU:
        sbv_debug_tx_imu();
        break;

    case SBV_DEBUG_TX_STEERING_PID:
    case SBV_DEBUG_TX_SPEED_PID_LEFT:
    case SBV_DEBUG_TX_SPEED_PID_RIGHT:
    case SBV_DEBUG_TX_BALANCE_PID:
        sbv_debug_tx_pid();
        break;

    default:
        break;
    }
}

#endif /* SBV_DEVELOPER_MODE */