#include <stdio.h>
#include <string.h>

#include "sbv.h"
#include "sbv_rtos.h"
#include "sbv_task.h"
#include "sbv_system.h"
#include "sbv_log.h"
#include "sbv_common_types.h"
#include "sbv_queue.h"
#include "sbv_flash.h"
#include "sbv_gpio.h"
#include "sbv_uart.h"
#include "sbv_logger.h"

#define SBV_LOGGER_QUEUE_DEPTH  (20)
#define SBV_LOGGER_QUEUE_SIZE   (sizeof(sbv_log_msg_t))

#define SBV_LOGGER_QUEUE_RCV_TIMEOUT_MS (100)

#define SBV_LOGGER_MAX_MSG_SIZE     (128)
#define SBV_LOGGER_CQBUFF_PAGE_NUM  (1)
#define SBV_LOGGER_CQBUFF_SIZE      (SBV_FLASH_PAGE_SIZE*SBV_LOGGER_CQBUFF_PAGE_NUM)

#ifdef STM32F4xx
#define SBV_LOGGER_LOG_FLASH_PAGE   SBV_FLASH_LOG_BASE_ADDR
#else
#define SBV_LOGGER_LOG_FLASH_PAGE   (0x80000000u)
#endif

#define SBV_LOGGER_TERMINAL_STREAM_TIMEOUT_MS   (10)

sbv_logger_t sbv_logger_task = {0};
sbv_rtos_static_task_t sbv_logger_task_handle_buff;

static char sbv_logger_msg_buffer[SBV_LOGGER_MAX_MSG_SIZE] = {0};
static uint16_t log_msg_size = 0;

sbv_uart_instance_t sbv_uart_log_terminal = {0};

void
sbv_logger_deinit(void);
void
sbv_logger_main_loop(void* param);
int
sbv_logger_format_msg(const sbv_log_msg_t* log_msg);
int
sbv_logger_msg_write(void);
int
sbv_logger_stream_log(void);

int
sbv_logger_uart_init(sbv_uart_handle_t* uart_handle, sbv_uart_dma_handle_t* uart_dma_handle, sbv_gpio_num_t uart_pin[2]) {
    int ret;

    if (! uart_handle || ! uart_dma_handle) {
        return SBV_ERROR;
    }

    ret = sbv_uart_init(&sbv_uart_log_terminal, uart_handle, uart_dma_handle, SBV_UART_BAUDRATE_115200, uart_pin);
    if (ret != SBV_OK) {
        return ret;
    }

    sbv_logger_task.is_terminal_connected = SBV_FALSE;
    sbv_logger_task.uart_terminal = &sbv_uart_log_terminal;
    return SBV_OK;
}

int
sbv_logger_init(uint32_t stack_depth, uint32_t* stack_buffer, uint32_t priority,
                sbv_uart_handle_t* uart_handle, sbv_uart_dma_handle_t* uart_dma_handle, sbv_gpio_num_t uart_pin[2]) {
    int ret;

    // Avoid re-init task that finished initialized
    if (SBV_TASK_LOGGER == sbv_logger_task.task.id)
        return SBV_ERROR;

    sbv_logger_task.task.id     = SBV_TASK_LOGGER;
    sbv_logger_task.task.name   = sbv_task_get_name_from_id(SBV_TASK_LOGGER);

    sbv_logger_task.task.stack_depth = stack_depth;
    sbv_logger_task.task.priority    = priority;

    // Set default log level
    sbv_log_set_task_log_level(SBV_TASK_LOGGER, LOG_LEVEL_INFO);

    // Initiate the rx queue
    ret = sbv_queue_task_queue_create(SBV_TASK_LOGGER,
                                      SBV_LOGGER_QUEUE_DEPTH,
                                      SBV_LOGGER_QUEUE_SIZE,
                                      SBV_QUEUE_ITEM_TYPED);
    if (ret != SBV_OK) {
        goto DE_INIT;
    }

    sbv_logger_task.task.rx_queue = sbv_get_task_queue(SBV_TASK_LOGGER);

    // Initiate the log circular buffer
    sbv_logger_task.log_buffer = sbv_cqbuff_create(SBV_LOGGER_CQBUFF_SIZE, sizeof(char));
    if (sbv_logger_task.log_buffer == NULL) {
        goto DE_INIT;
    }

    // Initiate the uart terminal instance
    ret = sbv_logger_uart_init(uart_handle, uart_dma_handle, uart_pin);
    if (ret != SBV_OK) {
        goto DE_INIT;
    }

    sbv_logger_task.task.handle = sbv_rtos_task_create_static(sbv_logger_main_loop, sbv_logger_task.task.name,
                                                              stack_depth, NULL, priority, stack_buffer,
                                                              &sbv_logger_task_handle_buff);
    if (sbv_logger_task.task.handle == NULL) {
        goto DE_INIT;
    }

    return SBV_OK;

DE_INIT:
    sbv_logger_deinit();
    return SBV_ERROR;
}

void
sbv_logger_deinit(void) {
    if (sbv_logger_task.task.rx_queue) {
        sbv_queue_task_queue_delete(SBV_TASK_LOGGER);
        sbv_logger_task.task.rx_queue = NULL;
    }

    if (sbv_logger_task.log_buffer) {
        sbv_cqbuff_delete(sbv_logger_task.log_buffer);
        sbv_logger_task.log_buffer = NULL;
    }

    if (sbv_logger_task.uart_terminal) {
        sbv_uart_deinit(sbv_logger_task.uart_terminal);
        sbv_logger_task.uart_terminal = NULL;
    }
    sbv_logger_task.task.id = SBV_TASK_UNKNOWN;
}

void
sbv_logger_main_loop(void* param) {
    int ret;
    sbv_log_msg_t log_msg;

    LOG_INFO("Logger task starting up...");

    for (;;) {
        // Waiting for receiving logger msg from other tasks
        ret = sbv_queue_rcv_msg(SBV_TASK_LOGGER, &log_msg,
                                SBV_LOGGER_QUEUE_RCV_TIMEOUT_MS);
        if (ret != SBV_OK) {
            continue;
        }

        // Format log msg to the desired format
        ret = sbv_logger_format_msg(&log_msg);
        if (ret != SBV_OK) {
            LOG_ERROR("Failed to format log msg");
            continue;
        }

        // Write the msg to the circular buffer and persist to volatile memory in chunk
        sbv_logger_msg_write();

        // Stream log msg to terminal if they are connected
        sbv_logger_stream_log();
    }
}

int
sbv_logger_format_msg(const sbv_log_msg_t* log_msg) {
    int ret;
    char *task_name = NULL;
    sbv_rtc_time_t time;
    sbv_rtc_date_t date;
    uint16_t current_year;

    if (! log_msg) {
        return SBV_ERROR;
    }

    if (log_msg->h.type != SBV_MSG_LOG) {
        LOG_ERROR("Invalid log msg type=%d", log_msg->h.type);
        return SBV_ERROR;
    }

    if (log_msg->h.length == 0
        || log_msg->h.length >= SBV_LOG_MAX_LEN) {
        LOG_ERROR("Invalid log msg length=%d", log_msg->h.length);
        return SBV_ERROR;
    }

    // Get client task name that generated the log msg
    task_name = sbv_task_get_name_from_id(log_msg->h.client);

    // Get current system timestamp
    ret = sbv_system_get_time(&date, &time);
    if (ret != SBV_OK) {
        LOG_ERROR("Failed to get current time");
        return SBV_ERROR;
    }

    current_year = date.year + 2000;    // RTC clock write 2026 to 26

    memset(sbv_logger_msg_buffer, 0, SBV_LOGGER_MAX_MSG_SIZE);
    ret = snprintf (sbv_logger_msg_buffer,
                    SBV_LOGGER_MAX_MSG_SIZE,
                    "[%04u-%02u-%02u %02u:%02u:%02u][%s][%s] %s",
                    current_year,   
                    date.month,
                    date.date,
                    time.hours,
                    time.minutes,
                    time.seconds,
                    sbv_log_get_log_level_str(log_msg->level),
                    task_name,
                    log_msg->msg);
    if (ret <= 0) {
        return SBV_ERROR;
    }

    if ((size_t)ret >= SBV_LOGGER_MAX_MSG_SIZE) {
        log_msg_size = SBV_LOGGER_MAX_MSG_SIZE - 1;

        // Ensure the transmitted message ends with newline.
        sbv_logger_msg_buffer[log_msg_size - 1] = '\n';
        sbv_logger_msg_buffer[log_msg_size] = '\0';
    } else {
        log_msg_size = (uint16_t)ret;
    }
    return SBV_OK;
}

int
sbv_logger_msg_write(void) {
    int bytes, ret;

    // If available circular buffer size is smaller than new log msg
    // Persist the current log buffer to volatile memory and reset buffer
    bytes = sbv_cqbuff_avail_size(sbv_logger_task.log_buffer);
    if (bytes < log_msg_size) {
        ret = sbv_flash_erase_page(SBV_LOGGER_LOG_FLASH_PAGE, SBV_LOGGER_CQBUFF_PAGE_NUM);
        if (ret != SBV_OK) {
            LOG_WARN("Failed to erase log flash page");
        }

        ret = sbv_flash_write_page(sbv_cqbuff_tail(sbv_logger_task.log_buffer),
                                   sbv_cqbuff_get_size(sbv_logger_task.log_buffer), SBV_LOGGER_LOG_FLASH_PAGE);
        if (ret != SBV_OK) {
            LOG_ERROR("Failed to persist log to flash");
        }

        sbv_cqbuff_flush(sbv_logger_task.log_buffer);
    }

    ret = sbv_cqbuff_write(sbv_logger_task.log_buffer, (uint8_t *)sbv_logger_msg_buffer, log_msg_size);
    if (ret < log_msg_size) {
        LOG_WARN("Write %d log bytes to buffer, expected=%d", ret, log_msg_size);
        return SBV_ERROR;
    }

    return SBV_OK;
}

int
sbv_logger_stream_log(void) {
    int ret;

    ret = sbv_uart_send_data(sbv_logger_task.uart_terminal, (uint8_t *)sbv_logger_msg_buffer,
                             log_msg_size, SBV_LOGGER_TERMINAL_STREAM_TIMEOUT_MS);
    if (ret != SBV_OK) {
        if (sbv_logger_task.is_terminal_connected) {
            LOG_WARN("Failed to stream log, terminal disconnected");
            sbv_logger_task.is_terminal_connected = SBV_FALSE;
        }
        return SBV_ERROR;
    }

    if (! sbv_logger_task.is_terminal_connected) {
        sbv_logger_task.is_terminal_connected = SBV_TRUE;
        LOG_INFO("Log terminal connected");
    }
    
    return SBV_OK;
}