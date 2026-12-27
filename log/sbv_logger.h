#ifndef SBV_LOGGER_H
#define SBV_LOGGER_H

typedef struct {
    sbv_task_t              task;
    sbv_cqbuff*             log_buffer;
    uint8_t                 is_terminal_connected;
    sbv_uart_instance_t*    uart_terminal;
} sbv_logger_t;

int
sbv_logger_init(uint32_t stack_depth, uint32_t* stack_buffer, uint32_t priority,
                sbv_uart_handle_t* uart_handle, sbv_uart_dma_handle_t* uart_dma_handle, sbv_gpio_num_t uart_pin[2]);

#endif /* SBV_LOGGER_H */