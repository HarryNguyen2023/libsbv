#include <stdlib.h>
#include <string.h>

#include "sbv.h"
#include "sbv_log.h"
#include "sbv_rtos.h"
#include "sbv_gpio.h"
#include "sbv_cqbuff.h"
#include "sbv_uart.h"
#include "sbv_uart_stm32f1xx.h"

#ifdef STM32F1xx

struct sbv_uart_instances_list_t uart_instances_list = {0};

#define sbv_uart_stm32f1xx_rx_hw_callback \
        HAL_UARTEx_RxEventCallback

/* Return the UART instance that owns the given HAL UART handle. */
static sbv_uart_instance_t*
sbv_uart_stm32f1xx_get_instance_by_handle (sbv_uart_handle_t* uart_handle) {
    if (! uart_handle)
        return NULL;

    for (uint8_t i = 0; i < SBV_UART_PORT_NUM; ++i) {
        if (uart_instances_list.list[i]
            && uart_instances_list.list[i]->uart_handle == uart_handle) {
           return uart_instances_list.list[i];
        }
    }

    return NULL;
}

static sbv_uart_instance_t*
sbv_uart_stm32f1xx_get_instance_by_port (sbv_uart_port_num_t port) {
    if (port < 0 || port >= SBV_UART_PORT_NUM) {
        return NULL;
    }

    if (uart_instances_list.list[port]
        && uart_instances_list.list[port]->port == port) {
        return uart_instances_list.list[port];
    }

    return NULL;
}

/* Register a new UART instance in the internal instance list. */
static int
sbv_uart_stm32f1xx_add_instance_to_list (sbv_uart_instance_t *uart_instance) {
    sbv_uart_instance_t *inst;

    if (! uart_instance)
        return SBV_ERROR;

    if (uart_instance->port < 0 || uart_instance->port >= SBV_UART_PORT_NUM) {
        LOG_ERROR ("Invalid UART port: %d", uart_instance->port);
        return SBV_ERROR;
    }

    inst = sbv_uart_stm32f1xx_get_instance_by_port (uart_instance->port);
    if (inst != NULL) {
        LOG_ERROR ("UART port %d already used");
        return SBV_ERROR;
    }

    uart_instances_list.list[uart_instance->port] = uart_instance;

    return SBV_OK;
}

static int
sbv_uart_stm32f1xx_remove_instance_from_list (sbv_uart_instance_t *uart_instance) {
    if (!uart_instance
        || uart_instance->port < 0
        || uart_instance->port >= SBV_UART_PORT_NUM
        || uart_instances_list.list[uart_instance->port] != uart_instance) {
        return SBV_ERROR;
    }

    uart_instances_list.list[uart_instance->port] = NULL;
    return SBV_OK;
}

static void
sbv_uart_stm32f1xx_rx_idle_deteciton_start (sbv_uart_handle_t* uart_handle,
                                            sbv_uart_dma_handle_t* uart_dma_handle,
                                            uint8_t rcv_buffer[], uint16_t buffer_size) {
    if(! rcv_buffer || ! uart_handle || ! uart_dma_handle)
        return;

    /* Enable the idle line detection */
    HAL_UARTEx_ReceiveToIdle_DMA(uart_handle, rcv_buffer, buffer_size);
    /* Since the DMA module in STM32 include 2 interrupt service: half recption 
     * and full reception, since we only care about full reception we will disable
     * the half reception interrupt to free the CPU handle
     */
    __HAL_DMA_DISABLE_IT(uart_dma_handle, DMA_IT_HT);
}

int
sbv_uart_stm32f1xx_init (sbv_uart_instance_t *uart_instance, sbv_uart_handle_t* uart_handle,
                         sbv_uart_dma_handle_t* uart_dma_handle, sbv_uart_baudrate_t baudrate, const sbv_gpio_num_t uart_pin[2]) {
    if(! uart_instance || ! uart_handle || ! uart_dma_handle)
        return SBV_ERROR;

    if (uart_handle->Instance == USART1) {
        uart_instance->port = SBV_UART_PORT_1;
    } else if (uart_handle->Instance == USART2) {
        uart_instance->port = SBV_UART_PORT_2;
    } else if (uart_handle->Instance == USART3) {
        uart_instance->port = SBV_UART_PORT_3;
    } else {
        return SBV_ERROR;
    }

    if (sbv_uart_stm32f1xx_add_instance_to_list (uart_instance) != SBV_OK) {
        LOG_ERROR ("Failed to init UART instance %d", uart_instance->port);
        return SBV_ERROR;
    }

    /* Initiate the instance */
    uart_instance->rx_cb        = NULL;
    uart_instance->rx_buffer    = sbv_cqbuff_create (SBV_UART_RX_BUFFER_SIZE, sizeof(uint8_t));
    if (! uart_instance->rx_buffer) {
        LOG_ERROR ("Failed to allocate memory for UART %d RX circular buffer", uart_instance->port);
        return SBV_ERROR;
    }

    uart_instance->uart_handle          = uart_handle;
    uart_instance->uart_rx_dma_handle   = uart_dma_handle;

    uart_instance->baudrate          = baudrate;
    uart_instance->rx_notify_task    = NULL;

    /* Start to register for UART DMA Idle line Interrupt callback */
    sbv_uart_stm32f1xx_rx_idle_deteciton_start (uart_handle, uart_dma_handle,
                                                uart_instance->rx_buffer->buff,
                                                SBV_UART_RX_BUFFER_SIZE);

    return SBV_OK;
}

int
sbv_uart_stm32f1xx_deinit (sbv_uart_instance_t *uart_instance) {
    if (! uart_instance) {
        return SBV_ERROR;
    }

    sbv_uart_stm32f1xx_remove_instance_from_list(uart_instance);

    if (uart_instance->uart_handle) {
        HAL_UART_DMAStop(uart_instance->uart_handle);
    }

    if (uart_instance->rx_buffer) {
        sbv_cqbuff_delete(uart_instance->rx_buffer);
        uart_instance->rx_buffer = NULL;
    }

    uart_instance->uart_handle          = NULL;
    uart_instance->uart_rx_dma_handle   = NULL;
    uart_instance->rx_notify_task       = NULL;

    return SBV_OK;
}

static int
sbv_uart_stm32f1xx_tx_send_pkt(sbv_uart_handle_t* uart_handle, uint8_t* data,
                               uint16_t data_size, uint16_t timeout_ms) {
    int ret = SBV_OK;

    if(! uart_handle || ! data || data_size == 0)
        return SBV_ERROR;

    ret = HAL_UART_Transmit(uart_handle, data, data_size, timeout_ms);

    return ret;
}

int
sbv_uart_stm32f1xx_send_data (sbv_uart_instance_t* uart_instance, uint8_t* data,
                              uint16_t data_size, uint16_t timeout_ms) {
    int ret = SBV_OK;

    if(! uart_instance || ! data || data_size == 0) {
        LOG_ERROR ("Invalid input, skip sending UART data");
        return SBV_ERROR;
    }

    ret = sbv_uart_stm32f1xx_tx_send_pkt(uart_instance->uart_handle,
                                         data, data_size, timeout_ms);
    if (ret != SBV_OK) {
        LOG_ERROR ("Fail to send UART %d data", uart_instance->port);
        return ret;
    }

    return SBV_OK;
}

void
sbv_uart_stm32f1xx_rx_hw_callback(sbv_uart_handle_t* uart_handle, uint16_t rcv_size) {
    sbv_uart_instance_t* uart_instance = NULL;
    sbv_rtos_base_type_t is_higher_priority_task_woken = SBV_RTOS_FALSE;
    uint16_t rx_buffer_size_left;
    uint8_t* rx_buffer_cur_pos;

    if(! uart_handle)
        return;

    uart_instance = sbv_uart_stm32f1xx_get_instance_by_handle (uart_handle);
    if (! uart_instance) {
        return;
    }

    // Discard new data if rcv task is busy
    if (sbv_cqbuff_is_full (uart_instance->rx_buffer)) {
        return;
    }

    // Write to the circular buffer for the first time
    if (sbv_cqbuff_is_empty (uart_instance->rx_buffer)) {
        uart_instance->rx_buffer->head = 0;
        uart_instance->rx_buffer->rear = 0;
    }

    // Determine how many bytes left can be written
    rx_buffer_size_left = sbv_cqbuff_avail_size (uart_instance->rx_buffer);
    rcv_size = (rcv_size < rx_buffer_size_left) ? rcv_size : rx_buffer_size_left;

    uart_instance->rx_buffer->head = (uart_instance->rx_buffer->head + \
                                        rcv_size) % uart_instance->rx_buffer->capacity;

    // Continue to register for UART DMA Idle line interrupt callback
    rx_buffer_cur_pos = sbv_cqbuff_head (uart_instance->rx_buffer);
    sbv_uart_stm32f1xx_rx_idle_deteciton_start (uart_instance->uart_handle,
                                                uart_instance->uart_rx_dma_handle, 
                                                rx_buffer_cur_pos, rx_buffer_size_left - rcv_size);
    // Notify the task that registered for the callback
    if (uart_instance->rx_notify_task != NULL) {
        sbv_rtos_notify_give_fromISR (uart_instance->rx_notify_task,
                                      &is_higher_priority_task_woken);
        sbv_rtos_port_yield_fromISR (is_higher_priority_task_woken);
    }
}

int
sbv_uart_stm32f1xx_rcv_data (sbv_uart_instance_t* uart_instance, uint8_t rcv_buffer[],
                             uint16_t buffer_size, uint16_t* rcv_size, uint16_t timeout_ms) {
    uint8_t* rx_buffer_ret_pos;
    uint16_t rx_buffer_size;
    sbv_rtos_tick_type_t tick_to_wait;

    if (! uart_instance || ! rcv_buffer || buffer_size == 0 || ! rcv_size) {
        LOG_ERROR ("Invalid input, skip receiving UART data");
        return SBV_ERROR;
    }

    tick_to_wait = sbv_rtos_ms_to_tick(timeout_ms);

    uart_instance->rx_notify_task = sbv_rtos_get_current_task_handle();

    // Blocking call until timeout, allow to continue to read
    // data even if no interrupt during timeout interval
    sbv_rtos_notify_take(SBV_RTOS_TRUE, tick_to_wait);

    uart_instance->rx_notify_task = NULL;

    rx_buffer_size = sbv_cqbuff_get_size (uart_instance->rx_buffer);
    if (rx_buffer_size == 0) {
        *rcv_size = 0;
        return SBV_OK;
    }

    LOG_DEBUG ("Receive %u bytes over UART %d", rx_buffer_size, uart_instance->port);

    rx_buffer_ret_pos = sbv_cqbuff_tail (uart_instance->rx_buffer);
    // If there is registered callback function, invoke that
    // Otherwise, return received data and size back to the caller
    if (uart_instance->rx_cb) {
        (*uart_instance->rx_cb) (rx_buffer_ret_pos, rx_buffer_size);
        /* Update current rear pointer position */
        uart_instance->rx_buffer->rear = (uart_instance->rx_buffer->rear + \
                                            rx_buffer_size) % uart_instance->rx_buffer->capacity;
    }
    else {
        if (rcv_buffer && buffer_size > 0) {
            rx_buffer_size = (rx_buffer_size < buffer_size) ? rx_buffer_size : buffer_size;
            rx_buffer_size = sbv_cqbuff_read (uart_instance->rx_buffer,
                                              rcv_buffer, rx_buffer_size);
            *rcv_size = rx_buffer_size;
        }
    }

    return SBV_OK;
}

int
sbv_uart_stm32f1xx_register_rx_cb (sbv_uart_instance_t* uart_instance,
                                   int (*rx_cb)(uint8_t *, const uint16_t)) {
    if (! rx_cb || ! uart_instance) {
        LOG_ERROR ("Invalid input, failed to register UART %d receive cb", uart_instance->port);
        return SBV_ERROR;
    }

    uart_instance->rx_cb = rx_cb;

    return SBV_OK;
}
#endif /* STM32F1xx */