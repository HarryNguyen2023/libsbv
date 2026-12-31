#include "stdio.h"

#include "sbv.h"
#include "sbv_rtos.h"
#include "sbv_uart.h"
#include "sbv_gpio.h"

struct sbv_uart_hw_cb_t sbv_uart_hw_cb = {
#ifdef STM32F1xx
    .sbv_uart_init              = sbv_uart_stm32f1xx_init,
    .sbv_uart_deinit            = sbv_uart_stm32f1xx_deinit,
    .sbv_uart_send_data         = sbv_uart_stm32f1xx_send_data,
    .sbv_uart_rcv_data          = sbv_uart_stm32f1xx_rcv_data,
    .sbv_uart_register_rx_cb    = sbv_uart_stm32f1xx_register_rx_cb,
#elif defined STM32F4xx
    .sbv_uart_init              = sbv_uart_stm32f4xx_init,
    .sbv_uart_deinit            = sbv_uart_stm32f4xx_deinit,
    .sbv_uart_send_data         = sbv_uart_stm32f4xx_send_data,
    .sbv_uart_rcv_data          = sbv_uart_stm32f4xx_rcv_data,
    .sbv_uart_register_rx_cb    = sbv_uart_stm32f4xx_register_rx_cb,
#elif defined ESP32xx_IDF
    .sbv_uart_init              = sbv_uart_esp32s3_init,
    .sbv_uart_deinit            = sbv_uart_esp32s3_deinit,
    .sbv_uart_send_data         = sbv_uart_esp32s3_send_data,
    .sbv_uart_rcv_data          = sbv_uart_esp32s3_rcv_data,
    .sbv_uart_register_rx_cb    = sbv_uart_esp32s3_register_rx_cb,
#endif /* STM32F1xx */
};

int
sbv_uart_init (sbv_uart_instance_t *uart_instance, sbv_uart_handle_t* uart_handle,
               sbv_uart_dma_handle_t* uart_dma_handle, sbv_uart_baudrate_t baudrate, const sbv_gpio_num_t uart_pin[2]) {
    if (sbv_uart_hw_cb.sbv_uart_init)
        return (sbv_uart_hw_cb.sbv_uart_init) (uart_instance, uart_handle, uart_dma_handle, baudrate, uart_pin);

    return SBV_ERROR;
}

int
sbv_uart_deinit(sbv_uart_instance_t *uart_instance) {
    if (sbv_uart_hw_cb.sbv_uart_deinit)
        return (sbv_uart_hw_cb.sbv_uart_deinit) (uart_instance);

    return SBV_ERROR;
}

int
sbv_uart_send_data (sbv_uart_instance_t *uart_instance, uint8_t* data,
                    uint16_t data_size, uint16_t timeout_ms) {
    if (sbv_uart_hw_cb.sbv_uart_send_data)
        return (sbv_uart_hw_cb.sbv_uart_send_data) (uart_instance, data,
                                                    data_size, timeout_ms);

    return SBV_ERROR;
}

int
sbv_uart_rcv_data (sbv_uart_instance_t* uart_instance,
                   uint8_t rcv_buffer[], uint16_t buffer_size,
                   uint16_t* rcv_size, uint16_t timeout_ms) {
    if (sbv_uart_hw_cb.sbv_uart_rcv_data)
        return (sbv_uart_hw_cb.sbv_uart_rcv_data) (uart_instance, rcv_buffer,
                                                   buffer_size, rcv_size, timeout_ms);
    return SBV_ERROR;
}

int
sbv_uart_register_rx_cb (sbv_uart_instance_t *uart_instance, int (*uart_rx_cb)(uint8_t *, const uint16_t)) {
    if (sbv_uart_hw_cb.sbv_uart_register_rx_cb)
        return (sbv_uart_hw_cb.sbv_uart_register_rx_cb) (uart_instance, uart_rx_cb);

    return SBV_ERROR;
}