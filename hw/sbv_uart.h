#ifndef SBV_UART_H
#define SBV_UART_H

#include "sbv.h"
#include "sbv_cqbuff.h"
#include "sbv_gpio.h"

typedef enum sbv_uart_baudrate_t {
    SBV_UART_BAUDRATE_9600      = 9600,
    SBV_UART_BAUDRATE_19200     = 19200, 
    SBV_UART_BAUDRATE_38400     = 38400,
    SBV_UART_BAUDRATE_57600     = 57600,
    SBV_UART_BAUDRATE_115200    = 115200,
} sbv_uart_baudrate_t;

#ifdef STM32F1xx
#include "sbv_uart_stm32f1xx.h"
#elif defined STM32F4xx
#include "sbv_uart_stm32f4xx.h"
#elif defined ESP32xx_IDF
#include "sbv_uart_esp32s3.h"
#endif

struct sbv_uart_hw_cb_t {
    int (*sbv_uart_init) (sbv_uart_instance_t *, sbv_uart_handle_t *, sbv_uart_dma_handle_t *, sbv_uart_baudrate_t, const sbv_gpio_num_t[2]);
    int (*sbv_uart_deinit) (sbv_uart_instance_t *);
    int (*sbv_uart_send_data) (sbv_uart_instance_t *, uint8_t *, uint16_t, uint16_t);
    int (*sbv_uart_rcv_data) (sbv_uart_instance_t *, uint8_t[], uint16_t, uint16_t *, uint16_t);
    int (*sbv_uart_register_rx_cb) (sbv_uart_instance_t *, int (*uart_rx_cb)(uint8_t *, const uint16_t));
};

int
sbv_uart_init (sbv_uart_instance_t *uart_instance, sbv_uart_handle_t* uart_handle,
               sbv_uart_dma_handle_t* uart_dma_handle, sbv_uart_baudrate_t baudrate, const sbv_gpio_num_t uart_pin[2]);
int
sbv_uart_deinit(sbv_uart_instance_t *uart_instance);
int
sbv_uart_send_data(sbv_uart_instance_t *uart_instance, uint8_t* data, uint16_t data_size, uint16_t timeout_ms);
int
sbv_uart_rcv_data (sbv_uart_instance_t* uart_instance, uint8_t rcv_buffer[], uint16_t buffer_size, uint16_t* rcv_size, uint16_t timeout_ms);
int
sbv_uart_register_rx_cb (sbv_uart_instance_t *, int (*uart_rx_cb)(uint8_t *, const uint16_t));

#endif /*SBV_UART_H*/