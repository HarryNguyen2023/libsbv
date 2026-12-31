#ifndef SBV_CAN_H
#define SBV_CAN_H

#include "sbv.h"
#include "sbv_rtos.h"

#define SBV_CAN_DATA_MAX_SIZE           (8) // Standard CAN2.0 allow 8 bytes data length

#ifdef STM32F1xx
#include "sbv_can_stm32f1xx.h"
#elif defined STM32F4xx
#include "sbv_can_stm32f4xx.h"
#elif defined ESP32xx_IDF
#include "sbv_can_esp32s3.h"
#endif /*STM32F1xx*/

typedef struct sbv_can_hw_cb_t {
    int (*sbv_can_init) (sbv_can_instance_t *, void *);
    void (*sbv_can_deinit) (sbv_can_instance_t *);
    int (*sbv_can_get_std_id) (const sbv_can_rx_header_t *, uint32_t *);
    int (*sbv_can_get_data_length) (const sbv_can_rx_header_t *, uint8_t *);
    uint16_t (*sbv_can_send_data) (sbv_can_instance_t *, uint32_t, uint8_t *, uint16_t);
    uint16_t (*sbv_can_rcv_data) (sbv_can_instance_t *, uint8_t *, uint16_t, uint16_t);
} sbv_can_hw_cb_t;

int
sbv_can_init(sbv_can_instance_t *can_instance, void *can_handle);
void
sbv_can_deinit(sbv_can_instance_t *can_instance);
int
sbv_can_get_std_id(const sbv_can_rx_header_t *can_header, uint32_t *std_id);
int
sbv_can_get_data_length(const sbv_can_rx_header_t *can_header, uint8_t *data_length);
uint16_t
sbv_can_send_data(sbv_can_instance_t *can_instance, uint32_t msg_id,
                  uint8_t *data, uint16_t length);
uint16_t
sbv_can_rcv_data(sbv_can_instance_t *can_instance,
                 uint8_t *rcv_buffer, uint16_t buffer_length,
                 uint16_t rcv_timeout_ms);
#endif /*SBV_CAN_H*/