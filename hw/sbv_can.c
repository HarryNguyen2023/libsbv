#include <string.h>

#include "sbv.h"
#include "sbv_rtos.h"
#include "sbv_cqbuff.h"
#include "sbv_can.h"

sbv_can_hw_cb_t sbv_can_hw_cb = {
#ifdef STM32F1xx
    .sbv_can_init            = sbv_can_stm32f1xx_init,
    .sbv_can_deinit          = sbv_can_stm32f1xx_deinit,
    .sbv_can_get_std_id      = sbv_can_stm32f1xx_std_id_get,
    .sbv_can_get_data_length = sbv_can_stm32f1xx_data_length_get,
    .sbv_can_send_data       = sbv_can_stm32f1xx_send_data,
    .sbv_can_rcv_data        = sbv_can_stm32f1xx_rcv_data,
#elif defined STM32F4xx
    .sbv_can_init            = sbv_can_stm32f4xx_init,
    .sbv_can_deinit          = sbv_can_stm32f4xx_deinit,
    .sbv_can_get_std_id      = sbv_can_stm32f4xx_std_id_get,
    .sbv_can_get_data_length = sbv_can_stm32f4xx_data_length_get,
    .sbv_can_send_data       = sbv_can_stm32f4xx_send_data,
    .sbv_can_rcv_data        = sbv_can_stm32f4xx_rcv_data,
#elif defined ESP32xx_IDF
    .sbv_can_init            = sbv_can_esp32s3_init,
    .sbv_can_deinit          = sbv_can_esp32s3_deinit,
    .sbv_can_get_std_id      = sbv_can_esp32s3_std_id_get,
    .sbv_can_get_data_length = sbv_can_esp32s3_data_length_get,
    .sbv_can_send_data       = sbv_can_esp32s3_send_data,
    .sbv_can_rcv_data        = sbv_can_esp32s3_rcv_data,
#endif /* STM32F1xx */
};

int
sbv_can_init(sbv_can_instance_t *can_instance, void *can_handle) {
    if (sbv_can_hw_cb.sbv_can_init)
        return (sbv_can_hw_cb.sbv_can_init) (can_instance, can_handle);

    return SBV_ERROR;
}

void
sbv_can_deinit(sbv_can_instance_t *can_instance) {
    if (sbv_can_hw_cb.sbv_can_deinit)
        (sbv_can_hw_cb.sbv_can_deinit) (can_instance);
}

int
sbv_can_get_std_id(const sbv_can_rx_header_t *can_header, uint32_t *std_id) {
    if (sbv_can_hw_cb.sbv_can_get_std_id)
        return (sbv_can_hw_cb.sbv_can_get_std_id)(can_header, std_id);

    return SBV_ERROR;
}

int
sbv_can_get_data_length(const sbv_can_rx_header_t *can_header, uint8_t *data_length) {
    if (sbv_can_hw_cb.sbv_can_get_data_length)
        return (sbv_can_hw_cb.sbv_can_get_data_length)(can_header, data_length);

    return SBV_ERROR;
}

uint16_t
sbv_can_send_data(sbv_can_instance_t *can_instance, uint32_t msg_id,
                  uint8_t *data, uint16_t length) {
    if (sbv_can_hw_cb.sbv_can_send_data)
        return (sbv_can_hw_cb.sbv_can_send_data) (can_instance, msg_id, data, length);

    return SBV_ERROR;
}

uint16_t
sbv_can_rcv_data(sbv_can_instance_t *can_instance,
                 uint8_t *rcv_buffer, uint16_t buffer_length,
                 uint16_t rcv_timeout_ms) {
    if (sbv_can_hw_cb.sbv_can_rcv_data)
        return (sbv_can_hw_cb.sbv_can_rcv_data) (can_instance, rcv_buffer,
                                                 buffer_length, rcv_timeout_ms);
    return 0;
}