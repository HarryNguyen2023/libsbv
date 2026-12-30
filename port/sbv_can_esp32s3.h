#ifndef __SBV_CAN_ESP32S3_H__
#define __SBV_CAN_ESP32S3_H__

#ifdef ESP32xx_IDF
#include "driver/twai.h"

#define SBV_CAN_MAX_CHANNEL             (1)
#define SBV_CAN_RCV_BUFFER_SIZE         (64)

typedef twai_message_t      sbv_can_tx_pkt_t;
typedef twai_message_t      sbv_can_rx_pkt_t;
typedef twai_message_t      sbv_can_rx_header_t;
typedef uint8_t             sbv_can_handle_t;

typedef struct sbv_can_instance_t {
    sbv_cqbuff*             can_rcv_buf;
    uint8_t                 can_driver_installed;
    uint8_t                 can_driver_started;
}sbv_can_instance_t;

int
sbv_can_esp32s3_init(sbv_can_instance_t *can_instance,
                     void *can_handle);
int
sbv_can_esp32s3_deinit(sbv_can_instance_t *can_instance);
uint16_t
sbv_can_esp32s3_send_data(sbv_can_instance_t *can_instance, uint32_t msg_id,
                          uint8_t *data, uint16_t length);
uint16_t
sbv_can_esp32s3_rcv_data (sbv_can_instance_t *can_instance,
                          uint8_t *rcv_buffer, uint16_t buffer_length,
                          uint16_t rcv_timeout_ms);
int
sbv_can_esp32s3_std_id_get(const sbv_can_rx_header_t *can_header,
                           uint32_t *std_id);
int
sbv_can_esp32s3_data_length_get(const sbv_can_rx_header_t *can_header,
                                uint8_t *data_length);
#endif /* ESP32xx_IDF */
#endif /* __SBV_CAN_ESP32S3_H__ */