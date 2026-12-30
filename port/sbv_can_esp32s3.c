#include <stdio.h>
#include <string.h>

#include "sbv.h"
#include "sbv_log.h"
#include "sbv_rtos.h"
#include "sbv_gpio.h"
#include "sbv_cqbuff.h"
#include "sbv_can.h"
#include "sbv_can_esp32s3.h"

#ifdef ESP32xx_IDF

twai_general_config_t   gen_config = TWAI_GENERAL_CONFIG_DEFAULT(GPIO_NUM_5, GPIO_NUM_4, TWAI_MODE_NORMAL);
twai_filter_config_t    filter_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();
twai_timing_config_t    time_config = TWAI_TIMING_CONFIG_500KBITS();

int
sbv_can_esp32s3_deinit(sbv_can_instance_t *can_instance) {
    int ret;

    if (!can_instance)
        return SBV_ERROR;

    if (can_instance->can_driver_started) {
        ret = twai_stop();
        if (ret != ESP_OK) {
            LOG_ERROR("Failed to stop TWAI driver, ret=%d", ret);
        } else {
            can_instance->can_driver_started = SBV_FALSE;
        }
    }

    if (can_instance->can_driver_installed) {
        ret = twai_driver_uninstall();
        if (ret != ESP_OK) {
            LOG_ERROR("Failed to uninstall TWAI driver, ret=%d", ret);
            return SBV_ERROR;
        }
        can_instance->can_driver_installed = SBV_FALSE;
        can_instance->can_driver_started = SBV_FALSE;
    }

    if (can_instance->can_rcv_buf) {
        sbv_cqbuff_delete(can_instance->can_rcv_buf);
        can_instance->can_rcv_buf = NULL;
    }

    return SBV_OK;
}

int
sbv_can_esp32s3_init(sbv_can_instance_t *can_instance,
                     void *can_handle) {
    int ret;

    (void)can_handle;
    if (!can_instance)
        return SBV_ERROR;

    memset(can_instance, 0, sizeof(sbv_can_instance_t));
    can_instance->can_rcv_buf = sbv_cqbuff_create(SBV_CAN_RCV_BUFFER_SIZE, sizeof(uint8_t));
    if (!can_instance->can_rcv_buf) {
        LOG_ERROR("Failed to allocate CAN receive buffer");
        return SBV_ERROR;
    }

    ret = twai_driver_install(&gen_config, &time_config, &filter_config);
    if (ret != ESP_OK) {
        LOG_ERROR("Failed to install TWAI driver, ret=%d", ret);
        goto DE_INIT;
    }
    can_instance->can_driver_installed = SBV_TRUE;

    ret = twai_start();
    if (ret != ESP_OK) {
        LOG_ERROR("Failed to start TWAI driver, ret=%d", ret);
        goto DE_INIT;
    }
    can_instance->can_driver_started = SBV_TRUE;

    return SBV_OK;

DE_INIT:
    sbv_can_esp32s3_deinit(can_instance);
    return SBV_ERROR;
}

static int
sbv_can_esp32s3_send_pkt(const sbv_can_tx_pkt_t *can_pkt) {
    int ret = SBV_OK;

    if(! can_pkt)
        return SBV_ERROR;

    ret = twai_transmit(can_pkt, sbv_rtos_ms_to_tick(0));

    return ret;
}

int
sbv_can_esp32s3_std_id_get(const sbv_can_rx_header_t *can_header,
                           uint32_t *std_id) {
    if (!can_header || !std_id || can_header->extd
        || can_header->identifier > 0x07FFu) {
        return SBV_ERROR;
    }

    *std_id = can_header->identifier;
    return SBV_OK;
}

int
sbv_can_esp32s3_data_length_get(const sbv_can_rx_header_t *can_header,
                                uint8_t *data_length) {
    if (!can_header || !data_length
        || can_header->data_length_code > SBV_CAN_DATA_MAX_SIZE) {
        return SBV_ERROR;
    }

    *data_length = can_header->data_length_code;
    return SBV_OK;
}

static int
sbv_can_esp32s3_header_format(sbv_can_tx_pkt_t *can_pkt, uint32_t msg_id,
                              uint8_t *data, uint16_t length) {
    int sent_bytes;

    if(!can_pkt || !data || !length)
        return 0;

    memset(can_pkt, 0, sizeof(sbv_can_tx_pkt_t));

    can_pkt->identifier         = msg_id & 0x07FF;
    can_pkt->extd               = SBV_FALSE;
    can_pkt->rtr                = SBV_FALSE;

    if(length <= SBV_CAN_DATA_MAX_SIZE) {
        can_pkt->data_length_code   = (length & 0xF);
        memcpy(can_pkt->data, data, length);
        sent_bytes                  = length;
    }
    else {
        can_pkt->data_length_code   = SBV_CAN_DATA_MAX_SIZE;
        memcpy(can_pkt->data, data, SBV_CAN_DATA_MAX_SIZE);
        sent_bytes                  = SBV_CAN_DATA_MAX_SIZE;
    }

    return sent_bytes;
}

uint16_t
sbv_can_esp32s3_send_data(sbv_can_instance_t *can_instance, uint32_t msg_id,
                          uint8_t *data, uint16_t length) {
    int ret = SBV_OK;
    uint16_t total_tx_bytes = 0, cur_tx_bytes = 0;
    sbv_can_tx_pkt_t can_tx_pkt;

    if(! can_instance || ! data || (length == 0)) {
        return SBV_ERROR;
    }

    while (total_tx_bytes < length) {
        cur_tx_bytes = sbv_can_esp32s3_header_format(&can_tx_pkt, msg_id,
                                                    data + total_tx_bytes,
                                                    length - total_tx_bytes);
        ret = sbv_can_esp32s3_send_pkt (&can_tx_pkt);
        if (ret != SBV_OK) {
            break;
        }
        total_tx_bytes += cur_tx_bytes;
    }

    return total_tx_bytes;
}

uint16_t
sbv_can_esp32s3_rcv_data (sbv_can_instance_t *can_instance,
                          uint8_t *rcv_buffer, uint16_t buffer_length,
                          uint16_t rcv_timeout_ms) {
    int ret;
    uint16_t rx_buffer_size;
    sbv_rtos_tick_type_t tick_to_wait;
    sbv_can_rx_pkt_t can_rx_pkt;

    if (! can_instance || ! rcv_buffer || buffer_length == 0) {
        LOG_ERROR ("Invallid input, skipping receive CAN data");
        return 0;
    }

    tick_to_wait = sbv_rtos_ms_to_tick(rcv_timeout_ms);

    memset(&can_rx_pkt, 0, sizeof(sbv_can_rx_pkt_t));

    ret = twai_receive(&can_rx_pkt, tick_to_wait);
    if (ret != SBV_OK) {
        LOG_ERROR ("Failed to rcv CAN data, ret=%d", ret);
        return 0;
    }

    if (can_instance->can_rcv_buf) {
        sbv_cqbuff_write (can_instance->can_rcv_buf,
                          (unsigned char *)&can_rx_pkt, sizeof(sbv_can_rx_pkt_t));
    }

    rx_buffer_size = sbv_cqbuff_get_size (can_instance->can_rcv_buf);
    if (rx_buffer_size == 0)
        return 0;

    LOG_DEBUG ("Received %u bytes via CAN RX", rx_buffer_size);

    rx_buffer_size = (rx_buffer_size < buffer_length) ? rx_buffer_size : buffer_length;
    rx_buffer_size = sbv_cqbuff_read (can_instance->can_rcv_buf,
                                      rcv_buffer, rx_buffer_size);

    return rx_buffer_size;
}
#endif /* ESP32xx_IDF */