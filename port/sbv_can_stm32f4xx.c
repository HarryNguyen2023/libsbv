#include <string.h>

#include "sbv.h"
#include "sbv_log.h"
#include "sbv_rtos.h"
#include "sbv_cqbuff.h"
#include "sbv_can.h"
#include "sbv_can_stm32f4xx.h"

#ifdef STM32F4xx

struct sbv_can_instances_list_t sbv_can_instances_list = {0};

#define sbv_can_stm32f4xx_rx_hw_callback \
        HAL_CAN_RxFifo0MsgPendingCallback

/* Return the can instance that owns the given HAL can handle. */
static sbv_can_instance_t*
sbv_can_stm32f4xx_get_instance_by_handle(sbv_can_handle_t* can_handle) {
    if (! can_handle)
        return NULL;

    for (uint8_t i = 0; i < SBV_CAN_MAX_CHANNEL; ++i) {
        if (sbv_can_instances_list.list[i]
            && sbv_can_instances_list.list[i]->can_handle == can_handle) {
           return sbv_can_instances_list.list[i];
        }
    }

    return NULL;
}

/* Register a new can instance in the internal instance list. */
static int
sbv_can_stm32f4xx_add_instance_to_list(sbv_can_instance_t *can_instance) {
    if (! can_instance)
        return SBV_ERROR;

    for (uint8_t i = 0; i < SBV_CAN_MAX_CHANNEL; ++i) {
        if (sbv_can_instances_list.list[i] == NULL) {
           sbv_can_instances_list.list[i] =  can_instance;
           return SBV_OK;
        }
    }

    return SBV_ERROR;
}

static int
sbv_can_stm32f4xx_remove_instance_from_list(sbv_can_instance_t *can_instance) {
    if (! can_instance)
        return SBV_ERROR;

    for (uint8_t i = 0; i < SBV_CAN_MAX_CHANNEL; ++i) {
        if (sbv_can_instances_list.list[i]
            && sbv_can_instances_list.list[i]->can_handle == can_instance->can_handle) {
           sbv_can_instances_list.list[i] =  NULL;
           return SBV_OK;
        }
    }

    return SBV_ERROR;
}

static int
sbv_can_stm32f4xx_callback_register(sbv_can_handle_t *can_handle) {
    int ret = SBV_OK;

    if (! can_handle)
        return SBV_ERROR;

    ret = HAL_CAN_ActivateNotification(can_handle, CAN_IT_RX_FIFO0_MSG_PENDING);
    if (ret != HAL_OK) {
        return SBV_ERROR;
    }

    return SBV_OK;
}

int
sbv_can_stm32f4xx_init(sbv_can_instance_t *can_instance,
                       void *can_handle) {
    int ret;
    sbv_can_handle_t *can_hw_handle = can_handle;

    if (! can_instance || ! can_hw_handle)
        return SBV_ERROR;

    CAN_FilterTypeDef filter = {0};
    filter.FilterBank = 0;
    filter.FilterMode = CAN_FILTERMODE_IDMASK;
    filter.FilterScale = CAN_FILTERSCALE_32BIT;
    filter.FilterIdHigh = 0;
    filter.FilterIdLow = 0;
    filter.FilterMaskIdHigh = 0;
    filter.FilterMaskIdLow = 0;
    filter.FilterFIFOAssignment = CAN_FILTER_FIFO0;
    filter.FilterActivation = ENABLE;
    filter.SlaveStartFilterBank = 14;
    ret = HAL_CAN_ConfigFilter(can_hw_handle, &filter);
    if (ret != HAL_OK) {
        LOG_ERROR("Failed to configure CAN filter");
        return SBV_ERROR;
    }

    if (sbv_can_stm32f4xx_add_instance_to_list(can_instance) != SBV_OK) {
        LOG_ERROR ("Failed to add new CAN instance to list");
        return SBV_ERROR;
    }

    memset(can_instance, 0, sizeof (sbv_can_instance_t));

    can_instance->can_rx_notify_task  = NULL;
    can_instance->can_handle          = can_hw_handle;
    can_instance->can_reg_callback    = SBV_FALSE;
    can_instance->can_rcv_buf         = sbv_cqbuff_create(SBV_CAN_RCV_BUFFER_SIZE, sizeof(uint8_t));
    if (can_instance->can_rcv_buf == NULL) {
        LOG_ERROR("Failed allocate CAN rcv buffer");
        goto DE_INIT;
    }

    ret = HAL_CAN_Start(can_hw_handle);
    if (ret != HAL_OK) {
        LOG_ERROR("Failed start CAN HW");
        goto DE_INIT;
    }

    return SBV_OK;

DE_INIT:
    sbv_can_stm32f4xx_deinit(can_instance);
    return SBV_ERROR;
}

void
sbv_can_stm32f4xx_deinit(sbv_can_instance_t *can_instance) {
    if (! can_instance)
        return;

    if (can_instance->can_rcv_buf) {
        sbv_cqbuff_delete(can_instance->can_rcv_buf);
        can_instance->can_rcv_buf = NULL;
    }

    HAL_CAN_Stop(can_instance->can_handle);

    sbv_can_stm32f4xx_remove_instance_from_list(can_instance);
}

static int
sbv_can_stm32f4xx_header_format(sbv_can_tx_pkt_t *can_pkt, uint32_t msg_id,
                                uint8_t *data, uint16_t length) {
    int sent_bytes;

    if(! can_pkt || ! data || length == 0)
        return 0;

    memset(can_pkt, 0, sizeof(sbv_can_tx_pkt_t));

    can_pkt->sbv_can_header.StdId   = msg_id & (0x07FF);    // The standard ID field length is only 11 bits
    can_pkt->sbv_can_header.IDE     = CAN_ID_STD;
    can_pkt->sbv_can_header.RTR     = CAN_RTR_DATA;

    if(length <= SBV_CAN_DATA_MAX_SIZE) {
        can_pkt->sbv_can_header.DLC = (length & 0xF);       // The length field length is only 4 bits
        memcpy(can_pkt->sbv_can_data, data, length);
        sent_bytes                  = length;
    }
    else {
        can_pkt->sbv_can_header.DLC = SBV_CAN_DATA_MAX_SIZE;
        memcpy(can_pkt->sbv_can_data, data, SBV_CAN_DATA_MAX_SIZE);
        sent_bytes                  = SBV_CAN_DATA_MAX_SIZE;
    }

    return sent_bytes;
}

int
sbv_can_stm32f4xx_send_pkt(sbv_can_handle_t *can_handle, sbv_can_tx_pkt_t *can_pkt) {
    int ret = SBV_OK;

    if(! can_handle || ! can_pkt)
        return SBV_ERROR;

    ret = HAL_CAN_AddTxMessage(can_handle, &(can_pkt->sbv_can_header),
                               can_pkt->sbv_can_data, &(can_pkt->sbv_can_mailbox));
    if (ret != HAL_OK) {
        return SBV_ERROR;
    }

    return SBV_OK;
}

int
sbv_can_stm32f4xx_std_id_get(const sbv_can_rx_header_t *can_header,
                             uint32_t *std_id) {
    if (!can_header || !std_id || can_header->IDE != CAN_ID_STD
        || can_header->StdId > 0x07FFu) {
        return SBV_ERROR;
    }

    *std_id = can_header->StdId;
    return SBV_OK;
}

int
sbv_can_stm32f4xx_data_length_get(const sbv_can_rx_header_t *can_header,
                                  uint8_t *data_length) {
    if (!can_header || !data_length || can_header->DLC > SBV_CAN_DATA_MAX_SIZE) {
        return SBV_ERROR;
    }

    *data_length = (uint8_t)can_header->DLC;
    return SBV_OK;
}

uint16_t
sbv_can_stm32f4xx_send_data(sbv_can_instance_t *can_instance, uint32_t msg_id,
                            uint8_t *data, uint16_t length) {
    int ret = SBV_OK;
    uint16_t total_tx_bytes = 0, cur_tx_bytes = 0;
    sbv_can_tx_pkt_t can_tx_pkt;

    if(! can_instance || ! data || (length == 0)) {
        return SBV_ERROR;
    }

    while (total_tx_bytes < length) {
        cur_tx_bytes = sbv_can_stm32f4xx_header_format(&can_tx_pkt, msg_id,
                                                        data + total_tx_bytes,
                                                        length - total_tx_bytes);
        ret = sbv_can_stm32f4xx_send_pkt(can_instance->can_handle, &can_tx_pkt);
        if (ret != SBV_OK) {
            break;
        }
        total_tx_bytes += cur_tx_bytes;
    }

    return total_tx_bytes;
}

void
sbv_can_stm32f4xx_rx_hw_callback(sbv_can_handle_t *can_hanlde) {
    int ret;
    sbv_can_instance_t *can_instance = NULL;
    sbv_rtos_base_type_t is_higher_prio_task_woken = SBV_RTOS_FALSE;
    sbv_can_rx_pkt_t can_rx_packet;

    memset (&can_rx_packet, 0, sizeof(sbv_can_rx_pkt_t));

    can_instance = sbv_can_stm32f4xx_get_instance_by_handle(can_hanlde);
    if (can_instance == NULL) {
        return;
    }

    ret = HAL_CAN_GetRxMessage(can_hanlde, CAN_RX_FIFO0,
                               &(can_rx_packet.sbv_can_header),
                               can_rx_packet.sbv_can_data);
    if (ret != SBV_OK) {
        return;
    }

    if (can_instance->can_rcv_buf) {
        sbv_cqbuff_write (can_instance->can_rcv_buf,
                          (unsigned char *)&can_rx_packet, sizeof(sbv_can_rx_pkt_t));
    }

    if(can_instance->can_rx_notify_task != NULL) {
        sbv_rtos_notify_give_fromISR(can_instance->can_rx_notify_task,
                                     &is_higher_prio_task_woken);
        sbv_rtos_port_yield_fromISR(is_higher_prio_task_woken);
    }
}

uint16_t
sbv_can_stm32f4xx_rcv_data (sbv_can_instance_t *can_instance,
                            uint8_t *rcv_buffer, uint16_t buffer_length,
                            uint16_t rcv_timeout_ms) {
    uint16_t rx_buffer_size;
    sbv_rtos_tick_type_t tick_to_wait;

    if (! can_instance || ! rcv_buffer || buffer_length == 0) {
        LOG_ERROR("Invalid input, skipping rcv CAN");
        return 0;
    }

    tick_to_wait = sbv_rtos_ms_to_tick(rcv_timeout_ms);

    if (can_instance->can_reg_callback == SBV_FALSE) {
        sbv_can_stm32f4xx_callback_register (can_instance->can_handle);
        can_instance->can_reg_callback = SBV_TRUE;
    }

    can_instance->can_rx_notify_task = sbv_rtos_get_current_task_handle();

    sbv_rtos_notify_take(SBV_RTOS_TRUE, tick_to_wait);

    can_instance->can_rx_notify_task = NULL;

    rx_buffer_size = sbv_cqbuff_get_size (can_instance->can_rcv_buf);
    if (rx_buffer_size == 0)
        return 0;

    LOG_DEBUG("Rcv %u bytes via CAN RX", rx_buffer_size);

    rx_buffer_size = (rx_buffer_size < buffer_length) ? rx_buffer_size : buffer_length;
    rx_buffer_size = sbv_cqbuff_read (can_instance->can_rcv_buf,
                                      rcv_buffer, rx_buffer_size);

    return rx_buffer_size;
}
#endif  /*STM32F4xx*/