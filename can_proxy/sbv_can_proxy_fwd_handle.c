#include "sbv.h"
#include "sbv_rtos.h"
#include "sbv_task.h"
#include "sbv_device_model.h"
#include "sbv_cqbuff.h"
#include "sbv_log.h"
#include "sbv_common_types.h"
#include "sbv_can.h"
#include "sbv_can_msg.h"
#include "sbv_can_proxy.h"
#include "sbv_can_proxy_fwd_handle.h"

#define SBV_CAN_PROXY_CAN_TX_RETRY_MAX (5)

extern sbv_can_proxy_server_t sbv_can_proxy_server;
extern int sbv_can_proxy_is_peer_active(sbv_device_model_t peer);
extern uint32_t sbv_can_proxy_get_msg_id(sbv_can_msg_type_t msg_type,
                                         sbv_device_model_t peer);

int
sbv_can_proxy_fwd_handle_to_internal_task(sbv_task_id_t task,
                                          sbv_can_msg_type_t msg_type,
                                          const uint8_t *data,
                                          uint16_t data_length) {
    (void)task;

    if (!data || (data_length == 0)) {
        return SBV_ERROR;
    }

    switch (msg_type)
    {
    case SBV_CAN_MSG_TELEMETRY_REPORT:
        /* code */
        break;
    case SBV_CAN_MSG_OTA_MASTER_REQUEST:
        break;
    case SBV_CAN_MSG_OTA_SLAVE_RESPONSE:
        break;
    default:
        LOG_WARN("Unknonw CAN external msg type=%d", msg_type);
        return SBV_ERROR;
    }

    return SBV_OK;
}

int
sbv_can_proxy_fwd_handle_internal_msg(sbv_can_msg_t *can_msg) {
    uint16_t sent_bytes, total_sent_bytes, data_length;
    uint32_t msg_id;
    uint8_t try_num;

    if (!can_msg)
        return SBV_ERROR;

    if (can_msg->h.type != SBV_MSG_CAN_PROXY) {
        LOG_ERROR("Invalid can proxy msg type=%d", can_msg->h.type);
        return SBV_ERROR;
    }

    if (can_msg->h.length == 0
        || can_msg->h.length >= SBV_CAN_MSG_QUEUE_MAX_LENGTH) {
        LOG_ERROR("Invalid can proxy msg length=%d", can_msg->h.length);
        return SBV_ERROR;
    }

    total_sent_bytes = 0;
    data_length = can_msg->h.length;

    if (can_msg->peer_id != SBV_DEVICE_MAX
        && sbv_can_proxy_is_peer_active(can_msg->peer_id) == SBV_FALSE) {
        LOG_ERROR("Peer=%d is inactive, skip sending CAN msg", can_msg->peer_id);
        return SBV_ERROR;
    }

    if (!sbv_can_msg_is_valid_type(can_msg->msg_type)) {
        LOG_ERROR("Invalid CAN msg type=%d", can_msg->msg_type);
        return SBV_ERROR;
    }
    msg_id = sbv_can_proxy_get_msg_id(can_msg->msg_type, can_msg->peer_id);

    try_num = 0;
    do {
        sent_bytes = sbv_can_send_data(sbv_can_proxy_server.can, msg_id,
                                       can_msg->msg + total_sent_bytes,
                                       data_length - total_sent_bytes);
        if (sent_bytes >= data_length) {
            break;
        }

        if (++try_num >= SBV_CAN_PROXY_CAN_TX_RETRY_MAX) {
            LOG_ERROR("Failed send CAN msg after %d try", try_num);
            return SBV_ERROR;
        }

        total_sent_bytes += sent_bytes;
    } while (total_sent_bytes < data_length);

    return SBV_OK;
}
