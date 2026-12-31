#include <stdio.h>
#include <string.h>

#include "sbv.h"
#include "sbv_rtos.h"
#include "sbv_task.h"
#include "sbv_device_model.h"
#include "sbv_log.h"
#include "sbv_cqbuff.h"
#include "sbv_queue.h"
#include "sbv_can.h"
#include "sbv_can_msg.h"

sbv_task_id_t sbv_can_msg_rcv_task_map[SBV_CAN_MSG_MAX] = {
    SBV_TASK_UNKNOWN,           // SBV_CAN_MSG_UNKNOWN
    SBV_TASK_CAN_PROXY,         // SBV_CAN_MSG_DEVICE_HEARTBEAT
    SBV_TASK_CAN_PROXY,         // SBV_CAN_MSG_CONTROL_SPEED_TWIST_TARGET
    SBV_TASK_CAN_PROXY,         // SBV_CAN_MSG_CONTROL_BALANCE_TARGET
    SBV_TASK_TELEMETRY,         // SBV_CAN_MSG_TELEMETRY_REPORT
    SBV_TASK_OTA_SLAVE,         // SBV_CAN_MSG_OTA_MASTER_REQUEST
    SBV_TASK_OTA_MASTER,        // SBV_CAN_MSG_OTA_SLAVE_RESPONSE
};

int
sbv_can_msg_is_valid_type(sbv_can_msg_type_t msg_type) {
    return (msg_type > SBV_CAN_MSG_UNKNOWN && msg_type < SBV_CAN_MSG_MAX);
}

sbv_task_id_t
sbv_can_msg_get_task_handle_by_msg_type(sbv_can_msg_type_t msg_type) {
    if (! sbv_can_msg_is_valid_type(msg_type)) {
        return SBV_TASK_UNKNOWN;
    }

    return sbv_can_msg_rcv_task_map[msg_type];
}

int
sbv_can_msg_send_to_peer(sbv_can_msg_type_t msg_type, const uint8_t *data,
                         uint16_t data_length, uint16_t* sent_length,
                         sbv_device_model_t peer_id, uint16_t timeout_ms) {
    sbv_task_id_t task_id;
    const char* task_name;
    sbv_can_msg_t can_msg;
    int ret;

    if (! data || (data_length == 0)) {
        goto ERROR;
    }

    if (! sbv_can_msg_is_valid_type(msg_type)) {
        LOG_ERROR("Invalid CAN proxy msg type=%d", msg_type);
        goto ERROR;
    }

    // Get the current task name and mapping the task ID
    task_name = sbv_rtos_get_task_name(NULL);
    if (! task_name) {
        LOG_ERROR("Not found task, skip CAN msg");
        goto ERROR;
    }

    task_id = sbv_task_get_id_from_name(task_name);
    if (task_id == SBV_TASK_UNKNOWN) {
        LOG_ERROR("Not found task name=%s", task_name);
        goto ERROR;
    }

    memset(&can_msg, 0, sizeof(sbv_can_msg_t));

    *sent_length = (data_length <= SBV_CAN_MSG_QUEUE_MAX_LENGTH) ? data_length : SBV_CAN_MSG_QUEUE_MAX_LENGTH;
    memcpy(can_msg.msg, data, *sent_length);

    can_msg.h.client = task_id;
    can_msg.h.type   = SBV_MSG_CAN_PROXY;
    can_msg.h.length = *sent_length;

    can_msg.msg_type = msg_type;
    can_msg.peer_id  = peer_id;

    // Send a blocking queue msg to can proxy task
    ret = sbv_queue_send_msg_to_task(SBV_TASK_CAN_PROXY, &can_msg, timeout_ms);
    if (ret != SBV_OK) {
        LOG_ERROR("Failed send msg to CAN Proxy");
        goto ERROR;
    }

    return SBV_OK;

ERROR:
    *sent_length = 0;
    return SBV_ERROR;
}