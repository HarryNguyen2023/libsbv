#include "sbv.h"
#include "sbv_device_model.h"
#include "sbv_queue.h"
#include "sbv_log.h"
#include "sbv_can_msg.h"
#include "sbv_control_balance.h"
#include "sbv_can_proxy_internal_handle.h"

extern sbv_control_balance_t sbv_control_balance;

int
sbv_can_proxy_internal_handle_device_heartbeat(const uint8_t *data, uint16_t data_length) {
    (void)data;
    if (data_length != 0) {
        LOG_ERROR("Heartbeat message must not contain a payload");
        return SBV_ERROR;
    }

    return SBV_OK;
}

int
sbv_can_proxy_internal_handle_control_speed_twist_target(const uint8_t *data, uint16_t data_length) {
    sbv_control_balance_speed_twist_target_msg_t *target_msg;

    if (! data || data_length != sizeof(sbv_control_balance_speed_twist_target_msg_t)) {
        LOG_ERROR("Invalid speed twist target input");
        return SBV_ERROR;
    }

    target_msg = (sbv_control_balance_speed_twist_target_msg_t *)data;
    if (! target_msg) {
        return SBV_ERROR;
    }

    sbv_control_balance_set_robot_speed_twist_target(&sbv_control_balance,
                                                     target_msg->speed_target,
                                                     target_msg->twist_target);

    LOG_INFO("Handle ctrl speed twist target msg[speed=%.2f][twist=%.2f]",
             target_msg->speed_target, target_msg->twist_target);
    return SBV_OK;
}

int
sbv_can_proxy_internal_handle_control_balance_target(const uint8_t *data, uint16_t data_length) {
    sbv_control_balance_target_msg_t *target_msg;

    if (! data || data_length != sizeof(sbv_control_balance_target_msg_t)) {
        LOG_ERROR("Invalid speed twist target input");
        return SBV_ERROR;
    }

    target_msg = (sbv_control_balance_target_msg_t *)data;
    if (! target_msg) {
        return SBV_ERROR;
    }

    sbv_control_balance_set_balance_control_target(&sbv_control_balance, target_msg->balance_target);

    LOG_INFO("Handle ctrl balance target msg[angular=%.2f]", target_msg->balance_target);

    return SBV_OK;
}

int
sbv_can_proxy_internal_handle(sbv_can_msg_type_t msg_type, const uint8_t *data,
                              uint16_t data_length) {

    switch (msg_type)
    {
    case SBV_CAN_MSG_DEVICE_HEARTBEAT:
        return sbv_can_proxy_internal_handle_device_heartbeat(data, data_length);

    case SBV_CAN_MSG_CONTROL_SPEED_TWIST_TARGET:
        return sbv_can_proxy_internal_handle_control_speed_twist_target(data, data_length);

    case SBV_CAN_MSG_CONTROL_BALANCE_TARGET:
        return sbv_can_proxy_internal_handle_control_balance_target(data, data_length);

    default:
        LOG_WARN("Unknonw CAN msg type=%d", msg_type);
        return SBV_ERROR;
    }

    return SBV_OK;
}
