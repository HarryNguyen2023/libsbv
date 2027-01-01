#include "sbv.h"
#include "sbv_device_model.h"
#include "sbv_queue.h"
#include "sbv_log.h"
#include "sbv_can_msg.h"
#include "sbv_control_balance.h"
#include "sbv_can_proxy_peer.h"
#include "sbv_can_proxy_internal_handle.h"

extern sbv_control_balance_t sbv_control_balance;

int
sbv_can_proxy_internal_handle_device_heartbeat(const uint8_t *data, uint16_t data_length) {
    int ret;
    sbv_rtos_tick_type_t tick_now;
    sbv_can_proxy_peer_heartbeat_msg_t *heartbeat_msg;
    sbv_device_model_t peer;
    sbv_rtos_timer_handle_t peer_heartbeat_timer;

    if (! data || data_length != sizeof(sbv_can_proxy_peer_heartbeat_msg_t)) {
        LOG_ERROR("Heartbeat message must not contain a payload");
        return SBV_ERROR;
    }

    heartbeat_msg = (sbv_can_proxy_peer_heartbeat_msg_t *)data;
    peer = heartbeat_msg->device;
    LOG_INFO("Receive heartbeat msg from peer=%d", peer);

    if (! sbv_can_proxy_peer_is_device_valid(peer)) {
        LOG_ERROR("Receive invalid peer heartbeat msg, peer=%d", peer);
        return SBV_ERROR;
    }

    tick_now = sbv_rtos_get_tick();
    ret = sbv_can_proxy_peer_set_last_active(peer, SBV_TRUE, tick_now);
    if (ret != SBV_OK) {
        LOG_ERROR("Failed set last active of peer=%d", peer);
        return ret;
    }

    ret = sbv_can_proxy_peer_get_heartbeat_timer(peer, &peer_heartbeat_timer);
    if (ret != SBV_OK) {
        LOG_ERROR("Failed get heartbeat timer of peer=%d", peer);
        return ret;
    }

    if (peer_heartbeat_timer) {
        ret = sbv_can_proxy_peer_reset_heartbeat_timer(peer);
        if (ret != SBV_OK) {
            LOG_ERROR("Failed reset hearttbeat timer of peer=%d", peer);
            return ret;
        }
    } else {
        sbv_can_proxy_peer_delete_heartbeat_timer(peer);
        ret = sbv_can_proxy_peer_create_heartbeat_timer(peer);
        if (ret != SBV_OK) {
            LOG_ERROR("Failed create hearttbeat timer of peer=%d", peer);
            return ret;
        }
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
