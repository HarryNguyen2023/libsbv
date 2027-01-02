#include <stdio.h>
#include <stdint.h>
#include <string.h>

#include "sbv.h"
#include "sbv_rtos.h"
#include "sbv_task.h"
#include "sbv_log.h"
#include "sbv_common_types.h"
#include "sbv_device_model.h"
#include "sbv_cqbuff.h"
#include "sbv_can.h"
#include "sbv_can_msg.h"
#include "sbv_can_proxy.h"
#include "sbv_can_proxy_peer.h"

#define SBV_CAN_PROXY_TIMER_DELETE_TIMEOUT_MS   (10)
#define SBV_CAN_PROXY_TIMER_START_TIMEOUT_MS    (5)
#define SBV_CAN_PROXY_TIMER_RESET_TIMEOUT_MS    (5)

#define SBV_CAN_PROXY_HEARTBEAT_TIMER_NAME_LEN  (32)

#define SBV_CAN_PROXY_DEVICE_HEARTBEAT_SEND_PERIOD_MS   (2000)
#define SBV_CAN_PROXY_PEER_HEARTBEAT_RCV_TIMEOUT_MS     (SBV_CAN_PROXY_DEVICE_HEARTBEAT_SEND_PERIOD_MS * 3)

extern sbv_can_proxy_server_t sbv_can_proxy_server;
extern uint32_t sbv_can_proxy_get_msg_id(sbv_can_msg_type_t msg_type,
                                         sbv_device_model_t peer);

#define SBV_CAN_PROXY_PEER_STATUS_MU_LOCK   \
        sbv_rtos_mutex_lock(sbv_can_proxy_server.peer_status_mu);
#define SBV_CAN_PROXY_PEER_STATUS_MU_UNLOCK   \
        sbv_rtos_mutex_unlock(sbv_can_proxy_server.peer_status_mu);

static sbv_can_proxy_peer_status_t sbv_can_proxy_peer_status[SBV_DEVICE_MAX] = {
    {SBV_FALSE, 0, NULL},             // SBV_DEVICE_UNKNOWN
    {SBV_FALSE, 0, NULL},             // SBV_DEVICE_MASTER_ESP32
    {SBV_FALSE, 0, NULL},             // SBV_DEVICE_SLAVE_STM32
};

static char sbv_can_proxy_peer_heartbeat_timer_names[SBV_DEVICE_MAX][SBV_CAN_PROXY_HEARTBEAT_TIMER_NAME_LEN];

int
sbv_can_proxy_peer_is_device_valid(sbv_device_model_t peer) {
    return (peer > SBV_DEVICE_UNKNOWN && peer < SBV_DEVICE_MAX && peer != self_device_id);
}

uint8_t
sbv_can_proxy_peer_is_active(sbv_device_model_t peer) {
    if (! sbv_can_proxy_peer_is_device_valid(peer)) {
        return SBV_FALSE;
    }

    return (sbv_can_proxy_peer_status[peer].is_active);
}

int
sbv_can_proxy_peer_get_last_active(sbv_device_model_t peer, sbv_rtos_tick_type_t* last_active_tick) {
    if (! sbv_can_proxy_peer_is_device_valid(peer) || ! last_active_tick) {
        return SBV_ERROR;
    }

    *last_active_tick = sbv_can_proxy_peer_status[peer].last_active_tick;

    return SBV_OK;
}

int
sbv_can_proxy_peer_set_last_active(sbv_device_model_t peer, uint8_t is_active,
                                   sbv_rtos_tick_type_t last_active_tick) {
    sbv_can_proxy_peer_status_t peer_status = {
        .is_active          = is_active,
        .last_active_tick   = last_active_tick
    };

    if (! sbv_can_proxy_peer_is_device_valid(peer)
        || (is_active != SBV_TRUE && is_active != SBV_FALSE)) {
        return SBV_ERROR;
    }

    sbv_can_proxy_peer_status[peer] = peer_status;

    LOG_INFO("Peer=%d last active tick=%u", peer, last_active_tick);
    return SBV_OK;
}

int
sbv_can_proxy_peer_set_inactive(sbv_device_model_t peer) {
    if (! sbv_can_proxy_peer_is_device_valid(peer)) {
        return SBV_ERROR;
    }

    sbv_can_proxy_peer_status[peer].is_active = SBV_FALSE;

    LOG_INFO("Peer=%d becoming inactive", peer);
    return SBV_OK;
}

void
sbv_can_proxy_peer_heartbeat_monitor_callback(sbv_rtos_timer_handle_t timer) {
    sbv_device_model_t peer;

    peer = (sbv_device_model_t)(uintptr_t)sbv_rtos_timer_get_id(timer);
    if (! sbv_can_proxy_peer_is_device_valid(peer)) {
        return;
    }

    // Remove the heartbeat timer from the status table
    sbv_can_proxy_peer_delete_heartbeat_timer(peer);

    // Set peer status to inactive
    sbv_can_proxy_peer_set_inactive(peer);
}

int
sbv_can_proxy_peer_is_heartbeat_timer_active(sbv_device_model_t peer) {
    if (! sbv_can_proxy_peer_is_device_valid(peer)) {
        return SBV_FALSE;
    }

    return (sbv_can_proxy_peer_status[peer].heartbeat_timer
            && sbv_rtos_timer_is_active(sbv_can_proxy_peer_status[peer].heartbeat_timer));
}

int
sbv_can_proxy_peer_get_heartbeat_timer(sbv_device_model_t peer, sbv_rtos_timer_handle_t *heartbeat_timer) {
    if (! sbv_can_proxy_peer_is_device_valid(peer) || ! heartbeat_timer) {
        return SBV_ERROR;
    }

    *heartbeat_timer = sbv_can_proxy_peer_status[peer].heartbeat_timer;

    return SBV_OK;
}

char*
sbv_can_proxy_peer_get_heartbeat_timer_name(sbv_device_model_t peer) {
    if (! sbv_can_proxy_peer_is_device_valid(peer)) {
        return "";
    }

    snprintf(sbv_can_proxy_peer_heartbeat_timer_names[peer],
             sizeof(sbv_can_proxy_peer_heartbeat_timer_names[peer]),
             "%s HeartBeat", sbv_device_model_names[peer]);
    return sbv_can_proxy_peer_heartbeat_timer_names[peer];
}

int
sbv_can_proxy_peer_create_heartbeat_timer(sbv_device_model_t peer) {
    sbv_rtos_timer_handle_t heartbeat_timer;

    if (! sbv_can_proxy_peer_is_device_valid(peer)) {
        return SBV_ERROR;
    }

    if (sbv_can_proxy_peer_status[peer].heartbeat_timer) {
        return SBV_ERROR;
    }

    heartbeat_timer = sbv_rtos_timer_create(sbv_can_proxy_peer_get_heartbeat_timer_name(peer),
                                            sbv_rtos_ms_to_tick(SBV_CAN_PROXY_PEER_HEARTBEAT_RCV_TIMEOUT_MS),
                                            SBV_FALSE, (void *)(uintptr_t)peer,
                                            sbv_can_proxy_peer_heartbeat_monitor_callback);
    if (! heartbeat_timer) {
        return SBV_ERROR;
    }

    if (sbv_rtos_timer_start(heartbeat_timer,
            sbv_rtos_ms_to_tick(SBV_CAN_PROXY_TIMER_START_TIMEOUT_MS)) != SBV_RTOS_PASS) {
        sbv_rtos_timer_delete(heartbeat_timer,
                              sbv_rtos_ms_to_tick(SBV_CAN_PROXY_TIMER_DELETE_TIMEOUT_MS));
        return SBV_ERROR;
    }

    sbv_can_proxy_peer_status[peer].heartbeat_timer = heartbeat_timer;

    LOG_INFO("Create and start heartbeat monitor timer of peer=%d", peer);

    return SBV_OK;
}

void
sbv_can_proxy_peer_delete_heartbeat_timer(sbv_device_model_t peer) {
    if (! sbv_can_proxy_peer_is_device_valid(peer)) {
        return;
    }

    if (! sbv_can_proxy_peer_status[peer].heartbeat_timer) {
        return;
    }

    if (sbv_rtos_timer_delete(sbv_can_proxy_peer_status[peer].heartbeat_timer,
                              sbv_rtos_ms_to_tick(SBV_CAN_PROXY_TIMER_DELETE_TIMEOUT_MS)) != SBV_RTOS_PASS) {
        LOG_ERROR("Failed delete heartbeat timer of peer=%d", peer);
        return;
    }

    sbv_can_proxy_peer_status[peer].heartbeat_timer = NULL;

    LOG_INFO("Delete heartbeat monitor timer of peer=%d", peer);
}

int
sbv_can_proxy_peer_reset_heartbeat_timer(sbv_device_model_t peer) {
    if (! sbv_can_proxy_peer_is_device_valid(peer)) {
        return SBV_ERROR;
    }

    if (! sbv_can_proxy_peer_status[peer].heartbeat_timer) {
        return SBV_ERROR;
    }

    if (sbv_rtos_timer_reset(sbv_can_proxy_peer_status[peer].heartbeat_timer,
                sbv_rtos_ms_to_tick(SBV_CAN_PROXY_TIMER_RESET_TIMEOUT_MS)) != SBV_RTOS_PASS) {
        return SBV_ERROR;
    }

    LOG_INFO("Reset heartbeat monitor timer of peer=%d", peer);

    return SBV_OK;
}

void
sbv_can_proxy_peer_reset(void) {
    sbv_device_model_t peer;
    sbv_can_proxy_peer_status_t reset_peer_status = {
        .is_active          = SBV_FALSE,
        .last_active_tick   = 0,
        .heartbeat_timer    = NULL
    };

    for (peer = SBV_DEVICE_UNKNOWN + 1; peer < SBV_DEVICE_MAX && peer != self_device_id; peer++) {
        sbv_can_proxy_peer_delete_heartbeat_timer(peer);
        sbv_can_proxy_peer_status[peer] = reset_peer_status;
    }

    LOG_INFO("Reset CAN proxy peer table");
}

void
sbv_can_proxy_peer_broadcast_heartbeat(sbv_rtos_timer_handle_t timer) {
    uint16_t sent_bytes, data_length;
    uint32_t msg_id;
    sbv_can_proxy_peer_heartbeat_msg_t heartbeat_msg;

    data_length = sizeof(sbv_can_proxy_peer_heartbeat_msg_t);
    memset(&heartbeat_msg, 0, data_length);

    heartbeat_msg.device = self_device_id;

    // Send to all other peers in the same CAN bus
    msg_id = sbv_can_proxy_get_msg_id(SBV_CAN_MSG_DEVICE_HEARTBEAT, SBV_DEVICE_MAX);

    sent_bytes = sbv_can_send_data(sbv_can_proxy_server.can, msg_id,
                                   (uint8_t *)&heartbeat_msg, data_length);
    if (sent_bytes != data_length) {
        LOG_ERROR("Failed broadcast device hearbeat msg[sent=%d][length=%d]", sent_bytes, data_length);
        return;
    }

    LOG_INFO("Broadcast heartbeat msg to CAN bus");
}

int
sbv_can_proxy_peer_create_broadcast_heartbeat_timer(void) {
    sbv_rtos_timer_handle_t heartbeat_broadcast_timer;

    if (sbv_can_proxy_server.heartbeat_broadcast_timer) {
        return SBV_ERROR;
    }

    heartbeat_broadcast_timer = sbv_rtos_timer_create("HeartBeat Broadcast",
                                                      sbv_rtos_ms_to_tick(SBV_CAN_PROXY_DEVICE_HEARTBEAT_SEND_PERIOD_MS),
                                                      SBV_TRUE, 0, sbv_can_proxy_peer_broadcast_heartbeat);
    if (! heartbeat_broadcast_timer) {
        return SBV_ERROR;
    }

    if (sbv_rtos_timer_start(heartbeat_broadcast_timer,
            sbv_rtos_ms_to_tick(SBV_CAN_PROXY_TIMER_START_TIMEOUT_MS)) != SBV_RTOS_PASS) {
        sbv_rtos_timer_delete(heartbeat_broadcast_timer,
                              sbv_rtos_ms_to_tick(SBV_CAN_PROXY_TIMER_DELETE_TIMEOUT_MS));
        return SBV_ERROR;
    }
    LOG_INFO("Create and start heartbeat broadcast timer");

    sbv_can_proxy_server.heartbeat_broadcast_timer = heartbeat_broadcast_timer;
    return SBV_OK;
}