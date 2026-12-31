#include "sbv.h"
#include "sbv_device_model.h"
#include "sbv_can_proxy_peer.h"

static sbv_can_proxy_peer_status_t sbv_can_proxy_peer_status[SBV_DEVICE_MAX] = {
    {SBV_FALSE, 0},             // SBV_DEVICE_UNKNOWN
    {SBV_FALSE, 0},             // SBV_DEVICE_MASTER_ESP32
    {SBV_FALSE, 0},             // SBV_DEVICE_SLAVE_STM32
};

int
sbv_can_proxy_peer_is_device_valid(sbv_device_model_t peer) {
    return (peer > SBV_DEVICE_UNKNOWN && peer < SBV_DEVICE_MAX);
}

uint8_t
sbv_can_proxy_peer_is_active(sbv_device_model_t peer) {
    if (! sbv_can_proxy_peer_is_device_valid(peer)) {
        return SBV_FALSE;
    }

    return sbv_can_proxy_peer_status[peer].is_active;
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
sbv_can_proxy_peer_set_active(sbv_device_model_t peer, uint8_t is_active,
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
    return SBV_OK;
}

void
sbv_can_proxy_peer_reset(void) {
    sbv_device_model_t peer;
    sbv_can_proxy_peer_status_t reset_peer_status = {
        .is_active          = SBV_FALSE,
        .last_active_tick   = 0
    };

    for (peer = SBV_DEVICE_MASTER_ESP32; peer < SBV_DEVICE_MAX; peer++) {
        sbv_can_proxy_peer_status[peer] = reset_peer_status;
    }
}
