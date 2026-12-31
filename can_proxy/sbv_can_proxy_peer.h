#ifndef SBV_CAN_PROXY_PEER_H
#define SBV_CAN_PROXY_PEER_H

#include "sbv.h"
#include "sbv_rtos.h"
#include "sbv_system.h"
#include "sbv_device_model.h"

typedef struct {
    uint8_t                 is_active;
    sbv_rtos_tick_type_t    last_active_tick;
} sbv_can_proxy_peer_status_t;

int
sbv_can_proxy_peer_is_device_valid(sbv_device_model_t peer);
uint8_t
sbv_can_proxy_peer_is_active(sbv_device_model_t peer);
int
sbv_can_proxy_peer_set_active(sbv_device_model_t peer, uint8_t is_active,
                              sbv_rtos_tick_type_t last_active_tick);
void
sbv_can_proxy_peer_reset(void);

#endif /* SBV_CAN_PROXY_PEER_H */
