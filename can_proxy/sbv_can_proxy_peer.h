#ifndef SBV_CAN_PROXY_PEER_H
#define SBV_CAN_PROXY_PEER_H

#include "sbv.h"
#include "sbv_rtos.h"
#include "sbv_system.h"
#include "sbv_device_model.h"

typedef struct {
    uint8_t                 is_active;
    sbv_rtos_tick_type_t    last_active_tick;
    sbv_rtos_timer_handle_t heartbeat_timer;
} sbv_can_proxy_peer_status_t;

typedef struct __attribute__ ((packed)) {
    sbv_device_model_t      device;
} sbv_can_proxy_peer_heartbeat_msg_t;

int
sbv_can_proxy_peer_is_device_valid(sbv_device_model_t peer);
uint8_t
sbv_can_proxy_peer_is_active(sbv_device_model_t peer);
int
sbv_can_proxy_peer_set_last_active(sbv_device_model_t peer, uint8_t is_active,
                                   sbv_rtos_tick_type_t last_active_tick);
char*
sbv_can_proxy_peer_get_heartbeat_timer_name(sbv_device_model_t peer);
void
sbv_can_proxy_peer_reset(void);

int
sbv_can_proxy_peer_get_heartbeat_timer(sbv_device_model_t peer, sbv_rtos_timer_handle_t *heartbeat_timer);
int
sbv_can_proxy_peer_create_heartbeat_timer(sbv_device_model_t peer);
void
sbv_can_proxy_peer_delete_heartbeat_timer(sbv_device_model_t peer);
int
sbv_can_proxy_peer_reset_heartbeat_timer(sbv_device_model_t peer);
int
sbv_can_proxy_peer_create_broadcast_heartbeat_timer(void);

#endif /* SBV_CAN_PROXY_PEER_H */
