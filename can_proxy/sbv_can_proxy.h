#ifndef SBV_CAN_PROXY_H
#define SBV_CAN_PROXY_H

#define SBV_CAN_PROXY_BASE_ID           (0x03)

#define SBV_CAN_PROXY_BASE_ID_OFFSET    (0x09)
#define SBV_CAN_PROXY_MSG_ID_OFFSET     (0x03)

typedef struct {
    sbv_task_t              task;
    sbv_can_instance_t*     can;
    sbv_rtos_mutex_t        peer_status_mu;
    sbv_rtos_timer_handle_t heartbeat_broadcast_timer;
} sbv_can_proxy_server_t;

int
sbv_can_proxy_server_init(uint32_t stack_depth, uint32_t* stack_buffer,
                          uint32_t priority, void* can_handle);

#endif /* SBV_CAN_PROXY_H */

