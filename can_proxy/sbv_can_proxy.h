#ifndef SBV_CAN_PROXY_H
#define SBV_CAN_PROXY_H

#define SBV_CAN_PROXY_BASE_ID           (0x03)

#define SBV_CAN_PROXY_BASE_ID_OFFSET    (0x09)
#define SBV_CAN_PROXY_MSG_ID_OFFSET     (0x03)

typedef struct {
    sbv_task_t              task;
    sbv_can_instance_t*     can;
} sbv_can_proxy_server_t;

#endif /* SBV_CAN_PROXY_H */

