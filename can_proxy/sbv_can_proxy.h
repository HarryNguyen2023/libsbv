#ifndef SBV_CAN_PROXY_H
#define SBV_CAN_PROXY_H

typedef struct {
    sbv_task_t              task;
    sbv_can_instance_t*     can;
} sbv_can_proxy_server_t;

#endif /* SBV_CAN_PROXY_H */

