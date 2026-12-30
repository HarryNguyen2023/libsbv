#ifndef SBV_QUEUE_H
#define SBV_QUEUE_H

#include "sbv_rtos.h"
#include "sbv_task.h"

typedef enum {
    SBV_MSG_UNKNOWN,
    SBV_MSG_LOG,
    SBV_MSG_CAN_PROXY,
    SBV_MSG_OTA_SLAVE,
    SBV_MSG_OTA_UPDATE,
    SBV_MSG_MAX
} sbv_queue_msg_type_t;

typedef struct __attribute__ ((packed)) {
    sbv_task_id_t           client;
    sbv_queue_msg_type_t    type;
    uint16_t                length;
} sbv_queue_msg_header_t;

sbv_rtos_queue_handle_t
sbv_queue_create(int length, int size);
sbv_rtos_queue_handle_t
sbv_get_task_queue(sbv_task_id_t task);
int
sbv_queue_task_queue_create(sbv_task_id_t task, int length, int size);
int
sbv_queue_task_queue_delete(sbv_task_id_t task);
int
sbv_queue_send_msg_to_task(sbv_task_id_t task, const void *msg, uint16_t timeout_ms);
int
sbv_queue_rcv_msg(sbv_rtos_queue_handle_t queue, void * const buffer, uint16_t timeout_ms);

#endif /* SBV_QUEUE_H */