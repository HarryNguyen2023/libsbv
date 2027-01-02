#ifndef SBV_QUEUE_H
#define SBV_QUEUE_H

#include "sbv_rtos.h"
#include "sbv_task.h"

typedef enum {
    SBV_MSG_UNKNOWN,
    SBV_MSG_LOG,
    SBV_MSG_CAN_PROXY,
    SBV_MSG_OTA_MASTER_GET_UPD_STATUS_REQ,
    SBV_MSG_OTA_MASTER_GET_UPD_STATUS_RESP,
    SBV_MSG_OTA_MASTER_NEW_FW_IMG_REQ,
    SBV_MSG_OTA_MASTER_NEW_FW_IMG_RESP,
    SBV_MSG_OTA_MASTER_FSM_RESP,
    SBV_NSG_OTA_MASTER_RESP_TIMEOUT,
    SBV_MSG_MAX
} sbv_queue_msg_type_t;

typedef struct __attribute__ ((packed)) {
    sbv_task_id_t           client;
    sbv_queue_msg_type_t    type;
    uint16_t                length;
} sbv_queue_msg_header_t;

typedef struct {
    sbv_queue_msg_header_t  h;
    uint8_t                 payload[];
} sbv_queue_gen_msg_t;

typedef enum {
    SBV_QUEUE_ITEM_TYPED,
    SBV_QUEUE_ITEM_GEN_MSG
} sbv_queue_item_type_t;

sbv_rtos_queue_handle_t
sbv_queue_create(int length, int size);
sbv_queue_gen_msg_t*
sbv_queue_gen_msg_alloc(sbv_task_id_t sender, sbv_queue_msg_type_t type,
                        uint16_t payload_length);
void
sbv_queue_gen_msg_free(sbv_queue_gen_msg_t* msg);
sbv_rtos_queue_handle_t
sbv_get_task_queue(sbv_task_id_t task);
int
sbv_queue_task_queue_create(sbv_task_id_t task, int length, int size,
                            sbv_queue_item_type_t item_type);
int
sbv_queue_task_queue_delete(sbv_task_id_t task);
int
sbv_queue_send_msg_to_task(sbv_task_id_t task, void *msg, uint16_t timeout_ms);
int
sbv_queue_rcv_msg(sbv_task_id_t task, void *buffer, uint16_t timeout_ms);

#endif /* SBV_QUEUE_H */