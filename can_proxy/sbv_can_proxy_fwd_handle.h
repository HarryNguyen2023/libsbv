#ifndef SBV_CAN_PROXY_FWD_HANDLE_H
#define SBV_CAN_PROXY_FWD_HANDLE_H

#include "sbv.h"
#include "sbv_task.h"
#include "sbv_device_model.h"
#include "sbv_queue.h"
#include "sbv_can_msg.h"

int
sbv_can_proxy_fwd_handle_to_internal_task(sbv_task_id_t task,
                                          sbv_can_msg_type_t msg_type,
                                          const uint8_t *data,
                                          uint16_t data_length);
int
sbv_can_proxy_fwd_handle_internal_msg(sbv_can_msg_t *can_msg);

#endif /* SBV_CAN_PROXY_FWD_HANDLE_H */
