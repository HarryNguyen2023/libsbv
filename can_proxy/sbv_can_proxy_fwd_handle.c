#include "sbv.h"
#include "sbv_rtos.h"
#include "sbv_task.h"
#include "sbv_device_model.h"
#include "sbv_cqbuff.h"
#include "sbv_log.h"
#include "sbv_common_types.h"
#include "sbv_can.h"
#include "sbv_can_msg.h"
#include "sbv_can_proxy.h"
#include "sbv_can_proxy_fwd_handle.h"
#include "sbv_can_proxy_peer.h"



extern sbv_can_proxy_server_t sbv_can_proxy_server;
extern uint32_t sbv_can_proxy_get_msg_id(sbv_can_msg_type_t msg_type,
                                         sbv_device_model_t peer);

int
sbv_can_proxy_fwd_handle_to_internal_task(sbv_task_id_t task,
                                          sbv_can_msg_type_t msg_type,
                                          const uint8_t *data,
                                          uint16_t data_length) {
    (void)task;

    if (!data || (data_length == 0)) {
        return SBV_ERROR;
    }

    switch (msg_type)
    {
    case SBV_CAN_MSG_TELEMETRY_REPORT:
        /* code */
        break;
    case SBV_CAN_MSG_OTA_MASTER_REQUEST:
        break;
    case SBV_CAN_MSG_OTA_SLAVE_RESPONSE:
        break;
    default:
        LOG_WARN("Unknonw CAN external msg type=%d", msg_type);
        return SBV_ERROR;
    }

    return SBV_OK;
}


