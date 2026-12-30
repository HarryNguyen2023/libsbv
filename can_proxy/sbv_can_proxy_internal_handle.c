#include "sbv.h"
#include "sbv_device_model.h"
#include "sbv_queue.h"
#include "sbv_log.h"
#include "sbv_can_msg.h"
#include "sbv_can_proxy_internal_handle.h"

int
sbv_can_proxy_internal_handle(sbv_can_msg_type_t msg_type, const uint8_t *data,
                              uint16_t data_length) {
    (void)data;
    (void)data_length;

    switch (msg_type)
    {
    case SBV_CAN_MSG_PEER_HANDSHAKE:
        /* code */
        break;
    case SBV_CAN_MSG_CONTROL_SPEED_TWIST_TARGET:
        break;
    case SBV_CAN_MSG_CONTROL_BALANCE_TARGET:
        break;

    default:
        LOG_WARN("Unknonw CAN external msg type=%d", msg_type);
        return SBV_ERROR;
    }

    return SBV_OK;
}
