#include <stdio.h>
#include <string.h>

#include "sbv.h"
#include "sbv_rtos.h"
#include "sbv_log.h"
#include "sbv_queue.h"
#include "sbv_can_msg.h"

/*
 * The STD ID of CAN frame on SBV is comprised of the following components
 * Thus, each node must filter the first 6-bit of the message STD ID to ensure
 * receive the desired message of the system, as well as avoid loopback messages
 *  _____________________________
 * |         |        |         |
 * | Base ID | MSG ID | Node ID |
 * |_________|________|_________|
 *    3-bit    3-bit     5-bit   
 */
uint32_t
sbv_can_stm32f1xx_std_id_get (uint32_t msg_id) {
    return ((SBV_CAN_STD_ID_BASE << SBV_CAN_STD_ID_BASE_OFFSET)
            | (msg_id << SBV_CAN_STD_ID_OFFSET)
            | (SBV_CAN_STD_ID_NODE_ID << SBV_CAN_STD_ID_NODE_ID_OFFSET));
}

static int
sbv_can_stm32f1xx_header_format (sbv_can_tx_pkt_t *can_pkt,
                                sbv_can_msg_type_t msg_type,
                                uint8_t *data, uint16_t length) {
    uint32_t std_id;
    int sent_bytes;

    if(! can_pkt || ! data || length == 0)
        return 0;

    memset(can_pkt, 0, sizeof(sbv_can_tx_pkt_t));

    /* Fill the CAN header */
    switch (msg_type) {
    case SBV_CAN_MSG_TUNNING:
        std_id = SBV_CAN_STD_ID_TUNNING;
        break;
    case SBV_CAN_MSG_COMMAND:
        std_id = SBV_CAN_STD_ID_COMMAND;
        break;
    case SBV_CAN_MSG_LOGGING:
        std_id = SBV_CAN_STD_ID_LOGGING;
        break;
    case SBV_CAN_MSG_OTA:
        std_id = SBV_CAN_STD_ID_OTA;
        break;

    default:
        return 0;
    }

    can_pkt->sbv_can_header.StdId   = sbv_can_stm32f1xx_std_id_get (std_id);
    can_pkt->sbv_can_header.IDE     = CAN_ID_STD;
    can_pkt->sbv_can_header.RTR     = CAN_RTR_DATA;

    if(length <= SBV_CAN_DATA_MAX_SIZE) {
        can_pkt->sbv_can_header.DLC = (length & 0xF);
        memcpy(can_pkt->sbv_can_data, data, length);
        sent_bytes                  = length;
    }
    else {
        can_pkt->sbv_can_header.DLC = SBV_CAN_DATA_MAX_SIZE;
        memcpy(can_pkt->sbv_can_data, data, SBV_CAN_DATA_MAX_SIZE);
        sent_bytes                  = SBV_CAN_DATA_MAX_SIZE;
    }

    return sent_bytes;
}