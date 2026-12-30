#include <stdio.h>
#include <string.h>

#include "sbv.h"
#include "sbv_rtos.h"
#include "sbv_task.h"
#include "sbv_device_model.h"
#include "sbv_log.h"
#include "sbv_common_types.h"
#include "sbv_cqbuff.h"
#include "sbv_can.h"
#include "sbv_can_msg.h"
#include "sbv_can_proxy.h"

#define SBV_CAN_PROXY_CAN_RCV_TIMEOUT_MS    (0)

#define SBV_CAN_PROXY_QUEUE_RCV_TIMEOUT_MS  (0)
#define SBV_CAN_PROXY_QUEUE_SEND_TIMEOUT_MS (0)

#define SBV_CAN_PROXY_DELAY_MS              (5)

#define SBV_CAN_PROXY_CAN_TX_RETRY_MAX      (5)

#define SBV_CAN_PROXY_QUEUE_DEPTH  (10)
#define SBV_CAN_PROXY_QUEUE_SIZE   (sizeof(sbv_can_msg_t))

static uint8_t sbv_can_proxy_data_buffer[sizeof(sbv_can_rx_pkt_t)];

sbv_can_proxy_server_t sbv_can_proxy_server = {0};
sbv_rtos_static_task_t sbv_can_proxy_task_handle_buff;

sbv_can_instance_t can_proxy_instance = {0};

uint8_t sbv_can_proxy_peer_status[SBV_DEVICE_MAX] = {
    SBV_FALSE,  // SBV_PEER_UNKNOWN
    SBV_FALSE,  // SBV_PEER_MASTER_ESP32
    SBV_FALSE,  // SBV_PEER_SLAVE_STM32
};

int
sbv_can_proxy_is_peer_valid(sbv_device_model_t peer) {
    return (peer > SBV_DEVICE_UNKNOWN && peer < SBV_DEVICE_MAX);
}

uint8_t
sbv_can_proxy_is_peer_active(sbv_device_model_t peer) {
    if (! sbv_can_proxy_is_peer_valid) {
        return SBV_FALSE;
    }

    return sbv_can_proxy_peer_status[peer];
}

/*
 * The STD ID of CAN frame on SBV is comprised of the following components
 * Thus, each node can filter the first 2-bit and the last 3-bit of the message
 * STD ID to ensure receive the desired message to itself only
 *  _____________________________
 * |         |        |         |
 * | Base ID | MSG ID | Node ID |
 * |_________|________|_________|
 *    2-bit    6-bit     3-bit   
 */
uint32_t
sbv_can_proxy_get_msg_id(sbv_can_msg_type_t msg_type, sbv_device_model_t peer) {
    if (peer == SBV_DEVICE_MAX) peer = 0;  // Send to all nodes in the message bus
    return (SBV_CAN_PROXY_BASE_ID << SBV_CAN_PROXY_BASE_ID_OFFSET
            | (msg_type << SBV_CAN_PROXY_MSG_ID_OFFSET)
            | (peer & 0x3)) & (0x000007FFu);
}

int
sbv_can_proxy_is_valid_base_id(uint32_t msg_id) {
    uint32_t msg_base_id;

    msg_base_id = (msg_id) & (0x00000600u);
    msg_base_id = ((msg_base_id) >> SBV_CAN_PROXY_BASE_ID_OFFSET) & (0x03);

    return msg_base_id == SBV_CAN_PROXY_BASE_ID;
}

int
sbv_can_proxy_is_valid_node_id(uint32_t msg_id) {
    uint32_t msg_node_id;

    msg_node_id = (msg_id) & (0x00000007u);

    return (msg_node_id == self_device_id || msg_node_id == 0);
}

int
sbv_can_proxy_get_can_msg_type_from_id(uint32_t msg_id, sbv_can_msg_type_t* msg_type) {
    uint32_t msg_type_id;

    if (! msg_type)
        return SBV_ERROR;

    msg_type_id = (msg_id) & (0x000001F8u);
    msg_type_id = (msg_type_id) >> SBV_CAN_PROXY_MSG_ID_OFFSET;

    if (! sbv_can_msg_is_valid_type((sbv_can_msg_type_t)msg_type_id)) {
        return SBV_ERROR;
    }

    *msg_type   = (sbv_can_msg_type_t)msg_type_id;
    return SBV_OK;
}

int
sbv_can_proxy_validate_can_header(sbv_can_rx_header_t *can_header, sbv_can_msg_type_t* msg_type) {
    int ret;
    uint32_t std_id;

    if (! can_header || ! msg_type)
        return SBV_ERROR;

    ret = sbv_can_get_std_id(can_header, &std_id);
    if (ret != SBV_OK) {
        LOG_ERROR("Failed to get CAN STD ID");
        return ret;
    }

    if (! sbv_can_proxy_is_valid_base_id(std_id)) {
        LOG_ERROR("Invalid CAN msg base ID");
        return SBV_ERROR;
    }

    if (! sbv_can_proxy_is_valid_node_id(std_id)) {
        LOG_ERROR("Invalid CAN msg node ID");
        return SBV_ERROR;
    }

    ret = sbv_can_proxy_get_can_msg_type_from_id(std_id, msg_type);
    if (ret != SBV_OK) {
        LOG_ERROR("Invalid rcv CAN msg type");
        return SBV_ERROR;
    }

    return SBV_OK;
}

int
sbv_can_proxy_forward_msg_to_internal_task(sbv_task_id_t task, sbv_can_msg_type_t msg_type,
                                           const uint8_t *data, uint16_t data_length) {
    int ret;

    if (! data || (data_length == 0)) {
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

int
sbv_can_proxy_handle_self_msg(sbv_can_msg_type_t msg_type, const uint8_t *data, uint16_t data_length) {
    int ret;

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

int
sbv_can_proxy_handle_external_message(uint16_t rcv_length) {
    int ret;
    uint8_t can_data_length;
    sbv_can_msg_type_t msg_type;
    sbv_can_rx_pkt_t *can_msg;
    sbv_task_id_t handle_task_id;

    if (rcv_length == 0)
        return SBV_ERROR;

    can_msg = (sbv_can_rx_pkt_t *)sbv_can_proxy_data_buffer;
    if (! can_msg)
        return SBV_ERROR;

    ret = sbv_can_proxy_validate_can_header(&(can_msg->sbv_can_header), &msg_type);
    if (ret != SBV_OK) {
        return ret;
    }

    ret = sbv_can_get_data_length(&(can_msg->sbv_can_header), &can_data_length);
    if (ret != SBV_OK) {
        LOG_ERROR("Failed get CAN msg len, ret=%d", ret);
        return ret;
    }

    handle_task_id = sbv_can_msg_get_task_handle_by_msg_type(msg_type);
    if (handle_task_id == SBV_TASK_UNKNOWN) {
        LOG_ERROR("Failed get CAN msg handle task, ret=%d", ret);
        return SBV_ERROR;
    }

    if (handle_task_id == SBV_TASK_CAN_PROXY) {
        ret = sbv_can_proxy_handle_self_msg(msg_type, can_msg->sbv_can_data, can_data_length);
        if (ret != SBV_OK) {
            return ret;
        }
    } else {
        ret = sbv_can_proxy_forward_msg_to_internal_task(handle_task_id, msg_type,
                                                         can_msg->sbv_can_data,
                                                         can_data_length);
        if (ret != SBV_OK) {
            return ret;
        }
    }

    return SBV_OK;
}

int
sbv_can_proxy_forward_internal_msg(sbv_can_msg_t* can_msg) {
    uint16_t sent_bytes, total_sent_bytes, data_length;
    uint32_t msg_id;
    uint8_t try_num;

    if (! can_msg)
        return SBV_ERROR;

    if (can_msg->h.type != SBV_MSG_CAN_PROXY) {
        LOG_ERROR("Invalid can proxy msg type=%d", can_msg->h.type);
        return SBV_ERROR;
    }

    if (can_msg->h.length == 0
        || can_msg->h.length >= SBV_CAN_MSG_QUEUE_MAX_LENGTH) {
        LOG_ERROR("Invalid can proxy msg length=%d", can_msg->h.length);
        return SBV_ERROR;
    }

    total_sent_bytes = 0;
    data_length      = can_msg->h.length;

    // In case peer is MAX, we transmit the message to all peer in the CAN bus
    // Otherwise, only transmit message if the desired peer is connecting
    if (can_msg->peer_id != SBV_DEVICE_MAX
        && sbv_can_proxy_is_peer_active(can_msg->peer_id) == SBV_FALSE) {
        LOG_ERROR("Peer=%d is inactive, skip sending CAN msg");
        return SBV_ERROR;
    }

    if (! sbv_can_msg_is_valid_type(can_msg->msg_type)) {
        LOG_ERROR("Invalid CAN msg type=%d", can_msg->msg_type);
        return SBV_ERROR;
    }
    msg_id = sbv_can_proxy_get_msg_id(can_msg->msg_type, can_msg->peer_id);

    try_num = 0;
    do {
        sent_bytes = sbv_can_send_data(sbv_can_proxy_server.can, msg_id,
                                       can_msg->msg + total_sent_bytes,
                                       data_length - total_sent_bytes);
        if (sent_bytes >= data_length) {
            break;
        }

        if (++try_num >=  SBV_CAN_PROXY_CAN_TX_RETRY_MAX) {
            LOG_ERROR("Failed send CAN msg after %d try", try_num);
            return SBV_ERROR;
        }

        total_sent_bytes += sent_bytes;
    } while (total_sent_bytes < data_length);

    return SBV_OK;
}

void
sbv_can_proxy_main_loop(void *param) {
    (void)param;
    int ret;
    uint16_t can_rcv_bytes;
    sbv_rtos_tick_type_t task_delay_tick;
    sbv_can_msg_t can_msg;
    sbv_rtos_queue_handle_t queue;
    
    task_delay_tick = sbv_rtos_ms_to_tick(SBV_CAN_PROXY_DELAY_MS);

    queue = sbv_can_proxy_server.task.rx_queue;

    LOG_INFO("Can Proxy task starting up...");

    for (;;) {
        // Receive CAN messages from external devices
        can_rcv_bytes = sbv_can_rcv_data(sbv_can_proxy_server.can, sbv_can_proxy_data_buffer,
                                         SBV_CAN_DATA_MAX_SIZE, SBV_CAN_PROXY_CAN_RCV_TIMEOUT_MS);
        if (can_rcv_bytes) {
            sbv_can_proxy_handle_external_message(can_rcv_bytes);
        }

        // Receive queue messages from internal tasks
        ret = sbv_queue_rcv_msg(queue, &can_msg, SBV_CAN_PROXY_QUEUE_RCV_TIMEOUT_MS);
        if (ret == SBV_OK) {
            sbv_can_proxy_forward_internal_msg(&can_msg);
        }

        sbv_rtos_task_delay(task_delay_tick);
    }
}

void
sbv_can_proxy_server_deinit(void) {
    if (sbv_can_proxy_server.task.rx_queue) {
        sbv_queue_task_queue_delete(SBV_TASK_CAN_PROXY);
        sbv_can_proxy_server.task.rx_queue = NULL;
    }

    if (sbv_can_proxy_server.can) {
        sbv_can_deinit(sbv_can_proxy_server.can);
        sbv_can_proxy_server.can = NULL;
    }

    sbv_can_proxy_server.task.id = SBV_TASK_UNKNOWN;
}

int
sbv_can_proxy_server_init(uint32_t stack_depth, uint32_t* stack_buffer,
                          uint32_t priority, void* can_handle) {
    int ret;

    // Avoid re-init task that finished initialized
    if (SBV_TASK_CAN_PROXY == sbv_can_proxy_server.task.id)
        return SBV_ERROR;

    sbv_can_proxy_server.task.id     = SBV_TASK_CAN_PROXY;
    sbv_can_proxy_server.task.name   = sbv_task_get_name_from_id(SBV_TASK_CAN_PROXY);

    sbv_can_proxy_server.task.stack_depth = stack_depth;
    sbv_can_proxy_server.task.priority    = priority;

    // Set default log level
    sbv_log_set_task_log_level(SBV_TASK_CAN_PROXY, LOG_LEVEL_INFO);

    // Initiate the rx queue
    ret = sbv_queue_task_queue_create(SBV_TASK_CAN_PROXY, SBV_CAN_PROXY_QUEUE_DEPTH, SBV_CAN_PROXY_QUEUE_SIZE);
    if (ret != SBV_OK) {
        return SBV_ERROR;
    }

    sbv_can_proxy_server.task.rx_queue = sbv_get_task_queue(SBV_TASK_CAN_PROXY);

    ret = sbv_can_init(&can_proxy_instance, can_handle);
    if (ret != SBV_OK) {
        return SBV_ERROR;
    }

    sbv_can_proxy_server.can = &can_proxy_instance;

    sbv_can_proxy_server.task.handle = sbv_rtos_task_create_static(sbv_can_proxy_main_loop, sbv_can_proxy_server.task.name,
                                                                   stack_depth, NULL, priority, stack_buffer,
                                                                   &sbv_can_proxy_task_handle_buff);
    if (sbv_can_proxy_server.task.handle == NULL) {
        LOG_ERROR("Failed to create CAN proxy task");
        goto DE_INIT;
    }

    return SBV_OK;

DE_INIT:
    sbv_can_proxy_server_deinit();
    return SBV_ERROR;
}