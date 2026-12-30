#include <stdio.h>
#include <string.h>

#include "sbv.h"
#include "sbv_rtos.h"
#include "sbv_task.h"
#include "sbv_log.h"
#include "sbv_common_types.h"
#include "sbv_cqbuff.h"
#include "sbv_can.h"
#include "sbv_can_msg.h"
#include "sbv_can_proxy.h"

#define SBV_CAN_PROXY_QUEUE_DEPTH  (10)
#define SBV_CAN_PROXY_QUEUE_SIZE   (sizeof(sbv_can_msg_t))

sbv_can_proxy_server_t sbv_can_proxy_server = {0};
sbv_rtos_static_task_t sbv_can_proxy_task_handle_buff;

sbv_can_instance_t can_proxy_instance = {0};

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

void
sbv_can_proxy_main_loop(void *param) {
    (void)param;

    for (;;) {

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