#include <stdio.h>
#include <string.h>

#include "sbv.h"
#include "sbv_rtos.h"
#include "sbv_task.h"
#include "sbv_queue.h"
#include "sbv_log.h"

sbv_rtos_queue_handle_t sbv_task_queues[SBV_TASK_MAX] = {0};
static sbv_queue_item_type_t sbv_task_queue_item_types[SBV_TASK_MAX] = {0};

sbv_rtos_queue_handle_t
sbv_queue_create(int length, int size) {
    if (length <= 0 || size <= 0) {
        return NULL;
    }

    return sbv_rtos_create_queue(length, size);
}

sbv_queue_gen_msg_t*
sbv_queue_gen_msg_alloc(sbv_task_id_t sender, sbv_queue_msg_type_t type,
                        uint16_t payload_length) {
    sbv_queue_gen_msg_t *msg;
    size_t msg_size;

    if (! sbv_task_is_valid_task_id(sender)
        || type <= SBV_MSG_UNKNOWN || type >= SBV_MSG_MAX) {
        return NULL;
    }

    msg_size = sizeof(*msg) + payload_length;
    msg = sbv_rtos_malloc(msg_size);
    if (! msg) {
        return NULL;
    }

    memset(msg, 0, msg_size);
    msg->h.client   = sender;
    msg->h.type     = type;
    msg->h.length   = payload_length;
    return msg;
}

void
sbv_queue_gen_msg_free(sbv_queue_gen_msg_t* msg) {
    if (msg) {
        sbv_rtos_free(msg);
    }
}

sbv_rtos_queue_handle_t
sbv_get_task_queue(sbv_task_id_t task_id) {
    if (! sbv_task_is_valid_task_id(task_id)) {
        return NULL;
    }

    return sbv_task_queues[task_id];
}

int
sbv_queue_task_queue_create(sbv_task_id_t task, int length, int size,
                            sbv_queue_item_type_t item_type) {
    sbv_rtos_queue_handle_t queue;

    if (! sbv_task_is_valid_task_id(task)
        || length <= 0
        || size <= 0
        || (item_type != SBV_QUEUE_ITEM_TYPED
            && item_type != SBV_QUEUE_ITEM_GEN_MSG)
        || (item_type == SBV_QUEUE_ITEM_GEN_MSG
            && size != sizeof(sbv_queue_gen_msg_t *))
        || sbv_task_queues[task] != NULL) {
        return SBV_ERROR;
    }

    queue = sbv_queue_create(length, size);
    if (queue == NULL) {
        if (task != SBV_TASK_LOGGER && sbv_task_queues[SBV_TASK_LOGGER] != NULL) {
            LOG_ERROR("Failed to create task %s queue", sbv_task_get_name_from_id(task));
        }
        return SBV_ERROR;
    }

    sbv_task_queues[task] = queue;
    sbv_task_queue_item_types[task] = item_type;
    return SBV_OK;
}

int
sbv_queue_task_queue_delete(sbv_task_id_t task) {
    sbv_rtos_queue_handle_t queue;

    if (! sbv_task_is_valid_task_id(task)) {
        return SBV_ERROR;
    }

    queue = sbv_get_task_queue(task);
    if (queue == NULL) {
        if (task != SBV_TASK_LOGGER && sbv_task_queues[SBV_TASK_LOGGER] != NULL) {
            LOG_ERROR("Task %s queue not found, skip delete", sbv_task_get_name_from_id(task));
        }
        return SBV_ERROR;
    }

    if (sbv_task_queue_item_types[task] == SBV_QUEUE_ITEM_GEN_MSG) {
        sbv_queue_gen_msg_t *msg;

        while (sbv_rtos_queue_rcv(queue, &msg, 0) == SBV_RTOS_PASS) {
            sbv_queue_gen_msg_free(msg);
        }
    }

    sbv_rtos_queue_delete(queue);
    sbv_task_queues[task] = NULL;
    sbv_task_queue_item_types[task] = SBV_QUEUE_ITEM_TYPED;

    return SBV_OK;
}

int
sbv_queue_send_msg_to_task(sbv_task_id_t task, void *msg, uint16_t timeout_ms) {
    sbv_rtos_tick_type_t timeout_tick;
    sbv_rtos_queue_handle_t queue;

    if (! msg || ! sbv_task_is_valid_task_id(task)) {
        return SBV_ERROR;
    }

    queue = sbv_get_task_queue(task);
    if (queue == NULL) {
        if (task != SBV_TASK_LOGGER && sbv_task_queues[SBV_TASK_LOGGER] != NULL) {
            LOG_ERROR("Task %s queue not found, skip msg send", sbv_task_get_name_from_id(task));
        }
        return SBV_ERROR;
    }

    timeout_tick = sbv_rtos_ms_to_tick(timeout_ms);
    if (sbv_task_queue_item_types[task] == SBV_QUEUE_ITEM_GEN_MSG) {
        sbv_queue_gen_msg_t *queued_msg = msg;

        if (sbv_rtos_queue_send(queue, &queued_msg, timeout_tick) != SBV_RTOS_PASS) {
            return SBV_ERROR;
        }
    } else if (sbv_rtos_queue_send(queue, msg, timeout_tick) != SBV_RTOS_PASS) {
        return SBV_ERROR;
    }

    return SBV_OK;
}

int
sbv_queue_rcv_msg(sbv_task_id_t task, void *buffer, uint16_t timeout_ms) {
    sbv_rtos_tick_type_t timeout_tick;
    sbv_rtos_queue_handle_t queue;

    if (! buffer || ! sbv_task_is_valid_task_id(task)) {
        return SBV_ERROR;
    }

    queue = sbv_get_task_queue(task);
    if (! queue) {
        return SBV_ERROR;
    }

    if (sbv_task_queue_item_types[task] == SBV_QUEUE_ITEM_GEN_MSG) {
        *(sbv_queue_gen_msg_t **)buffer = NULL;
    }

    timeout_tick = sbv_rtos_ms_to_tick(timeout_ms);
    if (sbv_rtos_queue_rcv(queue, buffer, timeout_tick) != SBV_RTOS_PASS) {
        return SBV_ERROR;
    }

    if (sbv_task_queue_item_types[task] == SBV_QUEUE_ITEM_GEN_MSG
        && ! *(sbv_queue_gen_msg_t **)buffer) {
        return SBV_ERROR;
    }

    return SBV_OK;
}