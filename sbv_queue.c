#include <stdio.h>
#include <string.h>

#include "sbv.h"
#include "sbv_rtos.h"
#include "sbv_task.h"
#include "sbv_queue.h"
#include "sbv_log.h"

sbv_rtos_queue_handle_t sbv_task_queues[SBV_TASK_MAX] = {0};

sbv_rtos_queue_handle_t
sbv_queue_create(int length, int size) {
    if (length <= 0 || size <= 0) {
        return NULL;
    }

    return sbv_rtos_create_queue(length, size);
}

sbv_rtos_queue_handle_t
sbv_get_task_queue(sbv_task_id_t task_id) {
    if (! sbv_task_is_valid_task_id(task_id)) {
        return NULL;
    }

    return sbv_task_queues[task_id];
}

int
sbv_queue_task_queue_create(sbv_task_id_t task, int length, int size) {
    sbv_rtos_queue_handle_t queue;

    if (! sbv_task_is_valid_task_id(task)) {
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
    return SBV_OK;
}

int
sbv_queue_task_queue_delete(sbv_task_id_t task) {
    sbv_rtos_queue_handle_t queue;

    if (! sbv_task_is_valid_task_id(task)) {
        return SBV_ERROR;
    }

    queue = sbv_get_task_queue (task);
    if (queue == NULL) {
        if (task != SBV_TASK_LOGGER && sbv_task_queues[SBV_TASK_LOGGER] != NULL) {
            LOG_ERROR("Task %s queue not found, skip delete", sbv_task_get_name_from_id(task));
        }
        return SBV_ERROR;
    }

    sbv_rtos_queue_delete(queue);
    sbv_task_queues[task] = NULL;

    return SBV_OK;
}

int
sbv_queue_send_msg_to_task (sbv_task_id_t task, const void *msg, uint16_t timeout_ms) {
    sbv_rtos_tick_type_t timeout_tick;
    sbv_rtos_queue_handle_t queue;

    if (msg == NULL) {
        return SBV_ERROR;
    }

    if (! sbv_task_is_valid_task_id(task)) {
        return SBV_ERROR;
    }

    timeout_tick = sbv_rtos_ms_to_tick (timeout_ms);
    queue = sbv_get_task_queue(task);
    if (queue == NULL) {
        if (task != SBV_TASK_LOGGER && sbv_task_queues[SBV_TASK_LOGGER] != NULL) {
            LOG_ERROR("Task %s queue not found, skip msg send", sbv_task_get_name_from_id(task));
        }
        return SBV_ERROR;
    }

    if (sbv_rtos_queue_send (queue, msg, timeout_tick) != SBV_RTOS_PASS) {
        return SBV_ERROR;
    }

    return SBV_OK;
}

int
sbv_queue_rcv_msg (sbv_rtos_queue_handle_t queue, void * const buffer, uint16_t timeout_ms) {
    sbv_rtos_tick_type_t timeout_tick;

    if (queue == NULL || buffer == NULL) {
        return SBV_ERROR;
    }

    timeout_tick = sbv_rtos_ms_to_tick(timeout_ms);
    if (sbv_rtos_queue_rcv(queue, buffer, timeout_tick) != SBV_RTOS_PASS) {
        return SBV_ERROR;
    }

    return SBV_OK;
}