#include <stdio.h>
#include <stdlib.h>
#include <stdarg.h>
#include <string.h>

#include "sbv.h"
#include "sbv_rtos.h"
#include "sbv_task.h"
#include "sbv_queue.h"
#include "sbv_log.h"

sbv_log_level_t sbv_log_task_levels[SBV_TASK_MAX] = {
    SBV_LOG_LEVEL_DEFAULT,              // Unknown
    SBV_LOG_LEVEL_DEFAULT,              // Init
    SBV_LOG_LEVEL_DEFAULT,              // Logger
    SBV_LOG_LEVEL_DEFAULT,              // Tel
    SBV_LOG_LEVEL_DEFAULT,              // Sysmon
    SBV_LOG_LEVEL_DEFAULT,              // Control
    SBV_LOG_LEVEL_DEFAULT,              // OTA master
    SBV_LOG_LEVEL_DEFAULT,              // OTA slave
    SBV_LOG_LEVEL_DEFAULT,              // OTA update
    SBV_LOG_LEVEL_DEFAULT               // WIFI
};

int
sbv_log_is_valid_log_level (const sbv_log_level_t level) {
    return (level > LOG_LEVEL_UNKNOWN && level < LOG_LEVEL_MAX);
}

int
sbv_log_set_task_log_level (sbv_task_id_t task_id, sbv_log_level_t level) {
    if (! sbv_log_is_valid_log_level (level)
        || ! sbv_task_is_valid_task_id (task_id)) {
        return SBV_ERROR;
    }

    sbv_log_task_levels[task_id] = level;
    return SBV_OK;
}

sbv_log_level_t
sbv_log_get_task_log_level (sbv_task_id_t task_id) {
    if (! sbv_task_is_valid_task_id (task_id)) {
        return LOG_LEVEL_UNKNOWN;
    }

    return sbv_log_task_levels[task_id];
}

char*
sbv_log_get_log_level_str(sbv_log_level_t level) {
    switch (level)
    {
    case LOG_LEVEL_DEBUG:
        return "DEBUG";
    case LOG_LEVEL_INFO:
        return "INFO";
    case LOG_LEVEL_WARN:
        return "WARN";
    case LOG_LEVEL_ERROR:
        return "ERROR";
    default:
        return "UNK";
    }
}

void
sbv_log_printf(sbv_log_level_t level, const char *format, ...) {
    sbv_log_msg_t log_msg;
    va_list args;
    int length, ret;
    sbv_task_id_t task_id;
    const char* task_name;

    memset(&log_msg, 0, sizeof(sbv_log_msg_t));

    if (! sbv_log_is_valid_log_level(level)) {
        LOG_ERROR("Invalid log level=%d", level);
        return;
    }

    if (format == NULL) {
        return;
    }

    // Get the current task name and mapping the task ID
    task_name = sbv_rtos_get_task_name(NULL);
    if (! task_name) {
        LOG_ERROR("Not found task, skip logging");
        return;
    }

    task_id = sbv_task_get_id_from_name(task_name);
    if (task_id == SBV_TASK_UNKONWN) {
        LOG_ERROR("Not found task name=%s", task_name);
        return;
    }

    // Filter the log level allowed by the client
    if (level < sbv_log_get_task_log_level(task_id)) {
        LOG_DEBUG("Log level=%d skipped in task=%s", level, task_name);
        return;
    }

    // Formatting the log msg to the msg buffer
    va_start(args, format);
    length = vsnprintf(log_msg.msg, SBV_LOG_MAX_LEN, format, args);
    va_end(args);

    if (length <= 0) {
        LOG_DEBUG("Empty log msg from task=%s", task_name);
        return;
    }

    log_msg.h.client = task_id;
    log_msg.h.type   = SBV_MSG_LOG;
    log_msg.h.length = length;
    log_msg.level    = level;

    if (length >= SBV_LOG_MAX_LEN - 1) {
        length = SBV_LOG_MAX_LEN - 1;
        // Format the string msg if it is shortened
        log_msg.msg[length - 2] = '\n';
        log_msg.msg[length - 1] = '\0';
    }

    // Send a non-blocking queue msg to logger task
    ret = sbv_queue_send_msg_to_task (SBV_TASK_LOGGER, &log_msg, 0);
    if (ret != SBV_OK) {
        LOG_ERROR("Failed to send log msg from task=%s", task_name);
    }
}