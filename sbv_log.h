#ifndef SBV_LOG_H
#define SBV_LOG_H

#include "sbv_queue.h"

#define SBV_LOG_MAX_LEN  (40)

typedef enum {
    LOG_LEVEL_UNKNOWN,
    LOG_LEVEL_DEBUG,
    LOG_LEVEL_INFO,
    LOG_LEVEL_WARN,
    LOG_LEVEL_ERROR,
    LOG_LEVEL_MAX
} sbv_log_level_t;

#define SBV_LOG_LEVEL_DEFAULT (LOG_LEVEL_WARN)

typedef struct {
    sbv_queue_msg_header_t  h;
    sbv_log_level_t         level;
    char                    msg[SBV_LOG_MAX_LEN];
} sbv_log_msg_t __attribute__ ((packed));


void sbv_log_printf(sbv_log_level_t level, const char *format, ...);

#define LOG_DEBUG(fmt, ...) sbv_log_printf(LOG_LEVEL_DEBUG, fmt "\n", ##__VA_ARGS__)
#define LOG_INFO(fmt, ...)  sbv_log_printf(LOG_LEVEL_INFO, fmt "\n", ##__VA_ARGS__)
#define LOG_WARN(fmt, ...)  sbv_log_printf(LOG_LEVEL_WARN, fmt "\n", ##__VA_ARGS__)
#define LOG_ERROR(fmt, ...) sbv_log_printf(LOG_LEVEL_ERROR, fmt "\n", ##__VA_ARGS__)

int
sbv_log_set_task_log_level (sbv_task_id_t task_id, sbv_log_level_t level);
sbv_log_level_t
sbv_log_get_task_log_level (sbv_task_id_t task_id);
char*
sbv_log_get_log_level_str(sbv_log_level_t level);

#endif /* SBV_LOG_H */