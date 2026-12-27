#ifndef SBV_COMMON_TYPES_H
#define SBV_COMMON_TYPES_H

typedef struct {
    char*                   name;
    sbv_task_id_t           id;
    uint32_t                stack_depth;
    uint32_t                priority;
    sbv_rtos_task_handle_t  handle;

    sbv_log_level_t         log_level;

    sbv_rtos_queue_handle_t rx_queue;

} sbv_task_t;

#endif /* SBV_COMMON_TYPES_H */