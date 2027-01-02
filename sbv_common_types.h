#ifndef SBV_COMMON_TYPES_H
#define SBV_COMMON_TYPES_H

#include "sbv.h"
#include "sbv_rtos.h"
#include "sbv_task.h"
#include "sbv_log.h"

typedef struct {
    char*                   name;
    sbv_task_id_t           id;
    uint32_t                stack_depth;
    uint32_t                priority;
    sbv_rtos_task_handle_t  handle;

    sbv_log_level_t         log_level;

    sbv_rtos_queue_handle_t rx_queue;

} sbv_task_t;

typedef struct sbv_ota_fw_version_t {
  uint8_t  major;   // A
  uint8_t  minor;   // B
  uint16_t build;   // CDEF
} sbv_ota_fw_version_t;

typedef struct {
    uint8_t hours;
    uint8_t minutes;
    uint8_t seconds;
} sbv_rtc_time_t;

typedef struct {
    uint8_t week_day;
    uint8_t month;
    uint8_t date;
    uint8_t year;
} sbv_rtc_date_t;

#endif /* SBV_COMMON_TYPES_H */