#ifndef SBV_TASK_H
#define SBV_TASK_H

#define SBV_MAX_TASK_NAME_LEN   (15)

typedef enum {
    SBV_TASK_UNKNOWN,
    SBV_TASK_INIT,
    SBV_TASK_LOGGER,
    SBV_TASK_TELEMETRY,
    SBV_TASK_SYSMON,
    SBV_TASK_CONTROL,
    SBV_TASK_OTA_MASTER,
    SBV_TASK_OTA_SLAVE,
    SBV_TASK_OTA_FW_DOWNLOAD,
    SBV_TASK_WIFI,
    SBV_TASK_DEBUGGER,
    SBV_TASK_CAN_PROXY,
    SBV_TASK_TIMER,
    SBV_TASK_MAX
} sbv_task_id_t;

int
sbv_task_is_valid_task_id (sbv_task_id_t task_id);
char*
sbv_task_get_name_from_id(sbv_task_id_t task_id);
sbv_task_id_t
sbv_task_get_id_from_name(const char* task_name);
int
sbv_task_init(void);
void
sbv_init(void);

#endif  /*SBV_TASK_H*/