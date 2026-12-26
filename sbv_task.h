#ifndef SBV_TASK_H
#define SBV_TASK_H

#define SBV_MAX_TASK_NAME_LEN   (15)

typedef enum {
    SBV_TASK_UNKONWN,
    SBV_TASK_INIT,
    SBV_TASK_LOGGER,
    SBV_TASK_TELEMETRY,
    SBV_TASK_SYSMON,
    SBV_TASK_CONTROL,
    SBV_TASK_OTA_MASTER,
    SBV_TASK_OTA_SLAVE,
    SBV_TASK_OTA_UPDATE,
    SBV_TASK_WIFI,
    SBV_TASK_MAX
} sbv_task_id_t;

char sbv_task_names[SBV_TASK_MAX][SBV_MAX_TASK_NAME_LEN] = {
    "Unknown",
    "Init",
    "Logger",
    "Telemetry",
    "Sysmon",
    "Control",
    "OTA master",
    "OTA slave",
    "OTA update",
    "Wifi"
};

uint8_t
sbv_task_is_valid_task_id (sbv_task_id_t task_id);
char*
sbv_task_get_name_from_id(sbv_task_id_t task_id);
sbv_task_id_t
sbv_task_get_id_from_name(const char* task_name);
void
sbv_init(void);

#endif  /*SBV_TASK_H*/