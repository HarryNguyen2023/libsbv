#ifndef SBV_SYSTEM_H
#define SBV_SYSTEM_H

typedef struct {
    uint8_t hours;
    uint8_t minutes;
    uint8_t seconds;
} sbv_rtc_time_t;

typedef struct {
    uint8_t weekDay;
    uint8_t month;
    uint8_t date;
    uint8_t year;
} sbv_rtc_date_t;

typedef struct sbv_system_hw_cb_t {
    int (*sbv_system_get_uid) (uint32_t[]);
    void (*sbv_system_reset) (void);
    void (*sbv_system_application_shift_to_addr) (uint32_t new_app_addr);
    void (*sbv_system_delay) (uint32_t delay_ms);
    int (*sbv_system_set_time) (sbv_rtc_date_t *, sbv_rtc_time_t *);
    int (*sbv_system_get_time) (sbv_rtc_date_t *, sbv_rtc_time_t *);
} sbv_system_hw_cb_t;

int
sbv_system_get_uid (uint32_t uid[]);
void
sbv_system_reset (void);
void
sbv_system_application_shift_to_addr (uint32_t new_app_addr);
void
sbv_system_delay (uint32_t delay_ms);
int
sbv_system_set_time(sbv_rtc_date_t *date, sbv_rtc_time_t *time);
int
sbv_system_get_time(sbv_rtc_date_t *date, sbv_rtc_time_t *time);

#endif /* SBV_SYSTEM_H */