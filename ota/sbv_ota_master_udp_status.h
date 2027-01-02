#ifndef SBV_OTA_MASTER_UDP_STATUS_H
#define SBV_OTA_MASTER_UDP_STATUS_H

#include "sbv.h"
#include "sbv_device_model.h"
#include "sbv_ota_common.h"
#include "sbv_rtos.h"

#define SBV_OTA_MASTER_TIMER_TIMEOUT_TIME_MAX   (3)

typedef struct {
  uint8_t                 is_updating;
  uint16_t                peer_seq_num;
  uint8_t                 timeout_time;
  sbv_ota_state_t         state;
  sbv_rtos_tick_type_t    last_resp_tick;
  sbv_rtos_timer_handle_t ota_timeout_timer;
} sbv_ota_master_device_updating_status_t;

int
sbv_ota_master_is_device_updating(sbv_device_model_t device, uint8_t *is_updating);
int
sbv_ota_master_set_device_updating(sbv_device_model_t device, uint8_t is_updating);
int
sbv_ota_master_get_device_state(sbv_device_model_t device,
                                sbv_ota_state_t *state);
int
sbv_ota_master_set_device_state(sbv_device_model_t device,
                                sbv_ota_state_t state);
int
sbv_ota_master_get_device_in_state(sbv_ota_state_t state);
int
sbv_ota_master_get_device_timeout_time(sbv_device_model_t device,
                                       uint8_t *timeout_time);
int
sbv_ota_master_set_device_timeout_time(sbv_device_model_t device,
                                       uint8_t timeout_time);
int
sbv_ota_master_get_device_peer_seq_num(sbv_device_model_t device,
                                       uint16_t *peer_seq_num);
int
sbv_ota_master_set_device_peer_seq_num(sbv_device_model_t device,
                                       uint16_t seq_num);
int
sbv_ota_master_add_device_peer_seq_num(sbv_device_model_t device,
                                       uint16_t seq_num_offset);
int
sbv_ota_master_get_device_last_resp_tick(sbv_device_model_t device,
                                         sbv_rtos_tick_type_t *last_resp_tick);
int
sbv_ota_master_set_device_last_resp_tick(sbv_device_model_t device,
                                         sbv_rtos_tick_type_t last_resp_tick);
void
sbv_ota_master_device_ota_resp_timeout_callback(sbv_rtos_timer_handle_t timer);
int
sbv_ota_master_is_ota_timeout_timer_active(sbv_device_model_t device);
int
sbv_ota_master_get_ota_timeout_timer(sbv_device_model_t device,
                                     sbv_rtos_timer_handle_t *ota_timeout_timer);
char*
sbv_ota_master_get_ota_timeout_timer_name(sbv_device_model_t device);
int
sbv_ota_master_create_ota_timeout_timer(sbv_device_model_t device);
void
sbv_ota_master_delete_ota_timeout_timer(sbv_device_model_t device);
int
sbv_ota_master_stop_ota_timeout_timer(sbv_device_model_t device);
int
sbv_ota_master_reset_ota_timeout_timer(sbv_device_model_t device);
void
sbv_ota_master_udp_status_reset(void);
void
sbv_ota_master_device_udp_status_reset(sbv_device_model_t device);

#endif /* SBV_OTA_MASTER_UDP_STATUS_H */