#include <string.h>

#include "sbv.h"
#include "sbv_rtos.h"
#include "sbv_log.h"
#include "sbv_device_model.h"
#include "sbv_common_types.h"
#include "sbv_ota_common.h"
#include "sbv_ota_fsm_common.h"
#include "sbv_ota_msg.h"
#include "sbv_ota_master.h"
#include "sbv_ota_master_udp_status.h"

#define SBV_OTA_MASTER_TIMER_DELETE_TIMEOUT_MS  (10)
#define SBV_OTA_MASTER_TIMER_START_TIMEOUT_MS   (5)
#define SBV_OTA_MASTER_TIMER_STOP_TIMEOUT_MS    (5)
#define SBV_OTA_MASTER_TIMER_RESET_TIMEOUT_MS   (5)

#define SBV_OTA_MASTER_OTA_RESP_TIMEOUT_MS      (2000)

#define SBV_OTA_MASTER_OTA_RESP_TIMER_NAME_LEN  (32)

sbv_ota_master_device_updating_status_t sbv_device_updating_tbl[SBV_DEVICE_MAX] = {0};

static char sbv_ota_master_ota_timeout_timer_names[SBV_DEVICE_MAX][SBV_OTA_MASTER_OTA_RESP_TIMER_NAME_LEN];

int
sbv_ota_master_is_device_updating(sbv_device_model_t device, uint8_t *is_updating) {
    if (! sbv_device_model_is_device_valid(device) || ! is_updating) {
        return SBV_ERROR;
    }

    *is_updating = sbv_device_updating_tbl[device].is_updating;
    return SBV_OK;
}

int
sbv_ota_master_set_device_updating(sbv_device_model_t device, uint8_t is_updating) {
    if (! sbv_device_model_is_device_valid(device)) {
        return SBV_ERROR;
    }

    sbv_device_updating_tbl[device].is_updating = is_updating;
    return SBV_OK;
}

int
sbv_ota_master_get_device_state(sbv_device_model_t device,
                                sbv_ota_state_t *state) {
    if (! sbv_device_model_is_device_valid(device) || ! state) {
        return SBV_ERROR;
    }

    *state = sbv_device_updating_tbl[device].state;
    return SBV_OK;
}

int
sbv_ota_master_set_device_state(sbv_device_model_t device,
                                sbv_ota_state_t state) {
    if (! sbv_device_model_is_device_valid(device)
            || ! sbv_ota_fsm_is_valid_state(state)) {
        return SBV_ERROR;
    }

    sbv_device_updating_tbl[device].state = state;
    return SBV_OK;
}

int
sbv_ota_master_get_device_in_state(sbv_ota_state_t state) {
    int i, num;

    num = 0;
    for (i = SBV_DEVICE_UNKNOWN + 1; i < SBV_DEVICE_MAX; ++i) {
        if (sbv_device_updating_tbl[i].state == state) {
            num++;
        }
    }

    return num;
}

int
sbv_ota_master_get_device_timeout_time(sbv_device_model_t device,
                                       uint8_t *timeout_time) {
    if (! sbv_device_model_is_device_valid(device) || ! timeout_time) {
        return SBV_ERROR;
    }

    *timeout_time = sbv_device_updating_tbl[device].timeout_time;
    return SBV_OK;
}

int
sbv_ota_master_set_device_timeout_time(sbv_device_model_t device,
                                       uint8_t timeout_time) {
    if (! sbv_device_model_is_device_valid(device)) {
        return SBV_ERROR;
    }

    sbv_device_updating_tbl[device].timeout_time = timeout_time;
    return SBV_OK;
}

int
sbv_ota_master_get_device_peer_seq_num(sbv_device_model_t device,
                                       uint16_t *peer_seq_num) {
    if (! sbv_device_model_is_device_valid(device) || ! peer_seq_num) {
        return SBV_ERROR;
    }

    *peer_seq_num = sbv_device_updating_tbl[device].peer_seq_num;
    return SBV_OK;
}

int
sbv_ota_master_set_device_peer_seq_num(sbv_device_model_t device,
                                       uint16_t seq_num) {
    if (! sbv_device_model_is_device_valid(device)) {
        return SBV_ERROR;
    }

    sbv_device_updating_tbl[device].peer_seq_num = seq_num;
    return SBV_OK;
}

int
sbv_ota_master_add_device_peer_seq_num(sbv_device_model_t device,
                                       uint16_t seq_num_offset) {
    if (! sbv_device_model_is_device_valid(device)) {
        return SBV_ERROR;
    }

    sbv_device_updating_tbl[device].peer_seq_num += seq_num_offset;
    return SBV_OK;
}

int
sbv_ota_master_get_device_last_resp_tick(sbv_device_model_t device, sbv_rtos_tick_type_t *last_resp_tick) {
    if (! sbv_device_model_is_device_valid(device) || *last_resp_tick) {
        return SBV_ERROR;
    }

    *last_resp_tick = sbv_device_updating_tbl[device].last_resp_tick;
    return SBV_OK;
}

int
sbv_ota_master_set_device_last_resp_tick(sbv_device_model_t device, sbv_rtos_tick_type_t last_resp_tick) {
    if (! sbv_device_model_is_device_valid(device)) {
        return SBV_ERROR;
    }

    sbv_device_updating_tbl[device].last_resp_tick = last_resp_tick;
    return SBV_OK;
}

void
sbv_ota_master_device_ota_resp_timeout_callback(sbv_rtos_timer_handle_t timer) {
    int ret;
    sbv_device_model_t device;
    sbv_queue_gen_msg_t *msg;
    sbv_ota_master_ota_resp_timeout_msg_t timeout_msg;

    device = (sbv_device_model_t)(uintptr_t)sbv_rtos_timer_get_id(timer);
    if (! sbv_device_model_is_device_valid(device)) {
        return;
    }

    memset(&timeout_msg, 0, sizeof(sbv_ota_master_ota_resp_timeout_msg_t));
    timeout_msg.device = device;

    msg = sbv_queue_gen_msg_alloc(SBV_TASK_OTA_MASTER,
                                  SBV_NSG_OTA_MASTER_RESP_TIMEOUT,
                                  (uint16_t)sizeof(timeout_msg));
    if (! msg) {
        LOG_ERROR("Failed allocate OTA master new fw img response");
        return;
    }

    memcpy(msg->payload, &timeout_msg, sizeof(timeout_msg));

    ret = sbv_queue_send_msg_to_task(SBV_TASK_OTA_MASTER, msg, 0);
    if (ret != SBV_OK) {
        sbv_queue_gen_msg_free(msg);
        LOG_ERROR("Failed send OTA master device+%d timeout msg", device);
        return;
    }
}

int
sbv_ota_master_is_ota_timeout_timer_active(sbv_device_model_t device) {
    if (! sbv_device_model_is_device_valid(device)) {
        return SBV_FALSE;
    }

    return (sbv_device_updating_tbl[device].ota_timeout_timer
            && sbv_rtos_timer_is_active(sbv_device_updating_tbl[device].ota_timeout_timer));
}

int
sbv_ota_master_get_ota_timeout_timer(sbv_device_model_t device, sbv_rtos_timer_handle_t *ota_timeout_timer) {
    if (! sbv_device_model_is_device_valid(device) || ! ota_timeout_timer) {
        return SBV_ERROR;
    }

    *ota_timeout_timer = sbv_device_updating_tbl[device].ota_timeout_timer;

    return SBV_OK;
}

char*
sbv_ota_master_get_ota_timeout_timer_name(sbv_device_model_t device) {
    if (! sbv_device_model_is_device_valid(device)) {
        return "";
    }

    snprintf(sbv_ota_master_ota_timeout_timer_names[device],
             sizeof(sbv_ota_master_ota_timeout_timer_names[device]),
             "%s HeartBeat", sbv_device_model_names[device]);
    return sbv_ota_master_ota_timeout_timer_names[device];
}

int
sbv_ota_master_create_ota_timeout_timer(sbv_device_model_t device) {
    sbv_rtos_timer_handle_t ota_timeout_timer;

    if (! sbv_device_model_is_device_valid(device)) {
        return SBV_ERROR;
    }

    if (sbv_device_updating_tbl[device].ota_timeout_timer) {
        return SBV_ERROR;
    }

    ota_timeout_timer = sbv_rtos_timer_create(sbv_ota_master_get_ota_timeout_timer_name(device),
                                              sbv_rtos_ms_to_tick(SBV_OTA_MASTER_OTA_RESP_TIMEOUT_MS),
                                              SBV_FALSE, (void *)(uintptr_t)device,
                                              sbv_ota_master_device_ota_resp_timeout_callback);
    if (! ota_timeout_timer) {
        return SBV_ERROR;
    }

    if (sbv_rtos_timer_start(ota_timeout_timer,
            sbv_rtos_ms_to_tick(SBV_OTA_MASTER_TIMER_START_TIMEOUT_MS)) != SBV_RTOS_PASS) {
        sbv_rtos_timer_delete(ota_timeout_timer,
                              sbv_rtos_ms_to_tick(SBV_OTA_MASTER_TIMER_DELETE_TIMEOUT_MS));
        return SBV_ERROR;
    }

    sbv_device_updating_tbl[device].ota_timeout_timer = ota_timeout_timer;

    LOG_INFO("Create and start OTA resp timer of device=%d", device);

    return SBV_OK;
}

void
sbv_ota_master_delete_ota_timeout_timer(sbv_device_model_t device) {
    if (! sbv_device_model_is_device_valid(device)) {
        return;
    }

    if (! sbv_device_updating_tbl[device].ota_timeout_timer) {
        return;
    }

    if (sbv_rtos_timer_delete(sbv_device_updating_tbl[device].ota_timeout_timer,
                              sbv_rtos_ms_to_tick(SBV_OTA_MASTER_TIMER_DELETE_TIMEOUT_MS)) != SBV_RTOS_PASS) {
        LOG_ERROR("Failed delete OTA resp timer of device=%d", device);
        return;
    }

    sbv_device_updating_tbl[device].ota_timeout_timer = NULL;

    LOG_INFO("Delete OTA resp timer of device=%d", device);
}

int
sbv_ota_master_stop_ota_timeout_timer(sbv_device_model_t device) {
    if (! sbv_device_model_is_device_valid(device)) {
        return SBV_ERROR;
    }

    if (! sbv_device_updating_tbl[device].ota_timeout_timer) {
        return SBV_ERROR;
    }

    if (sbv_rtos_timer_stop(sbv_device_updating_tbl[device].ota_timeout_timer,
                sbv_rtos_ms_to_tick(SBV_OTA_MASTER_TIMER_STOP_TIMEOUT_MS)) != SBV_RTOS_PASS) {
        LOG_ERROR("Failed stop OTA resp timer of device=%d", device);
        return SBV_ERROR;
    }

    LOG_INFO("Stop OTA resp timer of device=%d", device);

    return SBV_OK;
}

int
sbv_ota_master_reset_ota_timeout_timer(sbv_device_model_t device) {
    if (! sbv_device_model_is_device_valid(device)) {
        return SBV_ERROR;
    }

    if (! sbv_device_updating_tbl[device].ota_timeout_timer) {
        return SBV_ERROR;
    }

    if (sbv_rtos_timer_reset(sbv_device_updating_tbl[device].ota_timeout_timer,
                sbv_rtos_ms_to_tick(SBV_OTA_MASTER_TIMER_RESET_TIMEOUT_MS)) != SBV_RTOS_PASS) {
        return SBV_ERROR;
    }

    LOG_INFO("Reset OTA resp timer of device=%d", device);

    return SBV_OK;
}

void
sbv_ota_master_udp_status_reset(void) {
    sbv_device_model_t device;
    sbv_ota_master_device_updating_status_t reset_device_status = {
        .is_updating        = SBV_FALSE,
        .peer_seq_num       = 0,
        .timeout_time       = 0,
        .last_resp_tick     = 0,
        .ota_timeout_timer  = NULL
    };

    for (device = SBV_DEVICE_UNKNOWN + 1; device < SBV_DEVICE_MAX; device++) {
        sbv_ota_master_delete_ota_timeout_timer(device);
        sbv_device_updating_tbl[device] = reset_device_status;
    }

    LOG_INFO("Reset OTA master updating status table");
}

void
sbv_ota_master_device_udp_status_reset(sbv_device_model_t device) {
    if (! sbv_device_model_is_device_valid(device)) {
        return ;
    }

    // Remove the heartbeat timer from the status table
    sbv_ota_master_delete_ota_timeout_timer(device);

    // Set device status to inactive
    sbv_ota_master_set_device_updating(device, SBV_FALSE);

    // Reset device timeout time
    sbv_ota_master_set_device_timeout_time(device, 0);

    // Reset device peer seq num
    sbv_ota_master_set_device_peer_seq_num(device, 0);

    // Reset the current state
    sbv_ota_master_set_device_state(device, SBV_OTA_STATE_IDLE);
}