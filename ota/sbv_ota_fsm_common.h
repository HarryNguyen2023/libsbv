#ifndef SBV_OTA_FSM_COMMON_H
#define SBV_OTA_FSM_COMMON_H

struct sbv_ota_fsm_cb_t {
    sbv_ota_state_t next_state;
    int            (*state_func) (sbv_ota_state_t, void *);
};

int
sbv_ota_fsm_is_valid_state(sbv_ota_state_t state);
sbv_ota_state_t
sbv_ota_fsm_next_desired_state(sbv_ota_state_t state);
char *
sbv_ota_fsm_state_to_string(sbv_ota_state_t state);
int
sbv_ota_fsm_handle_state(struct sbv_ota_fsm_cb_t state_table[][SBV_OTA_STATE_MAX], 
                         sbv_ota_state_t current_state, sbv_ota_state_t next_state, void *data);

#endif /* SBV_OTA_FSM_COMMON_H */