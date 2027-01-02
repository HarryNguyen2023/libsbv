#ifndef SBV_OTA_MASTER_H
#define SBV_OTA_MASTER_H

typedef struct __attribute__ ((packed)) {
  int                     is_updating;
} sbv_ota_master_get_udp_status_msg_t;

typedef struct __attribute__ ((packed)) {
  uint16_t                fw_file_path_length;
  char                    fw_file_path[];
} sbv_ota_master_new_fw_img_req_msg_t;

typedef struct __attribute__ ((packed)) {
  enum {
    SBV_OTA_MASTER_NEW_FW_IMG_RESP_OK = 0,
    SBV_OTA_MASTER_NEW_FW_IMG_RESP_ERROR_UPDATING,
    SBV_OTA_MASTER_NEW_FW_IMG_RESP_ERROR_FILE_NOT_EXIST,
    SBV_OTA_MASTER_NEW_FW_IMG_RESP_ERROR_FILE_IO_ISSUE,
  } response;
} sbv_ota_master_new_fw_img_resp_msg_t;

typedef struct __attribute__ ((packed)) {
  sbv_device_model_t    device;
} sbv_ota_master_ota_resp_timeout_msg_t;

typedef struct sbv_ota_master_t {
  sbv_task_t              task;

  sbv_ota_state_t         state;
  sbv_ota_state_t         next_state;

  uint8_t                 is_updating;
  uint8_t                 send_all_data;

  uint16_t                seq_num;

  uint8_t                 updating_slave_number;

  int                     (*ota_master_fsm_cb_func) (uint8_t *, uint16_t);
} sbv_ota_master_t;

void
sbv_ota_master_fsm_reset(void);
void
sbv_ota_master_init(uint32_t stack_depth, uint32_t* stack_buffer, uint32_t priority);

#endif /* SBV_OTA_MASTER_H */