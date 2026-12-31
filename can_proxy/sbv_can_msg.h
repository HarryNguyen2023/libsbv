#ifndef SBV_CAN_MSG_H
#define SBV_CAN_MSG_H

#define SBV_CAN_MSG_QUEUE_MAX_LENGTH  (40)

typedef enum sbv_can_msg_type_t {
    SBV_CAN_MSG_UNKNOWN,

    /* CAN Proxy task messages */
    SBV_CAN_MSG_DEVICE_HEARTBEAT,

    /* Control task messages but handle by CAN Proxy task */
    SBV_CAN_MSG_CONTROL_SPEED_TWIST_TARGET,
    SBV_CAN_MSG_CONTROL_BALANCE_TARGET,

    /* Telemetry task messages */
    SBV_CAN_MSG_TELEMETRY_REPORT,

    /* OTA task messages */
    SBV_CAN_MSG_OTA_MASTER_REQUEST,
    SBV_CAN_MSG_OTA_SLAVE_RESPONSE,

    SBV_CAN_MSG_MAX
} sbv_can_msg_type_t;

typedef struct __attribute__ ((packed)) {
    sbv_queue_msg_header_t  h;
    sbv_device_model_t      peer_id;
    sbv_can_msg_type_t      msg_type;
    uint8_t                 msg[SBV_CAN_MSG_QUEUE_MAX_LENGTH];
} sbv_can_msg_t;

int
sbv_can_msg_is_valid_type(sbv_can_msg_type_t msg_type);
sbv_task_id_t
sbv_can_msg_get_task_handle_by_msg_type(sbv_can_msg_type_t msg_type);
int
sbv_can_msg_send_to_peer(sbv_can_msg_type_t msg_type, const uint8_t *data,
                         uint16_t data_length, uint16_t* sent_length,
                         sbv_device_model_t peer_id, uint16_t timeout_ms);

#endif /* SBV_CAN_MSG_H */