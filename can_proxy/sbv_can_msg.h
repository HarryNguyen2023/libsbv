#ifndef SBV_CAN_MSG_H
#define SBV_CAN_MSG_H

typedef enum sbv_can_msg_type_t {
    SBV_CAN_MSG_UNKNOWN,

    /* CAN Proxy task messages */
    SBV_CAN_MSG_PEER_HANDSHAKE,

    /* Control task messages */
    SBV_CAN_MSG_CONTROL_SPEED_TWIST_TARGET,
    SBV_CAN_MSG_CONTROL_BALANCE_TARGET,

    /* Telemetry task messages */
    SBV_CAN_MSG_TELEMETRY_REPORT,

    /* OTA task messages */
    SBV_CAN_MSG_OTA,

    SBV_CAN_MSG_MAX
} sbv_can_msg_type_t;

typedef struct __attribute__ ((packed)) {
    sbv_queue_msg_header_t  h;
    uint8_t                 msg[];
} sbv_can_msg_t;

#endif /* SBV_CAN_MSG_H */