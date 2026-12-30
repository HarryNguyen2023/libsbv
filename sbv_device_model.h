#ifndef SBV_PEER_H
#define SBV_PEER_H

typedef enum {
    SBV_DEVICE_UNKNOWN,
    SBV_DEVICE_MASTER_ESP32,
    SBV_DEVICE_SLAVE_STM32,
    SBV_DEVICE_MAX
} sbv_device_model_t;

static sbv_device_model_t self_device_id;

#endif /* SBV_PEER_H */