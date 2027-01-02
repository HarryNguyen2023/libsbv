#ifndef SBV_PEER_H
#define SBV_PEER_H

// Slave device should have smaller ID than master
// so that they are served first during firmware update
typedef enum {
    SBV_DEVICE_UNKNOWN,
    SBV_DEVICE_SLAVE_STM32,
    SBV_DEVICE_MASTER_ESP32,
    SBV_DEVICE_MAX
} sbv_device_model_t;

static const char* sbv_device_model_names[SBV_DEVICE_MAX] = {
    "Unknown",
    "ESP32 Master",
    "STM32 Slave"
};

extern sbv_device_model_t self_device_id;

int
sbv_device_model_is_device_valid(sbv_device_model_t device);

#endif /* SBV_PEER_H */