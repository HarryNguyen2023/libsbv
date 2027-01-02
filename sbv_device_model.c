#include "sbv_device_model.h"

int
sbv_device_model_is_device_valid(sbv_device_model_t device) {
    return (device > SBV_DEVICE_UNKNOWN) && (device < SBV_DEVICE_MAX);
}
