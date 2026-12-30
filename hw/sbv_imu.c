#include "math.h"
#include "string.h"

#include "sbv.h"
#include "sbv_log.h"
#include "sbv_imu.h"
#include "sbv_i2c.h"
#ifdef SBV_MPU9250
#include "sbv_mpu9250.h"
#endif /*SBV_MPU9050*/

#define SBV_IMU_PI                  (3.141592654f)
#define SBV_IMU_RAD_TO_DEG          (180.0f / SBV_IMU_PI)
#define SBV_IMU_PROCESS_NOISE       (0.01f)
#define SBV_IMU_MEASURE_VARIANCE    (0.05f)

struct sbv_imu_hw_cb_t sbv_imu_hw_cb = {
#ifdef SBV_MPU9250
    .sbv_imu_hw_init    = sbv_mpu9250_init,
    .sbv_imu_hw_deinit  = sbv_mpu9250_deinit,
    .sbv_imu_hw_read    = sbv_mpu9250_read,
#endif /*SBV_MPU9050*/
};

static int
sbv_imu_hw_init(void *data) {
    if (sbv_imu_hw_cb.sbv_imu_hw_init) {
        return (sbv_imu_hw_cb.sbv_imu_hw_init)(data);
    }
    return SBV_ERROR;
}

static int
sbv_imu_hw_deinit(void *data) {
    if (sbv_imu_hw_cb.sbv_imu_hw_deinit) {
        return (sbv_imu_hw_cb.sbv_imu_hw_deinit)(data);
    }
    return SBV_ERROR;
}

static int
sbv_imu_hw_read(void *data, sbv_imu_gyroscope_t *gyro, sbv_imu_accelerometer_t *accel) {
    if (sbv_imu_hw_cb.sbv_imu_hw_read) {
        return (sbv_imu_hw_cb.sbv_imu_hw_read)(data, gyro, accel);
    }
    return SBV_ERROR;
}

int
sbv_imu_init(sbv_imu_instance_t *imu_instance, float sampling_time_ms, void *hw_data) {
    int ret = SBV_OK;

    if(! imu_instance)
        return SBV_ERROR;

    memset(imu_instance, 0, sizeof(sbv_imu_instance_t));

    imu_instance->process_noise      = SBV_IMU_PROCESS_NOISE;
    imu_instance->measure_variance   = SBV_IMU_MEASURE_VARIANCE;
    imu_instance->sampling_time_ms   = sampling_time_ms;
    imu_instance->hw_data            = hw_data;

    imu_instance->theta.name         = SBV_IMU_THETA;
    imu_instance->phi.name           = SBV_IMU_PHI;

    ret = sbv_imu_hw_init(hw_data);
    if (ret != SBV_OK) {
        LOG_ERROR ("Failed to init IMU HW module, ret=%d", ret);
        return ret;
    }

    return ret;
}

int
sbv_imu_deinit(sbv_imu_instance_t *imu_instance) {
    int ret;

    if (!imu_instance || !imu_instance->hw_data)
        return SBV_ERROR;

    ret = sbv_imu_hw_deinit(imu_instance->hw_data);
    if (ret != SBV_OK) {
        LOG_ERROR("Failed to deinit IMU HW module, ret=%d", ret);
        return ret;
    }

    memset(imu_instance, 0, sizeof(sbv_imu_instance_t));
    return SBV_OK;
}

static void
sbv_imu_sensor_est(sbv_imu_gyroscope_t* gyro, sbv_imu_accelerometer_t* acc, sbv_imu_kalman_instance_t* angle) {
    if(!angle || !gyro || !acc)
        return;

    if (angle->name == SBV_IMU_THETA) {
        angle->w = (gyro->y) * (-1.0f);
        angle->est_sensor = atan2f(acc->x, acc->z) * SBV_IMU_RAD_TO_DEG;
    }
    else if(angle->name == SBV_IMU_PHI) {
        angle->w = gyro->x;
        angle->est_sensor = atan2f(acc->y, acc->z) * SBV_IMU_RAD_TO_DEG;
    }
}

static inline float
sbv_imu_sampling_time_to_sec(sbv_imu_instance_t *imu_instance) {
    return imu_instance->sampling_time_ms * 0.001;
}

static void
sbv_imu_kalman_update_angle(sbv_imu_instance_t *imu_instance, sbv_imu_kalman_instance_t* angle) {
    if(! angle || ! imu_instance)
        return;

    /* Update the variables according to Kalman filter equations */
    angle->cov_pri      = angle->cov_post + imu_instance->process_noise;
    angle->kalman_gain  = angle->cov_pri / (angle->cov_pri + imu_instance->measure_variance);
    angle->est_pri      = angle->est_post + sbv_imu_sampling_time_to_sec(imu_instance) * angle->w;
    angle->est_post     = angle->est_pri + angle->kalman_gain * (angle->est_sensor - angle->est_pri);
    angle->cov_post     = (1 - angle->kalman_gain) * angle->cov_pri;
}

int
sbv_imu_kalman_update (sbv_imu_instance_t *imu_instance) {
    int ret = SBV_OK;

    if(! imu_instance)
        return SBV_ERROR;

    /* Read sensor value */
    ret = sbv_imu_hw_read (imu_instance->hw_data, 
                           &(imu_instance->sbv_imu_gyro),
                           &(imu_instance->sbv_imu_acc));
    if (ret != SBV_OK) {
        LOG_ERROR ("Failed to read IMU HW, ret=%d", ret);
        return ret;
    }

    /* Update sensor value */
    sbv_imu_sensor_est(&(imu_instance->sbv_imu_gyro), &(imu_instance->sbv_imu_acc), &imu_instance->theta);
    sbv_imu_sensor_est(&(imu_instance->sbv_imu_gyro), &(imu_instance->sbv_imu_acc), &imu_instance->phi);

    /* Kalman filter update */
    sbv_imu_kalman_update_angle(imu_instance, &imu_instance->theta);
    sbv_imu_kalman_update_angle(imu_instance, &imu_instance->phi);

    return ret;
}