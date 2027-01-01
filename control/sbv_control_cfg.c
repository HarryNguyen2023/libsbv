#include "sbv.h"
#include "sbv_gpio.h"
#include "sbv_motor.h"
#include "sbv_pid.h"
#include "sbv_i2c.h"
#include "sbv_imu.h"
#include "sbv_control_cfg.h"

#if defined(STM32F1xx) || defined(STM32F4xx)
extern sbv_time_handle_type_def htim2;
extern sbv_time_handle_type_def htim3;
extern sbv_time_handle_type_def htim4;

#ifdef SBV_MPU9250
sbv_i2c_instance_t sbv_i2c_1;
extern sbv_i2c_handle_t hi2c1;
#endif /* SBV_MPU9250 */
#endif /* STM32F1xx || STM32F4xx */

#if defined(STM32F1xx) || defined(STM32F4xx)
sbv_motor_t motor_left = {
    .motor_ports        = {SBV_GPIO_B, SBV_GPIO_B},
    .motor_pin          = {SBV_GPIO_NUM_4, SBV_GPIO_NUM_5},
    .pwm_channel        = SBV_PWM_CHANNEL_1,
    .encoder_tim        = SBV_TIM_2,
    .pwm_tim            = SBV_TIM_4,
    .encoder_tim_def    = &htim2,
    .pwm_tim_def        = &htim4,
    .encoder_rev        = 374,
    .max_pwm            = 500,
    .max_speed_rpm      = 250,
    .dead_band_dc       = 20,
};

sbv_motor_t motor_right = {
    .motor_ports        = {SBV_GPIO_B, SBV_GPIO_A},
    .motor_pin          = {SBV_GPIO_NUM_3, SBV_GPIO_NUM_15},
    .pwm_channel        = SBV_PWM_CHANNEL_2,
    .encoder_tim        = SBV_TIM_3,
    .pwm_tim            = SBV_TIM_4,
    .encoder_tim_def    = &htim3,
    .pwm_tim_def        = &htim4,
    .encoder_rev        = 374,
    .max_pwm            = 500,
    .max_speed_rpm      = 250,
    .dead_band_dc       = 20,
};
#endif /* STM32F1xx || STM32F4xx */

sbv_imu_hw_data_t imu_hw_data = {
#if defined(STM32F1xx) || defined(STM32F4xx)
#ifdef SBV_MPU9250
    .i2c_instance   = &sbv_i2c_1,
    .i2c_handle     = &hi2c1,
#endif /* SBV_MPU9250 */
#endif /* STM32F1xx || STM32F4xx */
};