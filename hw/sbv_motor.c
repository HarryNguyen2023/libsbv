#include "sbv.h"
#include "sbv_motor.h"

struct sbv_motor_hw_cb_t sbv_motor_hw_cb = {
#ifdef STM32F1xx
    .sbv_motor_init              = sbv_motor_stm32f1xx_init,
    .sbv_motor_cal_speed         = sbv_motor_stm32f1xx_cal_speed,
    .sbv_motor_read_encoder      = sbv_motor_stm32f1xx_read_encoder,
    .sbv_motor_encoder_reset     = sbv_motor_stm32f1xx_encoder_reset,
    .sbv_motor_output_pwm_update = sbv_motor_stm32f1xx_output_pwm_update,
    .sbv_motor_brake             = sbv_motor_stm32f1xx_brake,
    .sbv_motor_move_cw           = sbv_motor_stm32f1xx_move_cw,
    .sbv_motor_move_ccw          = sbv_motor_stm32f1xx_move_ccw,
#elif defined STM32F4xx
    .sbv_motor_init              = sbv_motor_stm32f4xx_init,
    .sbv_motor_cal_speed         = sbv_motor_stm32f4xx_cal_speed,
    .sbv_motor_read_encoder      = sbv_motor_stm32f4xx_read_encoder,
    .sbv_motor_encoder_reset     = sbv_motor_stm32f4xx_encoder_reset,
    .sbv_motor_output_pwm_update = sbv_motor_stm32f4xx_output_pwm_update,
    .sbv_motor_brake             = sbv_motor_stm32f4xx_brake,
    .sbv_motor_move_cw           = sbv_motor_stm32f4xx_move_cw,
    .sbv_motor_move_ccw          = sbv_motor_stm32f4xx_move_ccw,
#endif /* STM32F1xx */
};

int
sbv_motor_init(sbv_motor_t *motor) {
    if (sbv_motor_hw_cb.sbv_motor_init)
        return sbv_motor_hw_cb.sbv_motor_init(motor);
    return SBV_ERROR;
}

void
sbv_motor_cal_speed(sbv_motor_t *motor) {
    if (sbv_motor_hw_cb.sbv_motor_cal_speed)
        sbv_motor_hw_cb.sbv_motor_cal_speed(motor);
}

uint16_t
sbv_motor_read_encoder(sbv_motor_t *motor) {
    if (sbv_motor_hw_cb.sbv_motor_read_encoder)
        return sbv_motor_hw_cb.sbv_motor_read_encoder(motor);

    return 0;
}

void
sbv_motor_encoder_reset(sbv_motor_t *motor) {
    if (sbv_motor_hw_cb.sbv_motor_encoder_reset)
        sbv_motor_hw_cb.sbv_motor_encoder_reset(motor);
}

void
sbv_motor_output_pwm_update(sbv_motor_t *motor, int16_t duty_cycle) {
    if (sbv_motor_hw_cb.sbv_motor_output_pwm_update)
        sbv_motor_hw_cb.sbv_motor_output_pwm_update(motor, duty_cycle);
}

void
sbv_motor_brake(sbv_motor_t *motor) {
    if (sbv_motor_hw_cb.sbv_motor_brake)
        sbv_motor_hw_cb.sbv_motor_brake(motor);
}

void
sbv_motor_move_cw(sbv_motor_t *motor) {
    if (sbv_motor_hw_cb.sbv_motor_move_cw)
        sbv_motor_hw_cb.sbv_motor_move_cw(motor);
}

void
sbv_motor_move_ccw(sbv_motor_t *motor) {
    if (sbv_motor_hw_cb.sbv_motor_move_ccw)
        sbv_motor_hw_cb.sbv_motor_move_ccw(motor);
}
