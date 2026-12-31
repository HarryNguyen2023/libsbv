#ifndef SBV_MOTOR_H
#define SBV_MOTOR_H

#include "sbv.h"
#include "sbv_gpio.h"

typedef enum sbv_motor_type_t {
    SBV_MOTOR_LEFT,
    SBV_MOTOR_RIGHT
} sbv_motor_type_t;

typedef enum sbv_motor_dir_t {
    SBV_MOTOR_DIR_CW,
    SBV_MOTOR_DIR_CCW
} sbv_motor_dir_t;

#ifdef STM32F1xx
#include "sbv_motor_stm32f1xx.h"
#elif defined STM32F4xx
#include "sbv_motor_stm32f4xx.h"
#else
typedef struct sbv_motor_t sbv_motor_t;
#endif

struct sbv_motor_hw_cb_t {
    int (*sbv_motor_init)(sbv_motor_t *);
    void (*sbv_motor_cal_speed)(sbv_motor_t *);
    uint16_t (*sbv_motor_read_encoder)(sbv_motor_t *);
    void (*sbv_motor_encoder_reset)(sbv_motor_t *);
    void (*sbv_motor_output_pwm_update)(sbv_motor_t *, int16_t);
    void (*sbv_motor_brake)(sbv_motor_t *);
    void (*sbv_motor_move_cw)(sbv_motor_t *);
    void (*sbv_motor_move_ccw)(sbv_motor_t *);
};

int
sbv_motor_init(sbv_motor_t *motor);
void
sbv_motor_cal_speed(sbv_motor_t *motor);
uint16_t
sbv_motor_read_encoder(sbv_motor_t *motor);
void
sbv_motor_encoder_reset(sbv_motor_t *motor);
void
sbv_motor_output_pwm_update(sbv_motor_t *motor, int16_t duty_cycle);
void
sbv_motor_brake(sbv_motor_t *motor);
void
sbv_motor_move_cw(sbv_motor_t *motor);
void
sbv_motor_move_ccw(sbv_motor_t *motor);
#endif /*SBV_MOTOR_H*/