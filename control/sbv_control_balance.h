#ifndef SBV_CONTROL_BALANCE_H
#define SBV_CONTROL_BALANCE_H

#include "sbv.h"
#include "sbv_control_speed.h"
#include "sbv_common_types.h"
#include "sbv_imu.h"
#include "sbv_pid.h"
#include "sbv_rtos.h"
#include "sbv_task.h"

typedef struct __attribute__ ((packed)) {
    float   speed_target;
    float   twist_target;
} sbv_control_balance_speed_twist_target_msg_t;

typedef struct __attribute__ ((packed)) {
    float   balance_target;
} sbv_control_balance_target_msg_t;

typedef struct sbv_control_balance_t {
    sbv_imu_instance_t          *imu;
    sbv_pid_t                   balance_pid;
    sbv_control_robot_speed_t   sbv_control_speed;
    sbv_rtos_mutex_t            mu;
} sbv_control_balance_t;

typedef struct {
    sbv_task_t              task;
    sbv_control_balance_t   *balance_control;
} sbv_control_balance_controller_t;

int
sbv_control_balance_controller_init(uint32_t stack_depth, uint32_t* stack_buffer, uint32_t priority);
void
sbv_control_balance_set_balance_control_target(sbv_control_balance_t *sbv_ctrl_balance, float target);
void
sbv_control_balance_set_robot_speed_twist_target(sbv_control_balance_t *sbv_ctrl_balance,
                                                 float speed, float twist);
/********************* Helper functions for developer mode only *******************/
#ifdef SBV_DEVELOPER_MODE
void
sbv_control_balance_set_robot_twist_target(sbv_control_balance_t *sbv_ctrl_balance,
                                           float twist);
uint16_t
sbv_control_balance_get_balance_sampling_time_ms(sbv_control_balance_t *sbv_ctrl_balance);
uint16_t
sbv_control_balance_get_speed_sampling_time_ms(sbv_control_balance_t *sbv_ctrl_balance);
uint16_t
sbv_control_balance_get_steering_sampling_time_ms(sbv_control_balance_t *sbv_ctrl_balance);

void
sbv_control_balance_set_balance_pid_gain(sbv_control_balance_t *sbv_ctrl_balance,
                                         float Kp, float Ki, float Kd);
void
sbv_control_balance_set_steering_pid_gain(sbv_control_balance_t *sbv_ctrl_balance,
                                          float Kp, float Ki, float Kd);
void
sbv_control_balance_set_speed_pid_gain(sbv_control_balance_t *sbv_ctrl_balance,
                                       sbv_motor_type_t motor, float Kp, float Ki, float Kd);

void
sbv_control_balance_set_motor_speed_target(sbv_control_balance_t *sbv_ctrl_balance,
                                           sbv_motor_type_t motor, float target);

void
sbv_control_balance_reset_balance_pid(sbv_control_balance_t *sbv_ctrl_balance);
void
sbv_control_balance_reset_steering_pid(sbv_control_balance_t *sbv_ctrl_balance);
void
sbv_control_balance_reset_speed_pid(sbv_control_balance_t *sbv_ctrl_balance,
                                    sbv_motor_type_t motor);

void
sbv_control_balance_reset_encoder(sbv_control_balance_t *sbv_ctrl_balance);
void
sbv_control_balance_get_encoder(sbv_control_balance_t *sbv_ctrl_balance,
                                char *data_buffer, const uint16_t len);
void
sbv_control_balance_get_imu(sbv_control_balance_t *sbv_ctrl_balance,
                            char *data_buffer, const uint16_t len);
void
sbv_control_balance_get_pid(sbv_control_balance_t *sbv_ctrl_balance, sbv_pid_t *pid,
                            char *data_buffer, const uint16_t len);
#endif /* SBV_DEVELOPER_MODE */
#endif /*SBV_CONTROL_BALANCE_H*/