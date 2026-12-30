#include "sbv.h"
#include "sbv_rtos.h"
#include "sbv_task.h"
#include "sbv_log.h"
#include "sbv_common_types.h"
#include "sbv_i2c.h"
#include "sbv_pid.h"
#include "sbv_imu.h"
#include "sbv_gpio.h"
#include "sbv_motor.h"
#include "sbv_control_cfg.h"
#include "sbv_control_speed.h"
#include "sbv_control_balance.h"

#define SBV_ROBOT_CONTROL_MUTEX_LOCK(S) \
    sbv_rtos_mutex_lock(S->mu)
#define SBV_ROBOT_CONTROL_MUTEX_UNLOCK(S) \
    sbv_rtos_mutex_unlock(S->mu)

extern sbv_imu_hw_data_t    imu_hw_data;
sbv_control_balance_t       sbv_control_balance;
sbv_imu_instance_t          sbv_imu_instance;

sbv_control_balance_controller_t sbv_control_balance_controller = {0};
sbv_rtos_static_task_t sbv_balance_ctrl_handle_buff;

int
sbv_control_balance_init(sbv_control_balance_t *sbv_ctrl_balance, sbv_imu_instance_t *imu_instance, void *hw_data) {
    int ret;

    if(! sbv_ctrl_balance || ! imu_instance)
        return SBV_ERROR;

    ret = sbv_control_robot_speed_init(&(sbv_ctrl_balance->sbv_control_speed),
                                       SBV_ROBOT_WHEEL_DIAMETER, SBV_ROBOT_WHEEL_DISTANCE);
    if (ret != SBV_OK) {
        return ret;
    }

    ret = sbv_imu_init(imu_instance, BALANCE_PID_SAMPLING_TIME, hw_data);
    if (ret != SBV_OK) {
        return ret;
    }
    sbv_ctrl_balance->imu = imu_instance;

    sbv_rtos_mutex_create(sbv_ctrl_balance->mu);
    if (sbv_ctrl_balance->mu == NULL) {
        // Acceptable error since the mutex should only be used with developer debugger
        LOG_WARN("Failed create control system mutex");
    }

    /*
     * Since the balance control require the fast reponse, but not absolutely
     * correct upright angle, we will use the PD controller for balance control
     */
    ret = sbv_pid_init(&(sbv_ctrl_balance->balance_pid),
                       BALANCE_PID_MAX_OUTPUT, BALANCE_PID_MIN_OUTPUT,
                       BALANCE_PID_KP, 0, BALANCE_PID_KD, BALANCE_PID_SAMPLING_TIME);
    if (ret != SBV_OK) {
        LOG_ERROR("Failed init balance PID control");
        goto DE_INIT;
    }

    LOG_INFO("Balance control initialized");
    return SBV_OK;

DE_INIT:
    if (sbv_ctrl_balance->imu) {
        sbv_imu_deinit(sbv_ctrl_balance->imu);
        sbv_ctrl_balance->imu = NULL;
    }

    if (sbv_ctrl_balance->mu) {
        sbv_rtos_mutex_delete(sbv_ctrl_balance->mu);
        sbv_ctrl_balance->mu = NULL;
    }
    return ret;
}

void
sbv_control_balance_update(sbv_control_balance_t *sbv_ctrl_balance) {
    if (! sbv_ctrl_balance || ! (sbv_ctrl_balance->imu))
        return;

    SBV_ROBOT_CONTROL_MUTEX_LOCK(sbv_ctrl_balance);

    /* Read IMU sensor and perform Kalman filter */
    sbv_imu_kalman_update(sbv_ctrl_balance->imu);

    /* Update outer balance PID control loop */
    sbv_pid_update_output(&(sbv_ctrl_balance->balance_pid), sbv_ctrl_balance->imu->theta.est_post);

    /* Feed forward this control value to inner and faster speed & twist control loop */
    sbv_control_robot_set_feed_forward(&(sbv_ctrl_balance->sbv_control_speed),
                                        sbv_ctrl_balance->balance_pid.output);

    SBV_ROBOT_CONTROL_MUTEX_UNLOCK(sbv_ctrl_balance);
}

/*
 * Main loop of the control task of the robot
 */
void
sbv_control_balance_controller_main_loop (void *param) {
    (void) param;

    sbv_control_robot_speed_t *speed_control =
        &sbv_control_balance.sbv_control_speed;
    sbv_rtos_tick_type_t balance_period_ticks, steering_period_ticks, speed_period_ticks;
    sbv_rtos_tick_type_t balance_wake_tick, steering_wake_tick, speed_wake_tick;
    sbv_rtos_tick_type_t now, elapsed, balance_remaining, steering_remaining, speed_remaining;
    sbv_rtos_tick_type_t next_delay_ticks;
    uint16_t balance_period_ms, steering_period_ms, speed_period_ms;

    SBV_ROBOT_CONTROL_MUTEX_LOCK(sbv_control_balance_controller.balance_control);

    balance_period_ms = sbv_pid_get_sampling_time_ms(&sbv_control_balance.balance_pid);
    steering_period_ms = sbv_control_robot_speed_get_steering_sampling_time_ms(speed_control);
    speed_period_ms = sbv_control_robot_speed_get_speed_sampling_time_ms(speed_control);

    SBV_ROBOT_CONTROL_MUTEX_UNLOCK(sbv_control_balance_controller.balance_control);

    if (!balance_period_ms || !steering_period_ms || !speed_period_ms) {
        LOG_ERROR("Control sampling periods must > 0");
        return;
    }

    balance_period_ticks = sbv_rtos_ms_to_tick(balance_period_ms);
    steering_period_ticks = sbv_rtos_ms_to_tick(steering_period_ms);
    speed_period_ticks = sbv_rtos_ms_to_tick(speed_period_ms);

    if (!balance_period_ticks || !steering_period_ticks || !speed_period_ticks) {
        LOG_ERROR("Control sampling periods < tick resolution");
        return;
    }

    LOG_INFO ("Control task is starting...");

    now = sbv_rtos_get_tick();
    balance_wake_tick = now - balance_period_ticks;
    steering_wake_tick = now - steering_period_ticks;
    speed_wake_tick = now - speed_period_ticks;

    for(;;) {
        /* Each controller runs at its own configured sampling period. */
        now = sbv_rtos_get_tick();
        elapsed = now - balance_wake_tick;
        if (elapsed >= balance_period_ticks) {
            sbv_control_balance_update(&sbv_control_balance);
            now = sbv_rtos_get_tick();
            elapsed = now - balance_wake_tick;
            balance_wake_tick += (elapsed / balance_period_ticks) * balance_period_ticks;
        }

        now = sbv_rtos_get_tick();
        elapsed = now - steering_wake_tick;
        if (elapsed >= steering_period_ticks) {
            // Internal function hold no lock yet
            SBV_ROBOT_CONTROL_MUTEX_LOCK(sbv_control_balance_controller.balance_control);
            sbv_control_robot_steering_update(speed_control);
            SBV_ROBOT_CONTROL_MUTEX_UNLOCK(sbv_control_balance_controller.balance_control);

            now = sbv_rtos_get_tick();
            elapsed = now - steering_wake_tick;
            steering_wake_tick += (elapsed / steering_period_ticks) * steering_period_ticks;
        }

        now = sbv_rtos_get_tick();
        elapsed = now - speed_wake_tick;
        if (elapsed >= speed_period_ticks) {
            // Internal function hold no lock yet
            SBV_ROBOT_CONTROL_MUTEX_LOCK(sbv_control_balance_controller.balance_control);
            sbv_control_robot_speed_update(speed_control);
            SBV_ROBOT_CONTROL_MUTEX_UNLOCK(sbv_control_balance_controller.balance_control);

            now = sbv_rtos_get_tick();
            elapsed = now - speed_wake_tick;
            speed_wake_tick += (elapsed / speed_period_ticks) * speed_period_ticks;
        }

        now = sbv_rtos_get_tick();
        elapsed = now - balance_wake_tick;
        balance_remaining = (elapsed < balance_period_ticks)
                                ? balance_period_ticks - elapsed : 0;
        elapsed = now - steering_wake_tick;
        steering_remaining = (elapsed < steering_period_ticks)
                                 ? steering_period_ticks - elapsed : 0;
        elapsed = now - speed_wake_tick;
        speed_remaining = (elapsed < speed_period_ticks)
                              ? speed_period_ticks - elapsed : 0;

        next_delay_ticks = balance_remaining;
        if (steering_remaining < next_delay_ticks)
            next_delay_ticks = steering_remaining;
        if (speed_remaining < next_delay_ticks)
            next_delay_ticks = speed_remaining;

        if (next_delay_ticks)
            sbv_rtos_task_delay(next_delay_ticks);
    }
}

int
sbv_control_balance_controller_init(uint32_t stack_depth, uint32_t* stack_buffer, uint32_t priority) {
    int ret;

    // Avoid re-init task that finished initialized
    if (SBV_TASK_CONTROL == sbv_control_balance_controller.task.id)
        return SBV_ERROR;

    sbv_control_balance_controller.task.id     = SBV_TASK_CONTROL;
    sbv_control_balance_controller.task.name   = sbv_task_get_name_from_id(SBV_TASK_CONTROL);

    sbv_control_balance_controller.task.stack_depth = stack_depth;
    sbv_control_balance_controller.task.priority    = priority;

    // Set default log level
    sbv_log_set_task_log_level(SBV_TASK_CONTROL, LOG_LEVEL_INFO);

    // TODO: check if the balance controller need to have its own queue or not

    // Initiate controller loops of the robot
    ret = sbv_control_balance_init(&sbv_control_balance, &sbv_imu_instance, &imu_hw_data);
    if (ret != SBV_OK) {
        LOG_ERROR("Failed init control system, ret=%d", ret);
        goto DE_INIT;
    }
    sbv_control_balance_controller.balance_control = &sbv_control_balance;

    // Set default target for robot controllers with 0 m/s, 0 rad/s, and 0 angular degree
    sbv_control_balance_set_robot_speed_twist_target(sbv_control_balance_controller.balance_control, 0.0, 0.0);
    sbv_control_balance_set_balance_control_target(sbv_control_balance_controller.balance_control, 0.0);

    // Create the main task for controlling of the robot
    sbv_control_balance_controller.task.handle = sbv_rtos_task_create_static(sbv_control_balance_controller_main_loop,
                                                                             sbv_control_balance_controller.task.name,
                                                                             stack_depth, NULL, priority, stack_buffer,
                                                                             &sbv_balance_ctrl_handle_buff);
    if (sbv_control_balance_controller.task.handle == NULL) {
        LOG_ERROR("Failed create controller task");
        goto DE_INIT;
    }

    return SBV_OK;

DE_INIT:
    sbv_control_balance_controller.task.id = SBV_TASK_UNKNOWN;
    return SBV_ERROR;
}

void
sbv_control_balance_set_robot_speed_twist_target(sbv_control_balance_t *sbv_ctrl_balance,
                                                 float speed, float twist) {
    if (! sbv_ctrl_balance)
        return;

    SBV_ROBOT_CONTROL_MUTEX_LOCK(sbv_ctrl_balance);

    sbv_control_robot_set_target(&(sbv_ctrl_balance->sbv_control_speed), speed, twist);

    SBV_ROBOT_CONTROL_MUTEX_UNLOCK(sbv_ctrl_balance);
}

void
sbv_control_balance_set_balance_control_target(sbv_control_balance_t *sbv_ctrl_balance, float target) {
    if (! sbv_ctrl_balance)
        return;

    SBV_ROBOT_CONTROL_MUTEX_LOCK(sbv_ctrl_balance);

    sbv_pid_set_target(&(sbv_ctrl_balance->balance_pid), target);

    SBV_ROBOT_CONTROL_MUTEX_UNLOCK(sbv_ctrl_balance);
}

/********************* Helper functions for developer mode only *******************/
#ifdef SBV_DEVELOPER_MODE
void
sbv_control_balance_set_robot_twist_target(sbv_control_balance_t *sbv_ctrl_balance,
                                           float twist) {
    if (!sbv_ctrl_balance)
        return;

    SBV_ROBOT_CONTROL_MUTEX_LOCK(sbv_ctrl_balance);

    sbv_control_robot_set_target(&(sbv_ctrl_balance->sbv_control_speed),
                                 sbv_ctrl_balance->sbv_control_speed.speed, twist);

    SBV_ROBOT_CONTROL_MUTEX_UNLOCK(sbv_ctrl_balance);
}

uint16_t
sbv_control_balance_get_balance_sampling_time_ms(sbv_control_balance_t *sbv_ctrl_balance) {
    uint16_t sampling_ms;

    if (! sbv_ctrl_balance)
        return 0;

    SBV_ROBOT_CONTROL_MUTEX_LOCK(sbv_ctrl_balance);

    sampling_ms = sbv_pid_get_sampling_time_ms (&(sbv_ctrl_balance->balance_pid));

    SBV_ROBOT_CONTROL_MUTEX_UNLOCK(sbv_ctrl_balance);
    return sampling_ms;
}

uint16_t
sbv_control_balance_get_speed_sampling_time_ms(sbv_control_balance_t *sbv_ctrl_balance) {
    uint16_t sampling_ms;

    if (! sbv_ctrl_balance)
        return 0;

    SBV_ROBOT_CONTROL_MUTEX_LOCK(sbv_ctrl_balance);

    sampling_ms = sbv_control_robot_speed_get_speed_sampling_time_ms(&(sbv_ctrl_balance->sbv_control_speed));

    SBV_ROBOT_CONTROL_MUTEX_UNLOCK(sbv_ctrl_balance);
    return sampling_ms;
}

uint16_t
sbv_control_balance_get_steering_sampling_time_ms(sbv_control_balance_t *sbv_ctrl_balance) {
    uint16_t sampling_ms;

    if (! sbv_ctrl_balance)
        return 0;

    SBV_ROBOT_CONTROL_MUTEX_LOCK(sbv_ctrl_balance);

    sampling_ms = sbv_control_robot_speed_get_steering_sampling_time_ms(&(sbv_ctrl_balance->sbv_control_speed));

    SBV_ROBOT_CONTROL_MUTEX_UNLOCK(sbv_ctrl_balance);
    return sampling_ms;
}

void
sbv_control_balance_set_balance_pid_gain(sbv_control_balance_t *sbv_ctrl_balance,
                                         float Kp, float Ki, float Kd) {
    if (! sbv_ctrl_balance)
        return;

    SBV_ROBOT_CONTROL_MUTEX_LOCK(sbv_ctrl_balance);

    sbv_pid_set_gain(&(sbv_ctrl_balance->balance_pid), Kp, Ki, Kd);

    SBV_ROBOT_CONTROL_MUTEX_UNLOCK(sbv_ctrl_balance);
}

void
sbv_control_balance_set_steering_pid_gain(sbv_control_balance_t *sbv_ctrl_balance,
                                          float Kp, float Ki, float Kd) {
    if (! sbv_ctrl_balance)
        return;

    SBV_ROBOT_CONTROL_MUTEX_LOCK(sbv_ctrl_balance);

    sbv_pid_set_gain(&(sbv_ctrl_balance->sbv_control_speed.steering_pid), Kp, Ki, Kd);

    SBV_ROBOT_CONTROL_MUTEX_UNLOCK(sbv_ctrl_balance);
}

void
sbv_control_balance_set_speed_pid_gain(sbv_control_balance_t *sbv_ctrl_balance,
                                       sbv_motor_type_t motor, float Kp, float Ki, float Kd) {
    if (! sbv_ctrl_balance)
        return;

    SBV_ROBOT_CONTROL_MUTEX_LOCK(sbv_ctrl_balance);

    if (motor == SBV_MOTOR_LEFT) {
        sbv_pid_set_gain(&(sbv_ctrl_balance->sbv_control_speed.motor_left.motor_pid), Kp, Ki, Kd);
    }
    else if (motor == SBV_MOTOR_RIGHT) {
        sbv_pid_set_gain(&(sbv_ctrl_balance->sbv_control_speed.motor_right.motor_pid), Kp, Ki, Kd);
    }

    SBV_ROBOT_CONTROL_MUTEX_UNLOCK(sbv_ctrl_balance);
}

void
sbv_control_balance_set_motor_speed_target(sbv_control_balance_t *sbv_ctrl_balance,
                                           sbv_motor_type_t motor, float target) {
    if (! sbv_ctrl_balance)
        return;

    SBV_ROBOT_CONTROL_MUTEX_LOCK(sbv_ctrl_balance);

    if (motor == SBV_MOTOR_LEFT) {
        sbv_pid_set_target(&(sbv_ctrl_balance->sbv_control_speed.motor_left.motor_pid), target);
    } else if (motor == SBV_MOTOR_RIGHT) {
        sbv_pid_set_target(&(sbv_ctrl_balance->sbv_control_speed.motor_right.motor_pid), target);
    }

    SBV_ROBOT_CONTROL_MUTEX_UNLOCK(sbv_ctrl_balance);
}

void
sbv_control_balance_reset_balance_pid(sbv_control_balance_t *sbv_ctrl_balance) {
    if (! sbv_ctrl_balance)
        return;

    SBV_ROBOT_CONTROL_MUTEX_LOCK(sbv_ctrl_balance);

    sbv_pid_reset(&(sbv_ctrl_balance->balance_pid));

    SBV_ROBOT_CONTROL_MUTEX_UNLOCK(sbv_ctrl_balance);
}

void
sbv_control_balance_reset_steering_pid(sbv_control_balance_t *sbv_ctrl_balance) {
    if (! sbv_ctrl_balance)
        return;

    SBV_ROBOT_CONTROL_MUTEX_LOCK(sbv_ctrl_balance);

    sbv_pid_reset(&(sbv_ctrl_balance->sbv_control_speed.steering_pid));

    SBV_ROBOT_CONTROL_MUTEX_UNLOCK(sbv_ctrl_balance);
}

void
sbv_control_balance_reset_speed_pid(sbv_control_balance_t *sbv_ctrl_balance,
                                    sbv_motor_type_t motor) {
    if (! sbv_ctrl_balance)
        return;

    SBV_ROBOT_CONTROL_MUTEX_LOCK(sbv_ctrl_balance);

    if (motor == SBV_MOTOR_LEFT) {
        sbv_pid_reset(&(sbv_ctrl_balance->sbv_control_speed.motor_left.motor_pid));
    } else if (motor == SBV_MOTOR_RIGHT) {
        sbv_pid_reset(&(sbv_ctrl_balance->sbv_control_speed.motor_right.motor_pid));
    }

    SBV_ROBOT_CONTROL_MUTEX_UNLOCK(sbv_ctrl_balance);
}

void
sbv_control_balance_reset_encoder(sbv_control_balance_t *sbv_ctrl_balance) {
    if (! sbv_ctrl_balance)
        return;

    SBV_ROBOT_CONTROL_MUTEX_LOCK(sbv_ctrl_balance);

    sbv_motor_encoder_reset((sbv_ctrl_balance->sbv_control_speed.motor_left.motor));
    sbv_motor_encoder_reset((sbv_ctrl_balance->sbv_control_speed.motor_right.motor));

    SBV_ROBOT_CONTROL_MUTEX_UNLOCK(sbv_ctrl_balance);
}

void
sbv_control_balance_get_encoder(sbv_control_balance_t *sbv_ctrl_balance,
                                char *data_buffer, const uint16_t len) {
    if (! sbv_ctrl_balance)
        return;

    SBV_ROBOT_CONTROL_MUTEX_LOCK(sbv_ctrl_balance);

    snprintf(data_buffer, len, "\r\n%u,%u",
            sbv_motor_read_encoder((sbv_ctrl_balance->sbv_control_speed.motor_left.motor)),
            sbv_motor_read_encoder((sbv_ctrl_balance->sbv_control_speed.motor_right.motor)));

    SBV_ROBOT_CONTROL_MUTEX_UNLOCK(sbv_ctrl_balance);
}

void
sbv_control_balance_get_imu(sbv_control_balance_t *sbv_ctrl_balance,
                            char *data_buffer, const uint16_t len) {
    if (! sbv_ctrl_balance)
        return;

    SBV_ROBOT_CONTROL_MUTEX_LOCK(sbv_ctrl_balance);

    snprintf(data_buffer, len, "\r\n%.4f,%.4f,%.4f,%.4f",
            sbv_ctrl_balance->imu->theta.est_sensor,
            sbv_ctrl_balance->imu->theta.est_post,
            sbv_ctrl_balance->imu->phi.est_sensor,
            sbv_ctrl_balance->imu->phi.est_post);
    
    SBV_ROBOT_CONTROL_MUTEX_UNLOCK(sbv_ctrl_balance);
}

void
sbv_control_balance_get_pid(sbv_control_balance_t *sbv_ctrl_balance, sbv_pid_t *pid,
                            char *data_buffer, const uint16_t len) {
    if (! sbv_ctrl_balance || ! pid)
        return;

    SBV_ROBOT_CONTROL_MUTEX_LOCK(sbv_ctrl_balance);

    snprintf(data_buffer, len, "\r\n%.4f,%.4f,%.4f,%.4f,%.4f,%.4f",
            pid->target, pid->feedback, pid->output,
            pid->Kp, pid->Ki, pid->Kd);

    SBV_ROBOT_CONTROL_MUTEX_UNLOCK(sbv_ctrl_balance);
}
#endif /* SBV_DEVELOPER_MODE */