#include "sbv.h"
#include "sbv_rtos.h"
#include "sbv_task.h"
#include "sbv_log.h"
#include "sbv_pid.h"
#include "sbv_gpio.h"
#include "sbv_motor.h"
#include "sbv_control_cfg.h"
#include "sbv_control_speed.h"

#define SBV_PI      (3.14159)
#define SBV_MS_IN_S (1000.0)

#define RPM_TO_RPS(RPS)     ((RPS)/60.0)
#define MM_TO_M(MM)         ((MM)/1000)
#define M_TO_MM(M)          ((M)*1000)

/************************** Global variable definition *************************/
extern sbv_motor_t motor_left;
extern sbv_motor_t motor_right;

static int
sbv_control_motor_speed_init(sbv_control_motor_speed_t* motor_speed) {
    int ret;

    if(! motor_speed)
        return SBV_ERROR;

    /* 
     * Normally for speed control of motor we are more interested in
     * the accuracy of the output value not the setling time, thus we
     * mostly use PI controller to avoid noisy effect of the derivative
     */
    if(motor_speed->name == SBV_MOTOR_LEFT) {
        motor_speed->motor = &motor_left;
        if (motor_speed->motor == NULL) {
            LOG_ERROR("Motor left not found");
            return SBV_ERROR;
        }
        ret = sbv_motor_init(motor_speed->motor);
        if (ret != SBV_OK) {
            LOG_ERROR("Failed init motor left HW");
            return SBV_ERROR;
        }
        ret = sbv_pid_init(&motor_speed->motor_pid, motor_speed->motor->max_pwm, 0,
                           MOTOR_LEFT_PID_KP, MOTOR_LEFT_PID_KI, 0.0, MOTOR_PID_SAMPLING_TIME_MS);
        if (ret != SBV_OK) {
            LOG_ERROR("Failed init motor left PID");
            return SBV_ERROR;
        }
        LOG_INFO("Motor left initialized");
    } else if(motor_speed->name == SBV_MOTOR_RIGHT) {
        motor_speed->motor = &motor_right;
        if (motor_speed->motor == NULL) {
            LOG_ERROR("Motor right not found");
            return SBV_ERROR;
        }
        ret = sbv_motor_init(motor_speed->motor);
        if (ret != SBV_OK) {
            LOG_ERROR("Failed init motor right HW");
            return SBV_ERROR;
        }
        ret = sbv_pid_init(&motor_speed->motor_pid, motor_speed->motor->max_pwm, 0,
                           MOTOR_RIGHT_PID_KP, MOTOR_RIGHT_PID_KI, 0.0, MOTOR_PID_SAMPLING_TIME_MS);
        if (ret != SBV_OK) {
            LOG_ERROR("Failed init motor right PID");
            return SBV_ERROR;
        }
        LOG_INFO("Motor right initialized");
    } else {
        LOG_ERROR("Unknown motor %d", motor_speed->name);
        return SBV_ERROR;
    }

    return SBV_OK;
}

int
sbv_control_robot_speed_init(sbv_control_robot_speed_t *sbv_speed_ctrl, float wheel_diameter, float wheel_distance) {
    int ret;

    if(! sbv_speed_ctrl)
        return SBV_ERROR;

    sbv_speed_ctrl->speed = 0;
    sbv_speed_ctrl->twist = 0;
    sbv_speed_ctrl->feed_forward_ctrl = 0;
    sbv_speed_ctrl->steering_encoder_shift_left = 0;
    sbv_speed_ctrl->steering_encoder_shift_right = 0;

    sbv_speed_ctrl->wheel_diameter = wheel_diameter;
    sbv_speed_ctrl->wheel_distance = wheel_distance;

    sbv_speed_ctrl->motor_left.name = SBV_MOTOR_LEFT;
    ret = sbv_control_motor_speed_init(&sbv_speed_ctrl->motor_left);
    if (ret != SBV_OK) {
        return ret;
    }

    sbv_speed_ctrl->motor_right.name = SBV_MOTOR_RIGHT;
    ret = sbv_control_motor_speed_init(&sbv_speed_ctrl->motor_right);
    if (ret != SBV_OK) {
        return ret;
    }

    /*
     * Here we add a PD loop to control the steering of the robot
     * due to the inreliability of the robot mechanical system in reality
     */
    ret = sbv_pid_init(&(sbv_speed_ctrl->steering_pid),
                       STEERING_PID_MAX_OUTPUT, STEERING_PID_MIN_OUTPUT,
                       STERRING_PID_KP, 0, STEERING_PID_KD, STEERING_PID_SAMPLING_TIME);
    if (ret != SBV_OK) {
        LOG_ERROR("Failed init steering PID");
        return SBV_ERROR;
    }

    LOG_INFO("Robot speed control initialized");
    return SBV_OK;
}

static void
sbv_control_motor_speed_input_handle(sbv_control_motor_speed_t *motor_speed, float speed_rps) {
    float motor_max_rps;

    if(! motor_speed || ! motor_speed->motor)
        return;

    motor_max_rps = RPM_TO_RPS(motor_speed->motor->max_speed_rpm);

    if(speed_rps > motor_max_rps)
        speed_rps = motor_max_rps;
    else if(speed_rps < (-1.0) * motor_max_rps)
        speed_rps = (-1.0) * motor_max_rps;

    // convert them to pulse per control frame in motor speed PID control
    motor_speed->motor_pid.target = (speed_rps * motor_speed->motor->encoder_rev)
                                        * (motor_speed->motor_pid.sampling_time_ms / SBV_MS_IN_S);
}

static void
sbv_control_convert_motor_twist_target(sbv_control_robot_speed_t *sbv_speed_ctrl) {
    if(! sbv_speed_ctrl || ! sbv_speed_ctrl->motor_left.motor)
        return;

    /* Convert them to rps */
    sbv_speed_ctrl->steering_pid.target = (sbv_speed_ctrl->twist * sbv_speed_ctrl->wheel_distance)
                                            / (SBV_PI * sbv_speed_ctrl->wheel_diameter);

    sbv_speed_ctrl->steering_pid.target *= (sbv_speed_ctrl->motor_left.motor->encoder_rev)
                                            * (sbv_speed_ctrl->steering_pid.sampling_time_ms / SBV_MS_IN_S);
}

void
sbv_control_robot_set_target(sbv_control_robot_speed_t *sbv_speed_ctrl, float speed, float twist) {
    float motor_left_rps, motor_right_rps;
    float twist_differential, wheel_circumference;

    if(! sbv_speed_ctrl)
        return;

    if (sbv_speed_ctrl->speed == speed
        && sbv_speed_ctrl->twist == twist) {
        return;
    }

    sbv_speed_ctrl->speed = speed;
    sbv_speed_ctrl->twist = twist;

    // Convert the speed and twist target into each wheel motor target speed in rps
    twist_differential = (twist * MM_TO_M(sbv_speed_ctrl->wheel_distance)) / 2;
    wheel_circumference = SBV_PI * MM_TO_M(sbv_speed_ctrl->wheel_diameter);

    motor_left_rps  = (speed - twist_differential) / wheel_circumference;
    motor_right_rps = (speed + twist_differential) / wheel_circumference;

    // Update the PID control target of each wheel speed motor
    sbv_control_motor_speed_input_handle(&sbv_speed_ctrl->motor_left, motor_left_rps);
    sbv_control_motor_speed_input_handle(&sbv_speed_ctrl->motor_right, motor_right_rps);

    // Updaete the steering PID target
    sbv_control_convert_motor_twist_target(sbv_speed_ctrl);

    LOG_INFO("Speed target update[speed=%.2f][twist=%.2f]", speed, twist);
}

void
sbv_control_robot_set_feed_forward(sbv_control_robot_speed_t *sbv_speed_ctrl, float feed_forward_ctrl) {
    if(! sbv_speed_ctrl)
        return;

    sbv_speed_ctrl->feed_forward_ctrl = feed_forward_ctrl;
}

static void
sbv_control_motor_speed_update(sbv_control_motor_speed_t* motor_speed) {
    if(! motor_speed || ! motor_speed->motor)
        return;

    /* Update PID control */
    sbv_pid_update_output(&(motor_speed->motor_pid), (int16_t) motor_speed->motor->encoder_shift);
}

// Run the 2 most internal speed control loop on each motor
// with the highest frequency to ensure the speed of motor is correct
void
sbv_control_robot_speed_update(sbv_control_robot_speed_t *sbv_speed_ctrl) {
    float left_motor_output, right_motor_output;

    if(! sbv_speed_ctrl || ! sbv_speed_ctrl->motor_right.motor || ! sbv_speed_ctrl->motor_left.motor)
        return;

    // Read 2 wheel encoders value and calculate the run speed in last control frame
    sbv_motor_cal_speed((sbv_speed_ctrl->motor_right.motor));
    sbv_motor_cal_speed((sbv_speed_ctrl->motor_left.motor));

    sbv_speed_ctrl->steering_encoder_shift_left +=
        (int16_t) sbv_speed_ctrl->motor_left.motor->encoder_shift;
    sbv_speed_ctrl->steering_encoder_shift_right +=
        (int16_t) sbv_speed_ctrl->motor_right.motor->encoder_shift;

    // Process the PID control loop of each wheel motor
    sbv_control_motor_speed_update(&(sbv_speed_ctrl->motor_left));
    sbv_control_motor_speed_update(&(sbv_speed_ctrl->motor_right));

    // Actual motor command is the accumulation of 3 PID control loops and only actually output to motor here
    // motor speed PID control + steering PID control + balance PID control (feed forward component)
    left_motor_output  = sbv_speed_ctrl->motor_left.motor_pid.output - sbv_speed_ctrl->steering_pid.output
                            + sbv_speed_ctrl->feed_forward_ctrl;
    right_motor_output = sbv_speed_ctrl->motor_right.motor_pid.output + sbv_speed_ctrl->steering_pid.output
                            + sbv_speed_ctrl->feed_forward_ctrl;

    // Output the new PWM value to motor controller to adjust the real speed
    sbv_motor_output_pwm_update((sbv_speed_ctrl->motor_left.motor), left_motor_output);
    sbv_motor_output_pwm_update((sbv_speed_ctrl->motor_right.motor), right_motor_output);
}

// Run the middle steering control loop that adjust the twist of the robot
// with the lower frequency than the internal motor speed control loop
void
sbv_control_robot_steering_update(sbv_control_robot_speed_t *sbv_speed_ctrl) {
    float wheel_diff_pulse_per_frame;

    if(! sbv_speed_ctrl || ! sbv_speed_ctrl->motor_right.motor || ! sbv_speed_ctrl->motor_left.motor)
        return;

    // Get the actual difference speed between 2 wheels
    wheel_diff_pulse_per_frame = (float) (sbv_speed_ctrl->steering_encoder_shift_right
                                           - sbv_speed_ctrl->steering_encoder_shift_left);
    sbv_speed_ctrl->steering_encoder_shift_left = 0;
    sbv_speed_ctrl->steering_encoder_shift_right = 0;

    // Update the PID control value
    sbv_pid_update_output(&(sbv_speed_ctrl->steering_pid), wheel_diff_pulse_per_frame);
}

uint16_t
sbv_control_robot_speed_get_speed_sampling_time_ms(sbv_control_robot_speed_t *sbv_speed_ctrl) {
    if(! sbv_speed_ctrl || ! sbv_speed_ctrl->motor_right.motor || ! sbv_speed_ctrl->motor_left.motor)
        return 0;

    return sbv_pid_get_sampling_time_ms(&(sbv_speed_ctrl->motor_left.motor_pid));
}

uint16_t
sbv_control_robot_speed_get_steering_sampling_time_ms(sbv_control_robot_speed_t *sbv_speed_ctrl) {
    if(! sbv_speed_ctrl)
        return 0;

    return sbv_pid_get_sampling_time_ms(&(sbv_speed_ctrl->steering_pid));
}