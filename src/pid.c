/*
 * pid.c
 * PID controller for motor speed and steering
 * 
 * this is probably the most tuned piece of code in the project
 * spent two weekends just adjusting gains while the robot
 * repeatedly ran into walls
 * 
 * the derivative filter was a game changer — without it the
 * sensor noise causes the motors to vibrate like crazy
 */

#include "micromouse.h"

void pid_init(PIDController *pid, float kp, float ki, float kd) {
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->prev_error = 0.0f;
    pid->integral = 0.0f;
    pid->output_min = -1000.0f;   // will be overridden by pid_set_limits
    pid->output_max = 1000.0f;
    pid->integral_max = 500.0f;   // anti-windup limit
    pid->derivative_filter = 0.7f; // low-pass filter (0 = no filter, 1 = fully filtered)
    pid->prev_derivative = 0.0f;
}

float pid_compute(PIDController *pid, float setpoint, float measured, float dt) {
    /*
     * standard PID with a few extras:
     * - integral anti-windup (clamp the accumulated error)
     * - derivative low-pass filter (reduce noise amplification)
     * - output clamping
     * 
     * dt is in seconds. on our stm32 with a 1ms control loop
     * dt is always 0.001 but i'm keeping it as a parameter
     * in case we ever change the loop rate
     */
    
    if (dt <= 0.0f) return 0.0f;  // sanity check
    
    float error = setpoint - measured;

    // proportional — just the error scaled by kp
    // this does like 80% of the work honestly
    float p_term = pid->kp * error;

    // integral — accumulated error over time
    // helps correct steady-state error (when the robot is
    // consistently slightly off-center)
    pid->integral += error * dt;
    
    // anti-windup: clamp integral to prevent it from growing
    // to insane values when the robot is stuck or something
    if (pid->integral > pid->integral_max) {
        pid->integral = pid->integral_max;
    } else if (pid->integral < -pid->integral_max) {
        pid->integral = -pid->integral_max;
    }
    
    float i_term = pid->ki * pid->integral;

    // derivative — rate of change of error
    // predicts where the error is going
    // the raw derivative is noisy af so we filter it
    float raw_derivative = (error - pid->prev_error) / dt;
    
    float filtered_derivative = pid->derivative_filter * pid->prev_derivative + 
                                (1.0f - pid->derivative_filter) * raw_derivative;
    pid->prev_derivative = filtered_derivative;
    
    float d_term = pid->kd * filtered_derivative;

    // sum it all up
    float output = p_term + i_term + d_term;

    // clamp output to motor limits
    if (output > pid->output_max) {
        output = pid->output_max;
    } else if (output < pid->output_min) {
        output = pid->output_min;
    }

    pid->prev_error = error;
    
    return output;
}

void pid_reset(PIDController *pid) {
    // call this when the robot stops or changes state
    // otherwise the integral term carries over and the
    // first move after a stop is always way too aggressive
    pid->prev_error = 0.0f;
    pid->integral = 0.0f;
    pid->prev_derivative = 0.0f;
}

void pid_set_limits(PIDController *pid, float min, float max) {
    pid->output_min = min;
    pid->output_max = max;
    
    // also cap the integral windup proportionally
    // this is a rough heuristic but works well enough
    pid->integral_max = (max - min) * 0.5f;
}
