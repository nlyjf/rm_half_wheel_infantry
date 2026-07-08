#include "temp.h"

float calculate_mit_torque(float measure_pos, float target_pos, float measure_vel, float target_vel, float kp, float kd, float t_ff)
{
    float pos_error = target_pos - measure_pos;
    float vel_error = target_vel - measure_vel;
    return (kp * pos_error) + (kd * vel_error) + t_ff;
}

float clamp_float(float value, float min_value, float max_value)
{
    if (value < min_value)
        return min_value;
    if (value > max_value)
        return max_value;
    return value;
}

float step_towards_float(float current, float target, float max_step)
{
    if (target > current + max_step)
        return current + max_step;
    if (target < current - max_step)
        return current - max_step;
    return target;
}