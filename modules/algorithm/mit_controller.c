#include "mit_controller.h"
#include <math.h>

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

float speed_planner(float current_target, float *last_target, float *planned_speed,
                    float max_speed_deg_s, float max_acc_deg_s2)
{
    float diff = current_target - *last_target;
    while (diff > 180.0f)
        diff -= 360.0f;
    while (diff < -180.0f)
        diff += 360.0f;

    float raw_speed = clamp_float(diff / MIT_CONTROL_DT_S, -max_speed_deg_s, max_speed_deg_s);
    float max_speed_step = fabsf(max_acc_deg_s2) * MIT_CONTROL_DT_S;
    *last_target = current_target;

    *planned_speed = step_towards_float(*planned_speed, raw_speed, max_speed_step);
    return *planned_speed;
}
