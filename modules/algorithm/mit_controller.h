#ifndef MIT_CONTROLLER_H
#define MIT_CONTROLLER_H

#include <stdint.h>

#define MIT_CONTROL_DT_S 0.002f

float calculate_mit_torque(float measure_pos, float target_pos, float measure_vel, float target_vel, float kp, float kd, float t_ff);
float clamp_float(float value, float min_value, float max_value);
float step_towards_float(float current, float target, float max_step);
float speed_planner(float current_target, float *last_target, float *planned_speed,
                    float max_speed_deg_s, float max_acc_deg_s2);

#endif
