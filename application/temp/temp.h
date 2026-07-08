#ifndef TEMP_H
#define TEMP_H

float calculate_mit_torque(float measure_pos, float target_pos, float measure_vel, float target_vel, float kp, float kd, float t_ff);
float clamp_float(float value, float min_value, float max_value);
float step_towards_float(float current, float target, float max_step);

#endif // TEMP_H
