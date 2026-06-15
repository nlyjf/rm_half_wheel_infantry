#ifndef __GIMBAL_FF_H__
#define __GIMBAL_FF_H__

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    float gravity;       // kg*cos(theta) gravity coefficient (Nm)
    float coulomb;       // Coulomb friction torque (Nm)
    float viscous;       // Viscous friction coefficient (Nm/(rad/s))
    float inertia;       // Identified inertia (kg*m^2)
    float friction_deadband_rad_s; // Friction deadband (rad/s)
} GimbalFF_Params_s;

// 附录E yaw模型参数来源标注: yaw friction b = 0.014 Nm/(rad/s), J = 0.019 kg*m^2.
// 本轮 yaw LQR 不启用 LQR_USE_FEEDFORWARD,因此这些参数暂不参与控制输出。

float GimbalFF_Gravity(const GimbalFF_Params_s *p, float theta_fb_rad);
float GimbalFF_Friction(const GimbalFF_Params_s *p, float omega_ref_rad_s);
float GimbalFF_Inertia(const GimbalFF_Params_s *p, float alpha_ref_rad_s2);

#ifdef __cplusplus
}
#endif

#endif // __GIMBAL_FF_H__
