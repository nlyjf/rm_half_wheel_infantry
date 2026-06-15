#include "gimbal_ff.h"

#include "math.h"

float GimbalFF_Gravity(const GimbalFF_Params_s *p, float theta_fb_rad)
{
    if (p == 0)
    {
        return 0.0f;
    }

    return p->gravity * cosf(theta_fb_rad);
}

float GimbalFF_Friction(const GimbalFF_Params_s *p, float omega_ref_rad_s)
{
    if (p == 0)
    {
        return 0.0f;
    }

    if (omega_ref_rad_s > p->friction_deadband_rad_s)
    {
        return p->coulomb + p->viscous * omega_ref_rad_s;
    }

    if (omega_ref_rad_s < -p->friction_deadband_rad_s)
    {
        return -p->coulomb + p->viscous * omega_ref_rad_s;
    }

    return 0.0f;
}

float GimbalFF_Inertia(const GimbalFF_Params_s *p, float alpha_ref_rad_s2)
{
    if (p == 0)
    {
        return 0.0f;
    }

    return p->inertia * alpha_ref_rad_s2;
}
