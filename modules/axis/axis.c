#include "axis.h"
#include "mit_controller.h"
#include <math.h>

void Axis_Init(Axis_t *axis, const AxisPhysics_t *physics,
               const AxisControl_t *control, const AxisLimit_t *limit)
{
    if (physics) axis->physics = *physics;
    if (control) axis->control = *control;
    if (limit)    axis->limit = *limit;

    axis->pos_fb_deg = 0.0f;
    axis->vel_fb_deg_s = 0.0f;
    axis->pos_ref_deg = 0.0f;
    axis->vel_ref_deg_s = 0.0f;
    axis->acc_ref_deg_s2 = 0.0f;
    axis->extra_ff_nm = 0.0f;
    axis->impedance_torque_nm = 0.0f;
    axis->ff_torque_nm = 0.0f;
    axis->total_torque_nm = 0.0f;

    axis->state.last_target_raw = 0.0f;
    axis->state.planned_speed = 0.0f;
    axis->state.kick_until_s = 0.0f;
    axis->state.cooldown_until_s = 0.0f;
    axis->state.stuck_since_s = 0.0f;
    axis->state.kick_dir = 0;

    axis->friction_ff_nm = 0.0f;
    axis->inertia_ff_nm = 0.0f;
    axis->static_kick_active = 0;
}

void Axis_SetReference(Axis_t *axis, float pos_ref_deg,
                       float vel_ref_deg_s, float acc_ref_deg_s2)
{
    // 限幅加速度参考
    if (!isfinite(pos_ref_deg)) {
        pos_ref_deg = isfinite(axis->pos_fb_deg) ? axis->pos_fb_deg : axis->pos_ref_deg;
    }

    float acc = acc_ref_deg_s2;
    float max_acc = axis->control.max_acc_deg_s2;
    if (!isfinite(acc)) {
        acc = 0.0f;
    } else if (acc > max_acc) {
        acc = max_acc;
    } else if (acc < -max_acc) {
        acc = -max_acc;
    }

    axis->pos_ref_deg = pos_ref_deg;
    axis->acc_ref_deg_s2 = acc;

    if (isfinite(vel_ref_deg_s)) {
        // 直接使用外部速度参考，同步规划器状态
        axis->vel_ref_deg_s = vel_ref_deg_s;
        axis->state.last_target_raw = pos_ref_deg;
        axis->state.planned_speed = vel_ref_deg_s;
    } else {
        // 速度规划器：从位置误差平滑生成速度
        float target = pos_ref_deg;
        if (axis->control.wrap_enable) {
            // Yaw 多圈目标折算到相对上一目标的最短路径
            float diff = pos_ref_deg - axis->state.last_target_raw;
            while (diff > 180.0f)
                diff -= 360.0f;
            while (diff < -180.0f)
                diff += 360.0f;
            target = axis->state.last_target_raw + diff;
        }
        axis->state.planned_speed = speed_planner(
            target, &axis->state.last_target_raw, &axis->state.planned_speed,
            axis->control.max_vel_deg_s, axis->control.max_acc_deg_s2);
        axis->state.planned_speed *= axis->control.speed_planner_ratio;
        axis->vel_ref_deg_s = axis->state.planned_speed;
    }
}

void Axis_Update(Axis_t *axis, float now_s)
{
    if (!isfinite(axis->pos_ref_deg))
        axis->pos_ref_deg = isfinite(axis->pos_fb_deg) ? axis->pos_fb_deg : 0.0f;
    if (!isfinite(axis->vel_ref_deg_s))
        axis->vel_ref_deg_s = 0.0f;
    if (!isfinite(axis->pos_fb_deg))
        axis->pos_fb_deg = axis->pos_ref_deg;
    if (!isfinite(axis->vel_fb_deg_s))
        axis->vel_fb_deg_s = 0.0f;
    if (!isfinite(axis->extra_ff_nm))
        axis->extra_ff_nm = 0.0f;

    float vel = axis->vel_ref_deg_s;
    float vel_abs = fabsf(vel);

    // === 摩擦前馈 ===
    axis->friction_ff_nm = 0.0f;
    if (vel_abs > 1.0f) {
        float dir = (vel > 0.0f) ? 1.0f : -1.0f;
        if (axis->physics.dynamic_friction_nm > 0.0f) {
            // 动摩擦模式（yaw）
            axis->friction_ff_nm = dir * axis->physics.dynamic_friction_nm;
        } else {
            // 库仑 + 粘性摩擦模式（pitch）
            axis->friction_ff_nm = dir * axis->physics.coulomb_nm
                + axis->physics.viscous_nm_per_rad_s * (vel * AXIS_DEG2RAD);
        }
    }

    // === 惯性前馈 ===
    axis->inertia_ff_nm = axis->physics.ff_scale * axis->physics.inertia_kgm2
                         * (axis->acc_ref_deg_s2 * AXIS_DEG2RAD);

    // === 静摩擦突破（yaw风格） ===
    axis->static_kick_active = 0;
    if (axis->physics.static_kick_nm > 0.0f
        && vel_abs > axis->physics.static_ref_thresh_deg_s)
    {
        int8_t dir = (vel > 0.0f) ? 1 : -1;
        uint8_t is_stuck = fabsf(axis->vel_fb_deg_s)
                           < axis->physics.static_speed_thresh_deg_s;

        if (is_stuck) {
            if (axis->state.stuck_since_s <= 0.0f) {
                axis->state.stuck_since_s = now_s;
            }

            uint8_t stuck_confirmed = (now_s - axis->state.stuck_since_s)
                                      >= axis->physics.static_stuck_confirm_s;
            uint8_t dir_changed = dir != axis->state.kick_dir;
            uint8_t cooldown_ok = now_s >= axis->state.cooldown_until_s;

            if ((dir_changed || stuck_confirmed) && cooldown_ok) {
                axis->state.kick_dir = dir;
                axis->state.kick_until_s = now_s
                    + axis->physics.static_kick_duration_s;
                axis->state.cooldown_until_s = now_s
                    + axis->physics.static_kick_duration_s
                    + axis->physics.static_kick_cooldown_s;
            }
        } else {
            axis->state.stuck_since_s = 0.0f;
        }

        if (axis->state.kick_dir == dir
            && now_s < axis->state.kick_until_s)
        {
            axis->static_kick_active = 1;
            // 静摩擦冲击覆盖摩擦前馈
            axis->friction_ff_nm = (float)axis->state.kick_dir
                                   * axis->physics.static_kick_nm;
        }
    } else {
        axis->state.kick_dir = 0;
        axis->state.kick_until_s = 0.0f;
        axis->state.cooldown_until_s = 0.0f;
        axis->state.stuck_since_s = 0.0f;
    }

    // === 总前馈 ===
    axis->ff_torque_nm = axis->extra_ff_nm + axis->friction_ff_nm
                        + axis->inertia_ff_nm;

    // === MIT 阻抗控制 ===
    float err_pos = axis->pos_ref_deg - axis->pos_fb_deg;
    if (axis->control.wrap_enable) {
        while (err_pos > 180.0f)
            err_pos -= 360.0f;
        while (err_pos < -180.0f)
            err_pos += 360.0f;
    }
    float err_vel = axis->vel_ref_deg_s - axis->vel_fb_deg_s;
    float kp = isfinite(axis->control.mit_kp) ? axis->control.mit_kp : 0.0f;
    float kd = isfinite(axis->control.mit_kd) ? axis->control.mit_kd : 0.0f;
    if (!isfinite(err_pos))
        err_pos = 0.0f;
    if (!isfinite(err_vel))
        err_vel = 0.0f;
    axis->impedance_torque_nm = kp * err_pos + kd * err_vel;
    if (!isfinite(axis->impedance_torque_nm))
        axis->impedance_torque_nm = 0.0f;

    // === 总力矩（用于RS电机等单指令电机） ===
    axis->total_torque_nm = axis->impedance_torque_nm + axis->ff_torque_nm;
    if (!isfinite(axis->total_torque_nm))
        axis->total_torque_nm = 0.0f;
}
