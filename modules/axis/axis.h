#ifndef AXIS_H
#define AXIS_H

#include <stdint.h>

#define AXIS_DEG2RAD 0.01745329252f

/**
 * @brief 转轴物理参数：重力、惯量、摩擦、静摩擦突破
 */
typedef struct {
    float gravity_nm;                    // 重力补偿系数 (Nm)
    float inertia_kgm2;                  // 转动惯量 (kg·m²)
    float ff_scale;                      // 惯性前馈比例 0.0~1.0
    float coulomb_nm;                    // 库仑摩擦 (Nm)
    float viscous_nm_per_rad_s;          // 粘性摩擦系数 (Nm/(rad/s))
    float dynamic_friction_nm;           // 动摩擦前馈 (Nm)，用于yaw
    float static_kick_nm;                // 静摩擦冲击力矩 (Nm)
    float static_speed_thresh_deg_s;     // 卡滞判定速度阈值 (°/s)
    float static_ref_thresh_deg_s;       // 激活静摩擦判定的参考速度阈值 (°/s)
    float static_kick_duration_s;        // 冲击持续时间 (s)
    float static_stuck_confirm_s;        // 卡滞确认时间 (s)
    float static_kick_cooldown_s;        // 重试冷却时间 (s)
} AxisPhysics_t;

/**
 * @brief 控制参数：MIT增益、速度/加速度限幅、环绕使能
 */
typedef struct {
    float mit_kp;
    float mit_kd;
    float max_vel_deg_s;
    float max_acc_deg_s2;
    uint8_t wrap_enable;                // 启用180°环绕（yaw轴）
    float speed_planner_ratio;          // 速度规划器输出比例
} AxisControl_t;

/**
 * @brief 位置限幅
 */
typedef struct {
    uint8_t enable;
    float min_deg;
    float max_deg;
} AxisLimit_t;

/**
 * @brief 内部状态（速度规划器 + 静摩擦突破状态机）
 */
typedef struct {
    float last_target_raw;              // 速度规划器上一帧目标
    float planned_speed;                // 速度规划器输出 (°/s)
    float kick_until_s;                 // 静摩擦冲击截止时刻 (s)
    float cooldown_until_s;             // 静摩擦冷却截止时刻 (s)
    float stuck_since_s;                // 卡滞开始时刻 (s)
    int8_t kick_dir;                    // 当前冲击方向 (+1/-1)
} AxisState_t;

/**
 * @brief 转轴主结构体
 *
 * 使用流程：
 * 1. Axis_Init() 初始化配置
 * 2. 每周期设置 pos_fb_deg, vel_fb_deg_s, extra_ff_nm
 * 3. Axis_SetReference() 传入目标位置、速度、加速度
 * 4. Axis_Update() 计算前馈、阻抗力矩
 * 5. 读取 output 发送给电机
 */
typedef struct {
    // === 配置（Init时设置，运行时可临时修改） ===
    AxisPhysics_t physics;
    AxisControl_t control;
    AxisLimit_t limit;

    // === 反馈（由调用者每周期更新） ===
    float pos_fb_deg;
    float vel_fb_deg_s;

    // === 参考（由 Axis_SetReference 设置） ===
    float pos_ref_deg;
    float vel_ref_deg_s;
    float acc_ref_deg_s2;

    // === 外部前馈（重力补偿等，由调用者设置，Update前写入） ===
    float extra_ff_nm;

    // === 输出（由 Axis_Update 计算） ===
    float impedance_torque_nm;  // kp*(pos_ref-pos_fb) + kd*(vel_ref-vel_fb)
    float ff_torque_nm;         // extra_ff + friction + inertia + static_kick
    float total_torque_nm;      // impedance + ff

    // === 内部状态 ===
    AxisState_t state;

    // === Debug ===
    float friction_ff_nm;
    float inertia_ff_nm;
    uint8_t static_kick_active;
} Axis_t;

void Axis_Init(Axis_t *axis, const AxisPhysics_t *physics, const AxisControl_t *control, const AxisLimit_t *limit);
void Axis_SetReference(Axis_t *axis, float pos_ref_deg, float vel_ref_deg_s, float acc_ref_deg_s2);
void Axis_Update(Axis_t *axis, float now_s);

#endif
