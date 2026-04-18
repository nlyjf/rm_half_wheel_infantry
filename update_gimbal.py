import re

file_path = r"C:\Users\44300\Desktop\rm2026\half-wheel-infantry - gimbal\application\gimbal\gimbal.c"
with open(file_path, "r", encoding="utf-8") as f:
    content = f.read()

# 1. 替换变量定义
old_vars = """    // 提取状态控制相关的局部变量
    float motor2_target_deg = pitch_up_motor->measure.position; // 上Pitch目标角度(关节)
    uint8_t pitch_up_enable_mit = 0; // 是否执行MIT力矩输出标志"""

new_vars = """    // 提取状态控制相关的局部变量
    float motor2_target_deg = pitch_up_motor->measure.position; // 上Pitch目标角度(关节)
    uint8_t pitch_up_enable_mit = 0; // 是否执行MIT力矩输出标志
    
    float motor1_target_deg = pitch_down_motor->measure.position; // 下Pitch目标角度
    uint8_t pitch_down_enable_mit = 0;

    float yaw_target_deg = yaw_motor->motor_controller.angle_PID.Measure; // Yaw目标角度
    uint8_t yaw_enable_mit = 0;"""

content = content.replace(old_vars, new_vars)

# 2. 替换 switch
pattern_switch = re.compile(r"    // 根据控制模式进行电机反馈切换和过渡.*?default:\s*pitch_up_enable_mit = 0;\s*break;\s*}", re.DOTALL)

new_switch = """    // 根据控制模式进行电机反馈切换和过渡,视觉模式在robot_cmd模块就已经设置好,gimbal只看yaw_ref和pitch_ref
    switch (gimbal_cmd_recv.gimbal_mode)
    {
    // 停止
    case GIMBAL_ZERO_FORCE:
        RSMotorStop(yaw_motor);
        yaw_enable_mit = 0;
        if(pitch_down_motor->measure.position >= 30.0f)
        {
            motor1_target_deg = 30.0f;
            motor2_target_deg = 0.0f;
            pitch_down_enable_mit = 1;
            pitch_up_enable_mit = 1;
        }
        else if(pitch_down_motor->measure.position < 30.0f)
        {
            DMMotorStop(pitch_down_motor);
            DMMotorStop(pitch_up_motor);
            pitch_down_enable_mit = 0;
            pitch_up_enable_mit = 0;
        }
        break;
    // 使用陀螺仪的反馈,底盘根据yaw电机的offset跟随云台或视觉模式采用
    case GIMBAL_GYRO_MODE: // 后续只保留此模式
        RSMotorEnable(yaw_motor);
        // RSMotorOuterLoop(yaw_motor, ANGLE_LOOP); // 手动MIT不再需要调用传统PID循环
        yaw_target_deg = gimbal_cmd_recv.yaw;
        yaw_enable_mit = 1;
        if(gimbal_cmd_recv.hole_passing_mode == HOLE_PASSING_ON)
        {
            if(gimbal_cmd_recv.follow_complete_flag == 0) // 跟随未完成
            {
            }
            else
            {
                if(fabs(pitch_down_motor->measure.position-30.0f) < 1.0f)
                {
                    hole_passing_ready = 1;//过洞准备就绪
                }

                // 过洞模式下，pitch失能，底盘跟随云台yaw转动
                if(!hole_passing_ready)//过洞未完成
                {
                    motor1_target_deg = 30.0f;
                    motor2_target_deg = pitch_down_motor->measure.position;
                    pitch_down_enable_mit = 1;
                    pitch_up_enable_mit = 1;
                }
                else//过洞完成
                {
                    DMMotorStop(pitch_down_motor);
                    DMMotorStop(pitch_up_motor);
                    pitch_down_enable_mit = 0;
                    pitch_up_enable_mit = 0;
                }
            }
        }
        else
        {
            hole_passing_ready = 0;//非过洞模式,重置过洞准备标志
            DMMotorEnable(pitch_down_motor);
            DMMotorEnable(pitch_up_motor);
            
            motor1_target_deg = gimbal_cmd_recv.pitch_down;
            pitch_down_enable_mit = 1;

            // GYRO模式核心: 使用运动学逆解，将遥控器或视觉传来的绝对Pitch转换为关节编码器角度
            calculate_inverse_kinematics(gimbal_cmd_recv.abs_pitch, pitch_down_motor->measure.position, &motor2_target_deg);
            pitch_up_enable_mit = 1;
        }
        break;
    // 云台自由模式,使用编码器反馈,底盘和云台分离,仅云台旋转
    case GIMBAL_FREE_MODE:
        RSMotorEnable(yaw_motor);
        // RSMotorOuterLoop(yaw_motor, ANGLE_LOOP);
        yaw_target_deg = gimbal_cmd_recv.yaw;
        yaw_enable_mit = 1;

        DMMotorEnable(pitch_down_motor);
        DMMotorEnable(pitch_up_motor);
        
        motor1_target_deg = gimbal_cmd_recv.pitch_down;
        pitch_down_enable_mit = 1;

        // 暂时在 FREE 模式下也使用运动学逆解控制绝对 Pitch
        calculate_inverse_kinematics(gimbal_cmd_recv.abs_pitch, pitch_down_motor->measure.position, &motor2_target_deg);
        pitch_up_enable_mit = 1;
        break;
    default:
        yaw_enable_mit = 0;
        pitch_down_enable_mit = 0;
        pitch_up_enable_mit = 0;
        break;
    }"""

content = pattern_switch.sub(new_switch, content)

# 3. 补充 pitch_down 和 yaw 的 MIT 控制块
mit_block = """    // ==========================================================
    // Yaw 运动学限位保护与 MIT 控制执行
    // ==========================================================
    if (yaw_enable_mit)
    {
        // 1. 速度规划器 (解决RC模式下无目标速度的问题)
        static float last_yaw_target_deg = 0.0f;
        static float planned_target_speed_yaw = 0.0f;
        
        // 考虑到 Yaw 可能跨过 +-180 度，求差时取最短路径
        float yaw_err_diff = yaw_target_deg - last_yaw_target_deg;
        if(yaw_err_diff > 180.0f) yaw_err_diff -= 360.0f;
        if(yaw_err_diff < -180.0f) yaw_err_diff += 360.0f;
        
        float raw_target_speed_yaw = yaw_err_diff * 500.0f;
        last_yaw_target_deg = yaw_target_deg;
        planned_target_speed_yaw = 0.05f * raw_target_speed_yaw + 0.95f * planned_target_speed_yaw;

        float target_speed_yaw = (fabsf(gimbal_cmd_recv.yaw_omega_forwardvalue * RAD_2_DEGREE) > 0.1f) ? (gimbal_cmd_recv.yaw_omega_forwardvalue * RAD_2_DEGREE) : planned_target_speed_yaw;

        // 2. 准备 MIT 公式参数
        float mit_kp_yaw = 0.5f; // 需要调试
        float mit_kd_yaw = 0.01f; // 需要调试
        
        // 3. 计算位置误差 (最短路径)
        float pos_error_yaw = yaw_target_deg - yaw_motor->motor_controller.angle_PID.Measure;
        if(pos_error_yaw > 180.0f) pos_error_yaw -= 360.0f;
        if(pos_error_yaw < -180.0f) pos_error_yaw += 360.0f;
        
        // 注意 IMU 反馈极性可能与电机相反，确保减去的是同向真实角速度
        // 由于 yaw_gy_feedforward 等于 -Gyro[2]，你可以根据实际情况调整符号
        float speed_error_yaw = target_speed_yaw - (gimba_IMU_data->Gyro[2] * RAD_2_DEGREE); 
        
        // 4. 手动计算力矩
        float mit_torque_cmd_yaw = (mit_kp_yaw * pos_error_yaw) + (mit_kd_yaw * speed_error_yaw) + yaw_torque_feedforward;

        // 5. 输出给 RS 电机 (确保外环是开环/力矩模式)
        RSMotorSetRef(yaw_motor, mit_torque_cmd_yaw);
    }

    // ==========================================================
    // 下Pitch (连杆二) 运动学限位保护与 MIT 控制执行
    // ==========================================================
    if (pitch_down_enable_mit)
    {
        // 1. 限位保护
        if(motor1_target_deg > pitch_down_motor->pos_limit_max) motor1_target_deg = pitch_down_motor->pos_limit_max;
        if(motor1_target_deg < pitch_down_motor->pos_limit_min) motor1_target_deg = pitch_down_motor->pos_limit_min;

        // 2. 速度规划器
        static float last_motor1_target_deg = 0.0f;
        static float planned_target_speed_m1 = 0.0f;
        float raw_target_speed_m1 = (motor1_target_deg - last_motor1_target_deg) * 500.0f;
        last_motor1_target_deg = motor1_target_deg;
        planned_target_speed_m1 = 0.05f * raw_target_speed_m1 + 0.95f * planned_target_speed_m1;

        // 下Pitch主要是展开收纳，一般没有视觉前馈速度
        float target_speed_m1 = planned_target_speed_m1;

        // 3. 计算力矩
        float mit_kp_m1 = 0.5f; // 需要调试
        float mit_kd_m1 = 0.01f; // 需要调试
        float mit_torque_cmd_m1 = calculate_mit_torque(
            pitch_down_motor->measure.position, motor1_target_deg,
            pitch_down_motor->measure.speed_aps, target_speed_m1,
            mit_kp_m1, mit_kd_m1, pitch_down_gravity_feedforward
        );

        // 4. 输出
        DMMotorSetRef(pitch_down_motor, mit_torque_cmd_m1);
    }

    // ==========================================================\n"""

# 把这些加在 pitch_up_enable_mit 代码块之后
content = content.replace("    // 1. 获取传感器原始数据", mit_block + "    // 1. 获取传感器原始数据")

with open(file_path, "w", encoding="utf-8") as f:
    f.write(content)
print("Modified completely")
