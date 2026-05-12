// ==================== 头文件包含 ====================
// app
#include "robot_def.h"
#include "robot_cmd.h"
#include "vision.h"
// module
#include "remote_control.h"
#include "ins_task.h"
#include "master_process.h"
#include "message_center.h"
#include "general_def.h"
#include "dji_motor.h"
#include "bmi088.h"
#include "referee_protocol.h"
#include "referee_task.h"
#include "imageRoad.h"
// bsp
#include "bsp_dwt.h"
#include "bsp_log.h"

#include <stdio.h>
#include <stdlib.h>
#include <time.h>

// ==================== 宏定义 ====================
// 过洞模式退出时的pitch预置角
#define PITCH_PRESET_REF_CMD 0.0f                                          // 退出过洞时的pitch_ref预置角
#define PITCH_PRESET_DOWN_CMD (PITCH_CALIB_DEPLOY_PITCH_DOWN_FEEDBACK_DEG) // 退出过洞时的pitch_down_ref预置角

// 视觉相关参数
#define VISION_SHOOT_HOLD_TICKS 50          // 视觉触发后发射保持时长（RobotCMDTask约500Hz，50tick约100ms）
#define VISION_DEFAULT_BULLET_SPEED 22.4f   // 视觉默认弹速(m/s)
#define VISION_MIN_VALID_BULLET_SPEED 13.0f // 视觉最小有效弹速(m/s)
#define VISION_DEFAULT_SHOOT_RATE 6.0f      // 视觉默认射频(Hz)

// ==================== 参考轨迹整形层参数 ====================
// 参考轨迹整形层：对yaw_ref/pitch_ref进行限速、限加速度和平滑处理
#define CMD_REF_DT 0.002f            // 控制周期(s)，对应500Hz
#define REF_POS_LOCK_ERR_DEG 0.05f   // 位置锁定误差阈值(度)
#define REF_VEL_LOCKERR_DEG_S 0.5f   // 速度锁定误差阈值(度/s)
#define REF_ACC_BLEND_RATIO 0.7f     // 加速度混合比例
#define REF_POS_CORR_GAIN 20.0f      // 位置校正增益
#define REF_POS_CORR_RATIO 0.5f      // 位置校正比例
#define REF_VEL_INPUT_THRESHOLD 0.5f // 速度输入阈值(度/s)
#define REF_ACC_INPUT_THRESHOLD 1.0f // 加速度输入阈值(度/s^2)

// ==================== 手动控制速度参数 ====================
// 手动/图传模式下直接用"速度型参考"驱动ref_dot，再由整形层生成连续轨迹
// 当前策略：手动模式保持"保守导数 + 较高位置参考速度"，用更大的参考速度改善手感
#define RC_YAW_REF_VEL_PER_COUNT_DEG_S 0.26f                        // 遥控器yaw速度系数(度/s/count)
#define RC_PITCH_REF_VEL_PER_COUNT_DEG_S 0.16f                      // 遥控器pitch速度系数(度/s/count)
#define IMAGEROAD_RC_YAW_REF_VEL_PER_COUNT_DEG_S 0.26f              // 图传遥控器yaw速度系数(度/s/count)
#define IMAGEROAD_RC_PITCH_REF_VEL_PER_COUNT_DEG_S 0.16f            // 图传遥控器pitch速度系数(度/s/count)
#define IMAGE_MOUSE_YAW_REF_VEL_PER_COUNT_DEG_S (900.0f / 660.0f)   // 图传鼠标yaw速度系数(度/s/count)
#define IMAGE_MOUSE_PITCH_REF_VEL_PER_COUNT_DEG_S (460.0f / 660.0f) // 图传鼠标pitch速度系数(度/s/count)
#define RC_MOUSE_YAW_REF_VEL_PER_COUNT_DEG_S (500.0f / 660.0f)      // 遥控器鼠标yaw速度系数(度/s/count)
#define RC_MOUSE_PITCH_REF_VEL_PER_COUNT_DEG_S (260.0f / 660.0f)    // 遥控器鼠标pitch速度系数(度/s/count)
#define RC_YAW_INPUT_DIR (-1.0f)                                    // 遥控器yaw输入方向取反

// ==================== 图传遥控器拨轮阈值 ====================
#define IMAGEROAD_RC_FRICTION_WHEEL_THRESHOLD 300 // 拨轮开启摩擦轮阈值
#define IMAGEROAD_RC_LOAD_WHEEL_THRESHOLD 600     // 拨轮开启拨盘阈值

// ==================== 过洞模式参数 ====================
#define HOLE_PASSING_YAW_REF_VEL_PER_COUNT_DEG_S 0.36f // 过洞模式yaw速度系数(度/s/count)
#define HOLE_PITCH_DOWN_RETRACT_VEL_DEG_S 150.0f       // pitch_down收缩速度(度/s)
#define HOLE_PITCH_DOWN_REDEPLOY_VEL_DEG_S 150.0f      // pitch_down展开速度(度/s)
#define HOLE_PITCH_DOWN_REDEPLOY_MIN_VEL_DEG_S 25.0f   // pitch_down最小展开速度(度/s)
#define HOLE_PITCH_DOWN_REDEPLOY_DECEL_BAND_DEG 20.0f  // pitch_down减速带宽度(度)
#define HOLE_PITCH_DISABLE_RATIO 0.5f                  // pitch失能比例
#define HOLE_PITCH_REDEPLOY_READY_ERR_DEG 1.0f         // pitch展开就绪误差(度)
#define HOLE_PITCH_REF_READY_ERR_DEG 1.0f              // pitch参考就绪误差(度)

// ==================== 双板通信相关 ====================
/* cmd应用包含的模块实例指针和交互信息存储*/
#ifdef GIMBAL_BOARD // 对双板的兼容,条件编译
#include "can_comm.h"
static CANCommInstance *cmd_can_comm; // 双板通信实例
#endif
#ifdef ONE_BOARD
static Publisher_t *chassis_cmd_pub;   // 底盘控制消息发布者
static Subscriber_t *chassis_feed_sub; // 底盘反馈信息订阅者
#endif                                 // ONE_BOARD

// ==================== 底盘数据 ====================
static Chassis_Ctrl_Cmd_s chassis_cmd_send;      // 发送给底盘应用的控制信息，包括控制命令和UI绘制相关
static Chassis_Upload_Data_s chassis_fetch_data; // 从底盘应用接收的反馈信息，包括底盘功率、枪口热量、运动状态等

// ==================== 遥控器和视觉数据 ====================
RC_ctrl_t *rc_data;                        // 遥控器数据指针，初始化时返回
static Vision_Recv_s *vision_recv_data;    // 视觉接收数据指针，初始化时返回
static ImageRoad_RC_t *imageRoad_rc;       // 图传链路数据指针
static uint8_t imageRC_Scan(uint8_t mode); // 图传遥控器按键扫描函数声明
static uint8_t imageRC_key[4] = {0};       // 图传遥控器按键状态数组：[0]当前扫描结果，[1]暂停开关，[2]扳机/急停，[3]复位触发

// ==================== 图传掉线保持状态 ====================
// 图传掉线时保持最后一次有效状态，避免使用陈旧数据
static gimbal_mode_e image_mode0_hold_gimbal_mode = GIMBAL_ZERO_FORCE;            // 保持的云台模式
static chassis_mode_e image_mode0_hold_chassis_mode = CHASSIS_ZERO_FORCE;         // 保持的底盘模式
static hole_passing_mode_e image_mode0_hold_hole_passing_mode = HOLE_PASSING_OFF; // 保持的过洞模式
static uint8_t image_mode0_hold_pitch_control_enabled = 1;                        // 保持的pitch控制使能状态
static uint8_t image_mode0_hold_vision_enabled = 0;                               // 保持的视觉使能状态
static uint8_t image_hold_state_valid = 0;                                        // 保持状态是否有效标志
static uint8_t image_vision_toggle_enabled = 0;                                   // 视觉开关状态
/**
 * @brief 图传遥控器按键扫描函数
 * @param mode 1:支持连按(一直按下持续触发)  0:不支持连按(按下一次只触发一次)
 * @return 按键编号：1-pause, 2-trigger, 3-fn_l, 4-fn_r, 0-无按键按下
 */
uint8_t imageRC_Scan(uint8_t mode)
{
    static uint8_t key_up = 1; // 按键松开标志
    if (mode)
        key_up = 1; // 支持连按
    if (key_up && (imageRoad_rc[TEMP].rc.pause || imageRoad_rc[TEMP].rc.trigger || imageRoad_rc[TEMP].rc.fn_l || imageRoad_rc[TEMP].rc.fn_r))
    {
        key_up = 0;
        if (imageRoad_rc[TEMP].rc.pause)
            return 1;
        else if (imageRoad_rc[TEMP].rc.trigger)
            return 2;
        else if (imageRoad_rc[TEMP].rc.fn_l)
            return 3;
        else if (imageRoad_rc[TEMP].rc.fn_r)
            return 4;
    }
    else if (!imageRoad_rc[TEMP].rc.pause && !imageRoad_rc[TEMP].rc.trigger && !imageRoad_rc[TEMP].rc.fn_l && !imageRoad_rc[TEMP].rc.fn_r)
        key_up = 1;
    return 0; // 无按键按下
}

// ==================== 裁判系统数据 ====================
static referee_info_t *referee_data;       // 用于获取裁判系统的数据
static Referee_Interactive_info_t ui_data; // UI交互数据

// ==================== 参考轨迹整形状态结构体 ====================
/**
 * @brief 参考轨迹整形状态结构体
 * 用于存储yaw/pitch参考轨迹的位置、速度、加速度状态
 */
typedef struct
{
    float pos_deg;       // 位置(度)
    float vel_deg_s;     // 速度(度/s)
    float acc_deg_s2;    // 加速度(度/s^2)
    uint8_t initialized; // 是否已初始化
} RefShapeState_s;

// ==================== 云台和射击控制相关 ====================
static Publisher_t *gimbal_cmd_pub;            // 云台控制消息发布者
static Subscriber_t *gimbal_feed_sub;          // 云台反馈信息订阅者
static Gimbal_Ctrl_Cmd_s gimbal_cmd_send;      // 传递给云台的控制信息
static Gimbal_Upload_Data_s gimbal_fetch_data; // 从云台获取的反馈信息
static Publisher_t *shoot_cmd_pub;             // 发射控制消息发布者
static Subscriber_t *shoot_feed_sub;           // 发射反馈信息订阅者
static Shoot_Ctrl_Cmd_s shoot_cmd_send;        // 传递给发射的控制信息
static Shoot_Upload_Data_s shoot_fetch_data;   // 从发射获取的反馈信息
static Work_Mode_e vision_send_mode;           // 视觉发送模式
static RefShapeState_s yaw_ref_shape_state;    // yaw参考轨迹整形状态
static RefShapeState_s pitch_ref_shape_state;  // pitch参考轨迹整形状态
static uint8_t gimbal_ref_seeded;              // 云台参考值是否已初始化标志

// ==================== Static函数声明 ====================
static float clamp(float value, float min, float max);                      // 限幅函数
static float GetPitchRefCmdMin(void);                                       // 获取pitch参考值下限
static float GetPitchRefCmdMax(void);                                       // 获取pitch参考值上限
static float EstimatePitchRefFromFeedback(void);                            // 从反馈估计pitch参考值
static void ZeroGimbalReferenceDerivatives(void);                           // 清零云台参考导数
static void ZeroPitchReferenceDerivatives(void);                            // 清零pitch参考导数
static void SeedGimbalReferencesFromFeedbackIfNeeded(void);                 // 按需从反馈初始化云台参考值
static void InvalidateGimbalReferenceSeed(void);                            // 使云台参考值初始化标志失效
static float align_yaw_to_same_turn(float target_yaw, float ref_yaw_total); // 对齐yaw到同一圈
static void BeginManualGimbalRefUpdate(void);                               // 开始手动云台参考更新
static void SetVisionGimbalDerivativeMode(void);                            // 设置视觉云台导数模式
static void SetConservativeManualDerivativeMode(void);                      // 设置保守手动导数模式

static void ShapeReferenceAxis(RefShapeState_s *state, float raw_pos_deg, float raw_vel_rad_s, float raw_acc_rad_s2,
                               float max_vel_deg_s, float max_acc_deg_s2);                                                      // 参考轴整形
static void ApplyGimbalReferenceShaping(void);                                                                                  // 应用云台参考整形
static float StepTowards(float current, float target, float max_step);                                                          // 步进函数
static float StepTowardsWithDecel(float current, float target, float max_vel_deg_s, float min_vel_deg_s, float decel_band_deg); // 带减速的步进函数
static void HandleHolePassingControl(void);                                                                                     // 处理过洞控制
static void ResetHolePassingControlState(void);                                                                                 // 复位过洞控制状态
static void InitializeHolePassingEntry(void);                                                                                   // 初始化过洞进入
static void InitializeHolePassingExit(void);                                                                                    // 初始化过洞退出
static uint8_t HolePassingRedeployReady(void);                                                                                  // 过洞展开就绪检测
static uint8_t ImageRoadMode0HoldActive(void);                                                                                  // 图传模式0保持激活检测
static uint8_t ApplyImageRoadVisionToggleState(uint8_t enabled);                                                                // 应用图传视觉开关状态
static void ApplyImageRoadHeldReference(uint8_t vision_enabled);                                                                // 应用图传保持参考
static void ApplyImageRoadSafeDisable(void);                                                                                    // 图传安全失能
static void SetVisionFrictionReady(void);                                                                                       // 设置视觉摩擦轮就绪

/* 参考整形层说明:
 * - yaw_ref* 以世界系yaw为原始输入
 * - pitch_ref* 以相对云台基座的pitch为原始输入
 * - 对视觉/手动输入统一做限速限加速度和平滑处理,再发给gimbal控制层
 * - 非视觉模式会主动清零 ref_dot/ref_ddot,避免继承上一帧视觉导数造成切换突变
 */

// ==================== 手动模式导数控制 ====================
static uint8_t gimbal_manual_direct_ref_derivatives; // 手动模式下是否使用直接导数标志，1=使用激进导数，0=使用保守导数

// ==================== 过洞控制状态枚举 ====================
/**
 * @brief 过洞控制状态枚举
 * 定义过洞过程中的各个阶段状态
 */
typedef enum
{
    HOLE_CTRL_IDLE = 0,            // 空闲状态
    HOLE_CTRL_WAIT_FOLLOW,         // 等待跟随完成
    HOLE_CTRL_RETRACT_KEEP_LEVEL,  // 收缩pitch_down并保持水平
    HOLE_CTRL_PITCH_DISABLED_HOLD, // pitch失能保持状态
    HOLE_CTRL_EXIT_REDEPLOY,       // 退出过洞，重新展开pitch_down
} HolePassingCtrlState_e;

// ==================== 过洞控制状态变量 ====================
static HolePassingCtrlState_e hole_ctrl_state = HOLE_CTRL_IDLE;       // 当前过洞控制状态
static hole_passing_mode_e hole_passing_mode_last = HOLE_PASSING_OFF; // 上一帧过洞模式
static float hole_entry_pitch_down_angle_deg = 0.0f;                  // 进入过洞时的pitch_down角度
static float hole_entry_pitch_ref_deg = 0.0f;                         // 进入过洞时的pitch参考角度
static float hole_pitch_disable_threshold_deg = 0.0f;                 // pitch失能阈值角度

// ==================== 导数模式设置函数 ====================
/**
 * @brief 设置视觉云台导数模式（激进模式）
 *        视觉模式下直接使用视觉提供的导数，响应更快
 */
static void SetVisionGimbalDerivativeMode(void)
{
    gimbal_manual_direct_ref_derivatives = 1;
    gimbal_cmd_send.manual_direct_ref_derivatives = 1; // 改为允许直接使用视觉ref导数/加速度前馈
}

/**
 * @brief 设置保守手动导数模式
 *        手动模式下使用保守导数，避免过冲和震荡
 */
static void SetConservativeManualDerivativeMode(void)
{
    gimbal_manual_direct_ref_derivatives = 0;
    gimbal_cmd_send.manual_direct_ref_derivatives = 0; // 改为手动保守导数模式
}

// ==================== Pitch参考值边界函数 ====================
/**
 * @brief 获取pitch参考值下限
 * @return pitch参考值下限(度)
 */
static float GetPitchRefCmdMin(void)
{
    return PITCH_REF_CMD_LIMIT_LOWER_DEG;
}

/**
 * @brief 获取pitch参考值上限
 * @return pitch参考值上限(度)
 */
static float GetPitchRefCmdMax(void)
{
    return PITCH_REF_CMD_LIMIT_UPPER_DEG;
}

/**
 * @brief 从反馈数据估计pitch参考值
 *        将当前pitch角度限幅在有效范围内
 * @return 估计的pitch参考值(度)
 */
static float EstimatePitchRefFromFeedback(void)
{
    return clamp(gimbal_fetch_data.pitch_base_relative_angle,
                 GetPitchRefCmdMin(), GetPitchRefCmdMax());
}

// ==================== 参考导数清零函数 ====================
/**
 * @brief 清零云台所有参考导数
 *        将yaw和pitch的速度和加速度导数清零
 */
static void ZeroGimbalReferenceDerivatives(void)
{
    gimbal_cmd_send.yaw_ref_dot = 0.0f;    // 改为yaw目标角速度0
    gimbal_cmd_send.pitch_ref_dot = 0.0f;  // 改为pitch目标角速度0
    gimbal_cmd_send.yaw_ref_ddot = 0.0f;   // 改为yaw目标角加速度0
    gimbal_cmd_send.pitch_ref_ddot = 0.0f; // 改为pitch目标角加速度0
}

/**
 * @brief 清零pitch参考导数
 *        仅清零pitch的速度和加速度导数
 */
static void ZeroPitchReferenceDerivatives(void)
{
    gimbal_cmd_send.pitch_ref_dot = 0.0f;  // 改为pitch目标角速度0
    gimbal_cmd_send.pitch_ref_ddot = 0.0f; // 改为pitch目标角加速度0
}

// ==================== 云台参考值初始化函数 ====================
/**
 * @brief 按需从反馈数据初始化云台参考值
 *        如果参考值尚未初始化，则从当前反馈数据初始化yaw、pitch、pitch_down参考值
 */
static void SeedGimbalReferencesFromFeedbackIfNeeded(void)
{
    if (gimbal_ref_seeded)
        return;

    gimbal_cmd_send.yaw_ref = gimbal_fetch_data.gimbal_imu_data.YawTotalAngle;                              // 改为当前反馈yaw总角度
    gimbal_cmd_send.pitch_ref = EstimatePitchRefFromFeedback();                                             // 改为当前反馈估计pitch角度
    gimbal_cmd_send.pitch_down_ref = gimbal_fetch_data.pitch_down_angle;                                    // 改为当前反馈下pitch角度
    gimbal_cmd_send.pitch_base_relative_zero_offset_deg = PITCH_BASE_RELATIVE_ZERO_OFFSET_CALIB_RESULT_DEG; // 改为pitch基座相对零偏标定值
    ZeroGimbalReferenceDerivatives();
    gimbal_ref_seeded = 1;
}

/**
 * @brief 使云台参考值初始化标志失效
 *        用于急停、翻车等需要重新初始化参考值的场景
 */
static void InvalidateGimbalReferenceSeed(void)
{
    gimbal_ref_seeded = 0;
    yaw_ref_shape_state.initialized = 0;
    pitch_ref_shape_state.initialized = 0;
}

/**
 * @brief 开始手动云台参考更新
 *        确保参考值已初始化后再进行手动控制
 */
static void BeginManualGimbalRefUpdate(void)
{
    SeedGimbalReferencesFromFeedbackIfNeeded();
}

// ==================== 手动云台速度控制函数 ====================
/**
 * @brief 应用手动云台速度控制
 *        根据给定的yaw和pitch速度更新参考值
 * @param yaw_vel_deg_s yaw角速度(度/s)
 * @param pitch_vel_deg_s pitch角速度(度/s)
 */
static void ApplyManualGimbalVelocity(float yaw_vel_deg_s, float pitch_vel_deg_s)
{
    SetConservativeManualDerivativeMode();
    BeginManualGimbalRefUpdate();
    gimbal_cmd_send.yaw_ref_dot = yaw_vel_deg_s * DEGREE_2_RAD;     // 改为手动yaw速度换算的rad/s
    gimbal_cmd_send.pitch_ref_dot = pitch_vel_deg_s * DEGREE_2_RAD; // 改为手动pitch速度换算的rad/s
    gimbal_cmd_send.yaw_ref_ddot = 0.0f;                            // 改为yaw目标角加速度0
    gimbal_cmd_send.pitch_ref_ddot = 0.0f;                          // 改为pitch目标角加速度0
    gimbal_cmd_send.yaw_ref += yaw_vel_deg_s * CMD_REF_DT;          // 按手动yaw速度积分增量更新
    gimbal_cmd_send.pitch_ref += pitch_vel_deg_s * CMD_REF_DT;      // 按手动pitch速度积分增量更新
}

/**
 * @brief 应用仅yaw的手动速度控制
 * @param yaw_vel_deg_s yaw角速度(度/s)
 */
static void ApplyManualYawOnlyVelocity(float yaw_vel_deg_s)
{
    ApplyManualGimbalVelocity(yaw_vel_deg_s, 0.0f);
}

/**
 * @brief 从遥控器输入应用云台速度控制
 * @param yaw_input 遥控器yaw输入值
 * @param pitch_input 遥控器pitch输入值
 */
static void ApplyManualGimbalVelocityFromRc(int16_t yaw_input, int16_t pitch_input)
{
    ApplyManualGimbalVelocity(RC_YAW_INPUT_DIR * yaw_input * RC_YAW_REF_VEL_PER_COUNT_DEG_S,
                              pitch_input * RC_PITCH_REF_VEL_PER_COUNT_DEG_S);
}

/**
 * @brief 从图传遥控器输入应用云台速度控制
 * @param yaw_input 图传遥控器yaw输入值
 * @param pitch_input 图传遥控器pitch输入值
 */
static void ApplyManualGimbalVelocityFromImageRoadRc(int16_t yaw_input, int16_t pitch_input)
{
    ApplyManualGimbalVelocity(RC_YAW_INPUT_DIR * yaw_input * IMAGEROAD_RC_YAW_REF_VEL_PER_COUNT_DEG_S,
                              pitch_input * IMAGEROAD_RC_PITCH_REF_VEL_PER_COUNT_DEG_S);
}

/**
 * @brief 从图传鼠标输入应用云台速度控制
 * @param yaw_input 图传鼠标yaw输入值
 * @param pitch_input 图传鼠标pitch输入值
 */
static void ApplyManualGimbalVelocityFromImageMouse(int16_t yaw_input, int16_t pitch_input)
{
    ApplyManualGimbalVelocity(-yaw_input * IMAGE_MOUSE_YAW_REF_VEL_PER_COUNT_DEG_S,
                              pitch_input * IMAGE_MOUSE_PITCH_REF_VEL_PER_COUNT_DEG_S);
}

/**
 * @brief 从遥控器鼠标输入应用云台速度控制
 * @param yaw_input 遥控器鼠标yaw输入值
 * @param pitch_input 遥控器鼠标pitch输入值
 */
static void ApplyManualGimbalVelocityFromRcMouse(int16_t yaw_input, int16_t pitch_input)
{
    ApplyManualGimbalVelocity(yaw_input * RC_MOUSE_YAW_REF_VEL_PER_COUNT_DEG_S,
                              pitch_input * RC_MOUSE_PITCH_REF_VEL_PER_COUNT_DEG_S);
}

/**
 * @brief 从遥控器输入应用过洞模式yaw速度控制
 * @param yaw_input 遥控器yaw输入值
 */
static void ApplyManualHolePassingYawVelocity(int16_t yaw_input)
{
    ApplyManualYawOnlyVelocity(RC_YAW_INPUT_DIR * yaw_input * HOLE_PASSING_YAW_REF_VEL_PER_COUNT_DEG_S);
}

// ==================== 步进函数 ====================
/**
 * @brief 步进函数，将当前值向目标值移动一步
 * @param current 当前值
 * @param target 目标值
 * @param max_step 最大步长
 * @return 移动后的值
 */
/**
 * @brief 步进函数，将当前值向目标值移动一步
 * @param current 当前值
 * @param target 目标值
 * @param max_step 最大步长
 * @return 移动后的值
 */
static float StepTowards(float current, float target, float max_step)
{
    float delta = target - current;

    if (delta > max_step)
        return current + max_step;
    if (delta < -max_step)
        return current - max_step;
    return target;
}

/**
 * @brief 带减速的步进函数
 *        当接近目标时自动减速，避免过冲
 * @param current 当前值
 * @param target 目标值
 * @param max_vel_deg_s 最大速度(度/s)
 * @param min_vel_deg_s 最小速度(度/s)
 * @param decel_band_deg 减速带宽度(度)
 * @return 移动后的值
 */
static float StepTowardsWithDecel(float current, float target, float max_vel_deg_s, float min_vel_deg_s, float decel_band_deg)
{
    float delta = target - current;
    float distance = fabsf(delta);
    float max_step = max_vel_deg_s * CMD_REF_DT;
    float min_step = clamp(min_vel_deg_s * CMD_REF_DT, 0.0f, max_step);
    float allowed_step = max_step;

    if (decel_band_deg > 0.0f && distance < decel_band_deg)
    {
        float blend = clamp(distance / decel_band_deg, 0.0f, 1.0f);
        allowed_step = min_step + (max_step - min_step) * blend;
    }

    allowed_step = clamp(allowed_step, min_step, max_step);
    if (distance <= allowed_step)
        return target;

    return current + (delta > 0.0f ? allowed_step : -allowed_step);
}

// ==================== 过洞控制函数 ====================
/**
 * @brief 复位过洞控制状态
 *        将过洞状态机重置为初始状态
 */
static void ResetHolePassingControlState(void)
{
    hole_ctrl_state = HOLE_CTRL_IDLE;
    hole_passing_mode_last = HOLE_PASSING_OFF;
    hole_entry_pitch_down_angle_deg = 0.0f;
    hole_entry_pitch_ref_deg = 0.0f;
    hole_pitch_disable_threshold_deg = 0.0f;
    gimbal_cmd_send.pitch_control_enabled = 1; // 改为使能pitch控制
}

/**
 * @brief 初始化过洞进入状态
 *        记录进入过洞时的pitch角度，设置初始状态
 */
static void InitializeHolePassingEntry(void)
{
    SeedGimbalReferencesFromFeedbackIfNeeded();
    ZeroGimbalReferenceDerivatives();
    hole_ctrl_state = HOLE_CTRL_WAIT_FOLLOW;
    hole_entry_pitch_down_angle_deg = gimbal_fetch_data.pitch_down_angle;
    hole_entry_pitch_ref_deg = gimbal_cmd_send.pitch_ref;
    hole_pitch_disable_threshold_deg = hole_entry_pitch_down_angle_deg * HOLE_PITCH_DISABLE_RATIO;
    gimbal_cmd_send.pitch_control_enabled = 1;                        // 改为使能pitch控制
    gimbal_cmd_send.pitch_ref = hole_entry_pitch_ref_deg;             // 改为过洞进入时记录的pitch角度
    gimbal_cmd_send.pitch_down_ref = hole_entry_pitch_down_angle_deg; // 改为过洞进入时记录的下pitch角度
    ZeroPitchReferenceDerivatives();
}

/**
 * @brief 初始化过洞退出状态
 *        准备退出过洞，重新展开pitch_down
 */
static void InitializeHolePassingExit(void)
{
    InvalidateGimbalReferenceSeed();
    SeedGimbalReferencesFromFeedbackIfNeeded();
    ZeroGimbalReferenceDerivatives();
    hole_ctrl_state = HOLE_CTRL_EXIT_REDEPLOY;
    gimbal_cmd_send.pitch_control_enabled = 1; // 改为使能pitch控制
}

/**
 * @brief 检测过洞展开是否就绪
 *        判断pitch_down和pitch_ref是否到达预置位置
 * @return 1-就绪  0-未就绪
 */
static uint8_t HolePassingRedeployReady(void)
{
    return fabsf(gimbal_fetch_data.pitch_down_angle - PITCH_PRESET_DOWN_CMD) <= HOLE_PITCH_REDEPLOY_READY_ERR_DEG && fabsf(gimbal_fetch_data.pitch_base_relative_angle - PITCH_PRESET_REF_CMD) <= HOLE_PITCH_REF_READY_ERR_DEG;
}

/**
 * @brief 检测图传模式0保持是否激活
 *        当图传在线且mode_sw为0，或图传离线但有有效保持状态时返回真
 * @return 1-激活  0-未激活
 */
static uint8_t ImageRoadMode0HoldActive(void)
{
    return (ImageRoadIsOnline() && imageRoad_rc[TEMP].rc.mode_sw == 0) || (!ImageRoadIsOnline() && image_hold_state_valid);
}

/**
 * @brief 处理过洞控制状态机
 *        根据过洞模式和当前状态执行相应的pitch控制逻辑
 *        状态流转：IDLE -> WAIT_FOLLOW -> RETRACT_KEEP_LEVEL -> PITCH_DISABLED_HOLD -> EXIT_REDEPLOY -> IDLE
 */
static void HandleHolePassingControl(void)
{
    if (gimbal_cmd_send.gimbal_mode == GIMBAL_ZERO_FORCE)
    {
        ResetHolePassingControlState();
        return;
    }

    if (ImageRoadMode0HoldActive())
    {
        // 图传水平开关拨到 0 时，保持拨到 0 前的 pitch 机构状态：
        // 已伸展则继续保持伸展，已失能则继续保持失能，不在这里强制收缩/复位。
        return;
    }

    if (gimbal_cmd_send.hole_passing_mode != hole_passing_mode_last)
    {
        if (gimbal_cmd_send.hole_passing_mode == HOLE_PASSING_ON)
        {
            InitializeHolePassingEntry();
        }
        else
        {
            InitializeHolePassingExit();
        }
        hole_passing_mode_last = gimbal_cmd_send.hole_passing_mode;
    }

    if (gimbal_cmd_send.hole_passing_mode == HOLE_PASSING_ON)
    {
        switch (hole_ctrl_state)
        {
        case HOLE_CTRL_IDLE:
            hole_ctrl_state = HOLE_CTRL_WAIT_FOLLOW;
            gimbal_cmd_send.pitch_control_enabled = 1; // 改为使能pitch控制
            break;
        case HOLE_CTRL_WAIT_FOLLOW:
            gimbal_cmd_send.pitch_control_enabled = 1;                        // 改为使能pitch控制
            gimbal_cmd_send.pitch_ref = hole_entry_pitch_ref_deg;             // 改为过洞进入时记录的pitch角度
            gimbal_cmd_send.pitch_down_ref = hole_entry_pitch_down_angle_deg; // 改为过洞进入时记录的下pitch角度
            ZeroPitchReferenceDerivatives();
            if (gimbal_cmd_send.follow_complete_flag)
            {
                hole_ctrl_state = HOLE_CTRL_RETRACT_KEEP_LEVEL;
            }
            break;
        case HOLE_CTRL_RETRACT_KEEP_LEVEL:
            gimbal_cmd_send.pitch_control_enabled = 1; // 改为使能pitch控制
            gimbal_cmd_send.pitch_ref = 0.0f;          // 改为pitch目标0度
            ZeroPitchReferenceDerivatives();
            gimbal_cmd_send.pitch_down_ref = StepTowards(gimbal_cmd_send.pitch_down_ref, 0.0f, // 改为向0度步进收缩后的下pitch目标
                                                         HOLE_PITCH_DOWN_RETRACT_VEL_DEG_S * CMD_REF_DT);

            if (gimbal_fetch_data.pitch_down_angle <= hole_pitch_disable_threshold_deg)
            {
                gimbal_cmd_send.pitch_control_enabled = 0; // 改为失能pitch控制
                ZeroPitchReferenceDerivatives();
                hole_ctrl_state = HOLE_CTRL_PITCH_DISABLED_HOLD;
            }
            break;
        case HOLE_CTRL_PITCH_DISABLED_HOLD:
            gimbal_cmd_send.pitch_control_enabled = 0; // 改为失能pitch控制
            ZeroPitchReferenceDerivatives();
            break;
        case HOLE_CTRL_EXIT_REDEPLOY:
            gimbal_cmd_send.pitch_control_enabled = 1; // 改为使能pitch控制
            gimbal_cmd_send.pitch_ref = 0.0f;          // 改为pitch目标0度
            break;
        default:
            break;
        }
        return;
    }

    switch (hole_ctrl_state)
    {
    case HOLE_CTRL_EXIT_REDEPLOY:
        gimbal_cmd_send.pitch_control_enabled = 1;                                                                   // 改为使能pitch控制
        gimbal_cmd_send.pitch_down_ref = StepTowardsWithDecel(gimbal_cmd_send.pitch_down_ref, PITCH_PRESET_DOWN_CMD, // 改为向预置展开角减速步进后的下pitch目标
                                                              HOLE_PITCH_DOWN_REDEPLOY_VEL_DEG_S,
                                                              HOLE_PITCH_DOWN_REDEPLOY_MIN_VEL_DEG_S,
                                                              HOLE_PITCH_DOWN_REDEPLOY_DECEL_BAND_DEG);
        gimbal_cmd_send.pitch_ref = PITCH_PRESET_REF_CMD; // 改为过洞退出pitch预置角
        ZeroPitchReferenceDerivatives();
        if (HolePassingRedeployReady())
        {
            hole_ctrl_state = HOLE_CTRL_IDLE;
        }
        break;
    case HOLE_CTRL_IDLE:
    case HOLE_CTRL_WAIT_FOLLOW:
    case HOLE_CTRL_RETRACT_KEEP_LEVEL:
    case HOLE_CTRL_PITCH_DISABLED_HOLD:
    default:
        gimbal_cmd_send.pitch_control_enabled = 1;              // 改为使能pitch控制
        gimbal_cmd_send.pitch_down_ref = PITCH_PRESET_DOWN_CMD; // 改为下pitch预置展开角
        hole_ctrl_state = HOLE_CTRL_IDLE;
        break;
    }
}

// ==================== 机器人状态 ====================
static Robot_Status_e robot_state; // 机器人整体工作状态

// ==================== 参考轨迹整形函数 ====================
/**
 * @brief 参考轴整形函数
 *        对原始位置、速度、加速度进行限速、限加速度和平滑处理
 * @param state 整形状态结构体指针
 * @param raw_pos_deg 原始位置(度)
 * @param raw_vel_rad_s 原始速度(rad/s)
 * @param raw_acc_rad_s2 原始加速度(rad/s^2)
 * @param max_vel_deg_s 最大速度限制(度/s)
 * @param max_acc_deg_s2 最大加速度限制(度/s^2)
 */
static void ShapeReferenceAxis(RefShapeState_s *state, float raw_pos_deg, float raw_vel_rad_s, float raw_acc_rad_s2,
                               float max_vel_deg_s, float max_acc_deg_s2)
{
    float raw_vel_deg_s = raw_vel_rad_s * RAD_2_DEGREE;
    float raw_acc_deg_s2 = raw_acc_rad_s2 * RAD_2_DEGREE;

    if (!state->initialized)
    {
        state->pos_deg = raw_pos_deg;
        state->vel_deg_s = raw_vel_deg_s;
        state->acc_deg_s2 = raw_acc_deg_s2;
        state->initialized = 1;
        return;
    }

    float pos_error_deg = raw_pos_deg - state->pos_deg;
    float pos_correction_vel_deg_s = clamp(pos_error_deg * REF_POS_CORR_GAIN,
                                           -max_vel_deg_s * REF_POS_CORR_RATIO,
                                           max_vel_deg_s * REF_POS_CORR_RATIO);
    float desired_vel_deg_s;
    if (fabsf(raw_vel_deg_s) > REF_VEL_INPUT_THRESHOLD)
    {
        desired_vel_deg_s = clamp(raw_vel_deg_s + pos_correction_vel_deg_s, -max_vel_deg_s, max_vel_deg_s);
    }
    else
    {
        desired_vel_deg_s = clamp(pos_correction_vel_deg_s, -max_vel_deg_s, max_vel_deg_s);
    }

    float desired_acc_from_vel_deg_s2 = clamp((desired_vel_deg_s - state->vel_deg_s) / CMD_REF_DT,
                                              -max_acc_deg_s2, max_acc_deg_s2);
    float desired_acc_deg_s2 = desired_acc_from_vel_deg_s2;
    if (fabsf(raw_acc_deg_s2) > REF_ACC_INPUT_THRESHOLD)
    {
        desired_acc_deg_s2 = clamp(REF_ACC_BLEND_RATIO * raw_acc_deg_s2 + (1.0f - REF_ACC_BLEND_RATIO) * desired_acc_from_vel_deg_s2,
                                   -max_acc_deg_s2, max_acc_deg_s2);
    }

    state->vel_deg_s += desired_acc_deg_s2 * CMD_REF_DT;
    state->vel_deg_s = clamp(state->vel_deg_s, -max_vel_deg_s, max_vel_deg_s);
    state->acc_deg_s2 = desired_acc_deg_s2;

    if (fabsf(pos_error_deg) < REF_POS_LOCK_ERR_DEG && fabsf(state->vel_deg_s) < REF_VEL_LOCKERR_DEG_S && fabsf(raw_vel_deg_s) < REF_VEL_LOCKERR_DEG_S)
    {
        state->pos_deg = raw_pos_deg;
        state->vel_deg_s = 0.0f;
        state->acc_deg_s2 = 0.0f;
        return;
    }

    state->pos_deg += state->vel_deg_s * CMD_REF_DT;

    if (((raw_pos_deg - state->pos_deg) * pos_error_deg) < 0.0f && fabsf(raw_vel_deg_s) < REF_VEL_INPUT_THRESHOLD)
    {
        state->pos_deg = raw_pos_deg;
        state->vel_deg_s = 0.0f;
        state->acc_deg_s2 = 0.0f;
    }
}

/**
 * @brief 应用云台参考整形
 *        对yaw_ref和pitch_ref及其导数进行统一整形处理
 *        让视觉/手动输入都变成连续参考轨迹后再发给云台控制层
 */
static void ApplyGimbalReferenceShaping(void)
{
    uint8_t bypass_direct_ref_derivatives;

    if (gimbal_cmd_send.gimbal_mode == GIMBAL_ZERO_FORCE)
    {
        InvalidateGimbalReferenceSeed();
        return;
    }

    SeedGimbalReferencesFromFeedbackIfNeeded();

    if (fabsf(gimbal_cmd_send.yaw_ref_dot) < REF_VEL_INPUT_THRESHOLD * DEGREE_2_RAD && fabsf(gimbal_cmd_send.yaw_ref_ddot) < REF_ACC_INPUT_THRESHOLD * DEGREE_2_RAD)
    {
        gimbal_cmd_send.yaw_ref = align_yaw_to_same_turn( // 改为同圈对齐后的yaw目标角度
            gimbal_cmd_send.yaw_ref,
            yaw_ref_shape_state.initialized ? yaw_ref_shape_state.pos_deg : gimbal_fetch_data.gimbal_imu_data.YawTotalAngle);
    }

    gimbal_cmd_send.pitch_ref = clamp(gimbal_cmd_send.pitch_ref, GetPitchRefCmdMin(), GetPitchRefCmdMax()); // 改为限幅后的pitch目标角度

    gimbal_cmd_send.pitch_down_ref = clamp(gimbal_cmd_send.pitch_down_ref, 0.0f, PITCH_PRESET_DOWN_CMD); // 改为限幅后的下pitch目标角度

    if (gimbal_cmd_send.gimbal_mode != GIMBAL_GYRO_MODE && gimbal_cmd_send.gimbal_mode != GIMBAL_FREE_MODE)
        ZeroGimbalReferenceDerivatives();

    bypass_direct_ref_derivatives = gimbal_cmd_send.manual_direct_ref_derivatives;

    if (!bypass_direct_ref_derivatives)
    {
        ShapeReferenceAxis(&yaw_ref_shape_state, gimbal_cmd_send.yaw_ref, gimbal_cmd_send.yaw_ref_dot, gimbal_cmd_send.yaw_ref_ddot,
                           YAW_REF_MAX_VEL_DEG_S, YAW_REF_MAX_ACC_DEG_S2);
    }
    else
    {
        yaw_ref_shape_state.pos_deg = gimbal_cmd_send.yaw_ref;
        yaw_ref_shape_state.vel_deg_s = gimbal_cmd_send.yaw_ref_dot * RAD_2_DEGREE;
        yaw_ref_shape_state.acc_deg_s2 = gimbal_cmd_send.yaw_ref_ddot * RAD_2_DEGREE;
        yaw_ref_shape_state.initialized = 1;
    }
    if (!bypass_direct_ref_derivatives)
    {
        ShapeReferenceAxis(&pitch_ref_shape_state, gimbal_cmd_send.pitch_ref, gimbal_cmd_send.pitch_ref_dot, gimbal_cmd_send.pitch_ref_ddot,
                           PITCH_REF_MAX_VEL_DEG_S, PITCH_REF_MAX_ACC_DEG_S2);
    }
    else
    {
        pitch_ref_shape_state.pos_deg = gimbal_cmd_send.pitch_ref;
        pitch_ref_shape_state.vel_deg_s = gimbal_cmd_send.pitch_ref_dot * RAD_2_DEGREE;
        pitch_ref_shape_state.acc_deg_s2 = gimbal_cmd_send.pitch_ref_ddot * RAD_2_DEGREE;
        pitch_ref_shape_state.initialized = 1;
    }

    gimbal_cmd_send.yaw_ref = yaw_ref_shape_state.pos_deg;                        // 改为整形后的yaw目标角度
    gimbal_cmd_send.yaw_ref_dot = yaw_ref_shape_state.vel_deg_s * DEGREE_2_RAD;   // 改为整形后的yaw目标角速度
    gimbal_cmd_send.yaw_ref_ddot = yaw_ref_shape_state.acc_deg_s2 * DEGREE_2_RAD; // 改为整形后的yaw目标角加速度

    gimbal_cmd_send.pitch_ref = clamp(pitch_ref_shape_state.pos_deg, GetPitchRefCmdMin(), GetPitchRefCmdMax()); // 改为整形并限幅后的pitch目标角度
    gimbal_cmd_send.pitch_ref_dot = pitch_ref_shape_state.vel_deg_s * DEGREE_2_RAD;                             // 改为整形后的pitch目标角速度
    gimbal_cmd_send.pitch_ref_ddot = pitch_ref_shape_state.acc_deg_s2 * DEGREE_2_RAD;                           // 改为整形后的pitch目标角加速度
}

// ==================== 视觉PID参数 ====================
// 视觉控制时使用的yaw轴PID参数
PIDInstance Vision_PID_yaw = {
    .Kp = 6,   // 比例系数
    .Ki = 0.1, // 积分系数
    .Kd = 0,   // 微分系数
    .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
    .IntegralLimit = 0.8, // 积分限幅
    .MaxOut = 1.5,        // 最大输出
    .DeadBand = 0.0001,   // 死区
};

// 视觉控制时使用的pitch轴PID参数
PIDInstance Vision_PID_pitch = {
    .Kp = 1,     // 比例系数
    .Ki = 0.001, // 积分系数
    .Kd = 0,     // 微分系数
    .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
    .IntegralLimit = 0.8, // 积分限幅
    .MaxOut = 1.5,        // 最大输出
    .DeadBand = 0.0001,   // 死区
};

// ==================== 工具函数 ====================
/**
 * @brief 限幅函数
 *        将值限制在[min, max]范围内
 * @param value 输入值
 * @param min 最小值
 * @param max 最大值
 * @return 限幅后的值
 */
static float clamp(float value, float min, float max)
{
    if (value > max)
        return max;
    if (value < min)
        return min;
    return value;
}

/**
 * @brief 对齐yaw到同一圈
 *        将目标yaw角度调整到与参考yaw角度在同一圈，避免跨越多圈
 * @param target_yaw 目标yaw角度(度)
 * @param ref_yaw_total 参考yaw总角度(度)
 * @return 对齐后的目标yaw角度(度)
 */
static float align_yaw_to_same_turn(float target_yaw, float ref_yaw_total)
{
    while ((target_yaw - ref_yaw_total) > 180.0f)
    {
        target_yaw -= 360.0f;
    }
    while ((target_yaw - ref_yaw_total) < -180.0f)
    {
        target_yaw += 360.0f;
    }
    return target_yaw;
}

// ==================== IMU数据 ====================
BMI088Instance *bmi088_test; // 云台IMU实例
BMI088_Data_t bmi088_data;   // 云台IMU数据

// ==================== 初始化函数 ====================
/**
 * @brief 机器人命令应用初始化
 *        初始化遥控器、视觉、图传链路、消息发布/订阅等
 */
void RobotCMDInit()
{

    // usart1为4pin接口，usart6为3pin接口
    rc_data = RemoteControlInit(&huart3);      // 修改为对应串口,注意如果是自研板dbus协议串口需选用添加了反相器的那个 100000bps
    vision_recv_data = VisionInit(NULL);       // 视觉通信串口  因为是虚拟串口故传入NULL,波特率在视觉模块内部设置
    imageRoad_rc = ImageRoadTaskInit(&huart1); // 图传链路初始化 921600bps
    // referee_data = UITaskInit(&huart6,&ui_data); // 裁判系统初始化,会同时初始化UI

    gimbal_cmd_pub = PubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
    gimbal_feed_sub = SubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    shoot_cmd_pub = PubRegister("shoot_cmd", sizeof(Shoot_Ctrl_Cmd_s));
    shoot_feed_sub = SubRegister("shoot_feed", sizeof(Shoot_Upload_Data_s));

#ifdef ONE_BOARD // 双板兼容
    chassis_cmd_pub = PubRegister("chassis_cmd", sizeof(Chassis_Ctrl_Cmd_s));
    chassis_feed_sub = SubRegister("chassis_feed", sizeof(Chassis_Upload_Data_s));
#endif // ONE_BOARD
#ifdef GIMBAL_BOARD
    CANComm_Init_Config_s comm_conf = {
        .can_config = {
            .can_handle = &hcan1,
            .tx_id = 0x312,
            .rx_id = 0x311,
        },
        .recv_data_len = sizeof(Chassis_Upload_Data_s),
        .send_data_len = sizeof(Chassis_Ctrl_Cmd_s),
        .daemon_count = 2, // 周期2*10ms
    };
    cmd_can_comm = CANCommInit(&comm_conf);
#endif // GIMBAL_BOARD
    // gimbal_cmd_send.pitch_down_ref = 75;
    // gimbal_cmd_send.yaw_ref = 0;
    yaw_ref_shape_state.initialized = 0;
    pitch_ref_shape_state.initialized = 0;
    gimbal_ref_seeded = 0;
    ResetHolePassingControlState();
    gimbal_cmd_send.pitch_control_enabled = 1;                                                              // 改为使能pitch控制
    gimbal_cmd_send.pitch_base_relative_zero_offset_deg = PITCH_BASE_RELATIVE_ZERO_OFFSET_CALIB_RESULT_DEG; // 改为pitch基座相对零偏标定值
    robot_state = ROBOT_READY;                                                                              // 启动时机器人进入工作模式,后续加入所有应用初始化完成之后再进入
}

// ==================== 视觉控制函数 ====================
/**
 * @brief 由视觉来控制云台
 *        根据视觉接收的目标位置控制云台yaw和pitch
 *        前提是保证键鼠以及遥控器不会影响云台数据
 * @return 1-目标有效  0-目标无效
 */
static uint8_t VisionControl()
{
    //vision_send_mode = VISION_MODE_AUTO_AIM;
    SeedGimbalReferencesFromFeedbackIfNeeded();
    SetVisionFrictionReady();

    if (!vision_recv_data->appear)
    {
        SetConservativeManualDerivativeMode();
        shoot_cmd_send.load_mode = LOAD_STOP;
        shoot_cmd_send.vision_angle_fire = 0;
        return 0;
    }

    SetVisionGimbalDerivativeMode();

    // Vision protocol units:
    // target_yaw / target_pitch_base_relative: deg.
    // v_yaw / v_pitch_base_relative: rad/s.
    // a_yaw / a_pitch_base_relative: rad/s^2.
    gimbal_cmd_send.yaw_ref = align_yaw_to_same_turn( // 改为同圈对齐后的yaw目标角度
        vision_recv_data->target_yaw,
        yaw_ref_shape_state.initialized ? yaw_ref_shape_state.pos_deg : gimbal_fetch_data.gimbal_imu_data.YawTotalAngle);
    gimbal_cmd_send.pitch_ref = clamp( // 改为限幅后的视觉pitch目标角度
        vision_recv_data->target_pitch_base_relative,
        GetPitchRefCmdMin(), GetPitchRefCmdMax());

    gimbal_cmd_send.yaw_ref_dot = vision_recv_data->v_yaw;                   // 改为视觉yaw目标角速度
    gimbal_cmd_send.pitch_ref_dot = vision_recv_data->v_pitch_base_relative; // 改为视觉pitch目标角速度

    gimbal_cmd_send.yaw_ref_ddot = vision_recv_data->a_yaw;                   // 改为视觉yaw目标角加速度
    gimbal_cmd_send.pitch_ref_ddot = vision_recv_data->a_pitch_base_relative; // 改为视觉pitch目标角加速度

    float yaw_err = align_yaw_to_same_turn(
                        vision_recv_data->target_yaw,
                        gimbal_fetch_data.gimbal_imu_data.YawTotalAngle) -
                    gimbal_fetch_data.gimbal_imu_data.YawTotalAngle;
    float pitch_err = vision_recv_data->target_pitch_base_relative - gimbal_fetch_data.pitch_base_relative_angle;
    uint8_t aim_error_allowed =
        (fabsf(yaw_err) <= fabsf(vision_recv_data->enable_yaw_diff)) &&
        (fabsf(pitch_err) <= fabsf(vision_recv_data->enable_pitch_diff));
    if (aim_error_allowed)
    {
        shoot_cmd_send.load_mode = LOAD_BURSTFIRE;
        shoot_cmd_send.shoot_rate = vision_recv_data->shoot_rate > 0 ? (float)vision_recv_data->shoot_rate : VISION_DEFAULT_SHOOT_RATE;
        shoot_cmd_send.vision_angle_fire = 1;
        ui_data.shoot_rate = (uint8_t)shoot_cmd_send.shoot_rate;
    }
    else
    {
        shoot_cmd_send.load_mode = LOAD_STOP;
        shoot_cmd_send.vision_angle_fire = 0;
    }

    return 1;
}

/**
 * @brief 应用图传视觉开关状态
 *        根据enabled参数开启或关闭视觉控制
 * @param enabled 1-开启视觉  0-关闭视觉
 * @return 视觉目标是否有效
 */
static uint8_t ApplyImageRoadVisionToggleState(uint8_t enabled)
{
    if (enabled)
    {
        uint8_t vision_target_valid = VisionControl();
        chassis_cmd_send.vision_mode = vision_target_valid ? vision_send_mode : VISION_MODE_IDLE;
        ui_data.vision_mode = vision_target_valid ? vision_send_mode : VISION_MODE_IDLE;
        return vision_target_valid;
    }
    else
    {
        chassis_cmd_send.vision_mode = VISION_MODE_IDLE;
        ui_data.vision_mode = VISION_MODE_IDLE;
        vision_send_mode = VISION_MODE_IDLE;
        return 0;
    }
}

/**
 * @brief 应用图传保持参考
 *        图传掉线或mode_sw为0时保持云台状态
 * @param vision_enabled 视觉是否使能
 */
static void ApplyImageRoadHeldReference(uint8_t vision_enabled)
{
    if (vision_enabled)
    {
        ApplyImageRoadVisionToggleState(1);
        return;
    }

    ApplyImageRoadVisionToggleState(0);
    SetConservativeManualDerivativeMode();
    ZeroGimbalReferenceDerivatives();
    gimbal_cmd_send.yaw_ref = gimbal_fetch_data.gimbal_imu_data.YawTotalAngle; // 改为当前反馈yaw总角度
    gimbal_cmd_send.pitch_ref = EstimatePitchRefFromFeedback();                // 改为当前反馈估计pitch角度
    gimbal_cmd_send.pitch_down_ref = gimbal_fetch_data.pitch_down_angle;       // 改为当前反馈下pitch角度
}

static void ApplyImageRoadSafeDisable(void)
{
    robot_state = ROBOT_STOP;
    imageRC_key[0] = 0;
    imageRC_key[1] = 0;
    imageRC_key[2] = 0;
    imageRC_key[3] = 0;
    image_vision_toggle_enabled = 0;
    image_mode0_hold_vision_enabled = 0;

    ApplyImageRoadVisionToggleState(0);
    SetConservativeManualDerivativeMode();
    ResetHolePassingControlState();
    InvalidateGimbalReferenceSeed();
    ZeroGimbalReferenceDerivatives();

    gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE;
    gimbal_cmd_send.hole_passing_mode = HOLE_PASSING_OFF;

    gimbal_cmd_send.pitch_control_enabled = 1;
    gimbal_cmd_send.yaw_ref = gimbal_fetch_data.gimbal_imu_data.YawTotalAngle;
    gimbal_cmd_send.pitch_ref = EstimatePitchRefFromFeedback();
    gimbal_cmd_send.pitch_down_ref = gimbal_fetch_data.pitch_down_angle;

    chassis_cmd_send.chassis_mode = CHASSIS_ZERO_FORCE;
    chassis_cmd_send.vx = 0.0f;
    chassis_cmd_send.vy = 0.0f;

    shoot_cmd_send.shoot_mode = SHOOT_OFF;
    shoot_cmd_send.friction_mode = FRICTION_OFF;
    shoot_cmd_send.load_mode = LOAD_STOP;
    shoot_cmd_send.friction_speed_offset = 0;
}

/**
 * @brief 设置视觉摩擦轮就绪状态
 *        开启射击模式和摩擦轮
 */
static void SetVisionFrictionReady(void)
{
    shoot_cmd_send.shoot_mode = SHOOT_ON;
    shoot_cmd_send.friction_mode = FRICTION_ON;
    ui_data.shoot_mode = SHOOT_ON;
    ui_data.friction_mode = FRICTION_ON;
}

/**
 * @brief 应用图传遥控器拨轮射击控制
 *        根据拨轮位置控制摩擦轮和拨盘
 *        拨轮>300开启摩擦轮，>600开启拨盘
 * @param vision_enabled 视觉是否使能
 */
static void ApplyImageRoadRcWheelShootControl(uint8_t vision_enabled)
{
    int16_t wheel = imageRoad_rc[TEMP].rc.wheel;
    uint8_t friction_on = vision_enabled || (wheel > IMAGEROAD_RC_FRICTION_WHEEL_THRESHOLD);
    uint8_t load_on = wheel > IMAGEROAD_RC_LOAD_WHEEL_THRESHOLD;

    if (friction_on)
    {
        shoot_cmd_send.shoot_mode = SHOOT_ON;
        shoot_cmd_send.friction_mode = FRICTION_ON;
        ui_data.shoot_mode = SHOOT_ON;
        ui_data.friction_mode = FRICTION_ON;
        shoot_cmd_send.bullet_speed = SMALL_AMU_25;
    }
    else
    {
        shoot_cmd_send.shoot_mode = SHOOT_OFF;
        shoot_cmd_send.friction_mode = FRICTION_OFF;
        ui_data.shoot_mode = SHOOT_OFF;
        ui_data.friction_mode = FRICTION_OFF;
    }

    shoot_cmd_send.load_mode = (friction_on && load_on) ? LOAD_BURSTFIRE : LOAD_STOP;
    if (shoot_cmd_send.load_mode == LOAD_BURSTFIRE)
    {
        shoot_cmd_send.shoot_rate = 6;
    }
}

/**
 * @brief 控制输入为遥控器(调试时)的模式和控制量设置
 *        根据遥控器开关和摇杆状态设置底盘和云台控制参数
 */
static void RemoteControlSet()
{
    // 控制底盘和云台运行模式,云台待添加,云台是否始终使用IMU数据?
    if (switch_is_mid(rc_data[TEMP].rc.switch_right)) // 右侧开关状态[中],底盘跟随云台
    {
        chassis_cmd_send.chassis_mode = CHASSIS_FOLLOW_GIMBAL_YAW;
        gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE; // 改为云台陀螺模式
        ui_data.chassis_mode = CHASSIS_FOLLOW_GIMBAL_YAW;
        // shoot_cmd_send.friction_mode = FRICTION_ON;
        // shoot_cmd_send.shoot_mode = SHOOT_ON;
    }
    //***************************************************************************
    //                上一个遥控器右侧拨杆上下颠倒
    //********************************************************************************
    else if (switch_is_up(rc_data[TEMP].rc.switch_right)) // 右侧开关状态[下],底盘和云台分离,底盘保持不转动
    {
        chassis_cmd_send.chassis_mode = CHASSIS_NO_FOLLOW;
        gimbal_cmd_send.gimbal_mode = GIMBAL_FREE_MODE; // 改为云台自由模式
        ui_data.chassis_mode = CHASSIS_NO_FOLLOW;
    }
    else if (switch_is_down(rc_data[TEMP].rc.switch_right)) // 右侧开关状态[上],底盘和云台分离,云台保持不转动
    {
        chassis_cmd_send.chassis_mode = CHASSIS_ROTATE;
        gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE; // 改为云台陀螺模式
        ui_data.chassis_mode = CHASSIS_ROTATE;
    }

    // 底盘参数,目前没有加入小陀螺(调试似乎暂时没有必要),系数需要调整
    chassis_cmd_send.vy = 8.0f * (float)rc_data[TEMP].rc.rocker_r1; // 1竖直方向
    chassis_cmd_send.vx = 8.0f * (float)rc_data[TEMP].rc.rocker_r_; // _水平方向

    shoot_cmd_send.shoot_rate = 12;
    ui_data.shoot_rate = 12;

    // 云台参数,确定云台控制数据
    if (switch_is_mid(rc_data[TEMP].rc.switch_left)) // 左侧开关状态为[中],遥控器控制云台
    {
        // if(referee_data->GameRobotState.power_management_chassis_output == 0){
        //     chassis_cmd_send.chassis_mode = CHASSIS_ZERO_FORCE;
        // }
        // 待添加,视觉会发来和目标的误差,同样将其转化为total angle的增量进行控制
        // 按照摇杆的输出大小进行角度增量,增益系数需调整

        // 非过洞模式
        gimbal_cmd_send.hole_passing_mode = HOLE_PASSING_OFF; // 改为关闭过洞模式
        ApplyManualGimbalVelocityFromRc(rc_data[TEMP].rc.rocker_l_, rc_data[TEMP].rc.rocker_l1);
    }
    // // 左侧开关状态为[下],或视觉未识别到目标,纯遥控器拨杆控制
    // else if (switch_is_down(rc_data[TEMP].rc.switch_left))// || vision_recv_data->target_state == NO_TARGET
    // { // 按照摇杆的输出大小进行角度增量,增益系数需调整
    //     robot_state = ROBOT_STOP;
    //     gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE;
    //     chassis_cmd_send.chassis_mode = CHASSIS_ZERO_FORCE;
    //     shoot_cmd_send.shoot_mode = SHOOT_OFF;
    //     shoot_cmd_send.friction_mode = FRICTION_OFF;
    //     shoot_cmd_send.load_mode = LOAD_STOP;
    //     LOGERROR("[CMD] emergency stop!");
    // }
    // else if (switch_is_up(rc_data[TEMP].rc.switch_left)) // 左 侧开关状态[上],
    // {
    //     VisionControl();
    //     // shoot_cmd_send.friction_mode = FRICTION_ON;
    //     // shoot_cmd_send.shoot_mode = SHOOT_ON;
    //     // shoot_cmd_send.load_mode = LOAD_BURSTFIRE;
    //     // shoot_cmd_send.shoot_rate = 16;
    //     // shoot_cmd_send.bullet_speed = 15;
    // }

    // shoot_cmd_send.shoot_mode = SHOOT_ON;
    // shoot_cmd_send.friction_mode = FRICTION_ON;
    // shoot_cmd_send.load_mode = LOAD_BURSTFIRE;
    // shoot_cmd_send.shoot_rate = 10;
    // shoot_cmd_send.bullet_speed = 18;

    if (rc_data[TEMP].rc.dial < -100)
    {
        shoot_cmd_send.shoot_mode = SHOOT_ON;
        shoot_cmd_send.friction_mode = FRICTION_ON;
        shoot_cmd_send.bullet_speed = SMALL_AMU_20;
        ui_data.shoot_mode = SHOOT_ON;
        ui_data.friction_mode = FRICTION_ON;
        ui_data.bullet_speed = 20;
    }
    else
    {
        shoot_cmd_send.friction_mode = FRICTION_OFF;
        shoot_cmd_send.shoot_mode = SHOOT_OFF;
        shoot_cmd_send.load_mode = LOAD_STOP;
        ui_data.friction_mode = FRICTION_OFF;
        ui_data.shoot_mode = SHOOT_OFF;
    }

    if (rc_data[TEMP].rc.dial < -500 && shoot_cmd_send.friction_mode == FRICTION_ON)
    {
        shoot_cmd_send.load_mode = LOAD_BURSTFIRE;
    }
    else
    {
        shoot_cmd_send.load_mode = LOAD_STOP;
    }
}

/**
 * @brief 图传遥控器控制模式
 *        根据图传遥控器的开关和摇杆状态控制机器人
 *        mode_sw=0: 保持状态
 *        mode_sw=1: 遥控器模式
 *        mode_sw=2: 键鼠模式(由imageMouseKeyset处理)
 */
static void Imageroadcontrol()
{
    if (imageRoad_rc[TEMP].rc.mode_sw == 0)
    {
        ApplyImageRoadSafeDisable();
        return;
    }

    if (imageRoad_rc[TEMP].rc.mode_sw == 1)
    {
        imageRC_key[0] = imageRC_Scan(0); // 扫描是否有按键按下及相应按键的返回值
        switch (imageRC_key[0])
        {
        case 1:
            imageRC_key[1] = !imageRC_key[1]; // 暂停开关，当前仅保留状态，不再绑定其它功能
            break;
        case 2:
            imageRC_key[2] = !imageRC_key[2]; // 扳机，当前作为退出/急停
            break;
        case 3:
            imageRC_key[3] = 1; // 左自定义开关，触发一次复位!!!
            break;
        case 4:
            image_vision_toggle_enabled = !image_vision_toggle_enabled;
            break;
        default:
            break;
        }
    }

    if (imageRC_key[2]) // 按下扳机，急停
    {
        gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE; // 改为云台零力模式
        chassis_cmd_send.chassis_mode = CHASSIS_ZERO_FORCE;
        shoot_cmd_send.shoot_mode = SHOOT_OFF;
        shoot_cmd_send.friction_mode = FRICTION_OFF;
        shoot_cmd_send.load_mode = LOAD_STOP;
        shoot_cmd_send.friction_speed_offset = 0;
        image_vision_toggle_enabled = 0;
        ApplyImageRoadVisionToggleState(0);
        // 不清除 imageRC_key[2], 该位在 mode_sw == 0 时统一清除
        imageRC_key[0] = 0;
        imageRC_key[1] = 0;
        imageRC_key[3] = 0;

        ResetHolePassingControlState();
        gimbal_cmd_send.yaw_ref = gimbal_fetch_data.gimbal_imu_data.YawTotalAngle; // 改为当前反馈yaw总角度
    }
    else
    {
        // 恢复正常的图传手动控制；下 pitch 是否保持当前位置或去预置角由各模式分支单独决定
        chassis_cmd_send.vx = 8.0f * (float)imageRoad_rc[TEMP].rc.rocker_r_; // _水平方向
        chassis_cmd_send.vy = 8.0f * (float)imageRoad_rc[TEMP].rc.rocker_r1; // 1竖直方向
        if (imageRC_key[1])                                                  // 暂停开关,开启小陀螺
        {
            chassis_cmd_send.chassis_mode = CHASSIS_ROTATE;
            gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE; // 改为云台陀螺模式
            ui_data.chassis_mode = CHASSIS_ROTATE;
        }
        else
        {
            // 自由模式
            chassis_cmd_send.chassis_mode = CHASSIS_NO_FOLLOW;
            gimbal_cmd_send.gimbal_mode = GIMBAL_FREE_MODE; // 改为云台自由模式
        }

        gimbal_cmd_send.hole_passing_mode = HOLE_PASSING_OFF; // 改为关闭过洞模式
        gimbal_cmd_send.pitch_control_enabled = 1;            // 改为使能pitch控制

        uint8_t image_vision_active = 0;
        if (image_vision_toggle_enabled)
        {
            image_vision_active = ApplyImageRoadVisionToggleState(1);
            if (!image_vision_active)
            {
                ApplyManualGimbalVelocityFromImageRoadRc(imageRoad_rc[TEMP].rc.rocker_l_, imageRoad_rc[TEMP].rc.rocker_l1);
            }
        }
        else
        {
            ApplyManualGimbalVelocityFromImageRoadRc(imageRoad_rc[TEMP].rc.rocker_l_, imageRoad_rc[TEMP].rc.rocker_l1);
            ApplyImageRoadVisionToggleState(0);
        }

        // 图传遥控拨轮：大于300开启摩擦轮，大于600开启拨盘。视觉开启时由 VisionControl 判定拨盘。
        if (!image_vision_toggle_enabled)
        {
            ApplyImageRoadRcWheelShootControl(0);
        }
        shoot_cmd_send.friction_speed_offset = 0;
    }
}

/**
 * @brief 图传键鼠控制模式
 *        使用图传链路的键盘和鼠标控制机器人
 *        WASD控制底盘移动，鼠标控制云台
 *        Z键设置弹速，E键设置射频，F键开关摩擦轮
 *        C键小能量机关，V键大能量机关
 */
static void imageMouseKeyset()
{
    chassis_cmd_send.vx = 1 * (imageRoad_rc[TEMP].key[KEY_PRESS].d * 3000 - imageRoad_rc[TEMP].key[KEY_PRESS].a * 3000);
    chassis_cmd_send.vy = 1 * (imageRoad_rc[TEMP].key[KEY_PRESS].w * 3000 - imageRoad_rc[TEMP].key[KEY_PRESS].s * 3000);
    ApplyManualGimbalVelocityFromImageMouse(imageRoad_rc[TEMP].mouse.x, imageRoad_rc[TEMP].mouse.y);
    switch (imageRoad_rc[TEMP].key_count[KEY_PRESS][Key_Z] % 3) // Z键设置弹速
    {
    case 0:
        shoot_cmd_send.bullet_speed = SMALL_AMU_25;
        break;
    case 1:
        shoot_cmd_send.bullet_speed = SMALL_AMU_20;
        //ui_data.bullet_speed = 25;
        //ui_data.bullet_speed = 20;
        //ui_data.bullet_speed = 15;
        break; 
    default:
        shoot_cmd_send.bullet_speed = SMALL_AMU_15;
        break;
    }
    switch (imageRoad_rc[TEMP].key_count[KEY_PRESS][Key_E] % 4) // E键设置射频
    {
    case 0:
        shoot_cmd_send.shoot_rate = 6;
        chassis_cmd_send.shoot_rate = 6;
        break;
    case 1:
        shoot_cmd_send.shoot_rate = 8;
        chassis_cmd_send.shoot_rate = 8;
        break;
    case 2:
        shoot_cmd_send.shoot_rate = 10;
        chassis_cmd_send.shoot_rate = 10;
        break;
    default:
        shoot_cmd_send.shoot_rate = 12;
        chassis_cmd_send.shoot_rate = 12;
        break;
    }
    static uint8_t image_f_key_count_last = 0;
    uint8_t image_f_key_count_now = imageRoad_rc[TEMP].key_count[KEY_PRESS][Key_F];
    if (image_f_key_count_now != image_f_key_count_last) // F键开关摩擦轮
    {
        image_f_key_count_last = image_f_key_count_now;
        if (shoot_cmd_send.friction_mode == FRICTION_ON)
        {
            shoot_cmd_send.friction_mode = FRICTION_OFF;
            shoot_cmd_send.shoot_mode = SHOOT_OFF;
            shoot_cmd_send.load_mode = LOAD_STOP;
            ui_data.friction_mode = FRICTION_OFF;
            ui_data.shoot_mode = SHOOT_OFF;
        }
        else
        {
            shoot_cmd_send.friction_mode = FRICTION_ON;
            shoot_cmd_send.shoot_mode = SHOOT_ON;
            ui_data.friction_mode = FRICTION_ON;
            ui_data.shoot_mode = SHOOT_ON;
        }
    }

    switch (imageRoad_rc[TEMP].key_count[KEY_PRESS][Key_X] % 2)//x键小符
    {
        case 0:
            break;
        default:
            vision_send_mode = VISION_MODE_SMALL_BUFF;
            break;
    }        
    switch (imageRoad_rc[TEMP].key_count[KEY_PRESS][Key_V] % 2)//v键大符 
    {
        case 0:
            break;
        default:
            vision_send_mode = VISION_MODE_BIG_BUFF;
            break;
    }        
    switch (imageRoad_rc[TEMP].key_count[KEY_PRESS][Key_C] % 2)//c键开启超电
    {
        case 0:
            chassis_cmd_send.key_shift = 0;
            break;
        default:
            chassis_cmd_send.key_shift = 1;
            break;
    }        

    switch (imageRoad_rc[TEMP].key_count[KEY_PRESS][Key_B] % 2) // B键小陀螺
    {
    case 0:
        chassis_cmd_send.chassis_mode = CHASSIS_FOLLOW_GIMBAL_YAW;
        gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE; // 改为云台陀螺模式
        ui_data.chassis_mode = CHASSIS_FOLLOW_GIMBAL_YAW;
        break;
    default:
        chassis_cmd_send.chassis_mode = CHASSIS_ROTATE;
        gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE; // 改为云台陀螺模式
        ui_data.chassis_mode = CHASSIS_ROTATE;
        break;
    }

    switch (imageRoad_rc[TEMP].key_count[KEY_PRESS][Key_R] % 2) // R键过洞
    {
    case 0:
        gimbal_cmd_send.hole_passing_mode = HOLE_PASSING_OFF; // 改为关闭过洞模式
        // 不再强制开启摩擦轮，保留F键设置的状态
        break;
    default:
        gimbal_cmd_send.hole_passing_mode = HOLE_PASSING_ON; // 改为开启过洞模式
        shoot_cmd_send.friction_mode = FRICTION_OFF;         // 过洞时关闭摩擦轮
        break;
    }
    switch (imageRoad_rc[TEMP].key_count[KEY_PRESS][Key_G] % 2) // G键失能
    {
    case 0:
        robot_state = ROBOT_READY;
        // 不再强制设置shoot_mode，保留F键设置的状态
        break;
    default:
        robot_state = ROBOT_STOP;
        gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE; // 改为云台零力模式
        chassis_cmd_send.chassis_mode = CHASSIS_ZERO_FORCE;
        shoot_cmd_send.shoot_mode = SHOOT_OFF;
        shoot_cmd_send.friction_mode = FRICTION_OFF;
        shoot_cmd_send.load_mode = LOAD_STOP;

        ResetHolePassingControlState();
        InvalidateGimbalReferenceSeed();
        gimbal_cmd_send.yaw_ref = gimbal_fetch_data.gimbal_imu_data.YawTotalAngle; // 改为当前反馈yaw总角度
        LOGERROR("[CMD] emergency stop!");
        break;
    }
    if (imageRoad_rc[TEMP].mouse.press_l) // 左键
    {
        if (shoot_cmd_send.friction_mode == FRICTION_ON) // 摩擦轮打开了才能动拨盘（防蠢）
        {
            shoot_cmd_send.load_mode = LOAD_BURSTFIRE;
        }
    }
    else
    {
        shoot_cmd_send.load_mode = LOAD_STOP;
    }
    if (imageRoad_rc[TEMP].mouse.press_r) // 右键开启自瞄
    {
        Work_Mode_e current_vision_mode = vision_send_mode == VISION_MODE_IDLE ? VISION_MODE_AUTO_AIM : vision_send_mode;
        VisionControl();
        chassis_cmd_send.vision_mode = current_vision_mode;
        vision_send_mode = current_vision_mode;
    }
    else
    {
        chassis_cmd_send.vision_mode = VISION_MODE_IDLE;
    }
}
/**
 * @brief 输入为键鼠时模式和控制量设置
 * @note 注释掉，未使用
 *
 */
static void MouseKeySet()
{
    chassis_cmd_send.vx = (rc_data[TEMP].key[KEY_PRESS].d * 3000 - rc_data[TEMP].key[KEY_PRESS].a * 3000); // 系数待测
    chassis_cmd_send.vy = (rc_data[TEMP].key[KEY_PRESS].w * 3000 - rc_data[TEMP].key[KEY_PRESS].s * 3000);
    ApplyManualGimbalVelocityFromRcMouse(rc_data[TEMP].mouse.x, rc_data[TEMP].mouse.y);

    switch (rc_data[TEMP].key_count[KEY_PRESS][Key_Z] % 3) // Z键设置弹速
    {
    case 0:
         shoot_cmd_send.bullet_speed = SMALL_AMU_25;
        ui_data.bullet_speed = 25;
        break;
        
    case 1:
        shoot_cmd_send.bullet_speed = SMALL_AMU_20;
        ui_data.bullet_speed = 20;
        break;
       
    default:
        shoot_cmd_send.bullet_speed = SMALL_AMU_15; 
        ui_data.bullet_speed = 15;
        break;
    }
    switch (rc_data[TEMP].key_count[KEY_PRESS][Key_E] % 4) // E键设置射频
    {
    case 0:
        shoot_cmd_send.shoot_rate = 8;
        ui_data.shoot_rate = 8;
        break;
    case 1:
        shoot_cmd_send.shoot_rate = 10;
        ui_data.shoot_rate = 10;
        break;
    case 2:
        shoot_cmd_send.shoot_rate = 12;
        ui_data.shoot_rate = 12;
        break;
    default:
        shoot_cmd_send.shoot_rate = 14;
        ui_data.shoot_rate = 14;
        break;
    }
    static uint8_t f_key_count_last = 0;
    uint8_t f_key_count_now = rc_data[TEMP].key_count[KEY_PRESS][Key_F];
    if (f_key_count_now != f_key_count_last) // F键开关摩擦轮
    {
        f_key_count_last = f_key_count_now;
        if (shoot_cmd_send.friction_mode == FRICTION_ON)
        {
            shoot_cmd_send.load_mode = LOAD_STOP;
            shoot_cmd_send.friction_mode = FRICTION_OFF;
            shoot_cmd_send.shoot_mode = SHOOT_OFF;
            ui_data.friction_mode = FRICTION_OFF;
            ui_data.shoot_mode = SHOOT_OFF;
        }
        else
        {
            shoot_cmd_send.friction_mode = FRICTION_ON;
            shoot_cmd_send.shoot_mode = SHOOT_ON;
            ui_data.friction_mode = FRICTION_ON;
            ui_data.shoot_mode = SHOOT_ON;
        }
    }
    if (rc_data[TEMP].key[KEY_PRESS].shift)
    {
        vision_send_mode = VISION_MODE_SMALL_BUFF;
    }
    else if (rc_data[TEMP].key[KEY_PRESS].v)
    {
        vision_send_mode = VISION_MODE_BIG_BUFF;
    }
    // switch (rc_data[TEMP].key_count[KEY_PRESS][Key_C] % 4) // C键设置底盘速度
    // {
    // case 0:
    //     chassis_cmd_send.chassis_speed_buff = 3;
    //     ui_data.chassis_speed_buff = 3;
    //     break;
    // case 1:
    //     chassis_cmd_send.chassis_speed_buff = 5;
    //     ui_data.chassis_speed_buff = 5;
    //     break;
    // case 2:
    //     chassis_cmd_send.chassis_speed_buff = 7;
    //     ui_data.chassis_speed_buff = 7;
    //     break;
    // default:
    //     chassis_cmd_send.chassis_speed_buff = 9;
    //     ui_data.chassis_speed_buff = 9;
    //     break;
    // }
    chassis_cmd_send.key_shift = rc_data[TEMP].key[KEY_PRESS].c;

    switch (rc_data[TEMP].key_count[KEY_PRESS][Key_B] % 2) // B键小陀螺
    {
    case 0:
        chassis_cmd_send.chassis_mode = CHASSIS_FOLLOW_GIMBAL_YAW;
        gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE; // 改为云台陀螺模式
        ui_data.chassis_mode = CHASSIS_FOLLOW_GIMBAL_YAW;
        break;
    default:
        chassis_cmd_send.chassis_mode = CHASSIS_ROTATE;
        gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE; // 改为云台陀螺模式
        ui_data.chassis_mode = CHASSIS_ROTATE;
        break;
    }

    switch (rc_data[TEMP].key_count[KEY_PRESS][Key_R] % 2) // R键过洞
    {
    case 0:
        gimbal_cmd_send.hole_passing_mode = HOLE_PASSING_OFF; // 改为关闭过洞模式
        break;
    default:
        gimbal_cmd_send.hole_passing_mode = HOLE_PASSING_ON; // 改为开启过洞模式
        break;
    }
    switch (rc_data[TEMP].key_count[KEY_PRESS][Key_G] % 2) // G
    {
    case 0:
        robot_state = ROBOT_READY;
        shoot_cmd_send.shoot_mode = SHOOT_ON;
        break;
    default:
        robot_state = ROBOT_STOP;
        gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE; // 改为云台零力模式
        chassis_cmd_send.chassis_mode = CHASSIS_ZERO_FORCE;
        shoot_cmd_send.shoot_mode = SHOOT_OFF;
        shoot_cmd_send.friction_mode = FRICTION_OFF;
        shoot_cmd_send.load_mode = LOAD_STOP;
        LOGERROR("[CMD] emergency stop!");
        break;
    }

    if (rc_data[TEMP].mouse.press_l) // 左键
    {
        shoot_cmd_send.load_mode = LOAD_BURSTFIRE;
        ui_data.shoot_mode = SHOOT_ON;
    }
    else
    {
        shoot_cmd_send.load_mode = LOAD_STOP;
        ui_data.shoot_mode = SHOOT_OFF;
    }
    if (rc_data[TEMP].mouse.press_r) // 右键
    {
        Work_Mode_e current_vision_mode = vision_send_mode == VISION_MODE_IDLE ? VISION_MODE_AUTO_AIM : vision_send_mode;
        VisionControl();
        ui_data.vision_mode = current_vision_mode;
        vision_send_mode = current_vision_mode;
    }
    else if (!rc_data[TEMP].mouse.press_l)
    {
        ui_data.vision_mode = VISION_MODE_IDLE;
    }
}

/**
 * @brief  紧急停止,包括遥控器左上侧拨轮打满/重要模块离线/双板通信失效等
 *         停止的阈值'300'待修改成合适的值,或改为开关控制.
 *
 * @todo   后续修改为遥控器离线则电机停止(关闭遥控器急停),通过给遥控器模块添加daemon实现
 *
 */
static void EmergencyHandler()
{

    // 左下 拨上 停
    if (switch_is_down(rc_data[TEMP].rc.switch_left) && (rc_data[TEMP].rc.dial > 300 || robot_state == ROBOT_STOP)) // 还需添加重要应用和模块离线的判断
    {
        robot_state = ROBOT_STOP;
        gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE; // 改为云台零力模式
        chassis_cmd_send.chassis_mode = CHASSIS_ZERO_FORCE;
        shoot_cmd_send.shoot_mode = SHOOT_OFF;
        shoot_cmd_send.friction_mode = FRICTION_OFF;
        shoot_cmd_send.load_mode = LOAD_STOP;
        LOGERROR("[CMD] emergency stop!");
    }
    // 左中 正常
    if (switch_is_mid(rc_data[TEMP].rc.switch_left))
    {
        robot_state = ROBOT_READY;
        // chassis_cmd_send.chassis_mode = CHASSIS_NO_FOLLOW;
        // gimbal_cmd_send.gimbal_mode = GIMBAL_FREE_MODE;
        shoot_cmd_send.shoot_mode = SHOOT_ON;
    }
}

/**
 * @brief 遥控器组合拨杆或键鼠触发电机重启和重新找零点
 */
static void RebootComboHandler()
{
    static uint8_t combo_last_state = 0;
    static uint16_t image_q_count_last = 0;
    uint8_t combo_now_state;
    uint8_t q_trigger;
    uint8_t image_fn_l_trigger;
    uint16_t image_q_count_now;

    // 左上+右下组合键（本车遥控映射下右下对应switch_is_up）
    combo_now_state = (switch_is_up(rc_data[TEMP].rc.switch_left) && switch_is_up(rc_data[TEMP].rc.switch_right));
    image_q_count_now = imageRoad_rc[TEMP].key_count[KEY_PRESS][Key_Q];
    // key_count 每次按下会累加，比较计数变化可保证每次按键都触发一次
    q_trigger = (image_q_count_now != image_q_count_last);
    image_fn_l_trigger = imageRC_key[3]; // 图传左自定义开关触发

    if ((combo_now_state && !combo_last_state) || q_trigger || image_fn_l_trigger)
    {
        chassis_cmd_send.chassis_mode = CHASSIS_FIND_ZERO;
        gimbal_cmd_send.reset_seq++; // 复位序号自增1
    }

    imageRC_key[3] = 0; // one-shot触发，消费后清零
    combo_last_state = combo_now_state;
    image_q_count_last = image_q_count_now;
}

/* 机器人核心控制任务,1000Hz频率运行(必须高于视觉发送频率) */
void RobotCMDTask()
{
    // ==================== 第一部分：数据获取 ====================
    // 从其他应用获取回传数据，包括底盘、射击、云台的反馈信息
#ifdef ONE_BOARD
    SubGetMessage(chassis_feed_sub, (void *)&chassis_fetch_data);
#endif // ONE_BOARD
#ifdef GIMBAL_BOARD
    // 从地盘获取cmd
    chassis_fetch_data = *(Chassis_Upload_Data_s *)CANCommGet(cmd_can_comm);
#endif // GIMBAL_BOARD

    // 从shoot任务获取反馈消息
    SubGetMessage(shoot_feed_sub, &shoot_fetch_data);
    // 从gimbal任务获取反馈消息
    SubGetMessage(gimbal_feed_sub, &gimbal_fetch_data);

    // ==================== 第二部分：视觉模式初始化 ====================
    // 每个控制周期开始时，将视觉模式重置为空闲状态
    // 后续根据具体控制分支决定是否开启视觉
    vision_send_mode = VISION_MODE_IDLE;
    chassis_cmd_send.vision_mode = VISION_MODE_IDLE;
    ui_data.vision_mode = VISION_MODE_IDLE;
    // 根据gimbal的反馈值计算云台和底盘正方向的夹角,不需要传参,通过static私有变量完成
    // CalcOffsetAngle();

    // ==================== 第三部分：图传遥控器控制分支 ====================
    if (ImageRoadIsOnline()) // 如果图传在线
    {
        if (imageRoad_rc[TEMP].rc.mode_sw == 1 || imageRoad_rc[TEMP].rc.mode_sw == 0) // 开启图传遥控器控制
        {
            Imageroadcontrol(); // 图传控制
        }
        else if (imageRoad_rc[TEMP].rc.mode_sw == 2) // 拨到右端，键鼠控制
        {
            imageMouseKeyset(); // 键鼠控制
        }
    }
    // ==================== 第四部分：图传掉线保持状态 ====================
    // 图传掉线时保持最后一次有效图传状态，避免使用陈旧数据
    else if (image_hold_state_valid)
    {
        ApplyImageRoadSafeDisable();
    }

    // robot_state = ROBOT_READY;
    // chassis_cmd_send.chassis_mode = CHASSIS_NO_FOLLOW;
    // 当前命令字段语义见 robot_def.h 中 Gimbal_Ctrl_Cmd_s 的共享接口说明。
    // 这里仅负责根据输入来源生成并发布这些参考轨迹。

    // ==================== 第五部分：普通遥控器控制分支 ====================
    // 普通遥控器仅在图传未在线且没有可保持的图传状态时接管
    if (!ImageRoadIsOnline() && !image_hold_state_valid)
    {
        // ----- 5.1 左中：遥控器控制模式 -----
        if (switch_is_mid(rc_data[TEMP].rc.switch_left))
        {
            RemoteControlSet();
        }
        // ----- 5.2 左上：过洞模式 -----
        else if (switch_is_up(rc_data[TEMP].rc.switch_left))
        {
            // 跟随模式
            chassis_cmd_send.chassis_mode = CHASSIS_FOLLOW_GIMBAL_YAW;
            gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE; // 改为云台陀螺模式
            ui_data.chassis_mode = CHASSIS_FOLLOW_GIMBAL_YAW;
            // //自由模式
            // chassis_cmd_send.chassis_mode = CHASSIS_NO_FOLLOW;
            // gimbal_cmd_send.gimbal_mode = GIMBAL_FREE_MODE;
            // ui_data.chassis_mode = CHASSIS_NO_FOLLOW;

            // 底盘速度控制：右摇杆控制前后左右移动
            chassis_cmd_send.vy = 8.0f * (float)rc_data[TEMP].rc.rocker_r1; // 1竖直方向
            chassis_cmd_send.vx = 8.0f * (float)rc_data[TEMP].rc.rocker_r_; // _水平方向
            ApplyManualHolePassingYawVelocity(rc_data[TEMP].rc.rocker_l_);

            // 右侧开关拨中，开启过洞模式
            if (switch_is_mid(rc_data[TEMP].rc.switch_right)) // 右侧开关拨中，过洞模式
            {
                gimbal_cmd_send.hole_passing_mode = HOLE_PASSING_ON; // 改为开启过洞模式
            };
            // if(switch_is_up(rc_data[TEMP].rc.switch_right))  //右侧开关拨下，打弹
            // {
            //     shoot_cmd_send.shoot_mode = SHOOT_ON;
            //     shoot_cmd_send.friction_mode = FRICTION_ON;
            //     shoot_cmd_send.load_mode = LOAD_BURSTFIRE;
            //     shoot_cmd_send.shoot_rate = 6;
            //     shoot_cmd_send.bullet_speed = 18;
            // }
            // if(switch_is_mid(rc_data[TEMP].rc.switch_right))  //右侧开关拨中，不打弹
            // {
            //     shoot_cmd_send.shoot_mode = SHOOT_OFF;
            // }

            // MouseKeySet();

            // if(switch_is_down(rc_data[TEMP].rc.switch_right))  //左右侧开关同时拨上，开启自瞄
            // {
            //     VisionControl();//目前关闭了摩擦轮和拨盘
            // }
            // else if(switch_is_mid(rc_data[TEMP].rc.switch_right))  //右侧开关拨中，不打弹
            // {
            //     VisionControl();//目前关闭了摩擦轮和拨盘
            //     shoot_cmd_send.friction_mode = FRICTION_OFF;
            // }
        }
        // ----- 5.3 左下：急停模式 -----
        // 左侧开关状态为[下],(@todo或视觉未识别到目标),急停
        else if (switch_is_down(rc_data[TEMP].rc.switch_left))
        {
            // 复位过洞控制状态，使云台参考值失效
            ResetHolePassingControlState();
            InvalidateGimbalReferenceSeed();
            gimbal_cmd_send.yaw_ref = gimbal_fetch_data.gimbal_imu_data.YawTotalAngle; // 改为当前反馈yaw总角度

            // 设置急停状态：云台零力、底盘零力、射击关闭
            robot_state = ROBOT_STOP;
            gimbal_cmd_send.hole_passing_mode = HOLE_PASSING_OFF; // 改为关闭过洞模式
            gimbal_cmd_send.pitch_control_enabled = 1;            // 改为使能pitch控制
            ZeroGimbalReferenceDerivatives();
            gimbal_cmd_send.pitch_down_ref = gimbal_fetch_data.pitch_down_angle; // 改为当前反馈下pitch角度
            gimbal_cmd_send.pitch_ref = EstimatePitchRefFromFeedback();          // 改为当前反馈估计pitch角度
            gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE;                     // 改为云台零力模式
            chassis_cmd_send.chassis_mode = CHASSIS_ZERO_FORCE;
            shoot_cmd_send.shoot_mode = SHOOT_OFF;
            shoot_cmd_send.friction_mode = FRICTION_OFF;
            shoot_cmd_send.load_mode = LOAD_STOP;
            LOGERROR("[CMD] emergency stop!");
        }
    }
    // ==================== 第六部分：云台死亡检测 ====================
    // 云台死亡时（断电或被打死），底盘零力以确保安全
    if (gimbal_fetch_data.gimbal_state == GIMBAL_DEAD) // 云台死了，正常情况下是被断电或者被打死了
    {
        ResetHolePassingControlState();
        InvalidateGimbalReferenceSeed();
        gimbal_cmd_send.yaw_ref = gimbal_fetch_data.gimbal_imu_data.YawTotalAngle; // 改为当前反馈yaw总角度
        gimbal_cmd_send.hole_passing_mode = HOLE_PASSING_OFF;                      // 改为关闭过洞模式
        gimbal_cmd_send.pitch_control_enabled = 1;                                 // 改为使能pitch控制
        chassis_cmd_send.chassis_mode = CHASSIS_ZERO_FORCE;                        //!!!
    }

    // EmergencyHandler(); // 处理模块离线和遥控器急停等紧急情况

    float vision_bullet_speed;

    // ==================== 第七部分：过洞控制与数据传递 ====================
    // 跟随完成标志,由底盘上传,给云台用来判断是否完成跟随,以便进行下一步动作(比如过洞时调整俯仰角)
    gimbal_cmd_send.follow_complete_flag = chassis_fetch_data.follow_complete_flag; // 改为底盘反馈的跟随完成标志
    HandleHolePassingControl();                                                     //

    // ==================== 第八部分：射击参数设置 ====================
    // 机器人等级和发射机构当前热量数据
    shoot_cmd_send.robot_level = chassis_fetch_data.robot_level;
    shoot_cmd_send.rest_heat = chassis_fetch_data.shooter_17mm_1_barrel_heat;
    shoot_cmd_send.heat_limit = chassis_fetch_data.shooter_barrel_heat_limit;
    shoot_cmd_send.heat_cooling_rate = chassis_fetch_data.shooter_barrel_cooling_value;
    shoot_cmd_send.actual_bullet_speed = chassis_fetch_data.initial_speed / 10.0f; // 速度单位转换为m/s
    shoot_cmd_send.game_status = chassis_fetch_data.game_status;

    // 视觉弹速设置：使用实际弹速，若无效则使用默认值
    vision_bullet_speed = shoot_cmd_send.actual_bullet_speed >= VISION_MIN_VALID_BULLET_SPEED
                              ? shoot_cmd_send.actual_bullet_speed
                              : VISION_DEFAULT_BULLET_SPEED;

    // ==================== 第九部分：视觉数据发送 ====================
    // 设置视觉发送数据，包括模式、弹速、颜色、车身速度、弹丸计数
    VisionSetMode(vision_send_mode);
    VisionSet_Speed_Colour(vision_bullet_speed, chassis_fetch_data.robot_color);
    VisionSetBodySpeed(chassis_fetch_data.real_vx / 10.0f, chassis_fetch_data.real_vy / 10.0f, 0.0f);
    VisionSetBulletCount(shoot_fetch_data.bullet_count);
    // ==================== 第十部分：云台俯仰角限幅 ====================
    // 对俯仰角参考值进行限幅，确保在机械结构允许范围内
    if (gimbal_cmd_send.pitch_ref > GetPitchRefCmdMax())
    {
        gimbal_cmd_send.pitch_ref = GetPitchRefCmdMax(); // 改为pitch目标上限
    }
    else if (gimbal_cmd_send.pitch_ref < GetPitchRefCmdMin())
    {
        gimbal_cmd_send.pitch_ref = GetPitchRefCmdMin(); // 改为pitch目标下限
    }

    // ==================== 第十一部分：云台参考轨迹整形 ====================
    // 对 yaw_ref/pitch_ref 及其导数进行统一整形,让视觉/手动输入都先变成连续参考轨迹
    ApplyGimbalReferenceShaping(); //

    // ==================== 第十二部分：复位触发检测 ====================
    // 复位触发：左上+右下组合键 或 Q键
    RebootComboHandler();
    // ==================== 第十三部分：翻车检测 ====================
    // 如果车身倾斜90度及以上，认为车翻了，急停
    if (fabs(gimbal_fetch_data.roll) >= 90.0f)
    {
        gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE; // 改为云台零力模式
        chassis_cmd_send.chassis_mode = CHASSIS_ZERO_FORCE;
        shoot_cmd_send.shoot_mode = SHOOT_OFF;
        shoot_cmd_send.friction_mode = FRICTION_OFF;

        ResetHolePassingControlState();
        InvalidateGimbalReferenceSeed();
        gimbal_cmd_send.yaw_ref = gimbal_fetch_data.gimbal_imu_data.YawTotalAngle; // 改为当前反馈yaw总角度
    }

    // ==================== 第十四部分：图传状态锁存 ====================
    // 图传水平开关拨到 0 时，需要保持”上一完整控制周期最终定下来的状态”。
    // 因此锁存在整帧逻辑末尾更新，避免提前记录到未完成/将被后续分支覆盖的中间态。
    if (ImageRoadIsOnline() && imageRoad_rc[TEMP].rc.mode_sw != 0)
    {
        image_mode0_hold_gimbal_mode = gimbal_cmd_send.gimbal_mode;
        image_mode0_hold_chassis_mode = chassis_cmd_send.chassis_mode;
        image_mode0_hold_hole_passing_mode = gimbal_cmd_send.hole_passing_mode;
        image_mode0_hold_pitch_control_enabled = gimbal_cmd_send.pitch_control_enabled;
        image_mode0_hold_vision_enabled = image_vision_toggle_enabled;
        image_hold_state_valid = 1;
    }

    if (ImageRoadIsOnline() && imageRoad_rc[TEMP].rc.mode_sw == 0)
    {
        image_hold_state_valid = 1;
    }

    // // ==================== 第十五部分：底盘偏移角计算 ====================
    // // 传递云台yaw总角度给底盘,用于跟随控制
    // // 将云台单圈角度转换为相对于底盘的偏移角
    // float temp = gimbal_fetch_data.yaw_single_angle - 356.1;
    // while (temp > 360)
    // {
    //     temp -= 360;
    // }
    // while (temp < 0)
    // {
    //     temp += 360;
    // }

    // chassis_cmd_send.offset_angle = temp;

    // ==================== 第十五部分：UI数据传递 ====================
    // 将控制状态传递给底盘用于UI显示
    chassis_cmd_send.hole_passing_mode = gimbal_cmd_send.hole_passing_mode; // 过洞模式
    chassis_cmd_send.shoot_rate = (uint8_t)shoot_cmd_send.shoot_rate;       // 射频
    chassis_cmd_send.friction_mode = shoot_cmd_send.friction_mode;          // 摩擦轮状态
    chassis_cmd_send.load_mode = shoot_cmd_send.load_mode;                  //  拨盘状态

    // ==================== 第十六部分：消息推送 ====================
    // 推送消息,双板通信,视觉通信等
    // 其他应用所需的控制数据在remotecontrolsetmode和mousekeysetmode中完成设置
#ifdef ONE_BOARD
    PubPushMessage(chassis_cmd_pub, (void *)&chassis_cmd_send);
#endif // ONE_BOARD
#ifdef GIMBAL_BOARD
    CANCommSend(cmd_can_comm, (void *)&chassis_cmd_send);
#endif // GIMBAL_BOARD
    PubPushMessage(shoot_cmd_pub, (void *)&shoot_cmd_send);
    PubPushMessage(gimbal_cmd_pub, (void *)&gimbal_cmd_send);
}
