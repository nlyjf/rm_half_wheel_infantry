#include "shoot.h"
#include "robot_def.h"

#include "dji_motor.h"
#include "message_center.h"
#include "bsp_dwt.h"
#include "general_def.h"
#include "rm_referee.h"
#include "referee_task.h"

#include <string.h>
#include <stdlib.h>
/* 对于双发射机构的机器人,将下面的数据封装成结构体即可,生成两份shoot应用实例 */
static DJIMotorInstance *friction; // 摩擦轮电机
static DJIMotorInstance *loader; // 拨盘电机
// static servo_instance *lid; 需要增加弹舱盖
static float ref,measure;
static Publisher_t *shoot_pub;
static Shoot_Ctrl_Cmd_s shoot_cmd_recv; // 来自cmd的发射控制信息
static Subscriber_t *shoot_sub;
static Shoot_Upload_Data_s shoot_feedback_data; // shoot发布的反馈数据

static Referee_Interactive_info_t ui_data; // UI数据

// dwt定时,计算冷却用
static float hibernate_time = 0, dead_time = 0;
float i= 0.0;
float j= 0;

static float current_feedforward = -3500.0f; // 电流前馈,根据实际情况调整  -35000  2.1
loader_mode_e effective_load_mode;
// static uint32_t vision_angle_fire_last_ms = 0U;
// static float vision_angle_fire_ref = 0.0f;
// static uint8_t vision_angle_fire_initialized = 0U;



/* ----------------------------- 热量控制实现 ----------------------------- */
static float shoot_heat_q1 = 0.0f;                 // Q1: 当前热量(内部用 float 以支持 burst 估算)
static uint16_t shoot_heat_q0 = 0U;                // Q0: 热量上限
static uint16_t shoot_heat_q2 = 0U;                // Q2: 二级阈值(Q0 + 100 for 17mm)
static uint16_t shoot_heat_cool_rate = 0U;         // 每秒冷却值
static float shoot_heat_margin = (float)SHOOT_HEAT_PER_BULLET; // 安全余量(默认预留1发)
static float shoot_heat_burst_predict_s = SHOOT_HEAT_BURST_PREDICT_WINDOW_S; // 连发预测窗口(s)

static ShootHeatState_e shoot_heat_state = SHOOT_HEAT_STATE_NORMAL;

static uint32_t heat_last_ms = 0U;                 // 上次冷却结算时间戳(ms)
static float heat_cool_acc_ms = 0.0f;              // 冷却累计时间(ms),用于按固定步长结算
static float shoot_heat_last_loader_angle = 0.0f;  // 上一拍拨盘角度
static float shoot_heat_angle_acc = 0.0f;          // 角度累计器,累计到一发角度即计一发
static uint32_t heat_ref_sync_last_ms = 0U;        // 上次裁判热量对齐时间(ms)
static float shoot_bullet_count_last_loader_angle = 0.0f; // 发弹计数上一拍拨盘角度
static float shoot_bullet_count_angle_acc = 0.0f;         // 发弹计数角度累计器
static uint32_t shoot_bullet_count = 0U;                 // 累计发弹数
static inline uint8_t _ShootClampLevel(uint8_t level)
{
    if (level < 1U) return 1U;
    if (level > 10U) return 10U;
    return level;
}

static void _ShootHeatInitDefaultParams(void)
{
    #if COMPETITION_TYPE == RMUC
        /* 由 shoot.h 中的枚举值生成查表(与图片表格一致) */
        static const uint16_t k_heat_max_table[10] = {
            HEAT_MAX_1, HEAT_MAX_2, HEAT_MAX_3, HEAT_MAX_4, HEAT_MAX_5,
            HEAT_MAX_6, HEAT_MAX_7, HEAT_MAX_8, HEAT_MAX_9, HEAT_MAX_10,
        };
        static const uint16_t k_cool_rate_table[10] = {
            HEAT_COOL_RATE_1, HEAT_COOL_RATE_2, HEAT_COOL_RATE_3, HEAT_COOL_RATE_4, HEAT_COOL_RATE_5,
            HEAT_COOL_RATE_6, HEAT_COOL_RATE_7, HEAT_COOL_RATE_8, HEAT_COOL_RATE_9, HEAT_COOL_RATE_10,
        };

    // uint8_t level = _ShootClampLevel((uint8_t)SHOOT_HEAT_LEVEL_DEFAULT);
    uint8_t level = shoot_cmd_recv.robot_level;
    shoot_heat_q0 = k_heat_max_table[level - 1U];
    shoot_heat_cool_rate = k_cool_rate_table[level - 1U];
    #elif COMPETITION_TYPE == RMUL
        #if (SHOOT_MODE == BURST_FIRST)
            shoot_heat_q0 = HEAT_MAX;
            shoot_heat_cool_rate = HEAT_COOL_RATE;
        #elif (SHOOT_MODE == COOL_FIRST)
            shoot_heat_q0 = HEAT_MAX;
            shoot_heat_cool_rate = HEAT_COOL_RATE;
        #endif
    #endif    
    shoot_heat_q2 = (uint16_t)(shoot_heat_q0 + (uint16_t)SHOOT_HEAT_Q2_DELTA);
}
//根据时间结算热量冷却,即：降低热量值
static void _ShootHeatCoolingUpdate(uint32_t now_ms)
{
    if (heat_last_ms == 0U)
    {
        heat_last_ms = now_ms;
        return;
    }

    uint32_t delta_ms = now_ms - heat_last_ms;
    heat_last_ms = now_ms;

    heat_cool_acc_ms += (float)delta_ms;

    // 冷却离散步长: 10Hz 时每步 100ms
    const float step_ms = 1000.0f / (float)SHOOT_HEAT_COOL_HZ;
    // 每个离散步长应扣减的热量
    const float cool_per_step = ((float)shoot_heat_cool_rate) / (float)SHOOT_HEAT_COOL_HZ;

    while (heat_cool_acc_ms >= step_ms)
    {
        shoot_heat_q1 -= cool_per_step; // 按固定步长扣减,避免任务周期抖动影响冷却一致性
        if (shoot_heat_q1 < 0.0f)
            shoot_heat_q1 = 0.0f;
        heat_cool_acc_ms -= step_ms;
    }
}

static void _ShootHeatUpdateState(void)
{
    /* 先判断永久锁定 */
    if (shoot_heat_state != SHOOT_HEAT_STATE_PERM_LOCK)
    {
        if (shoot_heat_q1 > (float)shoot_heat_q2)
        {
            shoot_heat_state = SHOOT_HEAT_STATE_PERM_LOCK;
            return;
        }
    }
    else
    {
        return; // 已永久锁定
    }

    if (shoot_heat_state == SHOOT_HEAT_STATE_NORMAL)
    {
        if (shoot_heat_q1 > (float)shoot_heat_q0)
            shoot_heat_state = SHOOT_HEAT_STATE_TEMP_LOCK;
    }
    else if (shoot_heat_state == SHOOT_HEAT_STATE_TEMP_LOCK)
    {
        /* 注意: 只在 Q1 == 0 时才解锁(即使 Q1 已经 < Q0 也保持锁定) */
        if (shoot_heat_q1 <= 0.0f)
            shoot_heat_state = SHOOT_HEAT_STATE_NORMAL;
    }
}

static uint8_t _ShootHeatIsFireMode(loader_mode_e mode)
{
    return (mode == LOAD_1_BULLET || mode == LOAD_3_BULLET || mode == LOAD_BURSTFIRE);
}

static uint8_t _ShootHeatIsReverseMode(loader_mode_e mode)
{
    return (mode == LOAD_REVERSE);
}

static void _ShootBulletCountUpdate(const Shoot_Ctrl_Cmd_s *cmd, float loader_angle)
{
    const float angle_per_bullet = 360.0f / (float)NUM_PER_CIRCLE;
    float delta_angle;
    uint8_t fire_mode;

    fire_mode = _ShootHeatIsFireMode(cmd->load_mode);
    if (cmd->shoot_mode != SHOOT_ON || !fire_mode || cmd->friction_mode != FRICTION_ON)
    {
        shoot_bullet_count_last_loader_angle = loader_angle;
        shoot_bullet_count_angle_acc = 0.0f;
        return;
    }

    delta_angle = shoot_bullet_count_last_loader_angle - loader_angle;
    shoot_bullet_count_last_loader_angle = loader_angle;
    if (delta_angle <= 0.0f)
    {
        return;
    }

    shoot_bullet_count_angle_acc += delta_angle;
    while (shoot_bullet_count_angle_acc >= angle_per_bullet)
    {
        shoot_bullet_count++;
        shoot_bullet_count_angle_acc -= angle_per_bullet;
    }
}

static float _ShootHeatGetSafeBudget(void)
{
    float budget = (float)shoot_heat_q0 - shoot_heat_q1 - shoot_heat_margin;
    if (budget < 0.0f)
        budget = 0.0f;
    return budget;
}

static uint8_t _ShootHeatCanReserveBullets(uint8_t bullets)
{
    float required = (float)bullets * (float)SHOOT_HEAT_PER_BULLET;
    return (_ShootHeatGetSafeBudget() >= required);
}

static float _ShootHeatClampBurstRate(float requested_rate)
{
    float limited_rate;
    float max_rate_by_budget;
    float max_rate_by_cool;

    if (requested_rate <= 0.0f)
        return 0.0f;

    if (shoot_heat_burst_predict_s < 0.01f)
        shoot_heat_burst_predict_s = 0.01f;

    if (_ShootHeatGetSafeBudget() <= 0.0f)
        return 0.0f;

    max_rate_by_budget = _ShootHeatGetSafeBudget() /
                         ((float)SHOOT_HEAT_PER_BULLET * shoot_heat_burst_predict_s);
    max_rate_by_cool = (float)shoot_heat_cool_rate / (float)SHOOT_HEAT_PER_BULLET;
    limited_rate = requested_rate;
    if (limited_rate > max_rate_by_budget)
        limited_rate = max_rate_by_budget;
    if (limited_rate > max_rate_by_cool)
        limited_rate = max_rate_by_cool;
    if (limited_rate < 0.0f)
        limited_rate = 0.0f;

    return limited_rate;
}

static uint8_t _ShootHeatTryGetRefereeQ1(float *ref_q1)
{
    if (ref_q1 == NULL)
        return 0U;

    // 当前工程中热量真值由cmd通道下发
    if (shoot_cmd_recv.game_status == 1U)
    {
        *ref_q1 = shoot_cmd_recv.rest_heat;
        return 1U;
    }

    return 0U;
}

static void _ShootHeatRefSyncUpdate(uint32_t now_ms)
{
    float ref_q1;

    if ((now_ms - heat_ref_sync_last_ms) < 100U)
        return;

    heat_ref_sync_last_ms = now_ms;
    if (_ShootHeatTryGetRefereeQ1(&ref_q1))
    {
        if (ref_q1 < 0.0f)
            ref_q1 = 0.0f;
        shoot_heat_q1 = ref_q1;
        _ShootHeatUpdateState();
    }
}

static void _ShootHeatAccumulateFromLoader(const Shoot_Ctrl_Cmd_s *cmd, float loader_angle)
{
    const float angle_per_bullet = 360.0f / (float)NUM_PER_CIRCLE;
    uint8_t fire_mode;
    uint8_t reverse_mode;

    if (shoot_heat_state != SHOOT_HEAT_STATE_NORMAL)
    {
        shoot_heat_last_loader_angle = loader_angle;
        return;
    }

    fire_mode = _ShootHeatIsFireMode(cmd->load_mode);
    reverse_mode = _ShootHeatIsReverseMode(cmd->load_mode);

    if (cmd->shoot_mode != SHOOT_ON || (!fire_mode && !reverse_mode) || (fire_mode && cmd->friction_mode != FRICTION_ON))
    {
        shoot_heat_last_loader_angle = loader_angle;
        shoot_heat_angle_acc = 0.0f;
        return;
    }

    /* 击发方向(角度减小)记为正,反转方向(角度增大)记为负。 */
    float delta_angle = shoot_heat_last_loader_angle - loader_angle;
    shoot_heat_last_loader_angle = loader_angle;

    shoot_heat_angle_acc += delta_angle;
    while (shoot_heat_angle_acc >= angle_per_bullet)
    {
        shoot_heat_q1 += (float)SHOOT_HEAT_PER_BULLET;
        shoot_heat_angle_acc -= angle_per_bullet;
    }

    while (shoot_heat_angle_acc <= -angle_per_bullet)
    {
        shoot_heat_q1 -= (float)SHOOT_HEAT_PER_BULLET;
        if (shoot_heat_q1 < 0.0f)
            shoot_heat_q1 = 0.0f;
        shoot_heat_angle_acc += angle_per_bullet;
    }

    _ShootHeatUpdateState();
}

/* ---- 对外读写接口(在 shoot.h 中声明) ---- */
ShootHeatState_e ShootHeatGetState(void) { return shoot_heat_state; }
float ShootHeatGetQ1(void) { return shoot_heat_q1; }
uint16_t ShootHeatGetQ0(void) { return shoot_heat_q0; }
uint16_t ShootHeatGetQ2(void) { return shoot_heat_q2; }

void ShootHeatSetParams(uint16_t q0, uint16_t cool_rate_per_s)
{
    shoot_heat_q0 = q0;
    shoot_heat_cool_rate = cool_rate_per_s;
    shoot_heat_q2 = (uint16_t)(shoot_heat_q0 + (uint16_t)SHOOT_HEAT_Q2_DELTA);
}

static void _ShootHeatSyncParamsFromCmd(void)
{
    if (shoot_cmd_recv.heat_limit > 0U)
    {
        ShootHeatSetParams(shoot_cmd_recv.heat_limit, shoot_cmd_recv.heat_cooling_rate);
    }
}

void ShootHeatReset(void)
{
    shoot_heat_q1 = 0.0f;
    shoot_heat_state = SHOOT_HEAT_STATE_NORMAL;
    heat_last_ms = (uint32_t)DWT_GetTimeline_ms();
    heat_ref_sync_last_ms = heat_last_ms;
    heat_cool_acc_ms = 0.0f;
    shoot_heat_last_loader_angle = loader ? loader->measure.total_angle : 0.0f;
    shoot_heat_angle_acc = 0.0f;
    shoot_bullet_count_last_loader_angle = loader ? loader->measure.total_angle : 0.0f;
    shoot_bullet_count_angle_acc = 0.0f;
}
/* --------------------------------------------------------------------------- */
void ShootInit()
{
    // 摩擦轮
    Motor_Init_Config_s friction_config = {
        .can_init_config = {
            .can_handle = &hcan2,
            .tx_id = 7,
        },
        .controller_param_init_config = {
            .speed_PID = {
                .Kp = 10, // 10    2.1
                .Ki = 1,  // 1         0
                .Kd = 0, //0.001      0
                .DeadBand = 100,
                .Improve = PID_Integral_Limit | PID_OutputFilter,
                .IntegralLimit = 10000,//30000
                .MaxOut = 30000,       //80000
            },
            .current_PID = {
                .Kp = 1, // 0.7     1  0.3
                .Ki = 0.4, // 0.1   0.4  0
                .Kd = 0,
                .DeadBand = 100,
                .Improve = PID_Integral_Limit | PID_OutputFilter,
                .IntegralLimit = 10000,
                .MaxOut = 15000,//15000
            },
            // .current_feedforward_ptr = &current_feedforward,
        },
        .controller_setting_init_config = {
            // .feedforward_flag = CURRENT_FEEDFORWARD,
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,

            .outer_loop_type = SPEED_LOOP,
            .close_loop_type = SPEED_LOOP | CURRENT_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_REVERSE,
        },
        .motor_type = M3508};

    friction = DJIMotorInit(&friction_config);

    // 拨盘电机
    Motor_Init_Config_s loader_config = {
        .can_init_config = {
            .can_handle = &hcan1,
            .tx_id = 3,
        },
        .controller_param_init_config = {
            .angle_PID = {
                // 如果启用位置环来控制发弹,需要较大的I值保证输出力矩的线性度否则出现接近拨出的力矩大幅下降
                .Kp = 14,   // 14
                .Ki =   0.3,//0.3
                .Kd = 0,
                .MaxOut = 7000,//此为最大9hz时的参数,如果需要更快的射速需要调整参数提高MaxOut
            },
            .speed_PID = {
                .Kp = 10, // 10
                .Ki = 0, // 0
                .Kd = 0.001, //0.001
                .Improve = PID_Integral_Limit,
                .IntegralLimit = 30000,
                .MaxOut = 50000,
            },
            .current_PID = {
                .Kp = 0.7, // 0.5
                .Ki = 0.1, // 0.1  0.5
                .Kd = 0,
                .Improve = PID_Integral_Limit,
                .IntegralLimit = 15000,//15000
                .MaxOut = 15000,//15000
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED, .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = SPEED_LOOP, // 初始化成SPEED_LOOP,让拨盘停在原地,防止拨盘上电时乱转
            .close_loop_type = CURRENT_LOOP | SPEED_LOOP | ANGLE_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL, // 注意方向设置为拨盘的拨出的击发方向 MOTOR_DIRECTION_NORMAL MOTOR_DIRECTION_REVERSE
        },
        .motor_type = M3508 
    };
    loader = DJIMotorInit(&loader_config);


    shoot_pub = PubRegister("shoot_feed", sizeof(Shoot_Upload_Data_s));
    shoot_sub = SubRegister("shoot_cmd", sizeof(Shoot_Ctrl_Cmd_s));

    _ShootHeatInitDefaultParams();
    ShootHeatReset();
}

/* 机器人发射机构控制核心任务 */
void ShootTask()
{
    static uint8_t heat_ctrl_last_enabled = 0U;
    uint32_t now_ms;
    uint8_t heat_ctrl_enabled;
    float burst_rate_hz;

    // 从cmd获取控制数据
    SubGetMessage(shoot_sub, &shoot_cmd_recv);

    now_ms = (uint32_t)DWT_GetTimeline_ms();
    _ShootBulletCountUpdate(&shoot_cmd_recv, loader->measure.total_angle);
    heat_ctrl_enabled = (uint8_t)(SHOOT_HEAT_CTRL_ENABLE && (shoot_cmd_recv.game_status == 1U));
    if (heat_ctrl_enabled)
        _ShootHeatSyncParamsFromCmd();
    if (heat_ctrl_enabled)
    {
        if (!heat_ctrl_last_enabled)
        {
            ShootHeatReset();
        }
        _ShootHeatCoolingUpdate(now_ms);
        _ShootHeatAccumulateFromLoader(&shoot_cmd_recv, loader->measure.total_angle);
        _ShootHeatRefSyncUpdate(now_ms); // 100ms对齐一次裁判热量，抑制估算漂移
        _ShootHeatUpdateState();
    }
    else
    {
        if (heat_ctrl_last_enabled)
        {
            ShootHeatReset();
        }
    }
    heat_ctrl_last_enabled = heat_ctrl_enabled;

    // 对shoot mode等于SHOOT_STOP的情况特殊处理,直接停止所有电机(紧急停止)
    if (shoot_cmd_recv.shoot_mode == SHOOT_OFF)
    {
        DJIMotorStop(friction);
        DJIMotorStop(loader);
        ui_data.shoot_mode = SHOOT_OFF;
    }
    else // 恢复运行
    {
        DJIMotorEnable(friction);
        DJIMotorEnable(loader);
        ui_data.shoot_mode = SHOOT_ON;
    }

    // 如果上一次触发单发或3发指令的时间加上不应期仍然大于当前时间(尚未休眠完毕),直接返回即可
    // 单发模式主要提供给能量机关激活使用(以及英雄的射击大部分处于单发)
    // if (hibernate_time + dead_time > DWT_GetTimeline_ms())
    //     return;

    effective_load_mode = shoot_cmd_recv.load_mode;
    if (heat_ctrl_enabled)
    {
        // 发前准入: 不允许执行会导致热量越界的动作
        if (effective_load_mode == LOAD_3_BULLET)
        {
            if (!_ShootHeatCanReserveBullets(3U))
            {
                if (_ShootHeatCanReserveBullets(1U))
                    effective_load_mode = LOAD_1_BULLET; // 自动降级为单发
                else
                    effective_load_mode = LOAD_STOP;
            }
        }
        else if (effective_load_mode == LOAD_1_BULLET)
        {
            if (!_ShootHeatCanReserveBullets(1U))
                effective_load_mode = LOAD_STOP;
        }
    }

    // if (effective_load_mode != LOAD_BURSTFIRE || !shoot_cmd_recv.vision_angle_fire)
    // {
    //     vision_angle_fire_initialized = 0U;
    // }

    // 若不在休眠状态,根据robotCMD传来的控制模式进行拨盘电机参考值设定和模式切换
    switch (effective_load_mode)
    {
    // 停止拨盘
    case LOAD_STOP:
        DJIMotorOuterLoop(loader, SPEED_LOOP); // 切换到速度环
        DJIMotorSetRef(loader, 0);             // 同时设定参考值为0,这样停止的速度最快
        break;
    // 单发模式,根据鼠标按下的时间,触发一次之后需要进入不响应输入的状态(否则按下的时间内可能多次进入,导致多次发射)
    case LOAD_1_BULLET:                                                                     // 激活能量机关/干扰对方用,英雄用.
        DJIMotorOuterLoop(loader, ANGLE_LOOP);                                              // 切换到角度环
        DJIMotorSetRef(loader, loader->measure.total_angle - ONE_BULLET_DELTA_ANGLE); // 控制量增加一发弹丸的角度
        hibernate_time = DWT_GetTimeline_ms();                                              // 记录触发指令的时间
        dead_time = SHOOT_SINGLE_BULLET_TIME;                                                                    // 完成1发弹丸发射的时间
        break;
    // 三连发,如果不需要后续可能删除
    case LOAD_3_BULLET:
        DJIMotorOuterLoop(loader, ANGLE_LOOP);                                                  // 切换到速度环
        DJIMotorSetRef(loader, loader->measure.total_angle - 3 * ONE_BULLET_DELTA_ANGLE); // 增加3发
        hibernate_time = DWT_GetTimeline_ms();                                                  // 记录触发指令的时间
        dead_time = SHOOT_THREE_BULLET_TIME;                                                                        // 完成3发弹丸发射的时间
        break;
    // 连发模式,对速度闭环,射频后续修改为可变,目前固定为1Hz
    case LOAD_BURSTFIRE:
        DJIMotorOuterLoop(loader,SPEED_LOOP);
        burst_rate_hz = (float)shoot_cmd_recv.shoot_rate;
        if (heat_ctrl_enabled)
            burst_rate_hz = _ShootHeatClampBurstRate(burst_rate_hz);
        if(burst_rate_hz<= 0.01f)
        {
             DJIMotorSetRef(loader, 0);
        }
        else
        {
            DJIMotorSetRef(loader, -burst_rate_hz * 360 * REDUCTION_RATIO_LOADER / NUM_PER_CIRCLE);
        }
        // if (shoot_cmd_recv.vision_angle_fire)
        // {
        //     if (burst_rate_hz <= 0.01f)
        //     {
        //         DJIMotorOuterLoop(loader, SPEED_LOOP);
        //         DJIMotorSetRef(loader, 0);
        //         vision_angle_fire_initialized = 0U;
        //     }
        //     else
        //     {
        //         uint32_t interval_ms = (uint32_t)(1000.0f / burst_rate_hz);
        //         if (interval_ms < 1U)
        //             interval_ms = 1U;
        //         if (!vision_angle_fire_initialized)
        //         {
        //             vision_angle_fire_ref = loader->measure.total_angle;
        //             vision_angle_fire_last_ms = now_ms;
        //             vision_angle_fire_initialized = 1U;
        //         }
        //         if ((now_ms - vision_angle_fire_last_ms) >= interval_ms)
        //         {
        //             vision_angle_fire_last_ms += interval_ms;
        //             vision_angle_fire_ref -= ONE_BULLET_DELTA_ANGLE * REDUCTION_RATIO_LOADER;
        //         }
        //         DJIMotorOuterLoop(loader, ANGLE_LOOP);
        //         DJIMotorSetRef(loader, vision_angle_fire_ref);
        //     }
        // }
        // else
        // {
        //     DJIMotorOuterLoop(loader, SPEED_LOOP);
        //     if (burst_rate_hz <= 0.01f)
        //     {
        //         DJIMotorSetRef(loader, 0);
        //     }
        //     else
        //     {
        //         DJIMotorSetRef(loader, -burst_rate_hz * 360 * REDUCTION_RATIO_LOADER / NUM_PER_CIRCLE);
        //     }
        // }
        // x颗/秒换算成速度: 已知一圈的载弹量,由此计算出1s需要转的角度,注意换算角速度(DJIMotor的速度单位是angle per second)
        break;
    // 拨盘反转,对速度闭环,后续增加卡弹检测(通过裁判系统剩余热量反馈和电机电流)
    // 也有可能需要从switch-case中独立出来
        case LOAD_REVERSE:
        DJIMotorOuterLoop(loader, SPEED_LOOP);
        DJIMotorSetRef(loader, 2 * 360 * REDUCTION_RATIO_LOADER / NUM_PER_CIRCLE);//相当于以2hz的射频反转
        break;
    default:
        while (1)
            ; // 未知模式,停止运行,检查指针越界,内存溢出等问题
    }
    
    // 确定是否开启摩擦轮,后续可能修改为键鼠模式下始终开启摩擦轮(上场时建议一直开启)
    if (shoot_cmd_recv.friction_mode == FRICTION_ON)
    {
        ui_data.friction_mode = FRICTION_ON;
        // 根据收到的弹速设置设定摩擦轮电机参考值,需实测后填入
        switch (shoot_cmd_recv.bullet_speed)
        {
        case SMALL_AMU_15:
            DJIMotorSetRef(friction, 38000); //
            // ui_data.bullet_speed = SMALL_AMU_15;
            break;
        case SMALL_AMU_20:
            DJIMotorSetRef(friction, 40000); //实际为20.8m/s左右
            // ui_data.bullet_speed = SMALL_AMU_18;
            break;
        case SMALL_AMU_25:
            DJIMotorSetRef(friction, 46000);//想要25m/s,实际未知
            // ui_data.bullet_speed = SMALL_AMU_30;
            break;
        default: // 当前为了调试设定的默认值4000,因为还没有加入裁判系统无法读取弹速.
            DJIMotorSetRef(friction, 42000);
            break;
        }
    }
    else // 关闭摩擦轮
    {
        DJIMotorSetRef(friction, 0);
        ui_data.friction_mode = FRICTION_OFF;
    }


    shoot_feedback_data.rest_heat = shoot_cmd_recv.rest_heat;
    shoot_feedback_data.bullet_speed = shoot_cmd_recv.bullet_speed;
    shoot_feedback_data.bullet_count = shoot_bullet_count;

    // 反馈数据,后续可能增加应用离线监测以及卡弹反馈
    PubPushMessage(shoot_pub, (void *)&shoot_feedback_data);

    ref=friction->motor_controller.speed_PID.Ref;
    measure=(float)friction->measure.speed_aps;

}