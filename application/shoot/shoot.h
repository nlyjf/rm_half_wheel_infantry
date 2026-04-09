#ifndef SHOOT_H
#define SHOOT_H

#include <stdint.h>

#define SHOOT_SINGLE_BULLET_TIME 150U // 单发冷却时间 150ms
#define SHOOT_THREE_BULLET_TIME 300U  // 三发冷却时间 300ms
// 新增赛制区分宏定义
#define RMUC 0  // 对抗赛
#define RMUL 1  // 联盟赛
#define COOL_FIRST 0    //冷却优先
#define BURST_FIRST 1   //爆发优先

#define COMPETITION_TYPE  RMUC  // 默认使用联盟赛参数
#define SHOOT_MODE COOL_FIRST //比赛开始前发射机构选择的模式:爆发优先(BURST_FIRST)   冷却优先(COOL_FIRST)

#if (SHOOT_MODE == BURST_FIRST)
    #define SHOOT_HEAT_BURST_PREDICT_WINDOW_S 0.30f // 爆发优先: 连发预测窗口(s)
#elif (SHOOT_MODE == COOL_FIRST)
    #define SHOOT_HEAT_BURST_PREDICT_WINDOW_S 0.25f // 冷却优先: 连发预测窗口(s)
#else
    #define SHOOT_HEAT_BURST_PREDICT_WINDOW_S 0.25f
#endif


/* ----------------------------- 发射热量控制 -----------------------------
 * 规则要点(17mm):
 *  - Q0: 射击热量上限; Q1: 当前射击热量; Q2 = Q0 + 100
 *  - 裁判系统每检测到 1 发 17mm 弹丸: Q1 += 10 (与初速度无关)
 *  - 冷却按 10Hz 结算: 每 100ms 冷却值 = 每秒冷却值 / 10
 *  - 当 Q2 > Q1 > Q0: 图传画面断开 + 发射机构锁定，直到 Q1 == 0 才恢复并解锁
 *  - 当 Q1 > Q2: 当局后续全部时间发射机构锁定且不再解锁
 * 备注: 热量超限导致的锁定/解锁应与其他锁定/解锁相互独立
 * -------------------------------------------------------------------------- */
#define SHOOT_HEAT_CTRL_ENABLE      1
#define SHOOT_HEAT_LEVEL_DEFAULT    1   // 1~10: 裁判系统参数不可用时使用的默认等级
#define SHOOT_HEAT_PER_BULLET       10U // 17mm: 每发增加 10
#define SHOOT_HEAT_Q2_DELTA         100U// 17mm: Q2 = Q0 + 100
#define SHOOT_HEAT_COOL_HZ          10U // 冷却结算频率 10Hz

typedef enum
{
    SHOOT_HEAT_STATE_NORMAL = 0,    //正常状态
    SHOOT_HEAT_STATE_TEMP_LOCK = 1, //临时锁定
    SHOOT_HEAT_STATE_PERM_LOCK = 2, //永久锁定
} ShootHeatState_e;

/* 以下接口用于其他模块(如 UI/调试)读取或设置热量参数 */
ShootHeatState_e ShootHeatGetState(void);
float ShootHeatGetQ1(void);
uint16_t ShootHeatGetQ0(void);
uint16_t ShootHeatGetQ2(void);
void ShootHeatSetParams(uint16_t q0, uint16_t cool_rate_per_s);
void ShootHeatReset(void);

#if COMPETITION_TYPE == RMUC
    #if (SHOOT_MODE == BURST_FIRST)
typedef enum
{
    HEAT_MAX_1 = 170,
    HEAT_MAX_2 = 180,
    HEAT_MAX_3 = 190,
    HEAT_MAX_4 = 200,
    HEAT_MAX_5 = 210,
    HEAT_MAX_6 = 220,
    HEAT_MAX_7 = 230,
    HEAT_MAX_8 = 240,
    HEAT_MAX_9 = 250,
    HEAT_MAX_10 = 260
}heat_max_e;
typedef enum
{
    HEAT_COOL_RATE_1 = 5,
    HEAT_COOL_RATE_2 = 7,
    HEAT_COOL_RATE_3 = 9,
    HEAT_COOL_RATE_4 = 11,
    HEAT_COOL_RATE_5 = 12,
    HEAT_COOL_RATE_6 = 13,
    HEAT_COOL_RATE_7 = 14,
    HEAT_COOL_RATE_8 = 16,
    HEAT_COOL_RATE_9 = 18,
    HEAT_COOL_RATE_10 = 20
}heat_cool_rate_e;
    #elif (SHOOT_MODE == COOL_FIRST)
typedef enum
{
    HEAT_MAX_1 = 40,
    HEAT_MAX_2 = 48,
    HEAT_MAX_3 = 56,
    HEAT_MAX_4 = 64,
    HEAT_MAX_5 = 72,
    HEAT_MAX_6 = 80,
    HEAT_MAX_7 = 88,
    HEAT_MAX_8 = 96,
    HEAT_MAX_9 = 114,
    HEAT_MAX_10 = 120
}heat_max_e;
typedef enum
{
    HEAT_COOL_RATE_1 = 12,
    HEAT_COOL_RATE_2 = 14,
    HEAT_COOL_RATE_3 = 16,
    HEAT_COOL_RATE_4 = 18,
    HEAT_COOL_RATE_5 = 20,
    HEAT_COOL_RATE_6 = 22,
    HEAT_COOL_RATE_7 = 24,
    HEAT_COOL_RATE_8 = 26,
    HEAT_COOL_RATE_9 = 28,
    HEAT_COOL_RATE_10 = 30
}heat_cool_rate_e;
    #endif
#elif COMPETITION_TYPE == RMUL
    #if (SHOOT_MODE == BURST_FIRST)
        // 联盟赛爆发优先模式使用固定值（不随等级变化）
        #define HEAT_MAX 230  
        #define HEAT_COOL_RATE 14    
    #elif (SHOOT_MODE == COOL_FIRST)
        // 联盟赛冷却优先模式使用固定值（不随等级变化）
        #define HEAT_MAX 88      
        #define HEAT_COOL_RATE 24     
    #endif
#endif
/**
 * @brief 发射初始化,会被RobotInit()调用
 * 
 */
void ShootInit();

/**
 * @brief 发射任务
 * 
 */
void ShootTask();

/**
 * @brief 通过USART6发送摩擦轮速度环PID调试数据
 */
void DebugToUart6(void);

#endif // SHOOT_H