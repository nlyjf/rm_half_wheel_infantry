#ifndef SHOOT_H
#define SHOOT_H

#define SHOOT_MODE BURST_FIRST //比赛开始前发射机构选择的模式:爆发优先(BURST_FIRST)   冷却优先(COOL_FIRST)

#define COOL_FIRST 0
#define BURST_FIRST 1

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

#endif // SHOOT_H