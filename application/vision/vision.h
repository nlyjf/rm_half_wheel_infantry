/**
 * @file vision.h
 * @author yanshuoyu
 * @brief  接受视觉数据并经过pid计算处理得出yaw轴转动值和pitch轴转动值，并由视觉控制开火以及单发和连发
 * @version beta
 * @date 2024-10-21
 *
 * 说明：本模块里未显式带 fk_/pose_/end_effector_ 前缀的总体 pitch，统一表示“上 pitch 相对云台基座”。
 */

/*
 * VisionAngle / GetVision* / GetMeasure 的 pitch_base_relative 参数
 * 都采用“上 pitch 相对云台基座”的语义，而不是 FK 末端姿态 pitch。
 */

#ifndef VISION_H
#define VISION_H

#include "controller.h"
#include "stdint.h"
#include "master_process.h"
#include "stdbool.h"

// RX_PACKET* rxpack;
// PIDInstance vision_PID;

// typedef struct
// {
//     PIDInstance vision_PID;
//     float pid_ref; // 将会作为每个环的输入和输出顺次通过串级闭环
// } vision_Controller_s;

typedef struct {
    float pitch_base_relative;
    float yaw;
} VisionAngle;

typedef struct {
    float pid_ref_y;
    float pid_ref_p;
} PIDRefs;

extern uint8_t vision_fire_flag;
void GetVision(float yaw, float pitch_base_relative);
void GetMeasure(float yaw, float pitch_base_relative);
void GetVision_data(float yaw, float pitch_base_relative);
void vision_to_init();
PIDRefs vision_to_control();


#endif //VISION_H

