# RoboMaster 嵌入式框架 - AI 编码指南

## 架构概述
这是一个为 RoboMaster 机器人（STM32F407，FreeRTOS）设计的 3 层嵌入式框架：
- **BSP 层** (`bsp/`)：硬件抽象，包含实例（例如 `CANInstance`）和用于反向通信的回调。
- **模块层** (`modules/`)：可重用组件，如电机（DJI、HT、LK）、IMU（BMI088）、算法（PID、Kalman），以及用于发布-订阅消息的 `message_center`。
- **应用层** (`application/`)：机器人特定逻辑，具有解耦的应用（robot_cmd 发布者，gimbal/chassis/shoot 订阅者）通过 `message_center` 通信。

## 关键开发模式
- **发布-订阅解耦**：应用使用 `message_center` 进行事件驱动通信；避免应用之间的直接包含。
- **基于实例的设计**：所有模块/BSP 使用 `XXXInstance` 结构体，通过 `XXXRegister(config)` 初始化和回调指针进行事件处理。
- **板配置**：在 `application/robot_def.h` 中定义 `ONE_BOARD`、`CHASSIS_BOARD` 或 `GIMBAL_BOARD` 以进行条件编译。
- **任务频率**：INStask（1kHz IMU）、MotorTask（200-1000Hz 控制）、MonitorTask（100Hz）、RobotTask（150Hz+ 应用）。

## 关键工作流程
- **构建与烧录**：使用 `mingw32-make` 进行编译；使用 `mingw32-make download_dap` 或 `download_jlink` 进行烧录；使用 `mingw32-make log` 进行 RTT 日志记录。
- **参数调优**：为每个机器人变体更新 `application/robot_def.h` 中的机械常数（轮距、电机比率、对齐）。
- **调试**：使用 Ozone/SystemViewer 进行 RTOS 分析；使用 FreeMaster 进行数据可视化；使用 JlinkRTTClient 进行日志记录。
- **添加硬件**：在 BSP 中注册新外围设备，使用实例，在模块中包装 PID/过滤，通过发布-订阅在应用中集成。

## 代码约定
- **命名**：函数/变量使用一致的 snake_case；结构体使用 `XXXInstance`；初始化函数使用 `XXXRegister`。
- **错误处理**：使用守护模块进行离线检测和报警；通过 `bsp/log` 记录警告/错误。
- **模块化**：新机器人类型 fork 仓库，修改 `robot_def.h`，最小化扩展应用；cherry-pick 框架更新。
- **示例**：底盘应用订阅 cmd 消息，执行运动学，发布反馈；电机使用 CAN 回调获取编码器数据。

参考：`README.md`、`application/application.md`、`bsp/bsp.md`、`modules/module.md` 以获取详细文档。