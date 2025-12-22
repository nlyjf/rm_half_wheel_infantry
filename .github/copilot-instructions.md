# Copilot Instructions for half-wheel-infantry

## 项目架构与分层
- 本项目为湖南大学RoboMaster跃鹿战队的嵌入式机器人控制框架，采用三层结构：
  - **bsp/**（板级支持包）：对硬件外设抽象，提供统一接口，所有外设实例均以 `XXXInstance` 结构体实现。
  - **modules/**（模块层）：实现电机、传感器、通信等功能模块，基于bsp接口，所有模块均以实例化方式注册和调用。
  - **application/**（应用层）：具体机器人功能实现（如 chassis/gimbal/shoot/cmd），通过 pub-sub 消息机制解耦，任务调度基于 FreeRTOS。

## 关键开发与构建流程
- **构建**：
  - 推荐使用 VSCode/Clion + arm-gnu 工具链。
  - 构建命令：`mingw32-make -j32`（见 Makefile，支持多核并行）。
  - 清理：`mingw32-make clean`。
  - 下载固件：
    - DAP: `mingw32-make download_dap`（OpenOCD，DAPLink）
    - JLink: `mingw32-make download_jlink`（JFlash，JLink）
- **配置**：
  - 硬件/外设初始化由 CubeMX 生成的代码和 `basic_framework.ioc` 管理。
  - 多板协作/条件编译通过 `application/robot_def.h` 宏控制。
- **调试**：
  - 推荐 Segger RTT、Ozone、SystemViewer。
  - 日志与调试接口见 `bsp/log/`。

## 代码风格与约定
- 采用 C 语言面向对象风格，所有实例通过 `XXXInstance*` 指针传递，避免全局变量。
- 初始化接口统一为 `XXXInstance* XXXRegister(XXX_Init_Config_s* conf)`。
- 事件/回调采用函数指针注册，避免层间直接依赖。
- 目录结构：
  - `bsp/`：外设抽象与驱动
  - `modules/`：功能模块
  - `application/`：机器人应用与任务
  - `build/`：构建产物
- 重要文件：
  - `Makefile`、`Makefile.upgrade`：构建与下载规则
  - `application/robot_def.h`：机器人参数与多板配置
  - `README.md`：详细架构与开发说明

## 典型模式与示例
- **消息发布/订阅**：cmd 应用发布控制消息，chassis/gimbal/shoot 等订阅并执行。
- **模块组合**：如 chassis 组合多个 motor module，每个 motor 组合底层 bsp_can。
- **硬件无关性**：module 层仅依赖 bsp 接口，app 层仅依赖 module 接口。

## 依赖与集成

## 坐标系约定

- **底盘/机器人坐标系**：
  - 向前为 Y 轴正方向
  - 向右为 X 轴正方向
  - 向上为 Z 轴正方向
- **云台坐标系**：
  - 采用与底盘相同的轴向定义（前Y/右X/上Z），但实际运行时，云台坐标系与底盘坐标系之间可能存在夹角（如云台旋转时）。涉及坐标变换、目标跟踪、姿态解算等功能时，需注意两者之间的夹角关系，正确进行坐标系转换。

> 所有涉及位置、速度、加速度等物理量的变量、接口、注释，均应遵循上述坐标系约定，并在涉及云台-底盘交互时明确坐标系转换。


---

如需更详细的开发说明，请参考 `README.md` 及 `.Doc/` 文件夹。
