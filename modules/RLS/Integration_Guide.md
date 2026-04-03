# Chassis Power Control Module Export

这个文件夹是将 `RMCOD2026_Sentry` 项目中基于 **RLS 拟合的底盘功率控制与分配算法** 抽离出来的一个独立模块。
此模块被设计为不依赖具体的单片机型号或 HAL 库接口，它可以轻松被迁移到任何运行在 ARM Cortex-M 单片机（带有 ARM DSP 库）上的 RoboMaster 战队底盘代码中。

## 文件说明

- `RLS.h` & `RLS.c`: 递归最小二乘算法（Recursive Least Squares）库，依赖 `arm_math.h` 的矩阵运算（请确保目标工程链接了 CMSIS DSP 库）。
- `Chassis_Power_Ctrl.h` & `Chassis_Power_Ctrl.c`: 包装好的底盘功率控制逻辑，去除了全局变量耦合，通过传入参数来解算限制后的电机输出。

## 如何在新工程中集成（给 Claude 的提示）

如果你（另一个 Claude 实例）正在另一个工程中尝试继承此功能，请按照以下步骤操作：

1. **导入文件**: 将此文件夹中的 `.c` 和 `.h` 文件复制到你的工程算法或控制目录中，并将 `.c` 添加到编译系统（Makefile 或 IDE）。
2. **初始化**:
   在底盘任务初始化的地方调用：
   ```c
   PowerCtrl_Init();
   ```
3. **周期性调用计算**:
   在你计算完各个轮子的 PID 之后（即将把 PID 输出赋值给电机 CAN 发送缓冲区之前），调用封装好的函数：
   ```c
   PowerCtrl_IO_TypeDef io;
   io.max_chassis_power = 裁判系统下发的最大功率; // 可以加入超级电容的判断逻辑
   io.actual_power = 裁判系统反馈的底盘真实功耗; // (推荐做低通滤波)

   // 输入各个电机的PID误差，反馈速度，反馈电流，以及当前未经限制的PID输出
   PowerCtrl_Process(&io,
       pid_steer_err, pid_drive_err,
       fb_steer_vel, fb_steer_curr,
       fb_drive_vel, fb_drive_curr,
       pid_steer_out, pid_drive_out
   );

   // io.output_steer 和 io.output_drive 就是限制后的安全输出值，
   // 把它们转为 int16_t 丢进 CAN 缓冲区发给电机即可。
   ```

## 注意事项与调参

默认情况下，`PowerCtrl_Init()` 中写死了 RLS 已经拟合好的常数（$K_1 = 1.453e-07$, $K_2 = 1.23e-07$ 等）。如果你的新底盘结构、电机型号（例如从 3508 换成了 6020）发生了改变，建议在调试时打开 `RLS.c` 的宏或者手动添加 `RLS_Update(&RLS_Power_Info)` 进行在线拟合，待矩阵收敛后重新记录下常数并修改初始化函数。