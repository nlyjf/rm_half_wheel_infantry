---
name: autotune
description: 自动寻找最佳的底盘 PID 参数 (通过 SWD 内存直读)。
---

# autotune

这个 skill 用于自动寻找最佳的底盘 PID 参数。它会修改代码、编译、烧录，并通过 SWD 接口读取内存中的评分，以找到最佳参数组合。

## 工作原理

1. 遍历预设的 Kp, Kd 参数。
2. 修改 `application/chassis/chassis.c` 中的 PID 配置。
3. 调用 `mingw32-make` 编译并烧录。
4. 使用 PyOCD 通过 DAPLink 读取单片机内存，等待 `tune_finished` 标志位置 1，然后读取 `tune_score` 分数。
5. 找到得分最低的参数，将其写回代码并最终烧录。

## 使用方法

当用户要求“自动调参”或“优化底盘 PID”时，可以调用此 skill。
它会在后台运行一个 Python 脚本 (`.claude/autotune_core.py`)，该脚本会自动完成编译、烧录和内存读取的循环。

**注意**: 在运行此 skill 之前，请确保机器人已架空，以免发生危险！

## 执行命令

请使用 Bash 工具执行以下命令来启动调参：

```bash
C:\Users\44300\AppData\Local\Programs\Python\Python312\python.exe C:/Users/44300/Desktop/rm2026/half-wheel-infantry/.claude/autotune_core.py
```
