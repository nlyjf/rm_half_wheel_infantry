# Yaw/Chassis 异常现象排查记录

> 目的：保存当前已知现象、客观区别和阶段性推论，避免后续上下文压缩导致信息丢失。本文不把任何推论写死为结论；后续应以新的实测数据修正。

更新时间：2026-06-11

## 1. 背景

当前讨论的异常主要分成两类：

1. 离线 85% CAN1 高负载测试下的 yaw 异常。
2. 比赛现场的小陀螺后疯车异常。

用户判断：两类异常可能不是同一个直接诱因，但可能存在共同薄弱点；当前重点怀疑 yaw 电机发送/反馈链路问题。比赛时底盘不能控可能是额外问题，也可能是 yaw 反馈影响底盘坐标系后的表现。

## 2. 离线 85% CAN1 高负载测试现象

### 2.1 测试条件

- 85% CAN1 负载测试代码一直在使用。
- 用户所说“没拷代码”是指还没拷调试变量/没进入调试看变量，不是未烧录 85% 负载代码。
- 离线现象均应默认发生在 85% CAN1 高负载环境下，除非后续另有说明。

### 2.2 已观察现象

- 长时间 85% CAN1 高负载后，云台 yaw 会疯转。
- yaw 异常时，底盘侧 `chassis_live_watch.can_update_flag` 一直为 `1`。
  - 这表示底盘侧仍持续收到云台板发来的双板 CANComm 控制包。
  - 不能据此证明 yaw 电机 CAN 通信正常，只能说明 `cmd -> chassis` 这条 CANComm 包在当时没有明显中断。
- yaw 异常时，`hcan1.Instance->ESR` 观察为 `0`。
  - 暂未观察到典型 bus-off/error passive/error warning/TEC/REC 上升。
  - 这不排除发送邮箱延迟、yaw 控制帧延迟、反馈延迟、任务时序等非 ESR 直接体现的问题。
- 离线高负载 yaw 疯时，底盘通常还能控，云台 pitch 也能控，主要是 yaw 不行。
- 底盘运动方向会随着云台 yaw 转动而改变。
  - 用户说明底盘代码监听 yaw 电机/云台相对角，yaw 异常会影响底盘坐标变换。
  - 因此“底盘方向变”不等同于“底盘完全收不到控制”。
- 有一次重新上电后，云台直接开始顺时针疯转；当时底盘能控，pitch 能控，只有 yaw 不行。
- 有一次 85% 负载下，上电初期正常能控，约一分钟后底盘控不了。
  - 此现象需要进一步区分是双板通信断、底盘模式变成 `CHASSIS_ZERO_FORCE`/`CHASSIS_FIND_ZERO`、舵向找零状态异常，还是 yaw 坐标影响导致体感不可控。

### 2.3 离线现象的客观含义

目前离线 85% 负载现象更像“yaw 单轴或 yaw 链路异常”，而不是已被证明的整条双板通信中断：

- 支持点：`can_update_flag = 1`、底盘和 pitch 多数情况下仍可控。
- 不支持点：不能解释所有情况，尤其“一分钟后底盘控不了”的现象仍需单独定位。

## 3. 比赛现场疯车现象

### 3.1 已观察现象

- 两个舵轮车都出现过比赛疯车。
- 都是在小陀螺运行一段时间后出现：
  - 一个约五分钟后出现。
  - 一个约两分钟后出现。
- 两个车的小陀螺底盘旋转方向不一样，但云台 yaw 疯转方向都为逆时针。
  - 这提示云台疯转方向不简单由底盘小陀螺方向决定。
- 比赛疯的时候，底盘也控不了/动不了。
  - 这和离线 85% 下“底盘仍能控但方向变化”的情况不同。
- 一个车没有上视觉也出现类似问题。
  - 因此视觉/MiniPC 不应被视为唯一必要诱因。
- 被击杀后，底盘和云台都断电，但 MiniPC 仍有电。
- 复活重新上电后仍可能疯转，只有整车全部重新上电才恢复正常。
- 比赛完整故障目前离线还没有稳定完整复现。

### 3.2 比赛现象的客观含义

比赛现象比离线 85% 更像系统级或多因素问题：

- yaw 疯转是共同现象。
- 底盘也控不了是比赛现象中的关键差异。
- 比赛时可能同时存在 yaw 链路异常和底盘控制链路/底盘坐标系/保护状态异常。
- 因有车未上视觉也出现问题，视觉不是共同必要条件，但不排除某一台车上视觉/MiniPC 状态参与了具体表现。

## 4. 两类现象的相同点和不同点

| 项目 | 离线 85% 高负载 | 比赛疯车 |
|---|---|---|
| 触发条件 | 85% CAN1 负载长时间运行/上电后 | 小陀螺运行一段时间后 |
| yaw 是否异常 | 是 | 是 |
| yaw 疯转方向 | 出现过顺时针；方向不固定或未完全统计 | 两车均逆时针 |
| 底盘是否能控 | 多数描述为能控，但方向会随 yaw 变化；另有一次约一分钟后控不了 | 疯时底盘也控不了/动不了 |
| pitch 是否能控 | 通常能控 | 未完全确认 |
| 双板 CANComm | `chassis_live_watch.can_update_flag = 1` | 比赛时未知 |
| CAN ESR | 观察为 0 | 比赛时未知 |
| 视觉是否必要 | 不是当前离线核心变量 | 一个车没视觉也出现，视觉非必要条件 |
| 是否完整复现比赛现象 | 否，只复现部分相似现象 | 原始问题 |

## 5. 当前阶段性推论（待验证）

以下为合理推论，不是最终结论：

1. 比赛疯和离线 85% 疯可能不是同一个直接诱因。
   - 离线 85% 更像 CAN1 高负载诱发 yaw 局部异常。
   - 比赛更像小陀螺长期运行 + 现场干扰/供电/滑环/底盘运动等多因素诱发。
2. 两类现象可能共同触发同一个薄弱点：yaw 电机发送/反馈链路或 yaw 控制链路的异常处理不足。
3. 离线 85% 下 `can_update_flag = 1`，说明底盘接收云台命令的 CANComm 包没有明显断；这不排除 yaw RS05 控制帧/反馈帧出现延迟、丢失、保持旧命令或电机状态异常。
4. `ESR = 0` 使典型 bus-off/error passive 的可能性下降，但不能排除非硬错误计数可见的时序/邮箱/任务调度/电机内部保持命令问题。
5. 比赛时底盘“控不了”可能有多种解释：
   - 双板通信在比赛现场确实异常。
   - yaw 疯转导致底盘坐标系持续变化，驾驶员体感为控不了。
   - 底盘进入 `CHASSIS_ZERO_FORCE`、`CHASSIS_FIND_ZERO` 或其他保护状态。
   - 底盘本地电机/舵向找零/供电也出现独立异常。
6. 两车比赛 yaw 都逆时针，而离线出现过顺时针，提示两类故障路径可能并不完全相同；也可能是故障发生时最后一帧力矩、反馈误差方向或小陀螺场景导致方向不同。

## 6. 后续最需要验证的问题

### 6.1 yaw 是“被命令疯转”还是“无命令仍疯转”

疯转瞬间应记录/Live Watch：

- `yaw_axis.total_torque_nm`
- `yaw_axis.impedance_torque_nm`
- `yaw_axis.pos_ref_deg`
- `yaw_axis.pos_fb_deg`
- `yaw_axis.vel_fb_deg_s`
- `yaw_motor->motor_controller.pid_ref`
- `yaw_motor->measure.velocity`
- `yaw_motor->measure.torque`
- `yaw_motor->daemon->temp_count`
- `yaw_motor->stop_flag`

判断：

- 若 `yaw_axis.total_torque_nm` 很大，说明上层控制器正在主动命令 yaw 转，需要查 yaw_ref/yaw_fb/控制误差/反馈方向。
- 若 `yaw_axis.total_torque_nm` 或 `pid_ref` 接近 0，但电机仍转，说明电机发送链路、RS05 保持旧命令或电机内部状态更可疑。

### 6.2 急停/停止时 yaw 是否真的收到 0 力矩

建议验证：

- 急停时是否执行 `RSMotorStop(yaw_motor)` 或发送 0 力矩。
- 急停后 yaw 若能停，说明上层命令仍能影响电机。
- 急停后 yaw 若不停，优先查 yaw 电机发送链路/电机保持命令。

### 6.3 比赛“底盘控不了”的真实状态

下次复现应记录底盘侧：

- `chassis_live_watch.can_update_flag`
- `chassis_live_watch.chassis_mode`
- `chassis_live_watch.raw_offset_angle`
- `chassis_live_watch.offset_angle`
- 左右舵向 `find_zero_flag`
- 底盘是否进入 `CHASSIS_ZERO_FORCE` 或 `CHASSIS_FIND_ZERO`

目标是区分：

- 底盘没收到命令。
- 收到了零力/急停命令。
- 进入找零/保护。
- 命令正常但 yaw offset 乱导致方向不可控。

### 6.4 继续观察 CAN 状态，但不要只依赖 ESR

已观察 `ESR = 0`，后续仍可看：

- `hcan1.ErrorCode`
- `hcan1.Instance->ESR`
- CAN 发送失败/邮箱满计数（如后续加入）
- yaw RS05 daemon/lost 状态

但当前判断不应只用 ESR 排除所有 CAN 相关问题。

## 7. 当前建议的调试方向

1. 优先定位 yaw 电机链路：疯转时上层是否仍在给 yaw 非零力矩。
2. 对 yaw 增加可观测量，而不是先大改控制算法。
3. 对比赛底盘控不了单独建立判断链路，避免把“底盘坐标随 yaw 乱变”误判成“底盘命令断”。
4. 后续若要改代码，应尽量先加保护和观测：
   - yaw 反馈超时保护。
   - yaw 输出力矩限幅。
   - CAN 发送失败计数。
   - yaw stop/zero-force 时确保发送 0 力矩或进入可靠停止状态。


## 8. 2026-06-11 最新关键观测：ref/fb 跨多圈导致 yaw 力矩爆炸

### 8.1 高负载小陀螺复现时的新观测

在 85% CAN1 高负载、小陀螺相关复现中，用户进一步观察到：

- 小陀螺疯云台时，`yaw_axis.total_torque_nm` 到了约 `2000`，`yaw_motor->motor_controller.pid_ref` 也很大。
- 这说明本次异常中，上层控制器正在主动命令 yaw 输出大力矩；不是 RS05 在上层给 0 的情况下自己保持旧命令。
- 某次停止小陀螺时，`total_torque_nm` 和 `pid_ref` 都变小，云台从逆时针往右修正后停止，没有继续疯转。
  - 这进一步说明该次 `RSMotorSetRef -> RSMotorTask -> RS05` 发送链路是有效的，电机响应了上层输出变化。
- 关键数据：
  - `yaw_axis.pos_ref_deg ≈ 32°`
  - `yaw_axis.pos_fb_deg ≈ 6000°`
- 当前 `Axis_Update()` 中位置误差直接计算为：

```c
float err_pos = axis->pos_ref_deg - axis->pos_fb_deg;
```

因此此时：

```text
err_pos = 32 - 6000 = -5968 deg
```

若 `YAW_MIT_KP ≈ 0.4`，仅比例项就约为：

```text
0.4 * -5968 ≈ -2387 Nm
```

这与实测 `total_torque_nm` 到 2000 量级完全对应。

### 8.2 更新后的直接原因判断

对于这次高负载小陀螺 yaw 疯转，直接原因已较明确：

> yaw 控制使用多圈 `YawTotalAngle` 作为反馈，但 `Axis_Update()` 的最终位置误差没有在 `wrap_enable` 下折算到同一圈/最短角误差，导致 `ref≈32°` 与 `fb≈6000°` 直接相减，产生几千度误差和几千 Nm 量级的上层力矩。

这不是本次现象中 RS05 “没收到 0 力矩仍自己转”的表现；至少本次抓到的数据属于“上层主动命令转”。

### 8.3 为什么急停再解除能恢复

急停/零力时，cmd 层会使参考 seed 失效：

```c
InvalidateGimbalReferenceSeed();
```

该函数会清：

```c
gimbal_ref_seeded = 0;
yaw_ref_shape_state.initialized = 0;
pitch_ref_shape_state.initialized = 0;
```

解除急停后，`SeedGimbalReferencesFromFeedbackIfNeeded()` 会重新执行：

```c
gimbal_cmd_send.yaw_ref = gimbal_fetch_data.gimbal_imu_data.YawTotalAngle;
```

因此急停恢复后通常会变成：

```text
pos_ref ≈ 当前 YawTotalAngle
pos_fb  ≈ 当前 YawTotalAngle
err ≈ 0
```

所以用户观察到“急停后再解除急停又能控”，可以由 ref/fb 重新 seed 到同一圈解释。这不是根因消失，而是急停流程临时重新对齐了参考值。

### 8.4 为什么 ref 有时是 1800/多圈，有时是 32

`yaw_ref` 有两类路径：

1. 发生 seed/reset 时：

```c
gimbal_cmd_send.yaw_ref = gimbal_fetch_data.gimbal_imu_data.YawTotalAngle;
```

此时若当前 `YawTotalAngle` 为 1800 或 6000，`refdeg` 就会更新到对应多圈值。

2. 未发生 seed/reset 时：

手动控制只在旧参考上积分：

```c
gimbal_cmd_send.yaw_ref += yaw_vel_deg_s * CMD_REF_DT;
```

如果没有 yaw 输入或输入很小，`yaw_ref` 可能长期停留在早期值（例如 32°）。

此外，当前 `ApplyGimbalReferenceShaping()` 的同圈对齐逻辑为：

```c
gimbal_cmd_send.yaw_ref = align_yaw_to_same_turn(
    gimbal_cmd_send.yaw_ref,
    yaw_ref_shape_state.initialized ? yaw_ref_shape_state.pos_deg : gimbal_fetch_data.gimbal_imu_data.YawTotalAngle);
```

当 `yaw_ref_shape_state.initialized == 1` 时，对齐参考是 `yaw_ref_shape_state.pos_deg`，不是当前 `YawTotalAngle`。如果 shape state 也在 32° 附近，则：

```text
align_yaw_to_same_turn(32, 32) = 32
```

它不会把 ref 对齐到当前 6000° 附近。于是就可能出现：

```text
refdeg = 32
fbdeg  = 6000
```

### 8.5 为什么离线 75% 不发生、85% 发生，而比赛 75% 也发生

当前更合理的解释：

- `Axis_Update()` 不 wrap 是共同放大器/底层缺陷。
- 但触发 `ref` 和 `fb` 跨很多圈的诱因可以不同。

离线 85%：

```text
CAN1 高负载/时序压力
    -> yaw 控制、反馈或状态更新更容易滞后/不同步
    -> 小陀螺期间 ref/fb 更容易脱圈
    -> 触发 Axis_Update 直接相减 bug
```

离线 75%：

```text
通信/时序压力较小
    -> 可能未让 ref/fb 同时满足“fb 多圈累计、ref 仍旧圈”的触发条件
    -> 因此未复现
```

比赛 75%：

```text
理论负载 75%
    + 真实小陀螺运动
    + 滑环持续转动/震动/撞击
    + 大电流/供电/地线干扰
    + 可能的 CAN 错误重发
    + 底盘状态异常
    -> 实际诱发能力可能不低于离线 85%
    -> 同样可能让 ref/fb 跨圈
    -> 触发同一个 Axis_Update 不 wrap 放大器
```

因此：

> CAN 负载不是根因本身，而是诱因之一。比赛 75% 和离线 85% 可以通过不同诱因触发同一个 yaw 误差不 wrap 问题。

### 8.6 “先底盘死，然后云台才转”的新解释

用户重新复盘比赛现象后认为：比赛时可能是先底盘死/控不了，然后云台才开始转。

这提示比赛路径可能与离线 85% 不完全相同：

```text
底盘控制链路/底盘状态先异常
    -> 小陀螺状态突然中断或底盘坐标/模式异常
    -> cmd/chassis/gimbal 状态不同步
    -> yaw_ref 未重新 seed 到当前 YawTotalAngle
    -> YawTotalAngle 已累计很多圈
    -> Axis_Update 直接 ref - fb
    -> yaw 输出爆炸并逆时针疯转
```

也可能是底盘并非完全没有命令，而是 yaw 疯转/offset 变化导致底盘坐标系持续旋转，驾驶员体感为“控不了”。这仍需通过底盘侧变量确认。

## 9. Git 提交追踪：相关逻辑是谁引入的

### 9.1 `Axis_Update()` 中误差直接相减

当前位置：`modules/axis/axis.c`

```c
float err_pos = axis->pos_ref_deg - axis->pos_fb_deg;
```

`git blame` 结果：

```text
f9645a6f  TRW  2026-05-03 12:22:48
提交信息：封装代码，云台运动效果不变
```

该提交新增了整个 `modules/axis/axis.c`。也就是说：

> `Axis_Update()` 最终位置误差不做 yaw wrap，是 TRW 在 `f9645a6f` 引入 Axis 模块时带入的。

需要注意：同一文件中 `Axis_SetReference()` 对目标变化有 wrap，但 `Axis_Update()` 最终力矩误差没有 wrap。因此 `wrap_enable` 当前没有保护最终 `err_pos`。

### 9.2 `yaw_ref_shape_state` 和 seed/reference shaping 逻辑

`SeedGimbalReferencesFromFeedbackIfNeeded()`、`yaw_ref_shape_state`、`ApplyGimbalReferenceShaping()` 的主要机制由以下提交引入：

```text
66dd9c27  scj  2026-04-16 22:11:52
提交信息：Refactor: align gimbal reference feedback and derivative tracking
Co-Authored-By: Claude Sonnet 4.6
```

其中当前同圈对齐的核心逻辑：

```c
yaw_ref_shape_state.initialized ? yaw_ref_shape_state.pos_deg : gimbal_fetch_data.gimbal_imu_data.YawTotalAngle
```

来源也是该提交。

后续相关修改：

```text
f0ef0ea  scj  2026-04-25  Update vision aiming control
c88d1aed TRW  2026-05-06  添加注释
```

这些后续提交调整了视觉/直接导数/注释等，但 `yaw_ref_shape_state` 优先作为对齐参考的机制主要来自 `66dd9c27`。

### 9.3 客观归因

- 如果问“最终 `err = ref - fb` 不 wrap 是谁引入的”：`f9645a6f`，TRW。
- 如果问“为什么 ref 有时停在 32，而不是当前 6000”：与 `66dd9c27` 引入的 seed/reference shaping 状态机有关。
- 完整故障是两者叠加：

```text
cmd 层 ref 可能停在旧圈
    +
axis 层最终误差不 wrap
    -> ref=32, fb=6000, err=-5968
    -> yaw total_torque_nm 到 2000 量级
```

## 10. 更新后的修复优先级

### 10.1 必修：Axis 层 yaw 误差 wrap

最稳妥的根修应在 `Axis_Update()` 中，对 `wrap_enable` 的轴将最终位置误差折算到最短角误差：

```c
float err_pos = axis->pos_ref_deg - axis->pos_fb_deg;
if (axis->control.wrap_enable)
{
    while (err_pos > 180.0f)
        err_pos -= 360.0f;
    while (err_pos < -180.0f)
        err_pos += 360.0f;
}
```

这样即使 cmd 层漏掉同圈对齐，也不会让多圈差值直接进入力矩计算。

### 10.2 建议：cmd 层在关键状态切换时重新对齐 yaw_ref

包括：

- 退出小陀螺。
- 检测到底盘通信/底盘状态异常。
- 从 `GIMBAL_ZERO_FORCE` 恢复。
- yaw_ref_shape_state 与当前 YawTotalAngle 跨圈过大时。

但 cmd 层修复应视为补充，不能替代 Axis 层 wrap。

### 10.3 建议：yaw 输出限幅

即使内部出现异常，也不应允许上层 `total_torque_nm` 达到 2000 后再依赖 RS05 层限幅。应考虑在 yaw 输出前增加合理力矩限幅，用于防止疯转扩大。

## 11. 当前最新结论

截至本记录更新，最清晰的结论是：

> 高负载小陀螺 yaw 疯的直接原因已基本定位为 yaw 多圈反馈 `YawTotalAngle` 与 yaw_ref 不同圈时，`Axis_Update()` 最终位置误差未 wrap，导致几千度误差和 2000 Nm 量级上层输出。CAN 高负载和比赛工况不是根因本身，而是不同的诱发条件。比赛中“先底盘死后云台转”提示比赛路径还包含底盘控制链路/底盘状态异常，但最终云台疯转仍可能由同一个 yaw wrap 缺陷放大。

## 12. 2026-06-11 追加观测：小陀螺停止时 fb 继续增大、ref 不动，急停恢复后 ref 重新 seed 到 54910

### 12.1 新现象

用户进一步观察到：

- 小陀螺停止的时候，`yaw_axis.pos_fb_deg` 仍一直变大。
- 同时 `yaw_axis.total_torque_nm` 也一直增大。
- `yaw_axis.pos_ref_deg` 没有明显反应/没有跟随当前 feedback 对齐。
- 用户急停后，再解除急停，发现 `yaw_axis.pos_ref_deg` 变成了约 `54910`，随后 yaw 恢复正常。

### 12.2 对现有判断的加强

该现象进一步支持“ref/fb 跨多圈 + Axis_Update 不 wrap”的链路：

```text
小陀螺停止/状态变化
    -> fbdeg 继续按 YawTotalAngle 多圈累计增大
    -> refdeg 仍停在旧 shape/ref 状态，没有重新 seed 到当前 fb
    -> err_pos = refdeg - fbdeg 的绝对值越来越大
    -> total_torque_nm 随误差继续增大
    -> 急停使 gimbal_ref_seeded 和 yaw_ref_shape_state 失效
    -> 解除急停后 SeedGimbalReferencesFromFeedbackIfNeeded() 执行
    -> refdeg 被重新设置为当前 YawTotalAngle（约 54910）
    -> ref/fb 回到同一圈附近，yaw 恢复正常
```

因此该现象不是反驳，而是强化了以下判断：

> 正常运行/小陀螺退出过程中，cmd/reference shaping 层没有自动把 yaw_ref 重新对齐到当前多圈 YawTotalAngle；急停恢复能正常，是因为急停触发了重新 seed。真正必须修的是 Axis 层对 `wrap_enable` 轴的最终误差 wrap，防止旧 ref 与多圈 fb 直接相减。

### 12.3 额外注意

`refdeg = 54910` 本身并不异常，它说明急停恢复后 ref 已经被 seed 到当前累计多圈 `YawTotalAngle` 附近。异常的是急停前：fb 已经累计到很大，而 ref 没有同圈对齐，且 Axis 层直接相减。

## 13. 2026-06-11 后续验证现象：wrap 不是唯一问题，存在多问题叠加

### 13.1 小陀螺 ref 跟随当前反馈的临时验证失败

曾做临时验证：在 `CHASSIS_ROTATE` 小陀螺模式下，每周期把：

```c
gimbal_cmd_send.yaw_ref = gimbal_fetch_data.gimbal_imu_data.YawTotalAngle;
yaw_ref_shape_state.pos_deg = gimbal_cmd_send.yaw_ref;
yaw_ref_shape_state.vel_deg_s = 0.0f;
yaw_ref_shape_state.acc_deg_s2 = 0.0f;
yaw_ref_shape_state.initialized = 1;
ZeroGimbalReferenceDerivatives();
gimbal_ref_seeded = 1;
```

用于验证“小陀螺期间 ref 不更新是否导致 yaw 疯转”。

新现象：

- 加该临时逻辑后，`fbdeg` 在 `120~190` 附近跳。
- `refdeg` 仍没有按预期稳定更新/或者被后续 shaping 状态影响。
- 云台出现左右摆头。
- 因此该临时验证逻辑已撤回。

阶段判断：

> 简单每周期强行 `yaw_ref = YawTotalAngle` 会与当前 reference shaping / wrap 边界 / 模式逻辑发生冲突，不适合作为直接修复。小陀螺 ref 不更新是重要诱因，但不是简单粗暴跟随 feedback 就能解决。

### 13.2 YAW_TORQUE_DIR 反向验证失败

曾临时将 yaw 输出方向从原本：

```c
#define YAW_TORQUE_DIR (-1.0f)
```

改为：

```c
#define YAW_TORQUE_DIR (1.0f)
```

新现象：

- 改成 `+1.0f` 后，上电就转。
- 用户判断方向反了。

阶段判断：

> 当前硬件下 `YAW_TORQUE_DIR = -1.0f` 更可能是正确方向。持续疯转不能简单归因为该方向宏取反。

### 13.3 Axis wrap 修复曾生效，但后续文件状态出现过被覆盖/撤销

曾加入 Axis 层最终误差 wrap：

```c
float err_pos = axis->pos_ref_deg - axis->pos_fb_deg;
if (axis->control.wrap_enable) {
    while (err_pos > 180.0f)
        err_pos -= 360.0f;
    while (err_pos < -180.0f)
        err_pos += 360.0f;
}
```

曾观察到：

- wrap 后，原先 `ref=32, fb=6000` 导致的 `total_torque_nm≈2000` 被压低。
- `nm` 从上千量级变成几十量级，例如 `60 ~ -40` 跳动。
- 这说明 wrap 对“多圈误差爆炸”这一部分是有效的。

但后续检查当前 `axis.c` 时，发现 wrap 代码一度不在当前文件中，`Axis_Update()` 又变回：

```c
float err_pos = axis->pos_ref_deg - axis->pos_fb_deg;
```

阶段判断：

> wrap 是必要保护，但不是唯一问题；同时调试中要注意确认当前烧录/当前文件状态，避免基于已被撤销的代码判断现象。

### 13.4 RS05/灵足电机最终力矩限幅验证

为保护机械，曾将 RS05 最终发送力矩从硬件范围 `±5.5Nm` 临时降到 `±1.5Nm`：

```c
LIMIT_MIN_MAX(set, -1.5f, 1.5f);
```

用户反馈：

- 速度看起来仍然和 `5.5Nm` 时差不多快。

随后进一步降到 `±0.2Nm`：

```c
LIMIT_MIN_MAX(set, -0.2f, 0.2f);
```

后续现象：

- 当前程序上电 yaw 控不了，并且会慢慢加速转。
- 急停再解除急停后，yaw 仍然会加速转。

阶段判断：

- `±0.2Nm` 持续同方向输出仍可能让低惯量 yaw 慢慢加速，因此“还会加速”不一定说明限幅无效。
- 但如果急停期间 yaw 仍加速，则需要优先验证 `GIMBAL_ZERO_FORCE -> RSMotorStop -> set=0 -> RSMotorMITControl(..., torque=0)` 这条链路是否真实生效。
- 仅看上层 `yaw_axis.total_torque_nm` 或 `pid_ref` 不能确认实际发给电机的 `set`，因为 `set` 是 `RSMotorTask()` 的局部变量并在底层限幅后发送。

### 13.5 RS05/灵足电机代码中的“旧 ref 保留”和 stop 行为

当前 RS05 逻辑中存在：

```c
void RSMotorSetRef(RSMotorInstance *motor, float ref)
{
    motor->motor_controller.pid_ref = ref;
}
```

因此若上层不再调用 `RSMotorSetRef()`，`motor_controller.pid_ref` 会保留上一次值。

`RSMotorTask()` 每 1ms 读取该值：

```c
pid_ref = motor->motor_controller.pid_ref;
```

但若 `stop_flag == MOTOR_STOP`，代码会强制：

```c
PIDReset(...);
set = 0.0f;
```

并继续发送：

```c
RSMotorMITControl(motor, 0.0f, 0.0f, 0.0f, 0.0f, set);
```

阶段判断：

- RS 层确实存在 `pid_ref` 保留上一次值的路径。
- 但按代码设计，Stop 状态下应每 1ms 发 0 力矩。
- 如果急停期间仍持续加速，应检查：
  - `gimbal_cmd_recv.gimbal_mode` 是否真为 `GIMBAL_ZERO_FORCE`。
  - `yaw_motor->stop_flag` 是否真为 `MOTOR_STOP`。
  - `RSMotorTask()` 是否仍在运行并发 0 力矩。
  - CAN 发送是否成功。
  - RS05 电机是否保持上一帧命令/进入异常模式。

### 13.6 上电/Debug 下载与整车冷启动现象不同

用户观察到：

- 底盘不变，下载云台代码进 debug 调试后，云台头会左右动。
- 重新上电后，yaw 控不了。

阶段判断：

> Debug 下载复位与整车冷上电初始条件不同。debug 下载时可能只有云台 MCU 复位，而底盘、RS05、电机模式、CAN 总线状态并未完全重置；整车冷上电时所有设备同时重启，暴露的是另一套初始化时序问题。因此这两个现象不能简单等价。

当前可疑链路：

- `RSMotorInit()` 中初始化时直接发送 `RS_CMD_MOTOR_MODE`。
- RS05 可能在上层 yaw_ref / IMU feedback / message center 数据稳定前已进入响应模式。
- cmd 侧 yaw_ref seed 依赖 `gimbal_feed` 中的 `YawTotalAngle` 是否已经有效。
- gimbal 侧进入 `GIMBAL_GYRO_MODE` 后立即 `RSMotorEnable(yaw_motor)` 并根据 `gimbal_cmd_recv.yaw_ref` 计算输出。

### 13.7 当前综合判断更新

截至当前现象，不能把问题简化为单一 wrap bug。

较合理的说法是：

> 该 yaw 异常是多个问题叠加形成的系统性问题。Axis 层最终误差不 wrap 是明确存在的放大器，能解释 `ref=32, fb=6000, total_torque_nm≈2000` 的爆炸现象；但即使限制力矩、尝试 ref 跟随、验证方向后，仍出现上电摆头、急停恢复不稳定、ref 不更新、底层发送/电机状态可疑等现象，说明还存在启动时序、yaw_ref seed、reference shaping、小陀螺状态、RS05 旧命令/stop 链路等多个问题叠加。

后续不应只验证一个点，应按层分开：

1. **底层安全层**：RS05 是否能在任何状态可靠收到 0 力矩；必要时在 `RSMotorTask()` 中强制 `set=0` 做硬验证。
2. **Axis 控制层**：恢复并保留 `wrap_enable` 下最终 `err_pos` wrap；否则多圈 feedback 会放大任何上层异常。
3. **cmd/reference 层**：查 yaw_ref seed、yaw_ref_shape_state、急停恢复、小陀螺退出时 ref 为什么不更新或不重新对齐。
4. **启动时序层**：查冷上电和 debug 下载时 RS05 使能、gimbal_cmd_recv、gimbal_feed、IMU YawTotalAngle 的先后顺序。
5. **底盘比赛现象层**：比赛“先底盘死后云台转”可能是另一诱因，需单独确认底盘模式、CANComm update、舵向找零和 yaw offset。

## 14. 2026-06-14 最终补充：多层修补仍未稳定，决定不继续修原云台控制逻辑

### 14.1 后续修补尝试

在确认 `ref/fb` 多圈差值会导致 yaw 输出爆炸后，尝试了以下最小修补：

1. `Axis_Update()` 最终位置误差 wrap：

```c
float err_pos = axis->pos_ref_deg - axis->pos_fb_deg;
if (axis->control.wrap_enable) {
    while (err_pos > 180.0f)
        err_pos -= 360.0f;
    while (err_pos < -180.0f)
        err_pos += 360.0f;
}
```

2. `Axis_SetReference()` 中 yaw 多圈目标相对上一目标的最短路径 wrap。

3. `speed_planner()` 中 `current_target - last_target` 的多圈 diff wrap。

4. 曾临时将 RS05 最终发送力矩限制到 `±1.5Nm`，后又降到 `±0.2Nm`，用于保护机械和验证输出链路。

5. 曾临时将 yaw 输出强制为 0，用于验证是否是 RS05 自身/使能/CAN 发送导致疯转。

### 14.2 新实验结论

最新实验显示：

- 将 yaw 正常输出接回，即：

```c
RSMotorSetRef(yaw_motor, YAW_TORQUE_DIR * yaw_axis.total_torque_nm);
```

即使加入了 Axis 层、planner 层等多处 wrap 修复，yaw 仍然会疯/上电左右摆头/控不了。

- 将 yaw 保持使能但输出 0：

```c
RSMotorSetRef(yaw_motor, 0.0f);
```

则 yaw 不再疯。

因此可以确认：

> 当前疯转不是 RS05 电机使能后自己无故发力，也不是 CAN 无法发送 0 力矩；而是原云台 yaw 控制逻辑在某些状态下仍会给出错误或不稳定的控制输出。

### 14.3 对原控制逻辑的综合判断

截至目前，原云台 yaw 控制逻辑暴露出多个互相耦合的问题：

1. `yaw_ref` 同时承担多种职责：
   - 反馈 seed 结果。
   - 遥控器速度积分状态。
   - 视觉目标角。
   - reference shaping 输入/输出。
   - 最终发给 gimbal 的控制目标。

2. 遥控器逻辑会直接更新 `yaw_ref`：

```c
gimbal_cmd_send.yaw_ref += yaw_vel_deg_s * CMD_REF_DT;
```

这使输入层、参考状态层、输出层混在同一个变量里。

3. `yaw_ref_shape_state` 与当前 `YawTotalAngle` 的同圈关系不总是可靠，导致 `refdeg` 有时停留在旧值（如 32°），而 `fbdeg` 已经累计到几千/几万度。

4. 急停/恢复能够临时修好，是因为它触发了 seed 失效和重新 seed：

```text
gimbal_ref_seeded = 0
yaw_ref_shape_state.initialized = 0
解除急停后 yaw_ref = 当前 YawTotalAngle
```

这说明急停并非解决根因，只是偶然重新对齐了参考。

5. 小陀螺期间 `refdeg` 不更新可能符合“保持世界系 yaw”的原始意图，但在当前代码结构和高负载/比赛工况下会放大状态不同步问题。

6. 尝试在小陀螺中强行 `yaw_ref = YawTotalAngle` 会导致新的左右摆头，说明原 reference shaping / 模式状态机已经高度耦合，不能简单插入一行跟随反馈解决。

7. Axis 层 wrap 和 planner 层 wrap 是必要保护，但不足以让原系统稳定，因为上层参考生成、使能时序、速度/前馈/状态保持仍可能输出不合理 yaw torque。

8. RS05 层存在 `pid_ref` 保留上一次值的特性，但 stop 状态理论上会每 1ms 发送 0 torque；而“强制 yaw 输出 0 后不疯”说明底层 0 torque 链路基本可用。

### 14.4 当前保守安全改动

为防止机械继续被原控制逻辑带疯，当前将 yaw 输出改为：

```c
if (yaw_enable_mit)
{
    // 临时安全策略: yaw保持使能但不输出力矩, 避免当前控制逻辑导致疯转。
    RSMotorSetRef(yaw_motor, 0.0f);
}
```

该改动目的不是修复云台 yaw 控制，而是临时切断原 yaw 控制输出，保护机械并验证底层发送链路。

### 14.5 最终决策

综合所有现象和尝试后，当前决定：

> 不继续在原有云台 yaw 控制代码上打补丁；原逻辑耦合过重、状态路径复杂、修一个点容易引入另一个问题。后续计划重新设计/重写云台 yaw 力控代码。

新的云台力控代码应至少满足：

1. 输入命令、参考轨迹状态、最终控制目标分离。
2. yaw 多圈角处理在参考层、planner 层、控制误差层都有一致定义。
3. 模式切换、小陀螺、急停、恢复、冷上电有明确的 yaw_ref 初始化和状态重置规则。
4. yaw 输出有明确的上层安全限幅，不能依赖电机协议硬限幅兜底。
5. yaw stop/zero-force 能可靠发送 0 torque，并可观测底层实际发送命令。
6. 调试变量应直接暴露：`yaw_ref`、`yaw_fb`、`err_pos_wrapped`、`vel_ref`、`vel_fb`、`torque_cmd_raw`、`torque_cmd_limited`、`yaw_mode_state`。
7. 小陀螺时云台行为需明确选择：保持世界系 yaw、跟随底盘、还是零力/低阻尼，不应由遥控器积分状态和 shaping 状态隐式决定。

## 15. 工程总结：代码规范与降低耦合

本次问题暴露出的核心工程教训是：云台控制代码不能继续依赖多个模块隐式修改同一个状态变量，也不能把输入、状态、控制目标、输出混在一起。

后续重写或重构时应重点做到：

1. **职责分离**
   - 遥控器只产生输入命令，例如 yaw 速度命令。
   - 视觉只产生视觉目标或补偿量。
   - reference generator 单独维护参考轨迹状态。
   - gimbal control 只消费明确的参考和反馈，输出力矩。
   - motor driver 只负责协议打包、限幅、发送和反馈解析。

2. **减少共享可变状态**
   - 避免多个模块同时读写 `yaw_ref` 这类核心变量。
   - 不要让 `yaw_ref` 同时承担 seed 结果、遥控器积分状态、视觉目标、shaping 状态和最终控制目标。
   - 必要状态应集中在明确的状态机结构体中，由单一模块负责更新。

3. **明确模式切换边界**
   - 急停、恢复、小陀螺、普通跟随、视觉、自瞄等模式切换时，应明确规定：
     - yaw_ref 如何初始化。
     - planner 状态是否清零。
     - 是否保持世界系 yaw。
     - 是否跟随底盘。
     - 是否零力或低阻尼。
   - 不应依赖“某个函数顺手 reset seed”这种隐式副作用。

4. **统一角度语义**
   - 明确区分：
     - 单圈角。
     - 多圈角。
     - 世界系 yaw。
     - 底盘系 yaw。
     - 云台相对底盘 yaw。
   - 每一层都应明确输入输出单位和坐标系。
   - wrap 应在参考层、规划层、控制误差层保持一致。

5. **控制输出必须有安全边界**
   - 上层控制输出必须有限幅，不能让几百/几千 Nm 级别的错误值传到 motor 层再由协议硬限幅兜底。
   - stop/zero-force 状态必须能可靠发送 0 torque。
   - 电机使能前应确认参考和反馈已经有效。

6. **增强可观测性**
   - 核心调试量应能直接 Live Watch 或日志输出：
     - raw yaw_ref。
     - shaped yaw_ref。
     - yaw_fb。
     - wrapped err_pos。
     - vel_ref / vel_fb。
     - torque_raw / torque_limited。
     - gimbal mode / chassis mode。
     - motor stop_flag / pid_ref / actual send torque。
   - 避免只看到最终现象，看不到是哪一层先出错。

7. **最小化跨层副作用**
   - cmd 层不应直接依赖 gimbal 内部状态。
   - gimbal 控制层不应修改 cmd 的内部 reference state。
   - motor 层不应隐藏旧命令保留行为，stop/enable 状态应清楚可见。

最终原则：

> 后续云台力控代码应以“分层清晰、状态单一归属、角度语义统一、输出有安全边界、调试量可观测”为目标，避免继续在高耦合旧代码上叠补丁。

<span style="color: red; font-weight: bold;">Fable 5 说的：AI 可以替你写代码，但是不能替你懂代码。</span>
