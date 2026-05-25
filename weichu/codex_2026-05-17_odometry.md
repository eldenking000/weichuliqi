# Codex 开发日志：Odometry 第一版与编码器排查

日期：2026-05-17  
工程路径：`E:\weichu\blue`

## 1. 本次目标

本次工作的目标是完成 STM32 小车项目开发任务表中的第 2 个任务：正式实现第一版 odometry，用左右轮编码器和差速运动学估计：

- `x`
- `y`
- `theta`

本次明确不做 SLAM、OGM、A*、scan matching，只为后续地图、规划、Return-to-Start 建立可靠的位姿输入。

## 2. 新增与修改的代码

### 2.1 新增 odometry 模块

新增文件：

- `E:\weichu\blue\Core\Inc\odometry.h`
- `E:\weichu\blue\Core\Src\odometry.c`

实现内容：

- `Odometry_Init()`
- `Odometry_Reset(float x_mm, float y_mm, float theta_rad)`
- `Odometry_Update(int32_t left_delta_ticks, int32_t right_delta_ticks, uint32_t now_ms)`
- `Odometry_GetPose()`
- `Odometry_CopyToRobotStatus(RobotStatus_t *status)`

差速模型：

```c
left_mm  = left_delta_ticks  * mm_per_tick;
right_mm = right_delta_ticks * mm_per_tick;

ds = (left_mm + right_mm) * 0.5f;
dtheta = (right_mm - left_mm) / WHEEL_BASE_MM;
theta_mid = theta + dtheta * 0.5f;

x += ds * cosf(theta_mid);
y += ds * sinf(theta_mid);
theta = normalize(theta + dtheta);
```

`theta` 当前归一化到 `-pi ~ +pi`，所以 telemetry 中 `TH` 会在 `-180 deg ~ +180 deg` 间环绕。

### 2.2 robot_state 扩展

修改文件：

- `E:\weichu\blue\Core\Inc\robot_state.h`
- `E:\weichu\blue\Core\Src\robot_state.c`

在已有 `Odometry_t` 基础上新增调试字段：

- `theta_deg`
- `left_distance_mm`
- `right_distance_mm`
- `center_distance_mm`
- `left_delta_ticks`
- `right_delta_ticks`
- `update_ms`
- `valid`

保留原有：

- `x`
- `y`
- `theta`
- `v_linear`
- `v_angular`
- `distance`

### 2.3 main.c 接入 odometry

修改文件：

- `E:\weichu\blue\Core\Src\main.c`

接入点位于 `App_UpdateEncoder()`，保持原有 20 ms 周期：

```c
Encoder_Update();
EncoderState_t enc = Encoder_GetState();

Odometry_Update(enc.left_delta, enc.right_delta, now);
Odometry_CopyToRobotStatus(&g_robot_status);
```

没有把 odometry 放进中断。

### 2.4 蓝牙 telemetry 扩展

修改文件：

- `E:\weichu\blue\Core\Src\bluetooth.c`

新增输出字段：

```text
X=...
Y=...
TH=...
```

格式：

```text
X=%.0f,Y=%.0f,TH=%.1f
```

同时将 `BT_TX_BUF_SIZE` 从 `220` 增加到 `280`，继续使用 `snprintf` 防止溢出。

## 3. 编码器问题排查过程

### 3.1 初始现象

odometry 接入后，悬空测试发现：

- 手动转左轮：`X/Y/TH` 没有变化
- 手动转右轮：`X/Y/TH` 明显变化

进一步看 telemetry：

- 手动转左轮：`LENC/RENC` 都不变
- 手动转右轮：只有 `RENC` 变化

结论：odometry 模块已接入，但左编码器数据没有进入 `EncoderState.left_delta`。

### 3.2 定位到左编码器接线与固件不匹配

当前固件原始认为左编码器为 TIM3：

```text
TIM3_CH1 = PB4 = D5
TIM3_CH2 = PA7 = D11
```

实际接线一开始被误报，后确认实际为：

```text
E1A -> D12 / PA6
E1B -> D11 / PA7

E2A -> D7 / PA8
E2B -> D8 / PA9
```

右编码器 E2 与固件匹配：

```text
E2A -> D7 / PA8 / TIM1_CH1
E2B -> D8 / PA9 / TIM1_CH2
```

左编码器 E1 不匹配，因为固件等待：

```text
PB4 + PA7
```

而硬件实际给的是：

```text
PA6 + PA7
```

同时 `PA6` 在当前工程中还被配置为 `ADC1_IN6`，因此不推荐继续把 `D12/PA6` 用作左编码器。

### 3.3 最终接线修正

采用最小风险方案：放弃 D12，将 `E1A` 改接到 `D5`。

当前推荐接线：

```text
左编码器：
E1A -> D5  / PB4 / TIM3_CH1
E1B -> D11 / PA7 / TIM3_CH2

右编码器：
E2A -> D7 / PA8 / TIM1_CH1
E2B -> D8 / PA9 / TIM1_CH2
```

这样避免改动 ADC/PA6，也避免破坏电池/电位器采样相关代码。

### 3.4 固件侧编码器配置调整

左编码器 TIM3 最终配置为双通道：

```c
sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
sConfig.IC1Filter = 8;
sConfig.IC2Filter = 8;
```

并对 TIM3 的 `PB4/PA7` 加内部上拉：

```c
GPIO_InitStruct.Pull = GPIO_PULLUP;
```

右编码器 TIM1 后来也改为双通道：

```c
sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
```

原因是左右编码器需要统一解码倍率，否则 odometry 会把同样物理转速解释成不同 tick 倍率。

### 3.5 修正后悬空测试结果

修正接线并恢复 TIM3 双通道后：

- 手动前转左轮：`LENC` 正向累计
- 手动前转右轮：`RENC` 正向累计

单轮测试：

- 单独转左轮：`TH` 变小，从 `0` 到 `-180` 后环绕到 `+180`
- 单独转右轮：`TH` 变大，从 `0` 到 `+180` 后环绕到 `-180`

这符合当前差速模型：

```c
dtheta = (right_mm - left_mm) / wheel_base;
```

## 4. Odometry 参数调整

最初参数：

```c
#define ODOM_WHEEL_RADIUS_MM        33.0f
#define ODOM_WHEEL_BASE_MM          100.0f
#define ODOM_ENCODER_TICKS_PER_REV  390.0f
#define ODOM_GEAR_RATIO             1.0f
#define ODOM_LEFT_DIR_SIGN          1.0f
#define ODOM_RIGHT_DIR_SIGN         1.0f
#define ODOM_LEFT_DISTANCE_SCALE    1.0f
#define ODOM_RIGHT_DISTANCE_SCALE   1.0f
```

地面 `f` 指令两秒测试发现：

```text
LENC=10061
RENC=9857
X=4230
Y=-3009
TH=-62.1 deg
```

肉眼观察小车只轻微右偏，但 odometry 给出约 `-62 deg`，明显夸张。

分析：

- 左右编码器差值约 `204 tick`
- 相对差约 `2%`
- 2% 左右差不应该导致 `62 deg`
- 主要原因是 `ODOM_ENCODER_TICKS_PER_REV=390` 对当前 `TI12` 双通道解码倍率太小

因此将：

```c
#define ODOM_ENCODER_TICKS_PER_REV  390.0f
```

改为：

```c
#define ODOM_ENCODER_TICKS_PER_REV  1560.0f
```

解释：

`TIM_ENCODERMODE_TI12` 双通道解码下，实际 tick 倍率通常约为原始 PPR 的 4 倍。改为 `1560` 后，同样的 tick 差会使距离和角度约缩小到原来的 1/4，更符合肉眼观测。

## 5. 当前已知状态

当前已完成：

- odometry 模块第一版已接入
- `X/Y/TH` 已加入蓝牙 telemetry
- 左右编码器都能在悬空前转时正向累计
- 单轮旋转时 `TH` 方向符合差速模型
- 左编码器接线问题已定位并修正
- 左右编码器解码模式已统一为 `TI12`

当前仍需标定：

- `ODOM_WHEEL_RADIUS_MM`
- `ODOM_WHEEL_BASE_MM`
- `ODOM_ENCODER_TICKS_PER_REV`
- `ODOM_LEFT_DISTANCE_SCALE`
- `ODOM_RIGHT_DISTANCE_SCALE`

## 6. 后续推荐测试

### 6.1 静止测试

小车静止 5 秒，观察：

```text
X/Y/TH
LENC/RENC
```

期望：

- `X/Y/TH` 基本不变
- `LENC/RENC` 不应持续跳变

### 6.2 地面直走测试

发 `f`，低速直走约 0.5 m 到 1 m。

记录起点和终点：

```text
X, Y, TH, LENC, RENC
```

期望：

- `X` 正向增加
- `Y` 相对较小
- `TH` 与肉眼偏航大致一致

如果 `TH` 比肉眼偏航仍明显夸张：

1. 先确认 `ODOM_ENCODER_TICKS_PER_REV`
2. 再调 `ODOM_WHEEL_BASE_MM`

如果实际走 1000 mm，但 `X` 只有 700 mm 或 1500 mm：

1. 调 `ODOM_ENCODER_TICKS_PER_REV`
2. 或调 `ODOM_WHEEL_RADIUS_MM`

### 6.3 左右比例标定

如果地面直走时小车视觉上基本直，但 `TH` 稳定向一侧漂：

- `TH` 越来越正：odometry 认为右轮走得更多，可降低 `ODOM_RIGHT_DISTANCE_SCALE` 或提高 `ODOM_LEFT_DISTANCE_SCALE`
- `TH` 越来越负：odometry 认为左轮走得更多，可降低 `ODOM_LEFT_DISTANCE_SCALE` 或提高 `ODOM_RIGHT_DISTANCE_SCALE`

建议每次只调 `2%~5%`。

## 7. 注意事项

1. 不要再把 `E1A` 接回 `D12/PA6`，除非同步修改 ADC 和 TIM3_CH1 配置。
2. 当前 `D12/PA6` 仍保留给 ADC1_IN6，避免破坏 ADC 相关逻辑。
3. 当前 odometry 只依赖编码器，不融合 LiDAR/IMU。
4. 当前 `SLAM_UpdateOdometry()` 仍存在，但正式全局状态使用新增 `odometry.c` 写入 `g_robot_status.odometry`。
5. 后续做 OGM、A*、Return-to-Start 前，必须先完成 odometry 距离和角度标定。

