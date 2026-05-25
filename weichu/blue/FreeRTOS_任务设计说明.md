# FreeRTOS 任务设计说明

## 设计目标

根据任务书对实时软件架构的要求，本工程将原来的单一 `while(1)` 主循环改为 FreeRTOS 多任务结构。系统按照 Sense-Think-Act 管线拆分任务，使 LiDAR 接收、IMU 更新、SLAM 建图、导航控制、OLED/蓝牙交互和故障处理具有明确的调度周期和优先级。

## 任务划分

| 任务名 | 周期 | 优先级 | 功能 |
| --- | ---: | ---: | --- |
| `sense_lidar` | 1 ms | Idle + 5 | 处理 LiDAR UART 接收环形缓冲，更新最新扫描点和扇区距离 |
| `act_ctrl` | 20 ms | Idle + 4 | 执行避障、A* 导航、编码器更新、PID 速度闭环和 PWM 输出 |
| `sense_imu` | 10 ms | Idle + 3 | 读取 MPU6500，更新加速度、陀螺仪和 yaw 角 |
| `think_slam` | 50 ms | Idle + 2 | 获取完整 LiDAR 扫描，执行扫描匹配和占据栅格地图更新 |
| `ui_comms` | 20 ms | Idle + 1 | 更新遥测、故障检测、ADC、电量、OLED、按键和蓝牙命令 |

## 中断与 RTOS 协调

- USART6 LiDAR 使用 RX DMA 循环缓冲接收，`sense_lidar` 任务按 1 ms 周期读取 DMA 写入位置并搬运新增字节到解析缓冲，避免 460800 baud 下逐字节中断造成过高实时负担。
- USART3 蓝牙继续使用 UART 中断接收，ISR 只做轻量级命令缓冲，不在中断里执行复杂算法。
- SysTick 同时维护 HAL tick 和 FreeRTOS tick，保证 `HAL_GetTick()`、`vTaskDelayUntil()` 和任务调度一致。
- KEY4 急停仍由 EXTI 立即触发，在中断内直接关闭电机 PWM，并把 OLED/蓝牙提示延后到 `ui_comms` 任务中执行，避免在 ISR 中阻塞 I2C/UART。
- IMU 和 OLED 共用 `I2C1`，工程中新增 I2C mutex，防止两个任务同时访问同一 I2C 总线。

## 安全与故障处理

- 导航任务中保留 LiDAR 超时保护，超时后停止电机、取消 A* 路径并进入失败状态。
- FreeRTOS malloc 失败和任务栈溢出均进入 `FAULT_RTOS_ERROR`，立即关闭电机并停止调度。
- 急停状态为锁存式，触发后进入 `ROBOT_MODE_ESTOP`，需要人工复位或明确恢复流程。

## 调试与验证方法

蓝牙发送：

```text
RTOS
```

应返回类似：

```text
RTOS: heap=xxxxx,minheap=xxxxx,stacks[L=...,C=...,I=...,S=...,U=...],ldma=1,ldb=...
```

其中：

- `heap` 是当前 FreeRTOS 剩余堆空间。
- `minheap` 是运行以来最低剩余堆空间。
- `stacks[...]` 是各任务剩余栈高水位，数值越大越安全；如果某项接近 0，需要增大对应任务栈。
- `ldma=1` 表示 LiDAR USART6 RX DMA 已启用。
- `ldb` 是 LiDAR DMA 搬运到解析器的累计字节数，雷达工作时应持续增长。

当前 Debug 构建已通过，内存占用约为：

```text
text = 89456 bytes
data = 140 bytes
bss  = 94604 bytes
```

STM32F446RE SRAM 为 128 KB，该配置仍有余量，但实车长时间运行后需要通过 `RTOS` 命令继续观察最小堆空间和各任务栈高水位。
