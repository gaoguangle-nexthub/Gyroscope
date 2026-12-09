# Gyroscope MCU 5 m x 5 单次任务

当前工程按 `MCU_5M_X5_IMPLEMENTATION_SPEC.md` 的路线 A 实现。普通上电、
手动复位或重新连接无线调试器都不会启动运动。只有无线 CMSIS-DAP 完成
`program + verify`、写入一次性启动标记并复位后，MCU 才执行一次
 `MCU_CFG_ROUTE_MODE` 选择的路线：

- `0`：往返。单程距离 × 次数，每轮执行去程、返回，最后回到起始车头方向。
- `1`：转圈。固定 `2 m` 正方形边长，每圈执行四条直边和四次顺时针 90°
  转向；圈数由 `MCU_CFG_ROUND_TRIPS` 指定。

正方形转角使用固定的绝对航向序列 `0°、-90°、-180°、90°、0°`（以任务
开始时航向为 `0°`）。每个主旋转从当前实测航向计算到下一个理想航向，
然后用陀螺补到同一绝对目标；中间三个转角也使用 `0.05°` 容差，不允许
上一角残差成为下一角的起点。正方形直边复用 5m 往返的稳定双 PID，5m
往返专用参数和动作序列保持不变。

## 默认参数

默认值位于 `Core/Inc/mcu_runtime_config.h`：

| 参数 | 默认值 |
| --- | --- |
| 直线速度 | `1.5 m/s` |
| 直线加速度 | `0.5 m/s²` |
| 转向速度 | `80 °/s` |
| 转向加速度 | `200 °/s²` |
| 单程距离 | `5.0 m` |
| 往返次数 | `5` |
| 路线模式 | `0`（往返） |
| 轮距 | `385 mm` |
| 距离比例 | `1.0` |
| 航向校准 | `0°` |
| 航向修正权限 | `25%` |
| 陀螺转向终点校正 | 开启 |
| 位置容差 | `10 × 0.1 mm` |
| 力矩等级 | `14` |

修改参数后必须重新编译和烧录。配置版本/构建标识会写入
`g_motor_control_debug.config_version` 和
`g_motor_control_debug.config_build_id`。

电机初始化后，固件会在每次直线或转向动作前重新写入对应的速度和加速度，
并等待电机返回参数 ACK 后才发送位置目标。若参数帧已多次成功入队、但控制器
没有返回对应 ACK，而该轮的心跳和位置反馈仍新鲜，固件记录
`configuration_ack_timeouts` 后继续；反馈失联或 CAN 发送失败仍会立即中止。
转向主旋转和陀螺小角度补角都使用 `MCU_CFG_TURN_SPEED_DPS` /
`MCU_CFG_TURN_ACCEL_DPS2`，不会再沿用直线加速度。

## 构建

```powershell
$cmake = 'C:\Users\GaoGuangLe\AppData\Local\stm32cube\bundles\cmake\4.4.0+st.1\bin\cmake.exe'
$source = 'C:\Users\GaoGuangLe\Desktop\stm32\Gyroscope'
$env:PATH = "C:\SysGCC\arm-eabi\bin;$env:PATH"

& $cmake -S $source -B "$source\build\Debug" -G Ninja `
  "-DCMAKE_TOOLCHAIN_FILE=$source\cmake\gcc-arm-none-eabi.cmake" `
  -DCMAKE_MAKE_PROGRAM=C:/SysGCC/arm-eabi/bin/ninja.exe `
  -DCMAKE_BUILD_TYPE=Debug
& $cmake --build "$source\build\Debug" --parallel
```

VS Code 中：

- `Gyroscope: Build, Flash and Run Once (DAPLink)`：烧录、校验、写入一次性
  标记并复位，随后执行一次 5×5。
- `Gyroscope: Build, Flash and Verify without Run (DAPLink)`：只烧录和校验，
  不写运行标记，复位后保持静止。

## 一次运行标记

OpenOCD 只有在 `program ... verify` 成功后，才写入互补魔数。VS Code 任务和
当前上位机固件工具写入 `BKP_DR1/BKP_DR2`；固件同时兼容旧版工具使用的
`.noinit` 区 `g_mcu_run_request[0..1]`。固件启动时验证任一完整标记并立即
清除，再决定是否运行；不完整的标记不会触发运动。

烧录前必须切断电机驱动电源或确认车辆已被可靠支起。`reset` 只复位 MCU，
不会释放外部电机控制器；GDB 暂停 CPU 也不等于车辆停止。

## 运行状态与诊断

固件提供全局结构体：

```c
volatile MotorControl_DebugInfo_t g_motor_control_debug;
```

主要状态：

- `READY`：无一次性运行请求，双轮不应被命令运动。
- `ARMED`：已消费运行请求，并给出两次启动闪灯。
- `RUNNING`：执行五次往返和最终回正。
- `DONE`：五次往返与最终回正完成，双轮已释放。
- `ERROR`：错误已锁存，双轮已尝试释放。

LED 指示：

- READY：1 Hz 慢闪。
- ARMED：250 ms 亮 / 250 ms 灭，闪烁两次后立即进入 RUNNING。
- RUNNING：常亮（LED 为低有效）。
- DONE：熄灭。
- ERROR：100 ms 快速闪烁。

错误、最终航向、左右轮位置、剩余位移、面积 PID、最大航向误差和反馈帧
计数均保存在调试结构体中。所有错误保持锁存，只有重新上电或重新烧录才会
清除。

## 当前限制

- 本路线不启用无线 UART，因此不能在运行中通过上位机开始、停止或实时调参。
- 运行中紧急停止依赖切断电机动力或整车断电。
- 本实现完成 Debug/Release 构建验证；未在本次修改中执行无线烧录或实车运动。
- 最终效果仍需架空车轮、低速单段、单次往返、完整 5×5 和同场 A/B 对比。

## 最近一次静态检查

| 构建 | Flash | RAM |
| --- | --- | --- |
| Debug | `39,044 B / 64 KiB (59.58%)` | `13,664 B / 20 KiB (66.72%)` |
| Release | `24,352 B / 64 KiB (37.16%)` | `13,656 B / 20 KiB (66.68%)` |

ELF 已确认包含 `g_motor_control_debug`、`task_motor_control`、
`FlashRunMarker_Consume` 和 `.noinit` 兼容标记区，并确认 Cortex-M3、
Thumb-2、soft-float ABI 与 64 KiB/20 KiB 链接区域一致。
