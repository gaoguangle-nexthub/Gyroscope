# STM32 MCU 侧“5 m 往返 × 5 次”实施任务书

> 适用工程：`C:\Users\GaoGuangLe\Desktop\stm32\Gyroscope`  
> 参考上位机：`C:\Users\GaoGuangLe\Desktop\stm32\Gyroscope_WFM`  
> 编写日期：2026-12-03  
> 本文是可直接交给工程执行的任务书。执行者应先核对当前 Git 状态和相关分支，再按本文实现、构建、烧录和实车验收。

## 1. 任务目标

把上位机中的快捷任务“`5 m 往返 × 5 次`”完整迁移到 STM32F103C8T6 固件中运行，并保留现有上位机的陀螺遥测、连接、观测和调试能力。

本任务同时包含上位机控制界面：用户必须能够在上位机中：

- 点击“开始”启动 MCU 5×5 任务。
- 点击“停止”中止 MCU 任务并释放两轮。
- 在任务空闲时修改速度、加速度、转向速度、轮距等参数。
- 点击“应用参数”后确认 MCU 已接受。
- 查看等待、倒计时、运行、完成、停止和错误状态。
- 断开并重新连接后恢复显示 MCU 当前状态。

这里的“5×5”只表示：

```text
5 m 去程 -> 掉头 180° -> 5 m 返程 -> 起点掉头
以上过程连续执行 5 次
最后一次返程结束后，再转 180°回到任务开始时的车头方向
```

它不是 5 m × 5 m 正方形，也不是两块 5 m 正方形。

“效果一样”的最低含义：

1. CAN、电机初始化、左右轮方向、距离、航向符号与当前上位机一致。
2. 五次往返的动作顺序和掉头方向一致。
3. 直边继续使用陀螺闭环和当前往返专用双 PID 策略。
4. 五次往返不是简单重复相对目标直到越跑越偏。
5. 最后一次结束回到起点附近，并将车头回正到开始方向。
6. 完成、失败、停止、上电重置都有确定状态，不出现静默卡死。
7. 相同场地、相同电量和相同轮胎条件下，MCU 结果不劣于当前上位机基线。
8. 上位机可以从头到尾完成启动、参数修改、停止和状态观察，不依赖 SWD 调试器参与正常操作。

### 1.1 只有无线 SWD、没有运行通信线时的能力边界

现有硬件只有无线 CMSIS-DAP 的 `SWD` 连接时，仍然可以：

- 在电脑中修改 C 源码或参数配置文件。
- CMake/Ninja/GCC 编译。
- 通过无线 SWD 烧录和校验。
- 通过 GDB/OpenOCD 设置断点、查看变量和单步调试。
- 烧录后复位，让 MCU 执行编译进去的一次固定 5×5 任务。

现有硬件只有无线 SWD 时，不能把它当作正常的实时操作通道：

- 不能在车辆运行中可靠地点击开始。
- 不能在不烧录的情况下实时修改速度、加速度等参数。
- 不能保证高频读取运行状态。
- 停止按钮不能只依赖暂停 CPU；暂停 MCU 不会自动释放外部电机控制器。

因此有两种实施路线：

| 路线 | 硬件 | 能实现 |
| --- | --- | --- |
| A. 程序烧录型 | 当前无线 SWD | 改代码/参数 → 编译 → 无线烧录 → 复位后自动运行；不能运行中调参和正常停止 |
| B. 完整无线控制型 | 无线 SWD + 一组无线 UART | 点击开始/停止、实时改参数、读取状态和遥测 |

若最终要求是上一节所列的“上位机点击开始、停止并修改参数”，必须选择路线 B，增加 MCU UART 到无线调试器的连接。

把 OpenOCD/GDB 当作实时命令通道在技术上可以写 RAM 变量，但存在明显问题：

- 调试链路延迟和吞吐不可预测。
- OpenOCD 挂接、暂停和断点会影响控制节拍。
- 无线调试断链后 MCU 不一定能及时得到停止命令。
- 同一调试器同时承担烧录和实时控制时状态复杂，容易误操作。

因此 SWD 内存邮箱不作为正式运动控制接口。

### 1.2 当前选定的实施路线

2026-12-03 确认采用 **路线 A：程序烧录型**。

当前硬件不增加无线 UART，最终操作定义为：

```text
在上位机修改参数
-> 生成 MCU 配置头
-> 编译
-> 无线 SWD 烧录并 verify
-> 写入一次性“烧录后运行”标记
-> reset
-> MCU 自动执行一次 5 m × 5
-> 任务结束时释放电机
```

路线 A 的明确限制：

- “开始”等价于“烧录并复位后自动运行”，不是运行中的独立开始命令。
- 普通上电或手动复位不得自动运动；只有上位机在烧录和 verify 全部成功后写入的一次性标记才能触发运行。
- 速度、加速度等参数修改后必须重新烧录。
- 运行中不能通过上位机正常点击停止。
- 紧急停止只能切断电机动力或整车断电。
- 运行状态优先通过无线 SWD/GDB、LED 和 MCU 内部诊断变量获取。
- 不实现 `0x6A1 START/STOP`、无线 UART 参数事务和无线心跳。

第 9、15 节中的无线 UART 内容保留为将来路线 B 的设计参考，不属于本次路线 A 的验收范围。

一次性运行标记必须满足：

- 只有 `program` 和 `verify` 都成功后才写入。
- 烧录失败、校验失败或 OpenOCD 提前退出时不得写入标记。
- MCU 读取到完整标记后先清除标记，再进入任务。
- 任务完成、失败或复位后都不能再次触发。
- 普通断电上电、手动按复位、重新连接无线调试器都不能触发。

推荐使用 STM32F1 的 RTC 备份寄存器保存两个互补魔数，例如：

```text
BKP_DR1 = 0x5A5A
BKP_DR2 = 0xA5A5
```

固件只在两个值同时匹配时接受启动请求，并立即清零。OpenOCD 的实现必须确保备份域写保护已经正确解除，并在校验完成后、最终 reset 之前写标记。若现场验证发现复位或掉电时标记行为不可靠，应改用带版本和 CRC 的备份区方案，不能退化成“每次上电自动运行”。

## 2. 已核实的工程事实

### 2.1 芯片与工程结构

| 项目 | 当前事实 |
| --- | --- |
| MCU | STM32F103C8T6，LQFP48 |
| 内核 | Cortex-M3，无硬件 FPU |
| Flash / RAM | 64 KiB / 20 KiB |
| 构建 | CMake + Ninja + `arm-none-eabi-gcc` |
| RTOS | FreeRTOS 10.3.1，CMSIS-RTOS v1 |
| 陀螺 | XV7001BB，SPI2 |
| 车载 CAN | CAN1，标准帧，1 Mbit/s，仅连接 MCU、电机控制器及车载设备 |
| 上位机控制 | 无线 DAP 的 CDC/UART 透传，不依赖 CANable2 或实体 CAN 接线 |
| 烧录/调试 | 无线 CMSIS-DAP：电脑主机侧 USB，小车目标侧无线连接 SWD |
| SWD 目标引脚 | PA13 / PA14，另需 3.3 V 和 GND |

当前所有应用均在单个 `Gyroscope` CMake 目标中：

```text
Core/Inc/can.h
Core/Src/can.c
Core/Src/freertos.c
Core/Src/xv7001bb.c
```

`cmake/stm32cubemx/CMakeLists.txt` 是 CubeMX 生成文件。应用源码应加入根目录用户维护的 `CMakeLists.txt`，不要把业务代码加入生成文件。

### 2.2 干净基线构建结果

已在独立目录 `build/CodexBaseline` 中重新配置和构建，未使用残留目标文件：

```text
Flash: 25,780 B / 65,536 B = 39.34%
RAM:   11,160 B / 20,480 B = 54.49%
```

这是加入 MCU 运动控制前的基线。完成后必须重新报告 Debug 和 Release 两个构建的 map 占用。

### 2.3 当前 `main` 没有 MCU 运动控制

当前 `main` 的职责只有：

- 初始化 XV7001BB。
- 每 10 ms 更新航向与角速度。
- 以 50 Hz 发送 `0x6A0` 和 `0x6A2` 遥测。
- 接收 `0x6A1 [01]` 重新零偏校准。
- 保留 CAN 调试快照。

当前 `main` 还没有启用 UART 外设，也没有电脑与 MCU 之间的无线 UART 协议。无线调试器虽然有 CDC 串口和 TXD/RXD 透传能力，但固件尚未使用这条链路。

它不会初始化电机、不会发送电机速度或目标位置，也不理解 `5 m 往返 × 5`。

### 2.4 已有的未完成 MCU 迁移分支

仓库中存在：

```text
backup/wip-mcu-roundtrip-20261130
commit 08cd95c
WIP: 未完成上位机往返控制向 MCU 迁移
```

该分支包含约 1610 行 `Core/Src/motor_control.c` 和 `Core/Inc/motor_control.h`，可以作为实现参考，但不能直接视为已验收成品。已知差异包括：

- 默认按每次上电自动执行一次任务。
- 没有完整的上位机启动、停止、状态查询和参数协议。
- 使用过与当前实车配置不一致的速度、加速度、标定角、PID 和容差。
- 没有完整迁移当前上位机的航向面积外环。
- 原 WIP 在第五次返程后没有执行最终的 180°起始方向回正。
- 没有覆盖上位机重连、独占控制权、运行中误操作和断电恢复。
- 现有旧构建目录曾引用已不存在的 `motor_control.c`，不能信任其中的 ELF 或 map。

执行原则：

1. 先查看 WIP 分支代码和提交说明。
2. 可复用其中的电机 CAN、反馈路由、ACK、位置轮询和基础 5 次流程。
3. 必须按本文补齐参数、最终回正、双 PID、状态协议、安全和验收。
4. 不要直接把 WIP 合并到 `main` 后宣布完成。
5. 不要仅因为代码能编译就宣称实车效果一致。

## 3. 控制权和安全边界

### 3.1 同一时刻只能有一个运动主控

路线 A 的正式运行只允许 MCU 主控。以下 `MCU_WIRELESS` 描述是未来路线 B 的能力，本次不启用。

在本地台架且 CANable2 物理接入车载 CAN 时，旧上位机可以直接发送：

```text
0x0413 使能/释放
0x0414 加速度
0x0415 速度
0x0416 相对或绝对目标位置
```

但正式无线场景中，电脑与小车之间没有 CAN 接线。上位机只能通过无线 DAP 的 UART/CDC 链路发送高层命令，电机 CAN 帧由 MCU 在本车内部发送。

因此最终运行模式必须明确：

- `MCU_WIRELESS`：电脑通过无线 UART 控制 MCU；MCU 独占电机 CAN 主控；PC 不直接发 `0x0413`～`0x0416`。
- `PC_BENCH_DIRECT`：仅在电脑通过有线 CANable2 接入车载 CAN 时使用；此时不得启用 MCU 自主任务。

没有实体 CAN 连接时，旧上位机的直接电机控制按钮既不可用，也不能伪装成可用。

固件必须遵守：

1. 上电后先保持电机释放，不发送运动目标。
2. 只有在 MCU 自主模式已就绪且收到有效启动条件后才认领运动控制权。
3. 自主运行期间，上位机只能通过无线 UART 发送高层开始、停止和参数命令，不得试图直接发 `0x0413`～`0x0416`。
4. MCU 在自主运行期间若收到不是自己发送的 `0x0413`～`0x0416` 控制帧，应立即安全中止、释放两轮并报告 `EXTERNAL_CONTROL_CONFLICT`。
5. 上位机新增 MCU 模式后，必须以“MCU 运行中”状态禁用直接电机运动按钮。
6. 停止、无线控制链路心跳丢失、车载 CAN 断线、状态异常、陀螺失效、电机故障、任务超时都必须在 `50 ms` 内停止继续发送运动目标，并尽最大可能发送两轮释放。

注意：CAN 总线无法天然识别发送者。若本地 CANable2 和 MCU 同时接入车载 CAN，MCU 应通过“自主模式期间不应收到这些 ID 的 RX 帧”来检测冲突。正式无线模式下，该风险主要来自同车其它控制节点或调试工具。

### 3.2 重新上电、重新烧录和复位

软件必须处理以下情况：

- MCU 冷启动。
- MCU 按复位键。
- 上位机断开后重连。
- 上位机重新打开。
- 电机控制器掉电或 CAN 瞬断。
- 运行中停止。
- 状态进入错误后重新上电。

不得尝试在掉电后“续跑”到某个中途阶段。上电后最多执行一次新的完整五次往返，所有控制状态从零开始。

烧录前若电机仍有动力，必须先让上位机释放两轮，或直接切断电机驱动电源。仅复位 MCU 不能保证外部电机控制器已经停止。禁止在车辆可能移动时热烧录或热复位。

### 3.3 启动安全

启动前必须同时满足：

- CAN1 已进入正常收发状态。
- 两轮心跳和位置反馈均新鲜。
- 两轮已按设备号 `1`、`2` 完成初始化。
- 陀螺零偏有效，角度和时间戳有效，角速度有效。
- 起终点静止采样满足门槛。
- 当前没有其它电机控制帧冲突。
- 电量、轮胎、方向和场地已人工确认。

建议保留 WIP 的启动闪烁：

```text
就绪：1 Hz 慢闪
启动提示：250 ms 亮 / 250 ms 灭，闪烁两次后立即运行
运行：LED 常亮
完成：熄灭或固定状态
错误：规律性快速闪烁，具体编码写入 README
```

## 4. 运行模式

本次只实现路线 A 的 `FLASH_TRIGGERED_ONE_SHOT`：

```text
普通上电/手动复位
-> 自检
-> 不运动
-> READY，等待调试或下一次烧录

上位机 Build + program + verify 成功
-> 写入一次性启动标记
-> reset
-> 自检
-> 闪烁两次
-> 执行一次 5×5
-> 释放双轮
-> DONE/ERROR
```

约束：

- 只允许烧录成功流程触发。
- 普通上电、手动复位和调试器单纯 attach 不触发。
- MCU 消费标记后立即清除，防止再次复位重复运行。
- 同一次烧录最多执行一次，不提供自动无限循环。
- 路线 A 不实现运行中 `HOST_START`。

可在本地台架保留一个仅由 GDB 手工设置内部变量触发的调试入口，但它不能成为上位机正常按钮，也不能默认启用。

未来的 `HOST_START` 需要路线 B 的无线 UART，不属于本次验收。

## 5. 现场参数基线

以下是 2026-12-03 从本机
`%LOCALAPPDATA%\MotorControlHMI\car-profile-v2.json` 读取到的实际保存值。它们可作为本次默认配置，但每次实车前仍需核对：

| 参数 | 现场保存值 |
| --- | --- |
| 控制/查询设备号 | 左轮 `1`，右轮 `2` |
| 左轮 SN | `190A0907AACF00` |
| 右轮 SN | `190A11074DED00` |
| 前进方向符号 | 左轮 `-1`，右轮 `+1` |
| 每圈位置计数 | `2372` |
| 驱动轮径 | `25.5 mm` |
| 轮距 | `385 mm` |
| 力矩等级 | 两轮均 `14 / 15` |
| 直线速度 | `1.5 m/s`，协议值 `15000` |
| 直线加速度 | `0.5 m/s²`，协议值 `5000` |
| 直线距离比例 | `1.000000` |
| 直线航向校准 | `0°` |
| 转向速度 | `80°/s` |
| 转向加速度 | `200°/s²` |
| 陀螺转向终点校正 | **本次路线 A 要求开启** |
| 航向容差 | `0.05°` |
| 位置到位容差 | `10` 个 `0.1 mm` 计数 |
| 稳定读数 | `3` 次连续新鲜反馈 |
| 轮询周期 | `100 ms` |
| 单段移动超时 | `60 s` |
| 航向修正权限 | `25%` |

这些值不是所有硬件的永久常量。实现时至少提供以下选择：

- 编译期默认值与上表一致。
- 运行中通过上位机参数命令覆盖。
- 状态报文返回配置版本或 CRC，确保上位机知道 MCU 实际使用的值。
- 任务启动时冻结一份参数快照，运行中禁止修改。

## 6. MCU 需要实现的行为

### 6.1 五次往返顺序

设初始有效航向为 `H0`，航向校准角为 `C`：

```text
车道基准 H_lane = normalize(H0 + C)
理论航向 H_ref = H_lane
```

对第 `n = 1..5` 次：

1. 释放两轮。
2. 查询左右轮新鲜位置。
3. 等车体静止并确认航向稳定。
4. 以 `H_ref` 为直边目标，前进 `5 m`。
5. `H_ref = normalize(H_ref + 180°)`。
6. 先执行 `+180°` 主掉头。
7. 完成陀螺小角度终点补正，将航向校正到 `H_ref`。本次路线 A 固定启用陀螺转向终点校正。
8. 以新的 `H_ref` 为直边目标，再前进 `5 m`。
9. 如果 `n < 5`：
   - `H_ref = normalize(H_ref + 180°)`。
   - 先执行 `-180°` 主掉头。
   - 按配置决定是否用陀螺补到 `H_ref`。
10. 记录本轮回位纵向、横向和航向结果，然后进入下一轮。

五次完成后：

1. 最后返程结束时车头通常位于约 `H0 + 180°`。
2. 执行一次 `-180°` 回正。
3. 回正目标必须是任务开始时的 `H_lane`，不是重新把当前角度定义为 0。
4. 释放两轮。
5. 输出最终航向、回位距离、纵向和横向证据，然后置为 `DONE`。

最终回正也必须先完成规定方向的主旋转，再用陀螺小角度补正到 `H_lane`。

### 6.2 电机目标换算

直边车辆前进 `5 m`，距离比例为 `1.0` 时：

```text
协议距离 = 5.0 * 10000 = 50000 个 0.1 mm
左轮目标 = 50000 * (-1) = -50000
右轮目标 = 50000 * (+1) = +50000
```

两轮目标必须一次性连续下发，不能先等待左轮长 ACK 再发右轮。相对位置目标不是幂等命令：

- 确认发送成功后不得自动重发。
- ACK 丢失时通过位置是否变化、剩余位移和控制器完成通知判断实际运动。
- 速度、加速度、使能等幂等配置帧可以在限定次数内重试。

原地转向每度轮程：

```text
mm_per_degree = pi * track_width_mm / 360
              = 3.3597588 mm/°  (385 mm 轮距)
```

掉头方向必须与上位机一致：

- 远端掉头先发 `+180°`。
- 起点掉头先发 `-180°`。
- 最终回正发 `-180°`。
- 正角对应逆时针方向，负角对应顺时针方向。

## 7. 直边控制：必须迁移当前往返双 PID

不能只使用一个普通 P 控制器。当前上位机 `5 m 往返` 使用内环航向 PID 和跨段航向面积 PID。

### 7.1 20 ms 内环

控制周期：

```text
20 ms
```

航向误差：

```text
error = normalize_signed(临时目标航向 - 实际航向)
```

5 m 往返内环增益：

```text
Kp(1.0 m/s) = 0.054
Kp(1.5 m/s) = 0.048
Ki = 0.008
Kd = 0.0030
```

速度在 `1.0～1.5 m/s` 间线性插值；范围外夹紧到端点值。

角速度低通：

```text
filtered_rate += 0.12 * (rate - filtered_rate)
```

速度修正：

```text
correction =
    error * Kp +
    heading_integral * Ki -
    filtered_rate * Kd
```

5 m 往返积分保护：

```text
积分限幅 = ±0.50 °·s
只允许 |error| <= 1.0° 时继续积分
误差换号时立即清零积分
```

速度分配：

```text
left_speed  = base_speed - correction
right_speed = base_speed + correction
```

同时必须保留：

```text
修正权限 = base_speed * 25%
最低轮速 = max(0.0005 m/s, base_speed * 10%)
相邻控制点修正变化量 <= acceleration_mps2 * actual_dt
actual_dt 使用单调时间，夹紧到 0～0.2 s
```

### 7.2 航向面积外环

外环输入不是横向位置估计，而是按左右轮平均行程累积的航向面积：

```text
A = integral((实际航向 - 名义航向) ds)
```

5 m 往返参数：

```text
Kp_area = 0.20
Ki_area = 0.02
Kd_area = 0.10
常规临时目标限幅 = ±0.40°
末端闭合临时目标限幅 = ±0.50°
面积积分限幅 = ±0.01 °·m²
面积死区 = ±0.005 °·m
临时目标变化率限制 = 0.30 °/s
```

算法必须以 `Gyroscope_WFM/Services/HeadingAreaPid.cs` 和
`DualWheelController.CreateBackAndForthHeadingAreaPidOptions()` 为行为基准，至少实现：

- 按每 `1 m` 窗口分段，未抵消面积继续带入下一窗口。
- 使用梯形积分。
- 段末将最后一个采样到停车点的距离补入。
- 面积进入死区后停止继续增长积分，但保留微分预测项。
- 同方向输出饱和时冻结外环积分，防止过零后残留。
- 最后 `1.5 m` 允许按剩余距离计算闭合目标。
- 临时目标从段首开始，受 `0.30°/s` 变化率限制。
- 去程和返程按理论行驶方向对面积误差换号，避免每次掉头后修正方向反掉。
- 修正在 `±180°` 回绕时使用有符号最短角差。

### 7.3 反馈和失败条件

直边控制必须使用新鲜反馈：

- 航向最大年龄 `250 ms`。
- 角速度最大年龄 `150 ms`。
- 连续 `10` 个控制点无可用角速度，立即停止。
- 连续 `3` 个控制点角速度饱和，立即停止。
- 任一轮心跳或位置反馈超过 `1.5 s` 不新鲜，停止。
- 位置和剩余位移连续 `3～5 s` 没变化，判定堵转或反馈故障。

面积外环不能关闭航向安全检查。即使面积回到零，如果瞬时航向误差超过 `3.0°` 或发生持续振荡，也要记录失败证据。

### 7.4 不建议继续使用的横向估计

当前上位机会用编码器和陀螺估算横向位置，但该估计默认不参与转向控制。实际测试中估计值可能只有几毫米，而车体已经横移数厘米。

MCU 第一版：

- 可以计算横向估计用于日志。
- 不得用该估计生成额外的 S 形横移补偿。
- 不得重新启用旧“`8 mm/来回`”固定横移 S 曲线，除非以后重新做实车标定。

## 8. 电机 CAN 协议

### 8.1 基本帧

| 功能 | CAN ID | 数据 |
| --- | --- | --- |
| 查询位置 | `0x0408` | `[device_id, 0x08]` |
| 位置应答 | `0x0409` | `[device_id, 0x08, int32 LE position, ...]` |
| 初始化参数 | `0x0316` | 8 字节参数 |
| SN 查询 | `0x060D` | `[0x07]` |
| SN 绑定 | `0x0313` | `SN[7] + device_id` |
| 使能/释放 | `0x0413` | `[0x5A/0x4A, 0, 0, 0, device_id]` |
| 加速度 | `0x0414` | `[uint32 LE, device_id]` |
| 速度 | `0x0415` | `[uint32 LE, device_id]` |
| 目标位置 | `0x0416` | `[int32 LE, device_id, target_type]` |
| ACK | `0x041A` | 原 ID 低 2 字节，可选 device_id |
| 心跳 | `0x0380 + device_id` | 周期上报 |
| 剩余位移 | `0x0420 + device_id` | 前 4 字节 `int32 LE` |
| 完成通知 | `0x0100 + device_id` | `[0x34, 0x12]` |
| 故障 | `0x0100 + device_id` | 2 字节故障码，非 `0x1234` |

位置应答按现场配置解析为：

```text
Data[0] = device_id
Data[1] = 0x08
Data[2..5] = int32 LE position
```

目标类型：

```text
0x00 相对
0x05 绝对
0x0A 归零
0x0B 当前位置预置
```

### 8.2 电机初始化

每次电机重新上电后都必须重新初始化。初始化顺序与上位机一致：

1. 两轮释放。
2. 使用上位机配置中已知的左轮 SN；如现场 SN 可能变化，可先发 `0x060D [07]` 查询并核对，但当前整车初始化主流程不强制依赖 SN 查询结果。
3. 左轮绑定设备号 `1`。
4. 紧接绑定帧发送左轮 `0x0316`，不插入延时。
5. 写左轮轮径 `2550`，连续 3 次，每次间隔约 `20 ms`。
6. 等待左轮心跳和位置反馈。
7. 对右轮重复，绑定设备号 `2`。
8. 初始化完成后写入直线速度、加速度。
9. 再次确认两轮心跳和位置新鲜。

力矩等级 `14` 的 `0x0316` 配置字节：

```text
Data = B4 CF CF EE 00 5F 81 01  // 左轮，马达号 1
Data = B4 CF CF EE 00 5F 82 02  // 右轮，马达号 2
```

若以后修改力矩等级，Byte3 必须同时更新高低半字节，例如等级 `15 -> FF`。

### 8.3 到位判定

不要只相信单个 ACK。满足以下任一组合并经过稳定读数后可结束一段动作：

- 两轮剩余位移为新鲜 `0`，且位置在目标容差内，连续 3 次。
- 两轮都出现本次动作期间的 `0x0100 + id / 0x1234` 完成通知。
- 两轮剩余位移为新鲜 `0`，且已确认动作开始过。

当前实车位置到位容差为 `10` 个 `0.1 mm`，即 `1 mm`。控制器完成通知出现后，仍应刷新一次位置用于诊断；若位置差较大，记录警告，不要把正常的停止死区误判为通信故障。

## 9. 电脑与 MCU 的无线 UART 通信协议

> 本节仅为未来路线 B 的设计参考。当前选定路线 A 不增加 UART，也不实现本节协议。

正式车辆运行时，电脑与 MCU 没有实体 CAN 接线。`DAPLINK-WIRELESS` 的电脑端 CDC 串口和目标端 `TXD/RXD` 作为透明 UART 链路，所有上位机高层命令、状态和陀螺遥测都通过这条无线 UART 传输。

MCU 与电机之间的 `0x04xx` CAN 帧只在本车 CAN 总线上传输，不经过无线 UART。CANable2 只用于本地台架直控，不是正式无线运行链路。

### 9.1 无线 UART 帧

默认串口参数：

```text
115200 baud, 8 data bits, no parity, 1 stop bit
```

该值必须与无线调试器 UART 透传配置一致。若无线链路稳定，可评估提高到 `460800` 或 `921600`；未经连续收发验证前不要提高。

目标侧接线原则：

```text
无线调试器 TXD -> MCU UART RX
无线调试器 RXD <- MCU UART TX
无线调试器 GND <-> MCU GND
```

只能使用 3.3 V 逻辑电平。不要同时让无线调试器 5 V、ST-Link 供电和电池供电互相顶电。

根据 `Schematic_LB_RackRail_Gyro-V5_2026-11-18.pdf` 和现场照片核实：

- 板上 `CON1` 只有 `nRST`、空脚、`TCK`、`TMS`、`3V3`、`GND`。
- 当前无线调试器实际只连接 `3V3`、`GND`、`CLK`、`DIO`，即只有 SWD。
- 当前没有把无线调试器的 `TXD/RXD` 接到 MCU。
- STM32 的 USART2/1/3 引脚在原理图中均标为未连接，现有板卡也没有 UART 对外连接器。

因此本次必须包含一个小硬件改动：

```text
USART2 建议：
DAP 目标端 TXD -> STM32 PA3 / USART2_RX
DAP 目标端 RXD -> STM32 PA2 / USART2_TX
DAP 目标端 GND -> STM32 GND（若已有共用，可沿用）
```

`PA2/PA3` 对应 STM32F103C8T6 的第 12、13 脚。可用飞线焊到 MCU 引脚或改下一版 PCB；必须检查焊接短路和 3.3 V 电平，不得把 `TXD/RXD` 接反。

如果在下一版 PCB 上实现，建议新增 4 针 UART/调试混合接口：

```text
3V3, GND, TX, RX
```

不得仅依靠无线 SWD 进行实时开始、停止和参数修改。通过 OpenOCD 高频读写变量或控制 PC 是一种调试手段，不适合作为正式控制通道。

完成后需在 `Gyroscope.ioc` 中启用 USART2：

```text
PA2 = USART2_TX, AF push-pull
PA3 = USART2_RX, input
USART2 global interrupt = enabled
Async mode, 115200 8N1, no flow control
```

若实际改接的是 USART1 或 USART3，代码和 HAL MSP 必须相应调整，不能同时保留互相矛盾的引脚定义。

二进制帧格式：

```text
Offset  Size  Field
0       2     sync = A5 5A
2       1     protocol_version = 1
3       1     frame_type
4       1     sequence
5       1     payload_length (0..48)
6       2     logical_tag, uint16 LE
8       N     payload
8+N     2     crc16-ccitt-false, little endian
```

CRC 覆盖从 `protocol_version` 到最后一个 payload 字节，不包含同步字和 CRC 本身。

建议 `frame_type`：

```text
0x01 = 上位机 -> MCU
0x81 = MCU -> 上位机
```

为降低上位机改造量，原有 `0x6A0/0x6A1/0x6A2/0x6A3/0x6A5` 设计保留为逻辑标签，但不再是实际 CAN ID：

```text
logical_tag = 0x06A0  gyro telemetry
logical_tag = 0x06A1  host command
logical_tag = 0x06A2  rate telemetry
logical_tag = 0x06A3  status
logical_tag = 0x06A5  command ACK
logical_tag = 0x06A6  host heartbeat
```

`0x6A0` 和 `0x6A2` 的 8 字节 payload 可与原 CAN 遥测布局保持一致。无线 UART 每秒发送量应满足 50 Hz 角度和角速度、20 Hz 状态，并支持命令 ACK。

### 9.2 上位机 -> MCU 命令：逻辑标签 `0x6A1`

保留现有：

```text
logical_tag=0x6A1, payload=[0x01]  // 重新零偏校准
```

新增 8 字节通用命令：

```text
Data[0] = opcode
Data[1] = request_sequence
Data[2..7] = 参数或保留字节
```

建议命令：

| Opcode | 命令 | 参数 |
| --- | --- | --- |
| `0x10` | 启动 5×5 | 固定 `5 m × 5`，参数取 MCU 当前配置 |
| `0x11` | 停止并释放 | 无 |
| `0x12` | 清除完成/错误锁存 | 无 |
| `0x13` | 查询状态 | 无 |
| `0x14` | 初始化两轮 | 无 |
| `0x30` | 暂存一个参数 | `[param_id, s32 LE value]` |
| `0x31` | 恢复默认参数 | 无 |
| `0x32` | 设置自动上电启动 | `[0/1]` |
| `0x33` | 开始参数事务 | 无 |
| `0x34` | 提交参数事务 | `[config_crc16 LE]` |

运行中收到 `START`、参数修改或电机初始化命令时，必须拒绝并返回 `BUSY`。停止命令始终最高优先级。

重新零偏校准只能在 `IDLE/READY/DONE/ERROR` 状态执行；运动期间收到 `0x01` 应拒绝，或安全中止后再执行，不能一边积分一边重定义零点。

上位机连接后每 `100 ms` 发送一次 `logical_tag=0x6A6` 心跳，payload 至少包含：

```text
Data[0..3] = host monotonic milliseconds, uint32 LE
Data[4]    = protocol flags
```

`RUNNING/ARMED` 状态下连续 `500 ms` 没有有效心跳时，MCU 必须中止、释放双轮并报 `WIRELESS_LINK_LOST`。不能把“无线链路断了”当成“上位机只是关闭了界面”而继续运动。

无线 UART 收发异常时：

- CRC 错误或长度错误的帧直接丢弃并计数。
- 同一 `request_sequence` 的 START/STOP 只执行一次，但重发 ACK。
- 通信恢复后先查询状态，不自动恢复或重跑任务。
- 不得因为无线调试器同时连接 OpenOCD 而关闭 UART 接收任务。

上位机点击“应用参数”时使用原子事务：

```text
0x33 CONFIG_BEGIN
0x30 SET_PARAM, 重复 N 次
0x34 CONFIG_COMMIT(crc16)
```

在 `COMMIT` 成功前，新参数只存在于 MCU 的暂存区，运行控制仍使用上一版已提交参数。任一步失败或上位机中途退出，都不能留下“速度已改、加速度未改”的半套配置。

`config_crc16` 覆盖本事务全部 `param_id + s32 value`，算法必须在 MCU 与上位机中一致。建议使用 CRC-16/CCITT-FALSE：

```text
initial = 0xFFFF
polynomial = 0x1021
```

若 CRC、数量、范围或状态校验失败，MCU 返回 `FAILED/INVALID_ARGUMENT` 并丢弃整个暂存区。

### 9.3 状态帧：逻辑标签 `0x6A3`

建议 20 Hz，payload 长度为 8：

```text
Data[0] = protocol_version = 1
Data[1] = state
Data[2] = phase
Data[3] = round (0..5)
Data[4] = flags
Data[5] = status_sequence
Data[6] = error_code low
Data[7] = error_code high
```

状态：

```text
0 BOOT
1 WAIT_CAN
2 WAIT_GYRO
3 WAIT_MOTORS
4 READY
5 ARMED
6 RUNNING
7 DONE
8 ERROR
9 STOPPED
```

阶段：

```text
0 NONE
1 OUTBOUND
2 FAR_TURN
3 RETURN
4 START_TURN
5 FINAL_RETURN_TO_HEADING
6 RELEASING
```

错误码至少包括：

```text
0 NONE
1 GYRO_CALIBRATION
2 GYRO_INVALID
3 CAN
4 MOTOR_NOT_FOUND
5 ACK_TIMEOUT
6 POSITION_TIMEOUT
7 TARGET_TIMEOUT
8 MOTOR_REPORTED
9 STALLED
10 RANGE
11 EXTERNAL_CONTROL_CONFLICT
12 USER_STOP
13 INTERNAL_ASSERT
14 WIRELESS_LINK_LOST
15 UART_FAULT
```

### 9.4 命令应答：逻辑标签 `0x6A5`

建议 DLC=8：

```text
Data[0] = original_opcode
Data[1] = request_sequence
Data[2] = result (0=OK, 1=BUSY, 2=INVALID_STATE,
                  3=INVALID_ARGUMENT, 4=FAILED)
Data[3] = current_state
Data[4] = current_phase
Data[5] = error_code low
Data[6] = error_code high
Data[7] = status_sequence
```

每个非旧式命令至少应答一次；重复 `request_sequence` 必须去重。

### 9.5 参数命令

`logical_tag=0x6A1, payload=[0x30, seq, param_id, s32 LE value]`

参数只能写入暂存区，必须在 `0x33` 与 `0x34` 之间发送。`0x31 恢复默认参数` 也应经过提交事务；未提交的暂存参数不得影响运行。

建议参数编号：

| ID | 参数 | 单位 |
| --- | --- | --- |
| `0x01` | 单程距离 | `1 mm`，默认 `5000` |
| `0x02` | 往返次数 | 次，默认 `5` |
| `0x03` | 线速度 | `0.1 mm/s`，默认 `15000` |
| `0x04` | 线加速度 | `0.1 mm/s²`，默认 `5000` |
| `0x05` | 轮距 | `0.1 mm`，默认 `3850` |
| `0x06` | 距离比例 | ppm，`1.0 -> 1000000` |
| `0x07` | 直线航向校准 | `0.001°`，默认 `0` |
| `0x08` | 航向修正权限 | `%`，默认 `25` |
| `0x09` | 转向速度 | `0.001°/s`，默认 `80000` |
| `0x0A` | 转向加速度 | `0.001°/s²`，默认 `200000` |
| `0x0B` | 陀螺转向校正 | `0/1`，本次要求 `1` |
| `0x0C` | 位置容差 | `0.1 mm` 计数，默认 `10` |
| `0x0D` | 两轮力矩等级 | `1..15`，默认 `14` |

严格校验范围。任何参数无效时保持旧值并返回 `INVALID_ARGUMENT`。

第一版可不在内部 Flash 持久化参数：

- 上电装载编译期默认值。
- 上位机连接后重新下发参数。
- 状态帧或后续配置 CRC 帧用于确认。

如果后续要掉电保存配置，必须预留 Flash 页、校验 CRC 和版本，不能把参数写到当前代码页中。该功能不是本次“能跑 5×5”的必要条件。

## 10. 固件内部结构

建议在 WIP 基础上整理为以下边界：

```text
Core/Inc/motor_control.h
Core/Src/motor_control.c
```

若单文件过大，可拆成：

```text
Core/Inc/motor_bus.h
Core/Src/motor_bus.c
Core/Inc/motion_control.h
Core/Src/motion_control.c
Core/Inc/motion_protocol.h
Core/Src/motion_protocol.c
```

职责：

- `motor_bus`：电机帧编码、发送互斥、RX 路由、ACK、心跳、位置、剩余位移和完成通知。
- `motion_control`：直边 20 ms PID、面积外环、150/180°转向、五次任务状态机。
- `motion_protocol`：无线 UART 成帧、CRC、`0x6A1` 命令解析、`0x6A3` 状态和 `0x6A5` 应答。

建议任务划分：

| 任务 | 职责 | 堆栈初值 |
| --- | --- | --- |
| `task_main` | 陀螺采样、积分、零偏，保持现状 | `384` words |
| `task_can_tx` | 车载 CAN 遥测，不执行控制 | `256` words |
| `task_can_rx` | 排空 FIFO、更新反馈、路由命令 | `256` words |
| `task_wireless` | 从 UART 环形缓冲解帧，发送遥测/状态/ACK | `384` words，按实际调整 |
| `task_motor_control` | 状态机和运动控制 | `384` words，按实际调整 |

注意：

- CMSIS-RTOS v1 当前包装层中的堆栈参数实际按 StackType_t 字数使用，不能按字节理解。
- `task_can_rx` 只做有限处理，不等待 ACK，不执行几十秒运动。
- 控制任务只使用 CAN 接收任务更新的最新快照。
- UART 中断只把字节放入环形缓冲，不解析长协议，不阻塞；`task_wireless` 每 `10 ms` 排空并处理。
- 无线发送队列满时丢弃旧的周期遥测，但不能丢弃 STOP、ACK 和错误事件。
- 所有 CAN 发送必须串行化，避免遥测和控制任务同时选择同一硬件邮箱。
- UART 发送和接收必须使用独立缓冲区或串行化机制，不能在接收中断里直接打印或阻塞。
- 不要在临界区中执行长延时或等待。
- 20 ms 控制周期使用 `vTaskDelayUntil()` 或等价单调节拍，不能使用 `HAL_Delay()`。
- 航向积分使用实际单调时间，不用固定写死 20 ms。

MCU 上建议使用 `float`。Cortex-M3 没有 FPU，`double` 在软件中较慢；但最终必须通过参数和行为对比验证浮点精度没有破坏控制效果。

## 11. 资源与构建约束

当前 FreeRTOS heap 为 `6144 B`。增加控制任务后可能不足，建议先提高到 `8192 B` 或 `9216 B`，并以运行时空闲堆和高水位为准，不要只凭链接成功判断。

验收前必须：

1. Debug 和 Release 均构建成功。
2. 从本次 ELF 读取 map，而不是旧 `build/Debug` 产物。
3. Flash 和 RAM 均与 `STM32F103XX_FLASH.ld` 的 64 KiB / 20 KiB 一致。
4. 剩余 RAM 至少保留 `2 KiB` 静态余量。
5. 运行时 FreeRTOS 空闲堆至少保留 `1 KiB`。
6. 每个任务最低栈高水位至少保留约 `128 words`。
7. 不启用浮点 `printf`，除非确实需要并重新核算 Flash。

当前本机可用工具：

```text
CMake:
C:\Users\GaoGuangLe\AppData\Local\stm32cube\bundles\cmake\4.4.0+st.1\bin\cmake.exe

GCC/Ninja:
C:\SysGCC\arm-eabi\bin

OpenOCD:
C:\Users\GaoGuangLe\AppData\Local\Programs\openocd-xpack\0.12.0-7\xpack-openocd-0.12.0-7\bin\openocd.exe

GDB:
C:\SysGCC\arm-eabi\bin\arm-none-eabi-gdb.exe
```

无线调试器配置程序：

```text
C:\Users\GaoGuangLe\Desktop\stm32\Gyroscope\tools\DAP_HS_WL\DAP_HS_WL.exe
```

独立构建命令：

```powershell
$cmake = 'C:\Users\GaoGuangLe\AppData\Local\stm32cube\bundles\cmake\4.4.0+st.1\bin\cmake.exe'
$source = 'C:\Users\GaoGuangLe\Desktop\stm32\Gyroscope'
$build = Join-Path $source 'build\McuRoundTripDebug'

& $cmake -S $source -B $build -G Ninja `
  "-DCMAKE_TOOLCHAIN_FILE=$source\cmake\gcc-arm-none-eabi.cmake" `
  -DCMAKE_MAKE_PROGRAM=C:/SysGCC/arm-eabi/bin/ninja.exe `
  -DCMAKE_BUILD_TYPE=Debug

& $cmake --build $build --parallel
```

构建通过后检查：

```powershell
& 'C:\SysGCC\arm-eabi\bin\arm-none-eabi-size.exe' `
  'build\McuRoundTripDebug\Gyroscope.elf'
```

## 12. 测试顺序

不得直接第一次就运行 5 m × 5。按以下顺序做。

### 12.1 静态和构建

1. 清理或新建独立 build 目录。
2. Debug 构建。
3. Release 构建。
4. 检查无新警告、无重复定义、无未定义符号。
5. 检查 map 中确实包含运动和协议模块。
6. 检查 ELF 时间戳来自本次构建。

### 12.2 架空车轮

1. 车轮离地。
2. 上电后确认默认释放，不自行转动。
3. 检查两轮心跳、位置、剩余位移。
4. 执行一次两轮出厂初始化。
5. 发送很小的相对目标，确认左右轮各自只动对应轮。
6. 确认前进时左轮协议负方向、右轮协议正方向。
7. 确认停止和释放命令有效。

### 12.3 陀螺与状态

1. 保持静止完成零偏。
2. 在无线 UART 逻辑标签 `0x6A0` 的 payload 中检查角度有效、温度、零偏、时间戳标志。
3. 在无线 UART 逻辑标签 `0x6A2` 的 payload 中检查角速度符号和新鲜度。
4. 确认上位机显示航向与 MCU 控制航向为同一符号约定。
5. 断开和重连上位机，确认 MCU 状态不被误清零。

### 12.4 路线 A 烧录触发专项

1. 仅构建、不烧录时，复位后 MCU 必须保持静止。
2. OpenOCD program 失败时，不得写入启动标记。
3. OpenOCD verify 失败时，不得写入启动标记。
4. program 和 verify 成功后，写入标记并复位，必须执行且只执行一次。
5. 任务完成后再次手动复位，不得重复执行。
6. 整车断电再上电且没有新烧录时，不得自动执行。
7. 无线链路在标记写入前断开时，不得产生不完整的启动请求。

### 12.5 无线 UART 专项（未来路线 B）

以下测试仅适用于将来路线 B，不属于本次路线 A：

1. 只在无线调试器的 CDC 串口打开上位机，不连接 CANable2。
2. 连续运行至少 10 分钟，检查 50 Hz 陀螺遥测、20 Hz 状态和 100 ms 心跳。
3. 注入 CRC 错误、超长 payload 和截断帧，确认 MCU 丢弃且不崩溃。
4. 拔掉无线调试器主机端或断开无线链路，确认运行中的 MCU 在 `500 ms` 内停止并释放。
5. 重新连接无线链路后查询状态，确认不会自动启动或续跑。
6. 同时打开 OpenOCD 调试和上位机 CDC，确认两者的 HID/CDC 接口互不抢占。

### 12.6 单项动作

1. 低速直行 `0.2 m`。
2. 低速直行 `1 m`。
3. `+180°` 原地转向。
4. `-180°` 原地转向。
5. 确认最终角度回绕正确。
6. 本次路线 A 必须确认陀螺转向校正开启路径可运行；关闭路径可作为调试保留。

### 12.7 单次往返

参数改为：

```text
单程 = 5 m
往返次数 = 1
速度 = 先低速，再恢复现场速度
```

检查：

- 去程目标航向。
- 远端 `+180°`。
- 返程目标航向。
- 返程结束后不再多转一次起点掉头。
- 最后执行 `-180°` 回正。
- 回正后车头与开始方向一致。

### 12.8 完整 5×5

1. 至少 5.5 m 安全距离。
2. 使用与上位机基线相同的场地、电量、轮胎、参数。
3. 完成五次往返。
4. 记录每一轮：
   - 去程起终航向。
   - 远端掉头后航向。
   - 返程起终航向。
   - 起点掉头后航向。
   - 每轮净纵向、净横向。
   - 面积积分、临时目标、饱和、振荡。
   - 轮程和陀螺一致性。
5. 连续至少 3 次全任务，检查重复性。

## 13. 验收标准

### 13.1 功能硬门槛

以下任一项失败，本次任务只能标记为失败：

- 五次往返次数不是 5。
- 掉头方向序列错误。
- 最终没有回到起始车头方向。
- 任一轮长期无反馈。
- 陀螺反馈过期仍继续控制。
- 任意时刻同时存在 PC 和 MCU 两套运动目标。
- 出错后电机仍保持使能并继续接收新运动目标。
- 上电或复位后状态混乱，不能明确恢复到安全状态。

### 13.2 与上位机效果对比

在同一硬件条件下，将 MCU 结果与当前 `Gyroscope_WFM` 结果做 A/B 对比。不能只用“看起来能回来”代替记录。

建议通过条件：

| 指标 | 建议通过条件 |
| --- | --- |
| 五次完成 | `5/5` 次全部完成 |
| 最终航向 | `±0.20°` 内，或不比上位机差 `0.10°` |
| 最终回位距离 | 不劣于上位机最近 3 次平均值 `+10 mm` |
| 单轮方向 | 左 `-1`、右 `+1`，无镜像错误 |
| 单程距离 | 两轮反馈进入现场 `10 counts` 容差 |
| 横向累积 | 五次内不得出现逐次单调扩大的失控趋势 |
| 持续振荡 | 不应持续出现 1 秒内 4 次以上方向反转 |
| 失控风险 | 无堵转、无 CAN 冲突、无未释放 |

本机最近一次上位机记录为：

```text
2026-12-03T14:54:48
回位 L = 16.6 mm
纵向 = 0.4 mm
横向 = 16.6 mm
最终航向偏差 = -0.042°
最终航向 = 0.042°
```

该值只能作为同一套硬件和环境的对照，不应作为所有场地的固定保证。

### 13.3 日志和证据

若上位机增加 MCU 状态显示，应能导出：

- 每次任务开始/结束时间。
- 固件版本和配置 CRC。
- 上电编号或会话号。
- 每轮阶段和状态。
- 航向、角速度、左右轮位置、剩余位移。
- 内外环输出和饱和状态。
- 最终回位和航向。
- 错误码、最后一次车载 CAN 反馈时间和最后一次无线 UART 收包时间。

只有 SWD Watch 或 LED 不能代替自动可复查日志。

## 14. 异常恢复

| 场景 | 要求 |
| --- | --- |
| 运行中点击停止 | 立即停止继续下发目标，两轮释放，进入 `STOPPED` |
| 上位机/无线 UART 断开 | `RUNNING/ARMED` 下心跳超过 `500 ms`，停止继续下发目标并释放双轮 |
| 上位机重新连接 | 查询 `0x6A3`，不得重启已经运行的任务 |
| MCU 复位 | 旧任务不续跑；两轮先释放；按 AUTO/HOST 模式重新准备 |
| 电机掉电重启 | MCU 与上位机都必须执行左右轮重新初始化 |
| CAN 总线断开 | 超时中止、释放、报 `CAN` 错误；恢复后不自动续跑 |
| 无线 DAP UART 断开 | `RUNNING/ARMED` 状态下心跳超 `500 ms` 立即中止、释放、报 `WIRELESS_LINK_LOST` |
| CAN bus-off | 中止任务，尝试停止/释放控制器，重配 CAN，进入错误状态 |
| 陀螺校准失败 | 不运动，报 `GYRO_CALIBRATION` |
| 位置长时间不变 | 判堵转，停止并释放 |
| 外部上位机同时控制 | 中止 MCU 任务并报 `EXTERNAL_CONTROL_CONFLICT` |
| 参数非法 | 保持旧值，返回 `INVALID_ARGUMENT` |

任何错误都不能被下一个周期静默清零。错误应锁存到 `CLEAR` 或重新上电。

## 15. 上位机侧配套改造

当前选定路线 A，因此本次必须实现 15.7 的“构建、无线烧录、调试和参数生成”。15.1～15.6 是将来增加无线 UART 后路线 B 的详细参考，不属于本次验收。

上位机的“连接”不能继续只按 CANable2/SLCAN 打开串口。新增 `WirelessDapTransport`：

- 枚举 CDC 串口，并优先识别 `VID_FAED&PID_4873&MI_02`。
- 用二进制 UART 帧收发，不发送 SLCAN 的 `C\r`、`t...\r` 文本。
- 同一个无线调试器的 CMSIS-DAP HID 接口仍交给 OpenOCD；CDC 串口交给上位机，二者是复合设备的不同接口。
- 选择一个明确的“无线 DAP 串口”，不要继续把默认 `COM4` 写死；端口号变化时按设备信息重新识别。
- 普通串口终端、串口助手和上位机不能同时打开同一个 CDC 端口。

### 15.1 控制模式选择

整车页增加明确的控制模式选择：

```text
[PC 直控（仅本地CAN）]  [MCU 无线自主]
```

两个模式互斥：

- `PC 直控（仅本地CAN）`：只有 CANable2 已物理接入车载 CAN 时可用，保留现有手动运动、初始化、往返和正方形功能。
- `MCU 无线自主`：上位机通过无线 DAP UART 控制 MCU；PC 不再执行 `DualWheelController.RunBackAndForthAsync()`。
- 切换模式时若电机已使能，先停止并释放。
- 模式切换不能只改变界面显示，必须同时关闭另一套电机命令发送路径。

不得把 MCU 开始按钮接到现有 PC 版 `RunBackAndForthAsync()` 上。那只是旧上位机在本地执行，并没有让 MCU 接管。

### 15.2 上位机界面必须提供的控件

在整车页增加一块“MCU 往返任务”区域：

| 控件 | 类型 | 行为 |
| --- | --- | --- |
| 无线连接状态 | 只读文字 | `未连接 / UART已连接 / 调试器在线 / 状态超时` |
| MCU 状态 | 只读文字 | `READY/RUNNING/DONE/ERROR...` |
| 当前阶段 | 只读文字 | `去程/远端掉头/返程/起点掉头/最终回正` |
| 当前轮次 | 只读文字 | `0/5`～`5/5` |
| 当前航向 | 数值 | 显示 `0x6A0` 或状态帧中的有效航向 |
| 剩余/错误 | 数值或文字 | 显示错误码中文说明 |
| 开始 MCU 5×5 | 主按钮 | 通过无线 UART 发送 `0x6A1 START` |
| 停止并释放 | 危险按钮 | 通过无线 UART 发送 `0x6A1 STOP` |
| 查询状态 | 普通按钮 | 通过无线 UART 发送 `0x6A1 QUERY` |
| 应用参数 | 主按钮 | 执行参数事务并显示 ACK |
| 恢复默认参数 | 普通按钮 | 发送默认参数事务 |

必须设置可输入参数：

| 界面参数 | 单位 | 建议范围 | 写入字段 |
| --- | --- | --- | --- |
| 直线速度 | `m/s` | `0.0001～5.0` | `0x03` |
| 直线加速度 | `m/s²` | `0.0001～20.0` | `0x04` |
| 单程距离 | `m` | `0.1～20.0`，本任务默认 `5.0` | `0x01` |
| 往返次数 | 次 | `1～20`，本任务验收固定 `5` | `0x02` |
| 轮距 | `mm` | `10～5000` | `0x05` |
| 直线距离比例 | 倍数 | `0.05～20.0` | `0x06` |
| 直线航向校准 | `°` | `-5～5` | `0x07` |
| 航向修正权限 | `%` | `5～80` | `0x08` |
| 转向速度 | `°/s` | `0.001～360` | `0x09` |
| 转向加速度 | `°/s²` | `0.001～5000` | `0x0A` |
| 陀螺转向校正 | 勾选 | `开/关` | `0x0B` |
| 位置容差 | `0.1 mm 计数` | `1～500` | `0x0C` |
| 两轮力矩等级 | 等级 | `1～15` | `0x0D` |

参数输入可以沿用现有速度、加速度和标定字段，但必须：

1. 与 `car-profile-v2.json` 双向同步。
2. 点击“应用参数”前只修改 PC 本地值，不发送电机速度帧。
3. 点击“应用参数”后执行 `BEGIN -> SET* -> COMMIT`。
4. MCU 返回成功 ACK 后，才把界面标记为“MCU 已应用”。
5. MCU 返回失败时保留错误信息，并把界面配置标记为“未应用”或恢复为 MCU 已知值。
6. 运行中禁用所有参数输入和“应用参数”按钮。

### 15.3 点击开始流程

点击“开始 MCU 5×5”后：

1. 检查无线 DAP 的 CDC 串口已打开、收到有效 MCU 心跳、处于 MCU 自主模式、没有 PC 本地任务。
2. 检查最近一次状态为 `READY`，且参数已应用或没有未提交修改。
3. 弹出安全确认，显示速度、加速度、单次距离、次数、方向修正和“前方至少 5.5 m”。
4. 通过无线 UART 发送 `0x6A1 START`，等待 `0x6A5 OK`，超时建议 `500 ms`，最多重试 2 次且使用相同请求序号。
5. 收到 ACK 后按钮文字切换为“启动中”，等待 `0x6A3` 进入 `ARMED/RUNNING`。
6. 成功后只保留“停止”按钮可用；所有 PC 直控运动按钮禁用。
7. 失败时显示 NACK 原因，不能假装任务已经开始。

### 15.4 点击停止流程

点击“停止并释放”后：

1. 立即禁用开始和参数按钮。
2. 通过无线 UART 发送 `0x6A1 STOP`，等待 ACK。
3. 等待 MCU 状态进入 `STOPPED/ERROR/DONE` 且两轮已释放。
4. MCU 在 `500 ms` 内没有 ACK 时，界面显示“停止命令未确认”。正式无线拓扑没有电脑到 CAN 的直接通路，不能提供“由 PC 直接发 CAN 释放”的假按钮。
5. 此时应重发 STOP、检查无线 UART，并提示用户在车旁切断电机动力；恢复后必须重新上电确认。
6. 用户再次启动前必须 `QUERY` 并确认 MCU 已停止、两轮已释放。

正常停止不能靠关闭上位机窗口完成，也不能只修改界面状态。

### 15.5 状态与重连

上位机连接或重新连接后：

1. 打开无线 DAP 对应的 CDC 串口后，发送一次 `0x6A1 QUERY`。
2. 解析 `0x6A3`，显示 MCU 当前状态和轮次。
3. 如果状态是 `RUNNING`，禁止 PC 直控，不要重启任务。
4. 如果状态是 `DONE/ERROR/STOPPED`，显示结果和错误码。
5. 如果连续 `1.5 s` 没有状态帧，界面显示“MCU 状态陈旧”，但仍然禁止 PC 与 MCU 双控。
6. 上位机重连不能自动发送 START、STOP、初始化或运动目标。

### 15.6 初始化流程

MCU 上电后自行初始化的状态应通过 `0x6A3` 显示。

如果 MCU 停在 `WAIT_MOTORS`，上位机可以提供“初始化 MCU 两轮”按钮，发送 `0x6A1 INIT_MOTORS`。旧上位机的“初始化左右轮”按钮在 MCU 自主模式下必须走这条 MCU 命令，不能再直接发送现有初始化帧。

只有状态进入 `READY` 才启用开始按钮。

### 15.7 路线 A：上位机“构建、无线烧录、调试”

如果暂时不增加 UART，请把上位机实现成开发工具，而不是实时遥控器。

建议增加独立“固件工具”页：

| 控件 | 行为 |
| --- | --- |
| MCU 参数 | 编辑速度、加速度、轮距等 |
| 生成配置 | 从参数生成 `Core/Inc/mcu_runtime_config.h` |
| 构建 Debug | 调用 CMake 生成 Debug 固件 |
| 构建并无线烧录 | 构建后调用 OpenOCD，经 CMSIS-DAP 无线 SWD 烧录并 verify |
| 开始调试 | 启动 VS Code Cortex-Debug 或 OpenOCD + GDB |
| 查看构建日志 | 显示编译器、OpenOCD 的完整输出 |

“MCU 参数”至少包括：

| 参数 | 默认值 | 可修改 |
| --- | --- | --- |
| 直线速度 | `1.5 m/s` | 是 |
| 直线加速度 | `0.5 m/s²` | 是 |
| 转向速度 | `80°/s` | 是 |
| 转向加速度 | `200°/s²` | 是 |
| 单程距离 | `5.0 m` | 是，验收仍使用 `5.0 m` |
| 往返次数 | `5` | 是，验收仍使用 `5` |
| 轮距 | `385 mm` | 是 |
| 直线距离比例 | `1.0` | 是 |
| 直线航向校准 | `0°` | 是 |
| 航向修正权限 | `25%` | 是 |
| 陀螺转向终点校正 | 开启 | 是，本次验收固定开启 |
| 位置容差 | `10 counts` | 是 |
| 力矩等级 | `14` | 是 |

上位机生成：

```c
/* Core/Inc/mcu_runtime_config.h */
#define MCU_CFG_LINEAR_SPEED_MPS         1.5f
#define MCU_CFG_LINEAR_ACCEL_MPS2        0.5f
#define MCU_CFG_TURN_SPEED_DPS           80.0f
#define MCU_CFG_TURN_ACCEL_DPS2          200.0f
#define MCU_CFG_LEG_DISTANCE_M           5.0f
#define MCU_CFG_ROUND_TRIPS              5U
#define MCU_CFG_TRACK_WIDTH_MM           385.0f
#define MCU_CFG_DISTANCE_SCALE           1.0f
#define MCU_CFG_HEADING_CAL_DEG          0.0f
#define MCU_CFG_CORRECTION_LIMIT_PERCENT 25U
#define MCU_CFG_TURN_GYRO_CORRECTION     1U
#define MCU_CFG_POSITION_TOLERANCE       10U
#define MCU_CFG_TORQUE_LEVEL             14U
```

配置头必须由固定模板生成，包含配置版本或哈希，并把生成结果记录在上位机日志中。

安全约束：

1. 不使用字符串拼接执行任意 shell 命令。
2. 只允许预定义参数进入生成的配置头，不从上位机直接改任意 C 代码。
3. 构建前校验参数范围和固件目标。
4. 烧录前必须确认电机已释放，或明确提示用户切断电机动力。
5. 无线烧录和 verify 全部成功后写入一次性启动标记，再 reset；标记缺失时复位后必须静止。
6. 运行中不显示可用的“停止”假按钮。路线 A 的正常停止手段仍然是切断电机动力或物理断电。
7. GDB 调试时 CPU 被暂停不代表外部电机控制器被释放，不能把暂停误认为停车。

路线 A 可以满足“修改程序后通过无线链路烧录和调试”，但不能满足“运行中通过上位机开始、停止和改参数”。后者仍是路线 B。

### 15.8 推荐代码边界

在 `Gyroscope_WFM` 中建议新增：

```text
Models/McuTaskModels.cs
Services/McuRuntimeConfigWriter.cs
Services/McuFirmwareBuildService.cs
Services/WirelessSwdFlashService.cs
```

职责：

- `McuTaskModels`：参数范围、固件构建状态和错误信息。
- `McuRuntimeConfigWriter`：把界面参数写成 `Core/Inc/mcu_runtime_config.h`，使用固定模板和原子替换。
- `McuFirmwareBuildService`：调用本机 CMake，捕获退出码和完整日志。
- `WirelessSwdFlashService`：调用 OpenOCD 无线 CMSIS-DAP 烧录、verify，成功后写入一次性运行标记并 reset。
- `CarControlView`：只负责控件、显示和用户操作，不直接拼接 shell 命令。

测试要求：

- 参数范围、配置头生成和原子替换测试。
- CMake 成功/失败退出码与日志捕获测试。
- OpenOCD program/verify 失败时绝不写运行标记的测试。
- program + verify 成功后才写运行标记的顺序测试。
- 普通复位没有标记时不运动测试。
- 一次性标记被消费后，再次复位不重复运动测试。
- 用模拟构建/烧录工具做无硬件测试，不实际烧录。

路线 A 的“开始”按钮建议改名为“构建、无线烧录并运行”，不得冒充运行中 Start；“停止”按钮不提供，必须明确显示需要切断电机动力。

## 16. 交付物

执行完成后至少提交：

```text
Core/Inc/motor_control.h
Core/Src/motor_control.c
Core/Inc/mcu_runtime_config.h
Core/Inc/flash_run_marker.h
Core/Src/flash_run_marker.c
```

路线 B 将来增加 UART 时才需要：

```text
Core/Inc/motion_protocol.h
Core/Src/motion_protocol.c
Core/Inc/wireless_uart.h
Core/Src/wireless_uart.c
Core/Inc/usart.h
Core/Src/usart.c
```

同时更新：

```text
CMakeLists.txt
Core/Src/can.c
Core/Inc/can.h
Core/Src/freertos.c
README.md
```

路线 A 不要求修改 `Gyroscope.ioc` 增加 UART；但如果一次性启动标记使用备份寄存器，需要确认 PWR/BKP 时钟和写保护处理。

上位机工程至少更新：

```text
Gyroscope_WFM/Models/McuTaskModels.cs
Gyroscope_WFM/Services/McuRuntimeConfigWriter.cs
Gyroscope_WFM/Services/McuFirmwareBuildService.cs
Gyroscope_WFM/Services/WirelessSwdFlashService.cs
Gyroscope_WFM/UI/CarControlView.cs
Gyroscope_WFM/README.md
```

README 必须写明：

- 普通复位不运行、仅无线烧录成功后单次运行的机制。
- 当前默认配置。
- 上下位机共用的参数版本或哈希。
- 构建和烧录命令。
- 复位、错误、重新烧录和手动断电流程。
- 已知限制。
- Debug/Release 资源占用。

提交时不要把 `build/`、调试产物或旧缓存当作源码提交。

## 17. “代码修改、烧录、调试”接口边界

当前上位机 `Gyroscope_WFM` 不能修改 STM32 C 源码，不能编译 MCU 工程，也不能通过 CANable2 烧录 MCU。

本项目电脑和小车之间使用无线 CMSIS-DAP 烧录/调试链路，不是通过 CAN 报文烧录。工程中的无线配置程序和备份位于：

```text
tools/DAP_HS_WL/DAP_HS_WL.exe
tools/DAP_HS_WL_HOST_master.backup.txt
tools/DAP_HS_WL_TARGET_CONF.backup.txt
```

当前观察到电脑端无线调试器为：

```text
设备名：Horco CMSIS-DAP v2
VID:PID：0xFAED:0x4873
调试器同时提供一个 CDC 串口，本机曾显示为 COM7
无线配置速率：2M
```

路线 A 当前只有一条无线开发链路：

```text
无线 CMSIS-DAP/SWD：电脑 -> 调试器主机端 -> 无线 -> 调试器目标端 -> MCU
车载 CAN：MCU -> CAN1 -> 电机控制器
```

因此：

- 路线 A 不连接无线 UART，也没有运行中开始、停止和参数下发。
- 上位机通过 SWD 烧录固件并读取调试变量。
- 车载 CAN 断开时，MCU 必须报电机 CAN 故障并停止。
- CANable2 直控界面只作为本地台架工具保留，路线 A 正式运行应隐藏或禁用。

当前工程已有 `Gyroscope: Build, Flash and Verify (DAPLink)`：

- 编译入口：`.vscode/tasks.json`
- 烧录：OpenOCD + 无线 CMSIS-DAP + SWD
- 调试：`.vscode/launch.json`
- 目标侧连接：PA13 / PA14，另接 3.3 V 和 GND

路线 A 不要求连接 UART。按 V5 原理图，当前 `CON1` 只有 SWD、3V3 和 GND，这正好满足路线 A。

### 17.1 无线烧录前检查

每次通过无线链路烧录前必须：

1. 给小车和目标侧调试器供电。
2. 打开 `DAP_HS_WL.exe`，确认主机端和目标端已经配对并显示在线。
3. 确认无线地址、主从模式与当前设备一致，不要混用其它小车的备份配置。
4. 在电脑设备管理器确认 `Horco CMSIS-DAP v2` 正常。
5. 直接切断电机驱动电源，并确认车辆不会移动。
6. 在 VS Code 执行 `Gyroscope: Build, Flash and Verify (DAPLink)`。
7. 确认 OpenOCD 完成 `program ... verify`。
8. 只有上一步成功后才写入一次性运行标记。
9. 执行 reset，随后通过 GDB/OpenOCD 读取调试变量。

2026-12-03 本机检查时，OpenOCD 能识别主机端：

```text
CMSIS-DAPv2 VID:PID=0xfaed:0x4873
```

但在当时目标端未确认在线的条件下返回：

```text
Error: CMSIS-DAP command CMD_INFO failed.
```

这首先应检查目标端供电、无线配对、目标侧 SWD 接线和无线链路，而不是先怀疑 C 源码或 CMake。只有无线主机端和目标端都正常后，才能判断烧录器与目标芯片通信成功。

如果无线链路偶发不稳定，可先把 OpenOCD 的 `adapter speed 1000` 临时降为 `500` 或 `100` 再测试；稳定后记录实际有效速度，不要用降低速度掩盖掉目标端掉电。

### 17.2 无线复位与重新上电的区别

- 无线调试器的 `reset` 只复位 MCU，不保证外部电机控制器同时断电。
- 物理重新上电会同时复位 MCU、无线目标端和电机控制器，状态更明确。
- 没有一次性运行标记时，任何复位都只进入静止自检。
- 烧录和 verify 成功后，上位机写入一次性标记并 reset，MCU 才会进入 3 秒倒计时。
- 手动复位不会重新触发已经消费的标记。

因此正确工作流是：

```text
在 Codex/VS Code/IDE 或上位机参数页中修改配置
-> 生成 mcu_runtime_config.h
-> CMake/Ninja/GCC 编译
-> 无线 CMSIS-DAP/OpenOCD 烧录并 verify
-> 写入一次性运行标记
-> reset
-> MCU 自动执行一次 5×5
-> GDB 断点/Watch 调试 MCU
```

如果无线调试器目标端未上线，则上位机不能烧录、复位或读取 MCU 状态。

路线 A 的上位机必须负责：

- 生成配置头。
- 启动编译器并捕获结果。
- 启动 OpenOCD 进行无线 program 和 verify。
- 仅在两者成功后写入一次性运行标记。
- 复位和启动 GDB 调试。

烧录失败、verify 失败、无线链路中断或进程被取消时，必须保持标记未设置，确保 MCU 不运动。

### 17.3 通过无线 SWD/GDB 读取结果

固件必须提供稳定的全局调试结构：

```c
volatile MotorControl_DebugInfo_t g_motor_control_debug;
```

至少包含：

```text
state
error
phase
round
reference_heading_deg
heading_deg
heading_error_deg
left_start_position
left_position
left_target_position
left_remaining
right_start_position
right_position
right_target_position
right_remaining
heading_area_deg_meters
maximum_heading_error_deg
left_heartbeat_frames
right_heartbeat_frames
left_completion_frames
right_completion_frames
error_tick
```

调试入口：

```powershell
& 'C:\SysGCC\arm-eabi\bin\arm-none-eabi-gdb.exe' `
  'build\Debug\Gyroscope.elf'
```

GDB 中：

```gdb
target extended-remote localhost:3333
p g_motor_control_debug
p g_motor_control_debug.round
p g_motor_control_debug.heading_error_deg
p g_motor_control_debug.left_position
p g_motor_control_debug.right_position
```

使用 Cortex-Debug 调试时应保存 Watch 配置，至少监控：

```text
g_motor_control_debug.state
g_motor_control_debug.phase
g_motor_control_debug.round
g_motor_control_debug.heading_deg
g_motor_control_debug.heading_error_deg
g_motor_control_debug.left_position
g_motor_control_debug.right_position
g_motor_control_debug.left_remaining
g_motor_control_debug.right_remaining
g_motor_control_debug.error
```

暂停 CPU 不等于车辆停止。只有确认两轮已释放或电机已断电时，才能在车辆可能运动的状态下长时间停在断点。

## 18. 最终完成定义

路线 A 只有当以下全部完成时，才能宣布任务完成：

1. MCU 源码位于当前 `Gyroscope` 工程并可独立构建。
2. Debug 和 Release 均通过。
3. 五次往返、两次交替掉头和最终 180°回正全部运行。
4. 上位机可以修改速度等参数并生成 MCU 配置头。
5. 上位机可以调用 CMake 完成 Debug/Release 编译。
6. 通过无线 CMSIS-DAP 完成至少一次 program、verify 和 reset。
7. 复位后 MCU 使用最新烧录参数自动执行一次 5×5。
8. 任务失败时释放双轮，状态可通过 SWD/GDB、LED 和内部诊断变量判断。
9. 同场对比 MCU 与旧上位机结果，并保存日志和参数版本。
10. README 明确路线 A 不支持运行中开始、停止和实时调参。
11. 无 PC/MCU 双主控冲突。
12. 所有未完成项和硬件未验证项被明确标出，不作虚假完成声明。

路线 B 的无线开始、停止和实时参数修改应在增加 UART 后另立验收，不得用路线 A 的结果冒充。

