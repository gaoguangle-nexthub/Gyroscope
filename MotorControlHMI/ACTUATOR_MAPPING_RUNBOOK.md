# 飞箱电机角色映射修改手册

更新日期：2026-12-10  
适用范围：FlyBox 飞箱调试上位机（`MotorControlHMI`）

## 1. 当前现场映射

| 设备号 | 机械角色 | SN |
| ---: | --- | --- |
| 1 | 右传送带 | `17050407F5AE00` |
| 2 | 移动机械臂 | `18031C07E3FD00` |
| 3 | 左传送带 | `17050A0752B800` |
| 4 | 旋转机械臂 | `17061E0791FC00` |
| 5 | 钩爪 | `17061D07EEF900` |

传送带同步控制设备 `1 + 3`。

## 2. 必须区分“SN、设备号、马达号”

- `SN`：电机硬件的固定编号，不会因为重新绑定而改变。
- `设备号`：CAN 总线通信地址，是可改写的参数。
- `马达号`：旧版控制器初始化帧中的内部字段，不是机械身份。

判断电机是否“乱了”，应以“点击某个机械角色后，实际哪个机构运动”为准，
不能只看卡片上的编号。

## 3. 修改入口

角色映射的权威位置：

- `Models/ActuatorRoleBindings.cs`
  - `RightConveyorRole`
  - `MovingArmRole`
  - `LeftConveyorRole`
  - `RotatingArmRole`
  - `GripperRole`
  - `RoleNames`
  - `CreateDefaultSerialNumbers()`

界面角色名称与卡片顺序：

- `UI/MultiMotorWorkbenchForm.cs`
  - `AxisRoleNames`
  - `MotorCardDisplayOrder`

运行参数和已保存的 SN 映射：

```text
%LOCALAPPDATA%\MotorControlHMI\flybox-workbench-v1.json
```

重点字段：

```json
{
  "SerialNumberByActuatorRole": {
    "1": "右传送带 SN",
    "2": "移动机械臂 SN",
    "3": "左传送带 SN",
    "4": "旋转机械臂 SN",
    "5": "钩爪 SN"
  }
}
```

如果只交换两个机械角色的设备地址，需要同时更新代码默认映射和该设置文件，
否则程序重启后可能继续读取旧绑定。

## 4. 以后如何描述问题

推荐直接使用下面格式：

```text
我运动[角色A]，实际动的是[角色B]。
其他机构没有变化。
```

示例：

```text
我运动钩爪，实际动的是旋转机械臂，其他没变。
```

如果还观察到传送带、移动臂或距离不对，再分别说明：

```text
距离不对：命令 100 mm，实际约 80 mm。
```

## 5. 标准修改步骤

1. 记录用户观察到的“控制角色”和“实际动作角色”。
2. 只交换或修改对应的角色地址，不改快捷任务流程。
3. 同步修改 `ActuatorRoleBindings.RoleNames`。
4. 同步修改 `CreateDefaultSerialNumbers()` 中每个角色对应的 SN。
5. 同步修改 `AxisRoleNames`。
6. 调整 `MotorCardDisplayOrder`，保持卡片顺序为：
   `移动机械臂、旋转机械臂、钩爪、传送带`。
7. 检查设置文件中的 `SerialNumberByActuatorRole` 是否与新角色一致。
8. 默认不要修改轮径、速度、加速度、TOF ID、快捷任务阈值和标定值。
9. 重新构建：

```powershell
dotnet build .\MotorControlHMI.csproj -c Debug
```

10. 关闭旧窗口，重新启动程序，再连接和扫描。
11. 扫描后核对每张卡片显示的设备号和 SN。
12. 至少分别点动一次相关机构，确认没有串轴。

## 6. 只交换两个角色时的模板

例如从：

```text
4 = 钩爪
5 = 旋转机械臂
```

改成：

```text
4 = 旋转机械臂
5 = 钩爪
```

需要同步交换：

- 两个角色常量。
- `RoleNames` 中第 4、5 项。
- `CreateDefaultSerialNumbers()` 中第 4、5 项 SN。
- `AxisRoleNames` 中第 4、5 项。
- 设置文件 `SerialNumberByActuatorRole` 中第 4、5 项。

其他角色保持不动。

## 7. 不要误判的情况

- `SN 未关联`：通常是尚未扫描、设备暂未上线或绑定尚未恢复，不代表 SN 改变。
- 轮径、速度、加速度为空：先检查设置文件，不要改角色映射。
- 前后/左侧 TOF ID 为空：应恢复为 `25`、`26`，不要改电机映射。
- 距离不准但实际机构正确：这是标定或运动参数问题，不是角色映射问题。
- 快捷任务步骤错误：先核对每一步实际下发设备号，不要直接修改流程。
- “动了一点点”：先区分机械限位/刮擦、标定比例和角色错误，不能只凭编码器有位移判定成功。

## 8. 当前修改范围约束

今后若用户只要求修复“电机角色乱了”：

- 不改快捷任务流程。
- 不改钩爪行程。
- 不改速度、加速度、轮径。
- 不改 TOF 参数。
- 不改标定算法。
- 只修改角色、设备号和对应 SN 映射。

