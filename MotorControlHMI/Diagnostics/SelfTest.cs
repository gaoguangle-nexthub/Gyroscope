using System.Buffers.Binary;
using MotorControlHMI.Models;
using MotorControlHMI.Protocol;
using MotorControlHMI.Services;

namespace MotorControlHMI.Diagnostics;

internal static class SelfTest
{
    public static string Run()
    {
        var failures = new List<string>();
        var profile = new MotorProfile
        {
            DeviceId = 1,
            QueryDeviceId = 1,
            CountsPerTurn = 3600,
            ByteOrder = ByteOrderMode.LittleEndian,
            PositionLayout = PositionResponseLayout.Auto
        };

        var query = MotorProtocol.BuildPositionQuery(1);
        Expect(
            MotorProtocol.FormatSlcanFrame(query) == "t40820108\r",
            "位置查询 SLCAN",
            failures);

        var target = MotorProtocol.BuildTargetPosition(
            3600,
            1,
            MotorProtocol.RelativeTarget,
            ByteOrderMode.LittleEndian);
        Expect(
            Convert.ToHexString(target.Data) == "100E00000100",
            "360°相对目标编码",
            failures);

        var bigTarget = MotorProtocol.BuildTargetPosition(
            0x01020304,
            1,
            MotorProtocol.AbsoluteTarget,
            ByteOrderMode.BigEndian);
        Expect(
            Convert.ToHexString(bigTarget.Data) == "010203040105",
            "大端目标编码",
            failures);

        var absoluteZeroTarget = MotorProtocol.BuildTargetPosition(
            0,
            1,
            MotorProtocol.AbsoluteTarget,
            ByteOrderMode.LittleEndian);
        Expect(
            Convert.ToHexString(absoluteZeroTarget.Data) == "000000000105",
            "绝对零位目标编码",
            failures);

        var speedFrame = MotorProtocol.BuildSpeed(
            200,
            1,
            ByteOrderMode.LittleEndian);
        Expect(
            speedFrame.Id == MotorProtocol.SetSpeedId &&
            Convert.ToHexString(speedFrame.Data) == "C800000001",
            "速度设置编码",
            failures);

        var accelerationFrame = MotorProtocol.BuildAcceleration(
            4000,
            1,
            ByteOrderMode.LittleEndian);
        Expect(
            accelerationFrame.Id == MotorProtocol.SetAccelerationId &&
            Convert.ToHexString(accelerationFrame.Data) == "A00F000001",
            "加速度设置编码",
            failures);

        Expect(
            GripperMotion.TargetPositionUnits(85.0) == 8500,
            "钩爪 85 mm 行程换算",
            failures);

        Expect(
            GripperMotion.PartialRetractTravelMillimeters == 40.0 &&
            GripperMotion.TargetPositionUnits(
                GripperMotion.PartialRetractTravelMillimeters) == 4000,
            "钩爪收回45°恢复为 4 cm 行程",
            failures);

        Expect(
            GripperMotion.CanAdvanceToNextState(
                targetReached: true,
                selfMoved: true,
                allowPhysicalStop: false) &&
            GripperMotion.CanAdvanceToNextState(
                targetReached: false,
                selfMoved: true,
                allowPhysicalStop: true) &&
            !GripperMotion.CanAdvanceToNextState(
                targetReached: false,
                selfMoved: true,
                allowPhysicalStop: false) &&
            !GripperMotion.CanAdvanceToNextState(
                targetReached: false,
                selfMoved: false,
                allowPhysicalStop: true),
            "钩爪到位策略可区分完整到位与机械受阻后继续",
            failures);

        Expect(
            !QuickTaskPickupPosition.TryGetDeliveryTarget(
                null,
                out _) &&
            QuickTaskPickupPosition.TryGetDeliveryTarget(
                -1250,
                out var pickupDeliveryTarget) &&
            pickupDeliveryTarget == -1250,
            "送货复用取货时记录的原始编码坐标",
            failures);

        var torqueFrame = MotorProtocol.BuildTorqueConfiguration(1, 15);
        Expect(
            torqueFrame.Id == MotorProtocol.InitializeMotorId &&
            Convert.ToHexString(torqueFrame.Data) == "B4CFCFFF005F8101",
            "最大力矩初始化编码",
            failures);
        var secondTorqueFrame = MotorProtocol.BuildTorqueConfiguration(2, 15, 2);
        Expect(
            Convert.ToHexString(secondTorqueFrame.Data) == "B4CFCFFF005F8202",
            "第二台电机马达号编码",
            failures);
        var oppositeDirectionFrame = MotorProtocol.BuildTorqueConfiguration(
            2,
            15,
            2,
            directionBit: false);
        Expect(
            Convert.ToHexString(oppositeDirectionFrame.Data) == "B4CFCFFF005F0202",
            "电机方向位编码",
            failures);

        var torqueFeedbackFrame = new CanFrame(
            DateTimeOffset.Now,
            MotorProtocol.TorqueFeedbackBaseId + 1,
            false,
            [0x00, 0x00, 0x34, 0x12]);
        Expect(
            MotorProtocol.TryDecodeTorqueFeedback(
                torqueFeedbackFrame,
                1,
                ByteOrderMode.LittleEndian,
                out var decodedTorque) &&
            decodedTorque == 0x1234,
            "力矩反馈解码",
            failures);

        var littlePositionFrame = new CanFrame(
            DateTimeOffset.Now,
            MotorProtocol.QueryResponseId,
            false,
            [0x10, 0x0E, 0x00, 0x00, 0x01, 0x08]);
        Expect(
            MotorProtocol.TryDecodePosition(
                littlePositionFrame,
                profile,
                out var littleSample,
                out _) &&
            littleSample.Position == 3600 &&
            Math.Abs(littleSample.CumulativeAngleDegrees - 360.0) < 0.001 &&
            Math.Abs(littleSample.AngleDegrees) < 0.001,
            "自动识别数值在前的位置应答",
            failures);

        var commandPrefixFrame = new CanFrame(
            DateTimeOffset.Now,
            MotorProtocol.QueryResponseId,
            false,
            [0x08, 0x01, 0x10, 0x0E, 0x00, 0x00]);
        Expect(
            MotorProtocol.TryDecodePosition(
                commandPrefixFrame,
                profile,
                out var commandSample,
                out _) &&
            commandSample.Position == 3600 &&
            commandSample.ResolvedLayout == PositionResponseLayout.CommandDeviceValue,
            "命令+设备+数值布局",
            failures);

        var ackFrame = new CanFrame(
            DateTimeOffset.Now,
            MotorProtocol.AckId,
            false,
            [0x16, 0x04, 0x01]);
        Expect(
            MotorProtocol.TryDecodeAck(ackFrame, out var ack) &&
            ack.LittleEndianOriginalId == MotorProtocol.SetTargetPositionId &&
            ack.DeviceId == 1,
            "ACK 解码",
            failures);

        byte[] initializationData = [0xB4, 0xCF, 0xCF, 0xFF, 0x00, 0x5F, 0x81, 0x01];
        var initializationFrame = MotorProtocol.BuildMotorInitialization(initializationData);
        Expect(
            initializationFrame.Id == MotorProtocol.InitializeMotorId &&
            initializationFrame.Data.SequenceEqual(initializationData),
            "0x0316 手动初始化帧",
            failures);

        var errorFrame = new CanFrame(
            DateTimeOffset.Now,
            0x0100,
            false,
            [0x04, 0x01]);
        Expect(
            MotorProtocol.TryDecodeMotorError(errorFrame, out var errorCode, out _) &&
            errorCode == 0x0104,
            "错误码解码",
            failures);

        var interruptedDeviceFrame = new CanFrame(
            DateTimeOffset.Now,
            0x0102,
            false,
            [0x08, 0x01]);
        Expect(
            MotorProtocol.TryDecodeMotionError(
                interruptedDeviceFrame,
                2,
                out var interruptedCode,
                out var interruptedDescription) &&
            interruptedCode ==
                MotorProtocol.CommunicationInterruptedError &&
            interruptedDescription.Contains(
                "通信中断",
                StringComparison.Ordinal),
            "设备号 2 的 0801 回包识别为电机通信中断",
            failures);

        var completionFrame = new CanFrame(
            DateTimeOffset.Now,
            0x0102,
            false,
            [0x34, 0x12]);
        Expect(
            !MotorProtocol.TryDecodeMotionError(
                completionFrame,
                2,
                out _,
                out _),
            "设备号 2 的 3412 回包不按错误中止",
            failures);

        var normalized = MotorProtocol.NormalizeAngle(-0.1);
        Expect(
            Math.Abs(normalized - 359.9) < 0.0001,
            "角度归一化",
            failures);

        var rotatingArmCounts = RotatingArmKinematics.OutputAngleToCounts(90);
        Expect(
            rotatingArmCounts == 61850 &&
            Math.Abs(
                RotatingArmKinematics.OutputAngleToMotorAngle(90) -
                3150.0) < 0.001 &&
            Math.Abs(
                RotatingArmKinematics.MotorAngleToOutputAngle(3150) -
                90.0) < 0.001 &&
            Math.Abs(
                RotatingArmKinematics.CountsToOutputAngle(
                    rotatingArmCounts) -
                90.0) < 0.001,
            "旋转机械臂按 35:1 输出端角度换算",
            failures);

        var conveyorTargetCounts = ConveyorMotion.RelativeTargetCounts(
            1,
            100.0,
            6.271844660194175);
        var reverseConveyorTargetCounts =
            ConveyorMotion.RelativeTargetCounts(
                -1,
                100.0,
                6.271844660194175);
        var conveyorCorrectionCounts =
            ConveyorMotion.RelativeTargetCounts(
                1,
                2.2,
                6.319739114896659);
        Expect(
            conveyorTargetCounts == 627 &&
            reverseConveyorTargetCounts == -627 &&
            conveyorCorrectionCounts == 14 &&
            Math.Abs(
                ConveyorMotion.TofStopLeadMillimeters(20.0, 50.0) -
                10.0) < 0.001,
            "传送带按标定比例生成精确相对目标与 TOF 停止提前量",
            failures);
        var tofConfiguration = Tof8Protocol.BuildConfiguration(
            0x25,
            roiStart: 0x11,
            roiEnd: 0x22,
            rotation: 0,
            lightThreshold: 0xFF,
            mode: 0x05);
        Expect(
            tofConfiguration.Id == 0x0316 &&
            Convert.ToHexString(tofConfiguration.Data) == "112200FF00050025",
            "TOF8 配置帧",
            failures);

        var tofSwitch = Tof8Protocol.BuildContinuousSwitch(0x25, true);
        Expect(
            tofSwitch.Id == 0x0408 &&
            Convert.ToHexString(tofSwitch.Data) == "250A011122000000",
            "TOF8 连续测距开关",
            failures);

        var tofMeasurementFrame = new CanFrame(
            DateTimeOffset.Now,
            0x0409,
            false,
            [0x25, 0x0C, 0xD2, 0x04, 0x01, 0, 0, 0]);
        Expect(
            Tof8Protocol.TryDecodeMeasurement(
                tofMeasurementFrame,
                DateTimeOffset.Now,
                out var tofMeasurement) &&
            tofMeasurement.DeviceId == 0x25 &&
            tofMeasurement.RawDistance == 1234 &&
            Math.Abs(tofMeasurement.DistanceMillimeters - 123.4) < 0.001 &&
            tofMeasurement.NewData &&
            tofMeasurement.Valid,
            "TOF8 连续测距响应",
            failures);

        var tofAutoReport = new CanFrame(
            DateTimeOffset.Now,
            0x0793,
            false,
            [0x25, 0x00, 0x7B, 0x00, 28, 0, 0, 0]);
        Expect(
            Tof8Protocol.TryDecodeMeasurement(
                tofAutoReport,
                DateTimeOffset.Now,
                out var autoMeasurement) &&
            autoMeasurement.Kind == Tof8ReportKind.AutomaticDistance &&
            autoMeasurement.RawDistance == 123 &&
            Math.Abs(autoMeasurement.DistanceMillimeters - 12.3) < 0.001,
            "TOF8 自动上报距离",
            failures);

        Expect(
            !Tof8Protocol.IsValidRawDistance(0) &&
            !Tof8Protocol.IsValidRawDistance(10) &&
            !Tof8Protocol.IsValidRawDistance(8888) &&
            !Tof8Protocol.IsValidRawDistance(9999) &&
            Tof8Protocol.IsValidRawDistance(1234),
            "TOF8 无效距离判定",
            failures);

        Expect(
            Tof8Protocol.TryParseDeviceId("26", out var decimalTofId) &&
            decimalTofId == 0x1A &&
            Tof8Protocol.TryParseDeviceId("0x26", out var hexTofId) &&
            hexTofId == 0x26,
            "TOF8 设备号十进制与十六进制解析",
            failures);

        Expect(
            MotorProtocol.TryDetectDeviceId(
                new CanFrame(DateTimeOffset.Now, 0x0383, false, [0x01]),
                out var heartbeatId) &&
            heartbeatId == 3,
            "心跳设备号推断",
            failures);

        Expect(
            MotorProtocol.TryDetectDeviceId(
                new CanFrame(DateTimeOffset.Now, 0x047F, false, [0x01]),
                out var highHeartbeatId) &&
            highHeartbeatId == 255,
            "高设备号心跳推断",
            failures);

        var roundTripText = "t4166100E00000100\r";
        Expect(
            MotorProtocol.TryParseSlcanFrame(
                roundTripText,
                DateTimeOffset.Now,
                out var roundTrip) &&
            roundTrip.Id == MotorProtocol.SetTargetPositionId &&
            Convert.ToHexString(roundTrip.Data) == "100E00000100",
            "SLCAN 往返解析",
            failures);

        MotorController? controller = null;
        try
        {
            var demoTransport = new DemoMotorTransport();
            controller = new MotorController(demoTransport);
            controller.ConnectAsync(
                    "DEMO",
                    CanBitrateOption.All[0],
                    MotorProfile.Default,
                    CancellationToken.None)
                .GetAwaiter()
                .GetResult();
            var initialization = controller.CommissionMotorAsync(
                    1,
                    7550,
                    CancellationToken.None)
                .GetAwaiter()
                .GetResult();
            controller.SetProfile(profile with { TorqueLevel = 13 });
            using var timeout = new CancellationTokenSource(TimeSpan.FromSeconds(45));
            controller.ApplyTorqueConfigurationAsync(13, timeout.Token)
                .GetAwaiter()
                .GetResult();
            Expect(
                demoTransport.TorqueLevel == 13 &&
                controller.LatestTorque == 0,
                "演示控制器力矩配置与反馈",
                failures);
            controller.Rotate360Async(1, timeout.Token)
                .GetAwaiter()
                .GetResult();
            Expect(
                initialization.HeartbeatSeen &&
                initialization.DeviceId == 1 &&
                controller.LatestSample is { } latest &&
                Math.Abs(latest.Position - 3600) <= profile.PositionTolerance,
                "演示控制器心跳发现与 360° 闭环",
                failures);
            controller.MoveRelativeAngleAsync(-45, timeout.Token)
                .GetAwaiter()
                .GetResult();
            Expect(
                controller.LatestSample is { } relative &&
                Math.Abs(relative.Position - 3150) <= profile.PositionTolerance,
                "演示控制器任意角度旋转闭环",
                failures);
            controller.HomeAsync(timeout.Token)
                .GetAwaiter()
                .GetResult();
            Expect(
                controller.LatestSample is { } homed &&
                Math.Abs(homed.Position) <= profile.PositionTolerance,
                "演示控制器回零闭环",
                failures);
            var sweepStatuses = new List<string>();
            int? sweepStartPosition = null;
            var sweepStartSeen = new TaskCompletionSource(
                TaskCreationOptions.RunContinuationsAsynchronously);
            controller.StatusChanged += (_, status) =>
            {
                lock (sweepStatuses)
                {
                    sweepStatuses.Add(status);
                    if (status.Contains("往返起止点已锁定", StringComparison.Ordinal))
                    {
                        sweepStartPosition ??= controller.LatestSample?.Position;
                        sweepStartSeen.TrySetResult();
                    }
                }
            };
            var sweepTask = controller.RunBackAndForthAsync(
                45,
                500,
                1,
                timeout.Token);
            sweepStartSeen.Task
                .WaitAsync(TimeSpan.FromSeconds(5), timeout.Token)
                .GetAwaiter()
                .GetResult();
            controller.SetProfile(profile with
            {
                SpeedTenthsMmPerSecond = 321,
                AccelerationTenthsMmPerSecond2 = 6543
            });
            controller.ApplyMotionSettingsAsync(timeout.Token)
                .GetAwaiter()
                .GetResult();
            sweepTask.GetAwaiter().GetResult();
            lock (sweepStatuses)
            {
                var sweepEndPosition = controller.LatestSample?.Position;
                var sweepOk =
                    sweepStartPosition is { } startPosition &&
                    sweepEndPosition is { } endPosition &&
                    Math.Abs(endPosition - startPosition) <= profile.PositionTolerance &&
                    sweepStatuses.Any(status =>
                        status.Contains("往返起止点已锁定", StringComparison.Ordinal)) &&
                    sweepStatuses.Any(status =>
                        status.Contains("移动到正端 +45°", StringComparison.Ordinal)) &&
                    sweepStatuses.Any(status =>
                        status.Contains("返回起点 -45°", StringComparison.Ordinal)) &&
                    !sweepStatuses.Any(status =>
                        status.Contains("正在归零", StringComparison.Ordinal));
                Expect(
                    sweepOk,
                    sweepOk
                        ? "演示控制器固定绝对端点往返并返回闭环"
                        : "演示控制器固定绝对端点往返并返回闭环" +
                          $"（起点 {sweepStartPosition?.ToString() ?? "无"}，" +
                          $"终点 {sweepEndPosition?.ToString() ?? "无"}；" +
                          $"状态 {string.Join(" | ", sweepStatuses)}）",
                    failures);
            }
            Expect(
                demoTransport.SpeedTenthsMmPerSecond == 321 &&
                demoTransport.AccelerationTenthsMmPerSecond2 == 6543,
                "往返运行中更新速度与加速度",
                failures);
        }
        catch (Exception exception)
        {
            failures.Add($"演示控制器集成：{exception.Message}");
        }
        finally
        {
            if (controller is not null)
            {
                controller.DisposeAsync().AsTask().GetAwaiter().GetResult();
            }
        }

        var completionTransport = new CompletionNoticeTransport(stopShortCounts: 18);
        var completionController = new MotorController(completionTransport);
        try
        {
            var completionProfile = profile with
            {
                CountsPerTurn = 3600,
                SpeedTenthsMmPerSecond = 200,
                AccelerationTenthsMmPerSecond2 = 4000,
                PositionTolerance = 1,
                SettleReads = 3,
                MoveTimeoutMilliseconds = 1500,
                PositionLayout = PositionResponseLayout.ValueAtStart
            };
            completionController.ConnectAsync(
                    "TEST",
                    CanBitrateOption.All[0],
                    completionProfile,
                    CancellationToken.None)
                .GetAwaiter()
                .GetResult();
            using var completionTimeout = new CancellationTokenSource(TimeSpan.FromSeconds(5));
            completionController.RunBackAndForthAsync(
                    45,
                    0,
                    1,
                    completionTimeout.Token)
                .GetAwaiter()
                .GetResult();
            Expect(
                completionTransport.TargetPositions.Count == 2 &&
                completionTransport.RelativeTargets.Count == 0 &&
                completionController.LatestSample is { } completedSample &&
                completedSample.Position == 0,
                "完成通知往返不再追位并返回起点",
                failures);
        }
        catch (Exception exception)
        {
            failures.Add($"完成通知往返闭环：{exception.Message}");
        }
        finally
        {
            completionController.DisposeAsync().AsTask().GetAwaiter().GetResult();
        }

        var rightConveyorSn = "17050407F5AE00";
        var movingArmSn = "18031C07E3FD00";
        var leftConveyorSn = "17050A0752B800";
        var roleBindings = new Dictionary<int, string>
        {
            [ActuatorRoleBindings.RightConveyorRole] = rightConveyorSn,
            [ActuatorRoleBindings.MovingArmRole] = movingArmSn,
            [ActuatorRoleBindings.LeftConveyorRole] = leftConveyorSn
        };
        var scannedSerialNumbers = new[]
        {
            Convert.FromHexString(leftConveyorSn),
            Convert.FromHexString("AABBCCDDEEFF00"),
            Convert.FromHexString(rightConveyorSn),
            Convert.FromHexString(movingArmSn)
        };
        var roleAssignments = ActuatorRoleBindings.ResolveAssignments(
            scannedSerialNumbers,
            roleBindings);
        Expect(
            roleAssignments.Count == 3 &&
            Convert.ToHexString(
                roleAssignments[ActuatorRoleBindings.RightConveyorRole]) ==
                rightConveyorSn &&
            Convert.ToHexString(
                roleAssignments[ActuatorRoleBindings.MovingArmRole]) ==
                movingArmSn &&
            Convert.ToHexString(
                roleAssignments[ActuatorRoleBindings.LeftConveyorRole]) ==
                leftConveyorSn,
            "SN 与机械角色绑定不受扫描顺序影响，未知 SN 不自动分配",
            failures);

        return failures.Count == 0
            ? $"PASS {DateTimeOffset.Now:O}{Environment.NewLine}" +
              "Protocol, torque configuration, heartbeat, initialization, live motion settings, arbitrary-angle, home and pickup-position delivery reuse flows are valid."
            : $"FAIL {DateTimeOffset.Now:O}{Environment.NewLine}" +
              string.Join(Environment.NewLine, failures);
    }

    private static void Expect(bool condition, string name, ICollection<string> failures)
    {
        if (!condition)
        {
            failures.Add(name);
        }
    }

    private sealed class CompletionNoticeTransport : ICanTransport
    {
        private readonly int stopShortCounts;
        private readonly int deviceId = 1;
        private int position;
        private bool connected;

        public CompletionNoticeTransport(int stopShortCounts)
        {
            this.stopShortCounts = stopShortCounts;
        }

        public string DisplayName => "完成通知测试电机";
        public bool IsConnected => connected;
        public List<int> TargetPositions { get; } = [];
        public List<int> RelativeTargets { get; } = [];

        public event EventHandler<CanFrame>? FrameReceived;
        public event EventHandler<string>? LineReceived
        {
            add { }
            remove { }
        }

        public event EventHandler<string>? Faulted
        {
            add { }
            remove { }
        }

        public Task ConnectAsync(
            string portName,
            CanBitrateOption bitrate,
            CancellationToken cancellationToken)
        {
            connected = true;
            position = 0;
            EmitPosition();
            return Task.CompletedTask;
        }

        public Task DisconnectAsync()
        {
            connected = false;
            return Task.CompletedTask;
        }

        public Task SendFrameAsync(CanFrame frame, CancellationToken cancellationToken)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!connected)
            {
                throw new InvalidOperationException("测试电机未连接。");
            }

            if (frame.Id == MotorProtocol.QueryPositionId)
            {
                EmitPosition();
                return Task.CompletedTask;
            }

            if (frame.Id == MotorProtocol.ReleaseOrEnableId ||
                frame.Id == MotorProtocol.SetSpeedId ||
                frame.Id == MotorProtocol.SetAccelerationId)
            {
                EmitAck((ushort)frame.Id);
                return Task.CompletedTask;
            }

            if (frame.Id == MotorProtocol.SetTargetPositionId && frame.Data.Length >= 6)
            {
                var target = BinaryPrimitives.ReadInt32LittleEndian(frame.Data.AsSpan(0, 4));
                if (frame.Data[5] == MotorProtocol.AbsoluteTarget)
                {
                    TargetPositions.Add(target);
                    position = TargetPositions.Count == 1
                        ? target - stopShortCounts
                        : target;
                    EmitAck((ushort)frame.Id);
                    EmitPosition();
                    EmitCompletionNotice();
                    return Task.CompletedTask;
                }

                if (frame.Data[5] == MotorProtocol.RelativeTarget)
                {
                    RelativeTargets.Add(target);
                    position = checked(position + target);
                    EmitAck((ushort)frame.Id);
                    EmitPosition();
                    EmitCompletionNotice();
                    return Task.CompletedTask;
                }

                EmitAck((ushort)frame.Id);
            }

            return Task.CompletedTask;
        }

        public ValueTask DisposeAsync()
        {
            connected = false;
            return ValueTask.CompletedTask;
        }

        private void EmitPosition()
        {
            var data = new byte[6];
            BinaryPrimitives.WriteInt32LittleEndian(data.AsSpan(0, 4), position);
            data[4] = checked((byte)deviceId);
            data[5] = MotorProtocol.QueryPositionCommand;
            FrameReceived?.Invoke(
                this,
                new CanFrame(
                    DateTimeOffset.Now,
                    MotorProtocol.QueryResponseId,
                    false,
                    data));
        }

        private void EmitAck(ushort originalId)
        {
            var data = new byte[3];
            BinaryPrimitives.WriteUInt16LittleEndian(data.AsSpan(0, 2), originalId);
            data[2] = checked((byte)deviceId);
            FrameReceived?.Invoke(
                this,
                new CanFrame(
                    DateTimeOffset.Now,
                    MotorProtocol.AckId,
                    false,
                    data));
        }

        private void EmitCompletionNotice()
        {
            FrameReceived?.Invoke(
                this,
                new CanFrame(
                    DateTimeOffset.Now,
                    checked((uint)(0x0100 + deviceId)),
                    false,
                    [0x34, 0x12]));
        }
    }
}
