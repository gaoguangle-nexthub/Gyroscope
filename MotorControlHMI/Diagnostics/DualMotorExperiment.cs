using System.Buffers.Binary;
using System.Text;
using MotorControlHMI.Models;
using MotorControlHMI.Protocol;
using MotorControlHMI.Services;

namespace MotorControlHMI.Diagnostics;

internal static class DualMotorExperiment
{
    private const int FirstMotorId = 1;
    private const int SecondMotorId = 2;
    private const ushort WheelHundredthsMm = 7550;
    private const int TorqueLevel = 1;
    private const uint TestSpeedTenthsMmPerSecond = 100;
    private const uint TestAccelerationTenthsMmPerSecond2 = 100;
    private const int JogTenthsMm = 200;
    private const int OneTurnTenthsMm = 2412;

    public static async Task<string> RunAsync(
        string portName,
        CancellationToken cancellationToken,
        bool runMotion = true,
        bool rebindIds = false,
        bool oneTurn = false)
    {
        var report = new StringBuilder();
        var frames = new List<CanFrame>();
        var frameGate = new object();

        void AddLine(string text)
        {
            var line = $"{DateTimeOffset.Now:HH:mm:ss.fff}  {text}";
            report.AppendLine(line);
            Console.WriteLine(line);
        }

        void AddFrame(CanFrame frame)
        {
            lock (frameGate)
            {
                frames.Add(frame);
            }

            AddLine($"RX  0x{frame.Id:X3} [{frame.Data.Length}] {Convert.ToHexString(frame.Data)}");
        }

        IReadOnlyList<CanFrame> FramesSince(int index)
        {
            lock (frameGate)
            {
                return frames.Skip(index).ToArray();
            }
        }

        int FrameCount()
        {
            lock (frameGate)
            {
                return frames.Count;
            }
        }

        await using var transport = new SlcanTransport();
        transport.FrameReceived += (_, frame) => AddFrame(frame);
        transport.LineReceived += (_, line) =>
        {
            if (!line.StartsWith("RX  ", StringComparison.Ordinal) &&
                !line.StartsWith("TX  ", StringComparison.Ordinal))
            {
                AddLine(line);
            }
        };

        async Task SendAsync(CanFrame frame)
        {
            AddLine($"TX  0x{frame.Id:X3} [{frame.Data.Length}] {Convert.ToHexString(frame.Data)}");
            await transport.SendFrameAsync(frame, cancellationToken).ConfigureAwait(false);
        }

        async Task<IReadOnlyList<byte[]>> ReadSnResponsesAsync()
        {
            var start = FrameCount();
            await SendAsync(MotorProtocol.BuildSnQuery()).ConfigureAwait(false);
            await Task.Delay(700, cancellationToken).ConfigureAwait(false);
            return FramesSince(start)
                .Where(frame => frame.Id == MotorProtocol.SnResponseId &&
                                frame.Data.Length >= 7)
                .Select(frame => frame.Data.AsSpan(0, 7).ToArray())
                .Distinct(ByteArrayComparer.Instance)
                .ToList();
        }

        async Task<CanFrame?> QueryPositionAsync(int deviceId)
        {
            var start = FrameCount();
            await SendAsync(MotorProtocol.BuildPositionQuery(deviceId)).ConfigureAwait(false);
            await Task.Delay(250, cancellationToken).ConfigureAwait(false);
            return FramesSince(start)
                .LastOrDefault(frame =>
                    frame.Id == MotorProtocol.QueryResponseId &&
                    frame.Data.Length >= 6 &&
                    frame.Data[0] == deviceId &&
                    frame.Data[1] == MotorProtocol.QueryPositionCommand);
        }

        async Task<bool> WaitForMotorAsync(int deviceId)
        {
            var heartbeatId = checked((uint)(0x0380 + deviceId));
            for (var attempt = 0; attempt < 20; attempt++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var start = FrameCount();
                await SendAsync(MotorProtocol.BuildPositionQuery(deviceId)).ConfigureAwait(false);
                await Task.Delay(100, cancellationToken).ConfigureAwait(false);
                var received = FramesSince(start).Any(frame =>
                    frame.Id == heartbeatId ||
                    (frame.Id == MotorProtocol.QueryResponseId &&
                     frame.Data.Length >= 2 &&
                     frame.Data[0] == deviceId &&
                     frame.Data[1] == MotorProtocol.QueryPositionCommand));
                if (received)
                {
                    return true;
                }
            }

            return false;
        }

        async Task<byte[]> CommissionAsync(
            int deviceId,
            IReadOnlyDictionary<string, int> assignedSerialNumbers)
        {
            var responses = await ReadSnResponsesAsync().ConfigureAwait(false);
            AddLine(
                $"设备号 {deviceId} 候选 SN：" +
                (responses.Count == 0
                    ? "无"
                    : string.Join(", ", responses.Select(Convert.ToHexString))));

            var serialNumber = responses.FirstOrDefault(sn =>
                !assignedSerialNumbers.ContainsKey(Convert.ToHexString(sn)));
            if (serialNumber is null)
            {
                throw new InvalidOperationException(
                    $"没有找到尚未绑定的新 SN，拒绝重复绑定已识别电机。已收到 {responses.Count} 个 SN 应答。");
            }

            AddLine($"绑定 SN {Convert.ToHexString(serialNumber)} -> 设备号 {deviceId}");
            await SendAsync(MotorProtocol.BuildBindDevice(serialNumber, deviceId))
                .ConfigureAwait(false);

            // The manufacturer requires the parameter frame immediately after binding.
            await SendAsync(MotorProtocol.BuildTorqueConfiguration(
                    deviceId,
                    TorqueLevel,
                    deviceId))
                .ConfigureAwait(false);
            await Task.Delay(80, cancellationToken).ConfigureAwait(false);

            for (var attempt = 0; attempt < 3; attempt++)
            {
                await SendAsync(MotorProtocol.BuildWheelDiameter(deviceId, WheelHundredthsMm))
                    .ConfigureAwait(false);
                await Task.Delay(20, cancellationToken).ConfigureAwait(false);
            }

            if (!await WaitForMotorAsync(deviceId).ConfigureAwait(false))
            {
                throw new InvalidOperationException(
                    $"设备号 {deviceId} 绑定并初始化后没有收到心跳或位置应答。");
            }

            await SendAsync(MotorProtocol.BuildSpeed(
                    TestSpeedTenthsMmPerSecond,
                    deviceId,
                    ByteOrderMode.LittleEndian))
                .ConfigureAwait(false);
            await SendAsync(MotorProtocol.BuildAcceleration(
                    TestAccelerationTenthsMmPerSecond2,
                    deviceId,
                    ByteOrderMode.LittleEndian))
                .ConfigureAwait(false);
            await Task.Delay(150, cancellationToken).ConfigureAwait(false);
            AddLine($"设备号 {deviceId} 已应答，SN={Convert.ToHexString(serialNumber)}");
            return serialNumber;
        }

        static int? ReadPosition(CanFrame? frame)
        {
            if (frame is null || frame.Data.Length < 6)
            {
                return null;
            }

            return BinaryPrimitives.ReadInt32LittleEndian(frame.Data.AsSpan(2, 4));
        }

        async Task<(int? SelfDelta, int? OtherDelta)> JogAndObserveAsync(
            int deviceId,
            int otherDeviceId,
            int targetTenthsMm,
            uint speedTenthsMmPerSecond,
            uint accelerationTenthsMmPerSecond2)
        {
            var selfBefore = ReadPosition(
                await QueryPositionAsync(deviceId).ConfigureAwait(false));
            var otherBefore = ReadPosition(
                await QueryPositionAsync(otherDeviceId).ConfigureAwait(false));
            if (selfBefore is null)
            {
                throw new InvalidOperationException($"设备号 {deviceId} 没有可用于点动的定位反馈。");
            }

            await SendAsync(MotorProtocol.BuildSpeed(
                    speedTenthsMmPerSecond,
                    deviceId,
                    ByteOrderMode.LittleEndian))
                .ConfigureAwait(false);
            await SendAsync(MotorProtocol.BuildAcceleration(
                    accelerationTenthsMmPerSecond2,
                    deviceId,
                    ByteOrderMode.LittleEndian))
                .ConfigureAwait(false);
            await SendAsync(MotorProtocol.BuildEnable(deviceId, true)).ConfigureAwait(false);
            await Task.Delay(100, cancellationToken).ConfigureAwait(false);

            try
            {
                AddLine(
                    $"设备号 {deviceId} 低速正转 {targetTenthsMm / 10.0:0.0} mm" +
                    $"（{speedTenthsMmPerSecond / 10.0:0.0} mm/s，力矩 {TorqueLevel}/15）");
                await SendAsync(MotorProtocol.BuildTargetPosition(
                        targetTenthsMm,
                        deviceId,
                        MotorProtocol.RelativeTarget,
                        ByteOrderMode.LittleEndian))
                    .ConfigureAwait(false);

                for (var attempt = 0; attempt < 120; attempt++)
                {
                    await Task.Delay(100, cancellationToken).ConfigureAwait(false);
                    var current = ReadPosition(
                        await QueryPositionAsync(deviceId).ConfigureAwait(false));
                    if (current is int value)
                    {
                        var moved = value - selfBefore.Value;
                        if (attempt % 5 == 0)
                        {
                            AddLine($"设备号 {deviceId} 位置 {value}，本次位移 {moved}");
                        }

                        if (Math.Abs(moved) >= targetTenthsMm - 20)
                        {
                            break;
                        }
                    }
                }
            }
            finally
            {
                try
                {
                    await SendAsync(MotorProtocol.BuildEnable(deviceId, false))
                        .ConfigureAwait(false);
                }
                catch
                {
                    // Preserve the primary exception and still try to release the other motor later.
                }
            }

            await Task.Delay(150, cancellationToken).ConfigureAwait(false);
            var selfAfter = ReadPosition(
                await QueryPositionAsync(deviceId).ConfigureAwait(false));
            var otherAfter = ReadPosition(
                await QueryPositionAsync(otherDeviceId).ConfigureAwait(false));
            var selfDelta = selfAfter - selfBefore;
            var otherDelta = otherAfter - otherBefore;
            AddLine(
                $"设备号 {deviceId} 结果：位置 {selfBefore} -> {selfAfter}，" +
                $"位移 {selfDelta}；设备号 {otherDeviceId} 位移 {otherDelta}");
            return (selfDelta, otherDelta);
        }

        var serialNumbers = new Dictionary<string, int>(StringComparer.OrdinalIgnoreCase);
        try
        {
            AddLine($"打开 {portName}，1 Mbit/s，开始双电机实验");
            await transport.ConnectAsync(
                    portName,
                    CanBitrateOption.All[0],
                    cancellationToken)
                .ConfigureAwait(false);

            if (!runMotion)
            {
                var snResponses = await ReadSnResponsesAsync().ConfigureAwait(false);
                AddLine(
                    "SN 应答：" +
                    (snResponses.Count == 0
                        ? "无"
                        : string.Join(", ", snResponses.Select(Convert.ToHexString))));

                if (rebindIds)
                {
                    if (snResponses.Count < 2)
                    {
                        throw new InvalidOperationException(
                            $"重新绑定需要两个不同 SN，当前只收到 {snResponses.Count} 个。");
                    }

                    for (var index = 0; index < 2; index++)
                    {
                        var deviceId = index + 1;
                        var serialNumber = snResponses[index];
                        AddLine(
                            $"重新绑定 SN {Convert.ToHexString(serialNumber)} -> " +
                            $"设备号 {deviceId}，绑定后立即写参数");
                        await SendAsync(MotorProtocol.BuildBindDevice(serialNumber, deviceId))
                            .ConfigureAwait(false);
                        await SendAsync(
                                MotorProtocol.BuildTorqueConfiguration(
                                    deviceId,
                                    TorqueLevel,
                                    deviceId))
                            .ConfigureAwait(false);
                        await Task.Delay(80, cancellationToken).ConfigureAwait(false);
                        for (var wheelWrite = 0; wheelWrite < 3; wheelWrite++)
                        {
                            await SendAsync(
                                    MotorProtocol.BuildWheelDiameter(
                                        deviceId,
                                        WheelHundredthsMm))
                                .ConfigureAwait(false);
                            await Task.Delay(20, cancellationToken).ConfigureAwait(false);
                        }
                    }

                    await Task.Delay(500, cancellationToken).ConfigureAwait(false);
                }

                foreach (var deviceId in new[] { FirstMotorId, SecondMotorId })
                {
                    var position = ReadPosition(
                        await QueryPositionAsync(deviceId).ConfigureAwait(false));
                    AddLine($"查询设备号 {deviceId} 位置：{position?.ToString() ?? "无应答"}");
                }

                AddLine("开始扫描 0x0415 速度命令的 ACK，不发送任何目标位置");
                for (var candidateId = 0; candidateId <= 255; candidateId++)
                {
                    var start = FrameCount();
                    await SendAsync(MotorProtocol.BuildSpeed(
                            TestSpeedTenthsMmPerSecond,
                            candidateId,
                            ByteOrderMode.LittleEndian))
                        .ConfigureAwait(false);
                    await Task.Delay(45, cancellationToken).ConfigureAwait(false);
                    var acknowledgements = FramesSince(start)
                        .Where(frame =>
                            frame.Id == MotorProtocol.AckId &&
                            frame.Data.Length >= 3 &&
                            frame.Data[0] == 0x15 &&
                            frame.Data[1] == 0x04)
                        .Select(frame => frame.Data[2])
                        .Distinct()
                        .ToArray();
                    if (acknowledgements.Length > 0)
                    {
                        AddLine(
                            $"控制扫描：命令设备号 {candidateId}，" +
                            $"ACK 设备号 {string.Join(", ", acknowledgements)}");
                    }
                }

                AddLine("控制地址审计完成；未使能电机，也未发送目标位置");
                return report.ToString();
            }

            var firstExistingPosition = ReadPosition(
                await QueryPositionAsync(FirstMotorId).ConfigureAwait(false));
            var secondExistingPosition = ReadPosition(
                await QueryPositionAsync(SecondMotorId).ConfigureAwait(false));
            if (firstExistingPosition is not null && secondExistingPosition is not null)
            {
                AddLine(
                    $"检测到已绑定的独立设备号：1 号位置 {firstExistingPosition}，" +
                    $"2 号位置 {secondExistingPosition}；本轮跳过重新绑定");
            }
            else
            {
                var firstSn = await CommissionAsync(FirstMotorId, serialNumbers)
                    .ConfigureAwait(false);
                serialNumbers[Convert.ToHexString(firstSn)] = FirstMotorId;

                var secondSn = await CommissionAsync(SecondMotorId, serialNumbers)
                    .ConfigureAwait(false);
                serialNumbers[Convert.ToHexString(secondSn)] = SecondMotorId;
            }

            var firstPositionBefore = ReadPosition(
                await QueryPositionAsync(FirstMotorId).ConfigureAwait(false));
            var secondPositionBefore = ReadPosition(
                await QueryPositionAsync(SecondMotorId).ConfigureAwait(false));
            if (firstPositionBefore is null || secondPositionBefore is null)
            {
                throw new InvalidOperationException(
                    "两个设备号均能绑定，但至少一个没有返回独立位置反馈。");
            }

            var targetTenthsMm = oneTurn ? OneTurnTenthsMm : JogTenthsMm;
            var testSpeed = oneTurn ? 200U : TestSpeedTenthsMmPerSecond;
            var testAcceleration = oneTurn ? 200U : TestAccelerationTenthsMmPerSecond2;
            var firstResult = await JogAndObserveAsync(
                    FirstMotorId,
                    SecondMotorId,
                    targetTenthsMm,
                    testSpeed,
                    testAcceleration)
                .ConfigureAwait(false);
            var secondResult = await JogAndObserveAsync(
                    SecondMotorId,
                    FirstMotorId,
                    targetTenthsMm,
                    testSpeed,
                    testAcceleration)
                .ConfigureAwait(false);

            var firstMoved = firstResult.SelfDelta is int firstSelfDelta &&
                             Math.Abs(firstSelfDelta) >= targetTenthsMm - 30;
            var secondMoved = secondResult.SelfDelta is int secondSelfDelta &&
                              Math.Abs(secondSelfDelta) >= targetTenthsMm - 30;
            var firstIsolation = firstResult.OtherDelta is int firstOtherDelta &&
                                 Math.Abs(firstOtherDelta) <= 10;
            var secondIsolation = secondResult.OtherDelta is int secondOtherDelta &&
                                  Math.Abs(secondOtherDelta) <= 10;

            var passed = firstMoved && secondMoved && firstIsolation && secondIsolation;
            AddLine(
                $"结论：{(passed ? "PASS" : "FAIL")}；" +
                $"1号运动={firstMoved}，2号运动={secondMoved}；" +
                $"1号运动时2号静止={firstIsolation}，2号运动时1号静止={secondIsolation}");
            return report.ToString();
        }
        finally
        {
            foreach (var deviceId in new[] { FirstMotorId, SecondMotorId })
            {
                try
                {
                    if (transport.IsConnected)
                    {
                        await SendAsync(MotorProtocol.BuildEnable(deviceId, false))
                            .ConfigureAwait(false);
                    }
                }
                catch
                {
                }
            }

            await transport.DisconnectAsync().ConfigureAwait(false);
        }
    }

    private sealed class ByteArrayComparer : IEqualityComparer<byte[]>
    {
        public static ByteArrayComparer Instance { get; } = new();

        public bool Equals(byte[]? left, byte[]? right)
        {
            return left is not null &&
                   right is not null &&
                   left.AsSpan().SequenceEqual(right);
        }

        public int GetHashCode(byte[] value)
        {
            var hash = new HashCode();
            hash.AddBytes(value);
            return hash.ToHashCode();
        }
    }
}
