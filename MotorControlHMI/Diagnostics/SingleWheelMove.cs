using System.Buffers.Binary;
using System.Text;
using MotorControlHMI.Models;
using MotorControlHMI.Protocol;
using MotorControlHMI.Services;

namespace MotorControlHMI.Diagnostics;

internal static class SingleWheelMove
{
    public static async Task<string> RunAsync(
        string portName,
        int deviceId,
        double distanceMeters,
        ushort wheelHundredthsMm,
        uint speedTenthsMmPerSecond,
        uint accelerationTenthsMmPerSecond2,
        bool home,
        CancellationToken cancellationToken)
    {
        ArgumentOutOfRangeException.ThrowIfLessThan(deviceId, 1);
        ArgumentOutOfRangeException.ThrowIfGreaterThan(deviceId, 255);
        if (wheelHundredthsMm == 0)
        {
            throw new ArgumentOutOfRangeException(
                nameof(wheelHundredthsMm),
                "驱动轮径必须大于零。");
        }
        if (!home &&
            (!double.IsFinite(distanceMeters) || distanceMeters == 0))
        {
            throw new ArgumentOutOfRangeException(
                nameof(distanceMeters),
                "测试距离必须是有限非零值。");
        }

        var report = new StringBuilder();
        var frames = new List<CanFrame>();
        object frameGate = new();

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

            if (frame.Id is 0x0312 or 0x0381 or 0x0382 or
                0x0409 or 0x041A or >= 0x0420 and <= 0x0442 or
                >= 0x0100 and <= 0x017F)
            {
                AddLine(
                    $"RX  0x{frame.Id:X3} [{frame.Data.Length}] " +
                    Convert.ToHexString(frame.Data));
            }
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

        async Task SendAsync(CanFrame frame)
        {
            AddLine(
                $"TX  0x{frame.Id:X3} [{frame.Data.Length}] " +
                Convert.ToHexString(frame.Data));
            await transport.SendFrameAsync(frame, cancellationToken)
                .ConfigureAwait(false);
        }

        async Task<CanFrame?> QueryPositionAsync(int id)
        {
            var start = FrameCount();
            await SendAsync(MotorProtocol.BuildPositionQuery(id))
                .ConfigureAwait(false);
            await Task.Delay(150, cancellationToken).ConfigureAwait(false);
            return FramesSince(start).LastOrDefault(frame =>
                frame.Id == MotorProtocol.QueryResponseId &&
                frame.Data.Length >= 6 &&
                frame.Data[0] == id &&
                frame.Data[1] == MotorProtocol.QueryPositionCommand);
        }

        static int? DecodePosition(CanFrame? frame)
        {
            return frame is { Data.Length: >= 6 }
                ? BinaryPrimitives.ReadInt32LittleEndian(frame.Data.AsSpan(2, 4))
                : null;
        }

        var otherDeviceId = deviceId switch
        {
            1 => 3,
            2 => 1,
            _ => 1
        };
        try
        {
            AddLine($"打开 {portName}，1 Mbit/s，单轮测试");
            await transport.ConnectAsync(
                    portName,
                    CanBitrateOption.All[0],
                    cancellationToken)
                .ConfigureAwait(false);

            var before = DecodePosition(
                await QueryPositionAsync(deviceId).ConfigureAwait(false));
            var otherBefore = DecodePosition(
                await QueryPositionAsync(otherDeviceId).ConfigureAwait(false));
            if (before is null || otherBefore is null)
            {
                throw new InvalidOperationException(
                    "测试前未同时取得两个设备号的独立位置反馈。");
            }

            AddLine(
                $"设备号 {deviceId} 测试前位置 {before}；" +
                $"设备号 {otherDeviceId} 位置 {otherBefore}");

            await SendAsync(
                    MotorProtocol.BuildTorqueConfiguration(
                        deviceId,
                        MotorTorqueLimits.MaximumLevel,
                        motorNumber: Math.Clamp(deviceId, 0, 15),
                        directionBit: true))
                .ConfigureAwait(false);
            await Task.Delay(20, cancellationToken).ConfigureAwait(false);

            for (var write = 0; write < 3; write++)
            {
                await SendAsync(
                        MotorProtocol.BuildWheelDiameter(
                            deviceId,
                            wheelHundredthsMm))
                    .ConfigureAwait(false);
                await Task.Delay(20, cancellationToken).ConfigureAwait(false);
            }
            AddLine(
                $"设备号 {deviceId} 驱动轮径写入 " +
                $"{wheelHundredthsMm / 100.0:0.00} mm ×3");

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
            await SendAsync(MotorProtocol.BuildEnable(deviceId, true))
                .ConfigureAwait(false);
            await Task.Delay(100, cancellationToken).ConfigureAwait(false);

            var target = home
                ? 0
                : MotorProtocol.MetersToTenthsMillimeters(distanceMeters);
            var targetType = home
                ? MotorProtocol.HomeTarget
                : MotorProtocol.RelativeTarget;
            var start = FrameCount();
            try
            {
                AddLine(
                    home
                        ? $"设备号 {deviceId} 开始执行归零目标"
                        : $"设备号 {deviceId} 开始相对运动 " +
                          $"{distanceMeters:0.###} m，协议目标 {target}，" +
                          $"速度 {speedTenthsMmPerSecond}，" +
                    $"加速度 {accelerationTenthsMmPerSecond2}");
                await SendAsync(MotorProtocol.BuildTargetPosition(
                        target,
                        deviceId,
                        targetType,
                        ByteOrderMode.LittleEndian))
                    .ConfigureAwait(false);

                int? last = before;
                for (var attempt = 0; attempt < 300; attempt++)
                {
                    await Task.Delay(100, cancellationToken).ConfigureAwait(false);
                    var current = DecodePosition(
                        await QueryPositionAsync(deviceId).ConfigureAwait(false));
                    if (current is int value)
                    {
                        last = value;
                        var moved = value - before.Value;
                        if (attempt % 5 == 0)
                        {
                            AddLine($"设备号 {deviceId} 位置 {value}，位移 {moved}");
                        }

                        if (home
                                ? Math.Abs(value) <= 50
                                : (target > 0
                                    ? moved >= target - 50
                                    : moved <= target + 50))
                        {
                            break;
                        }
                    }
                }

                var acknowledgements = FramesSince(start)
                    .Where(frame =>
                        frame.Id == MotorProtocol.AckId &&
                        frame.Data.Length >= 3 &&
                        frame.Data[0] == 0x16 &&
                        frame.Data[1] == 0x04 &&
                        frame.Data[2] == deviceId)
                    .ToArray();
                AddLine(
                    $"设备号 {deviceId} 目标 ACK：{acknowledgements.Length} 帧；" +
                    $"最后位置 {(last?.ToString() ?? "无反馈")}");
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
                }
            }

            await Task.Delay(200, cancellationToken).ConfigureAwait(false);
            var after = DecodePosition(
                await QueryPositionAsync(deviceId).ConfigureAwait(false));
            var otherAfter = DecodePosition(
                await QueryPositionAsync(otherDeviceId).ConfigureAwait(false));
            var selfDelta = after - before;
            var otherDelta = otherAfter - otherBefore;
            var passed =
                after is int afterValue &&
                (home
                    ? Math.Abs(afterValue) <= 50
                    : Math.Abs(afterValue - before.Value) >=
                      Math.Abs(target) - 50) &&
                otherDelta is int otherValue &&
                Math.Abs(otherValue) <= 10;

            AddLine(
                $"结果：设备号 {deviceId} {before} -> " +
                $"{(after?.ToString() ?? "无反馈")}，位移 {selfDelta}；" +
                $"设备号 {otherDeviceId} 位移 {otherDelta}");
            AddLine($"结论：{(passed ? "PASS" : "FAIL")}");
            return report.ToString();
        }
        finally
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

            await transport.DisconnectAsync().ConfigureAwait(false);
        }
    }
}
