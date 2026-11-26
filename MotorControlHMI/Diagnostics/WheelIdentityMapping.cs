using System.Buffers.Binary;
using System.Text;
using MotorControlHMI.Models;
using MotorControlHMI.Protocol;
using MotorControlHMI.Services;

namespace MotorControlHMI.Diagnostics;

internal static class WheelIdentityMapping
{
    private const int TorqueLevel = 1;
    private const ushort WheelHundredthsMm = 7500;

    public static async Task<string> RemapAsync(
        string portName,
        byte[] leftSerialNumber,
        byte[] rightSerialNumber,
        CancellationToken cancellationToken)
    {
        if (leftSerialNumber.Length != 7 || rightSerialNumber.Length != 7)
        {
            throw new ArgumentException("左右轮 SN 都必须是 7 字节。");
        }

        if (leftSerialNumber.AsSpan().SequenceEqual(rightSerialNumber))
        {
            throw new ArgumentException("左右轮 SN 不能相同。");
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

        async Task<CanFrame?> QueryPositionAsync(int deviceId)
        {
            var start = FrameCount();
            await SendAsync(MotorProtocol.BuildPositionQuery(deviceId))
                .ConfigureAwait(false);
            await Task.Delay(250, cancellationToken).ConfigureAwait(false);
            return FramesSince(start).LastOrDefault(frame =>
                frame.Id == MotorProtocol.QueryResponseId &&
                frame.Data.Length >= 6 &&
                frame.Data[0] == deviceId &&
                frame.Data[1] == MotorProtocol.QueryPositionCommand);
        }

        async Task BindAsync(byte[] serialNumber, int deviceId)
        {
            AddLine(
                $"绑定 {Convert.ToHexString(serialNumber)} -> 设备号 {deviceId}，" +
                $"马达号 {deviceId}");
            await SendAsync(MotorProtocol.BuildBindDevice(serialNumber, deviceId))
                .ConfigureAwait(false);
            await SendAsync(
                    MotorProtocol.BuildTorqueConfiguration(
                        deviceId,
                        TorqueLevel,
                        deviceId))
                .ConfigureAwait(false);
            await Task.Delay(80, cancellationToken).ConfigureAwait(false);
            for (var index = 0; index < 3; index++)
            {
                await SendAsync(
                        MotorProtocol.BuildWheelDiameter(
                            deviceId,
                            WheelHundredthsMm))
                    .ConfigureAwait(false);
                await Task.Delay(20, cancellationToken).ConfigureAwait(false);
            }
        }

        try
        {
            AddLine($"打开 {portName}，1 Mbit/s，按人工确认结果重映射左右轮");
            await transport.ConnectAsync(
                    portName,
                    CanBitrateOption.All[0],
                    cancellationToken)
                .ConfigureAwait(false);

            foreach (var deviceId in new[] { 1, 2 })
            {
                await SendAsync(MotorProtocol.BuildEnable(deviceId, false))
                    .ConfigureAwait(false);
            }

            await BindAsync(leftSerialNumber, 1).ConfigureAwait(false);
            await BindAsync(rightSerialNumber, 2).ConfigureAwait(false);
            await Task.Delay(600, cancellationToken).ConfigureAwait(false);

            var leftFrame = await QueryPositionAsync(1).ConfigureAwait(false);
            var rightFrame = await QueryPositionAsync(2).ConfigureAwait(false);
            int? leftPosition = leftFrame is null
                ? null
                : BinaryPrimitives.ReadInt32LittleEndian(leftFrame.Data.AsSpan(2, 4));
            int? rightPosition = rightFrame is null
                ? null
                : BinaryPrimitives.ReadInt32LittleEndian(rightFrame.Data.AsSpan(2, 4));
            AddLine(
                $"验证：左轮设备号 1 位置 " +
                $"{(leftPosition?.ToString() ?? "无应答")}；" +
                $"右轮设备号 2 位置 " +
                $"{(rightPosition?.ToString() ?? "无应答")}");

            for (var deviceId = 1; deviceId <= 2; deviceId++)
            {
                var start = FrameCount();
                await SendAsync(MotorProtocol.BuildSpeed(
                        100,
                        deviceId,
                        ByteOrderMode.LittleEndian))
                    .ConfigureAwait(false);
                await Task.Delay(250, cancellationToken).ConfigureAwait(false);
                var ack = FramesSince(start)
                    .Any(frame =>
                        frame.Id == MotorProtocol.AckId &&
                        frame.Data.Length >= 3 &&
                        frame.Data[0] == 0x15 &&
                        frame.Data[1] == 0x04 &&
                        frame.Data[2] == deviceId);
                AddLine($"设备号 {deviceId} 控制 ACK：{(ack ? "PASS" : "FAIL")}");
            }

            var passed = leftPosition is not null && rightPosition is not null;
            AddLine($"结论：{(passed ? "PASS" : "FAIL")}");
            return report.ToString();
        }
        finally
        {
            foreach (var deviceId in new[] { 1, 2 })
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
}
