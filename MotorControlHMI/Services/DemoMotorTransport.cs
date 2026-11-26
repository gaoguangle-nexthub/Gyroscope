using System.Buffers.Binary;
using MotorControlHMI.Models;
using MotorControlHMI.Protocol;

namespace MotorControlHMI.Services;

internal sealed class DemoMotorTransport : ICanTransport
{
    private readonly object stateGate = new();
    private CancellationTokenSource? cancellation;
    private Task? simulationTask;
    private int deviceId = 1;
    private int position;
    private int targetPosition;
    private bool enabled;
    private bool initialized;
    private long lastHeartbeatTicks;
    private volatile bool isConnected;
    private uint speedTenthsMmPerSecond;
    private uint accelerationTenthsMmPerSecond2;
    private int torqueLevel = MotorTorqueLimits.MaximumLevel;

    public string DisplayName => "内置电机演示";
    public bool IsConnected => isConnected;
    public uint SpeedTenthsMmPerSecond =>
        Volatile.Read(ref speedTenthsMmPerSecond);
    public uint AccelerationTenthsMmPerSecond2 =>
        Volatile.Read(ref accelerationTenthsMmPerSecond2);
    public int TorqueLevel => Volatile.Read(ref torqueLevel);

    public event EventHandler<CanFrame>? FrameReceived;
    public event EventHandler<string>? LineReceived;
    public event EventHandler<string>? Faulted;

    public Task ConnectAsync(
        string portName,
        CanBitrateOption bitrate,
        CancellationToken cancellationToken)
    {
        lock (stateGate)
        {
            isConnected = true;
            position = 0;
            targetPosition = 0;
            enabled = false;
            initialized = false;
            lastHeartbeatTicks = 0;
            speedTenthsMmPerSecond = 0;
            accelerationTenthsMmPerSecond2 = 0;
            torqueLevel = MotorTorqueLimits.MaximumLevel;
            cancellation = new CancellationTokenSource();
            simulationTask = Task.Run(
                () => SimulationLoopAsync(cancellation.Token),
                CancellationToken.None);
        }

        LineReceived?.Invoke(this, "演示电机已连接（固定小端字节序）");
        return Task.CompletedTask;
    }

    public async Task DisconnectAsync()
    {
        CancellationTokenSource? tokenSource;
        Task? task;
        lock (stateGate)
        {
            isConnected = false;
            enabled = false;
            tokenSource = cancellation;
            task = simulationTask;
            cancellation = null;
            simulationTask = null;
        }

        tokenSource?.Cancel();
        if (task is not null)
        {
            try
            {
                await task.ConfigureAwait(false);
            }
            catch (OperationCanceledException)
            {
            }
        }

        tokenSource?.Dispose();
    }

    public Task SendFrameAsync(CanFrame frame, CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (!isConnected)
        {
            throw new InvalidOperationException("演示电机未连接。");
        }

        switch (frame.Id)
        {
            case MotorProtocol.QuerySnId:
                var snResponse = new byte[7];
                new byte[] { 0x19, 0x0C, 0x03, 0x07, 0x73, 0x2D, 0x00 }
                    .CopyTo(snResponse, 0);
                FrameReceived?.Invoke(
                    this,
                    new CanFrame(DateTimeOffset.Now, MotorProtocol.SnResponseId, false, snResponse));
                break;

            case MotorProtocol.BindDeviceId when frame.Data.Length == 8:
                deviceId = frame.Data[7];
                initialized = true;
                Interlocked.Exchange(ref lastHeartbeatTicks, 0);
                break;

            case MotorProtocol.QueryPositionId
                when frame.Data.Length == 2 && initialized:
                deviceId = frame.Data[0];
                EmitPosition();
                break;

            case MotorProtocol.QueryPositionId
                when frame.Data.Length == 4 && frame.Data[1] == 0x24:
                var wheelResponse = new byte[8];
                wheelResponse[0] = frame.Data[0];
                wheelResponse[1] = 0x24;
                frame.Data.CopyTo(wheelResponse, 2);
                FrameReceived?.Invoke(
                    this,
                    new CanFrame(DateTimeOffset.Now, MotorProtocol.QueryResponseId, false, wheelResponse));
                break;

            case MotorProtocol.ReleaseOrEnableId when frame.Data.Length >= 5:
                deviceId = frame.Data[4];
                lock (stateGate)
                {
                    enabled = frame.Data[0] == MotorProtocol.EnableCommand;
                    if (!enabled)
                    {
                        targetPosition = position;
                    }
                }

                EmitAck((ushort)frame.Id);
                break;

            case MotorProtocol.SetSpeedId or MotorProtocol.SetAccelerationId
                when frame.Data.Length >= 5:
                deviceId = frame.Data[4];
                var setting = BinaryPrimitives.ReadUInt32LittleEndian(
                    frame.Data.AsSpan(0, 4));
                if (frame.Id == MotorProtocol.SetSpeedId)
                {
                    Volatile.Write(ref speedTenthsMmPerSecond, setting);
                }
                else
                {
                    Volatile.Write(ref accelerationTenthsMmPerSecond2, setting);
                }

                EmitAck((ushort)frame.Id);
                break;

            case MotorProtocol.InitializeMotorId when frame.Data.Length == 8:
                deviceId = frame.Data[7];
                var configuredTorqueLevel = (frame.Data[3] >> 4) & 0x0F;
                if (configuredTorqueLevel is >= MotorTorqueLimits.MinimumLevel
                    and <= MotorTorqueLimits.MaximumLevel)
                {
                    Volatile.Write(ref torqueLevel, configuredTorqueLevel);
                }
                initialized = true;
                Interlocked.Exchange(ref lastHeartbeatTicks, 0);
                break;

            case MotorProtocol.SetTargetPositionId when frame.Data.Length >= 6:
                deviceId = frame.Data[4];
                var value = BinaryPrimitives.ReadInt32LittleEndian(frame.Data.AsSpan(0, 4));
                lock (stateGate)
                {
                    switch (frame.Data[5])
                    {
                        case MotorProtocol.RelativeTarget:
                            targetPosition = position + value;
                            enabled = true;
                            break;

                        case MotorProtocol.AbsoluteTarget:
                        case MotorProtocol.HomeTarget:
                            targetPosition = frame.Data[5] == MotorProtocol.HomeTarget
                                ? 0
                                : value;
                            enabled = true;
                            break;

                        case MotorProtocol.PresetCurrentPosition:
                            position = value;
                            targetPosition = value;
                            break;
                    }
                }

                EmitAck((ushort)frame.Id);
                break;
        }

        return Task.CompletedTask;
    }

    public async ValueTask DisposeAsync()
    {
        await DisconnectAsync().ConfigureAwait(false);
    }

    private async Task SimulationLoopAsync(CancellationToken cancellationToken)
    {
        try
        {
            while (!cancellationToken.IsCancellationRequested)
            {
                await Task.Delay(20, cancellationToken).ConfigureAwait(false);

                lock (stateGate)
                {
                    if (enabled && position != targetPosition)
                    {
                        var difference = targetPosition - position;
                        var step = Math.Max(1, Math.Abs(difference) / 18);
                        position += Math.Sign(difference) * Math.Min(step, Math.Abs(difference));
                    }
                }

                if (initialized &&
                    Environment.TickCount64 - Interlocked.Read(ref lastHeartbeatTicks) >= 1000)
                {
                    Interlocked.Exchange(ref lastHeartbeatTicks, Environment.TickCount64);
                    var heartbeatId = checked((uint)(0x0380 + deviceId));
                    var heartbeat = new CanFrame(
                        DateTimeOffset.Now,
                        heartbeatId,
                        false,
                        [(byte)(enabled ? 1 : 0)]);
                    FrameReceived?.Invoke(this, heartbeat);
                }
            }
        }
        catch (OperationCanceledException) when (cancellationToken.IsCancellationRequested)
        {
        }
        catch (Exception exception)
        {
            Faulted?.Invoke(this, $"演示电机故障：{exception.Message}");
        }
    }

    private void EmitPosition()
    {
        if (!initialized)
        {
            return;
        }

        var data = new byte[6];
        int value;
        int device;
        lock (stateGate)
        {
            value = position;
            device = deviceId;
        }

        BinaryPrimitives.WriteInt32LittleEndian(data.AsSpan(0, 4), value);
        data[4] = checked((byte)device);
        data[5] = MotorProtocol.QueryPositionCommand;
        FrameReceived?.Invoke(
            this,
            new CanFrame(DateTimeOffset.Now, MotorProtocol.QueryResponseId, false, data));

        var torqueData = new byte[4];
        BinaryPrimitives.WriteInt16LittleEndian(
            torqueData.AsSpan(2, 2),
            checked((short)(position == targetPosition ? 0 : 120)));
        FrameReceived?.Invoke(
            this,
            new CanFrame(
                DateTimeOffset.Now,
                checked((uint)(MotorProtocol.TorqueFeedbackBaseId + deviceId)),
                false,
                torqueData));
    }

    private void EmitAck(ushort originalId)
    {
        var data = new byte[3];
        BinaryPrimitives.WriteUInt16LittleEndian(data.AsSpan(0, 2), originalId);
        data[2] = checked((byte)deviceId);
        FrameReceived?.Invoke(
            this,
            new CanFrame(DateTimeOffset.Now, MotorProtocol.AckId, false, data));
    }
}
