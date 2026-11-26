using System.Diagnostics;
using MotorControlHMI.Models;
using MotorControlHMI.Protocol;

namespace MotorControlHMI.Services;

internal sealed class MotorController : IAsyncDisposable
{
    // Captured from the target controller after a completed target. It is a
    // completion notice, not part of the vendor's task-failure set. The
    // controller may stop outside the host's strict position tolerance, so a
    // newly observed notice must also release the target wait.
    private const ushort MotionCompleteNotice = 0x1234;

    private readonly ICanTransport transport;
    private readonly object stateGate = new();
    private readonly SemaphoreSlim operationGate = new(1, 1);
    private readonly SemaphoreSlim motionSettingsGate = new(1, 1);
    private readonly List<AckWaiter> ackWaiters = [];
    private CancellationTokenSource? pollCancellation;
    private CancellationTokenSource? operationCancellation;
    private Task? pollTask;
    private volatile MotorProfile profile = MotorProfile.Default;
    private MotorSample? latestSample;
    private int latestTorqueValue = int.MinValue;
    private int operationActive;
    private ushort? lastMotorError;
    private int latestRemainingDisplacement;
    private long motionCompletionSequence;
    private long motionCompletionReceivedAtUtcTicks;
    private int heartbeatDevice = -1;
    private int probeResponseSeen;
    private int initializationScanning;
    private TaskCompletionSource<byte[]>? snResponseWaiter;

    public MotorController(ICanTransport transport)
    {
        this.transport = transport;
        transport.FrameReceived += OnFrameReceived;
        transport.LineReceived += OnLineReceived;
        transport.Faulted += OnTransportFaulted;
    }

    public string DisplayName => transport.DisplayName;
    public bool IsConnected => transport.IsConnected;
    public bool IsOperationActive => Volatile.Read(ref operationActive) != 0;
    public MotorSample? LatestSample => Volatile.Read(ref latestSample);
    public int? LatestTorque
    {
        get
        {
            var value = Volatile.Read(ref latestTorqueValue);
            return value == int.MinValue ? null : value;
        }
    }
    public int LatestRemainingDisplacement =>
        Volatile.Read(ref latestRemainingDisplacement);

    public event EventHandler<MotorSample>? SampleReceived;
    public event EventHandler<CanFrame>? FrameReceived;
    public event EventHandler<string>? StatusChanged;
    public event EventHandler<int>? DeviceDetected;
    public event EventHandler<string>? ErrorRaised;
    public event EventHandler<double?>? TargetAngleChanged;
    public event EventHandler<string>? DiagnosticReceived;
    public event EventHandler<int>? RemainingDisplacementReceived;
    public event EventHandler<short>? TorqueFeedbackReceived;

    public void SetProfile(MotorProfile value)
    {
        ArgumentNullException.ThrowIfNull(value);
        profile = value;
    }

    public async Task ConnectAsync(
        string portName,
        CanBitrateOption bitrate,
        MotorProfile value,
        CancellationToken cancellationToken)
    {
        profile = value;
        if (transport.IsConnected)
        {
            return;
        }

        await transport.ConnectAsync(portName, bitrate, cancellationToken)
            .ConfigureAwait(false);

        RaiseStatus($"已连接 {portName} · {bitrate.Name}，等待初始化");
    }

    public async Task<int?> CheckHeartbeatOnlyAsync(
        int timeoutMilliseconds,
        CancellationToken cancellationToken)
    {
        EnsureConnected();
        ArgumentOutOfRangeException.ThrowIfLessThan(timeoutMilliseconds, 100);
        await StopPollingAsync().ConfigureAwait(false);
        Interlocked.Exchange(ref heartbeatDevice, -1);
        RaiseStatus("监听电机心跳中（不发送查询）…");

        var timer = Stopwatch.StartNew();
        while (timer.ElapsedMilliseconds < timeoutMilliseconds)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var detected = Volatile.Read(ref heartbeatDevice);
            if (detected >= 0)
            {
                profile = profile with
                {
                    DeviceId = profile.DeviceId >= 0 ? profile.DeviceId : detected,
                    QueryDeviceId = detected
                };
                StartPolling();
                DeviceDetected?.Invoke(this, detected);
                RaiseStatus($"心跳正常，设备号 0x{detected:X2}");
                return detected;
            }

            await Task.Delay(40, cancellationToken).ConfigureAwait(false);
        }

        RaiseStatus("未收到心跳，请填写已知 ID 后手动查询，或留空执行 ID 扫描");
        return null;
    }

    public async Task SendMotorInitializationAsync(
        ReadOnlyMemory<byte> initializationData,
        CancellationToken cancellationToken)
    {
        EnsureConnected();
        if (IsOperationActive)
        {
            throw new InvalidOperationException("电机任务运行时不能发送初始化帧。");
        }

        if (initializationData.Length != 8)
        {
            throw new ArgumentException("电机初始化帧必须为 8 字节。", nameof(initializationData));
        }

        var frame = MotorProtocol.BuildMotorInitialization(initializationData.Span);
        await transport.SendFrameAsync(frame, cancellationToken).ConfigureAwait(false);
        var configuredDeviceId = initializationData.Span[7];
        var configuredTorqueLevel = (initializationData.Span[3] >> 4) & 0x0F;
        profile = profile with
        {
            QueryDeviceId = configuredDeviceId,
            TorqueLevel = configuredTorqueLevel is >= MotorTorqueLimits.MinimumLevel
                and <= MotorTorqueLimits.MaximumLevel
                ? configuredTorqueLevel
                : profile.TorqueLevel
        };
        StartPolling();
        RaiseStatus(
            $"已发送 0x{MotorProtocol.InitializeMotorId:X3} 初始化帧，" +
            $"帧内设备号 {configuredDeviceId}；该命令按协议没有 ACK");
    }

    public async Task<MotorInitializationResult> InitializeWithIdScanAsync(
        ReadOnlyMemory<byte> initializationTemplate,
        MotorInitializationOptions options,
        CancellationToken cancellationToken)
    {
        EnsureConnected();
        if (IsOperationActive)
        {
            throw new InvalidOperationException("电机任务运行时不能执行初始化扫描。");
        }

        if (initializationTemplate.Length != 8)
        {
            throw new ArgumentException("初始化模板必须是 8 字节。", nameof(initializationTemplate));
        }

        if (options.ScanStartId is < 0 or > 255 ||
            options.ScanEndId is < 0 or > 255 ||
            options.ScanStartId > options.ScanEndId)
        {
            throw new ArgumentOutOfRangeException(nameof(options), "设备 ID 扫描范围无效。");
        }

        await StopPollingAsync().ConfigureAwait(false);
        Interlocked.Exchange(ref heartbeatDevice, -1);
        Interlocked.Exchange(ref probeResponseSeen, 0);
        var originalProfile = profile;
        var foundId = -1;
        var positionResponded = false;
        Interlocked.Exchange(ref initializationScanning, 1);
        try
        {
            for (var id = options.ScanStartId; id <= options.ScanEndId; id++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                Interlocked.Exchange(ref heartbeatDevice, -1);
                Interlocked.Exchange(ref probeResponseSeen, 0);
                profile = profile with { QueryDeviceId = id };

                var data = initializationTemplate.ToArray();
                data[7] = checked((byte)id);
                RaiseStatus(
                    $"初始化扫描：发送 0x{MotorProtocol.InitializeMotorId:X3}，" +
                    $"模板设备号 {id}");
                await transport.SendFrameAsync(
                        MotorProtocol.BuildMotorInitialization(data),
                        cancellationToken)
                    .ConfigureAwait(false);

                await WaitForFeedbackWindowAsync(
                        options.ProbeDelayMilliseconds,
                        cancellationToken)
                    .ConfigureAwait(false);
                foundId = Volatile.Read(ref heartbeatDevice);
                if (foundId >= 0)
                {
                    break;
                }

                await transport.SendFrameAsync(
                        MotorProtocol.BuildPositionQuery(id),
                        cancellationToken)
                    .ConfigureAwait(false);
                await WaitForFeedbackWindowAsync(
                        options.ProbeDelayMilliseconds,
                        cancellationToken)
                    .ConfigureAwait(false);
                foundId = Volatile.Read(ref heartbeatDevice);
                if (foundId < 0 && Volatile.Read(ref probeResponseSeen) != 0)
                {
                    foundId = id;
                    positionResponded = true;
                }

                if (foundId >= 0)
                {
                    break;
                }
            }
        }
        finally
        {
            Interlocked.Exchange(ref initializationScanning, 0);
        }

        if (foundId >= 0)
        {
            profile = profile with { QueryDeviceId = foundId };
            StartPolling();
            DeviceDetected?.Invoke(this, foundId);
            var message =
                $"初始化扫描成功，设备号 {foundId}" +
                (positionResponded ? "（位置查询有应答）" : "（检测到心跳）");
            RaiseStatus(message);
            return new MotorInitializationResult(
                HeartbeatSeen: !positionResponded,
                DeviceId: foundId,
                PositionResponded: positionResponded,
                Message: message);
        }

        profile = originalProfile;
        const string failure =
            "已完成初始化 ID 扫描，但没有收到心跳或位置应答。请核对 0x0316 配置字节和电机侧初始化方式。";
        RaiseStatus(failure);
        return new MotorInitializationResult(
            HeartbeatSeen: false,
            DeviceId: null,
            PositionResponded: false,
            Message: failure);
    }

    public async Task<MotorInitializationResult> InitializeMotorAsync(
        MotorInitializationOptions options,
        CancellationToken cancellationToken)
    {
        EnsureConnected();
        if (IsOperationActive)
        {
            throw new InvalidOperationException("电机任务运行时不能重新检测心跳和设备号。");
        }

        ArgumentOutOfRangeException.ThrowIfLessThan(
            options.HeartbeatTimeoutMilliseconds,
            100);
        ArgumentOutOfRangeException.ThrowIfLessThan(
            options.ProbeDelayMilliseconds,
            20);
        if (options.ScanStartId is < 0 or > 255 ||
            options.ScanEndId is < 0 or > 255 ||
            options.ScanStartId > options.ScanEndId)
        {
            throw new ArgumentOutOfRangeException(nameof(options), "设备号扫描范围无效。");
        }

        await StopPollingAsync().ConfigureAwait(false);
        Interlocked.Exchange(ref heartbeatDevice, -1);
        Interlocked.Exchange(ref probeResponseSeen, 0);
        var originalProfile = profile;

        RaiseStatus("初始化：检查电机心跳…");
        var heartbeatTimer = Stopwatch.StartNew();
        while (heartbeatTimer.ElapsedMilliseconds < options.HeartbeatTimeoutMilliseconds)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (Volatile.Read(ref heartbeatDevice) >= 0)
            {
                break;
            }

            await Task.Delay(40, cancellationToken).ConfigureAwait(false);
        }

        var heartbeatId = Volatile.Read(ref heartbeatDevice);
        if (heartbeatId >= 0)
        {
            profile = profile with
            {
                DeviceId = profile.DeviceId >= 0 ? profile.DeviceId : heartbeatId,
                QueryDeviceId = heartbeatId
            };
            StartPolling();
            DeviceDetected?.Invoke(this, heartbeatId);
            var message = $"心跳正常，设备号 0x{heartbeatId:X2}";
            RaiseStatus($"初始化完成：{message}，开始位置查询");
            return new MotorInitializationResult(
                HeartbeatSeen: true,
                DeviceId: heartbeatId,
                PositionResponded: false,
                Message: message);
        }

        RaiseStatus("未收到心跳，开始逐个查询设备 ID（仅查询，不运动）");
        Interlocked.Exchange(ref initializationScanning, 1);
        var foundByProbe = false;
        try
        {
            var ids = new List<int>(options.ScanEndId - options.ScanStartId + 2);
            if (originalProfile.QueryDeviceId >= 0)
            {
                ids.Add(originalProfile.QueryDeviceId);
            }

            for (var id = options.ScanStartId; id <= options.ScanEndId; id++)
            {
                if (!ids.Contains(id))
                {
                    ids.Add(id);
                }
            }

            foreach (var id in ids)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (Volatile.Read(ref heartbeatDevice) >= 0)
                {
                    break;
                }

                Interlocked.Exchange(ref probeResponseSeen, 0);
                profile = profile with { QueryDeviceId = id };
                RaiseStatus($"初始化：查询设备 ID 0x{id:X2}");
                try
                {
                    await transport.SendFrameAsync(
                            MotorProtocol.BuildPositionQuery(id),
                            cancellationToken)
                        .ConfigureAwait(false);
                }
                catch (Exception exception)
                {
                    ErrorRaised?.Invoke(this, $"设备 ID 查询发送失败：{exception.Message}");
                }

                var probeTimer = Stopwatch.StartNew();
                while (probeTimer.ElapsedMilliseconds < options.ProbeDelayMilliseconds)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    if (Volatile.Read(ref probeResponseSeen) != 0 ||
                        Volatile.Read(ref heartbeatDevice) >= 0)
                    {
                        break;
                    }

                    await Task.Delay(10, cancellationToken).ConfigureAwait(false);
                }

                if (Volatile.Read(ref probeResponseSeen) != 0)
                {
                    foundByProbe = true;
                    break;
                }
            }
        }
        finally
        {
            Interlocked.Exchange(ref initializationScanning, 0);
        }

        var detectedAfterScan = Volatile.Read(ref heartbeatDevice);
        if (detectedAfterScan >= 0)
        {
            profile = profile with { QueryDeviceId = detectedAfterScan };
            StartPolling();
            DeviceDetected?.Invoke(this, detectedAfterScan);
            var message = $"查询过程中收到心跳，设备号 0x{detectedAfterScan:X2}";
            RaiseStatus($"初始化完成：{message}");
            return new MotorInitializationResult(
                HeartbeatSeen: true,
                DeviceId: detectedAfterScan,
                PositionResponded: foundByProbe,
                Message: message);
        }

        if (foundByProbe)
        {
            var detectedId = profile.QueryDeviceId;
            StartPolling();
            DeviceDetected?.Invoke(this, detectedId);
            var message = $"无心跳，但位置查询得到应答，设备号 0x{detectedId:X2}";
            RaiseStatus($"初始化完成：{message}；正在验证位置应答布局");
            return new MotorInitializationResult(
                HeartbeatSeen: false,
                DeviceId: detectedId,
                PositionResponded: true,
                Message: message);
        }

        profile = originalProfile;
        RaiseStatus("初始化失败：未发现心跳，设备 ID 查询也没有应答");
        return new MotorInitializationResult(
            HeartbeatSeen: false,
            DeviceId: null,
            PositionResponded: false,
            Message: "未发现电机。请检查 24V 供电、CAN_H/CAN_L、公共地、终端电阻和总线速率。");
    }

    public async Task<MotorInitializationResult> CommissionMotorAsync(
        int deviceId,
        ushort wheelHundredthsMm,
        CancellationToken cancellationToken)
    {
        EnsureConnected();
        if (deviceId is < 1 or > 255)
        {
            throw new ArgumentOutOfRangeException(
                nameof(deviceId),
                "出厂初始化设备号必须在 1～255 之间。");
        }

        if (IsOperationActive)
        {
            throw new InvalidOperationException("电机任务运行时不能执行出厂初始化。");
        }

        await StopPollingAsync().ConfigureAwait(false);
        Interlocked.Exchange(ref heartbeatDevice, -1);
        Interlocked.Exchange(ref probeResponseSeen, 0);

        RaiseStatus("出厂初始化 1/5：读取 SN");
        var waiter = new TaskCompletionSource<byte[]>(
            TaskCreationOptions.RunContinuationsAsynchronously);
        snResponseWaiter = waiter;
        try
        {
            await transport.SendFrameAsync(
                    MotorProtocol.BuildSnQuery(),
                    cancellationToken)
                .ConfigureAwait(false);
            var sn = await waiter.Task
                .WaitAsync(TimeSpan.FromMilliseconds(1500), cancellationToken)
                .ConfigureAwait(false);

            RaiseStatus($"出厂初始化 2/5：绑定设备号 {deviceId}");
            await transport.SendFrameAsync(
                    MotorProtocol.BuildBindDevice(sn, deviceId),
                    cancellationToken)
                .ConfigureAwait(false);

            // Binding must be followed by configuration within roughly 6 ms.
            await Task.Delay(6, cancellationToken).ConfigureAwait(false);
            RaiseStatus("出厂初始化 3/5：写入电机参数");
            var configuration = MotorProtocol.BuildTorqueConfiguration(
                deviceId,
                profile.TorqueLevel,
                deviceId).Data;
            await transport.SendFrameAsync(
                    MotorProtocol.BuildMotorInitialization(configuration),
                    cancellationToken)
                .ConfigureAwait(false);
            await Task.Delay(60, cancellationToken).ConfigureAwait(false);

            RaiseStatus($"出厂初始化 4/5：写入驱动轮径 {wheelHundredthsMm / 100.0:0.00} mm");
            for (var index = 0; index < 3; index++)
            {
                await transport.SendFrameAsync(
                        MotorProtocol.BuildWheelDiameter(deviceId, wheelHundredthsMm),
                        cancellationToken)
                    .ConfigureAwait(false);
                await Task.Delay(20, cancellationToken).ConfigureAwait(false);
            }

            RaiseStatus("出厂初始化 5/5：等待 0x0381 心跳");
            var heartbeatSeen = false;
            var heartbeatTimer = Stopwatch.StartNew();
            while (heartbeatTimer.ElapsedMilliseconds < 1500)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (Volatile.Read(ref heartbeatDevice) == deviceId)
                {
                    heartbeatSeen = true;
                    break;
                }

                await Task.Delay(20, cancellationToken).ConfigureAwait(false);
            }

            profile = profile with
            {
                DeviceId = deviceId,
                QueryDeviceId = deviceId,
                DriverWheelHundredthsMm = wheelHundredthsMm
            };
            DeviceDetected?.Invoke(this, deviceId);
            StartPolling();

            RaiseStatus("写入出厂速度与加速度");
            await transport.SendFrameAsync(
                    MotorProtocol.BuildSpeed(
                        profile.SpeedTenthsMmPerSecond,
                        deviceId,
                        profile.ByteOrder),
                    cancellationToken)
                .ConfigureAwait(false);
            await transport.SendFrameAsync(
                    MotorProtocol.BuildAcceleration(
                        profile.AccelerationTenthsMmPerSecond2,
                        deviceId,
                        profile.ByteOrder),
                    cancellationToken)
                .ConfigureAwait(false);

            var message = heartbeatSeen
                ? $"出厂初始化完成：设备号 {deviceId}，心跳 0x{0x0380 + deviceId:X3} 正常"
                : $"参数已写入设备号 {deviceId}，但 1.5 s 内未收到心跳";
            RaiseStatus(message);
            return new MotorInitializationResult(
                HeartbeatSeen: heartbeatSeen,
                DeviceId: deviceId,
                PositionResponded: false,
                Message: message);
        }
        catch (TimeoutException)
        {
            const string failure = "读取 SN 超时，出厂初始化未完成。";
            RaiseStatus(failure);
            return new MotorInitializationResult(
                HeartbeatSeen: false,
                DeviceId: null,
                PositionResponded: false,
                Message: failure);
        }
        finally
        {
            snResponseWaiter = null;
        }
    }

    public async Task DisconnectAsync()
    {
        operationCancellation?.Cancel();
        TryReleaseWithoutWaiting();

        await StopPollingAsync().ConfigureAwait(false);
        await transport.DisconnectAsync().ConfigureAwait(false);
        Volatile.Write(ref latestSample, null);
        Volatile.Write(ref latestTorqueValue, int.MinValue);
        RaiseStatus("未连接");
        TargetAngleChanged?.Invoke(this, null);
    }

    public async Task ApplyTorqueConfigurationAsync(
        int torqueLevel,
        CancellationToken cancellationToken)
    {
        EnsureConnected();
        if (profile.DeviceId is < 0 or > 255)
        {
            throw new InvalidOperationException("请先填写控制设备号。");
        }

        if (torqueLevel is < MotorTorqueLimits.MinimumLevel or
            > MotorTorqueLimits.MaximumLevel)
        {
            throw new ArgumentOutOfRangeException(
                nameof(torqueLevel),
                $"力矩上限必须在 {MotorTorqueLimits.MinimumLevel}～" +
                $"{MotorTorqueLimits.MaximumLevel} 之间。");
        }

        if (!await operationGate.WaitAsync(0, cancellationToken).ConfigureAwait(false))
        {
            throw new InvalidOperationException("电机任务运行时不能修改力矩配置。");
        }

        Interlocked.Exchange(ref operationActive, 1);
        var previousProfile = profile;
        var feedbackBeforeWrite = Volatile.Read(ref latestSample)?.ReceivedAt;
        try
        {
            profile = profile with { TorqueLevel = torqueLevel };
            StartPolling();
            RaiseStatus(
                $"正在写入力矩上限 {torqueLevel}/{MotorTorqueLimits.MaximumLevel}");
            await transport.SendFrameAsync(
                    MotorProtocol.BuildTorqueConfiguration(
                        profile.DeviceId,
                        torqueLevel,
                        profile.DeviceId),
                    cancellationToken)
                .ConfigureAwait(false);

            var timer = Stopwatch.StartNew();
            while (timer.ElapsedMilliseconds < 2500)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var sample = Volatile.Read(ref latestSample);
                if (sample is not null &&
                    (!feedbackBeforeWrite.HasValue ||
                     sample.ReceivedAt > feedbackBeforeWrite.Value))
                {
                    RaiseStatus(
                        $"力矩上限已写入 {torqueLevel}/{MotorTorqueLimits.MaximumLevel}，" +
                        "位置反馈正常");
                    return;
                }

                await Task.Delay(20, cancellationToken).ConfigureAwait(false);
            }

            throw new TimeoutException(
                "力矩配置已发送，但 2.5 s 内没有收到新的位置反馈。");
        }
        catch
        {
            profile = previousProfile;
            throw;
        }
        finally
        {
            Interlocked.Exchange(ref operationActive, 0);
            operationGate.Release();
        }
    }

    public async Task EnableAsync(CancellationToken cancellationToken)
    {
        EnsureControlReady();
        await EnterManualOperationAsync(cancellationToken).ConfigureAwait(false);
        try
        {
            await SendAcknowledgedAsync(
                    MotorProtocol.BuildEnable(profile.DeviceId, true),
                    MotorProtocol.ReleaseOrEnableId,
                    cancellationToken)
                .ConfigureAwait(false);
            RaiseStatus("电机已使能");
        }
        finally
        {
            ExitManualOperation();
        }
    }

    public async Task ReleaseAsync(CancellationToken cancellationToken)
    {
        EnsureConnected();
        await EnterManualOperationAsync(cancellationToken).ConfigureAwait(false);
        try
        {
            await SendAcknowledgedAsync(
                    MotorProtocol.BuildEnable(profile.DeviceId, false),
                    MotorProtocol.ReleaseOrEnableId,
                    cancellationToken)
                .ConfigureAwait(false);
            RaiseStatus("电机已释放");
        }
        finally
        {
            ExitManualOperation();
        }
    }

    /// <summary>
    /// Sends speed and acceleration without taking the motion operation gate,
    /// so the controller can apply both settings during an active move or sweep.
    /// </summary>
    public async Task ApplyMotionSettingsAsync(CancellationToken cancellationToken)
    {
        EnsureControlReady();
        await motionSettingsGate.WaitAsync(cancellationToken).ConfigureAwait(false);
        try
        {
            var currentProfile = profile;
            if (currentProfile.SpeedTenthsMmPerSecond == 0)
            {
                throw new InvalidOperationException("速度必须大于 0。");
            }

            if (currentProfile.AccelerationTenthsMmPerSecond2 == 0)
            {
                throw new InvalidOperationException("加速度必须大于 0。");
            }

            RaiseStatus("正在更新速度与加速度");
            await SendAcknowledgedAsync(
                    MotorProtocol.BuildSpeed(
                        currentProfile.SpeedTenthsMmPerSecond,
                        currentProfile.DeviceId,
                        currentProfile.ByteOrder),
                    MotorProtocol.SetSpeedId,
                    cancellationToken)
                .ConfigureAwait(false);

            await SendAcknowledgedAsync(
                    MotorProtocol.BuildAcceleration(
                        currentProfile.AccelerationTenthsMmPerSecond2,
                        currentProfile.DeviceId,
                        currentProfile.ByteOrder),
                    MotorProtocol.SetAccelerationId,
                    cancellationToken)
                .ConfigureAwait(false);

            RaiseStatus("速度与加速度已生效");
        }
        finally
        {
            motionSettingsGate.Release();
        }
    }

    public async Task Rotate360Async(
        int direction,
        CancellationToken cancellationToken)
    {
        ValidateMotionProfile();
        if (direction is not (-1 or 1))
        {
            throw new ArgumentOutOfRangeException(nameof(direction));
        }

        if (!await operationGate.WaitAsync(0, cancellationToken).ConfigureAwait(false))
        {
            throw new InvalidOperationException("已有电机任务正在运行。");
        }

        var localCancellation = CancellationTokenSource.CreateLinkedTokenSource(cancellationToken);
        operationCancellation = localCancellation;
        Interlocked.Exchange(ref operationActive, 1);
        lastMotorError = null;

        try
        {
            RaiseStatus("正在使能电机");
            await ConfigureMotionAsync(localCancellation.Token).ConfigureAwait(false);
            await SendAcknowledgedAsync(
                    MotorProtocol.BuildEnable(profile.DeviceId, true),
                    MotorProtocol.ReleaseOrEnableId,
                    localCancellation.Token)
                .ConfigureAwait(false);

            var start = await GetFreshSampleAsync(localCancellation.Token)
                .ConfigureAwait(false);
            var delta = checked((int)(direction * (long)profile.CountsPerTurn));
            var target = checked(start.Position + delta);
            var targetAngle = (target * 360.0) / profile.CountsPerTurn;
            TargetAngleChanged?.Invoke(this, targetAngle);
            RaiseStatus($"正在旋转 360° · 目标位置 {target} · 0.1 mm");
            var completionSequence = Volatile.Read(ref motionCompletionSequence);

            await SendAcknowledgedAsync(
                    MotorProtocol.BuildTargetPosition(
                        delta,
                        profile.DeviceId,
                        MotorProtocol.RelativeTarget,
                        profile.ByteOrder),
                    MotorProtocol.SetTargetPositionId,
                    localCancellation.Token)
                .ConfigureAwait(false);

            var completedAt = await WaitForTargetAsync(
                    target,
                    profile.MoveTimeoutMilliseconds,
                    localCancellation.Token,
                    completionSequenceAtStart: completionSequence)
                .ConfigureAwait(false);
            await CorrectPositionAfterCompletionAsync(
                    target,
                    "360° 旋转",
                    completedAt,
                    localCancellation.Token)
                .ConfigureAwait(false);
            RaiseStatus("360° 旋转完成");
        }
        catch (OperationCanceledException)
        {
            RaiseStatus("360° 旋转已停止");
            throw;
        }
        catch
        {
            RaiseStatus("360° 旋转故障");
            throw;
        }
        finally
        {
            TargetAngleChanged?.Invoke(this, null);
            TryReleaseWithoutWaiting();
            operationCancellation = null;
            localCancellation.Dispose();
            Interlocked.Exchange(ref operationActive, 0);
            operationGate.Release();
        }
    }

    public Task MoveRelativeAngleAsync(
        double angleDegrees,
        CancellationToken cancellationToken)
    {
        return MoveRelativeAngleAsync(
            angleDegrees,
            profile.PositionTolerance,
            cancellationToken);
    }

    public Task MoveRelativeDistanceAsync(
        double distanceMeters,
        CancellationToken cancellationToken)
    {
        return MoveRelativeDistanceAsync(
            distanceMeters,
            profile.PositionTolerance,
            cancellationToken);
    }

    public async Task MoveRelativeDistanceAsync(
        double distanceMeters,
        int positionTolerance,
        CancellationToken cancellationToken)
    {
        ValidateMotionProfile();
        if (!double.IsFinite(distanceMeters) ||
            distanceMeters == 0)
        {
            throw new ArgumentOutOfRangeException(
                nameof(distanceMeters),
                "移动距离必须是非零有效数值。");
        }

        var delta = MotorProtocol.MetersToTenthsMillimeters(distanceMeters);
        if (delta == 0)
        {
            throw new ArgumentOutOfRangeException(
                nameof(distanceMeters),
                "移动距离小于协议可表示的最小值 0.0001 m。");
        }

        if (positionTolerance < 0)
        {
            throw new ArgumentOutOfRangeException(
                nameof(positionTolerance),
                "到位容差不能为负数。");
        }

        if (!await operationGate.WaitAsync(0, cancellationToken).ConfigureAwait(false))
        {
            throw new InvalidOperationException("已有电机任务正在运行。");
        }

        var localCancellation = CancellationTokenSource.CreateLinkedTokenSource(cancellationToken);
        operationCancellation = localCancellation;
        Interlocked.Exchange(ref operationActive, 1);
        lastMotorError = null;

        try
        {
            RaiseStatus("正在使能电机");
            await ConfigureMotionAsync(localCancellation.Token).ConfigureAwait(false);
            await SendAcknowledgedAsync(
                    MotorProtocol.BuildEnable(profile.DeviceId, true),
                    MotorProtocol.ReleaseOrEnableId,
                    localCancellation.Token)
                .ConfigureAwait(false);

            var start = await GetFreshSampleAsync(localCancellation.Token)
                .ConfigureAwait(false);
            var target = checked(start.Position + delta);
            var targetAngle = (target * 360.0) / profile.CountsPerTurn;
            var distanceText = distanceMeters.ToString(
                "+0.####;-0.####;0.####",
                System.Globalization.CultureInfo.InvariantCulture);
            TargetAngleChanged?.Invoke(this, targetAngle);
            RaiseStatus($"正在移动 {distanceText} m · 目标位置 {target} · 0.1 mm");
            var completionSequence = Volatile.Read(ref motionCompletionSequence);

            await SendAcknowledgedAsync(
                    MotorProtocol.BuildTargetPosition(
                        delta,
                        profile.DeviceId,
                        MotorProtocol.RelativeTarget,
                        profile.ByteOrder),
                    MotorProtocol.SetTargetPositionId,
                    localCancellation.Token)
                .ConfigureAwait(false);

            var completedAt = await WaitForTargetAsync(
                    target,
                    profile.MoveTimeoutMilliseconds,
                    localCancellation.Token,
                    positionTolerance,
                    completionSequence)
                .ConfigureAwait(false);
            await CorrectPositionAfterCompletionAsync(
                    target,
                    $"{distanceText} m 移动",
                    completedAt,
                    localCancellation.Token,
                    positionTolerance)
                .ConfigureAwait(false);
            RaiseStatus($"{distanceText} m 移动完成");
        }
        catch (OperationCanceledException)
        {
            RaiseStatus("距离移动已停止");
            throw;
        }
        catch
        {
            RaiseStatus("距离移动故障");
            throw;
        }
        finally
        {
            TargetAngleChanged?.Invoke(this, null);
            TryReleaseWithoutWaiting();
            operationCancellation = null;
            localCancellation.Dispose();
            Interlocked.Exchange(ref operationActive, 0);
            operationGate.Release();
        }
    }

    public async Task MoveRelativeAngleAsync(
        double angleDegrees,
        int positionTolerance,
        CancellationToken cancellationToken)
    {
        ValidateMotionProfile();
        if (!double.IsFinite(angleDegrees) ||
            angleDegrees == 0 ||
            Math.Abs(angleDegrees) > 36000)
        {
            throw new ArgumentOutOfRangeException(
                nameof(angleDegrees),
                "旋转角度必须是非零值，且绝对值不超过 36000°。");
        }

        if (positionTolerance < 0)
        {
            throw new ArgumentOutOfRangeException(
                nameof(positionTolerance),
                "到位容差不能为负数。");
        }

        if (!await operationGate.WaitAsync(0, cancellationToken).ConfigureAwait(false))
        {
            throw new InvalidOperationException("已有电机任务正在运行。");
        }

        var localCancellation = CancellationTokenSource.CreateLinkedTokenSource(cancellationToken);
        operationCancellation = localCancellation;
        Interlocked.Exchange(ref operationActive, 1);
        lastMotorError = null;

        try
        {
            RaiseStatus("正在使能电机");
            await ConfigureMotionAsync(localCancellation.Token).ConfigureAwait(false);
            await SendAcknowledgedAsync(
                    MotorProtocol.BuildEnable(profile.DeviceId, true),
                    MotorProtocol.ReleaseOrEnableId,
                    localCancellation.Token)
                .ConfigureAwait(false);

            var start = await GetFreshSampleAsync(localCancellation.Token)
                .ConfigureAwait(false);
            var countMagnitude = AngleToCounts(Math.Abs(angleDegrees));
            var delta = angleDegrees < 0
                ? checked(-countMagnitude)
                : countMagnitude;
            var target = checked(start.Position + delta);
            var targetAngle = (target * 360.0) / profile.CountsPerTurn;
            var angleText = angleDegrees.ToString(
                "+0.###;-0.###;0.###",
                System.Globalization.CultureInfo.InvariantCulture);
            TargetAngleChanged?.Invoke(this, targetAngle);
            RaiseStatus($"正在旋转 {angleText}° · 目标位置 {target} · 0.1 mm");
            var completionSequence = Volatile.Read(ref motionCompletionSequence);

            await SendAcknowledgedAsync(
                    MotorProtocol.BuildTargetPosition(
                        delta,
                        profile.DeviceId,
                        MotorProtocol.RelativeTarget,
                        profile.ByteOrder),
                    MotorProtocol.SetTargetPositionId,
                    localCancellation.Token)
                .ConfigureAwait(false);

            var completedAt = await WaitForTargetAsync(
                    target,
                    profile.MoveTimeoutMilliseconds,
                    localCancellation.Token,
                    positionTolerance,
                    completionSequence)
                .ConfigureAwait(false);
            await CorrectPositionAfterCompletionAsync(
                    target,
                    $"{angleText}° 旋转",
                    completedAt,
                    localCancellation.Token,
                    positionTolerance)
                .ConfigureAwait(false);
            RaiseStatus($"{angleText}° 旋转完成");
        }
        catch (OperationCanceledException)
        {
            RaiseStatus("角度旋转已停止");
            throw;
        }
        catch
        {
            RaiseStatus("角度旋转故障");
            throw;
        }
        finally
        {
            TargetAngleChanged?.Invoke(this, null);
            TryReleaseWithoutWaiting();
            operationCancellation = null;
            localCancellation.Dispose();
            Interlocked.Exchange(ref operationActive, 0);
            operationGate.Release();
        }
    }

    public async Task HomeAsync(CancellationToken cancellationToken)
    {
        EnsureControlReady();
        if (!await operationGate.WaitAsync(0, cancellationToken).ConfigureAwait(false))
        {
            throw new InvalidOperationException("已有电机任务正在运行。");
        }

        var localCancellation = CancellationTokenSource.CreateLinkedTokenSource(cancellationToken);
        operationCancellation = localCancellation;
        Interlocked.Exchange(ref operationActive, 1);
        lastMotorError = null;

        try
        {
            RaiseStatus("正在使能电机");
            await ConfigureMotionAsync(localCancellation.Token).ConfigureAwait(false);
            await SendAcknowledgedAsync(
                    MotorProtocol.BuildEnable(profile.DeviceId, true),
                    MotorProtocol.ReleaseOrEnableId,
                    localCancellation.Token)
                .ConfigureAwait(false);

            RaiseStatus("正在旋转到 0°");
            TargetAngleChanged?.Invoke(this, 0);
            var completionSequence = Volatile.Read(ref motionCompletionSequence);
            await SendAcknowledgedAsync(
                    MotorProtocol.BuildTargetPosition(
                        0,
                        profile.DeviceId,
                        MotorProtocol.AbsoluteTarget,
                        profile.ByteOrder),
                    MotorProtocol.SetTargetPositionId,
                    localCancellation.Token)
                .ConfigureAwait(false);
            var completedAt = await WaitForTargetAsync(
                    0,
                    profile.MoveTimeoutMilliseconds,
                    localCancellation.Token,
                    completionSequenceAtStart: completionSequence)
                .ConfigureAwait(false);
            await CorrectPositionAfterCompletionAsync(
                    0,
                    "回零",
                    completedAt,
                    localCancellation.Token)
                .ConfigureAwait(false);
            RaiseStatus("电机已旋转到 0°");
        }
        catch (OperationCanceledException)
        {
            RaiseStatus("回零运动已停止");
            throw;
        }
        catch
        {
            RaiseStatus("回零运动故障");
            throw;
        }
        finally
        {
            TargetAngleChanged?.Invoke(this, null);
            TryReleaseWithoutWaiting();
            operationCancellation = null;
            localCancellation.Dispose();
            Interlocked.Exchange(ref operationActive, 0);
            operationGate.Release();
        }
    }

    public async Task PresetCurrentPositionAsync(
        double angleDegrees,
        CancellationToken cancellationToken)
    {
        EnsureControlReady();
        if (!double.IsFinite(angleDegrees) || Math.Abs(angleDegrees) > 36000)
        {
            throw new ArgumentOutOfRangeException(
                nameof(angleDegrees),
                "参考角度必须是绝对值不超过 36000° 的有效数值。");
        }

        var position = AngleToSignedCounts(angleDegrees);
        if (!await operationGate.WaitAsync(0, cancellationToken).ConfigureAwait(false))
        {
            throw new InvalidOperationException("已有电机任务正在运行。");
        }

        var localCancellation = CancellationTokenSource.CreateLinkedTokenSource(cancellationToken);
        operationCancellation = localCancellation;
        Interlocked.Exchange(ref operationActive, 1);
        lastMotorError = null;

        try
        {
            var angleText = angleDegrees.ToString(
                "0.###;-0.###;0.###",
                System.Globalization.CultureInfo.InvariantCulture);
            RaiseStatus($"正在将当前位置设为 {angleText}°（不移动电机）");
            await SendAcknowledgedAsync(
                    MotorProtocol.BuildTargetPosition(
                        position,
                        profile.DeviceId,
                        MotorProtocol.PresetCurrentPosition,
                        profile.ByteOrder),
                    MotorProtocol.SetTargetPositionId,
                    localCancellation.Token)
                .ConfigureAwait(false);

            await WaitForTargetAsync(
                    position,
                    Math.Clamp(profile.MoveTimeoutMilliseconds, 500, 2500),
                    localCancellation.Token,
                    0)
                .ConfigureAwait(false);
            RaiseStatus($"当前位置已设为 {angleText}°（未移动）");
        }
        catch (OperationCanceledException)
        {
            RaiseStatus("当前位置预置已取消");
            throw;
        }
        catch
        {
            RaiseStatus("当前位置预置失败");
            throw;
        }
        finally
        {
            operationCancellation = null;
            localCancellation.Dispose();
            Interlocked.Exchange(ref operationActive, 0);
            operationGate.Release();
        }
    }

    public async Task RunBackAndForthAsync(
        double amplitudeDegrees,
        int dwellMilliseconds,
        int cycles,
        CancellationToken cancellationToken)
    {
        ValidateMotionProfile();
        if (!double.IsFinite(amplitudeDegrees) || amplitudeDegrees <= 0 || amplitudeDegrees > 36000)
        {
            throw new ArgumentOutOfRangeException(
                nameof(amplitudeDegrees),
                "往返角度必须在 0～36000° 之间。");
        }

        if (dwellMilliseconds is < 0 or > 600000)
        {
            throw new ArgumentOutOfRangeException(
                nameof(dwellMilliseconds),
                "端点停留时间必须在 0～600000 ms 之间。");
        }

        if (cycles < 0)
        {
            throw new ArgumentOutOfRangeException(nameof(cycles), "循环次数不能为负数。");
        }

        if (!await operationGate.WaitAsync(0, cancellationToken).ConfigureAwait(false))
        {
            throw new InvalidOperationException("已有电机任务正在运行。");
        }

        var localCancellation = CancellationTokenSource.CreateLinkedTokenSource(cancellationToken);
        operationCancellation = localCancellation;
        Interlocked.Exchange(ref operationActive, 1);
        lastMotorError = null;

        try
        {
            var amplitudeCounts = AngleToCounts(amplitudeDegrees);
            RaiseStatus("正在使能电机");
            await ConfigureMotionAsync(localCancellation.Token).ConfigureAwait(false);
            await SendAcknowledgedAsync(
                    MotorProtocol.BuildEnable(profile.DeviceId, true),
                    MotorProtocol.ReleaseOrEnableId,
                    localCancellation.Token)
                .ConfigureAwait(false);

            var start = await GetFreshSampleAsync(localCancellation.Token)
                .ConfigureAwait(false);
            var startPosition = start.Position;
            var positivePosition = checked(startPosition + (int)amplitudeCounts);
            var positiveAngle = positivePosition * 360.0 / profile.CountsPerTurn;
            var startAngle = startPosition * 360.0 / profile.CountsPerTurn;
            RaiseStatus(
                $"往返起止点已锁定 · {startAngle:0.00}° ↔ {positiveAngle:0.00}°");
            var completedCycles = 0;

            while (cycles == 0 || completedCycles < cycles)
            {
                await MoveAbsoluteAndWaitAsync(
                        positivePosition,
                        $"移动到正端 +{amplitudeDegrees:0.###}°",
                        localCancellation.Token)
                    .ConfigureAwait(false);
                await DelayDwellAsync(dwellMilliseconds, localCancellation.Token)
                    .ConfigureAwait(false);

                await MoveAbsoluteAndWaitAsync(
                        startPosition,
                        $"返回起点 -{amplitudeDegrees:0.###}°",
                        localCancellation.Token)
                    .ConfigureAwait(false);
                await DelayDwellAsync(dwellMilliseconds, localCancellation.Token)
                    .ConfigureAwait(false);

                completedCycles++;
                if (cycles > 0)
                {
                    RaiseStatus($"往返运行中 · 已完成 {completedCycles}/{cycles} 次");
                }
                else
                {
                    RaiseStatus($"往返运行中 · 已完成 {completedCycles} 次");
                }

            }

            RaiseStatus("往返运行完成");
        }
        catch (OperationCanceledException)
        {
            RaiseStatus("往返运行已停止");
            throw;
        }
        catch
        {
            RaiseStatus("往返运行故障");
            throw;
        }
        finally
        {
            TargetAngleChanged?.Invoke(this, null);
            TryReleaseWithoutWaiting();
            operationCancellation = null;
            localCancellation.Dispose();
            Interlocked.Exchange(ref operationActive, 0);
            operationGate.Release();
        }
    }

    public async Task RunBackAndForthDistanceAsync(
        double amplitudeMeters,
        int dwellMilliseconds,
        int cycles,
        CancellationToken cancellationToken)
    {
        ValidateMotionProfile();
        if (!double.IsFinite(amplitudeMeters) || amplitudeMeters <= 0)
        {
            throw new ArgumentOutOfRangeException(
                nameof(amplitudeMeters),
                "往返距离必须为大于 0 的有效数值。");
        }

        var amplitude = MotorProtocol.MetersToTenthsMillimeters(amplitudeMeters);
        if (amplitude <= 0)
        {
            throw new ArgumentOutOfRangeException(
                nameof(amplitudeMeters),
                "往返距离小于协议可表示的最小值 0.0001 m。");
        }

        if (dwellMilliseconds is < 0 or > 600000)
        {
            throw new ArgumentOutOfRangeException(
                nameof(dwellMilliseconds),
                "端点停留时间必须在 0～600000 ms 之间。");
        }

        if (cycles < 0)
        {
            throw new ArgumentOutOfRangeException(nameof(cycles), "循环次数不能为负数。");
        }

        if (!await operationGate.WaitAsync(0, cancellationToken).ConfigureAwait(false))
        {
            throw new InvalidOperationException("已有电机任务正在运行。");
        }

        var localCancellation = CancellationTokenSource.CreateLinkedTokenSource(cancellationToken);
        operationCancellation = localCancellation;
        Interlocked.Exchange(ref operationActive, 1);
        lastMotorError = null;

        try
        {
            var amplitudeText = amplitudeMeters.ToString(
                "0.####",
                System.Globalization.CultureInfo.InvariantCulture);
            RaiseStatus("正在使能电机");
            await ConfigureMotionAsync(localCancellation.Token).ConfigureAwait(false);
            await SendAcknowledgedAsync(
                    MotorProtocol.BuildEnable(profile.DeviceId, true),
                    MotorProtocol.ReleaseOrEnableId,
                    localCancellation.Token)
                .ConfigureAwait(false);

            var start = await GetFreshSampleAsync(localCancellation.Token)
                .ConfigureAwait(false);
            var startPosition = start.Position;
            var positivePosition = checked(startPosition + amplitude);
            RaiseStatus($"往返距离已锁定 · 正向幅值 {amplitudeText} m");
            var completedCycles = 0;

            while (cycles == 0 || completedCycles < cycles)
            {
                await MoveAbsoluteAndWaitAsync(
                        positivePosition,
                        $"移动到正端 +{amplitudeText} m",
                        localCancellation.Token)
                    .ConfigureAwait(false);
                await DelayDwellAsync(dwellMilliseconds, localCancellation.Token)
                    .ConfigureAwait(false);

                await MoveAbsoluteAndWaitAsync(
                        startPosition,
                        $"返回起点 -{amplitudeText} m",
                        localCancellation.Token)
                    .ConfigureAwait(false);
                await DelayDwellAsync(dwellMilliseconds, localCancellation.Token)
                    .ConfigureAwait(false);

                completedCycles++;
                if (cycles > 0)
                {
                    RaiseStatus($"往返运行中 · 已完成 {completedCycles}/{cycles} 次");
                }
                else
                {
                    RaiseStatus($"往返运行中 · 已完成 {completedCycles} 次");
                }
            }

            RaiseStatus("往返运行完成");
        }
        catch (OperationCanceledException)
        {
            RaiseStatus("往返运行已停止");
            throw;
        }
        catch
        {
            RaiseStatus("往返运行故障");
            throw;
        }
        finally
        {
            TargetAngleChanged?.Invoke(this, null);
            TryReleaseWithoutWaiting();
            operationCancellation = null;
            localCancellation.Dispose();
            Interlocked.Exchange(ref operationActive, 0);
            operationGate.Release();
        }
    }

    public async Task StopAsync()
    {
        operationCancellation?.Cancel();
        RaiseStatus("正在停止并释放电机");

        if (!transport.IsConnected || profile.DeviceId is < 0 or > 255)
        {
            return;
        }

        try
        {
            await transport.SendFrameAsync(
                    MotorProtocol.BuildEnable(profile.DeviceId, false),
                    CancellationToken.None)
                .ConfigureAwait(false);
            RaiseStatus("已发送停止释放命令");
        }
        catch (Exception exception)
        {
            ErrorRaised?.Invoke(this, $"停止释放命令发送失败：{exception.Message}");
        }
    }

    public async ValueTask DisposeAsync()
    {
        try
        {
            await DisconnectAsync().ConfigureAwait(false);
        }
        finally
        {
            transport.FrameReceived -= OnFrameReceived;
            transport.LineReceived -= OnLineReceived;
            transport.Faulted -= OnTransportFaulted;
            await transport.DisposeAsync().ConfigureAwait(false);
            motionSettingsGate.Dispose();
            operationGate.Dispose();
        }
    }

    private async Task ConfigureMotionAsync(CancellationToken cancellationToken)
    {
        await motionSettingsGate.WaitAsync(cancellationToken).ConfigureAwait(false);
        try
        {
            var currentProfile = profile;
            RaiseStatus("正在设置速度与加速度");
            await SendAcknowledgedAsync(
                    MotorProtocol.BuildSpeed(
                        currentProfile.SpeedTenthsMmPerSecond,
                        currentProfile.DeviceId,
                        currentProfile.ByteOrder),
                    MotorProtocol.SetSpeedId,
                    cancellationToken)
                .ConfigureAwait(false);

            await SendAcknowledgedAsync(
                    MotorProtocol.BuildAcceleration(
                        currentProfile.AccelerationTenthsMmPerSecond2,
                        currentProfile.DeviceId,
                        currentProfile.ByteOrder),
                    MotorProtocol.SetAccelerationId,
                    cancellationToken)
                .ConfigureAwait(false);
        }
        finally
        {
            motionSettingsGate.Release();
        }
    }

    private async Task MoveAbsoluteAndWaitAsync(
        int targetPosition,
        string label,
        CancellationToken cancellationToken)
    {
        var targetAngle = (targetPosition * 360.0) / profile.CountsPerTurn;
        lastMotorError = null;
        TargetAngleChanged?.Invoke(this, targetAngle);
        RaiseStatus($"{label} · 绝对目标 {targetPosition}");
        var completionSequence = Volatile.Read(ref motionCompletionSequence);
        await SendAcknowledgedAsync(
                MotorProtocol.BuildTargetPosition(
                    targetPosition,
                    profile.DeviceId,
                    MotorProtocol.AbsoluteTarget,
                    profile.ByteOrder),
                MotorProtocol.SetTargetPositionId,
                cancellationToken)
            .ConfigureAwait(false);
        await WaitForTargetAsync(
                targetPosition,
                profile.MoveTimeoutMilliseconds,
                cancellationToken,
                completionSequenceAtStart: completionSequence)
            .ConfigureAwait(false);
    }

    private async Task CorrectPositionAfterCompletionAsync(
        int targetPosition,
        string label,
        DateTimeOffset completedAt,
        CancellationToken cancellationToken,
        int? positionToleranceOverride = null)
    {
        const int maximumCorrectionAttempts = 3;
        var positionTolerance = Math.Max(
            0,
            positionToleranceOverride ?? profile.PositionTolerance);
        var sample = await GetFreshSampleAfterAsync(completedAt, cancellationToken)
            .ConfigureAwait(false);

        for (var attempt = 1; attempt <= maximumCorrectionAttempts; attempt++)
        {
            var error = (long)targetPosition - sample.Position;
            if (Math.Abs(error) <= positionTolerance)
            {
                return;
            }

            var maximumCorrection = Math.Max((long)profile.CountsPerTurn, 1);
            if (Math.Abs(error) > maximumCorrection)
            {
                throw new InvalidOperationException(
                    $"{label} 的位置偏差 {error:+0;-0;0} 个计数超过每圈计数，" +
                    "为避免异常运动已停止闭环修正。");
            }

            var correction = checked((int)error);
            var completionSequence = Volatile.Read(ref motionCompletionSequence);
            lastMotorError = null;
            RaiseStatus(
                $"{label} · 精确位置修正 {attempt}/{maximumCorrectionAttempts}" +
                $" · 当前偏差 {correction:+0;-0;0} 个计数");
            await SendAcknowledgedAsync(
                    MotorProtocol.BuildTargetPosition(
                        correction,
                        profile.DeviceId,
                        MotorProtocol.RelativeTarget,
                        profile.ByteOrder),
                    MotorProtocol.SetTargetPositionId,
                    cancellationToken)
                .ConfigureAwait(false);
            var correctionCompletedAt = await WaitForTargetAsync(
                    targetPosition,
                    profile.MoveTimeoutMilliseconds,
                    cancellationToken,
                    positionTolerance,
                    completionSequence)
                .ConfigureAwait(false);
            sample = await GetFreshSampleAfterAsync(correctionCompletedAt, cancellationToken)
                .ConfigureAwait(false);
        }

        var finalError = (long)targetPosition - sample.Position;
        if (Math.Abs(finalError) <= positionTolerance)
        {
            return;
        }

        throw new InvalidOperationException(
            $"{label} 闭环修正后仍在目标外，目标 {targetPosition}，" +
            $"当前 {sample.Position}，偏差 {finalError:+0;-0;0} 个计数。");
    }

    private async Task DelayDwellAsync(int dwellMilliseconds, CancellationToken cancellationToken)
    {
        if (dwellMilliseconds <= 0)
        {
            return;
        }

        RaiseStatus($"端点停留 {dwellMilliseconds} ms");
        await Task.Delay(dwellMilliseconds, cancellationToken).ConfigureAwait(false);
    }

    private async Task WaitForFeedbackWindowAsync(
        int milliseconds,
        CancellationToken cancellationToken)
    {
        var timer = Stopwatch.StartNew();
        while (timer.ElapsedMilliseconds < milliseconds)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (Volatile.Read(ref heartbeatDevice) >= 0 ||
                Volatile.Read(ref probeResponseSeen) != 0)
            {
                return;
            }

            var remaining = milliseconds - (int)timer.ElapsedMilliseconds;
            await Task.Delay(Math.Clamp(remaining, 10, 40), cancellationToken)
                .ConfigureAwait(false);
        }
    }

    private async Task<MotorSample> GetFreshSampleAsync(CancellationToken cancellationToken)
    {
        var timeout = Stopwatch.StartNew();
        while (timeout.ElapsedMilliseconds < 2500)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var sample = Volatile.Read(ref latestSample);
            if (sample is not null &&
                DateTimeOffset.Now - sample.ReceivedAt < TimeSpan.FromMilliseconds(700))
            {
                return sample;
            }

            await Task.Delay(20, cancellationToken).ConfigureAwait(false);
        }

        throw new TimeoutException("没有得到新鲜的位置反馈，请检查设备号和位置应答布局。");
    }

    private async Task<MotorSample> GetFreshSampleAfterAsync(
        DateTimeOffset notBefore,
        CancellationToken cancellationToken)
    {
        var timeout = Stopwatch.StartNew();
        while (timeout.ElapsedMilliseconds < 2500)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var sample = Volatile.Read(ref latestSample);
            if (sample is not null &&
                sample.ReceivedAt >= notBefore &&
                DateTimeOffset.Now - sample.ReceivedAt < TimeSpan.FromMilliseconds(700))
            {
                return sample;
            }

            await Task.Delay(20, cancellationToken).ConfigureAwait(false);
        }

        throw new TimeoutException(
            "没有得到目标完成后的新鲜位置反馈，无法执行精确位置修正。");
    }

    private async Task<DateTimeOffset> WaitForTargetAsync(
        int targetPosition,
        int timeoutMilliseconds,
        CancellationToken cancellationToken,
        int? positionToleranceOverride = null,
        long? completionSequenceAtStart = null)
    {
        var positionTolerance = positionToleranceOverride ?? profile.PositionTolerance;
        var timer = Stopwatch.StartNew();
        var stableReads = 0;
        while (timer.ElapsedMilliseconds < timeoutMilliseconds)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (lastMotorError is ushort code)
            {
                throw new InvalidOperationException(
                    $"电机报告错误码 0x{code:X4}，任务已中止。");
            }

            if (completionSequenceAtStart is long sequence &&
                Volatile.Read(ref motionCompletionSequence) != sequence)
            {
                var remainingDeadline = Stopwatch.StartNew();
                while (Volatile.Read(ref latestRemainingDisplacement) != 0 &&
                       remainingDeadline.ElapsedMilliseconds < 250)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    if (lastMotorError is ushort completionError)
                    {
                        throw new InvalidOperationException(
                            $"电机报告错误码 0x{completionError:X4}，任务已中止。");
                    }

                    await Task.Delay(10, cancellationToken).ConfigureAwait(false);
                }

                var completionTicks = Interlocked.Read(
                    ref motionCompletionReceivedAtUtcTicks);
                return completionTicks == 0
                    ? DateTimeOffset.Now
                    : new DateTimeOffset(completionTicks, TimeSpan.Zero);
            }

            var sample = Volatile.Read(ref latestSample);
            if (sample is not null &&
                DateTimeOffset.Now - sample.ReceivedAt < TimeSpan.FromMilliseconds(700) &&
                Math.Abs(sample.Position - (long)targetPosition) <= positionTolerance)
            {
                stableReads++;
                if (stableReads >= Math.Max(1, profile.SettleReads))
                {
                    return sample.ReceivedAt;
                }
            }
            else
            {
                stableReads = 0;
            }

            await Task.Delay(20, cancellationToken).ConfigureAwait(false);
        }

        var latest = Volatile.Read(ref latestSample);
        throw new TimeoutException(
            $"等待到位超时。目标 {targetPosition}，当前 {(latest is null ? "无反馈" : latest.Position.ToString())}，" +
            $"容差 ±{positionTolerance}");
    }

    private async Task SendAcknowledgedAsync(
        CanFrame frame,
        uint expectedOriginalId,
        CancellationToken cancellationToken)
    {
        EnsureConnected();
        var waiter = new AckWaiter(expectedOriginalId);
        lock (stateGate)
        {
            ackWaiters.Add(waiter);
        }

        try
        {
            await transport.SendFrameAsync(frame, cancellationToken).ConfigureAwait(false);
            try
            {
                await waiter.Completion.Task
                    .WaitAsync(
                        TimeSpan.FromMilliseconds(
                            Math.Max(500, Math.Min(profile.MoveTimeoutMilliseconds, 5000))),
                        cancellationToken)
                    .ConfigureAwait(false);
            }
            catch (TimeoutException)
            {
                throw new TimeoutException(
                    $"命令 0x{frame.Id:X3} 等待 0x{MotorProtocol.AckId:X3} ACK 超时。");
            }
        }
        finally
        {
            lock (stateGate)
            {
                ackWaiters.Remove(waiter);
            }
        }
    }

    private async Task PollPositionLoopAsync(CancellationToken cancellationToken)
    {
        while (!cancellationToken.IsCancellationRequested)
        {
            var currentProfile = profile;
            if (transport.IsConnected && currentProfile.QueryDeviceId is >= 0 and <= 255)
            {
                try
                {
                    await transport.SendFrameAsync(
                            MotorProtocol.BuildPositionQuery(currentProfile.QueryDeviceId),
                            cancellationToken)
                        .ConfigureAwait(false);
                }
                catch (OperationCanceledException) when (cancellationToken.IsCancellationRequested)
                {
                    break;
                }
                catch (Exception exception)
                {
                    ErrorRaised?.Invoke(this, $"位置查询发送失败：{exception.Message}");
                }
            }

            try
            {
                await Task.Delay(
                        Math.Clamp(profile.PollIntervalMilliseconds, 20, 5000),
                        cancellationToken)
                    .ConfigureAwait(false);
            }
            catch (OperationCanceledException) when (cancellationToken.IsCancellationRequested)
            {
                break;
            }
        }
    }

    private void StartPolling()
    {
        lock (stateGate)
        {
            if (pollTask is { IsCompleted: false })
            {
                return;
            }

            pollCancellation?.Dispose();
            pollCancellation = new CancellationTokenSource();
            pollTask = Task.Run(
                () => PollPositionLoopAsync(pollCancellation.Token),
                CancellationToken.None);
        }
    }

    private async Task StopPollingAsync()
    {
        CancellationTokenSource? cancellation;
        Task? polling;
        lock (stateGate)
        {
            cancellation = pollCancellation;
            polling = pollTask;
            pollCancellation = null;
            pollTask = null;
        }

        cancellation?.Cancel();
        if (polling is not null)
        {
            try
            {
                await polling.ConfigureAwait(false);
            }
            catch (OperationCanceledException)
            {
            }
        }

        cancellation?.Dispose();
    }

    private void OnFrameReceived(object? sender, CanFrame frame)
    {
        FrameReceived?.Invoke(this, frame);

        if (frame.Id == MotorProtocol.SnResponseId && frame.Data.Length >= 7)
        {
            snResponseWaiter?.TrySetResult(frame.Data.AsSpan(0, 7).ToArray());
        }

        if (profile.DeviceId is >= 0 and <= 255 &&
            frame.Id == checked((uint)(0x0420 + profile.DeviceId)) &&
            frame.Data.Length >= 4)
        {
            var remaining = MotorProtocol.ReadInt32(
                frame.Data.AsSpan(0, 4),
                ByteOrderMode.LittleEndian);
            Volatile.Write(ref latestRemainingDisplacement, remaining);
            RemainingDisplacementReceived?.Invoke(this, remaining);
        }

        if (MotorProtocol.TryDecodeTorqueFeedback(
                frame,
                profile.DeviceId,
                profile.ByteOrder,
                out var torqueValue))
        {
            Volatile.Write(ref latestTorqueValue, (int)torqueValue);
            TorqueFeedbackReceived?.Invoke(this, torqueValue);
        }

        if (profile.DeviceId is >= 0 and <= 255)
        {
            var expectedHeartbeatId = checked((uint)(0x0380 + profile.DeviceId));
            if (frame.Id == expectedHeartbeatId)
            {
                Interlocked.Exchange(ref heartbeatDevice, profile.DeviceId);
            }
        }

        if (profile.QueryDeviceId is >= 0 and <= 255)
        {
            var expectedQueryHeartbeatId = checked((uint)(0x0380 + profile.QueryDeviceId));
            if (frame.Id == expectedQueryHeartbeatId)
            {
                Interlocked.Exchange(ref heartbeatDevice, profile.QueryDeviceId);
            }
        }

        if (frame.Id is >= 0x0380 and < 0x0400)
        {
            Interlocked.Exchange(
                ref heartbeatDevice,
                checked((int)(frame.Id - 0x0380)));
        }

        if (Volatile.Read(ref initializationScanning) != 0 &&
            frame.Id == MotorProtocol.QueryResponseId)
        {
            Interlocked.Exchange(ref probeResponseSeen, 1);
        }

        if (MotorProtocol.TryDetectDeviceId(frame, out var deviceId))
        {
            DeviceDetected?.Invoke(this, deviceId);
        }

        if (MotorProtocol.TryDecodePosition(frame, profile, out var sample, out var reason))
        {
            Volatile.Write(ref latestSample, sample);
            SampleReceived?.Invoke(this, sample);
        }
        else if (frame.Id == MotorProtocol.QueryResponseId)
        {
            ErrorRaised?.Invoke(this, $"位置应答解析失败：{reason}");
        }

        if (MotorProtocol.TryDecodeAck(frame, out var ack))
        {
            CompleteAck(ack);
        }

        if (MotorProtocol.TryDecodeMotorError(frame, out var code, out var description))
        {
            var expectedCompletionId = profile.DeviceId is >= 0 and <= 255
                ? checked((uint)(0x0100 + profile.DeviceId))
                : uint.MaxValue;
            if (code == MotionCompleteNotice && frame.Id == expectedCompletionId)
            {
                Interlocked.Exchange(
                    ref motionCompletionReceivedAtUtcTicks,
                    frame.ReceivedAt.UtcTicks);
                Interlocked.Increment(ref motionCompletionSequence);
                RaiseStatus(
                    $"控制器完成通知 0x{code:X4}（CAN 0x{frame.Id:X3}，" +
                    $"数据 {Convert.ToHexString(frame.Data)}）");
                return;
            }

            lastMotorError = code;
            ErrorRaised?.Invoke(
                this,
                $"电机错误 0x{code:X4}：{description}" +
                $"（CAN 0x{frame.Id:X3}，数据 {Convert.ToHexString(frame.Data)}）");
        }
    }

    private void CompleteAck(AckInfo ack)
    {
        AckWaiter? selected = null;
        lock (stateGate)
        {
            foreach (var waiter in ackWaiters)
            {
                var originalIdAvailable =
                    ack.LittleEndianOriginalId is not null ||
                    ack.BigEndianOriginalId is not null;
                var matches =
                    !originalIdAvailable ||
                    ack.LittleEndianOriginalId == waiter.ExpectedOriginalId ||
                    ack.BigEndianOriginalId == waiter.ExpectedOriginalId;
                if (matches)
                {
                    selected = waiter;
                    break;
                }
            }
        }

        selected?.Completion.TrySetResult(ack);
    }

    private void OnLineReceived(object? sender, string line)
    {
        DiagnosticReceived?.Invoke(this, line);
    }

    private void OnTransportFaulted(object? sender, string message)
    {
        operationCancellation?.Cancel();
        RaiseStatus("CAN 连接故障");
        ErrorRaised?.Invoke(this, message);
    }

    private async Task EnterManualOperationAsync(CancellationToken cancellationToken)
    {
        EnsureControlReady();
        if (!await operationGate.WaitAsync(0, cancellationToken).ConfigureAwait(false))
        {
            throw new InvalidOperationException("已有电机任务正在运行。");
        }
    }

    private void ExitManualOperation()
    {
        operationGate.Release();
    }

    private void TryReleaseWithoutWaiting()
    {
        if (!transport.IsConnected || profile.DeviceId is < 0 or > 255)
        {
            return;
        }

        _ = Task.Run(async () =>
        {
            try
            {
                await transport.SendFrameAsync(
                        MotorProtocol.BuildEnable(profile.DeviceId, false),
                        CancellationToken.None)
                    .ConfigureAwait(false);
            }
            catch
            {
            }
        });
    }

    private void EnsureConnected()
    {
        if (!transport.IsConnected)
        {
            throw new InvalidOperationException("CANable2 尚未连接。");
        }
    }

    private void EnsureControlReady()
    {
        EnsureConnected();
        ValidateMotionProfile();
    }

    private void ValidateMotionProfile()
    {
        if (profile.DeviceId is < 0 or > 255)
        {
            throw new InvalidOperationException("设备号必须在 0～255 之间。");
        }

        if (profile.QueryDeviceId is < 0 or > 255)
        {
            throw new InvalidOperationException("查询设备号必须在 0～255 之间。");
        }

        if (profile.CountsPerTurn == 0)
        {
            throw new InvalidOperationException("请先填写电机轴一圈对应的位置计数。");
        }

        if (profile.PositionTolerance < 0 || profile.SettleReads < 1)
        {
            throw new InvalidOperationException("到位容差或稳定次数无效。");
        }
    }

    private int AngleToCounts(double angleDegrees)
    {
        var raw = Math.Round(
            profile.CountsPerTurn * angleDegrees / 360.0,
            MidpointRounding.AwayFromZero);
        if (raw <= 0 || raw > int.MaxValue)
        {
            throw new ArgumentOutOfRangeException(
                nameof(angleDegrees),
                "设定角度换算后的位置超出协议 s32 范围。");
        }

        return checked((int)raw);
    }

    private int AngleToSignedCounts(double angleDegrees)
    {
        var raw = Math.Round(
            profile.CountsPerTurn * angleDegrees / 360.0,
            MidpointRounding.AwayFromZero);
        if (!double.IsFinite(raw) || raw < int.MinValue || raw > int.MaxValue)
        {
            throw new ArgumentOutOfRangeException(
                nameof(angleDegrees),
                "参考角度换算后的位置超出协议 s32 范围。");
        }

        return checked((int)raw);
    }

    private void RaiseStatus(string status)
    {
        StatusChanged?.Invoke(this, status);
    }

    private sealed class AckWaiter(uint expectedOriginalId)
    {
        public uint ExpectedOriginalId { get; } = expectedOriginalId;
        public TaskCompletionSource<AckInfo> Completion { get; } =
            new(TaskCreationOptions.RunContinuationsAsynchronously);
    }
}
