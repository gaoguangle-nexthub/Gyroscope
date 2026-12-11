using System.Buffers.Binary;
using System.Diagnostics;
using System.Globalization;
using System.IO.Ports;
using System.Text.Json;
using MotorControlHMI.Models;
using MotorControlHMI.Protocol;
using MotorControlHMI.Services;

namespace MotorControlHMI.UI;

internal sealed class MultiMotorWorkbenchForm : Form
{
    private const int PositionTolerance = 10;
    private const int QuickTaskMovingArmPositionTolerance = 30;
    private const int AxisEnableReconnectAttempts = 5;
    private const int AxisEnablePositionQueryAttempts = 3;
    private const int AxisConfigurationRecoveryAttempts = 3;
    private const double ConveyorDistanceToleranceMm = 1.0;
    private const double ConveyorFastApproachReserveMm = 20.0;
    private const uint ConveyorSlowSpeedProtocol = 200;
    private const uint ConveyorSlowAccelerationProtocol = 500;
    private const int ScanIdStart = 1;
    private const int ScanIdEnd = 5;
    private const int MotorCount = 5;
    private const int ActuatorMappingVersion = 4;
    private const int RightConveyorDeviceId =
        ActuatorRoleBindings.RightConveyorRole;
    private const int MovingArmDeviceId =
        ActuatorRoleBindings.MovingArmRole;
    private const int LeftConveyorDeviceId =
        ActuatorRoleBindings.LeftConveyorRole;
    private const int GripperDeviceId =
        ActuatorRoleBindings.GripperRole;
    private const int RotatingArmDeviceId =
        ActuatorRoleBindings.RotatingArmRole;
    private const int TofFrontBackDeviceId = 25;
    private const int TofLeftDeviceId = 26;
    // 快捷任务钩爪伸出/收回目标行程为 85 mm。
    private const double GripperTravelCm = 8.5;
    private const double GripperPartialRetractTravelCm =
        GripperMotion.PartialRetractTravelMillimeters / 10.0;
    private const double PickupFrontDistanceMm = 100.0;
    private const double PickupLeftStopDistanceMm = 35.0;
    private const double ReversePickupReturnDistanceMm = 520.0;
    private const double DeliveryLeftTargetDistanceMm = 200.0;
    private const double DeliveryTofStopMarginMm = 60.0;
    private const uint DeliveryConveyorSpeedProtocol = 1000;
    private const double DeliveryRotatingArmRelativeAngleDegrees = 90.0;
    private const double QuickTaskGripperPreExtendCm = 4.0;
    private const double DeviceInitializationMovingArmDistanceCm = -100.0;
    private const double DeviceInitializationRotatingArmAngleDegrees = -370.0;
    private const double DeviceInitializationGripperDistanceCm = -100.0;
    private const uint DeviceInitializationMovingArmSpeedProtocol = 5000;
    private const uint DeviceInitializationMovingArmAccelerationProtocol = 3000;
    private const uint DeviceInitializationRotatingArmSpeedProtocol = 600000;
    private const uint DeviceInitializationRotatingArmAccelerationProtocol = 200000;
    private const uint DeviceInitializationGripperSpeedProtocol = 240000;
    private const uint DeviceInitializationGripperAccelerationProtocol = 100000;
    private static readonly TimeSpan
        DeviceInitializationPositionStableDuration =
            TimeSpan.FromMilliseconds(200);
    private static readonly TimeSpan DeviceInitializationTorqueLookback =
        TimeSpan.FromMilliseconds(500);
    private static readonly TimeSpan
        DeviceInitializationNoTorqueFallbackDuration =
            TimeSpan.FromMilliseconds(350);
    private static readonly TimeSpan
        DeviceInitializationMinimumDetectionDelay =
            TimeSpan.FromMilliseconds(500);
    private const int DeviceInitializationReleaseSettleMilliseconds = 250;
    private const int AxisEnableSettleMilliseconds = 200;
    private const short DeviceInitializationMovingArmTorqueThreshold = 4;
    private const short DeviceInitializationOtherTorqueThreshold = 3;
    private const int SingleAxisTestDeviceId = 1;
    private const double SingleAxisTestDistanceMm = 100.0;
    private const int SingleAxisTestTargetTenths =
        (int)(SingleAxisTestDistanceMm * 10.0);
    private const int CommandGapMilliseconds = 10;
    private const int ShortCommandGapMilliseconds = 5;
    private const int MotionPollMilliseconds = 10;
    private const int PositionQueryPollMilliseconds = 5;
    private const int PositionQueryTimeoutMilliseconds = 180;
    private const int PositionQueryRecoveryAttempts = 3;
    private const int PositionQueryRecoveryDelayMilliseconds = 120;
    private const int PositionFeedbackLossLimit = 3;
    private const int TofResponsePollMilliseconds = 5;
    private const int TofResponseTimeoutMilliseconds = 40;
    private const uint ManualGripperSpeedMultiplier = 2;
    private const uint ManualGripperAccelerationMultiplier = 5;
    private const uint ManualRotationSpeedMultiplier = 10;
    private const uint ManualRotationAccelerationMultiplier = 10;
    private const uint QuickTaskGripperSpeedMultiplier = 12;
    private const uint QuickTaskGripperAccelerationMultiplier = 5;
    private const uint QuickTaskRotationSpeedMultiplier = 30;
    private const uint QuickTaskRotationAccelerationMultiplier = 10;
    private const uint QuickTaskBaseSpeedProtocol = 20000;
    private const uint QuickTaskBaseAccelerationProtocol = 20000;
    private const uint QuickTaskConveyorSpeedProtocol = 2000;
    private const uint QuickTaskConveyorAccelerationProtocol = 5000;
    private const uint ArmFollowConveyorSpeedMultiplier = 2;
    private const uint ArmFollowConveyorAccelerationMultiplier = 2;
    private const double ArmFollowConveyorMaximumTravelMm = 3000.0;
    private const int ArmFollowConveyorMaximumDurationMilliseconds =
        15000;
    private const int ConveyorStopPositionTolerance = 3;
    private const int ConveyorStopPollMilliseconds = 50;
    private static readonly TimeSpan ConveyorStopStableDuration =
        TimeSpan.FromMilliseconds(300);
    private static readonly TimeSpan ConveyorStopConfirmationTimeout =
        TimeSpan.FromMilliseconds(1500);
    private static readonly TimeSpan GripperPhysicalStopStableDuration =
        TimeSpan.FromMilliseconds(600);
    private const string GripperExtendedState = "伸出";
    private const string GripperPreExtendedState = "伸出4cm";
    private const string GripperRetractedState = "收回";
    private const string GripperPartialRetractedState = "收回45°";
    private const string GripperFaultState = "位置异常";
    private const string DefaultDistanceText = "10";
    private const string DefaultSpeedText = "2";
    private const string DefaultAccelerationText = "2";
    private const string DefaultConveyorSpeedText = "0.2";
    private const string DefaultConveyorAccelerationText = "0.5";
    private const string DefaultWheelDiameterText = "20";
    private const string DefaultCountsPerTurnText = "2372";
    private const string DefaultTofRoiStartText = "0x11";
    private const string DefaultTofRoiEndText = "0x22";
    private const string DefaultTofLightThresholdText = "0xFF";
    private const string DefaultTofRotationText = "0x00";
    private const string DefaultTofModeText = "0x05";
    private const string DefaultTofFrontBackDeviceIdText = "25";
    private const string DefaultTofLeftDeviceIdText = "26";
    private static readonly string[] AxisRoleNames =
    [
        "传送带",
        "移动机械臂",
        "传送带",
        "旋转机械臂",
        "钩爪"
    ];
    private static readonly int[] MotorCardDisplayOrder =
        [2, 4, 5, 1];

    private readonly SlcanTransport transport = new();
    private readonly CancellationTokenSource lifetimeCancellation = new();
    private readonly List<CanFrame> frames = new();
    private readonly object framesGate = new();
    private readonly Dictionary<string, int> serialNumberToDevice = new(
        StringComparer.OrdinalIgnoreCase);
    private readonly Dictionary<int, string> serialNumberByRole = new();
    private readonly Dictionary<int, double> countsPerMillimeterByDevice = new();
    private readonly string settingsPath;
    private readonly string runLogPath;
    private readonly object runLogGate = new();
    private bool initialized;

    private readonly ComboBox portCombo = Theme.ComboBox();
    private readonly ComboBox bitrateCombo = Theme.ComboBox();
    private readonly FlatButton refreshButton = new("刷新串口");
    private readonly FlatButton connectButton = new("连接 CAN", primary: true);
    private readonly FlatButton scanButton = new("刷新固定电机");
    private readonly Label connectionState = Theme.Label("未连接", 10.5F, Theme.Muted, FontStyle.Bold);
    private readonly Label workState = Theme.Label(
        "连接后先扫描，不会自动发送运动目标。",
        11F,
        Theme.Muted);

    private readonly ListView serialNumberList = CreateListView();
    private readonly ListView deviceList = CreateListView();
    private readonly MotorSlotCard[] motorCards = Enumerable.Range(1, MotorCount)
        .Select(slot => new MotorSlotCard(slot, AxisRoleNames[slot - 1]))
        .ToArray();
    private readonly Label selectedSerialNumber = Theme.Label("未选择 SN", 11F, Theme.Text);
    private readonly Label selectedMotorTitle = Theme.Label(
        "传送带",
        14F,
        Theme.Text,
        FontStyle.Bold);
    private readonly NumericUpDown targetDeviceId = Theme.NumberBox(1, 1, 255);
    private readonly ComboBox actuatorRoleCombo = Theme.ComboBox();
    private readonly NumericUpDown torqueLevel = Theme.NumberBox(1, 1, 15);
    private readonly TextBox wheelDiameterMm = Theme.TextBox("75.5");
    private readonly CheckBox directionBit = new()
    {
        Text = "方向位 bit7 = 1",
        Checked = true,
        AutoSize = true,
        ForeColor = Theme.Text,
        Font = Theme.Ui(9F)
    };
    private readonly TextBox distanceMm = Theme.TextBox("10");
    private readonly ComboBox clawMotionState = Theme.ComboBox();
    private readonly Label motionActionValue = Theme.Label(
        "距离",
        11F,
        Theme.Text,
        FontStyle.Bold);
    private readonly TextBox countsPerTurn = Theme.TextBox("2372");
    private readonly Label motionValueTitle = Theme.Label("目标距离(cm)", 10F, Theme.Muted);
    private readonly TextBox speedMetersPerSecond = Theme.TextBox("0.02");
    private readonly TextBox accelerationMetersPerSecond2 = Theme.TextBox("0.05");
    private readonly Label conveyorSpeedTitle = Theme.Label(
        "速度 (m/s)",
        10F,
        Theme.Muted);
    private readonly TextBox conveyorSpeedMetersPerSecond = Theme.TextBox("0.2");
    private readonly Label conveyorAccelerationTitle = Theme.Label(
        "加速度 (m/s²)",
        10F,
        Theme.Muted);
    private readonly TextBox conveyorAccelerationMetersPerSecond2 = Theme.TextBox("0.5");
    private readonly FlatButton bindButton = new("绑定选中 SN");
    private readonly FlatButton autoBindButton =
        new("按已保存角色重新绑定");
    private readonly FlatButton initializeMotorsButton = new("初始化电机", primary: true);
    private readonly FlatButton moveSelectedButton = new("运动选中电机");
    private readonly FlatButton singleAxisJogButton = new(
        "固定测试电机1 · 100 mm");
    private readonly FlatButton zeroPositionsButton = new("初始化位置");
    private readonly FlatButton deviceInitializationButton =
        new("装置初始化", primary: true);
    private readonly FlatButton takeGoodsButton = new("快捷任务 · 正向取货", primary: true);
    private readonly FlatButton deliverGoodsButton = new("快捷任务 · 正向送货", primary: true);
    private readonly FlatButton reverseTakeGoodsButton = new("快捷任务 · 反向取货")
    {
        Danger = true
    };
    private readonly FlatButton reverseDeliverGoodsButton = new("快捷任务 · 反向送货")
    {
        Danger = true
    };
    private readonly FlatButton stopAllButton = new("停止并释放", primary: false)
    {
        Danger = true
    };

    private readonly TextBox tofRoiStart = Theme.TextBox("0x11");
    private readonly TextBox tofRoiEnd = Theme.TextBox("0x22");
    private readonly TextBox tofLightThreshold = Theme.TextBox("0xFF");
    private readonly TextBox tofRotation = Theme.TextBox("0x00");
    private readonly TextBox tofMode = Theme.TextBox("0x05");
    private readonly TextBox tofFrontBackDeviceIdBox = Theme.TextBox("25");
    private readonly TextBox tofLeftDeviceIdBox = Theme.TextBox("26");
    private readonly Label tofStateValue = Theme.Label(
        "前后 / 左侧 TOF · 未开始",
        10.5F,
        Theme.Muted,
        FontStyle.Bold);
    private readonly DualDistanceTrendChart distanceChart = new();
    private readonly FlatButton clearChartButton = new("清空曲线");
    private readonly Label metricMotorValue = Theme.Label(
        "0/5 在线",
        18F,
        Theme.Muted);
    private readonly Label metricTofAValue = Theme.Label(
        "—",
        22F,
        Theme.Muted,
        FontStyle.Bold);
    private readonly Label metricTofBValue = Theme.Label(
        "—",
        22F,
        Theme.Muted,
        FontStyle.Bold);
    private readonly Label metricSelectedMotorValue = Theme.Label(
        "传送带 / 0x01 + 0x02",
        18F,
        Theme.Text);
    private readonly FlatButton startTofButton = new("开始测距", primary: true);
    private readonly FlatButton stopTofButton = new("关闭测距");
    private readonly FlatButton resetTofButton = new("复位 TOF")
    {
        Danger = true
    };
    private readonly object tofGate = new();
    private readonly Dictionary<int, Tof8Measurement> latestTofByDevice = new();
    private readonly Dictionary<int, Tof8Measurement> latestValidTofByDevice = new();
    private readonly Dictionary<long, DateTimeOffset> expectedTofStatusChannels = new();
    private readonly Dictionary<int, DateTimeOffset> lastTofReportLogAtByDevice = new();
    private double? movingArmTofOriginMm;
    private double? movingArmTofNetMm;
    private double? conveyorTofOriginMm;
    private double? conveyorTofNetMm;
    private int tofFrontBackDeviceId = TofFrontBackDeviceId;
    private int tofLeftDeviceId = TofLeftDeviceId;
    private CancellationTokenSource? tofPollingCancellation;

    private CancellationTokenSource? operationCancellation;
    private bool busy;
    private bool scanning;
    private bool axisReconnectInProgress;
    private bool axisRecoveryInProgress;
    private bool initialPositionPreset;
    private int? movingArmPickupEncoderPosition;
    private int? movingArmReversePickupEncoderPosition;
    private bool allowClose;
    private int selectedSlot = 1;
    private string gripperState = GripperRetractedState;
    private TableLayoutPanel? contentRoot;
    private Panel? contentScrollHost;
    private TableLayoutPanel? motionSectionTable;
    private TableLayoutPanel? motionParameters;

    public MultiMotorWorkbenchForm()
    {
        settingsPath = Path.Combine(
            Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData),
            "MotorControlHMI",
            "flybox-workbench-v1.json");
        runLogPath = Path.Combine(
            AppContext.BaseDirectory,
            $"flybox-run-{DateTime.Now:yyyyMMdd-HHmmss}.log");
        Text = "FlyBox 飞箱调试上位机 · CAN / TOF8";
        StartPosition = FormStartPosition.CenterParent;
        MinimumSize = new Size(980, 620);
        Size = new Size(1540, 920);
        WindowState = FormWindowState.Maximized;
        BackColor = Theme.Ground;
        ForeColor = Theme.Text;
        Font = Theme.Ui(9F);
        AutoScaleMode = AutoScaleMode.Dpi;
        DoubleBuffered = true;

        transport.FrameReceived += OnFrameReceived;
        transport.LineReceived += OnLineReceived;
        transport.Faulted += OnTransportFaulted;

        ConfigureTypography();
        BuildLayout();
        ConfigureLists();
        LoadParameters();
        RefreshMotorCards();
        BindParameterPersistence();
        AddLog($"运行日志：{runLogPath}");
        UpdateControlState();

        Shown += (_, _) =>
        {
            RefreshPorts();
            WindowState = FormWindowState.Maximized;
            BeginInvoke(FitContentRoot);
        };
        FormClosing += OnFormClosing;
        FormClosed += (_, _) =>
        {
            SaveParameters();
            lifetimeCancellation.Cancel();
            lifetimeCancellation.Dispose();
        };
    }

    private void BuildLayout()
    {
        var root = new TableLayoutPanel
        {
            Dock = DockStyle.Top,
            BackColor = Theme.Ground,
            Padding = new Padding(24, 14, 24, 12),
            ColumnCount = 1,
            RowCount = 4,
            Margin = Padding.Empty,
            MinimumSize = new Size(980, 1450),
            Anchor = AnchorStyles.Top | AnchorStyles.Left | AnchorStyles.Right
        };
        root.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100F));
        root.RowStyles.Add(new RowStyle(SizeType.Absolute, 142F));
        root.RowStyles.Add(new RowStyle(SizeType.Absolute, 142F));
        root.RowStyles.Add(new RowStyle(SizeType.Percent, 100F));
        root.RowStyles.Add(new RowStyle(SizeType.Absolute, 38F));
        root.Controls.Add(BuildHeader(), 0, 0);
        root.Controls.Add(BuildMetricBand(), 0, 1);
        root.Controls.Add(BuildBody(), 0, 2);
        root.Controls.Add(workState, 0, 3);

        var scrollHost = new Panel
        {
            Dock = DockStyle.Fill,
            AutoScroll = true,
            BackColor = Theme.Ground,
            Margin = Padding.Empty,
            Padding = Padding.Empty
        };
        scrollHost.Controls.Add(root);
        contentRoot = root;
        contentScrollHost = scrollHost;
        scrollHost.Resize += (_, _) =>
        {
            if (IsHandleCreated)
            {
                BeginInvoke(FitContentRoot);
            }
        };
        Controls.Add(scrollHost);
        FitContentRoot();
    }

    private void FitContentRoot()
    {
        if (contentRoot is null || contentScrollHost is null)
        {
            return;
        }

        var width = Math.Max(
            980,
            contentScrollHost.ClientSize.Width -
            (contentScrollHost.VerticalScroll.Visible
                ? SystemInformation.VerticalScrollBarWidth
                : 0));
        contentRoot.Width = width;
        contentRoot.Height = Math.Max(1450, contentScrollHost.ClientSize.Height);
    }

    private void ConfigureTypography()
    {
        portCombo.Font = Theme.Ui(10.5F);
        bitrateCombo.Font = Theme.Ui(10.5F);
        foreach (var box in new[]
                 {
                     targetDeviceId,
                     torqueLevel
                 })
        {
            box.Font = Theme.Numeric(10.5F, FontStyle.Bold);
        }
        actuatorRoleCombo.Font = Theme.Ui(10.5F, FontStyle.Bold);

        foreach (var box in new[]
                 {
                     wheelDiameterMm,
                     distanceMm,
                     countsPerTurn,
                     speedMetersPerSecond,
                     accelerationMetersPerSecond2,
                     conveyorSpeedMetersPerSecond,
                     conveyorAccelerationMetersPerSecond2,
                     tofRoiStart,
                     tofRoiEnd,
                     tofLightThreshold,
                     tofRotation,
                     tofMode,
                     tofFrontBackDeviceIdBox,
                     tofLeftDeviceIdBox
                 })
        {
            box.Font = Theme.Numeric(11F);
        }

        directionBit.Font = Theme.Ui(11F);
        tofFrontBackDeviceIdBox.ReadOnly = true;
        tofLeftDeviceIdBox.ReadOnly = true;
        selectedSerialNumber.Font = Theme.Ui(11.5F, FontStyle.Bold);
        selectedSerialNumber.ForeColor = Theme.Text;
        selectedMotorTitle.Font = Theme.Ui(16F, FontStyle.Bold);
        foreach (var button in new[]
                 {
                     refreshButton,
                     connectButton,
                     scanButton,
                     bindButton,
                     autoBindButton,
                     initializeMotorsButton,
                     moveSelectedButton,
                     singleAxisJogButton,
                     zeroPositionsButton,
                     deviceInitializationButton,
                     takeGoodsButton,
                     reverseTakeGoodsButton,
                     deliverGoodsButton,
                     reverseDeliverGoodsButton,
                     stopAllButton,
                     startTofButton,
                     stopTofButton,
                     resetTofButton
                 })
        {
            button.Font = Theme.Ui(10.5F, FontStyle.Bold);
        }

        UpdateMotionMode();
    }

    private Control BuildHeader()
    {
        var header = new TableLayoutPanel
        {
            Dock = DockStyle.Fill,
            ColumnCount = 2,
            RowCount = 1,
            Margin = Padding.Empty,
            BackColor = Theme.Ground
        };
        header.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 45F));
        header.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 55F));

        var identity = new TableLayoutPanel
        {
            Dock = DockStyle.Fill,
            ColumnCount = 1,
            RowCount = 3,
            Margin = Padding.Empty
        };
        identity.Padding = new Padding(2, 4, 0, 0);
        identity.RowStyles.Add(new RowStyle(SizeType.Absolute, 70F));
        identity.RowStyles.Add(new RowStyle(SizeType.Absolute, 32F));
        identity.RowStyles.Add(new RowStyle(SizeType.Absolute, 36F));
        identity.Controls.Add(
            Theme.Label("FlyBox 飞箱调试台", 25F, Theme.Text, FontStyle.Bold),
            0,
            0);
        identity.Controls.Add(
            Theme.Label(
                "TOF8 测距 · 固定设备号电机 · 移动 / 旋转机械臂 · 传送带 · 钩爪",
                11F,
                Theme.Muted),
            0,
            1);
        identity.Controls.Add(connectionState, 0, 2);

        var tools = new TableLayoutPanel
        {
            Dock = DockStyle.Fill,
            ColumnCount = 10,
            RowCount = 1,
            Padding = new Padding(0, 30, 0, 30),
            Margin = Padding.Empty
        };
        tools.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100F));
        tools.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 140F));
        tools.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 8F));
        tools.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 132F));
        tools.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 8F));
        tools.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 112F));
        tools.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 8F));
        tools.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 168F));
        tools.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 18F));
        tools.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 140F));
        foreach (var bitrate in CanBitrateOption.All)
        {
            bitrateCombo.Items.Add(bitrate);
        }

        bitrateCombo.DisplayMember = nameof(CanBitrateOption.Name);
        bitrateCombo.SelectedIndex = 0;
        tools.Controls.Add(portCombo, 1, 0);
        tools.Controls.Add(bitrateCombo, 3, 0);
        tools.Controls.Add(refreshButton, 5, 0);
        tools.Controls.Add(scanButton, 7, 0);
        tools.Controls.Add(connectButton, 9, 0);

        refreshButton.Click += (_, _) => RefreshPorts();
        connectButton.Click += async (_, _) => await ToggleConnectionAsync();
        scanButton.Click += async (_, _) => await ScanAllAsync();

        header.Controls.Add(identity, 0, 0);
        header.Controls.Add(tools, 1, 0);
        return header;
    }

    private Control BuildMetricBand()
    {
        var card = new CardPanel
        {
            Dock = DockStyle.Fill,
            Margin = new Padding(0, 0, 0, 10),
            Padding = new Padding(20, 10, 20, 10)
        };
        var grid = new TableLayoutPanel
        {
            Dock = DockStyle.Fill,
            ColumnCount = 4,
            RowCount = 1,
            Margin = Padding.Empty,
            Padding = Padding.Empty,
            BackColor = Theme.Surface
        };
        grid.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 28F));
        grid.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 28F));
        grid.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 22F));
        grid.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 22F));
        grid.Controls.Add(
            MetricCell("TOF · 前后距离", metricTofAValue, "实时测量"),
            0,
            0);
        grid.Controls.Add(
            MetricCell("TOF · 左侧距离", metricTofBValue, "实时测量"),
            1,
            0);
        grid.Controls.Add(
            MetricCell("电机在线", metricMotorValue, "固定设备号 1～5"),
            2,
            0);
        grid.Controls.Add(
            MetricCell("当前执行器", metricSelectedMotorValue, "单击上方卡片切换"),
            3,
            0);
        card.Controls.Add(grid);
        clearChartButton.Click += (_, _) => distanceChart.Clear();
        return card;
    }

    private static Control MetricCell(
        string title,
        Label value,
        string detail)
    {
        var cell = new TableLayoutPanel
        {
            Dock = DockStyle.Fill,
            ColumnCount = 1,
            RowCount = 3,
            Margin = new Padding(12, 0, 12, 0),
            Padding = Padding.Empty,
            BackColor = Theme.Surface
        };
        cell.RowStyles.Add(new RowStyle(SizeType.Absolute, 24F));
        cell.RowStyles.Add(new RowStyle(SizeType.Percent, 100F));
        cell.RowStyles.Add(new RowStyle(SizeType.Absolute, 22F));
        cell.Controls.Add(Theme.Label(title, 10F, Theme.Muted), 0, 0);
        value.Dock = DockStyle.Fill;
        value.Margin = Padding.Empty;
        cell.Controls.Add(value, 0, 1);
        cell.Controls.Add(Theme.Label(detail, 9F, Theme.Faint), 0, 2);
        return cell;
    }

    private Control BuildMotorStrip()
    {
        var strip = new TableLayoutPanel
        {
            Dock = DockStyle.Fill,
            ColumnCount = MotorCardDisplayOrder.Length,
            RowCount = 1,
            Margin = new Padding(0, 0, 0, 14),
            Padding = Padding.Empty,
            BackColor = Theme.Ground
        };
        for (var index = 0; index < MotorCardDisplayOrder.Length; index++)
        {
            strip.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 25F));
            var card = motorCards[MotorCardDisplayOrder[index] - 1];
            card.Selected = card.SlotNumber == selectedSlot;
            card.Click += (_, _) => SelectMotorSlot(card.SlotNumber);
            strip.Controls.Add(card, index, 0);
        }

        return strip;
    }

    private Control BuildBody()
    {
        var body = new TableLayoutPanel
        {
            Dock = DockStyle.Fill,
            ColumnCount = 2,
            RowCount = 1,
            Margin = Padding.Empty,
            BackColor = Theme.Ground
        };
        body.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 286F));
        body.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100F));
        body.Controls.Add(BuildBindingPanel(), 0, 0);
        body.Controls.Add(BuildRightColumn(), 1, 0);
        return body;
    }

    private Control BuildBindingPanel()
    {
        var card = new CardPanel
        {
            Dock = DockStyle.Fill,
            Margin = new Padding(0, 0, 10, 0),
            Padding = new Padding(16)
        };
        var table = new TableLayoutPanel
        {
            Dock = DockStyle.Fill,
            ColumnCount = 1,
            RowCount = 4,
            Margin = Padding.Empty
        };
        table.RowStyles.Add(new RowStyle(SizeType.Absolute, 46F));
        table.RowStyles.Add(new RowStyle(SizeType.Absolute, 44F));
        table.RowStyles.Add(new RowStyle(SizeType.Absolute, 286F));
        table.RowStyles.Add(new RowStyle(SizeType.Percent, 100F));
        table.Controls.Add(
            Theme.Label("SN 与机械角色", 16F, Theme.Text, FontStyle.Bold),
            0,
            0);
        table.Controls.Add(
            Theme.Label(
                "SN 固定机械角色；CAN 设备号仅用于通信",
                10F,
                Theme.Muted),
            0,
            1);

        var fields = new TableLayoutPanel
        {
            Dock = DockStyle.Fill,
            ColumnCount = 2,
            RowCount = 5,
            Margin = new Padding(0, 6, 0, 0)
        };
        fields.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 114F));
        fields.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100F));
        for (var index = 0; index < 4; index++)
        {
            fields.RowStyles.Add(new RowStyle(SizeType.Absolute, 52F));
        }
        fields.RowStyles.Add(new RowStyle(SizeType.Absolute, 46F));
        AddField(fields, 0, "力矩等级", torqueLevel);
        AddField(fields, 1, "轮径 mm", wheelDiameterMm);
        AddField(fields, 2, "速度", speedMetersPerSecond);
        AddField(fields, 3, "加速度", accelerationMetersPerSecond2);
        fields.Controls.Add(directionBit, 1, 4);
        table.Controls.Add(fields, 0, 2);

        var bindings = new TableLayoutPanel
        {
            Dock = DockStyle.Fill,
            ColumnCount = 2,
            RowCount = 5,
            Margin = new Padding(0, 8, 0, 0)
        };
        bindings.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 82F));
        bindings.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100F));
        bindings.RowStyles.Add(new RowStyle(SizeType.Absolute, 32F));
        bindings.RowStyles.Add(new RowStyle(SizeType.Absolute, 38F));
        bindings.RowStyles.Add(new RowStyle(SizeType.Absolute, 28F));
        bindings.RowStyles.Add(new RowStyle(SizeType.Percent, 100F));
        bindings.RowStyles.Add(new RowStyle(SizeType.Absolute, 76F));

        bindings.Controls.Add(
            Theme.Label("SN 绑定", 12F, Theme.Text, FontStyle.Bold),
            0,
            0);
        bindings.SetColumnSpan(
            bindings.GetControlFromPosition(0, 0)!,
            2);
        bindings.Controls.Add(
            Theme.Label("机械角色", 10F, Theme.Muted),
            0,
            1);
        actuatorRoleCombo.Dock = DockStyle.Fill;
        actuatorRoleCombo.Items.AddRange(ActuatorRoleBindings.RoleNames);
        bindings.Controls.Add(actuatorRoleCombo, 1, 1);
        selectedSerialNumber.Text = "未选择 SN";
        selectedSerialNumber.Font = Theme.Numeric(9.5F);
        selectedSerialNumber.Margin = Padding.Empty;
        bindings.Controls.Add(selectedSerialNumber, 0, 2);
        bindings.SetColumnSpan(selectedSerialNumber, 2);
        bindings.Controls.Add(serialNumberList, 0, 3);
        bindings.SetColumnSpan(serialNumberList, 2);

        var bindingActions = new TableLayoutPanel
        {
            Dock = DockStyle.Top,
            Height = 68,
            ColumnCount = 1,
            RowCount = 2,
            Margin = new Padding(0, 6, 0, 0)
        };
        bindingActions.RowStyles.Add(new RowStyle(SizeType.Percent, 50F));
        bindingActions.RowStyles.Add(new RowStyle(SizeType.Percent, 50F));
        bindButton.Text = "绑定选中 SN 到角色";
        autoBindButton.Text = "按已保存角色重新绑定";
        bindingActions.Controls.Add(bindButton, 0, 0);
        bindingActions.Controls.Add(autoBindButton, 0, 1);
        bindings.Controls.Add(bindingActions, 0, 4);
        bindings.SetColumnSpan(bindingActions, 2);
        table.Controls.Add(bindings, 0, 3);

        card.Controls.Add(table);
        return card;
    }

    private Control BuildRightColumn()
    {
        bindButton.Click += async (_, _) => await BindSelectedAsync();
        autoBindButton.Click += async (_, _) => await AutoBindAllAsync();
        moveSelectedButton.Click += async (_, _) => await MoveSelectedAsync();
        singleAxisJogButton.Click += async (_, _) =>
            await TestFixedMotor1DistanceAsync();
        initializeMotorsButton.Click += async (_, _) => await InitializeMotorsAsync();
        zeroPositionsButton.Click += async (_, _) => await ZeroPositionsAsync();
        deviceInitializationButton.Click += async (_, _) =>
            await InitializeDevicePositionAsync();
        takeGoodsButton.Click += async (_, _) =>
            await TakeGoodsAsync(QuickTaskDirection.Forward);
        reverseTakeGoodsButton.Click += async (_, _) =>
            await TakeGoodsAsync(QuickTaskDirection.Reverse);
        deliverGoodsButton.Click += async (_, _) =>
            await DeliverGoodsAsync(QuickTaskDirection.Forward);
        reverseDeliverGoodsButton.Click += async (_, _) =>
            await DeliverGoodsAsync(QuickTaskDirection.Reverse);
        stopAllButton.Click += async (_, _) => await StopAllAsync();
        serialNumberList.SelectedIndexChanged += (_, _) => OnSerialSelectionChanged();
        deviceList.SelectedIndexChanged += (_, _) => OnDeviceSelectionChanged();
        startTofButton.Click += async (_, _) => await StartTofMeasurementAsync();
        stopTofButton.Click += async (_, _) =>
            await RunTofOperationAsync(
                "关闭 TOF8 连续测距",
                token => SetTofContinuousAsync(false, token));
        resetTofButton.Click += async (_, _) => await ResetTofAsync();

        var root = new TableLayoutPanel
        {
            Dock = DockStyle.Fill,
            ColumnCount = 1,
            RowCount = 2,
            Margin = Padding.Empty
        };
        root.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100F));
        root.RowStyles.Add(new RowStyle(SizeType.Absolute, 244F));
        root.RowStyles.Add(new RowStyle(SizeType.Percent, 100F));
        root.Controls.Add(BuildMotorStrip(), 0, 0);
        root.Controls.Add(BuildMonitorWorkspace(), 0, 1);
        return root;
    }

    private Control BuildMonitorWorkspace()
    {
        var workspace = new TableLayoutPanel
        {
            Dock = DockStyle.Fill,
            ColumnCount = 2,
            RowCount = 1,
            Margin = Padding.Empty
        };
        workspace.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100F));
        workspace.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 360F));
        workspace.Controls.Add(BuildChartCard(), 0, 0);

        var controls = new TableLayoutPanel
        {
            Dock = DockStyle.Fill,
            ColumnCount = 1,
            RowCount = 2,
            Margin = new Padding(10, 0, 0, 0)
        };
        controls.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100F));
        controls.RowStyles.Add(new RowStyle(SizeType.Absolute, 218F));
        controls.RowStyles.Add(new RowStyle(SizeType.Percent, 100F));
        controls.Controls.Add(BuildTofPanel(), 0, 0);
        controls.Controls.Add(BuildMotionAndActions(), 0, 1);
        workspace.Controls.Add(controls, 1, 0);
        return workspace;
    }

    private Control BuildChartCard()
    {
        var card = new CardPanel
        {
            Dock = DockStyle.Fill,
            Margin = Padding.Empty,
            Padding = new Padding(18)
        };
        var table = new TableLayoutPanel
        {
            Dock = DockStyle.Fill,
            ColumnCount = 2,
            RowCount = 2,
            Margin = Padding.Empty
        };
        table.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100F));
        table.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 102F));
        table.RowStyles.Add(new RowStyle(SizeType.Absolute, 42F));
        table.RowStyles.Add(new RowStyle(SizeType.Percent, 100F));

        var heading = new TableLayoutPanel
        {
            Dock = DockStyle.Fill,
            ColumnCount = 1,
            RowCount = 1,
            Margin = Padding.Empty
        };
        heading.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100F));
        heading.Controls.Add(
            Theme.Label("实时测距曲线 · 60 秒", 14F, Theme.Text, FontStyle.Bold),
            0,
            0);
        table.Controls.Add(heading, 0, 0);
        table.SetColumnSpan(heading, 2);

        distanceChart.Dock = DockStyle.Fill;
        distanceChart.Margin = new Padding(0, 4, 0, 0);
        table.Controls.Add(distanceChart, 0, 1);
        clearChartButton.Dock = DockStyle.None;
        clearChartButton.Width = 92;
        clearChartButton.Height = 32;
        clearChartButton.Anchor = AnchorStyles.Top | AnchorStyles.Right;
        clearChartButton.Margin = new Padding(10, 4, 0, 0);
        table.Controls.Add(clearChartButton, 1, 1);
        card.Controls.Add(table);
        return card;
    }

    private Control BuildTofPanel()
    {
        var card = new CardPanel
        {
            Dock = DockStyle.Fill,
            Margin = new Padding(0, 0, 0, 10),
            Padding = new Padding(18)
        };
        var table = new TableLayoutPanel
        {
            Dock = DockStyle.Fill,
            ColumnCount = 1,
            RowCount = 3,
            Margin = Padding.Empty
        };
        table.RowStyles.Add(new RowStyle(SizeType.Absolute, 54F));
        table.RowStyles.Add(new RowStyle(SizeType.Absolute, 38F));
        table.RowStyles.Add(new RowStyle(SizeType.Percent, 100F));

        var heading = new TableLayoutPanel
        {
            Dock = DockStyle.Fill,
            ColumnCount = 1,
            RowCount = 2,
            Margin = Padding.Empty
        };
        heading.RowStyles.Add(new RowStyle(SizeType.Absolute, 30F));
        heading.RowStyles.Add(new RowStyle(SizeType.Percent, 100F));
        heading.Controls.Add(
            Theme.Label("TOF 测距", 15F, Theme.Text, FontStyle.Bold),
            0,
            0);
        tofStateValue.TextAlign = ContentAlignment.MiddleLeft;
        heading.Controls.Add(tofStateValue, 0, 1);
        table.Controls.Add(heading, 0, 0);

        var ids = new TableLayoutPanel
        {
            Dock = DockStyle.Fill,
            ColumnCount = 4,
            RowCount = 1,
            Margin = new Padding(0, 2, 0, 2)
        };
        ids.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 70F));
        ids.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 50F));
        ids.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 70F));
        ids.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 50F));
        ids.Controls.Add(Theme.Label("前后ID", 9F, Theme.Muted), 0, 0);
        ids.Controls.Add(tofFrontBackDeviceIdBox, 1, 0);
        ids.Controls.Add(Theme.Label("左侧ID", 9F, Theme.Muted), 2, 0);
        ids.Controls.Add(tofLeftDeviceIdBox, 3, 0);
        tofFrontBackDeviceIdBox.Margin = new Padding(0, 3, 10, 3);
        tofLeftDeviceIdBox.Margin = new Padding(0, 3, 0, 3);
        table.Controls.Add(ids, 0, 1);

        var actions = new TableLayoutPanel
        {
            Dock = DockStyle.Top,
            Height = 84,
            ColumnCount = 2,
            RowCount = 2,
            Margin = new Padding(0, 6, 0, 0)
        };
        for (var index = 0; index < 2; index++)
        {
            actions.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 50F));
            actions.RowStyles.Add(new RowStyle(SizeType.Percent, 50F));
        }
        foreach (var button in new[]
                 {
                     startTofButton,
                     stopTofButton,
                     resetTofButton
                 })
        {
            button.Margin = new Padding(3, 4, 3, 4);
        }
        actions.Controls.Add(startTofButton, 0, 0);
        actions.Controls.Add(stopTofButton, 1, 0);
        actions.Controls.Add(resetTofButton, 0, 1);
        table.Controls.Add(actions, 0, 2);
        card.Controls.Add(table);
        return card;
    }

    private Control BuildMotionAndActions()
    {
        var card = new CardPanel
        {
            Dock = DockStyle.Fill,
            Margin = new Padding(0, 0, 0, 10),
            Padding = new Padding(20)
        };
        var table = new TableLayoutPanel
        {
            Dock = DockStyle.Fill,
            ColumnCount = 1,
            RowCount = 3,
            Margin = Padding.Empty
        };
        motionSectionTable = table;
        table.RowStyles.Add(new RowStyle(SizeType.Absolute, 48F));
        table.RowStyles.Add(new RowStyle(SizeType.Absolute, 188F));
        table.RowStyles.Add(new RowStyle(SizeType.Percent, 100F));
        table.Controls.Add(selectedMotorTitle, 0, 0);

        var parameters = new TableLayoutPanel
        {
            Dock = DockStyle.Fill,
            ColumnCount = 2,
            RowCount = 4,
            Margin = new Padding(0, 8, 0, 0)
        };
        motionParameters = parameters;
        for (var index = 0; index < 2; index++)
        {
            parameters.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 50F));
        }

        parameters.RowStyles.Add(new RowStyle(SizeType.Absolute, 38F));
        parameters.RowStyles.Add(new RowStyle(SizeType.Absolute, 38F));
        parameters.RowStyles.Add(new RowStyle(SizeType.Absolute, 30F));
        parameters.RowStyles.Add(new RowStyle(SizeType.Absolute, 54F));
        conveyorSpeedTitle.Margin = Padding.Empty;
        conveyorAccelerationTitle.Margin = Padding.Empty;
        conveyorSpeedMetersPerSecond.Dock = DockStyle.None;
        conveyorSpeedMetersPerSecond.Anchor =
            AnchorStyles.Left | AnchorStyles.Right;
        conveyorSpeedMetersPerSecond.Margin = new Padding(0, 7, 14, 7);
        conveyorAccelerationMetersPerSecond2.Dock = DockStyle.None;
        conveyorAccelerationMetersPerSecond2.Anchor =
            AnchorStyles.Left | AnchorStyles.Right;
        conveyorAccelerationMetersPerSecond2.Margin =
            new Padding(0, 7, 14, 7);
        var actionTitle = Theme.Label("动作", 10F, Theme.Muted);
        actionTitle.Margin = Padding.Empty;
        motionValueTitle.Margin = Padding.Empty;
        motionActionValue.Margin = new Padding(0, 4, 14, 4);
        distanceMm.Dock = DockStyle.None;
        distanceMm.Anchor = AnchorStyles.Left | AnchorStyles.Right;
        distanceMm.Margin = new Padding(0, 12, 14, 12);
        parameters.Controls.Add(conveyorSpeedTitle, 0, 0);
        parameters.Controls.Add(conveyorSpeedMetersPerSecond, 1, 0);
        parameters.Controls.Add(conveyorAccelerationTitle, 0, 1);
        parameters.Controls.Add(
            conveyorAccelerationMetersPerSecond2,
            1,
            1);
        parameters.Controls.Add(actionTitle, 0, 2);
        parameters.Controls.Add(motionValueTitle, 1, 2);
        parameters.Controls.Add(motionActionValue, 0, 3);
        parameters.Controls.Add(distanceMm, 1, 3);
        clawMotionState.Items.AddRange(
        [
            GripperExtendedState,
            GripperRetractedState,
            GripperPartialRetractedState
        ]);
        clawMotionState.SelectedIndex = 1;
        clawMotionState.Visible = false;
        clawMotionState.Dock = DockStyle.None;
        clawMotionState.Anchor = AnchorStyles.Left | AnchorStyles.Right;
        clawMotionState.Margin = new Padding(0, 12, 14, 12);
        parameters.Controls.Add(clawMotionState, 1, 3);

        table.Controls.Add(parameters, 0, 1);

        var actions = new TableLayoutPanel
        {
            Dock = DockStyle.Top,
            Height = 372,
            ColumnCount = 2,
            RowCount = 8,
            Margin = new Padding(0, 8, 0, 0)
        };
        actions.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 50F));
        actions.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 50F));
        for (var index = 0; index < 8; index++)
        {
            actions.RowStyles.Add(new RowStyle(SizeType.Percent, 50F));
        }

        actions.Controls.Add(initializeMotorsButton, 0, 0);
        actions.Controls.Add(moveSelectedButton, 1, 0);
        actions.Controls.Add(zeroPositionsButton, 0, 1);
        actions.Controls.Add(stopAllButton, 1, 1);
        actions.Controls.Add(deviceInitializationButton, 0, 2);
        actions.SetColumnSpan(deviceInitializationButton, 2);
        actions.Controls.Add(singleAxisJogButton, 0, 3);
        actions.SetColumnSpan(singleAxisJogButton, 2);
        actions.Controls.Add(takeGoodsButton, 0, 4);
        actions.SetColumnSpan(takeGoodsButton, 2);
        actions.Controls.Add(deliverGoodsButton, 0, 5);
        actions.SetColumnSpan(deliverGoodsButton, 2);
        actions.Controls.Add(reverseTakeGoodsButton, 0, 6);
        actions.SetColumnSpan(reverseTakeGoodsButton, 2);
        actions.Controls.Add(reverseDeliverGoodsButton, 0, 7);
        actions.SetColumnSpan(reverseDeliverGoodsButton, 2);
        table.Controls.Add(actions, 0, 2);

        card.Controls.Add(table);
        return card;
    }

    private static void AddField(
        TableLayoutPanel table,
        int row,
        string label,
        Control control)
    {
        table.Controls.Add(Theme.Label(label, 10F, Theme.Muted), 0, row);
        table.Controls.Add(control, 1, row);
    }

    private static ListView CreateListView()
    {
        return new ListView
        {
            Dock = DockStyle.Fill,
            View = View.Details,
            FullRowSelect = true,
            HideSelection = false,
            MultiSelect = false,
            GridLines = true,
            BorderStyle = BorderStyle.FixedSingle,
            BackColor = Theme.SurfaceRaised,
            ForeColor = Theme.Text,
            Font = Theme.Numeric(8.5F),
            HeaderStyle = ColumnHeaderStyle.Nonclickable
        };
    }

    private void ConfigureLists()
    {
        serialNumberList.Columns.Add("SN", 190);
        serialNumberList.Columns.Add("机械角色", 110);
        serialNumberList.Resize += (_, _) => FitSerialNumberColumns();

        deviceList.Columns.Add("设备号", 62);
        deviceList.Columns.Add("机械角色", 82);
        deviceList.Columns.Add("心跳", 52);
        deviceList.Columns.Add("位置", 82);
        deviceList.Columns.Add("ACK", 55);
        deviceList.Columns.Add("SN", 130);
        FitSerialNumberColumns();
    }

    private void FitSerialNumberColumns()
    {
        if (serialNumberList.Columns.Count != 2)
        {
            return;
        }

        var available = Math.Max(
            220,
            serialNumberList.ClientSize.Width - 4);
        var roleWidth = available < 260 ? 88 : 104;
        serialNumberList.Columns[0].Width =
            Math.Max(80, available - roleWidth);
        serialNumberList.Columns[1].Width = roleWidth;
    }

    private void LoadParameters()
    {
        serialNumberByRole.Clear();
        foreach (var (role, serialNumber) in
                 ActuatorRoleBindings.CreateDefaultSerialNumbers())
        {
            serialNumberByRole[role] = serialNumber;
        }

        try
        {
            if (!File.Exists(settingsPath))
            {
                SaveParameters();
                return;
            }

            var settings = JsonSerializer.Deserialize<StoredWorkbenchSettings>(
                File.ReadAllText(settingsPath));
            if (settings is null)
            {
                return;
            }

            var storedDistance = NonBlankOrDefault(
                settings.Distance,
                DefaultDistanceText);
            distanceMm.Text = settings.RotatingArmAngleUnitVersion < 1 &&
                              settings.MotionMode == 1 &&
                              double.TryParse(
                                  storedDistance,
                                  NumberStyles.Float,
                                  CultureInfo.InvariantCulture,
                                  out var legacyMotorAngle) &&
                              double.IsFinite(legacyMotorAngle)
                ? RotatingArmKinematics.MotorAngleToOutputAngle(
                        legacyMotorAngle)
                    .ToString("0.###", CultureInfo.InvariantCulture)
                : storedDistance;
            speedMetersPerSecond.Text = DefaultSpeedText;
            accelerationMetersPerSecond2.Text = DefaultAccelerationText;
            conveyorSpeedMetersPerSecond.Text = DefaultConveyorSpeedText;
            conveyorAccelerationMetersPerSecond2.Text =
                DefaultConveyorAccelerationText;
            wheelDiameterMm.Text = NonBlankOrDefault(
                settings.WheelDiameter,
                DefaultWheelDiameterText);
            countsPerTurn.Text = NonBlankOrDefault(
                settings.CountsPerTurn,
                DefaultCountsPerTurnText);
            gripperState = GripperRetractedState;
            movingArmPickupEncoderPosition =
                settings.MovingArmPickupEncoderPosition;
            movingArmReversePickupEncoderPosition =
                settings.MovingArmReversePickupEncoderPosition;
            torqueLevel.Value = Math.Clamp(settings.TorqueLevel, 1, 15);
            directionBit.Checked = settings.DirectionBit;
            countsPerMillimeterByDevice.Clear();
            foreach (var (deviceId, countsPerMillimeter) in
                     settings.CountsPerMillimeterByDevice)
            {
                if (deviceId is >= 1 and <= 5 &&
                    countsPerMillimeter is > 0.1 and < 1000)
                {
                    countsPerMillimeterByDevice[deviceId] = countsPerMillimeter;
                }
            }

            var migratedCalibration = false;
            if (settings.ActuatorMappingVersion < ActuatorMappingVersion)
            {
                double? ReadCalibration(int deviceId)
                {
                    return settings.CountsPerMillimeterByDevice.TryGetValue(
                               deviceId,
                               out var value) &&
                           value is > 0.1 and < 1000
                        ? value
                        : null;
                }

                var usesLegacyMapping = settings.ActuatorMappingVersion < 2;
                var usesTemporarySwappedMapping =
                    settings.ActuatorMappingVersion == 3;
                var rightConveyorCalibration =
                    ReadCalibration(1) ?? 6.37;
                var leftConveyorCalibration =
                    (usesLegacyMapping
                        ? ReadCalibration(2)
                        : usesTemporarySwappedMapping
                            ? ReadCalibration(2)
                            : ReadCalibration(3))
                    ?? rightConveyorCalibration;
                var movingArmCandidate =
                    usesLegacyMapping
                        ? ReadCalibration(5)
                        : usesTemporarySwappedMapping
                            ? ReadCalibration(3)
                            : ReadCalibration(2);
                var movingArmCalibration =
                    movingArmCandidate is >= 24.0 and <= 40.0
                        ? movingArmCandidate.Value
                        : 31.45;
                var gripperCalibration =
                    (usesLegacyMapping
                        ? ReadCalibration(3)
                        : ReadCalibration(4))
                    ?? GripperMotion.CountsPerMillimeter;

                countsPerMillimeterByDevice.Clear();
                countsPerMillimeterByDevice[RightConveyorDeviceId] =
                    rightConveyorCalibration;
                countsPerMillimeterByDevice[LeftConveyorDeviceId] =
                    leftConveyorCalibration;
                countsPerMillimeterByDevice[MovingArmDeviceId] =
                    movingArmCalibration;
                countsPerMillimeterByDevice[GripperDeviceId] =
                    gripperCalibration;
                migratedCalibration = true;
                AddLog(
                    "设备角色映射已迁移为：1 右传送带、2 移动机械臂、" +
                    "3 左传送带、4 钩爪、5 旋转机械臂；" +
                    $"传送带标定 {rightConveyorCalibration:0.0000} / " +
                    $"{leftConveyorCalibration:0.0000} counts/mm，" +
                    $"钩爪标定 {gripperCalibration:0.0000} counts/mm，" +
                    $"移动机械臂标定 {movingArmCalibration:0.0000} counts/mm。");
            }

            if (settings.SerialNumberByActuatorRole.Count > 0)
            {
                var restoredBindings = new Dictionary<int, string>();
                var usedSerialNumbers = new HashSet<string>(
                    StringComparer.OrdinalIgnoreCase);
                for (var role = 1;
                     role <= ActuatorRoleBindings.RoleCount;
                     role++)
                {
                    if (!settings.SerialNumberByActuatorRole.TryGetValue(
                            role,
                            out var serialText) ||
                        !ActuatorRoleBindings.TryParseSerialNumber(
                            serialText,
                            out var serialNumber))
                    {
                        continue;
                    }

                    var serialHex = Convert.ToHexString(serialNumber);
                    if (usedSerialNumbers.Add(serialHex))
                    {
                        restoredBindings[role] = serialHex;
                    }
                }

                serialNumberByRole.Clear();
                foreach (var (role, serialNumber) in restoredBindings)
                {
                    serialNumberByRole[role] = serialNumber;
                }
            }
            else
            {
                migratedCalibration = true;
                AddLog("已建立默认 SN→机械角色绑定。");
            }

            tofRoiStart.Text = NonBlankOrDefault(
                settings.TofRoiStart,
                DefaultTofRoiStartText);
            tofRoiEnd.Text = NonBlankOrDefault(
                settings.TofRoiEnd,
                DefaultTofRoiEndText);
            tofLightThreshold.Text = NonBlankOrDefault(
                settings.TofLightThreshold,
                DefaultTofLightThresholdText);
            tofRotation.Text = NonBlankOrDefault(
                settings.TofRotation,
                DefaultTofRotationText);
            tofMode.Text = NonBlankOrDefault(
                settings.TofMode,
                DefaultTofModeText);
            tofFrontBackDeviceIdBox.Text = NonBlankOrDefault(
                settings.TofFrontBackDeviceIdText,
                DefaultTofFrontBackDeviceIdText);
            tofLeftDeviceIdBox.Text = NonBlankOrDefault(
                settings.TofLeftDeviceIdText,
                DefaultTofLeftDeviceIdText);
            if (Tof8Protocol.TryParseDeviceId(
                    tofFrontBackDeviceIdBox.Text,
                    out var storedFrontBackId))
            {
                tofFrontBackDeviceId = storedFrontBackId;
            }
            if (Tof8Protocol.TryParseDeviceId(
                    tofLeftDeviceIdBox.Text,
                    out var storedLeftId))
            {
                tofLeftDeviceId = storedLeftId;
            }

            if (!countsPerMillimeterByDevice.TryGetValue(
                    GripperDeviceId,
                    out var storedGripperCalibration) ||
                Math.Abs(
                    storedGripperCalibration -
                    GripperMotion.CountsPerMillimeter) > 0.001)
            {
                countsPerMillimeterByDevice[GripperDeviceId] =
                    GripperMotion.CountsPerMillimeter;
                AddLog(
                    "钩爪位置换算已修正为 " +
                    $"{GripperMotion.CountsPerMillimeter:0.####} " +
                    "counts/mm，快捷任务 85 mm 对应 8500 个位置单位。");
                migratedCalibration = true;
            }

            if (countsPerMillimeterByDevice.TryGetValue(
                    MovingArmDeviceId,
                    out var movingArmCountsPerMillimeter) &&
                movingArmCountsPerMillimeter is < 24.0 or > 40.0)
            {
                countsPerMillimeterByDevice[MovingArmDeviceId] = 31.45;
                AddLog(
                    $"移动机械臂标定值 " +
                    $"{movingArmCountsPerMillimeter:0.0000} counts/mm " +
                    "超出合理范围，已恢复为 31.4500 counts/mm。");
                migratedCalibration = true;
            }

            AddLog($"已恢复上次参数：{settingsPath}");
            if (migratedCalibration)
            {
                SaveParameters();
            }
        }
        catch (Exception exception)
        {
            AddLog($"参数恢复失败：{exception.Message}");
        }
    }

    private void SaveParameters()
    {
        try
        {
            var settings = new StoredWorkbenchSettings
            {
                Distance = NonBlankOrDefault(
                    distanceMm.Text,
                    DefaultDistanceText),
                Speed = NonBlankOrDefault(
                    speedMetersPerSecond.Text,
                    DefaultSpeedText),
                Acceleration = NonBlankOrDefault(
                    accelerationMetersPerSecond2.Text,
                    DefaultAccelerationText),
                ConveyorSpeed = NonBlankOrDefault(
                    conveyorSpeedMetersPerSecond.Text,
                    DefaultConveyorSpeedText),
                ConveyorAcceleration = NonBlankOrDefault(
                    conveyorAccelerationMetersPerSecond2.Text,
                    DefaultConveyorAccelerationText),
                SpeedUnitVersion = 1,
                WheelDiameter = NonBlankOrDefault(
                    wheelDiameterMm.Text,
                    DefaultWheelDiameterText),
                CountsPerTurn = NonBlankOrDefault(
                    countsPerTurn.Text,
                    DefaultCountsPerTurnText),
                GripperState = gripperState,
                RotatingArmAngleUnitVersion = 1,
                TorqueLevel = (int)torqueLevel.Value,
                DirectionBit = directionBit.Checked,
                CountsPerMillimeterByDevice = countsPerMillimeterByDevice
                    .ToDictionary(pair => pair.Key, pair => pair.Value),
                MovingArmPickupEncoderPosition =
                    movingArmPickupEncoderPosition,
                MovingArmReversePickupEncoderPosition =
                    movingArmReversePickupEncoderPosition,
                SerialNumberByActuatorRole = serialNumberByRole
                    .ToDictionary(pair => pair.Key, pair => pair.Value),
                ActuatorMappingVersion = ActuatorMappingVersion,
                MotionMode = IsRotatingArmSlot(selectedSlot) ? 1 : 0,
                TofRoiStart = NonBlankOrDefault(
                    tofRoiStart.Text,
                    DefaultTofRoiStartText),
                TofRoiEnd = NonBlankOrDefault(
                    tofRoiEnd.Text,
                    DefaultTofRoiEndText),
                TofLightThreshold = NonBlankOrDefault(
                    tofLightThreshold.Text,
                    DefaultTofLightThresholdText),
                TofRotation = NonBlankOrDefault(
                    tofRotation.Text,
                    DefaultTofRotationText),
                TofMode = NonBlankOrDefault(
                    tofMode.Text,
                    DefaultTofModeText),
                TofFrontBackDeviceIdText = NonBlankOrDefault(
                    tofFrontBackDeviceIdBox.Text,
                    DefaultTofFrontBackDeviceIdText),
                TofLeftDeviceIdText = NonBlankOrDefault(
                    tofLeftDeviceIdBox.Text,
                    DefaultTofLeftDeviceIdText)
            };
            Directory.CreateDirectory(Path.GetDirectoryName(settingsPath)!);
            var temporaryPath = settingsPath + ".tmp";
            File.WriteAllText(
                temporaryPath,
                JsonSerializer.Serialize(
                    settings,
                    new JsonSerializerOptions { WriteIndented = true }));
            File.Move(temporaryPath, settingsPath, overwrite: true);
        }
        catch
        {
        }
    }

    private void BindParameterPersistence()
    {
        foreach (var input in new[]
                 {
                     distanceMm,
                     speedMetersPerSecond,
                     accelerationMetersPerSecond2,
                     conveyorSpeedMetersPerSecond,
                     conveyorAccelerationMetersPerSecond2,
                     wheelDiameterMm,
                     countsPerTurn,
                     tofRoiStart,
                     tofRoiEnd,
                     tofLightThreshold,
                     tofRotation,
                     tofMode,
                     tofFrontBackDeviceIdBox,
                     tofLeftDeviceIdBox
                 })
        {
            input.TextChanged += (_, _) => SaveParameters();
            input.Leave += (_, _) => SaveParameters();
            input.KeyDown += (_, args) =>
            {
                if (args.KeyCode == Keys.Enter)
                {
                    SaveParameters();
                    args.SuppressKeyPress = true;
                }
            };
        }

        torqueLevel.ValueChanged += (_, _) => SaveParameters();
        directionBit.CheckedChanged += (_, _) => SaveParameters();
    }

    private void RefreshPorts()
    {
        var previous = portCombo.SelectedItem as string;
        portCombo.Items.Clear();
        foreach (var port in SerialPort.GetPortNames().OrderBy(value => value))
        {
            portCombo.Items.Add(port);
        }

        if (previous is not null && portCombo.Items.Contains(previous))
        {
            portCombo.SelectedItem = previous;
        }
        else if (portCombo.Items.Count > 0)
        {
            portCombo.SelectedIndex = 0;
        }
    }

    private async Task ToggleConnectionAsync()
    {
        if (busy)
        {
            AddLog("当前任务运行中，不能切换连接。");
            return;
        }

        if (transport.IsConnected)
        {
            StopTofPolling();
            await StopAllAsync();
            await transport.DisconnectAsync();
            ClearMovingArmTofReference();
            initialized = false;
            initialPositionPreset = false;
            connectionState.Text = "未连接";
            workState.Text = "CAN 已断开。";
            UpdateControlState();
            return;
        }

        if (portCombo.SelectedItem is not string port ||
            bitrateCombo.SelectedItem is not CanBitrateOption bitrate)
        {
            MessageBox.Show(this, "请选择 CANable2 串口和总线速率。", "无法连接");
            return;
        }

        try
        {
            busy = true;
            UpdateControlState();
            await transport.ConnectAsync(port, bitrate, lifetimeCancellation.Token);
            ClearMovingArmTofReference();
            initialized = false;
            initialPositionPreset = false;
            connectionState.Text = $"已连接 {port} · {bitrate.Name}";
            connectionState.ForeColor = Theme.Positive;
            workState.Text = "已连接，请点击“扫描全部电机”。扫描不会发送目标位置。";
            AddLog($"已连接 {port}，{bitrate.Name}。");
        }
        catch (Exception exception)
        {
            AddLog($"连接失败：{exception.Message}");
            MessageBox.Show(this, exception.Message, "CAN 连接失败", MessageBoxButtons.OK, MessageBoxIcon.Error);
        }
        finally
        {
            busy = false;
            UpdateControlState();
        }
    }

    private async Task StartTofMeasurementAsync()
    {
        if (!TryReadTofConfiguration(
                out var deviceIds,
                out var roiStart,
                out var roiEnd,
                out var lightThreshold,
                out var rotation,
                out var mode))
        {
            return;
        }

        var succeeded = await RunTofOperationAsync(
            "写入配置并开始 TOF8 测距",
            async token =>
            {
                foreach (var deviceId in deviceIds)
                {
                    await SendAsync(
                        Tof8Protocol.BuildConfiguration(
                            deviceId,
                            roiStart,
                            roiEnd,
                            rotation,
                            lightThreshold,
                            mode),
                        true,
                        token);
                    await Task.Delay(40, token);
                }

                await SetTofContinuousAsync(true, token);
            });
        if (!succeeded)
        {
            return;
        }

        lock (tofGate)
        {
            latestTofByDevice.Clear();
            latestValidTofByDevice.Clear();
        }
        metricTofAValue.Text = "等待";
        metricTofAValue.ForeColor = Theme.Muted;
        metricTofBValue.Text = "等待";
        metricTofBValue.ForeColor = Theme.Muted;
        tofStateValue.Text =
            $"TOF 前后 0x{tofFrontBackDeviceId:X2} / " +
            $"左侧 0x{tofLeftDeviceId:X2} · 测距中";
        tofStateValue.ForeColor = Theme.Positive;
        AddLog(
            $"TOF8 启动：设备 {string.Join(" / ", deviceIds.Select(id => $"0x{id:X2}"))}，" +
            "已自动写入配置并开始连续测距；" +
            $"ROI 0x{roiStart:X2}～0x{roiEnd:X2}，" +
            $"光强 0x{lightThreshold:X2}，旋转 0x{rotation:X2}，模式 0x{mode:X2}。");
    }

    private async Task SetTofContinuousAsync(
        bool enabled,
        CancellationToken token)
    {
        var deviceIds = ReadTofDeviceIds();
        StopTofPolling();

        foreach (var deviceId in deviceIds)
        {
            ExpectTofStatus(
                deviceId,
                Tof8Protocol.ContinuousSwitchChannel);
            await SendAsync(
                // This module acknowledges continuous mode but keeps returning
                // 9999/new=0 samples. Software polling below uses the verified
                // single-measurement sequence instead.
                Tof8Protocol.BuildContinuousSwitch(deviceId, false),
                true,
                token);
            await Task.Delay(40, token);
        }

        if (enabled)
        {
            StartTofPolling(deviceIds);
        }

        tofStateValue.Text = enabled
            ? $"TOF 前后 0x{tofFrontBackDeviceId:X2} / " +
              $"左侧 0x{tofLeftDeviceId:X2} · 测距中"
            : $"TOF 前后 0x{tofFrontBackDeviceId:X2} / " +
              $"左侧 0x{tofLeftDeviceId:X2} · 已关闭";
        tofStateValue.ForeColor = enabled
            ? Theme.Positive
            : Theme.Muted;
    }

    private void StartTofPolling(IReadOnlyList<int> deviceIds)
    {
        StopTofPolling();
        var polling = new CancellationTokenSource();
        lock (tofGate)
        {
            tofPollingCancellation = polling;
        }

        _ = PollTofContinuouslyAsync(deviceIds.ToArray(), polling);
    }

    private void StopTofPolling()
    {
        CancellationTokenSource? polling;
        lock (tofGate)
        {
            polling = tofPollingCancellation;
            tofPollingCancellation = null;
        }

        polling?.Cancel();
    }

    private async Task PollTofContinuouslyAsync(
        int[] deviceIds,
        CancellationTokenSource polling)
    {
        var token = polling.Token;
        try
        {
            // The module may need more than 100 ms to deliver its first sample.
            await Task.Delay(150, token);
            var startupTimer = Stopwatch.StartNew();
            var startupTimeoutReported = false;
            while (!token.IsCancellationRequested && transport.IsConnected)
            {
                foreach (var deviceId in deviceIds)
                {
                    await transport.SendFrameAsync(
                        Tof8Protocol.BuildSingleMeasurementStart(deviceId),
                        token);
                }

                await Task.Delay(120, token);
                foreach (var deviceId in deviceIds)
                {
                    await transport.SendFrameAsync(
                        Tof8Protocol.BuildMeasurementRequest(deviceId),
                        token);
                }

                await Task.Delay(120, token);

                if (!startupTimeoutReported &&
                    startupTimer.Elapsed >= TimeSpan.FromSeconds(2))
                {
                    startupTimeoutReported = true;
                    var missingIds = deviceIds
                        .Where(id => GetLatestTofMeasurement(id) is null)
                        .ToArray();
                    if (missingIds.Length > 0)
                    {
                        PostToUi(UpdateTofPairStatus);
                        AddLog(
                            "TOF8 启动后 2 秒内没有收到以下设备号的数据：" +
                            string.Join(
                                " / ",
                                missingIds.Select(id => $"0x{id:X2}")) +
                            "；开始自动识别实际 TOF 设备号。");
                        var discovered = await DiscoverTofDeviceIdsAsync(
                            deviceIds.ToHashSet(),
                            missingIds.Length,
                            token);
                        if (discovered.Count > 0)
                        {
                            var discoveredIndex = 0;
                            if (GetLatestTofMeasurement(deviceIds[0]) is null &&
                                discoveredIndex < discovered.Count)
                            {
                                deviceIds[0] = discovered[discoveredIndex++];
                                tofFrontBackDeviceId = deviceIds[0];
                            }
                            if (GetLatestTofMeasurement(deviceIds[1]) is null &&
                                discoveredIndex < discovered.Count)
                            {
                                deviceIds[1] = discovered[discoveredIndex];
                                tofLeftDeviceId = deviceIds[1];
                            }

                            foreach (var discoveredId in discovered)
                            {
                                await SendAsync(
                                    Tof8Protocol.BuildConfiguration(
                                        discoveredId,
                                        Tof8Protocol.RoiStartDefault,
                                        Tof8Protocol.RoiEndDefault,
                                        rotation: 0,
                                        Tof8Protocol.LightThresholdDefault,
                                        Tof8Protocol.Mode4X4AlwaysMeasure),
                                    true,
                                    token);
                                await Task.Delay(40, token);
                            }

                            PostToUi(() =>
                            {
                                tofFrontBackDeviceIdBox.Text =
                                    tofFrontBackDeviceId.ToString(
                                        CultureInfo.InvariantCulture);
                                tofLeftDeviceIdBox.Text =
                                    tofLeftDeviceId.ToString(
                                        CultureInfo.InvariantCulture);
                                UpdateTofPairStatus();
                            });
                            AddLog(
                                "TOF8 自动识别完成：前后 " +
                                $"0x{tofFrontBackDeviceId:X2}，左侧 " +
                                $"0x{tofLeftDeviceId:X2}。");
                        }
                        else
                        {
                            AddLog(
                                "TOF8 自动识别未找到其他测距设备；" +
                                "已发送轮询但左侧仍无应答。");
                        }
                    }
                }
            }
        }
        catch (OperationCanceledException) when (token.IsCancellationRequested)
        {
        }
        catch (Exception exception)
        {
            if (!token.IsCancellationRequested)
            {
                AddLog($"TOF8 连续测距读取失败：{exception.Message}");
            }
        }
        finally
        {
            lock (tofGate)
            {
                if (ReferenceEquals(tofPollingCancellation, polling))
                {
                    tofPollingCancellation = null;
                }
            }

            polling.Dispose();
        }
    }

    private async Task<IReadOnlyList<int>> DiscoverTofDeviceIdsAsync(
        IReadOnlySet<int> excludedIds,
        int maximumCount,
        CancellationToken token)
    {
        var found = new List<int>(maximumCount);
        var candidates = new[]
            {
                TofLeftDeviceId,
                TofFrontBackDeviceId,
                0x25,
                0x26,
                0x19,
                0x1A
            }
            .Concat(Enumerable.Range(6, 250))
            .Distinct()
            .Where(id => !excludedIds.Contains(id))
            .Where(id => id is >= 1 and <= 255)
            .ToArray();

        PostToUi(() =>
        {
            tofStateValue.Text = "TOF · 正在自动识别实际设备号";
            tofStateValue.ForeColor = Theme.Warning;
        });
        AddLog(
            $"TOF8 自动扫描开始，候选 {candidates.Length} 个设备号。");

        for (var index = 0; index < candidates.Length; index++)
        {
            token.ThrowIfCancellationRequested();
            var deviceId = candidates[index];
            var scanStart = FrameCount();

            await transport.SendFrameAsync(
                Tof8Protocol.BuildSingleMeasurementStart(deviceId),
                token);
            await Task.Delay(18, token);
            await transport.SendFrameAsync(
                Tof8Protocol.BuildMeasurementRequest(deviceId),
                token);
            await Task.Delay(52, token);

            var responseFrame = FramesSince(scanStart).LastOrDefault(frame =>
                frame.Id == Tof8Protocol.ResponseId &&
                frame.Data.Length >= 3 &&
                frame.Data[0] == deviceId &&
                frame.Data[1] == Tof8Protocol.MeasurementChannel);
            if (responseFrame is not null)
            {
                found.Add(deviceId);
                var raw = BinaryPrimitives.ReadUInt16LittleEndian(
                    responseFrame.Data.AsSpan(2, 2));
                AddLog(
                    $"TOF8 自动识别到设备号 0x{deviceId:X2}，" +
                    $"raw={raw}。");
                if (found.Count >= maximumCount)
                {
                    break;
                }
            }

            if (index % 20 == 0)
            {
                var progress = $"0x{deviceId:X2}";
                PostToUi(() =>
                {
                    tofStateValue.Text =
                        $"TOF · 正在自动识别实际设备号（{progress}）";
                });
            }
        }

        return found;
    }

    private async Task ResetTofAsync()
    {
        if (!TryReadTofDeviceIds(out var deviceIds))
        {
            return;
        }
        if (MessageBox.Show(
                this,
                $"将复位 TOF8 设备 " +
                $"{string.Join(" / ", deviceIds.Select(id => $"0x{id:X2}"))} " +
                "的 VL53Lx。测距会短暂中断，确认继续？",
                "复位 TOF8",
                MessageBoxButtons.YesNo,
                MessageBoxIcon.Warning,
                MessageBoxDefaultButton.Button2) != DialogResult.Yes)
        {
            return;
        }

        await RunTofOperationAsync(
            "复位 TOF8",
            token =>
            {
                return ResetBothTofCoreAsync(deviceIds, token);
            });
    }

    private async Task ResetBothTofCoreAsync(
        IReadOnlyList<int> deviceIds,
        CancellationToken token)
    {
        foreach (var deviceId in deviceIds)
        {
            ExpectTofStatus(
                deviceId,
                Tof8Protocol.ResetSensorChannel);
            await SendAsync(
                Tof8Protocol.BuildReset(deviceId, resetMcu: false),
                true,
                token);
            await Task.Delay(60, token);
        }
    }

    private async Task<bool> RunTofOperationAsync(
        string description,
        Func<CancellationToken, Task> operation)
    {
        if (busy || !transport.IsConnected)
        {
            if (!transport.IsConnected)
            {
                MessageBox.Show(this, "请先连接 CANable2。", "尚未连接");
            }
            return false;
        }

        using var cancellation = CancellationTokenSource.CreateLinkedTokenSource(
            lifetimeCancellation.Token);
        operationCancellation = cancellation;
        busy = true;
        workState.Text = $"{description}…";
        UpdateControlState();
        try
        {
            await operation(cancellation.Token);
            workState.Text = $"{description}：命令已发送。";
            return true;
        }
        catch (OperationCanceledException)
        {
            AddLog($"{description}已取消。");
            return false;
        }
        catch (Exception exception)
        {
            AddLog($"{description}失败：{exception.Message}");
            MessageBox.Show(
                this,
                exception.Message,
                "TOF8 操作失败",
                MessageBoxButtons.OK,
                MessageBoxIcon.Error);
            return false;
        }
        finally
        {
            busy = false;
            operationCancellation = null;
            UpdateControlState();
        }
    }

    private bool TryReadTofConfiguration(
        out int[] deviceIds,
        out byte roiStart,
        out byte roiEnd,
        out byte lightThreshold,
        out byte rotation,
        out byte mode)
    {
        roiStart = 0;
        roiEnd = 0;
        lightThreshold = 0;
        rotation = 0;
        mode = 0;
        if (!TryReadTofDeviceIds(out deviceIds))
        {
            return false;
        }
        if (!Tof8Protocol.TryParseByte(tofRoiStart.Text, out roiStart) ||
            !Tof8Protocol.TryParseByte(tofRoiEnd.Text, out roiEnd) ||
            !Tof8Protocol.TryParseByte(tofLightThreshold.Text, out lightThreshold) ||
            !Tof8Protocol.TryParseByte(tofRotation.Text, out rotation) ||
            !Tof8Protocol.TryParseByte(tofMode.Text, out mode))
        {
            MessageBox.Show(
                this,
                "ROI、光强阈值、旋转角和模式必须填写十六进制字节。",
                "TOF8 参数错误");
            return false;
        }

        return true;
    }

    private bool TryReadTofDeviceIds(out int[] deviceIds)
    {
        deviceIds = [];
        if (!Tof8Protocol.TryParseDeviceId(
                tofFrontBackDeviceIdBox.Text,
                out var frontBackId) ||
            !Tof8Protocol.TryParseDeviceId(
                tofLeftDeviceIdBox.Text,
                out var leftId))
        {
            MessageBox.Show(
                this,
                "前后和左侧 TOF 设备号必须是 1～255。可填写十进制，例如 26；" +
                "也可填写十六进制，例如 0x1A。",
                "TOF8 设备号错误");
            return false;
        }

        if (frontBackId == leftId)
        {
            MessageBox.Show(
                this,
                "前后和左侧 TOF 不能使用相同设备号。",
                "TOF8 设备号重复");
            return false;
        }

        if (frontBackId is >= 1 and <= MotorCount ||
            leftId is >= 1 and <= MotorCount)
        {
            MessageBox.Show(
                this,
                $"TOF 设备号不能与电机设备号 1～{MotorCount} 重复。",
                "TOF8 设备号冲突");
            return false;
        }

        tofFrontBackDeviceId = frontBackId;
        tofLeftDeviceId = leftId;
        deviceIds = [tofFrontBackDeviceId, tofLeftDeviceId];
        return true;
    }

    private int[] ReadTofDeviceIds()
    {
        return [tofFrontBackDeviceId, tofLeftDeviceId];
    }

    private void ExpectTofStatus(int deviceId, byte channel)
    {
        var key = ((long)deviceId << 8) | channel;
        lock (tofGate)
        {
            expectedTofStatusChannels[key] =
                DateTimeOffset.Now.AddSeconds(2);
        }
    }

    private bool ConsumeExpectedTofStatus(Tof8Status status)
    {
        var key = ((long)status.DeviceId << 8) | checked((byte)status.Channel);
        lock (tofGate)
        {
            if (!expectedTofStatusChannels.TryGetValue(
                    key,
                    out var expectedUntil) ||
                expectedUntil < status.ReceivedAt)
            {
                return false;
            }

            expectedTofStatusChannels.Remove(key);
            return true;
        }
    }

    private async Task ScanAllAsync()
    {
        if (busy || !transport.IsConnected)
        {
            MessageBox.Show(this, "请先连接 CANable2。", "尚未连接");
            return;
        }

        using var operation = CancellationTokenSource.CreateLinkedTokenSource(
            lifetimeCancellation.Token);
        operationCancellation = operation;
        busy = true;
        scanning = true;
        serialNumberList.Items.Clear();
        deviceList.Items.Clear();
        UpdateControlState();
        var token = operation.Token;
        var start = FrameCount();

        try
        {
            workState.Text = "读取固定电机的 SN…";
            await SendAsync(MotorProtocol.BuildSnQuery(), logTx: true, token);
            await Task.Delay(450, token);

            var serialNumbers = FramesSince(start)
                .Where(frame => frame.Id == MotorProtocol.SnResponseId &&
                                frame.Data.Length >= 7)
                .Select(frame => frame.Data.AsSpan(0, 7).ToArray())
                .Distinct(ByteArrayComparer.Instance)
                .ToList();

            for (var id = ScanIdStart; id <= ScanIdEnd; id++)
            {
                token.ThrowIfCancellationRequested();
                if (ReadTofDeviceIds().Contains(id))
                {
                    // Motor position probing and TOF8 sensor reset share
                    // 0x0408 / B1=0x08. Never send a motor probe to the TOF
                    // module's own device address.
                    continue;
                }

                workState.Text = $"读取固定设备号 {id}/{ScanIdEnd}…";

                await SendAsync(MotorProtocol.BuildPositionQuery(id), logTx: false, token);
                await Task.Delay(80, token);
            }

            await Task.Delay(150, token);
            var scanFrames = FramesSince(start);
            var heartbeats = scanFrames
                .Where(frame => frame.Id is >= 0x0380 and < 0x0400)
                .Select(frame => checked((int)(frame.Id - 0x0380)))
                .Distinct()
                .ToHashSet();
            var positions = new Dictionary<int, int>();
            foreach (var frame in scanFrames.Where(frame =>
                         frame.Id == MotorProtocol.QueryResponseId &&
                         frame.Data.Length >= 6 &&
                         frame.Data[1] == MotorProtocol.QueryPositionCommand))
            {
                positions[frame.Data[0]] = BinaryPrimitives.ReadInt32LittleEndian(
                    frame.Data.AsSpan(2, 4));
            }

            var deviceIds = heartbeats
                .Concat(positions.Keys)
                .Where(id => id is >= ScanIdStart and <= ScanIdEnd)
                .Distinct()
                .OrderBy(id => id)
                .ToList();

            var recoveredMotors = await RecoverMissingFixedMotorsAsync(
                serialNumbers,
                positions.Keys.ToHashSet(),
                token);
            if (recoveredMotors.Count > 0)
            {
                foreach (var (deviceId, result) in recoveredMotors)
                {
                    if (result.Seen)
                    {
                        heartbeats.Add(deviceId);
                    }

                    if (result.Position is int position)
                    {
                        positions[deviceId] = position;
                    }
                }

                deviceIds = heartbeats
                    .Concat(positions.Keys)
                    .Where(id => id is >= ScanIdStart and <= ScanIdEnd)
                    .Distinct()
                    .OrderBy(id => id)
                    .ToList();
            }
            initialized = deviceIds.Count > 0;

            var detectedSerialNumbers = serialNumbers
                .Select(Convert.ToHexString)
                .ToHashSet(StringComparer.OrdinalIgnoreCase);
            foreach (var staleSerialNumber in serialNumberToDevice.Keys
                         .Where(key => !detectedSerialNumbers.Contains(key))
                         .ToArray())
            {
                serialNumberToDevice.Remove(staleSerialNumber);
            }

            foreach (var serialNumber in serialNumbers)
            {
                AddSerialNumberItem(serialNumber);
            }

            foreach (var deviceId in deviceIds)
            {
                AddDeviceItem(
                    deviceId,
                    heartbeats.Contains(deviceId),
                    positions.TryGetValue(deviceId, out var position)
                        ? position
                        : null,
                    ack: false);
            }
            RefreshMotorCards();

            workState.Text =
                $"固定设备刷新完成：{deviceIds.Count}/5 在线，" +
                $"{serialNumbers.Count} 个 SN。";
            AddLog(workState.Text);
            if (deviceIds.Count == 0 && serialNumbers.Count == 0)
            {
                AddLog("没有发现电机。检查 24 V、CAN_H/CAN_L、公共地、终端电阻和总线速率。");
            }
        }
        catch (OperationCanceledException)
        {
            AddLog("扫描已取消。");
        }
        catch (Exception exception)
        {
            AddLog($"扫描失败：{exception.Message}");
        }
        finally
        {
            scanning = false;
            busy = false;
            operationCancellation = null;
            UpdateControlState();
        }
    }

    private async Task<IReadOnlyDictionary<int, BindResult>>
        RecoverMissingFixedMotorsAsync(
            IReadOnlyList<byte[]> serialNumbers,
            IReadOnlySet<int> onlineDeviceIds,
            CancellationToken token)
    {
        var results = new Dictionary<int, BindResult>();
        if (serialNumbers.Count == 0)
        {
            return results;
        }

        var assignments = BuildFixedMotorSerialAssignments(serialNumbers);
        if (assignments.Count == 0)
        {
            return results;
        }

        if (!TryReadDouble(wheelDiameterMm, out var wheelMm) ||
            wheelMm is <= 0 or > 655.35)
        {
            AddLog("自动恢复固定电机失败：轮径参数无效。");
            return results;
        }

        foreach (var (deviceId, serialNumber) in assignments)
        {
            token.ThrowIfCancellationRequested();
            var serialHex = Convert.ToHexString(serialNumber);
            serialNumberToDevice[serialHex] = deviceId;
            if (onlineDeviceIds.Contains(deviceId))
            {
                continue;
            }

            workState.Text = $"自动恢复固定电机 {deviceId}/{MotorCount}…";
            AddLog($"设备号 {deviceId} 不在线，按 SN {serialHex} 自动重新初始化。");
            try
            {
                results[deviceId] = await BindMotorCoreAsync(
                    serialNumber,
                    deviceId,
                    (int)torqueLevel.Value,
                    GetWheelDiameterMmForSlot(deviceId, wheelMm),
                    directionBit.Checked,
                    token);
            }
            catch (OperationCanceledException)
            {
                throw;
            }
            catch (Exception exception)
            {
                AddLog($"设备号 {deviceId} 自动恢复失败：{exception.Message}");
            }
        }

        return results;
    }

    private Dictionary<int, byte[]> BuildFixedMotorSerialAssignments(
        IReadOnlyList<byte[]> serialNumbers)
    {
        return ActuatorRoleBindings.ResolveAssignments(
                serialNumbers,
                serialNumberByRole)
            .ToDictionary(
                pair => pair.Key,
                pair => pair.Value);
    }

    private async Task BindSelectedAsync()
    {
        if (busy || !transport.IsConnected)
        {
            return;
        }

        if (serialNumberList.SelectedItems.Count != 1 ||
            serialNumberList.SelectedItems[0].Tag is not byte[] serialNumber)
        {
            MessageBox.Show(this, "请先在左侧 SN 列表中选择一个电机。", "未选择 SN");
            return;
        }

        if (actuatorRoleCombo.SelectedIndex is < 0 or
            >= ActuatorRoleBindings.RoleCount)
        {
            MessageBox.Show(
                this,
                "请选择这个 SN 对应的机械角色。",
                "未选择机械角色");
            return;
        }

        if (!TryReadDouble(wheelDiameterMm, out var wheelMm) || wheelMm is <= 0 or > 655.35)
        {
            MessageBox.Show(this, "轮径必须在 0～655.35 mm 之间。", "参数错误");
            return;
        }

        var role = actuatorRoleCombo.SelectedIndex + 1;
        var serialHex = Convert.ToHexString(serialNumber);
        var existingRole = serialNumberByRole
            .FirstOrDefault(pair =>
                string.Equals(
                    pair.Value,
                    serialHex,
                    StringComparison.OrdinalIgnoreCase))
            .Key;
        var replacedSerialNumber =
            serialNumberByRole.TryGetValue(role, out var existingSerial)
                ? existingSerial
                : null;
        var torque = (int)torqueLevel.Value;
        var deviceWheelMm = GetWheelDiameterMmForSlot(role, wheelMm);
        var roleName = ActuatorRoleBindings.RoleNames[role - 1];
        var answer = MessageBox.Show(
            this,
            $"SN：{serialHex}\n" +
            $"机械角色：{roleName}\n" +
            $"力矩：{torque}/15\n轮径：{deviceWheelMm:0.00} mm\n\n" +
            (existingRole != 0 && existingRole != role
                ? $"该 SN 当前绑定为“{ActuatorRoleBindings.RoleNames[existingRole - 1]}”，" +
                  "确认后会迁移到新角色。\n"
                : string.Empty) +
            (replacedSerialNumber is not null &&
             !string.Equals(
                 replacedSerialNumber,
                 serialHex,
                 StringComparison.OrdinalIgnoreCase)
                ? $"该角色原 SN {replacedSerialNumber} 将被替换。\n"
                : string.Empty) +
            "这会改写 CAN 设备地址和初始化参数。确认执行？",
            "确认 SN 与机械角色绑定",
            MessageBoxButtons.YesNo,
            MessageBoxIcon.Warning,
            MessageBoxDefaultButton.Button2);
        if (answer != DialogResult.Yes)
        {
            return;
        }

        using var operation = CancellationTokenSource.CreateLinkedTokenSource(
            lifetimeCancellation.Token);
        operationCancellation = operation;
        busy = true;
        UpdateControlState();
        var token = operation.Token;
        try
        {
            workState.Text = $"绑定 SN {serialHex} → {roleName}…";
            var result = await BindMotorCoreAsync(
                serialNumber,
                role,
                torque,
                deviceWheelMm,
                directionBit.Checked,
                token);
            if (!result.Seen)
            {
                throw new InvalidOperationException(
                    $"已将地址参数发给 SN {serialHex}，" +
                    "但没有收到该角色的心跳，绑定未保存。");
            }

            workState.Text = $"绑定完成：{roleName} ↔ SN {serialHex}。";
            AddLog(workState.Text);
        }
        catch (OperationCanceledException)
        {
            AddLog("绑定已取消。");
        }
        catch (Exception exception)
        {
            AddLog($"绑定失败：{exception.Message}");
            MessageBox.Show(this, exception.Message, "绑定失败", MessageBoxButtons.OK, MessageBoxIcon.Error);
        }
        finally
        {
            busy = false;
            operationCancellation = null;
            UpdateControlState();
        }
    }

    private async Task AutoBindAllAsync()
    {
        if (busy || !transport.IsConnected)
        {
            return;
        }

        var serialNumbers = serialNumberList.Items
            .Cast<ListViewItem>()
            .Select(item => item.Tag)
            .OfType<byte[]>()
            .ToList();
        if (serialNumbers.Count == 0)
        {
            MessageBox.Show(this, "没有可绑定的 SN，请先扫描。", "未发现电机");
            return;
        }

        if (!TryReadDouble(wheelDiameterMm, out var wheelMm) || wheelMm is <= 0 or > 655.35)
        {
            MessageBox.Show(this, "轮径必须在 0～655.35 mm 之间。", "参数错误");
            return;
        }

        var assignments = BuildFixedMotorSerialAssignments(serialNumbers);
        if (assignments.Count == 0)
        {
            MessageBox.Show(
                this,
                "当前扫描到的 SN 没有已保存的机械角色。\n" +
                "请先选择一个 SN 和机械角色完成绑定。",
                "没有可恢复的角色绑定");
            return;
        }

        var preview = string.Join(
            "\n",
            assignments
                .OrderBy(pair => pair.Key)
                .Select(pair =>
                    $"{ActuatorRoleBindings.RoleNames[pair.Key - 1]} ↔ " +
                    $"{Convert.ToHexString(pair.Value)}"));
        var unknownSerialCount = serialNumbers.Count -
                                 assignments.Count;
        var answer = MessageBox.Show(
            this,
            $"将按已保存的 SN→机械角色关系恢复 " +
            $"{assignments.Count} 台电机：\n\n{preview}\n\n" +
            (unknownSerialCount > 0
                ? $"{unknownSerialCount} 个未登记 SN 不会自动分配。\n\n"
                : string.Empty) +
            $"力矩等级：{torqueLevel.Value:0}/15\n\n" +
            "这会把这些 SN 对应的 CAN 设备地址恢复为各自机械角色。确认执行？",
            "按已保存角色重新绑定",
            MessageBoxButtons.YesNo,
            MessageBoxIcon.Warning,
            MessageBoxDefaultButton.Button2);
        if (answer != DialogResult.Yes)
        {
            return;
        }

        using var operation = CancellationTokenSource.CreateLinkedTokenSource(
            lifetimeCancellation.Token);
        operationCancellation = operation;
        busy = true;
        UpdateControlState();
        var token = operation.Token;
        try
        {
            foreach (var (role, serialNumber) in
                     assignments.OrderBy(pair => pair.Key))
            {
                token.ThrowIfCancellationRequested();
                var roleName =
                    ActuatorRoleBindings.RoleNames[role - 1];
                var serialHex = Convert.ToHexString(serialNumber);
                var deviceWheelMm =
                    GetWheelDiameterMmForSlot(role, wheelMm);
                workState.Text =
                    $"恢复角色 {roleName} ↔ {serialHex}…";
                var result = await BindMotorCoreAsync(
                    serialNumber,
                    role,
                    (int)torqueLevel.Value,
                    deviceWheelMm,
                    directionBit.Checked,
                    token);
                if (!result.Seen)
                {
                    throw new InvalidOperationException(
                        $"角色 {roleName} 的 SN {serialHex} 参数已发送，" +
                        "但没有收到心跳或位置应答。");
                }
            }

            deviceList.Items.Clear();
            foreach (var (role, serialNumber) in
                     assignments.OrderBy(pair => pair.Key))
            {
                var position = await QueryPositionAsync(role, token);
                AddOrUpdateDeviceItem(
                    role,
                    heartbeat: true,
                    position,
                    ack: true,
                    serialNumber);
            }

            workState.Text =
                $"机械角色恢复完成：{assignments.Count} 台电机。";
            AddLog(workState.Text);
        }
        catch (OperationCanceledException)
        {
            AddLog("自动绑定已取消。");
        }
        catch (Exception exception)
        {
            AddLog($"自动绑定失败：{exception.Message}");
            MessageBox.Show(this, exception.Message, "自动绑定失败", MessageBoxButtons.OK, MessageBoxIcon.Error);
        }
        finally
        {
            busy = false;
            operationCancellation = null;
            UpdateControlState();
        }
    }

    private async Task<BindResult> BindMotorCoreAsync(
        byte[] serialNumber,
        int role,
        int torque,
        double wheelMm,
        bool useDirectionBit,
        CancellationToken token)
    {
        var wheelHundredths = checked((ushort)Math.Round(
            wheelMm * 100,
            MidpointRounding.AwayFromZero));
        await SendAsync(
            MotorProtocol.BuildBindDevice(serialNumber, role),
            true,
            token);
        await SendAsync(
            MotorProtocol.BuildTorqueConfiguration(
                role,
                torque,
                motorNumber: role,
                useDirectionBit),
            true,
            token);
        await Task.Delay(80, token);
        for (var index = 0; index < 3; index++)
        {
            await SendAsync(
                MotorProtocol.BuildWheelDiameter(role, wheelHundredths),
                true,
                token);
            await Task.Delay(20, token);
        }

        var seen = await WaitForMotorAsync(role, token);
        var position = await QueryPositionAsync(role, token);
        var ackStart = FrameCount();
        var speedText = IsConveyorSlot(role)
            ? conveyorSpeedMetersPerSecond.Text
            : speedMetersPerSecond.Text;
        var accelerationText = IsConveyorSlot(role)
            ? conveyorAccelerationMetersPerSecond2.Text
            : accelerationMetersPerSecond2.Text;
        await SendAsync(
            MotorProtocol.BuildSpeed(
                ParseMetersPerSecondToProtocol(speedText, "速度"),
                role,
                ByteOrderMode.LittleEndian),
            true,
            token);
        await SendAsync(
            MotorProtocol.BuildAcceleration(
                ParseMetersPerSecondToProtocol(accelerationText, "加速度"),
                role,
                ByteOrderMode.LittleEndian),
            true,
            token);
        await Task.Delay(160, token);
        var ack = FramesSince(ackStart).Any(frame =>
            frame.Id == MotorProtocol.AckId &&
            frame.Data.Length >= 3 &&
            frame.Data[2] == role);

        var serialHex = Convert.ToHexString(serialNumber);
        foreach (var boundRole in serialNumberByRole
                     .Where(pair =>
                         string.Equals(
                             pair.Value,
                             serialHex,
                             StringComparison.OrdinalIgnoreCase) &&
                         pair.Key != role)
                     .Select(pair => pair.Key)
                     .ToArray())
        {
            serialNumberByRole.Remove(boundRole);
        }

        serialNumberByRole[role] = serialHex;
        serialNumberToDevice[serialHex] = role;
        SaveParameters();
        AddOrUpdateDeviceItem(role, seen, position, ack, serialNumber);
        foreach (ListViewItem item in serialNumberList.Items)
        {
            if (item.Tag is byte[] itemSn &&
                itemSn.AsSpan().SequenceEqual(serialNumber))
            {
                item.SubItems[1].Text =
                    ActuatorRoleBindings.RoleNames[role - 1];
            }
        }

        return new BindResult(seen, position, ack);
    }

    private async Task InitializeMotorsAsync()
    {
        if (busy || !transport.IsConnected)
        {
            MessageBox.Show(this, "请先连接 CANable2。", "尚未连接");
            return;
        }

        if (!TryReadPositiveDouble(speedMetersPerSecond, out var speedMetersPerSecondValue) ||
            !TryReadPositiveDouble(accelerationMetersPerSecond2, out var accelerationMetersPerSecond2Value) ||
            !TryReadPositiveDouble(
                conveyorSpeedMetersPerSecond,
                out var conveyorSpeedMetersPerSecondValue) ||
            !TryReadPositiveDouble(
                conveyorAccelerationMetersPerSecond2,
                out var conveyorAccelerationMetersPerSecond2Value) ||
            !TryReadPositiveDouble(wheelDiameterMm, out var wheelMm) ||
            wheelMm > 655.35)
        {
            MessageBox.Show(
                this,
                "传送带及其余电机的速度、加速度和轮径必须是有效正数，" +
                "轮径不能超过 655.35 mm。",
                "参数错误");
            return;
        }

        SaveParameters();
        if (MessageBox.Show(
                this,
                "将初始化固定设备号 1～5：\n" +
                $"力矩：{torqueLevel.Value:0}/15\n" +
                $"其余电机速度：" +
                $"{speedMetersPerSecondValue:0.####} m/s\n" +
                $"其余电机加速度：" +
                $"{accelerationMetersPerSecond2Value:0.####} m/s²\n" +
                $"传送带速度：" +
                $"{conveyorSpeedMetersPerSecondValue:0.####} m/s\n" +
                $"传送带加速度：" +
                $"{conveyorAccelerationMetersPerSecond2Value:0.####} m/s²\n" +
                $"普通电机轮径：{wheelMm:0.00} mm\n" +
                $"旋转机械臂轮径：" +
                $"{RotatingArmKinematics.WheelDiameterMillimeters:0.00} mm\n" +
                $"旋转机械臂减速比：{RotatingArmKinematics.GearRatio:0.###}:1\n\n" +
                "初始化只写参数、使能并查询位置，不会主动发送运动目标。确认继续？",
                "初始化固定电机",
                MessageBoxButtons.YesNo,
                MessageBoxIcon.Warning,
                MessageBoxDefaultButton.Button2) != DialogResult.Yes)
        {
            return;
        }

        using var operation = CancellationTokenSource.CreateLinkedTokenSource(
            lifetimeCancellation.Token);
        operationCancellation = operation;
        busy = true;
        initialized = false;
        initialPositionPreset = false;
        UpdateControlState();
        var speed = checked((uint)Math.Round(
            speedMetersPerSecondValue * 10000.0,
            MidpointRounding.AwayFromZero));
        var acceleration = checked((uint)Math.Round(
            accelerationMetersPerSecond2Value * 10000.0,
            MidpointRounding.AwayFromZero));
        var conveyorSpeed = checked((uint)Math.Round(
            conveyorSpeedMetersPerSecondValue * 10000.0,
            MidpointRounding.AwayFromZero));
        var conveyorAcceleration = checked((uint)Math.Round(
            conveyorAccelerationMetersPerSecond2Value * 10000.0,
            MidpointRounding.AwayFromZero));
        var configuredCount = 0;
        try
        {
            await TryReleaseAllAsync(log: false);
            for (var deviceId = ScanIdStart;
                 deviceId <= ScanIdEnd;
                 deviceId++)
            {
                operation.Token.ThrowIfCancellationRequested();
                workState.Text = $"初始化固定电机 {deviceId}/{ScanIdEnd}…";
                var before = await QueryPositionAsync(deviceId, operation.Token);
                if (before is null)
                {
                    AddLog(
                        $"设备号 {deviceId} 暂无位置应答，" +
                        "继续下发初始化参数，随后再次查询位置。");
                }

                var wheelHundredths = GetWheelHundredthsForSlot(
                    deviceId,
                    wheelMm);
                await SendAsync(
                    MotorProtocol.BuildTorqueConfiguration(
                        deviceId,
                        (int)torqueLevel.Value,
                        motorNumber: deviceId,
                        directionBit.Checked),
                    true,
                    operation.Token);
                await Task.Delay(80, operation.Token);
                for (var repeat = 0; repeat < 3; repeat++)
                {
                    await SendAsync(
                        MotorProtocol.BuildWheelDiameter(
                            deviceId,
                            wheelHundredths),
                        true,
                        operation.Token);
                    await Task.Delay(20, operation.Token);
                }

                await SendAsync(
                    MotorProtocol.BuildSpeed(
                        IsConveyorSlot(deviceId)
                            ? conveyorSpeed
                            : speed,
                        deviceId,
                        ByteOrderMode.LittleEndian),
                    true,
                    operation.Token);
                await SendAsync(
                    MotorProtocol.BuildAcceleration(
                        IsConveyorSlot(deviceId)
                            ? conveyorAcceleration
                            : acceleration,
                        deviceId,
                        ByteOrderMode.LittleEndian),
                    true,
                    operation.Token);
                await SendAsync(
                    MotorProtocol.BuildEnable(deviceId, true),
                    true,
                    operation.Token);
                await Task.Delay(100, operation.Token);
                var after = await QueryPositionAsync(
                    deviceId,
                    operation.Token);
                if (after is null)
                {
                    AddLog(
                        $"设备号 {deviceId} 参数已发送，" +
                        "但仍没有位置应答；请检查该控制器供电和 CAN 接线。");
                    continue;
                }

                AddOrUpdateDeviceItem(
                    deviceId,
                    heartbeat: true,
                    position: after,
                    ack: true);
                configuredCount++;
                AddLog(
                    $"设备号 {deviceId} 初始化完成：力矩 {torqueLevel.Value:0}/15，" +
                    $"速度 {(IsConveyorSlot(deviceId) ? conveyorSpeed : speed) / 10000.0:0.####} m/s，" +
                    $"加速度 {(IsConveyorSlot(deviceId) ? conveyorAcceleration : acceleration) / 10000.0:0.####} m/s²，" +
                    $"位置 {after}。");
            }

            if (configuredCount == 0)
            {
                throw new InvalidOperationException(
                    "固定设备号 1～5 均没有位置反馈，无法初始化。");
            }

            initialized = true;
            RefreshMotorCards();
            workState.Text =
                $"初始化完成：{configuredCount}/5 台电机可直接运动。";
            AddLog(workState.Text);
            SaveParameters();
        }
        catch (OperationCanceledException)
        {
            AddLog("固定电机初始化已取消。");
        }
        catch (Exception exception)
        {
            AddLog($"固定电机初始化失败：{exception.Message}");
            MessageBox.Show(
                this,
                exception.Message,
                "初始化失败",
                MessageBoxButtons.OK,
                MessageBoxIcon.Error);
        }
        finally
        {
            busy = false;
            operationCancellation = null;
            UpdateControlState();
        }
    }

    private async Task TakeGoodsAsync(QuickTaskDirection direction)
    {
        await TakeGoodsStagedAsync(direction);
    }

    private async Task TakeGoodsGitVersionAsync(
        QuickTaskDirection direction)
    {
        var taskName = GetQuickTaskName("取货", direction);
        var armDirectionText = direction == QuickTaskDirection.Reverse
            ? "向后"
            : "向前";
        var conveyorDirectionText = direction == QuickTaskDirection.Reverse
            ? "反向"
            : "正向";
        if (!transport.IsConnected)
        {
            MessageBox.Show(this, "请先连接 CANable2。", "尚未连接");
            return;
        }

        if (busy)
        {
            workState.Text = "当前已有任务正在运行，请等待结束或点击“停止并释放”。";
            return;
        }

        if (!initialized)
        {
            MessageBox.Show(
                this,
                "请先点击“初始化电机”，并确认五台电机都有在线反馈。",
                "尚未初始化电机");
            return;
        }

        if (!initialPositionPreset)
        {
            MessageBox.Show(
                this,
                "请先把机械臂放到初始化位置，再点击“初始化位置”。" +
                "\n一键取货会用绝对位置 0 返回该初始点。",
                "尚未初始化位置");
            return;
        }

        var requiredDeviceIds = new[]
        {
            RightConveyorDeviceId,
            MovingArmDeviceId,
            LeftConveyorDeviceId,
            GripperDeviceId,
            RotatingArmDeviceId
        };
        var activeDeviceIds = GetActiveDeviceIds();
        var missingDeviceIds = requiredDeviceIds
            .Where(deviceId => !activeDeviceIds.Contains(deviceId))
            .ToArray();
        if (missingDeviceIds.Length > 0)
        {
            MessageBox.Show(
                this,
                $"以下电机没有在线反馈，不能执行{taskName}：\n" +
                string.Join(
                    "、",
                    missingDeviceIds.Select(deviceId =>
                        $"设备号 {deviceId}")),
                "电机不完整");
            return;
        }

        if (!string.Equals(
                gripperState,
                GripperRetractedState,
                StringComparison.Ordinal))
        {
            MessageBox.Show(
                this,
                $"当前记录的钩爪状态为“{gripperState}”。" +
                "请先把钩爪收回到初始状态。",
                "钩爪未收回");
            return;
        }

        if (!TryReadQuickTaskMotionParameters(
                out var speed,
                out var acceleration,
                out var conveyorSpeed,
                out var conveyorAcceleration,
                out var wheelHundredths,
                out var speedMillimetersPerSecond))
        {
            return;
        }

        var gripperSpeed = ScaleProtocolValue(
            speed,
            QuickTaskGripperSpeedMultiplier);
        var gripperAcceleration = ScaleProtocolValue(
            acceleration,
            QuickTaskGripperAccelerationMultiplier);
        var rotationSpeed = ScaleProtocolValue(
            speed,
            QuickTaskRotationSpeedMultiplier);
        var rotationAcceleration = ScaleProtocolValue(
            acceleration,
            QuickTaskRotationAccelerationMultiplier);
        var pickupArmStep = direction == QuickTaskDirection.Reverse
            ? $"前方 TOF 按 {PickupFrontDistanceMm:0.0} mm " +
              "计算与正向相同的距离，然后向后移动；" +
              "完成后不进行成功阈值判断，" +
              "并记录移动机械臂的实际编码位置"
            : $"前方 TOF 按 {PickupFrontDistanceMm:0.0} mm " +
              "计算运动，完成后不进行成功阈值判断，" +
              "并记录移动机械臂的实际编码位置";
        var pickupConveyorStep = direction == QuickTaskDirection.Reverse
            ? "读取左侧 TOF，使用与正向相同的距离计算，但反向运行"
            : "读取左侧 TOF，计算“当前距离 - " +
              $"{PickupLeftStopDistanceMm:0.0} mm”，正向运行";
        if (MessageBox.Show(
                this,
                "将按以下顺序自动执行：\n" +
                $"{pickupArmStep}\n" +
                "2. 钩爪伸出\n" +
                "3. 移动机械臂绝对回零，不撞后方挡板\n" +
                "4. 钩爪收回\n" +
                "5. 旋转机械臂至 -90°\n" +
                $"6. {pickupConveyorStep}\n" +
                "7. 传送带按计算距离一次性完成货物移动，不再分段补动\n\n" +
                $"其余电机速度：{speed / 10000.0:0.####} m/s\n" +
                $"钩爪速度：{gripperSpeed / 10000.0:0.####} m/s" +
                $"（{QuickTaskGripperSpeedMultiplier} 倍）\n" +
                $"钩爪加速度：" +
                $"{gripperAcceleration / 10000.0:0.####} m/s²" +
                $"（{QuickTaskGripperAccelerationMultiplier} 倍）\n" +
                $"旋转速度：{rotationSpeed / 10000.0:0.####} m/s" +
                $"（{QuickTaskRotationSpeedMultiplier} 倍）\n" +
                $"其余电机加速度：" +
                $"{acceleration / 10000.0:0.####} m/s²\n" +
                $"旋转加速度：" +
                $"{rotationAcceleration / 10000.0:0.####} m/s²" +
                $"（{QuickTaskRotationAccelerationMultiplier} 倍）\n" +
                $"传送带速度：{conveyorSpeed / 10000.0:0.####} m/s\n" +
                $"传送带加速度：" +
                $"{conveyorAcceleration / 10000.0:0.####} m/s²\n" +
                $"力矩：{torqueLevel.Value:0}/15\n\n" +
                "启动后五台电机将一直保持使能。\n" +
                "请确认路径无人、无障碍物，并保持“停止并释放”可操作。确认开始？",
                taskName,
                MessageBoxButtons.YesNo,
                MessageBoxIcon.Warning,
                MessageBoxDefaultButton.Button2) != DialogResult.Yes)
        {
            return;
        }

        using var operation = CancellationTokenSource.CreateLinkedTokenSource(
            lifetimeCancellation.Token);
        operationCancellation = operation;
        busy = true;
        SetMovingArmPickupEncoderPosition(direction, null);
        SaveParameters();
        UpdateControlState();

        var completed = false;
        try
        {
            workState.Text =
                $"{taskName}：等待前方 TOF 有效测距，机械臂保持不动…";
            var initialFront = await RequestFreshValidTofMeasurementAsync(
                tofFrontBackDeviceId,
                operation.Token);

            workState.Text = $"{taskName}：使能全部五台电机…";
            await EnableAllQuickTaskMotorsAsync(
                speed,
                rotationSpeed,
                acceleration,
                rotationAcceleration,
                conveyorSpeed,
                conveyorAcceleration,
                wheelHundredths,
                operation.Token);

            AddLog(
                $"{taskName}开始：前方起始距离 " +
                $"{initialFront.DistanceMillimeters:0.0} mm，" +
                $"机械臂将{armDirectionText}移动，" +
                $"传送带将{conveyorDirectionText}运行；" +
                "完成后不进行成功阈值判断；" +
                "五轴保持使能。");

            await MoveMovingArmToFrontDistanceAsync(
                PickupFrontDistanceMm,
                speed,
                acceleration,
                wheelHundredths,
                speedMillimetersPerSecond,
                direction,
                operation.Token,
                useGitForwardBehavior: true);

            var pickupEncoderPosition = await QueryPositionAsync(
                MovingArmDeviceId,
                operation.Token,
                recoverBlockedAxis: true)
                ?? throw new InvalidOperationException(
                    "移动机械臂到达取货点后没有位置反馈，" +
                    "不能记录送货目标。");
            SetMovingArmPickupEncoderPosition(
                direction,
                pickupEncoderPosition);
            SaveParameters();
            AddLog(
                $"{taskName}：已记录移动机械臂{armDirectionText}取货" +
                $"绝对位置 {pickupEncoderPosition}，对应送货任务将复用该编码位置。");

            workState.Text = $"{taskName}：伸出钩爪…";
            await MoveGripperStateAsync(
                extend: true,
                speed,
                acceleration,
                wheelHundredths,
                operation.Token,
                useGitForwardBehavior: true);

            workState.Text = $"{taskName}：移动机械臂绝对回零…";
            await RunConveyorWithArmMotionAsync(
                interfaceDirection:
                    -GetQuickTaskInterfaceDirection(direction),
                speed: conveyorSpeed,
                acceleration: conveyorAcceleration,
                wheelHundredths,
                armToken => ReturnMovingArmToInitialPositionAsync(
                    speed,
                    acceleration,
                    wheelHundredths,
                    armToken),
                operation.Token);

            workState.Text = $"{taskName}：收回钩爪…";
            await MoveGripperStateAsync(
                extend: false,
                speed,
                acceleration,
                wheelHundredths,
                operation.Token,
                useGitForwardBehavior: true);

            workState.Text = $"{taskName}：旋转机械臂至 -90°…";
            await RotateArmToOutputAngleAsync(
                -90.0,
                rotationSpeed,
                rotationAcceleration,
                operation.Token);

            workState.Text = $"{taskName}：传送带同步送料…";
            await RunConveyorsUntilLeftDistanceAsync(
                PickupLeftStopDistanceMm,
                direction,
                conveyorSpeed,
                conveyorAcceleration,
                wheelHundredths,
                operation.Token);

            completed = true;
            workState.Text =
                $"{taskName}完成：移动机械臂已{armDirectionText}移动" +
                "相同的计算距离，" +
                $"移动机械臂取货位置 " +
                $"{GetMovingArmPickupEncoderPosition(direction)}，" +
                $"传送带已{conveyorDirectionText}移动；五轴保持使能。";
            AddLog(workState.Text);
        }
        catch (OperationCanceledException)
        {
            workState.Text = $"{taskName}已取消，正在停止并释放电机。";
            AddLog(workState.Text);
        }
        catch (Exception exception)
        {
            workState.Text = $"{taskName}失败：{exception.Message}";
            AddLog(workState.Text);
        }
        finally
        {
            if (!completed)
            {
                SetMovingArmPickupEncoderPosition(direction, null);
                SaveParameters();
                await TryStopQuickTaskMotorsAsync();
            }

            busy = false;
            operationCancellation = null;
            UpdateControlState();
        }
    }

    private async Task TakeGoodsStagedAsync(
        QuickTaskDirection direction)
    {
        var taskName = GetQuickTaskName("取货", direction);
        var armDirectionText = direction == QuickTaskDirection.Reverse
            ? "向后"
            : "向前";
        var conveyorDirectionText = direction == QuickTaskDirection.Reverse
            ? "反向"
            : "正向";
        if (!transport.IsConnected)
        {
            MessageBox.Show(this, "请先连接 CANable2。", "尚未连接");
            return;
        }

        if (busy)
        {
            workState.Text =
                "当前已有任务正在运行，请等待结束或点击“停止并释放”。";
            return;
        }

        if (!initialized)
        {
            MessageBox.Show(
                this,
                "请先点击“初始化电机”，并确认五台电机都有在线反馈。",
                "尚未初始化电机");
            return;
        }

        if (!initialPositionPreset)
        {
            MessageBox.Show(
                this,
                "请先把机械臂放到初始化位置，再点击“初始化位置”。" +
                (direction == QuickTaskDirection.Reverse
                    ? "\n反向取货中，钩爪伸出后会按相对距离 " +
                      $"{ReversePickupReturnDistanceMm:0} mm 移动移动机械臂。"
                    : "\n一键取货会用绝对位置 0 返回该初始点。"),
                "尚未初始化位置");
            return;
        }

        var requiredDeviceIds = new[]
        {
            RightConveyorDeviceId,
            MovingArmDeviceId,
            LeftConveyorDeviceId,
            GripperDeviceId,
            RotatingArmDeviceId
        };
        var activeDeviceIds = GetActiveDeviceIds();
        var missingDeviceIds = requiredDeviceIds
            .Where(deviceId => !activeDeviceIds.Contains(deviceId))
            .ToArray();
        if (missingDeviceIds.Length > 0)
        {
            MessageBox.Show(
                this,
                $"以下电机没有在线反馈，不能执行{taskName}：\n" +
                string.Join(
                    "、",
                    missingDeviceIds.Select(deviceId =>
                        $"设备号 {deviceId}")),
                "电机不完整");
            return;
        }

        if (!TryReadQuickTaskMotionParameters(
                out var speed,
                out var acceleration,
                out var conveyorSpeed,
                out var conveyorAcceleration,
                out var wheelHundredths,
                out var speedMillimetersPerSecond))
        {
            return;
        }

        var gripperSpeed = ScaleProtocolValue(
            speed,
            QuickTaskGripperSpeedMultiplier);
        var gripperAcceleration = ScaleProtocolValue(
            acceleration,
            QuickTaskGripperAccelerationMultiplier);
        var rotationSpeed = ScaleProtocolValue(
            speed,
            QuickTaskRotationSpeedMultiplier);
        var rotationAcceleration = ScaleProtocolValue(
            acceleration,
            QuickTaskRotationAccelerationMultiplier);
        var pickupArmStep = direction == QuickTaskDirection.Reverse
            ? $"检测前方 TOF：小于 {PickupFrontDistanceMm:0.0} mm " +
              "时跳过移动机械臂定位；否则按正向相同的逻辑" +
              $"移动到 {PickupFrontDistanceMm:0.0} mm 目标，" +
              "并记录移动机械臂的实际编码位置"
            : $"前方 TOF 按 {PickupFrontDistanceMm:0.0} mm " +
              "计算运动，完成后不进行成功阈值判断，" +
              "并记录移动机械臂的实际编码位置";
        var pickupConveyorStep = direction == QuickTaskDirection.Reverse
            ? "读取左侧 TOF，使用与正向相同的距离计算，但反向运行"
            : "读取左侧 TOF，计算“当前距离 - " +
              $"{PickupLeftStopDistanceMm:0.0} mm”，正向运行";
        var pickupPreRotationAngle =
            direction == QuickTaskDirection.Reverse
                ? RotatingArmKinematics
                    .InitialLimitToReversePickupAngleDegrees
                : RotatingArmKinematics
                    .InitialLimitToForwardPickupAngleDegrees;
        var pickupReturnStep =
            direction == QuickTaskDirection.Reverse
                ? $"移动机械臂按相对距离 {ReversePickupReturnDistanceMm:0} mm 移动"
                : "移动机械臂绝对回零，不撞后方挡板";
        if (MessageBox.Show(
                this,
                "将按以下顺序自动执行：\n" +
                "1. 旋转机械臂相对当前位置 " +
                $"{pickupPreRotationAngle:+0.###;-0.###;0}°\n" +
                $"2. 钩爪预伸出 {QuickTaskGripperPreExtendCm:0.##} cm\n" +
                "3. 等待前方 TOF 恢复有效测距后，" +
                $"{pickupArmStep}\n" +
                "4. 钩爪继续伸出 8.5 cm\n" +
                $"5. {pickupReturnStep}\n" +
                "6. 钩爪收回 8.5 cm，保留预伸出量\n" +
                "7. 旋转机械臂相对当前位置 -90°\n" +
                $"8. {pickupConveyorStep}\n" +
                "9. 传送带按计算距离一次性完成货物移动，不再分段补动\n\n" +
                $"其余电机速度：{speed / 10000.0:0.####} m/s\n" +
                $"钩爪速度：{gripperSpeed / 10000.0:0.####} m/s" +
                $"（{QuickTaskGripperSpeedMultiplier} 倍）\n" +
                $"钩爪加速度：" +
                $"{gripperAcceleration / 10000.0:0.####} m/s²" +
                $"（{QuickTaskGripperAccelerationMultiplier} 倍）\n" +
                $"旋转速度：{rotationSpeed / 10000.0:0.####} m/s" +
                $"（{QuickTaskRotationSpeedMultiplier} 倍）\n" +
                $"其余电机加速度：" +
                $"{acceleration / 10000.0:0.####} m/s²\n" +
                $"旋转加速度：" +
                $"{rotationAcceleration / 10000.0:0.####} m/s²" +
                $"（{QuickTaskRotationAccelerationMultiplier} 倍）\n" +
                $"传送带速度：{conveyorSpeed / 10000.0:0.####} m/s\n" +
                $"传送带加速度：" +
                $"{conveyorAcceleration / 10000.0:0.####} m/s²\n" +
                $"力矩：{torqueLevel.Value:0}/15\n\n" +
                "各轴只在实际动作阶段使能，未使用的轴不会提前动作。\n" +
                "请确认路径无人、无障碍物，并保持“停止并释放”可操作。确认开始？",
                taskName,
                MessageBoxButtons.YesNo,
                MessageBoxIcon.Warning,
                MessageBoxDefaultButton.Button2) != DialogResult.Yes)
        {
            return;
        }

        using var operation =
            CancellationTokenSource.CreateLinkedTokenSource(
                lifetimeCancellation.Token);
        operationCancellation = operation;
        busy = true;
        SetMovingArmPickupEncoderPosition(direction, null);
        SaveParameters();
        UpdateControlState();

        var completed = false;
        try
        {
            workState.Text =
                $"{taskName}：确认传送带静止并建立动作互锁…";
            await StopConveyorPairAsync();
            await EnsureConveyorPairStoppedAsync(operation.Token);

            AddLog(
                $"{taskName}开始：" +
                $"机械臂将{armDirectionText}移动，" +
                $"传送带将{conveyorDirectionText}运行；" +
                "各轴只在实际动作阶段使能。");

            workState.Text =
                $"{taskName}：旋转机械臂相对当前位置 " +
                $"{pickupPreRotationAngle:+0.###;-0.###;0}°…";
            await EnableAxisForQuickTaskAsync(
                RotatingArmDeviceId,
                rotationSpeed,
                rotationAcceleration,
                operation.Token);
            await RotateArmByRelativeOutputAngleAsync(
                pickupPreRotationAngle,
                rotationSpeed,
                rotationAcceleration,
                operation.Token);

            workState.Text =
                $"{taskName}：钩爪预伸出 " +
                $"{QuickTaskGripperPreExtendCm:0.##} cm…";
            await EnableAxisForQuickTaskAsync(
                GripperDeviceId,
                gripperSpeed,
                gripperAcceleration,
                operation.Token);
            await MoveGripperStateAsync(
                extend: true,
                speed,
                acceleration,
                wheelHundredths,
                operation.Token,
                travelCm: QuickTaskGripperPreExtendCm);

            workState.Text =
                $"{taskName}：等待前方 TOF 有效测距，" +
                (direction == QuickTaskDirection.Reverse
                    ? $"判断是否小于 {PickupFrontDistanceMm:0.0} mm…"
                    : "取得有效值后才启动移动机械臂…");
            var initialFrontMeasurement =
                await RequestFreshValidTofMeasurementAsync(
                    tofFrontBackDeviceId,
                    operation.Token);
            var skipReversePickupArmMove =
                direction == QuickTaskDirection.Reverse &&
                initialFrontMeasurement.DistanceMillimeters <
                PickupFrontDistanceMm;
            if (skipReversePickupArmMove)
            {
                UpdateMovingArmTofDisplay(
                    initialFrontMeasurement.DistanceMillimeters);
                AddLog(
                    $"{taskName}：前方 TOF " +
                    $"{initialFrontMeasurement.DistanceMillimeters:0.0} mm " +
                    $"小于设定目标 {PickupFrontDistanceMm:0.0} mm，" +
                    "跳过移动机械臂定位，直接继续伸出钩爪。");
            }
            else
            {
                await TryStopQuickTaskMotorsAsync();
                if (direction == QuickTaskDirection.Reverse)
                {
                    await EnableAxisForQuickTaskAsync(
                        MovingArmDeviceId,
                        speed,
                        acceleration,
                        operation.Token);
                    AddLog(
                        $"{taskName}：移动机械臂使用快捷任务使能参数，" +
                        "不重复发送 0x0316 初始化帧。");
                }
                await MoveMovingArmToFrontDistanceAsync(
                    PickupFrontDistanceMm,
                    speed,
                    acceleration,
                    wheelHundredths,
                    speedMillimetersPerSecond,
                    direction,
                    operation.Token,
                    initialMeasurement: initialFrontMeasurement,
                    configureBeforeMove:
                        direction != QuickTaskDirection.Reverse);
            }

            var pickupEncoderPosition = await QueryPositionAsync(
                MovingArmDeviceId,
                operation.Token,
                recoverBlockedAxis: true)
                ?? throw new InvalidOperationException(
                    "移动机械臂到达取货点后没有位置反馈，" +
                    "不能记录送货目标。");
            SetMovingArmPickupEncoderPosition(
                direction,
                pickupEncoderPosition);
            SaveParameters();
            AddLog(
                $"{taskName}：已记录移动机械臂{armDirectionText}取货" +
                $"绝对位置 {pickupEncoderPosition}，对应送货任务将复用该编码位置。");

            workState.Text = $"{taskName}：伸出钩爪…";
            await EnableAxisForQuickTaskAsync(
                GripperDeviceId,
                gripperSpeed,
                gripperAcceleration,
                operation.Token);
            await MoveGripperStateAsync(
                extend: true,
                speed,
                acceleration,
                wheelHundredths,
                operation.Token);

            if (direction == QuickTaskDirection.Reverse)
            {
                workState.Text =
                    $"{taskName}：移动机械臂按相对距离 " +
                    $"{ReversePickupReturnDistanceMm:0} mm 移动…";
                await StopAndReleaseAxisAsync(
                    MovingArmDeviceId,
                    "移动机械臂");
                AddLog(
                    $"{taskName}：移动机械臂已清零并释放，" +
                    "按手动移动的干净状态重新配置 520 mm 目标。");
                await MoveMotorCoreAsync(
                    MovingArmDeviceId,
                    ReversePickupReturnDistanceMm / 10.0,
                    speed,
                    acceleration,
                    wheelHundredths,
                    operation.Token,
                    releaseWhenFinished: false,
                    positionTolerance:
                        QuickTaskMovingArmPositionTolerance);
            }
            else
            {
                workState.Text =
                    $"{taskName}：移动机械臂绝对回零…";
                await ReturnMovingArmToInitialPositionAsync(
                    speed,
                    acceleration,
                    wheelHundredths,
                    operation.Token);
            }

            workState.Text = $"{taskName}：收回钩爪…";
            await MoveGripperStateAsync(
                extend: false,
                speed,
                acceleration,
                wheelHundredths,
                operation.Token,
                resultState: GripperPreExtendedState);

            workState.Text =
                $"{taskName}：旋转机械臂相对当前位置 -90°…";
            await EnableAxisForQuickTaskAsync(
                RotatingArmDeviceId,
                rotationSpeed,
                rotationAcceleration,
                operation.Token);
            await RotateArmByRelativeOutputAngleAsync(
                -90.0,
                rotationSpeed,
                rotationAcceleration,
                operation.Token);
            if (direction == QuickTaskDirection.Reverse)
            {
                await EnableAxisForQuickTaskAsync(
                    RotatingArmDeviceId,
                    rotationSpeed,
                    rotationAcceleration,
                    operation.Token);
                AddLog(
                    $"{taskName}：旋转机械臂 -90° 动作完成，" +
                    "已保持使能并确认位置反馈。");
            }

            workState.Text = $"{taskName}：传送带同步送料…";
            await RunConveyorsUntilLeftDistanceAsync(
                PickupLeftStopDistanceMm,
                direction,
                conveyorSpeed,
                conveyorAcceleration,
                wheelHundredths,
                operation.Token);

            completed = true;
            workState.Text =
                $"{taskName}完成：移动机械臂已{armDirectionText}移动" +
                "相同的计算距离，" +
                $"移动机械臂取货位置 " +
                $"{GetMovingArmPickupEncoderPosition(direction)}，" +
                $"传送带已{conveyorDirectionText}移动；各阶段使能正常。";
            AddLog(workState.Text);
        }
        catch (OperationCanceledException)
        {
            workState.Text =
                $"{taskName}已取消，正在停止并释放电机。";
            AddLog(workState.Text);
        }
        catch (Exception exception)
        {
            workState.Text =
                $"{taskName}失败：{exception.Message}";
            AddLog(workState.Text);
        }
        finally
        {
            if (!completed)
            {
                SetMovingArmPickupEncoderPosition(direction, null);
                SaveParameters();
                await TryStopQuickTaskMotorsAsync();
            }

            busy = false;
            operationCancellation = null;
            UpdateControlState();
        }
    }

    private async Task DeliverGoodsAsync(QuickTaskDirection direction)
    {
        var taskName = GetQuickTaskName("送货", direction);
        var pickupTaskName = GetQuickTaskName("取货", direction);
        var returnDirectionText = direction == QuickTaskDirection.Reverse
            ? "前进"
            : "后退";
        var conveyorDirectionText = direction == QuickTaskDirection.Reverse
            ? "反方向"
            : "正方向";
        if (!transport.IsConnected)
        {
            MessageBox.Show(this, "请先连接 CANable2。", "尚未连接");
            return;
        }

        if (busy)
        {
            workState.Text =
                "当前已有任务正在运行，请等待结束或点击“停止并释放”。";
            return;
        }

        if (!initialized)
        {
            MessageBox.Show(
                this,
                "请先点击“初始化电机”，并确认五台电机都有在线反馈。",
                "尚未初始化电机");
            return;
        }

        if (!initialPositionPreset)
        {
            MessageBox.Show(
                this,
                $"{taskName}从对应{pickupTaskName}完成后的状态开始，" +
                "并会在最后返回位置 0。" +
                "\n请先把机械臂放到初始化位置，再点击“初始化位置”。",
                "尚未初始化位置");
            return;
        }

        if (!QuickTaskPickupPosition.TryGetDeliveryTarget(
                GetMovingArmPickupEncoderPosition(direction),
                out var deliveryMovingArmTarget))
        {
            MessageBox.Show(
                this,
                $"还没有记录{pickupTaskName}时的移动机械臂编码位置。" +
                $"\n请先完整执行一次“{pickupTaskName}”，再执行{taskName}。",
                "缺少取货位置");
            return;
        }

        var requiredDeviceIds = new[]
        {
            RightConveyorDeviceId,
            MovingArmDeviceId,
            LeftConveyorDeviceId,
            GripperDeviceId,
            RotatingArmDeviceId
        };
        var activeDeviceIds = GetActiveDeviceIds();
        var missingDeviceIds = requiredDeviceIds
            .Where(deviceId => !activeDeviceIds.Contains(deviceId))
            .ToArray();
        if (missingDeviceIds.Length > 0)
        {
            MessageBox.Show(
                this,
                $"以下电机没有在线反馈，不能执行{taskName}：\n" +
                string.Join(
                    "、",
                    missingDeviceIds.Select(deviceId =>
                        $"设备号 {deviceId}")),
                "电机不完整");
            return;
        }

        if (!string.Equals(
                gripperState,
                GripperRetractedState,
                StringComparison.Ordinal) &&
            !string.Equals(
                gripperState,
                GripperPreExtendedState,
                StringComparison.Ordinal))
        {
            MessageBox.Show(
                this,
                $"当前记录的钩爪状态为“{gripperState}”。" +
                $"{taskName}要求取货结束时的钩爪状态为“收回”或" +
                $"“{GripperPreExtendedState}”。",
                "钩爪状态不匹配");
            return;
        }

        if (!TryReadQuickTaskMotionParameters(
                out var speed,
                out var acceleration,
                out var conveyorSpeed,
                out var conveyorAcceleration,
                out var wheelHundredths,
                out _))
        {
            return;
        }

        var gripperSpeed = ScaleProtocolValue(
            speed,
            QuickTaskGripperSpeedMultiplier);
        var gripperAcceleration = ScaleProtocolValue(
            acceleration,
            QuickTaskGripperAccelerationMultiplier);
        var rotationSpeed = ScaleProtocolValue(
            speed,
            QuickTaskRotationSpeedMultiplier);
        var rotationAcceleration = ScaleProtocolValue(
            acceleration,
            QuickTaskRotationAccelerationMultiplier);
        var conveyorStep = direction == QuickTaskDirection.Reverse
            ? $"读取左侧 TOF，沿用 {DeliveryLeftTargetDistanceMm:0.0} mm " +
              "对应的正向计算距离，但反方向运行"
            : $"读取左侧 TOF，货物运行 {DeliveryLeftTargetDistanceMm:0.0} mm " +
              "- 初始距离，正方向运行";
        var deliveryArmSteps = direction == QuickTaskDirection.Reverse
            ? "4. 移动机械臂使用绝对目标回到位置 0\n" +
              "5. 收回钩爪\n"
            : $"4. 移动机械臂使用绝对目标到取货记录的编码位置 " +
              $"{deliveryMovingArmTarget}\n" +
              "5. 收回钩爪\n" +
              "6. 移动机械臂使用绝对目标回到位置 0\n";
        if (MessageBox.Show(
                this,
                $"{taskName}要求机械臂处于{pickupTaskName}完成姿态：" +
                "移动臂位置 0、旋转臂已相对当前位置完成 -90°、" +
                $"钩爪保留预伸出量。\n\n" +
                "将按以下顺序自动执行：\n" +
                $"1. {conveyorStep}，" +
                "传送带只运行一次，不做分段或补动，结束后不进行成功阈值判断\n" +
                $"2. 旋转机械臂相对当前位置 " +
                $"{DeliveryRotatingArmRelativeAngleDegrees:+0.0;-0.0;0}°\n" +
                "3. 伸出钩爪\n" +
                deliveryArmSteps + "\n" +
                $"其余电机速度：{speed / 10000.0:0.####} m/s\n" +
                $"钩爪速度：{gripperSpeed / 10000.0:0.####} m/s" +
                $"（{QuickTaskGripperSpeedMultiplier} 倍）\n" +
                $"钩爪加速度：" +
                $"{gripperAcceleration / 10000.0:0.####} m/s²" +
                $"（{QuickTaskGripperAccelerationMultiplier} 倍）\n" +
                $"旋转速度：{rotationSpeed / 10000.0:0.####} m/s" +
                $"（{QuickTaskRotationSpeedMultiplier} 倍）\n" +
                $"其余电机加速度：" +
                $"{acceleration / 10000.0:0.####} m/s²\n" +
                $"旋转加速度：" +
                $"{rotationAcceleration / 10000.0:0.####} m/s²" +
                $"（{QuickTaskRotationAccelerationMultiplier} 倍）\n" +
                $"传送带速度：{conveyorSpeed / 10000.0:0.####} m/s\n" +
                $"传送带加速度：" +
                $"{conveyorAcceleration / 10000.0:0.####} m/s²\n" +
                $"力矩：{torqueLevel.Value:0}/15\n\n" +
                "各轴只在实际动作阶段使能，未使用的轴不会提前动作。\n" +
                "请确认路径无人、无障碍物，并保持“停止并释放”可操作。确认开始？",
                taskName,
                MessageBoxButtons.YesNo,
                MessageBoxIcon.Warning,
                MessageBoxDefaultButton.Button2) != DialogResult.Yes)
        {
            return;
        }

        using var operation = CancellationTokenSource.CreateLinkedTokenSource(
            lifetimeCancellation.Token);
        operationCancellation = operation;
        busy = true;
        UpdateControlState();

        var completed = false;
        try
        {
            workState.Text =
                $"{taskName}：确认传送带静止并建立动作互锁…";
            await StopConveyorPairAsync();
            await EnsureConveyorPairStoppedAsync(operation.Token);

            workState.Text = $"{taskName}：传送带沿{conveyorDirectionText}调整…";
            await RunDeliveryConveyorsAndVerifyAsync(
                direction,
                conveyorSpeed,
                conveyorAcceleration,
                wheelHundredths,
                operation.Token);

            workState.Text =
                $"{taskName}：确认传送带完全停止后再旋转机械臂…";
            await StopConveyorPairAsync();
            await EnsureConveyorPairStoppedAsync(operation.Token);

            workState.Text =
                $"{taskName}：旋转机械臂相对当前位置 " +
                $"{DeliveryRotatingArmRelativeAngleDegrees:+0.0;-0.0;0}°…";
            await EnableAxisForQuickTaskAsync(
                RotatingArmDeviceId,
                rotationSpeed,
                rotationAcceleration,
                operation.Token);
            await RotateArmByRelativeOutputAngleAsync(
                DeliveryRotatingArmRelativeAngleDegrees,
                rotationSpeed,
                rotationAcceleration,
                operation.Token);

            workState.Text = $"{taskName}：伸出钩爪…";
            await EnableAxisForQuickTaskAsync(
                GripperDeviceId,
                gripperSpeed,
                gripperAcceleration,
                operation.Token);
            await MoveGripperStateAsync(
                extend: true,
                speed,
                acceleration,
                wheelHundredths,
                operation.Token);

            await TryStopQuickTaskMotorsAsync();
            if (direction == QuickTaskDirection.Reverse)
            {
                workState.Text =
                    $"{taskName}：移动机械臂前进至绝对位置 0…";
                await EnableAxisForQuickTaskAsync(
                    MovingArmDeviceId,
                    speed,
                    acceleration,
                    operation.Token);
                await ReturnMovingArmToInitialPositionAsync(
                    speed,
                    acceleration,
                    wheelHundredths,
                    operation.Token,
                    targetType: MotorProtocol.AbsoluteTarget);
            }
            else
            {
                workState.Text =
                    $"{taskName}：移动机械臂到取货位置 " +
                    $"{deliveryMovingArmTarget}…";
                await MoveMovingArmToRecordedPickupPositionAsync(
                    deliveryMovingArmTarget,
                    speed,
                    acceleration,
                    wheelHundredths,
                    direction,
                    operation.Token);
            }

            workState.Text = $"{taskName}：收回钩爪…";
            await EnableAxisForQuickTaskAsync(
                GripperDeviceId,
                gripperSpeed,
                gripperAcceleration,
                operation.Token);
            await MoveGripperStateAsync(
                extend: false,
                speed,
                acceleration,
                wheelHundredths,
                operation.Token,
                resultState: GripperPreExtendedState);

            if (direction != QuickTaskDirection.Reverse)
            {
                workState.Text =
                    $"{taskName}：移动机械臂{returnDirectionText}至绝对位置 0…";
                await ReturnMovingArmToInitialPositionAsync(
                    speed,
                    acceleration,
                    wheelHundredths,
                    operation.Token,
                    targetType: MotorProtocol.AbsoluteTarget);
            }

            completed = true;
            workState.Text =
                $"{taskName}完成：传送带" +
                (direction == QuickTaskDirection.Reverse
                    ? "已按相同距离反方向结束，"
                    : "已按正向计算距离结束，") +
                (direction == QuickTaskDirection.Reverse
                    ? "移动机械臂已在伸出钩爪后回到位置 0；"
                    : $"移动机械臂已到取货位置 " +
                      $"{deliveryMovingArmTarget} 并返回位置 0；") +
                $"钩爪保留 {QuickTaskGripperPreExtendCm:0.##} cm 伸出量；" +
                "各阶段使能正常。";
            AddLog(workState.Text);
        }
        catch (OperationCanceledException)
        {
            workState.Text = $"{taskName}已取消，正在停止并释放电机。";
            AddLog(workState.Text);
        }
        catch (Exception exception)
        {
            workState.Text = $"{taskName}失败：{exception.Message}";
            AddLog(workState.Text);
        }
        finally
        {
            if (!completed)
            {
                await TryStopQuickTaskMotorsAsync();
            }

            busy = false;
            operationCancellation = null;
            UpdateControlState();
        }
    }

    private bool TryReadQuickTaskMotionParameters(
        out uint speed,
        out uint acceleration,
        out uint conveyorSpeed,
        out uint conveyorAcceleration,
        out ushort wheelHundredths,
        out double speedMillimetersPerSecond)
    {
        speed = 0;
        acceleration = 0;
        conveyorSpeed = 0;
        conveyorAcceleration = 0;
        wheelHundredths = 0;
        speedMillimetersPerSecond = 0;
        if (!TryReadPositiveDouble(wheelDiameterMm, out var wheelMm) ||
            wheelMm > 655.35)
        {
            MessageBox.Show(
                this,
                "轮径必须是有效正数，且不能超过 655.35 mm。",
                "快捷任务参数错误");
            return false;
        }

        speed = QuickTaskBaseSpeedProtocol;
        acceleration = QuickTaskBaseAccelerationProtocol;
        conveyorSpeed = QuickTaskConveyorSpeedProtocol;
        conveyorAcceleration = QuickTaskConveyorAccelerationProtocol;
        wheelHundredths = GetWheelHundredthsForSlot(
            MovingArmDeviceId,
            wheelMm);
        speedMillimetersPerSecond = speed / 10.0;
        return true;
    }

    private static uint ScaleProtocolValue(uint value, uint multiplier)
    {
        return value > uint.MaxValue / multiplier
            ? uint.MaxValue
            : value * multiplier;
    }

    private static string GetQuickTaskName(
        string action,
        QuickTaskDirection direction)
    {
        return direction == QuickTaskDirection.Reverse
            ? $"反向{action}"
            : $"正向{action}";
    }

    private static int GetQuickTaskInterfaceDirection(
        QuickTaskDirection direction)
    {
        return direction == QuickTaskDirection.Reverse ? -1 : 1;
    }

    private int? GetMovingArmPickupEncoderPosition(
        QuickTaskDirection direction)
    {
        return direction == QuickTaskDirection.Reverse
            ? movingArmReversePickupEncoderPosition
            : movingArmPickupEncoderPosition;
    }

    private void SetMovingArmPickupEncoderPosition(
        QuickTaskDirection direction,
        int? position)
    {
        if (direction == QuickTaskDirection.Reverse)
        {
            movingArmReversePickupEncoderPosition = position;
        }
        else
        {
            movingArmPickupEncoderPosition = position;
        }
    }

    private async Task RunConveyorWithArmMotionAsync(
        int interfaceDirection,
        uint speed,
        uint acceleration,
        ushort wheelHundredths,
        Func<CancellationToken, Task> armMotion,
        CancellationToken token)
    {
        using var operation =
            CancellationTokenSource.CreateLinkedTokenSource(token);
        operation.CancelAfter(
            ArmFollowConveyorMaximumDurationMilliseconds);
        var conveyorDeviceIds = new[]
        {
            RightConveyorDeviceId,
            LeftConveyorDeviceId
        };
        var followSpeed = ScaleProtocolValue(
            speed,
            ArmFollowConveyorSpeedMultiplier);
        var followAcceleration = ScaleProtocolValue(
            acceleration,
            ArmFollowConveyorAccelerationMultiplier);
        try
        {
            foreach (var deviceId in conveyorDeviceIds)
            {
                await ConfigureAxisForQuickTaskAsync(
                    deviceId,
                    followSpeed,
                    followAcceleration,
                    wheelHundredths,
                    operation.Token);
            }

            foreach (var deviceId in conveyorDeviceIds)
            {
                await SendAsync(
                    MotorProtocol.BuildTargetPosition(
                        BuildQuickTaskRelativeTarget(
                            deviceId,
                            interfaceDirection,
                            ArmFollowConveyorMaximumTravelMm),
                        deviceId,
                        MotorProtocol.RelativeTarget,
                        ByteOrderMode.LittleEndian),
                    true,
                    operation.Token);
            }

            AddLog(
                $"机械臂伴随传送带启动：" +
                $"方向 {(interfaceDirection > 0 ? "前进" : "后退")}，" +
                $"速度 {followSpeed / 10000.0:0.####} m/s，" +
                $"加速度 {followAcceleration / 10000.0:0.####} m/s²。");
            await armMotion(operation.Token);
        }
        finally
        {
            await StopConveyorPairAsync();
            AddLog("机械臂伴随传送带已停止并释放。");
        }
    }

    private async Task RunDeliveryConveyorsAndVerifyAsync(
        QuickTaskDirection direction,
        uint speed,
        uint acceleration,
        ushort wheelHundredths,
        CancellationToken token)
    {
        var taskName = GetQuickTaskName("送货", direction);
        var initial = await RequestFreshTofMeasurementAsync(
            tofLeftDeviceId,
            token);
        if (initial is not { Valid: true })
        {
            throw new InvalidOperationException(
                $"左侧 TOF 0x{tofLeftDeviceId:X2} 没有有效测距，" +
                $"不能开始{taskName}。");
        }

        var initialDistanceMm = initial.DistanceMillimeters;
        var forwardTravelMm =
            DeliveryLeftTargetDistanceMm - initialDistanceMm;
        var cargoTravelMm = direction == QuickTaskDirection.Reverse
            ? -forwardTravelMm
            : forwardTravelMm;
        AddLog(
            $"{taskName}传送带距离：正向计算 " +
            $"{DeliveryLeftTargetDistanceMm:0.0} mm - " +
            $"初始 {initialDistanceMm:0.0} mm = " +
            $"{forwardTravelMm:+0.0;-0.0;0.0} mm；本次货物运行 " +
            $"{cargoTravelMm:+0.0;-0.0;0.0} mm。");
        workState.Text =
            $"{taskName}：传送带货物沿" +
            (direction == QuickTaskDirection.Reverse
                ? "反方向"
                : "正方向") +
            $"运行 {Math.Abs(cargoTravelMm):0.0} mm";

        if (Math.Abs(cargoTravelMm) > ConveyorDistanceToleranceMm)
        {
            await MoveConveyorPairByLeftTofAsync(
                cargoTravelMm / 10.0,
                speed,
                acceleration,
                wheelHundredths,
                token,
                releaseWhenFinished: false,
                singlePass: true,
                speedLimit: DeliveryConveyorSpeedProtocol,
                useTofPredictiveStop: false,
                fixedTofStopDistanceMm:
                    DeliveryLeftTargetDistanceMm -
                    DeliveryTofStopMarginMm,
                configureBeforeMove: false);
        }

        var final = await RequestFreshTofMeasurementAsync(
            tofLeftDeviceId,
            token);
        if (final is not { Valid: true })
        {
            AddLog(
                $"{taskName}传送带已按计算距离结束，" +
                "停止后左侧 TOF 无有效读数。");
            return;
        }

        AddLog(
            $"{taskName}传送带完成：左侧 TOF " +
            $"{final.DistanceMillimeters:0.0} mm，计算运行距离 " +
            $"{Math.Abs(cargoTravelMm):0.0} mm，" +
            "不再进行成功阈值判断。");
    }

    private async Task MoveMovingArmToRecordedPickupPositionAsync(
        int targetPosition,
        uint speed,
        uint acceleration,
        ushort wheelHundredths,
        QuickTaskDirection direction,
        CancellationToken token)
    {
        var startPosition = await QueryPositionAsync(
            MovingArmDeviceId,
            token,
            recoverBlockedAxis: true)
            ?? throw new InvalidOperationException(
                "移动机械臂没有位置反馈，不能前往取货记录位置。");
        var countsPerMillimeter =
            GetQuickTaskCountsPerMillimeter(MovingArmDeviceId);
        var travelMm =
            Math.Abs(targetPosition - startPosition) /
            Math.Max(0.1, countsPerMillimeter);
        var signedTravelMm =
            travelMm * GetQuickTaskInterfaceDirection(direction);
        AddLog(
            $"移动机械臂前往取货记录位置：{startPosition} → " +
            $"{targetPosition}，预计向" +
            (direction == QuickTaskDirection.Reverse ? "后" : "前") +
            $"移动 {travelMm:0.0} mm，" +
            "使用取货段已验证的相对距离运动。");
        AddLog(
            $"快捷任务移动机械臂改用手动移动入口，执行 " +
            $"{signedTravelMm:+0.0;-0.0;0} mm 相对目标。");
        await MoveMotorCoreAsync(
            MovingArmDeviceId,
            signedTravelMm / 10.0,
            speed,
            acceleration,
            wheelHundredths,
            token,
            releaseWhenFinished: false,
            positionTolerance: QuickTaskMovingArmPositionTolerance);
        var finalPosition = await QueryPositionAsync(
                MovingArmDeviceId,
                token,
                recoverBlockedAxis: true)
            ?? throw new InvalidOperationException(
                "移动机械臂到达取货记录位置后没有位置反馈。");
        AddLog(
            $"移动机械臂运动结束，当前位置 {finalPosition}，" +
            $"记录目标 {targetPosition}；不再进行位置阈值判断。");

        var front = await RequestFreshTofMeasurementAsync(
            tofFrontBackDeviceId,
            token);
        if (front is { Valid: true })
        {
            UpdateMovingArmTofDisplay(front.DistanceMillimeters);
            AddLog(
                $"移动机械臂复用到取货位置 {finalPosition}，" +
                $"到达后前方 TOF {front.DistanceMillimeters:0.0} mm。");
        }
        else
        {
            AddLog(
                $"移动机械臂复用到取货位置 {finalPosition}，" +
                "到达后前方 TOF 暂无可用的参考读数。");
        }
    }

    private async Task MoveMovingArmToFrontDistanceAsync(
        double targetDistanceMm,
        uint speed,
        uint acceleration,
        ushort wheelHundredths,
        double speedMillimetersPerSecond,
        QuickTaskDirection direction,
        CancellationToken token,
        bool useGitForwardBehavior = false,
        Tof8Measurement? initialMeasurement = null,
        bool configureBeforeMove = true)
    {
        _ = speedMillimetersPerSecond;
        var initial = initialMeasurement ??
            await RequestFreshValidTofMeasurementAsync(
                tofFrontBackDeviceId,
                token);

        var currentDistanceMm = initial.DistanceMillimeters;
        var requestedTravelMm = currentDistanceMm - targetDistanceMm;
        var directionText = direction == QuickTaskDirection.Reverse
            ? "向后"
            : "向前";
        if (currentDistanceMm <= targetDistanceMm)
        {
            UpdateMovingArmTofDisplay(currentDistanceMm);
            AddLog(
                $"前方 TOF 已为 {currentDistanceMm:0.0} mm，" +
                $"不大于运动计算目标 " +
                $"{targetDistanceMm:0.0} mm，" +
                $"计算出的{directionText}距离为 0，" +
                "移动机械臂保持使能。");
            return;
        }

        var signedTravelMm = direction == QuickTaskDirection.Reverse
            ? -requestedTravelMm
            : requestedTravelMm;
        AddLog(
            $"快捷任务使用正向距离计算，实际{directionText}移动：" +
            $"当前 {currentDistanceMm:0.0} mm - " +
            $"目标 {targetDistanceMm:0.0} mm = " +
            $"{directionText} {requestedTravelMm:0.0} mm；" +
            "完成后不进行成功阈值判断。");
        if (useGitForwardBehavior)
        {
            await MoveByCalibratedDistanceCoreAsync(
                MovingArmDeviceId,
                signedTravelMm,
                speed,
                acceleration,
                wheelHundredths,
                token,
                releaseWhenFinished: false,
                configureBeforeMove: configureBeforeMove);
        }
        else
        {
            workState.Text =
                $"前方 TOF {currentDistanceMm:0.0} mm，移动机械臂" +
                $"{directionText}运动…";
            AddLog(
                $"快捷任务移动机械臂改用手动移动入口，执行 " +
                $"{signedTravelMm:+0.0;-0.0;0} mm 相对目标。");
            await MoveMotorCoreAsync(
                MovingArmDeviceId,
                signedTravelMm / 10.0,
                speed,
                acceleration,
                wheelHundredths,
                token,
                releaseWhenFinished: false,
                configureBeforeMove: configureBeforeMove);
        }

        var finalMeasurement = await RequestFreshTofMeasurementAsync(
            tofFrontBackDeviceId,
            token);
        if (finalMeasurement is not { Valid: true })
        {
            AddLog(
                "快捷任务前方运动结束：移动机械臂已按计算距离完成，" +
                "最终前方 TOF 无有效读数。");
            return;
        }

        UpdateMovingArmTofDisplay(
            finalMeasurement.DistanceMillimeters);
        AddLog(
            $"快捷任务机械臂{directionText}运动结束：计算行程 " +
            $"{requestedTravelMm:0.0} mm，最终 TOF " +
            $"{finalMeasurement.DistanceMillimeters:0.0} mm，" +
            "不再进行成功阈值判断。");
    }

    private async Task MoveMovingArmToFrontDistancePredictiveExperimentalAsync(
        double targetDistanceMm,
        uint speed,
        uint acceleration,
        double speedMillimetersPerSecond,
        CancellationToken token)
    {
        var initial = await RequestFreshTofMeasurementAsync(
            tofFrontBackDeviceId,
            token);
        if (initial is not { Valid: true })
        {
            throw new InvalidOperationException(
                "移动机械臂开始前没有有效的前方 TOF 数据。");
        }

        var startPosition = await QueryPositionAsync(
            MovingArmDeviceId,
            token,
            recoverBlockedAxis: true)
            ?? throw new InvalidOperationException(
                "移动机械臂没有位置反馈，不能开始 TOF 定位。");
        var startDistanceMm = initial.DistanceMillimeters;
        var initialErrorMm = startDistanceMm - targetDistanceMm;
        if (initialErrorMm <= 0.0)
        {
            UpdateMovingArmTofDisplay(startDistanceMm);
            AddLog(
                $"前方 TOF 已在 {startDistanceMm:0.0} mm，" +
                $"小于 {targetDistanceMm:0.0} mm，无需额外运动，" +
                "移动机械臂保持使能。");
            return;
        }

        var interfaceDirection = initialErrorMm > 0 ? 1 : -1;
        var protocolDirection = GetQuickTaskProtocolDirection(
            MovingArmDeviceId,
            interfaceDirection);
        var countsPerMillimeter =
            GetQuickTaskCountsPerMillimeter(MovingArmDeviceId);
        var expectedTravelMm = Math.Abs(initialErrorMm);
        var runwayExtraMm = expectedTravelMm >= 15.0
            ? Math.Clamp(expectedTravelMm * 0.15, 8.0, 30.0)
            : 0.0;
        var initialTravelCounts = checked((int)Math.Round(
            (expectedTravelMm + runwayExtraMm) *
            countsPerMillimeter,
            MidpointRounding.AwayFromZero));
        var targetPosition = checked(
            startPosition +
            protocolDirection * Math.Max(1, initialTravelCounts));

        var timeoutSeconds = Math.Clamp(
            expectedTravelMm /
            Math.Max(1.0, speedMillimetersPerSecond) *
            1.5 +
            20.0,
            30.0,
            600.0);
        var deadline = DateTimeOffset.Now +
                       TimeSpan.FromSeconds(timeoutSeconds);
        var stopCommandIssued = false;
        var lastValidAt = DateTimeOffset.Now;
        var lastLogAt = DateTimeOffset.MinValue;
        var lastPosition = startPosition;
        var lastProgressAt = DateTimeOffset.Now;
        var previousTofDistanceMm = startDistanceMm;
        var previousTofSampleAt = DateTimeOffset.Now;
        double? filteredTofRateMmPerSecond = null;
        var accelerationMillimetersPerSecond2 =
            Math.Max(1.0, acceleration / 10.0);

        AddLog(
            $"前方 TOF 连续运动开始：" +
            $"{startDistanceMm:0.0} → {targetDistanceMm:0.0} mm，" +
            $"速度 {speedMillimetersPerSecond:0.0} mm/s，" +
            $"减速度 {accelerationMillimetersPerSecond2:0.0} mm/s²，" +
            $"初始绝对目标 {targetPosition}。");
        await SendAsync(
            MotorProtocol.BuildTargetPosition(
                targetPosition,
                MovingArmDeviceId,
                MotorProtocol.AbsoluteTarget,
                ByteOrderMode.LittleEndian),
            true,
            token);

        while (DateTimeOffset.Now < deadline)
        {
            token.ThrowIfCancellationRequested();
            await Task.Delay(MotionPollMilliseconds, token);
            var position = await QueryPositionAsync(
                MovingArmDeviceId,
                token);
            var measurement = await RequestFreshTofMeasurementAsync(
                tofFrontBackDeviceId,
                token);
            var sampledAt = DateTimeOffset.Now;
            if (position is not int currentPosition)
            {
                continue;
            }

            if (Math.Abs(currentPosition - lastPosition) > 0)
            {
                lastPosition = currentPosition;
                lastProgressAt = sampledAt;
            }

            if (measurement is not { Valid: true })
            {
                if (sampledAt - lastValidAt > TimeSpan.FromMilliseconds(800))
                {
                    throw new TimeoutException(
                        "前方 TOF 在接近过程中持续无效，已中止取货。");
                }

                await Task.Delay(MotionPollMilliseconds, token);
                continue;
            }

            lastValidAt = sampledAt;
            var currentDistance = measurement.DistanceMillimeters;
            var errorMm = currentDistance - targetDistanceMm;
            var sampleSeconds = Math.Max(
                0.001,
                (sampledAt - previousTofSampleAt).TotalSeconds);
            var measuredRateMmPerSecond =
                (previousTofDistanceMm - currentDistance) /
                sampleSeconds;
            if (measuredRateMmPerSecond > 0.1)
            {
                filteredTofRateMmPerSecond =
                    filteredTofRateMmPerSecond is double previousRate
                        ? previousRate * 0.55 +
                          measuredRateMmPerSecond * 0.45
                        : measuredRateMmPerSecond;
            }

            previousTofDistanceMm = currentDistance;
            previousTofSampleAt = sampledAt;
            var predictedSpeedMmPerSecond = Math.Clamp(
                filteredTofRateMmPerSecond ?? 0.0,
                0.0,
                speedMillimetersPerSecond * 1.25);
            var reactionTimeSeconds = 0.20;
            var brakingDistanceMm =
                predictedSpeedMmPerSecond *
                predictedSpeedMmPerSecond /
                (2.0 * accelerationMillimetersPerSecond2);
            var reactionDistanceMm =
                predictedSpeedMmPerSecond *
                reactionTimeSeconds;
            var conservativeStopLeadMm =
                brakingDistanceMm +
                reactionDistanceMm;
            var predictedStopDistanceMm =
                currentDistance - conservativeStopLeadMm;
            UpdateMovingArmTofDisplay(currentDistance);
            workState.Text =
                $"一键取货：前方 {currentDistance:0.0} mm，" +
                $"预测停车 {predictedStopDistanceMm:0.0} mm，" +
                $"目标 ≤ {targetDistanceMm:0.0} mm";

            if (currentDistance <= targetDistanceMm ||
                predictedStopDistanceMm <= targetDistanceMm)
            {
                stopCommandIssued = true;
                AddLog(
                    $"前方 TOF 预测制动停车：" +
                    $"当前 {currentDistance:0.0} mm，" +
                    $"估计速度 {predictedSpeedMmPerSecond:0.0} mm/s，" +
                    $"制动距离 {brakingDistanceMm:0.0} mm，" +
                    $"响应距离 {reactionDistanceMm:0.0} mm，" +
                    $"保守提前量 {conservativeStopLeadMm:0.0} mm，" +
                    $"预计停点 {predictedStopDistanceMm:0.0} mm，" +
                    $"目标 ≤ {targetDistanceMm:0.0} mm。");
                await SendAsync(
                    MotorProtocol.BuildTargetPosition(
                        0,
                        MovingArmDeviceId,
                        MotorProtocol.RelativeTarget,
                        ByteOrderMode.LittleEndian),
                    true,
                    token);
                break;
            }

            if (Math.Abs(currentPosition - targetPosition) <=
                PositionTolerance)
            {
                var remainingTravelMm =
                    Math.Max(
                        currentDistance - targetDistanceMm,
                        0.0) +
                    Math.Max(
                        8.0,
                        speedMillimetersPerSecond * 0.15);
                var remainingCounts = checked((int)Math.Round(
                    remainingTravelMm * countsPerMillimeter,
                    MidpointRounding.AwayFromZero));
                targetPosition = checked(
                    currentPosition +
                    protocolDirection * Math.Max(1, remainingCounts));
                AddLog(
                    $"前方 TOF 尚未小于 " +
                    $"{targetDistanceMm:0.0} mm，" +
                    $"继续前进到绝对目标 {targetPosition}。");
                await SendAsync(
                    MotorProtocol.BuildTargetPosition(
                        targetPosition,
                        MovingArmDeviceId,
                        MotorProtocol.AbsoluteTarget,
                        ByteOrderMode.LittleEndian),
                    true,
                    token);
            }

            if (sampledAt - lastLogAt >= TimeSpan.FromSeconds(1))
            {
                lastLogAt = sampledAt;
                AddLog(
                    $"前方 TOF 连续闭环：{currentDistance:0.0} mm，" +
                    $"误差 {errorMm:+0.0;-0.0;0.0} mm，" +
                    $"速度估计 {predictedSpeedMmPerSecond:0.0} mm/s，" +
                    $"制动提前量 {conservativeStopLeadMm:0.0} mm，" +
                    $"位置 {currentPosition}/{targetPosition}。");
            }

            if (sampledAt - lastProgressAt >
                    TimeSpan.FromSeconds(3) &&
                !stopCommandIssued)
            {
                throw new TimeoutException(
                    "移动机械臂在接近过程中没有产生有效位移。");
            }
        }

        if (!stopCommandIssued)
        {
            throw new TimeoutException(
                $"移动机械臂未能在允许时间内到达前方 " +
                $"{targetDistanceMm:0.0} mm 以下。");
        }

        var stopStableSamples = 0;
        var lastStopPosition = int.MinValue;
        var stopDeadline = DateTimeOffset.Now + TimeSpan.FromSeconds(8);
        while (DateTimeOffset.Now < stopDeadline)
        {
            token.ThrowIfCancellationRequested();
            await Task.Delay(MotionPollMilliseconds, token);
            var position = await QueryPositionAsync(
                MovingArmDeviceId,
                token);
            if (position is not int stoppedPosition)
            {
                stopStableSamples = 0;
                continue;
            }

            if (lastStopPosition != int.MinValue &&
                Math.Abs(stoppedPosition - lastStopPosition) <= 2)
            {
                stopStableSamples++;
            }
            else
            {
                stopStableSamples = 0;
            }

            lastStopPosition = stoppedPosition;
            if (stopStableSamples >= 3)
            {
                break;
            }
        }

        var finalMeasurement = await RequestFreshTofMeasurementAsync(
            tofFrontBackDeviceId,
            token);
        if (finalMeasurement is not { Valid: true } ||
            finalMeasurement.DistanceMillimeters >
            targetDistanceMm)
        {
            throw new TimeoutException(
                "移动机械臂停车后前方距离仍未小于 " +
                $"{targetDistanceMm:0.0} mm，当前位置为 " +
                $"{(finalMeasurement is { Valid: true }
                    ? $"{finalMeasurement.DistanceMillimeters:0.0} mm"
                    : "无效")}。");
        }

        UpdateMovingArmTofDisplay(finalMeasurement.DistanceMillimeters);
        AddLog(
            $"前方 TOF 到位：{finalMeasurement.DistanceMillimeters:0.0} mm，" +
            "连续运动完成并平滑停稳；移动机械臂保持使能。");
    }

    private async Task MoveGripperStateAsync(
        bool extend,
        uint speed,
        uint acceleration,
        ushort wheelHundredths,
        CancellationToken token,
        bool allowPhysicalStop = true,
        double? travelCm = null,
        string? resultState = null,
        bool useGitForwardBehavior = false)
    {
        var requestedTravelCm = travelCm ?? GripperTravelCm;
        var signedTravelMm =
            (extend ? 1.0 : -1.0) * requestedTravelCm * 10.0;
        var quickTaskSpeed = ScaleProtocolValue(
            speed,
            QuickTaskGripperSpeedMultiplier);
        var quickTaskAcceleration = ScaleProtocolValue(
            acceleration,
            QuickTaskGripperAccelerationMultiplier);
        var result = useGitForwardBehavior
            ? await MoveByCalibratedDistanceCoreAsync(
                GripperDeviceId,
                signedTravelMm,
                quickTaskSpeed,
                quickTaskAcceleration,
                wheelHundredths,
                token,
                releaseWhenFinished: false)
            : await MoveByCalibratedDistanceCoreAsync(
                GripperDeviceId,
                signedTravelMm,
                quickTaskSpeed,
                quickTaskAcceleration,
                wheelHundredths,
                token,
                releaseWhenFinished: false,
                recoverCommunicationError: true,
                configureBeforeMove: false);
        var canAdvance = GripperMotion.CanAdvanceToNextState(
            result.TargetReached,
            result.SelfMoved,
            allowPhysicalStop);
        if (!canAdvance)
        {
            gripperState = GripperFaultState;
            SaveParameters();
            RefreshMotorCards();
            throw new InvalidOperationException(
                $"钩爪{(extend ? "伸出" : "收回")}未达到目标位置，" +
                "已停止后续动作。");
        }

        var stoppedAtLoadOrLimit =
            !result.TargetReached && result.SelfMoved;
        gripperState = resultState ??
            (extend
                ? requestedTravelCm >= GripperTravelCm
                    ? GripperExtendedState
                    : GripperPreExtendedState
                : GripperRetractedState);
        SaveParameters();
        RefreshMotorCards();
        AddLog(stoppedAtLoadOrLimit
            ? $"钩爪{(extend ? "伸出" : "收回")}时在目标前停止；" +
              "已发生有效位移，按抓取负载或机械限位的正常情况处理，" +
              "快捷任务继续。"
            : $"钩爪状态：{gripperState}。");
    }

    private async Task ReturnMovingArmToInitialPositionAsync(
        uint speed,
        uint acceleration,
        ushort wheelHundredths,
        CancellationToken token,
        byte targetType = MotorProtocol.AbsoluteTarget)
    {
        _ = speed;
        _ = acceleration;
        _ = wheelHundredths;
        var startPosition = await QueryPositionAsync(
            MovingArmDeviceId,
            token,
            recoverBlockedAxis: true)
            ?? throw new InvalidOperationException(
                "移动机械臂没有位置反馈，无法绝对回零。");
        var countsPerMillimeter =
            GetQuickTaskCountsPerMillimeter(MovingArmDeviceId);
        var timeoutSeconds = Math.Clamp(
            Math.Abs(startPosition) /
            Math.Max(1.0, countsPerMillimeter) /
            Math.Max(1.0, speed / 10.0) +
            speed / Math.Max(1.0, acceleration) +
            15.0,
            20.0,
            600.0);
        var finalPosition = await ExecutePositionTargetAsync(
            MovingArmDeviceId,
            targetCounts: 0,
            targetType,
            toleranceCounts: PositionTolerance,
            TimeSpan.FromSeconds(timeoutSeconds),
            token);
        AddLog(
            $"移动机械臂{(targetType == MotorProtocol.HomeTarget
                ? "归零命令"
                : "绝对回零")}运动结束：{startPosition} → " +
            $"{finalPosition}，不再进行位置阈值判断。");

        var front = await RequestFreshTofMeasurementAsync(
            tofFrontBackDeviceId,
            token);
        if (front is { Valid: true })
        {
            UpdateMovingArmTofDisplay(front.DistanceMillimeters);
            AddLog(
                $"回零后的前方 TOF 参考距离：" +
                $"{front.DistanceMillimeters:0.0} mm。" +
                "位置到位以编码器绝对零点为准。");
        }
    }

    private async Task RotateArmToOutputAngleAsync(
        double outputAngleDegrees,
        uint speed,
        uint acceleration,
        CancellationToken token)
    {
        var targetCounts =
            RotatingArmKinematics.OutputAngleToCounts(outputAngleDegrees);
        var toleranceCounts = Math.Max(
            PositionTolerance,
            checked((int)Math.Round(
                RotatingArmKinematics.OutputCountsPerTurn / 360.0,
                MidpointRounding.AwayFromZero)));
        var timeoutSeconds = Math.Clamp(
            Math.Abs(targetCounts) / Math.Max(1.0, speed) +
            speed / Math.Max(1.0, acceleration) +
            20.0,
            25.0,
            600.0);
        await ExecutePositionTargetAsync(
            RotatingArmDeviceId,
            targetCounts,
            MotorProtocol.AbsoluteTarget,
            toleranceCounts,
            TimeSpan.FromSeconds(timeoutSeconds),
            token);
        AddLog(
            $"旋转机械臂到位：输出端 {outputAngleDegrees:0.###}°，" +
            $"速度 {speed / 10000.0:0.####} m/s" +
            $"（配置值 {QuickTaskRotationSpeedMultiplier} 倍），" +
            $"加速度 {acceleration / 10000.0:0.####} m/s²" +
            $"（配置值 {QuickTaskRotationAccelerationMultiplier} 倍），" +
            "保持使能。");
    }

    private async Task RotateArmByRelativeOutputAngleAsync(
        double outputAngleDegrees,
        uint speed,
        uint acceleration,
        CancellationToken token)
    {
        var targetCounts =
            RotatingArmKinematics.OutputAngleToCounts(outputAngleDegrees);
        var toleranceCounts = Math.Max(
            PositionTolerance,
            checked((int)Math.Round(
                RotatingArmKinematics.OutputCountsPerTurn / 360.0,
                MidpointRounding.AwayFromZero)));
        var timeoutSeconds = Math.Clamp(
            Math.Abs(targetCounts) / Math.Max(1.0, speed) +
            speed / Math.Max(1.0, acceleration) +
            20.0,
            25.0,
            600.0);
        await ExecutePositionTargetAsync(
            RotatingArmDeviceId,
            targetCounts,
            MotorProtocol.RelativeTarget,
            toleranceCounts,
            TimeSpan.FromSeconds(timeoutSeconds),
            token,
            acceptControllerCompletionNotice: true,
            completionToleranceCounts:
                RotatingArmKinematics.OutputAngleToCounts(3.0));
        AddLog(
            $"旋转机械臂相对运动完成：输出端 " +
            $"{outputAngleDegrees:+0.###;-0.###;0}°，" +
            $"速度 {speed / 10000.0:0.####} m/s" +
            $"（配置值 {QuickTaskRotationSpeedMultiplier} 倍），" +
            $"加速度 {acceleration / 10000.0:0.####} m/s²" +
            $"（配置值 {QuickTaskRotationAccelerationMultiplier} 倍），" +
            "保持使能。");
    }

    private async Task RunConveyorsUntilLeftDistanceAsync(
        double stopDistanceMm,
        QuickTaskDirection direction,
        uint speed,
        uint acceleration,
        ushort wheelHundredths,
        CancellationToken token)
    {
        var initial = await RequestFreshTofMeasurementAsync(
            tofLeftDeviceId,
            token);
        if (initial is not { Valid: true })
        {
            throw new InvalidOperationException(
                $"左侧 TOF 0x{tofLeftDeviceId:X2} 没有有效测距，" +
                "不能启动传送带。");
        }

        var cargoTravelMm =
            initial.DistanceMillimeters - stopDistanceMm;
        var taskName = GetQuickTaskName("取货", direction);
        var instructionDirection =
            direction == QuickTaskDirection.Reverse ? 1 : -1;
        if (cargoTravelMm <= ConveyorDistanceToleranceMm)
        {
            AddLog(
                $"左侧 TOF 已为 " +
                $"{initial.DistanceMillimeters:0.0} mm，不大于 " +
                $"{stopDistanceMm:0.0} mm，无需启动传送带。");
            return;
        }

        AddLog(
            $"{taskName}传送带距离：正向计算使用当前左侧 TOF " +
            $"{initial.DistanceMillimeters:0.0} mm - " +
            $"{stopDistanceMm:0.0} mm = 货物移动 " +
            $"{cargoTravelMm:0.0} mm；本次" +
            (direction == QuickTaskDirection.Reverse
                ? "反向"
                : "正向") +
            "运行相同距离。");
        workState.Text =
            $"{taskName}：传送带货物沿" +
            (direction == QuickTaskDirection.Reverse
                ? "反方向"
                : "正方向") +
            $"移动 {cargoTravelMm / 10.0:0.00} cm";
        await MoveConveyorPairByLeftTofAsync(
            instructionDirection * cargoTravelMm / 10.0,
            speed,
            acceleration,
            wheelHundredths,
            token,
            releaseWhenFinished: false,
            singlePass: true);

        var final = await RequestFreshTofMeasurementAsync(
            tofLeftDeviceId,
            token);
        if (final is not { Valid: true })
        {
            throw new TimeoutException(
                "传送带停止后没有有效的左侧 TOF 数据。");
        }

        AddLog(
            $"{taskName}传送带完成：左侧 TOF " +
            $"{final.DistanceMillimeters:0.0} mm，已沿" +
            (direction == QuickTaskDirection.Reverse
                ? "反方向"
                : "正方向") +
            $"运行计算距离 {cargoTravelMm:0.0} mm。");
    }

    private async Task EnableAllQuickTaskMotorsAsync(
        uint speed,
        uint rotationSpeed,
        uint acceleration,
        uint rotationAcceleration,
        uint conveyorSpeed,
        uint conveyorAcceleration,
        ushort wheelHundredths,
        CancellationToken token)
    {
        foreach (var deviceId in new[]
                 {
                     RightConveyorDeviceId,
                     MovingArmDeviceId,
                     LeftConveyorDeviceId,
                     GripperDeviceId,
                     RotatingArmDeviceId
                 })
        {
            var axisSpeed = deviceId == RotatingArmDeviceId
                ? rotationSpeed
                : IsConveyorSlot(deviceId)
                    ? conveyorSpeed
                    : IsGripperSlot(deviceId)
                        ? ScaleProtocolValue(
                            speed,
                            QuickTaskGripperSpeedMultiplier)
                        : speed;
            var axisAcceleration = deviceId == RotatingArmDeviceId
                ? rotationAcceleration
                : IsConveyorSlot(deviceId)
                    ? conveyorAcceleration
                    : IsGripperSlot(deviceId)
                        ? ScaleProtocolValue(
                            acceleration,
                            QuickTaskGripperAccelerationMultiplier)
                        : acceleration;
            var axisWheelHundredths =
                deviceId == RotatingArmDeviceId
                    ? GetWheelHundredthsForSlot(
                        deviceId,
                        RotatingArmKinematics.WheelDiameterMillimeters)
                    : wheelHundredths;
            await ConfigureAxisForQuickTaskAsync(
                deviceId,
                axisSpeed,
                axisAcceleration,
                axisWheelHundredths,
                token);
            AddLog($"设备号 {deviceId} 已使能并保持使能。");
        }
    }

    private async Task EnableAxisForQuickTaskAsync(
        int deviceId,
        uint speed,
        uint acceleration,
        CancellationToken token)
    {
        var commandStartFrame = FrameCount();
        await SendAsync(
            MotorProtocol.BuildSpeed(
                speed,
                deviceId,
                ByteOrderMode.LittleEndian),
            true,
            token);
        await SendAsync(
            MotorProtocol.BuildAcceleration(
                acceleration,
                deviceId,
                ByteOrderMode.LittleEndian),
            true,
            token);
        await SendAsync(
            MotorProtocol.BuildEnable(deviceId, enable: true),
            true,
            token);
        await Task.Delay(
            AxisEnableSettleMilliseconds,
            token);
        var position = await QueryPositionAsync(deviceId, token);
        for (var attempt = 1;
             position is null && attempt <= AxisEnableReconnectAttempts;
             attempt++)
        {
            AddLog(
                $"设备号 {deviceId} 使能后未返回位置，" +
                $"立即重连 CANable2 并重新查询" +
                $"（{attempt}/{AxisEnableReconnectAttempts}）。");
            position = await ReconnectCanAndQueryPositionAsync(
                deviceId,
                token);
        }

        if (position is null)
        {
            AddLog(
                $"设备号 {deviceId} 连续重连后仍无位置反馈，" +
                "进入完整恢复流程。");
            position = await QueryPositionAsync(
                deviceId,
                token,
                recoverBlockedAxis: true);
        }

        if (TryGetAxisMotionError(
                deviceId,
                commandStartFrame,
                out var errorCode,
                out var errorDescription))
        {
            if (errorCode == MotorProtocol.CommunicationInterruptedError &&
                position is not null)
            {
                AddLog(
                    $"设备号 {deviceId} 使能后报告 " +
                    $"0x{errorCode:X4}：{errorDescription}，但位置反馈仍有效；" +
                    "继续发送本次目标，并由后续位置与 TOF 结果确认是否执行。");
            }
            else
            {
                throw new InvalidOperationException(
                    $"设备号 {deviceId} 在快捷任务使能后返回电机错误 " +
                    $"0x{errorCode:X4}：{errorDescription}。" +
                    "已阻止下发运动目标；请先重新执行装置初始化。");
            }
        }

        if (position is null)
        {
            throw new InvalidOperationException(
                $"设备号 {deviceId} 连续 " +
                $"{AxisEnableReconnectAttempts} 次重连后仍没有位置反馈，" +
                "请检查电机控制器通信。");
        }
    }

    private async Task ConfigureAxisForQuickTaskAsync(
        int deviceId,
        uint speed,
        uint acceleration,
        ushort wheelHundredths,
        CancellationToken token)
    {
        await SendAsync(
            MotorProtocol.BuildTorqueConfiguration(
                deviceId,
                (int)torqueLevel.Value,
                motorNumber: deviceId,
                directionBit.Checked),
            true,
            token);
        await Task.Delay(CommandGapMilliseconds, token);
        for (var repeat = 0; repeat < 3; repeat++)
        {
            await SendAsync(
                MotorProtocol.BuildWheelDiameter(
                    deviceId,
                    wheelHundredths),
                true,
                token);
            await Task.Delay(ShortCommandGapMilliseconds, token);
        }

        await SendAsync(
            MotorProtocol.BuildSpeed(
                speed,
                deviceId,
                ByteOrderMode.LittleEndian),
            true,
            token);
        await SendAsync(
            MotorProtocol.BuildAcceleration(
                acceleration,
                deviceId,
                ByteOrderMode.LittleEndian),
            true,
            token);
        await SendAsync(
            MotorProtocol.BuildEnable(deviceId, enable: true),
            true,
            token);
        await Task.Delay(
            AxisEnableSettleMilliseconds,
            token);
        int? position = null;
        for (var attempt = 1;
             attempt <= AxisEnablePositionQueryAttempts;
             attempt++)
        {
            position = await QueryPositionAsync(deviceId, token);
            if (position is not null)
            {
                break;
            }

            if (attempt >= AxisEnablePositionQueryAttempts)
            {
                break;
            }

            AddLog(
                $"设备号 {deviceId} 使能并稳定 " +
                $"{AxisEnableSettleMilliseconds} ms 后未返回位置，" +
                "直接重发当前位置查询" +
                $"（下一次 {attempt + 1}/{AxisEnablePositionQueryAttempts}）。");
            await Task.Delay(50, token);
        }

        if (position is null)
        {
            throw new InvalidOperationException(
                $"设备号 {deviceId} 使能并稳定 " +
                $"{AxisEnableSettleMilliseconds} ms 后连续 " +
                $"{AxisEnablePositionQueryAttempts} 次位置查询均无应答，" +
                "请检查电机控制器通信。");
        }
    }

    private async Task<int> ExecutePositionTargetAsync(
        int deviceId,
        int targetCounts,
        byte targetType,
        int toleranceCounts,
        TimeSpan timeout,
        CancellationToken token,
        bool acceptControllerCompletionNotice = false,
        int? completionToleranceCounts = null)
    {
        var startPosition = await QueryPositionAsync(
                deviceId,
                token,
                recoverBlockedAxis: true)
            ?? throw new InvalidOperationException(
                $"设备号 {deviceId} 自动刷新固定电机后仍无位置反馈，" +
                "请复位电机控制板并重新初始化。");
        var expectedPosition = targetType == MotorProtocol.RelativeTarget
            ? checked(startPosition + targetCounts)
            : targetCounts;
        if (Math.Abs(startPosition - expectedPosition) <= toleranceCounts)
        {
            return startPosition;
        }

        var startedAt = DateTimeOffset.Now;
        var lastPosition = startPosition;
        var lastPositionChangeAt = startedAt;
        var lastPositionFeedbackAt = startedAt;
        var missedPositionFeedback = 0;
        var recoveryAttempts = 0;
        var targetStartFrame = FrameCount();
        await SendAsync(
            MotorProtocol.BuildTargetPosition(
                targetCounts,
                deviceId,
                targetType,
                ByteOrderMode.LittleEndian),
            true,
            token);

        while (DateTimeOffset.Now - startedAt < timeout)
        {
            token.ThrowIfCancellationRequested();
            await Task.Delay(MotionPollMilliseconds, token);
            var position = await QueryPositionWithRetryAsync(
                deviceId,
                token,
                attempts: 3);
            if (position is not int value)
            {
                missedPositionFeedback++;
                if (targetType == MotorProtocol.AbsoluteTarget &&
                    missedPositionFeedback >= PositionFeedbackLossLimit &&
                    recoveryAttempts < PositionQueryRecoveryAttempts &&
                    DateTimeOffset.Now - lastPositionFeedbackAt >=
                    TimeSpan.FromMilliseconds(800))
                {
                    recoveryAttempts++;
                    AddLog(
                        $"设备号 {deviceId} 运动位置反馈中断，" +
                        $"释放后重新使能并重发绝对目标" +
                        $"（{recoveryAttempts}/{PositionQueryRecoveryAttempts}）。");
                    try
                    {
                        await SendAsync(
                            MotorProtocol.BuildEnable(
                                deviceId,
                                enable: false),
                            true,
                            token);
                        await Task.Delay(
                            PositionQueryRecoveryDelayMilliseconds,
                            token);
                        await SendAsync(
                            MotorProtocol.BuildEnable(
                                deviceId,
                                enable: true),
                            true,
                            token);
                        await SendAsync(
                            MotorProtocol.BuildTargetPosition(
                                targetCounts,
                                deviceId,
                                targetType,
                                ByteOrderMode.LittleEndian),
                            true,
                            token);
                    }
                    catch (Exception exception)
                    {
                        AddLog(
                            $"设备号 {deviceId} 运动恢复失败：" +
                            $"{exception.Message}");
                    }

                    lastPositionFeedbackAt = DateTimeOffset.Now;
                    missedPositionFeedback = 0;
                }

                continue;
            }

            missedPositionFeedback = 0;
            lastPositionFeedbackAt = DateTimeOffset.Now;
            if (Math.Abs(value - expectedPosition) <= toleranceCounts)
            {
                return value;
            }

            var controllerCompletionTolerance = Math.Max(
                toleranceCounts,
                completionToleranceCounts ?? 0);
            if (acceptControllerCompletionNotice &&
                DateTimeOffset.Now - startedAt >=
                    TimeSpan.FromMilliseconds(200) &&
                Math.Abs(value - expectedPosition) <=
                    controllerCompletionTolerance &&
                FramesSince(targetStartFrame).Any(frame =>
                    frame.Id == checked((uint)(0x0100 + deviceId)) &&
                    frame.Data.Length == 2 &&
                    BinaryPrimitives.ReadUInt16LittleEndian(frame.Data) ==
                        0x1234))
            {
                var deviationCounts = value - expectedPosition;
                AddLog(
                    $"设备号 {deviceId} 收到控制器完成通知，" +
                    $"位置偏差 {deviationCounts:+0;-0;0} 个计数" +
                    (IsRotatingArmSlot(deviceId)
                        ? "，输出端偏差 " +
                          $"{RotatingArmKinematics.CountsToOutputAngle(deviationCounts):+0.000;-0.000;0.000}°"
                        : string.Empty) +
                    $"，在完成判定容差 " +
                    $"{controllerCompletionTolerance} 个计数内，继续执行。");
                return value;
            }

            if (Math.Abs(value - lastPosition) > 0)
            {
                lastPositionChangeAt = DateTimeOffset.Now;
            }
            else if (DateTimeOffset.Now - lastPositionChangeAt >
                         TimeSpan.FromMilliseconds(2500) &&
                     DateTimeOffset.Now - startedAt >
                         TimeSpan.FromMilliseconds(2000))
            {
                throw new TimeoutException(
                    $"设备号 {deviceId} 已停止但未到目标，" +
                    $"当前位置 {value}，目标 {expectedPosition}。");
            }

            lastPosition = value;
        }

        throw new TimeoutException(
            $"设备号 {deviceId} 运动超时，" +
            $"当前位置 {lastPosition}，目标 {expectedPosition}。");
    }

    private async Task<Tof8Measurement?> RequestFreshTofMeasurementAsync(
        int deviceId,
        CancellationToken token)
    {
        for (var attempt = 0; attempt < 5; attempt++)
        {
            var requestedAt = DateTimeOffset.Now;
            await SendAsync(
                Tof8Protocol.BuildMeasurementRequest(deviceId),
                false,
                token);
            var measurement = await WaitForFreshTofMeasurementAsync(
                deviceId,
                requestedAt,
                TofResponseTimeoutMilliseconds,
                token);
            if (measurement is not null)
            {
                return measurement;
            }
        }

        return null;
    }

    private async Task<Tof8Measurement> RequestFreshValidTofMeasurementAsync(
        int deviceId,
        CancellationToken token)
    {
        var waitStartedAt = DateTimeOffset.Now;
        var lastStatusLogAt = waitStartedAt;
        while (true)
        {
            var requestedAt = DateTimeOffset.Now;
            await SendAsync(
                Tof8Protocol.BuildMeasurementRequest(deviceId),
                false,
                token);
            var measurement = await WaitForFreshValidTofMeasurementAsync(
                deviceId,
                requestedAt,
                TofResponseTimeoutMilliseconds,
                token);
            if (measurement is { Valid: true })
            {
                AddLog(
                    $"TOF 0x{deviceId:X2} 已恢复有效测距 " +
                    $"{measurement.DistanceMillimeters:0.0} mm，" +
                    $"等待 {(DateTimeOffset.Now - waitStartedAt).TotalSeconds:0.0} 秒，" +
                    "继续执行移动机械臂运动。");
                return measurement;
            }

            var now = DateTimeOffset.Now;
            if (now - lastStatusLogAt >= TimeSpan.FromSeconds(1))
            {
                lastStatusLogAt = now;
                workState.Text =
                    $"等待前方 TOF 恢复有效测距 " +
                    $"{(now - waitStartedAt).TotalSeconds:0.0} 秒…";
                AddLog(
                    $"前方 TOF 0x{deviceId:X2} 仍为无效值，" +
                    $"已等待 {(now - waitStartedAt).TotalSeconds:0.0} 秒，" +
                    "移动机械臂保持不动并继续等待。");
            }
        }
    }

    private async Task<Tof8Measurement?> GetStableTofMeasurementAsync(
        int deviceId,
        int sampleCount,
        CancellationToken token)
    {
        var samples = new List<Tof8Measurement>();
        for (var index = 0; index < Math.Max(1, sampleCount); index++)
        {
            var measurement = await RequestFreshTofMeasurementAsync(
                deviceId,
                token);
            if (measurement is { Valid: true })
            {
                samples.Add(measurement);
            }

            if (index + 1 < sampleCount)
            {
                await Task.Delay(40, token);
            }
        }

        if (samples.Count == 0)
        {
            return null;
        }

        return samples
            .OrderBy(sample => sample.DistanceMillimeters)
            .ElementAt(samples.Count / 2);
    }

    private async Task<Tof8Measurement?> WaitForFreshTofMeasurementAsync(
        int deviceId,
        DateTimeOffset requestedAt,
        int timeoutMilliseconds,
        CancellationToken token)
    {
        var deadline = DateTimeOffset.Now.AddMilliseconds(
            timeoutMilliseconds);
        while (true)
        {
            var measurement = GetLatestTofMeasurement(deviceId);
            if (measurement is not null &&
                measurement.ReceivedAt >= requestedAt)
            {
                return measurement;
            }

            var remainingMilliseconds =
                (deadline - DateTimeOffset.Now).TotalMilliseconds;
            if (remainingMilliseconds <= 0.0)
            {
                return null;
            }

            await Task.Delay(
                Math.Min(
                    TofResponsePollMilliseconds,
                    Math.Max(
                        1,
                        (int)Math.Ceiling(remainingMilliseconds))),
                token);
        }
    }

    private async Task<Tof8Measurement?>
        WaitForFreshValidTofMeasurementAsync(
            int deviceId,
            DateTimeOffset requestedAt,
            int timeoutMilliseconds,
            CancellationToken token)
    {
        var deadline = DateTimeOffset.Now.AddMilliseconds(
            timeoutMilliseconds);
        while (true)
        {
            var measurement = GetLatestTofMeasurement(deviceId);
            if (measurement is { Valid: true } &&
                measurement.ReceivedAt >= requestedAt)
            {
                return measurement;
            }

            var remainingMilliseconds =
                (deadline - DateTimeOffset.Now).TotalMilliseconds;
            if (remainingMilliseconds <= 0.0)
            {
                return null;
            }

            await Task.Delay(
                Math.Min(
                    TofResponsePollMilliseconds,
                    Math.Max(
                        1,
                        (int)Math.Ceiling(remainingMilliseconds))),
                token);
        }
    }

    private int BuildQuickTaskRelativeTarget(
        int deviceId,
        int interfaceDirection,
        double distanceMm)
    {
        var countsPerMillimeter =
            GetQuickTaskCountsPerMillimeter(deviceId);
        return ConveyorMotion.RelativeTargetCounts(
            GetQuickTaskProtocolDirection(
                deviceId,
                interfaceDirection),
            distanceMm,
            countsPerMillimeter);
    }

    private double GetQuickTaskCountsPerMillimeter(int deviceId)
    {
        return countsPerMillimeterByDevice.TryGetValue(
                   deviceId,
                   out var countsPerMillimeter) &&
               countsPerMillimeter > 0
            ? countsPerMillimeter
            : RotatingArmKinematics.ProtocolCountsPerMillimeter;
    }

    private static int GetQuickTaskProtocolDirection(
        int deviceId,
        int interfaceDirection)
    {
        if (IsGripperSlot(deviceId) ||
            IsRightConveyorSlot(deviceId))
        {
            return interfaceDirection;
        }

        return -interfaceDirection;
    }

    private async Task StopConveyorPairAsync()
    {
        foreach (var deviceId in new[]
                 {
                     LeftConveyorDeviceId,
                     RightConveyorDeviceId
                 })
        {
            try
            {
                await SendAsync(
                    MotorProtocol.BuildTargetPosition(
                        0,
                        deviceId,
                        MotorProtocol.RelativeTarget,
                        ByteOrderMode.LittleEndian),
                    true,
                    CancellationToken.None);
                await SendAsync(
                    MotorProtocol.BuildEnable(deviceId, enable: false),
                    true,
                    CancellationToken.None);
            }
            catch (Exception exception)
            {
                AddLog(
                    $"停止设备号 {deviceId} 失败：{exception.Message}");
            }
        }
    }

    private async Task EnsureConveyorPairStoppedAsync(
        CancellationToken token)
    {
        var conveyorDeviceIds = new[]
        {
            LeftConveyorDeviceId,
            RightConveyorDeviceId
        };
        var previousPositions = new Dictionary<int, int>();
        DateTimeOffset? stableSince = null;
        var startedAt = DateTimeOffset.Now;
        while (DateTimeOffset.Now - startedAt <
               ConveyorStopConfirmationTimeout)
        {
            token.ThrowIfCancellationRequested();
            var stationary = true;
            foreach (var deviceId in conveyorDeviceIds)
            {
                var position = await QueryPositionOnceAsync(
                    deviceId,
                    token);
                if (position is not int value ||
                    (previousPositions.TryGetValue(
                         deviceId,
                         out var previous) &&
                     Math.Abs(value - previous) >
                     ConveyorStopPositionTolerance))
                {
                    stationary = false;
                }

                if (position is int current)
                {
                    previousPositions[deviceId] = current;
                }
            }

            if (stationary)
            {
                stableSince ??= DateTimeOffset.Now;
                if (DateTimeOffset.Now - stableSince >=
                    ConveyorStopStableDuration)
                {
                    AddLog(
                        $"传送带静止确认：设备号 " +
                        $"{LeftConveyorDeviceId} + " +
                        $"{RightConveyorDeviceId} 在 " +
                        $"{ConveyorStopStableDuration.TotalMilliseconds:0} ms " +
                        "内位置稳定，允许机械臂动作。");
                    return;
                }
            }
            else
            {
                stableSince = null;
            }

            await Task.Delay(
                ConveyorStopPollMilliseconds,
                token);
        }

        throw new TimeoutException(
            "传送带未能在规定时间内确认静止；" +
            "为避免机械臂与传送带同时运动，已阻止后续动作。");
    }

    private async Task TryStopQuickTaskMotorsAsync()
    {
        if (!transport.IsConnected)
        {
            return;
        }

        foreach (var deviceId in new[]
                 {
                     RightConveyorDeviceId,
                     MovingArmDeviceId,
                     LeftConveyorDeviceId,
                     GripperDeviceId,
                     RotatingArmDeviceId
                 })
        {
            try
            {
                await SendAsync(
                    MotorProtocol.BuildTargetPosition(
                        0,
                        deviceId,
                        MotorProtocol.RelativeTarget,
                        ByteOrderMode.LittleEndian),
                    true,
                    CancellationToken.None);
            }
            catch
            {
            }
        }

        await TryReleaseAllAsync(log: true);
    }

    private async Task MoveSelectedAsync()
    {
        if (!initialized)
        {
            AddLog("运动请求被拒绝：请先点击“初始化电机”。");
            MessageBox.Show(
                this,
                "请先点击“初始化电机”，完成固定设备号的参数写入和位置确认。",
                "尚未初始化");
            return;
        }

        if (busy)
        {
            AddLog("运动请求被忽略：当前已有任务正在运行。");
            workState.Text = "当前已有任务正在运行，请等待结束或点击“停止并释放”。";
            return;
        }

        var isConveyor = IsConveyorSlot(selectedSlot);
        var deviceId = isConveyor
            ? RightConveyorDeviceId
            : selectedSlot;
        var deviceIds = isConveyor
            ? new[] { RightConveyorDeviceId, LeftConveyorDeviceId }
            : new[] { deviceId };
        AddLog(
            $"点击运动：{(isConveyor ? "传送带" : $"电机 {selectedSlot}")}，" +
            $"设备号 {string.Join(" + ", deviceIds)}，" +
            $"力矩 {torqueLevel.Value:0}/15。");
        workState.Text =
            $"准备运动{(isConveyor ? "传送带" : $"设备号 {deviceId}")}，" +
            "请核对并确认弹窗。";
        var activeDeviceIds = GetActiveDeviceIds();
        var missingDeviceIds = deviceIds
            .Where(id => !activeDeviceIds.Contains(id))
            .ToArray();
        if (missingDeviceIds.Length > 0)
        {
            var message =
                (isConveyor
                    ? $"传送带需要设备号 {RightConveyorDeviceId} 和 " +
                      $"{LeftConveyorDeviceId} 同时在线。当前缺少："
                    : $"电机 {selectedSlot} 当前没有在线反馈，请先扫描或绑定。") +
                string.Join(
                    "、",
                    missingDeviceIds.Select(id => $"设备号 {id}"));
            AddLog(message);
            workState.Text = message;
            if (!isConveyor)
            {
                MessageBox.Show(this, message, "电机未在线");
            }

            return;
        }

        if (!TryReadMotion(
                out var distance,
                out var speed,
                out var acceleration,
                out var wheelHundredths,
                showErrorDialog: !isConveyor))
        {
            return;
        }

        Tof8Measurement? conveyorReferenceTof = null;
        if (isConveyor)
        {
            conveyorReferenceTof = await RequestFreshTofMeasurementAsync(
                tofLeftDeviceId,
                lifetimeCancellation.Token);
            if (conveyorReferenceTof is not { Valid: true })
            {
                var message =
                    $"左侧 TOF 0x{tofLeftDeviceId:X2} 没有有效测距，" +
                    "无法按货物实际位移控制传送带。请先开始 TOF 测距，" +
                    "并确认货物位于左侧 TOF 的有效范围内。";
                AddLog(message);
                workState.Text = message;
                return;
            }
        }

        var isAngleMode = IsRotatingArmSlot(deviceId);
        var isGripperMode = IsGripperSlot(deviceId);
        var motionSpeed = isAngleMode
            ? ScaleProtocolValue(speed, ManualRotationSpeedMultiplier)
            : isGripperMode
                ? ScaleProtocolValue(speed, ManualGripperSpeedMultiplier)
                : speed;
        var motionAcceleration = isAngleMode
            ? ScaleProtocolValue(
                acceleration,
                ManualRotationAccelerationMultiplier)
            : isGripperMode
                ? ScaleProtocolValue(
                    acceleration,
                    ManualGripperAccelerationMultiplier)
                : acceleration;
        var selectedGripperState =
            clawMotionState.SelectedItem as string ?? GripperRetractedState;
        var directionText = distance == 0
            ? "静止"
            : distance > 0
                ? "前进"
                : "后退";
        var actionText = isAngleMode
            ? $"旋转角度：{distance:0.###}°"
            : isGripperMode
                ? $"钩爪：{selectedGripperState}，" +
                  $"实际行程 {Math.Abs(distance):0.##} cm"
                : isConveyor
                    ? $"传送带：货物{directionText} " +
                      $"{Math.Abs(distance):0.##} cm"
                    : $"动作：{directionText} {Math.Abs(distance):0.##} cm";
        var answer = MessageBox.Show(
            this,
            (isConveyor
                ? $"执行器：传送带（设备号 " +
                  $"{RightConveyorDeviceId} + " +
                  $"{LeftConveyorDeviceId}，同步运动）\n"
                : $"设备号 {deviceId}\n") +
            $"{actionText}\n" +
            $"速度：{motionSpeed / 10000.0:0.####} m/s" +
            $"{(isAngleMode
                ? $"（界面值 {ManualRotationSpeedMultiplier} 倍）"
                : isGripperMode
                    ? $"（界面值 {ManualGripperSpeedMultiplier} 倍）"
                    : string.Empty)}\n" +
            $"加速度：{motionAcceleration / 10000.0:0.####} m/s²" +
            $"{(isAngleMode
                ? $"（界面值 {ManualRotationAccelerationMultiplier} 倍）"
                : isGripperMode
                    ? $"（界面值 {ManualGripperAccelerationMultiplier} 倍）"
                    : string.Empty)}\n" +
            $"力矩：{torqueLevel.Value:0}/15（运动前写入）\n" +
            (isConveyor
                ? $"左侧 TOF 起点：" +
                  $"{conveyorReferenceTof!.DistanceMillimeters:0.0} mm\n"
                : string.Empty) +
            $"{(isAngleMode
                ? $"角度模式按输出端角度输入，并按 " +
                  $"{RotatingArmKinematics.GearRatio:0.###}:1 减速比发送单次相对位置。"
                : isGripperMode
                    ? $"钩爪按运动状态发送 {Math.Abs(distance):0.##} cm 相对位置，" +
                      "使用当前标定比例和编码器闭环，不依赖 TOF 测距。"
                    : isConveyor
                        ? $"传送带以左侧 TOF 的读数变化作为运动距离；本次要求货物实际移动 " +
                          $"{Math.Abs(distance):0.##} cm。设备号 " +
                          $"{RightConveyorDeviceId}、" +
                          $"{LeftConveyorDeviceId} 同步运行，" +
                          "并仅在传送带参数区写入速度与加速度。"
                    : "距离模式按标定比例发送单次相对位置，运动结束后由 TOF25/26 实测并更新校准。")}确认继续？",
            "确认电机运动",
            MessageBoxButtons.YesNo,
            MessageBoxIcon.Warning,
            MessageBoxDefaultButton.Button2);
        if (answer != DialogResult.Yes)
        {
            return;
        }

        using var operation = CancellationTokenSource.CreateLinkedTokenSource(
            lifetimeCancellation.Token);
        operationCancellation = operation;
        busy = true;
        UpdateControlState();
        try
        {
            var result = isConveyor
                ? await MoveConveyorPairByLeftTofAsync(
                    distance,
                    motionSpeed,
                    motionAcceleration,
                    wheelHundredths,
                    operation.Token)
                : await MoveMotorCoreAsync(
                    deviceId,
                    distance,
                    motionSpeed,
                    motionAcceleration,
                    wheelHundredths,
                    operation.Token);
            if (IsMovingArmSlot(deviceId) && result.SelfMoved)
            {
                await UpdateMovingArmDistanceAfterMotionAsync(operation.Token);
            }

            if (isGripperMode && result.SelfMoved)
            {
                gripperState = distance > 0
                    ? GripperExtendedState
                    : GripperRetractedState;
                SaveParameters();
                RefreshMotorCards();
            }
        }
        catch (OperationCanceledException)
        {
            AddLog($"设备号 {deviceId} 运动已取消并释放。");
        }
        catch (Exception exception)
        {
            var message = (isConveyor
                ? "传送带运动未完成："
                : $"设备号 {deviceId} 运动失败：") +
                exception.Message;
            AddLog(message);
            workState.Text = message;
            if (!isConveyor)
            {
                MessageBox.Show(
                    this,
                    exception.Message,
                    "运动失败",
                    MessageBoxButtons.OK,
                    MessageBoxIcon.Error);
            }
        }
        finally
        {
            busy = false;
            operationCancellation = null;
            UpdateControlState();
        }
    }

    private async Task TestFixedMotor1DistanceAsync()
    {
        const int deviceId = SingleAxisTestDeviceId;
        if (!transport.IsConnected)
        {
            MessageBox.Show(this, "请先连接 CANable2。", "尚未连接");
            return;
        }

        if (busy)
        {
            workState.Text = "当前已有任务正在运行，请等待结束。";
            return;
        }

        if (!initialized)
        {
            MessageBox.Show(
                this,
                "请先初始化电机，再执行固定电机测试。",
                "尚未初始化电机");
            return;
        }

        if (!GetActiveDeviceIds().Contains(deviceId))
        {
            MessageBox.Show(
                this,
                "固定测试电机1（设备号 1）当前没有在线位置反馈。",
                "测试电机未在线");
            return;
        }

        if (!TryReadPositiveDouble(wheelDiameterMm, out var wheelMm) ||
            wheelMm > 655.35)
        {
            MessageBox.Show(
                this,
                "轮径必须是有效正数，且不能超过 655.35 mm。",
                "参数错误");
            return;
        }

        var wheelHundredths = GetWheelHundredthsForSlot(
            deviceId,
            wheelMm);
        if (MessageBox.Show(
                this,
                "本次只向固定测试电机1（设备号 1）发送一次相对运动，\n" +
                $"目标距离：+{SingleAxisTestDistanceMm:0.0} mm\n" +
                "速度：0.02 m/s，加速度：0.05 m/s²\n\n" +
                "其他设备不会收到运动目标。请确认该机构周围安全。确认执行？",
                "固定电机1 · 100 mm",
                MessageBoxButtons.YesNo,
                MessageBoxIcon.Warning,
                MessageBoxDefaultButton.Button2) != DialogResult.Yes)
        {
            return;
        }

        using var operation = CancellationTokenSource.CreateLinkedTokenSource(
            lifetimeCancellation.Token);
        operationCancellation = operation;
        busy = true;
        UpdateControlState();
        try
        {
            workState.Text =
                $"固定电机1测试：正在配置设备号 {deviceId}…";
            await ConfigureAxisForQuickTaskAsync(
                deviceId,
                speed: 200,
                acceleration: 500,
                wheelHundredths: wheelHundredths,
                token: operation.Token);
            var startPosition = await QueryPositionAsync(
                deviceId,
                operation.Token)
                ?? throw new InvalidOperationException(
                    $"设备号 {deviceId} 没有位置反馈。");
            await SendAsync(
                MotorProtocol.BuildTargetPosition(
                    SingleAxisTestTargetTenths,
                    deviceId,
                    MotorProtocol.RelativeTarget,
                    ByteOrderMode.LittleEndian),
                true,
                operation.Token);

            var finalPosition = startPosition;
            var deadline = DateTimeOffset.Now + TimeSpan.FromSeconds(8);
            while (DateTimeOffset.Now < deadline)
            {
                await Task.Delay(100, operation.Token);
                var position = await QueryPositionAsync(
                    deviceId,
                    operation.Token);
                if (position is not int value)
                {
                    continue;
                }

                finalPosition = value;
                if (Math.Abs(value - startPosition) >=
                    SingleAxisTestTargetTenths - PositionTolerance)
                {
                    break;
                }
            }

            var moved = Math.Abs(finalPosition - startPosition);
            workState.Text =
                $"固定电机1测试完成：目标 +" +
                $"{SingleAxisTestDistanceMm:0.0} mm，" +
                $"编码位置 {startPosition} → {finalPosition}，" +
                $"位移 {moved / 10.0:0.0} mm。";
            AddLog(workState.Text);
        }
        catch (OperationCanceledException)
        {
            AddLog("固定电机1测试已取消。");
        }
        catch (Exception exception)
        {
            workState.Text =
                $"固定电机1测试失败：{exception.Message}";
            AddLog(workState.Text);
        }
        finally
        {
            try
            {
                if (transport.IsConnected)
                {
                    await SendAsync(
                        MotorProtocol.BuildTargetPosition(
                            0,
                            deviceId,
                            MotorProtocol.RelativeTarget,
                            ByteOrderMode.LittleEndian),
                        true,
                        CancellationToken.None);
                    await SendAsync(
                        MotorProtocol.BuildEnable(deviceId, false),
                        true,
                        CancellationToken.None);
                }
            }
            catch
            {
            }

            busy = false;
            operationCancellation = null;
            UpdateControlState();
        }
    }

    private async Task InitializeDevicePositionAsync()
    {
        if (!transport.IsConnected)
        {
            MessageBox.Show(this, "请先连接 CANable2。", "尚未连接");
            return;
        }

        if (busy)
        {
            workState.Text = "当前已有任务正在运行，请等待结束。";
            return;
        }

        if (!initialized)
        {
            MessageBox.Show(
                this,
                "请先初始化电机，再执行装置初始化。",
                "尚未初始化电机");
            return;
        }

        int[] requiredDeviceIds =
        [
            MovingArmDeviceId,
            RotatingArmDeviceId,
            GripperDeviceId,
            RightConveyorDeviceId,
            LeftConveyorDeviceId
        ];
        var activeDeviceIds = GetActiveDeviceIds();
        var missingDeviceIds = requiredDeviceIds
            .Where(deviceId => !activeDeviceIds.Contains(deviceId))
            .ToArray();
        if (missingDeviceIds.Length > 0)
        {
            var message =
                "装置初始化需要移动机械臂、旋转机械臂、钩爪和左右传送带均在线，" +
                "当前缺少设备号：" +
                string.Join(
                    "、",
                    missingDeviceIds.Select(deviceId =>
                        $"0x{deviceId:X2}"));
            AddLog(message);
            workState.Text = message;
            MessageBox.Show(this, message, "电机未在线");
            return;
        }

        if (!TryReadPositiveDouble(wheelDiameterMm, out var wheelMm) ||
            wheelMm > 655.35)
        {
            MessageBox.Show(
                this,
                "轮径必须是有效正数，" +
                "且轮径不能超过 655.35 mm。",
                "参数错误");
            return;
        }

        var rotationSpeed = DeviceInitializationRotatingArmSpeedProtocol;
        var rotationAcceleration =
            DeviceInitializationRotatingArmAccelerationProtocol;
        var gripperSpeed = DeviceInitializationGripperSpeedProtocol;
        var gripperAcceleration =
            DeviceInitializationGripperAccelerationProtocol;
        var wheelHundredths = GetWheelHundredthsForSlot(
            MovingArmDeviceId,
            wheelMm);
        var rotationWheelHundredths = GetWheelHundredthsForSlot(
            RotatingArmDeviceId,
            RotatingArmKinematics.WheelDiameterMillimeters);
        var movingCountsPerMillimeter =
            GetQuickTaskCountsPerMillimeter(MovingArmDeviceId);
        var movingCommandSign = -Math.Sign(
            DeviceInitializationMovingArmDistanceCm);
        var movingTargetCounts = checked((int)Math.Round(
            movingCommandSign *
            Math.Abs(DeviceInitializationMovingArmDistanceCm) *
            10.0 *
            movingCountsPerMillimeter,
            MidpointRounding.AwayFromZero));
        var rotatingTargetCounts =
            RotatingArmKinematics.OutputAngleToCounts(
                DeviceInitializationRotatingArmAngleDegrees);
        var gripperTargetCounts = checked((int)Math.Round(
            Math.Sign(DeviceInitializationGripperDistanceCm) *
            Math.Abs(DeviceInitializationGripperDistanceCm) *
            10.0 *
            GripperMotion.CountsPerMillimeter,
            MidpointRounding.AwayFromZero));

        if (MessageBox.Show(
                this,
                "装置初始化将按以下顺序执行：\n" +
                $"1. 移动机械臂发送 " +
                $"{DeviceInitializationMovingArmDistanceCm:0.###} cm 相对目标\n" +
                $"2. 旋转机械臂发送 " +
                $"{DeviceInitializationRotatingArmAngleDegrees:0.###}° " +
                "输出端相对目标\n" +
                $"3. 钩爪发送 " +
                $"{DeviceInitializationGripperDistanceCm:0.###} cm 相对目标\n" +
                "4. 每个轴位置稳定后，同时检查最近是否出现方向正确的" +
                "持续力矩；确认运动受阻后立即停止并释放，然后继续下一轴\n" +
                "5. 三轴均到限位后，将移动机械臂、旋转机械臂、钩爪和" +
                "左右传送带当前位置全部设为 0，并重建移动机械臂 TOF 零点\n\n" +
                $"移动速度：" +
                $"{DeviceInitializationMovingArmSpeedProtocol / 10000.0:0.####} m/s\n" +
                $"移动加速度：" +
                $"{DeviceInitializationMovingArmAccelerationProtocol / 10000.0:0.####} m/s²\n" +
                $"旋转速度：{rotationSpeed / 10000.0:0.####} m/s\n" +
                $"旋转加速度：{rotationAcceleration / 10000.0:0.####} m/s²\n\n" +
                $"钩爪速度：{gripperSpeed / 10000.0:0.####} m/s\n" +
                $"钩爪加速度：{gripperAcceleration / 10000.0:0.####} m/s²\n\n" +
                "请确认机械臂路径无人、无障碍物，并保持“停止并释放”可操作。" +
                "确认开始？",
                "装置初始化",
                MessageBoxButtons.YesNo,
                MessageBoxIcon.Warning,
                MessageBoxDefaultButton.Button2) != DialogResult.Yes)
        {
            return;
        }

        using var operation = CancellationTokenSource.CreateLinkedTokenSource(
            lifetimeCancellation.Token);
        operationCancellation = operation;
        busy = true;
        UpdateControlState();
        try
        {
            AddLog(
                $"装置初始化开始：移动机械臂 " +
                $"{DeviceInitializationMovingArmDistanceCm:0.###} cm，" +
                $"旋转机械臂 " +
                $"{DeviceInitializationRotatingArmAngleDegrees:0.###}°，" +
                $"钩爪 {DeviceInitializationGripperDistanceCm:0.###} cm。");

            workState.Text = "装置初始化 1/4：移动机械臂寻找机械限位…";
            await RunAxisToMechanicalLimitAsync(
                MovingArmDeviceId,
                movingTargetCounts,
                DeviceInitializationMovingArmSpeedProtocol,
                DeviceInitializationMovingArmAccelerationProtocol,
                wheelHundredths,
                "移动机械臂",
                movingCountsPerMillimeter,
                operation.Token);

            workState.Text = "装置初始化 2/4：旋转机械臂寻找机械限位…";
            await RunAxisToMechanicalLimitAsync(
                RotatingArmDeviceId,
                rotatingTargetCounts,
                rotationSpeed,
                rotationAcceleration,
                rotationWheelHundredths,
                "旋转机械臂",
                RotatingArmKinematics.ProtocolCountsPerMillimeter,
                operation.Token);

            workState.Text =
                "装置初始化：旋转完成，正在快速重连 CANable2…";
            if (!await ReconnectCanForOperationAsync(operation.Token))
            {
                throw new InvalidOperationException(
                    "旋转机械臂完成后 CANable2 自动重连失败。");
            }

            workState.Text = "装置初始化 3/4：钩爪寻找机械限位…";
            await RunGripperInitializationWithRefreshAsync(
                GripperDeviceId,
                gripperTargetCounts,
                gripperSpeed,
                gripperAcceleration,
                wheelHundredths,
                "钩爪",
                GripperMotion.CountsPerMillimeter,
                operation.Token);

            workState.Text = "装置初始化 4/4：将所有初始轴位置设为 0…";
            await ZeroPositionsCoreAsync(
                requiredDeviceIds,
                operation.Token);
            gripperState = GripperRetractedState;
            SaveParameters();
            RefreshMotorCards();
            workState.Text =
                "装置初始化完成：移动机械臂、旋转机械臂、钩爪和左右传送带" +
                "均已在机械限位后设为位置 0。";
            AddLog(workState.Text);
        }
        catch (OperationCanceledException)
        {
            workState.Text = "装置初始化已取消，电机已停止并释放。";
            AddLog(workState.Text);
        }
        catch (Exception exception)
        {
            workState.Text = $"装置初始化失败：{exception.Message}";
            AddLog(workState.Text);
            MessageBox.Show(
                this,
                exception.Message,
                "装置初始化失败",
                MessageBoxButtons.OK,
                MessageBoxIcon.Error);
        }
        finally
        {
            busy = false;
            operationCancellation = null;
            UpdateControlState();
        }
    }

    private async Task RunGripperInitializationWithRefreshAsync(
        int deviceId,
        int targetCounts,
        uint speed,
        uint acceleration,
        ushort wheelHundredths,
        string axisName,
        double countsPerMillimeter,
        CancellationToken token)
    {
        const int maximumAttempts = 3;
        Exception? lastFailure = null;
        for (var attempt = 1;
             attempt <= maximumAttempts;
             attempt++)
        {
            if (attempt > 1)
            {
                AddLog(
                    $"钩爪位置反馈异常，执行第 {attempt - 1} 次 CAN 重连后" +
                    "重新执行钩爪初始化。");
                if (!await ReconnectCanForOperationAsync(token))
                {
                    throw new InvalidOperationException(
                        "CANable2 自动重连失败，钩爪初始化已停止。");
                }
            }

            try
            {
                await RunAxisToMechanicalLimitAsync(
                    deviceId,
                    targetCounts,
                    speed,
                    acceleration,
                    wheelHundredths,
                    axisName,
                    countsPerMillimeter,
                    token);
                return;
            }
            catch (InvalidOperationException exception)
                when (IsMissingPositionFeedbackFailure(exception))
            {
                lastFailure = exception;
                AddLog(
                    $"钩爪初始化缺少位置反馈" +
                    $"（第 {attempt}/{maximumAttempts} 次）：" +
                    exception.Message);
            }
        }

        AddLog("钩爪初始化最后一次执行 CAN 重连。");
        await ReconnectCanForOperationAsync(token);
        throw new InvalidOperationException(
            "钩爪连续重连 CAN 后仍没有位置反馈，装置初始化已停止。",
            lastFailure);
    }

    private static bool IsMissingPositionFeedbackFailure(
        InvalidOperationException exception)
    {
        return exception.Message.Contains(
                   "没有位置反馈",
                   StringComparison.Ordinal) ||
               exception.Message.Contains(
                   "无位置反馈",
                   StringComparison.Ordinal);
    }

    private async Task RunAxisToMechanicalLimitAsync(
        int deviceId,
        int targetCounts,
        uint speed,
        uint acceleration,
        ushort wheelHundredths,
        string axisName,
        double countsPerMillimeter,
        CancellationToken token)
    {
        if (targetCounts == 0)
        {
            throw new InvalidOperationException(
                $"{axisName}初始化目标换算后为 0。");
        }

        var timeout = GetDeviceInitializationMoveTimeout(
            targetCounts,
            speed,
            acceleration,
            countsPerMillimeter);
        var movementDirection = Math.Sign(targetCounts);
        var torqueThreshold = IsMovingArmSlot(deviceId)
            ? DeviceInitializationMovingArmTorqueThreshold
            : DeviceInitializationOtherTorqueThreshold;
        try
        {
            await ConfigureAxisForQuickTaskAsync(
                deviceId,
                speed,
                acceleration,
                wheelHundredths,
                token);
            var startPosition = await QueryPositionAsync(
                    deviceId,
                    token,
                    recoverBlockedAxis: true)
                ?? throw new InvalidOperationException(
                    $"{axisName}（设备号 {deviceId}）没有位置反馈。");
            var expectedPosition = checked(startPosition + targetCounts);
            var startedAt = DateTimeOffset.Now;
            var lastPosition = startPosition;
            var lastPositionChangeAt = startedAt;
            var missedPositionFeedback = 0;
            var targetStartFrame = FrameCount();

            AddLog(
                $"装置初始化：{axisName}（设备号 {deviceId}）发送相对目标 " +
                $"{targetCounts}，起始位置 {startPosition}，目标位置 " +
                $"{expectedPosition}，超时上限 {timeout.TotalSeconds:0.0} 秒。");
            await SendAsync(
                MotorProtocol.BuildTargetPosition(
                    targetCounts,
                    deviceId,
                    MotorProtocol.RelativeTarget,
                    ByteOrderMode.LittleEndian),
                true,
                token);

            while (DateTimeOffset.Now - startedAt < timeout)
            {
                token.ThrowIfCancellationRequested();
                await Task.Delay(MotionPollMilliseconds, token);
                var position = await QueryPositionWithRetryAsync(
                    deviceId,
                    token,
                    attempts: 3);
                if (position is not int value)
                {
                    missedPositionFeedback++;
                    if (missedPositionFeedback >=
                        PositionFeedbackLossLimit)
                    {
                        AddLog(
                            $"装置初始化：{axisName}连续丢失位置反馈，" +
                            "按运动受阻处理，停止并释放后继续。");
                        return;
                    }

                    continue;
                }

                missedPositionFeedback = 0;
                var moved = value - startPosition;
                var targetReached = targetCounts > 0
                    ? moved >= targetCounts - PositionTolerance
                    : moved <= targetCounts + PositionTolerance;
                if (targetReached)
                {
                    throw new InvalidOperationException(
                        $"{axisName}在碰到机械限位前已完成全部目标行程，" +
                        "当前位置不能作为初始化基准，请检查限位或方向。");
                }

                if (Math.Abs(value - lastPosition) > 2)
                {
                    lastPosition = value;
                    lastPositionChangeAt = DateTimeOffset.Now;
                    continue;
                }

                var sampledAt = DateTimeOffset.Now;
                var stoppedFor = sampledAt - lastPositionChangeAt;
                if (sampledAt - startedAt <
                        DeviceInitializationMinimumDetectionDelay ||
                    stoppedFor < DeviceInitializationPositionStableDuration)
                {
                    continue;
                }

                var directionalTorquePeak =
                    GetRecentDirectionalTorquePeak(
                        deviceId,
                        movementDirection,
                        targetStartFrame,
                        sampledAt -
                        DeviceInitializationTorqueLookback);
                var hasTorqueEvidence =
                    directionalTorquePeak >= torqueThreshold;
                var positionFallbackReached =
                    stoppedFor >=
                    DeviceInitializationNoTorqueFallbackDuration;
                if (!hasTorqueEvidence && !positionFallbackReached)
                {
                    continue;
                }

                AddLog(
                    $"装置初始化：{axisName}在位置 {value} 连续 " +
                    $"{stoppedFor.TotalMilliseconds:0} ms 无有效位移，" +
                    $"最近 {DeviceInitializationTorqueLookback.TotalMilliseconds:0} ms " +
                    $"同向力矩峰值 {directionalTorquePeak}（阈值 {torqueThreshold}），" +
                    (hasTorqueEvidence
                        ? "力矩和位置条件均满足，"
                        : "力矩已被控制器快速降载，按位置稳定兜底，") +
                    "判定已到机械限位或运动受阻，" +
                    "停止并释放后继续。");
                if (IsRotatingArmSlot(deviceId))
                {
                    var countDelta = value - (long)startPosition;
                    var outputAngleDegrees =
                        countDelta * 360.0 /
                        RotatingArmKinematics.OutputCountsPerTurn;
                    var motorAngleDegrees =
                        outputAngleDegrees *
                        RotatingArmKinematics.GearRatio;
                    AddLog(
                        $"装置初始化旋转结果：起始计数 {startPosition}，" +
                        $"限位计数 {value}，计数差 {countDelta:+0;-0;0}；" +
                        $"从起始位置到限位旋转输出端 " +
                        $"{outputAngleDegrees:+0.000;-0.000;0.000}°，" +
                        $"电机侧 {motorAngleDegrees:+0.000;-0.000;0.000}°。");
                    workState.Text =
                        $"旋转机械臂已到限位：输出端旋转 " +
                        $"{outputAngleDegrees:+0.000;-0.000;0.000}°，" +
                        "正在停止并释放。";
                }
                else if (IsGripperSlot(deviceId))
                {
                    var countDelta = value - (long)startPosition;
                    var travelCm =
                        Math.Abs(countDelta) /
                        GripperMotion.CountsPerMillimeter /
                        10.0;
                    AddLog(
                        $"装置初始化钩爪结果：起始计数 {startPosition}，" +
                        $"限位计数 {value}，计数差 " +
                        $"{countDelta:+0;-0;0}，实际行程 " +
                        $"{travelCm:0.000} cm。");
                    workState.Text =
                        $"钩爪已到限位：实际行程 {travelCm:0.000} cm，" +
                        "正在停止并释放。";
                }

                return;
            }

            throw new TimeoutException(
                $"{axisName}运行超时，已停止装置初始化。");
        }
        finally
        {
            await StopAndReleaseAxisAsync(deviceId, axisName);
        }
    }

    private static TimeSpan GetDeviceInitializationMoveTimeout(
        int targetCounts,
        uint speed,
        uint acceleration,
        double countsPerMillimeter)
    {
        if (!double.IsFinite(countsPerMillimeter) ||
            countsPerMillimeter <= 0)
        {
            throw new ArgumentOutOfRangeException(
                nameof(countsPerMillimeter));
        }

        var speedMillimetersPerSecond = Math.Max(1.0, speed / 10.0);
        var accelerationMillimetersPerSecond2 = Math.Max(
            1.0,
            acceleration / 10.0);
        var travelMillimeters =
            Math.Abs((double)targetCounts) / countsPerMillimeter;
        var seconds =
            travelMillimeters / speedMillimetersPerSecond +
            speedMillimetersPerSecond / accelerationMillimetersPerSecond2 +
            10.0;
        return TimeSpan.FromSeconds(Math.Clamp(seconds, 15.0, 600.0));
    }

    private int GetRecentDirectionalTorquePeak(
        int deviceId,
        int movementDirection,
        int firstFrameIndex,
        DateTimeOffset notBefore)
    {
        var expectedTorqueId = checked(
            MotorProtocol.TorqueFeedbackBaseId + (uint)deviceId);
        var peak = 0;
        foreach (var frame in FramesSince(firstFrameIndex))
        {
            if (frame.ReceivedAt < notBefore ||
                frame.Id != expectedTorqueId ||
                frame.Data.Length < 4)
            {
                continue;
            }

            var torque = BinaryPrimitives.ReadInt16LittleEndian(
                frame.Data.AsSpan(2, 2));
            peak = Math.Max(
                peak,
                movementDirection * torque);
        }

        return peak;
    }

    private async Task StopAndReleaseAxisAsync(
        int deviceId,
        string axisName)
    {
        if (!transport.IsConnected)
        {
            return;
        }

        try
        {
            await SendAsync(
                MotorProtocol.BuildTargetPosition(
                    0,
                    deviceId,
                    MotorProtocol.RelativeTarget,
                    ByteOrderMode.LittleEndian),
                true,
                CancellationToken.None);
        }
        catch (Exception exception)
        {
            AddLog($"{axisName}停止命令发送失败：{exception.Message}");
        }

        try
        {
            await SendAsync(
                MotorProtocol.BuildEnable(deviceId, enable: false),
                true,
                CancellationToken.None);
            // Give the controller time to process the release before the
            // next initialization axis is enabled.
            await Task.Delay(
                DeviceInitializationReleaseSettleMilliseconds,
                CancellationToken.None);
            AddLog($"{axisName}（设备号 {deviceId}）已释放。");
        }
        catch (Exception exception)
        {
            AddLog($"{axisName}释放命令发送失败：{exception.Message}");
        }
    }

    private async Task<MoveResult> MoveConveyorPairByLeftTofAsync(
        double targetDistanceCm,
        uint speed,
        uint acceleration,
        ushort wheelHundredths,
        CancellationToken token,
        bool releaseWhenFinished = true,
        bool singlePass = false,
        uint? speedLimit = null,
        bool useTofPredictiveStop = true,
        double? fixedTofStopDistanceMm = null,
        bool configureBeforeMove = true)
    {
        _ = wheelHundredths;
        var targetTravelMm = Math.Abs(targetDistanceCm) * 10.0;
        if (targetTravelMm < 0.1)
        {
            throw new ArgumentException("传送带目标距离过小。");
        }

        var startTof = await RequestFreshTofMeasurementAsync(
            tofLeftDeviceId,
            token);
        if (startTof is not { Valid: true })
        {
            throw new InvalidOperationException(
                $"左侧 TOF 0x{tofLeftDeviceId:X2} 没有有效测距，" +
                "不能按货物实际位移控制传送带。");
        }

        var startDistanceMm = startTof.DistanceMillimeters;
        SetConveyorTofReference(startDistanceMm);
        var deviceIds = new[]
        {
            RightConveyorDeviceId,
            LeftConveyorDeviceId
        };
        var startPositions = new Dictionary<int, int>();
        var finalPositions = new Dictionary<int, int?>();
        foreach (var deviceId in deviceIds)
        {
            startPositions[deviceId] = await QueryPositionAsync(
                    deviceId,
                    token)
                ?? throw new InvalidOperationException(
                    $"传送带设备号 {deviceId} 没有位置反馈，不能同步运动。");
            finalPositions[deviceId] = startPositions[deviceId];
        }

        var targetStart = FrameCount();
        var speedMillimetersPerSecond = Math.Max(1.0, speed / 10.0);
        var accelerationMillimetersPerSecond2 = Math.Max(
            1.0,
            acceleration / 10.0);
        var brakingDistanceMm =
            speedMillimetersPerSecond * speedMillimetersPerSecond /
            (2.0 * accelerationMillimetersPerSecond2);
        var currentTravelMm = 0.0;
        try
        {
            AddLog(
                "传送带左侧 TOF 距离控制开始：" +
                $"设备号 {RightConveyorDeviceId} + {LeftConveyorDeviceId}，" +
                $"货物起点 {startDistanceMm:0.0} mm，" +
                $"目标位移 {targetTravelMm:0.0} mm，" +
                $"速度 {speed / 10000.0:0.####} m/s，" +
                $"加速度 {acceleration / 10000.0:0.####} m/s²。");

            var maximumAttempts = singlePass ? 1 : 3;
            for (var correction = 0;
                 correction < maximumAttempts;
                 correction++)
            {
                var remainingTravelMm = targetTravelMm - currentTravelMm;
                if (Math.Abs(remainingTravelMm) <=
                    ConveyorDistanceToleranceMm)
                {
                    break;
                }

                if (remainingTravelMm < 0)
                {
                    throw new InvalidOperationException(
                        $"货物已移动 {currentTravelMm:0.0} mm，" +
                        $"超过目标 {targetTravelMm:0.0} mm，" +
                        "为避免反向拖动，已停止。");
                }

                var travelAtAttemptStartMm = currentTravelMm;
                // With calibration, use the same precise relative-target
                // pattern as the moving arm instead of relying on an
                // emergency stop during a 1000 mm runway command.
                var hasCalibratedTarget = deviceIds.All(deviceId =>
                    countsPerMillimeterByDevice.TryGetValue(
                        deviceId,
                        out var countsPerMillimeter) &&
                    countsPerMillimeter is > 0.1 and < 1000);
                var fastApproachReserveMm =
                    !singlePass &&
                    correction == 0 &&
                    hasCalibratedTarget
                        ? Math.Min(
                            ConveyorFastApproachReserveMm,
                            Math.Max(2.0, remainingTravelMm * 0.20))
                        : 0.0;
                var commandDistanceMm = hasCalibratedTarget
                    ? Math.Max(
                        0.1,
                        remainingTravelMm - fastApproachReserveMm)
                    : correction == 0
                        ? Math.Max(1000.0, targetTravelMm * 10.0)
                        : Math.Max(
                            20.0,
                            remainingTravelMm + (brakingDistanceMm * 4.0));
                var useSlowApproach =
                    !singlePass &&
                    (correction > 0 ||
                     (hasCalibratedTarget &&
                      commandDistanceMm <
                      remainingTravelMm - 0.1 &&
                      commandDistanceMm <= 1.0));
                var attemptSpeed = useSlowApproach
                    ? Math.Min(speed, ConveyorSlowSpeedProtocol)
                    : speed;
                if (speedLimit is uint limitedSpeed)
                {
                    attemptSpeed = Math.Min(
                        attemptSpeed,
                        limitedSpeed);
                }
                var attemptAcceleration = useSlowApproach
                    ? Math.Min(
                        acceleration,
                        ConveyorSlowAccelerationProtocol)
                    : acceleration;
                var attemptSpeedMillimetersPerSecond =
                    Math.Max(1.0, attemptSpeed / 10.0);
                var attemptAccelerationMillimetersPerSecond2 =
                    Math.Max(1.0, attemptAcceleration / 10.0);
                foreach (var deviceId in deviceIds)
                {
                    if (configureBeforeMove)
                    {
                        await SendAsync(
                            MotorProtocol.BuildTorqueConfiguration(
                                deviceId,
                                (int)torqueLevel.Value,
                                motorNumber: deviceId,
                                directionBit.Checked),
                            true,
                            token);
                        await Task.Delay(60, token);
                    }

                    await SendAsync(
                        MotorProtocol.BuildSpeed(
                            attemptSpeed,
                            deviceId,
                            ByteOrderMode.LittleEndian),
                        true,
                        token);
                    await SendAsync(
                        MotorProtocol.BuildAcceleration(
                            attemptAcceleration,
                            deviceId,
                            ByteOrderMode.LittleEndian),
                        true,
                        token);
                    await SendAsync(
                        MotorProtocol.BuildEnable(deviceId, true),
                        true,
                        token);
                    await Task.Delay(60, token);
                }

                var attemptStopLeadMm = Math.Clamp(
                    ConveyorMotion.TofStopLeadMillimeters(
                        attemptSpeedMillimetersPerSecond,
                        attemptAccelerationMillimetersPerSecond2),
                    1.0,
                    Math.Max(2.0, remainingTravelMm * 0.5));
                var interfaceDirection = Math.Sign(targetDistanceCm);
                var targetCountsByDevice = deviceIds.ToDictionary(
                    deviceId => deviceId,
                    deviceId => BuildQuickTaskRelativeTarget(
                        deviceId,
                        interfaceDirection,
                        commandDistanceMm));
                var rightTarget =
                    targetCountsByDevice[RightConveyorDeviceId];
                var leftTarget =
                    targetCountsByDevice[LeftConveyorDeviceId];
                var attemptStartedAt = DateTimeOffset.Now;
                var attemptTimeout = TimeSpan.FromSeconds(
                    Math.Clamp(
                        remainingTravelMm /
                        attemptSpeedMillimetersPerSecond +
                        attemptSpeedMillimetersPerSecond /
                        attemptAccelerationMillimetersPerSecond2 +
                        5.0,
                        5.0,
                        180.0));
                var lastValidTofAt = attemptStartedAt;
                var previousTravelMm = currentTravelMm;
                var previousSampleAt = attemptStartedAt;
                var lastObservedPositions = new Dictionary<int, int>(
                    startPositions);
                var lastPositionChangeAt = attemptStartedAt;
                var lastRunwaySentAt = attemptStartedAt;
                var lastLogAt = DateTimeOffset.MinValue;
                var bothEncodersReached = false;

                try
                {
                    AddLog(
                        $"传送带第 {correction + 1} 段运行：" +
                        (hasCalibratedTarget
                            ? $"精确目标 {commandDistanceMm:0.0}/" +
                              $"{remainingTravelMm:0.0} mm，" +
                              $"速度 {attemptSpeed / 10000.0:0.###} m/s，" +
                              $"右 {rightTarget} / 左 {leftTarget}。"
                            : $"按左侧 TOF 控制剩余 " +
                              $"{remainingTravelMm:0.0} mm。"));
                    await SendAsync(
                        MotorProtocol.BuildTargetPosition(
                            rightTarget,
                            RightConveyorDeviceId,
                            MotorProtocol.RelativeTarget,
                            ByteOrderMode.LittleEndian),
                        true,
                        token);
                    await SendAsync(
                        MotorProtocol.BuildTargetPosition(
                            leftTarget,
                            LeftConveyorDeviceId,
                            MotorProtocol.RelativeTarget,
                            ByteOrderMode.LittleEndian),
                        true,
                        token);

                    for (var attempt = 0;
                         DateTimeOffset.Now - attemptStartedAt <
                         attemptTimeout;
                         attempt++)
                    {
                        token.ThrowIfCancellationRequested();
                        var queryStartedAt = DateTimeOffset.Now;
                        await SendAsync(
                            Tof8Protocol.BuildMeasurementRequest(
                                tofLeftDeviceId),
                            false,
                            token);
                        await Task.Delay(40, token);
                        var measurement =
                            GetLatestTofMeasurement(tofLeftDeviceId);
                        var sampledAt = DateTimeOffset.Now;
                        if (measurement is null ||
                            measurement.ReceivedAt < queryStartedAt)
                        {
                            if (sampledAt - lastValidTofAt >
                                TimeSpan.FromMilliseconds(600))
                            {
                                throw new TimeoutException(
                                    $"左侧 TOF 0x{tofLeftDeviceId:X2} " +
                                    "在传送带运行中失去有效数据，已停止。");
                            }

                            continue;
                        }

                        if (measurement is { Valid: true })
                        {
                            lastValidTofAt = sampledAt;
                            currentTravelMm = Math.Abs(
                                measurement.DistanceMillimeters -
                                startDistanceMm);
                            if (fixedTofStopDistanceMm is double fixedStop &&
                                measurement.DistanceMillimeters >= fixedStop)
                            {
                                AddLog(
                                    $"传送带达到固定 TOF 停车线：" +
                                    $"{measurement.DistanceMillimeters:0.0} mm，" +
                                    $"停车线 {fixedStop:0.0} mm。");
                                break;
                            }

                            var sampleSeconds = Math.Max(
                                0.001,
                                (sampledAt - previousSampleAt)
                                .TotalSeconds);
                            var rateMmPerSecond = Math.Abs(
                                currentTravelMm - previousTravelMm) /
                                sampleSeconds;
                            previousTravelMm = currentTravelMm;
                            previousSampleAt = sampledAt;
                            var predictedTravelMm =
                                currentTravelMm +
                                (rateMmPerSecond * 0.08);
                            if (useTofPredictiveStop &&
                                predictedTravelMm >=
                                targetTravelMm - attemptStopLeadMm)
                            {
                                AddLog(
                                    $"传送带按左侧 TOF 延时预测停车：" +
                                    $"当前 {currentTravelMm:0.0} mm，" +
                                    $"预测 {predictedTravelMm:0.0} mm，" +
                                    $"目标 {targetTravelMm:0.0} mm。");
                                break;
                            }
                        }
                        else if (sampledAt - lastValidTofAt >
                                 TimeSpan.FromMilliseconds(600))
                        {
                            throw new TimeoutException(
                                $"左侧 TOF 0x{tofLeftDeviceId:X2} " +
                                "在传送带运行中失去有效数据，已停止。");
                        }

                        if (attempt % 4 == 0)
                        {
                            bothEncodersReached =
                                hasCalibratedTarget;
                            foreach (var deviceId in deviceIds)
                            {
                                var position = await QueryPositionAsync(
                                    deviceId,
                                    token);
                                finalPositions[deviceId] = position;
                                if (position is not int value)
                                {
                                    bothEncodersReached = false;
                                    continue;
                                }

                                if (Math.Abs(
                                        value -
                                        lastObservedPositions[deviceId]) >=
                                    PositionTolerance)
                                {
                                    lastObservedPositions[deviceId] = value;
                                    lastPositionChangeAt = sampledAt;
                                }

                                if (hasCalibratedTarget)
                                {
                                    var moved =
                                        value -
                                        startPositions[deviceId];
                                    var target =
                                        targetCountsByDevice[deviceId];
                                    var encoderTolerance = Math.Min(
                                        PositionTolerance,
                                        Math.Max(
                                            1,
                                            Math.Abs(target) / 4));
                                    var reached = target > 0
                                        ? moved >=
                                          target - encoderTolerance
                                        : moved <=
                                          target + encoderTolerance;
                                    bothEncodersReached &= reached;
                                }
                            }
                        }

                        if (hasCalibratedTarget &&
                            bothEncodersReached)
                        {
                            AddLog(
                                $"传送带精确目标已完成：货物 " +
                                $"{currentTravelMm:0.0}/" +
                                $"{targetTravelMm:0.0} mm。");
                            break;
                        }

                        if (!hasCalibratedTarget &&
                            sampledAt - lastPositionChangeAt >=
                                TimeSpan.FromMilliseconds(1200) &&
                            sampledAt - lastRunwaySentAt >=
                                TimeSpan.FromMilliseconds(1200))
                        {
                            await SendAsync(
                                MotorProtocol.BuildTargetPosition(
                                    rightTarget,
                                    RightConveyorDeviceId,
                                    MotorProtocol.RelativeTarget,
                                    ByteOrderMode.LittleEndian),
                                true,
                                token);
                            await SendAsync(
                                MotorProtocol.BuildTargetPosition(
                                    leftTarget,
                                    LeftConveyorDeviceId,
                                    MotorProtocol.RelativeTarget,
                                    ByteOrderMode.LittleEndian),
                                true,
                                token);
                            lastRunwaySentAt = sampledAt;
                            lastPositionChangeAt = sampledAt;
                        }

                        if (sampledAt - lastLogAt >=
                            TimeSpan.FromMilliseconds(500))
                        {
                            lastLogAt = sampledAt;
                            workState.Text =
                                $"传送带货物移动：" +
                                $"{currentTravelMm / 10.0:0.00}/" +
                                $"{targetTravelMm / 10.0:0.00} cm，" +
                                $"左侧 TOF " +
                                $"{measurement.DistanceMillimeters:0.0} mm";
                            UpdateConveyorTofDisplay(
                                measurement.DistanceMillimeters);
                        }
                    }
                }
                finally
                {
                    try
                    {
                        await StopConveyorPairAsync();
                    }
                    catch
                    {
                    }

                    if (releaseWhenFinished)
                    {
                        foreach (var deviceId in deviceIds)
                        {
                            try
                            {
                                await SendAsync(
                                    MotorProtocol.BuildEnable(
                                        deviceId,
                                        false),
                                    true,
                                    CancellationToken.None);
                            }
                            catch
                            {
                            }
                        }
                    }
                }

                await Task.Delay(220, token);
                var finalTof = await GetFreshTofMeasurementAsync(
                    tofLeftDeviceId,
                    token,
                    maximumAgeMilliseconds: 300);
                if (finalTof is not { Valid: true })
                {
                    throw new TimeoutException(
                        "传送带停止后没有有效的左侧 TOF 数据，" +
                        "无法确认货物实际位移。");
                }

                currentTravelMm = Math.Abs(
                    finalTof.DistanceMillimeters - startDistanceMm);
                UpdateConveyorTofDisplay(
                    finalTof.DistanceMillimeters);
                AddLog(
                    $"传送带停止确认：货物位移 " +
                    $"{currentTravelMm:0.0}/{targetTravelMm:0.0} mm，" +
                    $"左侧 TOF {finalTof.DistanceMillimeters:0.0} mm。");
                if (currentTravelMm - travelAtAttemptStartMm < 0.5 &&
                    Math.Abs(currentTravelMm - targetTravelMm) >
                    ConveyorDistanceToleranceMm &&
                    !hasCalibratedTarget)
                {
                    throw new TimeoutException(
                        "传送带已启动，但左侧 TOF 没检测到货物位移。" +
                        "请检查货物是否在左侧 TOF 有效范围内，" +
                        "以及传送带是否打滑。");
                }
            }
        }
        finally
        {
            try
            {
                await StopConveyorPairAsync();
            }
            catch
            {
            }

            if (releaseWhenFinished)
            {
                foreach (var deviceId in deviceIds)
                {
                    try
                    {
                        await SendAsync(
                            MotorProtocol.BuildEnable(deviceId, false),
                            true,
                            CancellationToken.None);
                    }
                    catch
                    {
                    }
                }
            }
        }

        await Task.Delay(120, token);
        var movedAny = false;
        var movedIds = new List<int>();
        foreach (var deviceId in deviceIds)
        {
            var finalPosition = await QueryPositionAsync(deviceId, token);
            finalPositions[deviceId] = finalPosition;
            if (finalPosition is int value)
            {
                UpdateDevicePosition(deviceId, value);
                var moved = Math.Abs(value - startPositions[deviceId]);
                movedAny |= moved >= PositionTolerance;
                if (moved >= PositionTolerance)
                {
                    movedIds.Add(deviceId);
                }
            }

            var hasAck = FramesSince(targetStart).Any(frame =>
                frame.Id == MotorProtocol.AckId &&
                frame.Data.Length >= 3 &&
                frame.Data[0] == 0x16 &&
                frame.Data[1] == 0x04 &&
                frame.Data[2] == deviceId);
            if (hasAck)
            {
                UpdateDeviceAck(deviceId, true);
            }
        }

        if (currentTravelMm >= 20.0)
        {
            foreach (var deviceId in deviceIds)
            {
                if (finalPositions[deviceId] is not int finalValue)
                {
                    continue;
                }

                var positionTravel =
                    Math.Abs(finalValue - startPositions[deviceId]);
                if (positionTravel < 100)
                {
                    continue;
                }

                var observedCountsPerMillimeter =
                    positionTravel / currentTravelMm;
                if (observedCountsPerMillimeter is not (> 0.1 and < 1000))
                {
                    continue;
                }

                countsPerMillimeterByDevice[deviceId] =
                    countsPerMillimeterByDevice.TryGetValue(
                        deviceId,
                        out var storedCounts)
                        ? storedCounts * 0.7 +
                          observedCountsPerMillimeter * 0.3
                        : observedCountsPerMillimeter;
                AddLog(
                    $"传送带左侧 TOF 校准：设备号 {deviceId}，" +
                    $"货物实测 {currentTravelMm:0.0} mm，" +
                    $"编码器 {positionTravel}，更新为 " +
                    $"{countsPerMillimeterByDevice[deviceId]:0.0000} counts/mm。");
            }

            SaveParameters();
        }

        AddLog(
            "传送带左侧 TOF 距离控制完成：" +
            $"货物位移 {currentTravelMm / 10.0:0.00} cm，" +
            string.Join(
                "，",
                deviceIds.Select(deviceId =>
                    $"设备 {deviceId} " +
                    $"{startPositions[deviceId]} → " +
                    $"{finalPositions[deviceId]?.ToString(CultureInfo.InvariantCulture) ?? "无反馈"}")) +
            "。");
        return new MoveResult(
            SelfMoved: movedAny,
            TargetReached: true,
            OtherMoved: false,
            MovedDeviceIds: movedIds);
    }

    private async Task<MoveResult> MoveByCalibratedDistanceCoreAsync(
        int deviceId,
        double targetDistanceMm,
        uint speed,
        uint acceleration,
        ushort wheelHundredths,
        CancellationToken token,
        bool releaseWhenFinished = true,
        int positionTolerance = PositionTolerance,
        bool recoverCommunicationError = false,
        bool configureBeforeMove = true)
    {
        _ = wheelHundredths;
        var frontBackTofId = tofFrontBackDeviceId;
        var usesTofFeedback = !IsGripperSlot(deviceId);
        Tof8Measurement? startMeasurement = null;
        if (usesTofFeedback)
        {
            startMeasurement = await GetFreshTofMeasurementAsync(
                frontBackTofId,
                token);
            if (startMeasurement is null || !startMeasurement.Valid)
            {
                throw new InvalidOperationException(
                    $"TOF {frontBackTofId} 没有有效的前后距离，无法进行距离标定。");
            }
        }

        var targetTravelMm = Math.Abs(targetDistanceMm);
        if (targetTravelMm < 0.1)
        {
            throw new ArgumentException("目标距离过小。");
        }

        var useStoredCalibration = countsPerMillimeterByDevice.TryGetValue(
            deviceId,
            out var countsPerMillimeter);
        if (!useStoredCalibration)
        {
            // First run on an axis is a calibration run.
            countsPerMillimeter = 10.0;
        }
        if (IsGripperSlot(deviceId))
        {
            countsPerMillimeter = GripperMotion.CountsPerMillimeter;
        }

        // The right conveyor is mounted opposite to the other distance axes.
        // The gripper also uses the opposite sign from its target-state mapping.
        var commandSign = IsGripperSlot(deviceId)
            ? Math.Sign(targetDistanceMm)
            : IsRightConveyorSlot(deviceId)
                ? Math.Sign(targetDistanceMm)
                : -Math.Sign(targetDistanceMm);
        var targetTenths = checked((int)Math.Round(
            commandSign * targetTravelMm * countsPerMillimeter,
            MidpointRounding.AwayFromZero));
        if (targetTenths == 0)
        {
            throw new ArgumentException("目标距离换算后为 0。");
        }

        var startPosition = await QueryPositionAsync(
                deviceId,
                token,
                recoverBlockedAxis: true)
            ?? throw new InvalidOperationException(
                $"设备号 {deviceId} 刷新固定电机后仍无位置反馈，" +
                "请复位电机控制板。");
        var operationStartFrame = FrameCount();
        if (configureBeforeMove)
        {
            await SendAsync(
                MotorProtocol.BuildTorqueConfiguration(
                    deviceId,
                    (int)torqueLevel.Value,
                    motorNumber: deviceId,
                    directionBit.Checked),
                true,
                token);
            await Task.Delay(CommandGapMilliseconds, token);
            await SendAsync(
                MotorProtocol.BuildSpeed(
                    speed,
                    deviceId,
                    ByteOrderMode.LittleEndian),
                true,
                token);
            await SendAsync(
                MotorProtocol.BuildAcceleration(
                    acceleration,
                    deviceId,
                    ByteOrderMode.LittleEndian),
                true,
                token);
            await SendAsync(
                MotorProtocol.BuildEnable(deviceId, true),
                true,
                token);
            await Task.Delay(CommandGapMilliseconds, token);
        }
        else
        {
            AddLog(
                $"设备号 {deviceId} 复用快捷任务开始时已完成的" +
                "使能和运动参数，避免重复发送 0x0316 初始化帧。");
        }
        for (var recoveryAttempt = 1;
             configureBeforeMove &&
             recoveryAttempt <= AxisConfigurationRecoveryAttempts;
             recoveryAttempt++)
        {
            if (!TryGetAxisMotionError(
                    deviceId,
                    operationStartFrame,
                    out var configurationError,
                    out var configurationErrorDescription))
            {
                break;
            }

            if (configurationError !=
                MotorProtocol.CommunicationInterruptedError)
            {
                throw new InvalidOperationException(
                    $"设备号 {deviceId} 配置后返回电机错误 " +
                    $"0x{configurationError:X4}：" +
                    configurationErrorDescription);
            }

            AddLog(
                $"设备号 {deviceId} 配置后返回 0x0108，" +
                $"按已保存 SN 自动重新初始化后继续发送目标" +
                $"（{recoveryAttempt}/{AxisConfigurationRecoveryAttempts}）。");
            if (!await RecoverAxisCommunicationAsync(deviceId, token))
            {
                throw new InvalidOperationException(
                    $"设备号 {deviceId} 在 0x0108 后自动重新初始化失败。");
            }

            await Task.Delay(
                AxisEnableSettleMilliseconds,
                token);
            operationStartFrame = FrameCount();
            await SendAsync(
                MotorProtocol.BuildSpeed(
                    speed,
                    deviceId,
                    ByteOrderMode.LittleEndian),
                true,
                token);
            await SendAsync(
                MotorProtocol.BuildAcceleration(
                    acceleration,
                    deviceId,
                    ByteOrderMode.LittleEndian),
                true,
                token);
            await SendAsync(
                MotorProtocol.BuildEnable(deviceId, true),
                true,
                token);
            await Task.Delay(
                AxisEnableSettleMilliseconds,
                token);
        }
        if (configureBeforeMove &&
            TryGetAxisMotionError(
                deviceId,
                operationStartFrame,
                out var remainingConfigurationError,
                out var remainingConfigurationDescription))
        {
            throw new InvalidOperationException(
                $"设备号 {deviceId} 连续 {AxisConfigurationRecoveryAttempts} " +
                $"次重新初始化后仍返回电机错误 " +
                $"0x{remainingConfigurationError:X4}：" +
                remainingConfigurationDescription);
        }
        if (recoverCommunicationError &&
            TryGetAxisMotionError(
                deviceId,
                operationStartFrame,
                out var communicationError,
                out var communicationDescription))
        {
            AddLog(
                $"设备号 {deviceId} 返回电机错误 " +
                $"0x{communicationError:X4}：{communicationDescription}，" +
                "开始按已保存 SN 自动重新初始化。");
            if (!await RecoverAxisCommunicationAsync(deviceId, token))
            {
                throw new InvalidOperationException(
                    $"设备号 {deviceId} 电机通信中断，" +
                    "自动重新初始化后仍未恢复。");
            }

            operationStartFrame = FrameCount();
            await SendAsync(
                MotorProtocol.BuildSpeed(
                    speed,
                    deviceId,
                    ByteOrderMode.LittleEndian),
                true,
                token);
            await SendAsync(
                MotorProtocol.BuildAcceleration(
                    acceleration,
                    deviceId,
                    ByteOrderMode.LittleEndian),
                true,
                token);
            await SendAsync(
                MotorProtocol.BuildEnable(deviceId, true),
                true,
                token);
            await Task.Delay(CommandGapMilliseconds, token);
        }
        if (recoverCommunicationError)
        {
            ThrowIfAxisMotionError(deviceId, operationStartFrame);
        }

        var speedMillimetersPerSecond = Math.Max(1.0, speed / 10.0);
        var accelerationMillimetersPerSecond2 = Math.Max(
            1.0,
            acceleration / 10.0);
        var timeout = TimeSpan.FromSeconds(
            Math.Clamp(
                targetTravelMm / speedMillimetersPerSecond +
                speedMillimetersPerSecond / accelerationMillimetersPerSecond2 +
                4.0,
                4.0,
                60.0));
        var startedAt = DateTimeOffset.Now;
        var lastPosition = startPosition;
        var lastObservedPosition = startPosition;
        var lastPositionChangeAt = startedAt;
        var observedGripperTravel = false;
        var missedPositionSamples = 0;
        var targetAcknowledgement = false;
        var targetStart = FrameCount();

        try
        {
            AddLog(
                $"单次标定距离运动：电机 0x{deviceId:X2}，" +
                $"目标 {targetDistanceMm:0.0} mm（正数前进），" +
                $"标定 {countsPerMillimeter:0.0000} counts/mm，" +
                $"目标计数 {targetTenths}。");
            await SendAsync(
                MotorProtocol.BuildTargetPosition(
                    targetTenths,
                    deviceId,
                    MotorProtocol.RelativeTarget,
                    ByteOrderMode.LittleEndian),
                true,
                token);

            while (DateTimeOffset.Now - startedAt < timeout)
            {
                token.ThrowIfCancellationRequested();
                if (recoverCommunicationError)
                {
                    ThrowIfAxisMotionError(deviceId, operationStartFrame);
                }
                await Task.Delay(MotionPollMilliseconds, token);
                var position = await QueryPositionAsync(deviceId, token);
                if (position is int value)
                {
                    missedPositionSamples = 0;
                    lastPosition = value;
                    var moved = value - startPosition;
                    var reachedByEncoder = targetTenths > 0
                        ? moved >= targetTenths - positionTolerance
                        : moved <= targetTenths + positionTolerance;
                    if (reachedByEncoder)
                    {
                        break;
                    }

                    if (IsGripperSlot(deviceId))
                    {
                        var sampledAt = DateTimeOffset.Now;
                        if (Math.Abs(value - startPosition) >=
                            PositionTolerance)
                        {
                            observedGripperTravel = true;
                        }

                        if (Math.Abs(value - lastObservedPosition) > 2)
                        {
                            lastObservedPosition = value;
                            lastPositionChangeAt = sampledAt;
                        }
                        else if (observedGripperTravel &&
                                 sampledAt - lastPositionChangeAt >=
                                 GripperPhysicalStopStableDuration)
                        {
                            AddLog(
                                $"钩爪在位置 {value} 停止，目标 {targetTenths}；" +
                                $"连续 {GripperPhysicalStopStableDuration.TotalMilliseconds:0} ms " +
                                "无位移，按负载、机械限位或运动受阻处理，" +
                                "不等待运动超时。");
                            break;
                        }
                    }
                }
                else if (++missedPositionSamples >=
                         PositionFeedbackLossLimit)
                {
                    var recoveredPosition = await QueryPositionAsync(
                        deviceId,
                        token,
                        recoverBlockedAxis: true);
                    if (recoveredPosition is int recovered)
                    {
                        lastPosition = recovered;
                        AddLog(
                            $"设备号 {deviceId} 运动反馈中断，" +
                            $"已清除未完成目标并恢复到位置 {recovered}；" +
                            "按机械受阻处理。");
                        break;
                    }

                    throw new TimeoutException(
                        $"设备号 {deviceId} 运动受阻后清除未完成目标，" +
                        "仍没有位置反馈，请复位电机控制板并重新初始化。");
                }
            }
        }
        finally
        {
            if (releaseWhenFinished)
            {
                try
                {
                    await SendAsync(
                        MotorProtocol.BuildEnable(deviceId, false),
                        true,
                        CancellationToken.None);
                }
                catch
                {
                }
            }
        }

        await Task.Delay(CommandGapMilliseconds, token);
        var finalPosition = await VerifyAxisFeedbackAfterMotionAsync(
            deviceId,
            targetStart,
            positionTolerance,
            token);
        if (finalPosition is not int finalValue)
        {
            throw new TimeoutException(
                $"设备号 {deviceId} 动作完成后自动刷新固定电机，" +
                "仍没有位置反馈。");
        }

        lastPosition = finalValue;

        var finalTof = usesTofFeedback
            ? await GetFreshTofMeasurementAsync(
                frontBackTofId,
                token,
                maximumAgeMilliseconds: 300)
            : null;
        var measuredTravelMm =
            startMeasurement is { Valid: true } &&
            finalTof is { Valid: true }
            ? Math.Abs(finalTof.DistanceMillimeters -
                       startMeasurement.DistanceMillimeters)
            : 0.0;
        if (recoverCommunicationError &&
            usesTofFeedback &&
            finalTof is { Valid: true } &&
            targetTravelMm >= 20.0 &&
            measuredTravelMm < 5.0)
        {
            throw new InvalidOperationException(
                $"设备号 {deviceId} 收到 {targetTravelMm:0.0} mm 运动目标，" +
                $"但 TOF 实测位移仅 {measuredTravelMm:0.0} mm，" +
                "已停止后续动作。请检查电机通信、机械负载和方向。");
        }
        var positionTravel = Math.Abs(lastPosition - startPosition);

        targetAcknowledgement = FramesSince(targetStart).Any(frame =>
            frame.Id == MotorProtocol.AckId &&
            frame.Data.Length >= 3 &&
            frame.Data[0] == 0x16 &&
            frame.Data[1] == 0x04 &&
            frame.Data[2] == deviceId);
        if (targetAcknowledgement)
        {
            UpdateDeviceAck(deviceId, true);
        }

        var reached = usesTofFeedback
            ? finalTof is { Valid: true } &&
              Math.Abs(measuredTravelMm - targetTravelMm) <=
              Math.Max(
                  3.0,
                  positionTolerance /
                  Math.Max(0.1, countsPerMillimeter))
            : Math.Abs(positionTravel - Math.Abs(targetTenths)) <=
              positionTolerance;

        // Never learn a new scale from a partial or timed-out move.
        // A bad sample here permanently corrupts the next relative command.
        if (reached &&
            usesTofFeedback &&
            measuredTravelMm >= 20.0 &&
            positionTravel >= 100.0)
        {
            var observedCountsPerMillimeter =
                positionTravel / measuredTravelMm;
            if (observedCountsPerMillimeter is > 0.1 and < 1000)
            {
                countsPerMillimeterByDevice[deviceId] =
                    useStoredCalibration
                        ? countsPerMillimeter * 0.7 +
                          observedCountsPerMillimeter * 0.3
                        : observedCountsPerMillimeter;
                SaveParameters();
                AddLog(
                    $"TOF 距离校准：设备号 {deviceId}，" +
                    $"实测 {measuredTravelMm:0.0} mm，" +
                    $"编码器 {positionTravel:0}，更新为 " +
                    $"{countsPerMillimeterByDevice[deviceId]:0.0000} counts/mm。");
            }
        }

        var result = new MoveResult(
            SelfMoved: positionTravel >= PositionTolerance ||
                       measuredTravelMm >= 1.0,
            TargetReached: reached,
            OtherMoved: false,
            MovedDeviceIds: []);
        UpdateDevicePosition(deviceId, lastPosition);
        AddLog(usesTofFeedback
            ? $"单次距离运动结束：目标 {targetTravelMm:0.0} mm，" +
              $"TOF 实测 {measuredTravelMm:0.0} mm，" +
              $"编码器位移 {positionTravel:0}，" +
              $"{(reached ? "PASS" : "需要下一条标定指令")}。"
            : $"钩爪运动结束（未使用 TOF）：目标 {targetTravelMm:0.0} mm，" +
              $"编码器位移 {positionTravel:0}，" +
              $"{(reached
                  ? "PASS"
                  : result.SelfMoved
                      ? "在负载或限位处停止，按正常到位处理"
                      : "未检测到有效位移")}。");
        return result;
    }

    private bool TryGetAxisMotionError(
        int deviceId,
        int firstFrameIndex,
        out ushort code,
        out string description)
    {
        foreach (var frame in FramesSince(firstFrameIndex))
        {
            if (MotorProtocol.TryDecodeMotionError(
                    frame,
                    deviceId,
                    out code,
                    out description))
            {
                return true;
            }
        }

        code = 0;
        description = string.Empty;
        return false;
    }

    private async Task<bool> RecoverAxisCommunicationAsync(
        int deviceId,
        CancellationToken token,
        bool verifyPosition = true)
    {
        if (!serialNumberByRole.TryGetValue(
                deviceId,
                out var serialHex) ||
            !TryReadDouble(wheelDiameterMm, out var wheelMm) ||
            wheelMm is <= 0 or > 655.35)
        {
            AddLog(
                $"设备号 {deviceId} 自动恢复失败：" +
                "缺少已保存的 SN 或有效轮径。");
            return false;
        }

        try
        {
            await SendAsync(
                MotorProtocol.BuildTargetPosition(
                    0,
                    deviceId,
                    MotorProtocol.RelativeTarget,
                    ByteOrderMode.LittleEndian),
                true,
                token);
            await SendAsync(
                MotorProtocol.BuildEnable(deviceId, false),
                true,
                token);
            await Task.Delay(
                PositionQueryRecoveryDelayMilliseconds,
                token);

            var result = await BindMotorCoreAsync(
                Convert.FromHexString(serialHex),
                deviceId,
                (int)torqueLevel.Value,
                GetWheelDiameterMmForSlot(deviceId, wheelMm),
                directionBit.Checked,
                token);
            if (!result.Seen)
            {
                AddLog(
                    $"设备号 {deviceId} 自动初始化后仍未收到完整反馈。");
                return false;
            }

            if (!verifyPosition)
            {
                AddLog(
                    $"设备号 {deviceId} 已按 SN {serialHex} 自动重新初始化。");
                return true;
            }

            var position = await QueryPositionAsync(
                deviceId,
                token,
                recoverBlockedAxis: true);
            if (position is null)
            {
                AddLog(
                    $"设备号 {deviceId} 自动恢复后仍未收到完整反馈。");
                return false;
            }

            UpdateDevicePosition(deviceId, position.Value);
            AddLog(
                $"设备号 {deviceId} 已按 SN {serialHex} 自动恢复，" +
                $"当前位置 {position.Value}。");
            return true;
        }
        catch (OperationCanceledException)
        {
            throw;
        }
        catch (Exception exception)
        {
            AddLog(
                $"设备号 {deviceId} 自动恢复失败：" +
                exception.Message);
            return false;
        }
    }

    private void ThrowIfAxisMotionError(
        int deviceId,
        int firstFrameIndex)
    {
        foreach (var frame in FramesSince(firstFrameIndex))
        {
            if (!MotorProtocol.TryDecodeMotionError(
                    frame,
                    deviceId,
                    out var code,
                    out var description))
            {
                continue;
            }

            throw new InvalidOperationException(
                $"设备号 {deviceId} 电机错误 0x{code:X4}：{description}" +
                $"（CAN 0x{frame.Id:X3}，数据 " +
                $"{Convert.ToHexString(frame.Data)}）。");
        }
    }

    private async Task<int?> VerifyAxisFeedbackAfterMotionAsync(
        int deviceId,
        int firstFrameIndex,
        int positionTolerance,
        CancellationToken token)
    {
        var position = await QueryPositionOnceAsync(deviceId, token);
        var remainingFrame = FramesSince(firstFrameIndex)
            .LastOrDefault(frame =>
                frame.Id == checked(0x0420u + (uint)deviceId) &&
                frame.Data.Length >= 4);
        int? remainingDisplacement = remainingFrame is null
            ? null
            : BinaryPrimitives.ReadInt32LittleEndian(
                remainingFrame.Data.AsSpan(0, 4));
        var hasResidualDisplacement =
            remainingDisplacement is int remaining &&
            Math.Abs(remaining) > Math.Max(positionTolerance, 10);
        if (position is not null && !hasResidualDisplacement)
        {
            return position;
        }

        AddLog(
            $"设备号 {deviceId} 动作完成检查异常：" +
            (position is null ? "没有位置反馈" : "位置反馈正常") +
            (remainingDisplacement is int lastRemaining
                ? $"，残余距离 {lastRemaining}"
                : string.Empty) +
            "；直接重连 CANable2。");
        if (await ReconnectCanForOperationAsync(token))
        {
            position = await QueryPositionOnceAsync(deviceId, token);
        }
        if (position is int refreshedPosition)
        {
            UpdateDevicePosition(deviceId, refreshedPosition);
            AddLog(
                $"设备号 {deviceId} 动作完成后的重连已恢复位置反馈，" +
                $"当前位置 {refreshedPosition}。");
        }

        return position;
    }

    private async Task<MoveResult> MoveByTofStopControlCoreAsync(
        int deviceId,
        double targetDistanceMm,
        uint speed,
        uint acceleration,
        ushort wheelHundredths,
        CancellationToken token)
    {
        _ = wheelHundredths;
        var frontBackTofId = tofFrontBackDeviceId;
        var startMeasurement = await GetFreshTofMeasurementAsync(
            frontBackTofId,
            token);
        if (startMeasurement is null || !startMeasurement.Valid)
        {
            throw new InvalidOperationException(
                $"TOF {frontBackTofId} 没有有效的前后距离，无法按测距控制运动。");
        }

        var targetTravelMm = Math.Abs(targetDistanceMm);
        if (targetTravelMm < 0.1)
        {
            throw new ArgumentException("目标距离过小。");
        }

        var motorSign = Math.Sign(targetDistanceMm);
        var startDistanceMm = startMeasurement.DistanceMillimeters;
        var startPosition = await QueryPositionAsync(
                deviceId,
                token,
                recoverBlockedAxis: true)
            ?? throw new InvalidOperationException(
                $"设备号 {deviceId} 自动刷新固定电机后仍无位置反馈，" +
                "请复位电机控制板并重新初始化。");
        await SendAsync(
            MotorProtocol.BuildTorqueConfiguration(
                deviceId,
                (int)torqueLevel.Value,
                motorNumber: deviceId,
                directionBit.Checked),
            true,
            token);
        await Task.Delay(80, token);
        await SendAsync(
            MotorProtocol.BuildSpeed(
                speed,
                deviceId,
                ByteOrderMode.LittleEndian),
            true,
            token);
        await SendAsync(
            MotorProtocol.BuildAcceleration(
                acceleration,
                deviceId,
                ByteOrderMode.LittleEndian),
            true,
            token);
        await SendAsync(
            MotorProtocol.BuildEnable(deviceId, true),
            true,
            token);
        await Task.Delay(80, token);

        var speedMillimetersPerSecond = Math.Max(1.0, speed / 10.0);
        var accelerationMillimetersPerSecond2 = Math.Max(
            1.0,
            acceleration / 10.0);
        var brakingDistanceMm =
            speedMillimetersPerSecond * speedMillimetersPerSecond /
            (2.0 * accelerationMillimetersPerSecond2);
        var stopLeadMm = Math.Clamp(
            brakingDistanceMm,
            1.0,
            Math.Max(2.0, targetTravelMm * 0.25));
        var runwayMm = Math.Max(1000.0, targetTravelMm * 10.0);
        var runwayTenths = checked((int)Math.Round(
            motorSign * runwayMm * 10.0,
            MidpointRounding.AwayFromZero));
        var timeout = TimeSpan.FromSeconds(
            Math.Clamp(
                targetTravelMm / speedMillimetersPerSecond +
                speedMillimetersPerSecond / accelerationMillimetersPerSecond2 +
                3.0,
                3.0,
                30.0));
        var startedAt = DateTimeOffset.Now;
        var lastLogAt = DateTimeOffset.MinValue;
        var lastValidTofAt = startedAt;
        var previousTravelMm = 0.0;
        var previousSampleAt = startedAt;
        var currentTravelMm = 0.0;
        var currentPosition = startPosition;
        var lastObservedPosition = startPosition;
        var lastPositionChangeAt = startedAt;
        var lastRunwaySentAt = startedAt;
        var adaptiveTargetIssued = false;
        var reached = false;
        var targetAcknowledgement = false;
        var targetStart = FrameCount();

        try
        {
            AddLog(
                $"TOF 行程控制开始：电机 0x{deviceId:X2}，起点 " +
                $"{startDistanceMm:0.0} mm，目标 {targetTravelMm:0.0} mm，" +
                $"速度 {speed / 10000.0:0.####} m/s，加速度 " +
                $"{acceleration / 10000.0:0.####} m/s²。");
            await SendAsync(
                MotorProtocol.BuildTargetPosition(
                    runwayTenths,
                    deviceId,
                    MotorProtocol.RelativeTarget,
                    ByteOrderMode.LittleEndian),
                true,
                token);

            for (var attempt = 0;
                 DateTimeOffset.Now - startedAt < timeout;
                 attempt++)
            {
                token.ThrowIfCancellationRequested();
                var queryStartedAt = DateTimeOffset.Now;
                await SendAsync(
                    Tof8Protocol.BuildMeasurementRequest(frontBackTofId),
                    false,
                    token);
                var current = await WaitForFreshTofMeasurementAsync(
                    frontBackTofId,
                    queryStartedAt,
                    35,
                    token);
                var sampledAt = DateTimeOffset.Now;
                if (current is null ||
                    current.ReceivedAt < queryStartedAt)
                {
                    if (sampledAt - lastValidTofAt >
                        TimeSpan.FromMilliseconds(500))
                    {
                        throw new TimeoutException(
                            $"TOF {frontBackTofId} 在中途失去有效数据，已停止运动。");
                    }

                    continue;
                }

                if (current is { Valid: true })
                {
                    lastValidTofAt = sampledAt;
                    currentTravelMm = Math.Abs(
                        current.DistanceMillimeters - startDistanceMm);
                    var sampleSeconds = Math.Max(
                        0.001,
                        (sampledAt - previousSampleAt).TotalSeconds);
                    var rateMmPerSecond = Math.Abs(
                        currentTravelMm - previousTravelMm) / sampleSeconds;
                    previousTravelMm = currentTravelMm;
                    previousSampleAt = sampledAt;
                    var predictedTravelMm =
                        currentTravelMm + rateMmPerSecond * 0.08;
                    if (predictedTravelMm >= targetTravelMm - stopLeadMm)
                    {
                        reached = true;
                        break;
                    }
                }
                else if (sampledAt - lastValidTofAt >
                         TimeSpan.FromMilliseconds(500))
                {
                    throw new TimeoutException(
                        $"TOF {frontBackTofId} 在中途失去有效数据，已停止运动。");
                }

                if (attempt % 4 == 0)
                {
                    var position = await QueryPositionAsync(deviceId, token);
                    if (position is int value)
                    {
                        currentPosition = value;
                        UpdateDevicePosition(deviceId, value);
                        if (Math.Abs(value - lastObservedPosition) >=
                            PositionTolerance)
                        {
                            lastObservedPosition = value;
                            lastPositionChangeAt = sampledAt;
                        }
                    }
                }

                if (!adaptiveTargetIssued &&
                    currentTravelMm >= Math.Max(5.0, targetTravelMm * 0.1) &&
                    Math.Abs(currentPosition - startPosition) >= 200)
                {
                    var positionTravel = Math.Abs(
                        currentPosition - startPosition);
                    var millimetersPerCount = currentTravelMm / positionTravel;
                    if (millimetersPerCount is >= 0.005 and <= 0.5)
                    {
                        var remainingCounts = checked((int)Math.Round(
                            (targetTravelMm - currentTravelMm) /
                            millimetersPerCount,
                            MidpointRounding.AwayFromZero));
                        var adaptiveTenths = checked(
                            motorSign * remainingCounts);
                        AddLog(
                            $"按 TOF 标定剩余距离：{currentTravelMm:0.0}/" +
                            $"{targetTravelMm:0.0} mm，" +
                            $"换算比例 {millimetersPerCount:0.0000} mm/计数，" +
                            $"修正目标 {adaptiveTenths}。");
                        await SendAsync(
                            MotorProtocol.BuildTargetPosition(
                                adaptiveTenths,
                                deviceId,
                                MotorProtocol.RelativeTarget,
                                ByteOrderMode.LittleEndian),
                            true,
                            token);
                        adaptiveTargetIssued = true;
                        lastPositionChangeAt = sampledAt;
                        lastRunwaySentAt = sampledAt;
                    }
                }

                if (sampledAt - lastPositionChangeAt >=
                        TimeSpan.FromMilliseconds(600) &&
                    sampledAt - lastRunwaySentAt >=
                        TimeSpan.FromMilliseconds(600))
                {
                    AddLog(
                        $"测距尚未到位，继续发送下一段平滑运行目标。");
                    await SendAsync(
                        MotorProtocol.BuildTargetPosition(
                            runwayTenths,
                            deviceId,
                            MotorProtocol.RelativeTarget,
                            ByteOrderMode.LittleEndian),
                        true,
                        token);
                    lastRunwaySentAt = sampledAt;
                    lastPositionChangeAt = sampledAt;
                }

                if (sampledAt - lastLogAt >= TimeSpan.FromMilliseconds(500))
                {
                    lastLogAt = sampledAt;
                    AddLog(
                        $"TOF 控距：{currentTravelMm:0.0}/{targetTravelMm:0.0} mm，" +
                        $"编码器 {currentPosition - startPosition}，" +
                        $"速度 {speed / 10000.0:0.####} m/s。");
                }
            }
        }
        finally
        {
            try
            {
                if (transport.IsConnected)
                {
                    await SendAsync(
                        MotorProtocol.BuildTargetPosition(
                            0,
                            deviceId,
                            MotorProtocol.RelativeTarget,
                            ByteOrderMode.LittleEndian),
                        true,
                        CancellationToken.None);
                    await Task.Delay(40, CancellationToken.None);
                    await SendAsync(
                        MotorProtocol.BuildEnable(deviceId, false),
                        true,
                        CancellationToken.None);
                }
            }
            catch
            {
            }
        }

        await Task.Delay(220, token);
        var finalPosition = await QueryPositionAsync(
            deviceId,
            token,
            recoverBlockedAxis: true);
        if (finalPosition is int finalValue)
        {
            currentPosition = finalValue;
        }

        var finalTof = await GetFreshTofMeasurementAsync(
            frontBackTofId,
            token,
            maximumAgeMilliseconds: 300);
        if (finalTof is { Valid: true })
        {
            currentTravelMm = Math.Abs(
                finalTof.DistanceMillimeters - startDistanceMm);
        }

        targetAcknowledgement = FramesSince(targetStart).Any(frame =>
            frame.Id == MotorProtocol.AckId &&
            frame.Data.Length >= 3 &&
            frame.Data[0] == 0x16 &&
            frame.Data[1] == 0x04 &&
            frame.Data[2] == deviceId);
        if (targetAcknowledgement)
        {
            UpdateDeviceAck(deviceId, true);
        }

        reached = currentTravelMm >= targetTravelMm - 3.0;
        var result = new MoveResult(
            SelfMoved: currentTravelMm >= 1.0 ||
                       Math.Abs(currentPosition - startPosition) >=
                       PositionTolerance,
            TargetReached: reached,
            OtherMoved: false,
            MovedDeviceIds: []);
        AddLog(
            $"TOF 行程控制结束：前后距离变化 " +
            $"{currentTravelMm:0.0}/{targetTravelMm:0.0} mm，" +
            $"编码器 {currentPosition - startPosition}，" +
            $"{(reached ? "PASS" : "未达到目标距离")}。");
        return result;
    }

    private async Task<MoveResult> MoveByWheelTargetCoreAsync(
        int deviceId,
        double targetDistanceMm,
        uint speed,
        uint acceleration,
        ushort wheelHundredths,
        CancellationToken token)
    {
        var frontBackTofId = tofFrontBackDeviceId;
        var sideTofId = tofLeftDeviceId;
        var startMeasurement = await GetFreshTofMeasurementAsync(
            frontBackTofId,
            token);
        if (startMeasurement is null || !startMeasurement.Valid)
        {
            throw new InvalidOperationException(
                $"TOF {frontBackTofId} 没有有效的前后距离，无法按测距闭环运动。");
        }

        var targetTravelMm = Math.Abs(targetDistanceMm);
        var startDistanceMm = startMeasurement.DistanceMillimeters;
        var targetTenths = checked((int)Math.Round(
            targetDistanceMm * 10.0,
            MidpointRounding.AwayFromZero));
        var motorSign = Math.Sign(targetDistanceMm);
        if (targetTenths == 0)
        {
            throw new ArgumentException("目标距离必须为非零值。");
        }

        var startPosition = await QueryPositionAsync(
                deviceId,
                token,
                recoverBlockedAxis: true)
            ?? throw new InvalidOperationException(
                $"设备号 {deviceId} 自动刷新固定电机后仍无位置反馈，" +
                "请复位电机控制板并重新初始化。");
        await SendAsync(
            MotorProtocol.BuildTorqueConfiguration(
                deviceId,
                (int)torqueLevel.Value,
                motorNumber: deviceId,
                directionBit.Checked),
            true,
            token);
        await Task.Delay(80, token);
        for (var repeat = 0; repeat < 3; repeat++)
        {
            await SendAsync(
                MotorProtocol.BuildWheelDiameter(deviceId, wheelHundredths),
                true,
                token);
            await Task.Delay(20, token);
        }

        await SendAsync(
            MotorProtocol.BuildSpeed(
                speed,
                deviceId,
                ByteOrderMode.LittleEndian),
            true,
            token);
        await SendAsync(
            MotorProtocol.BuildAcceleration(
                acceleration,
                deviceId,
                ByteOrderMode.LittleEndian),
            true,
            token);
        await SendAsync(
            MotorProtocol.BuildEnable(deviceId, true),
            true,
            token);
        await Task.Delay(100, token);

        var startedAt = DateTimeOffset.Now;
        var speedMillimetersPerSecond = Math.Max(1.0, speed / 10.0);
        var timeout = TimeSpan.FromSeconds(
            Math.Clamp(
                (targetTravelMm / speedMillimetersPerSecond) * 2.0 + 8.0,
                12.0,
                180.0));
        var lastLogAt = DateTimeOffset.MinValue;
        var currentTravelMm = 0.0;
        var currentPosition = startPosition;
        var targetAcknowledgement = false;
        var targetStart = FrameCount();
        try
        {
            AddLog(
                $"TOF 闭环开始：电机 0x{deviceId:X2}，前后 TOF 0x{frontBackTofId:X2}，" +
                $"起点 {startDistanceMm:0.0} mm，目标变化 {targetTravelMm:0.0} mm，" +
                $"目标计数 {targetTenths}。");
            await SendAsync(
                MotorProtocol.BuildTargetPosition(
                    targetTenths,
                    deviceId,
                    MotorProtocol.RelativeTarget,
                    ByteOrderMode.LittleEndian),
                true,
                token);

            for (var attempt = 0;
                 DateTimeOffset.Now - startedAt < timeout;
                 attempt++)
            {
                token.ThrowIfCancellationRequested();
                await Task.Delay(100, token);
                var position = await QueryPositionAsync(deviceId, token);
                if (position is int value)
                {
                    currentPosition = value;
                    UpdateDevicePosition(deviceId, value);
                }

                if (attempt % 3 == 0)
                {
                    await GetFreshTofMeasurementAsync(
                        frontBackTofId,
                        token,
                        maximumAgeMilliseconds: 200);
                }

                var current = GetLatestTofMeasurement(frontBackTofId);
                if (current is { Valid: true })
                {
                    currentTravelMm = Math.Abs(
                        current.DistanceMillimeters - startDistanceMm);
                }

                if (DateTimeOffset.Now - lastLogAt >= TimeSpan.FromSeconds(1))
                {
                    lastLogAt = DateTimeOffset.Now;
                    var side = GetLatestTofMeasurement(sideTofId);
                    AddLog(
                        $"TOF 闭环：前后 " +
                        $"{(current is { Valid: true }
                            ? $"{current.DistanceMillimeters:0.0} mm"
                            : "无有效数据")}，" +
                        $"变化 {currentTravelMm:0.0}/{targetTravelMm:0.0} mm，" +
                        $"电机位移 {currentPosition - startPosition}/{targetTenths}，" +
                        $"左侧 {(side is { Valid: true }
                            ? $"{side.DistanceMillimeters:0.0} mm"
                            : "无有效数据")}。");
                }

                var motorMoved = currentPosition - startPosition;
                var positionReached = targetTenths > 0
                    ? motorMoved >= targetTenths - PositionTolerance
                    : motorMoved <= targetTenths + PositionTolerance;
                if (positionReached ||
                    currentTravelMm >= targetTravelMm - 2.0)
                {
                    break;
                }
            }

            await Task.Delay(150, token);
            var finalPosition = await QueryPositionAsync(
                deviceId,
                token,
                recoverBlockedAxis: true);
            if (finalPosition is int finalValue)
            {
                currentPosition = finalValue;
            }

            var finalTof = await GetFreshTofMeasurementAsync(
                frontBackTofId,
                token,
                maximumAgeMilliseconds: 300);
            var hasFinalTof = finalTof is { Valid: true };
            if (finalTof is { Valid: true })
            {
                currentTravelMm = Math.Abs(
                    finalTof.DistanceMillimeters - startDistanceMm);
            }

            var measuredRatio = targetTravelMm > 0
                ? currentTravelMm / targetTravelMm
                : 0;
            if (currentTravelMm < targetTravelMm - 2.0 &&
                measuredRatio is >= 0.15 and <= 1.5)
            {
                var remainingMm = targetTravelMm - currentTravelMm;
                var correctionMm = Math.Min(
                    remainingMm / measuredRatio,
                    targetTravelMm * 2.5);
                var correctionTenths = checked((int)Math.Round(
                    motorSign * correctionMm * 10.0,
                    MidpointRounding.AwayFromZero));
                var correctionStartPosition = currentPosition;
                AddLog(
                    $"TOF 距离不足，执行一次平滑补程：实测 " +
                    $"{currentTravelMm:0.0}/{targetTravelMm:0.0} mm，" +
                    $"补发 {correctionTenths} 计数。");
                await SendAsync(
                    MotorProtocol.BuildTargetPosition(
                        correctionTenths,
                        deviceId,
                        MotorProtocol.RelativeTarget,
                        ByteOrderMode.LittleEndian),
                    true,
                    token);

                var correctionStartedAt = DateTimeOffset.Now;
                var correctionTimeout = TimeSpan.FromSeconds(
                    Math.Clamp(
                        (correctionMm / speedMillimetersPerSecond) * 2.0 + 8.0,
                        12.0,
                        180.0));
                lastLogAt = DateTimeOffset.MinValue;
                for (var attempt = 0;
                     DateTimeOffset.Now - correctionStartedAt < correctionTimeout;
                     attempt++)
                {
                    token.ThrowIfCancellationRequested();
                    await Task.Delay(100, token);
                    var position = await QueryPositionAsync(deviceId, token);
                    if (position is int value)
                    {
                        currentPosition = value;
                        UpdateDevicePosition(deviceId, value);
                    }

                    if (attempt % 3 == 0)
                    {
                        await GetFreshTofMeasurementAsync(
                            frontBackTofId,
                            token,
                            maximumAgeMilliseconds: 200);
                    }

                    var current = GetLatestTofMeasurement(frontBackTofId);
                    if (current is { Valid: true })
                    {
                        currentTravelMm = Math.Abs(
                            current.DistanceMillimeters - startDistanceMm);
                    }

                    if (DateTimeOffset.Now - lastLogAt >= TimeSpan.FromSeconds(1))
                    {
                        lastLogAt = DateTimeOffset.Now;
                        AddLog(
                            $"TOF 补程：变化 {currentTravelMm:0.0}/{targetTravelMm:0.0} mm，" +
                            $"电机位移 {currentPosition - correctionStartPosition}/" +
                            $"{correctionTenths}。");
                    }

                    var correctionMoved = currentPosition - correctionStartPosition;
                    var correctionReached = correctionTenths > 0
                        ? correctionMoved >= correctionTenths - PositionTolerance
                        : correctionMoved <= correctionTenths + PositionTolerance;
                    if (correctionReached ||
                        currentTravelMm >= targetTravelMm - 2.0)
                    {
                        break;
                    }
                }

                await Task.Delay(150, token);
                var correctedPosition = await QueryPositionAsync(deviceId, token);
                if (correctedPosition is int correctedValue)
                {
                    currentPosition = correctedValue;
                }

                var correctedTof = await GetFreshTofMeasurementAsync(
                    frontBackTofId,
                    token,
                    maximumAgeMilliseconds: 300);
                hasFinalTof = correctedTof is { Valid: true };
                if (correctedTof is { Valid: true })
                {
                    currentTravelMm = Math.Abs(
                        correctedTof.DistanceMillimeters - startDistanceMm);
                }
            }

            targetAcknowledgement = FramesSince(targetStart).Any(frame =>
                frame.Id == MotorProtocol.AckId &&
                frame.Data.Length >= 3 &&
                frame.Data[0] == 0x16 &&
                frame.Data[1] == 0x04 &&
                frame.Data[2] == deviceId);
            var motorMovedTenths = currentPosition - startPosition;
            var finalPositionReached = targetTenths > 0
                ? motorMovedTenths >= targetTenths - PositionTolerance
                : motorMovedTenths <= targetTenths + PositionTolerance;
            var tofReached = currentTravelMm >= targetTravelMm - 2.0;
            var reached = hasFinalTof
                ? tofReached
                : finalPositionReached;
            var result = new MoveResult(
                SelfMoved: Math.Abs(motorMovedTenths) >= PositionTolerance ||
                           currentTravelMm >= 1.0,
                TargetReached: reached,
                OtherMoved: false,
                MovedDeviceIds: []);
            if (targetAcknowledgement)
            {
                UpdateDeviceAck(deviceId, true);
            }

            AddLog(
                $"TOF 闭环结束：电机 0x{deviceId:X2}，前后距离变化 " +
                $"{currentTravelMm:0.0}/{targetTravelMm:0.0} mm，" +
                $"编码器位移 {motorMovedTenths}/{targetTenths}，" +
                $"{(reached ? "PASS" : "超时未到目标")}。");
            return result;
        }
        finally
        {
            try
            {
                await SendAsync(
                    MotorProtocol.BuildEnable(deviceId, false),
                    true,
                    CancellationToken.None);
            }
            catch
            {
            }
        }
    }

    private async Task<Tof8Measurement?> GetFreshTofMeasurementAsync(
        int deviceId,
        CancellationToken token,
        int maximumAgeMilliseconds = 900)
    {
        for (var attempt = 0; attempt < 16; attempt++)
        {
            var measurement = GetLatestTofMeasurement(deviceId);
            if (measurement is not null &&
                DateTimeOffset.Now - measurement.ReceivedAt <=
                TimeSpan.FromMilliseconds(maximumAgeMilliseconds))
            {
                return measurement;
            }

            var requestedAt = DateTimeOffset.Now;
            await SendAsync(
                Tof8Protocol.BuildMeasurementRequest(deviceId),
                false,
                token);
            await WaitForFreshTofMeasurementAsync(
                deviceId,
                requestedAt,
                90,
                token);
        }

        return null;
    }

    private Tof8Measurement? GetLatestTofMeasurement(int deviceId)
    {
        lock (tofGate)
        {
            return latestTofByDevice.GetValueOrDefault(deviceId);
        }
    }

    private Tof8Measurement? GetLatestValidTofMeasurement(int deviceId)
    {
        lock (tofGate)
        {
            return latestValidTofByDevice.GetValueOrDefault(deviceId);
        }
    }

    private void UpdateMovingArmTofDisplay(double currentDistanceMm)
    {
        lock (tofGate)
        {
            if (movingArmTofOriginMm is not double originMm)
            {
                return;
            }

            movingArmTofNetMm = originMm - currentDistanceMm;
        }

        RefreshMotorCards();
    }

    private void UpdateConveyorTofDisplay(double currentDistanceMm)
    {
        lock (tofGate)
        {
            if (conveyorTofOriginMm is not double originMm)
            {
                return;
            }

            conveyorTofNetMm = originMm - currentDistanceMm;
        }

        RefreshMotorCards();
    }

    private void SetConveyorTofReference(double distanceMm)
    {
        lock (tofGate)
        {
            conveyorTofOriginMm = distanceMm;
            conveyorTofNetMm = 0.0;
        }

        RefreshMotorCards();
    }

    private async Task UpdateMovingArmDistanceAfterMotionAsync(
        CancellationToken token)
    {
        var finalTof = await GetFreshTofMeasurementAsync(
            tofFrontBackDeviceId,
            token,
            maximumAgeMilliseconds: 300);
        if (finalTof is not { Valid: true })
        {
            return;
        }

        UpdateMovingArmTofDisplay(finalTof.DistanceMillimeters);
    }

    private void SetMovingArmTofReference(double distanceMm)
    {
        lock (tofGate)
        {
            movingArmTofOriginMm = distanceMm;
            movingArmTofNetMm = 0.0;
        }

        RefreshMotorCards();
    }

    private void ClearMovingArmTofReference()
    {
        lock (tofGate)
        {
            movingArmTofOriginMm = null;
            movingArmTofNetMm = null;
            conveyorTofOriginMm = null;
            conveyorTofNetMm = null;
        }

        RefreshMotorCards();
    }

    private async Task<MoveResult> MoveMotorCoreAsync(
        int deviceId,
        double targetValue,
        uint speed,
        uint acceleration,
        ushort wheelHundredths,
        CancellationToken token,
        bool releaseWhenFinished = true,
        int positionTolerance = PositionTolerance,
        bool configureBeforeMove = true)
    {
        var isAngleMode = IsRotatingArmSlot(deviceId);
        if (!isAngleMode)
        {
            return await MoveByCalibratedDistanceCoreAsync(
                deviceId,
                targetValue * 10.0,
                speed,
                acceleration,
                wheelHundredths,
                token,
                releaseWhenFinished,
                positionTolerance,
                configureBeforeMove: configureBeforeMove);
        }

        var ids = GetActiveDeviceIds();
        if (!ids.Contains(deviceId))
        {
            ids.Add(deviceId);
        }

        var positionsBefore = new Dictionary<int, int?>();
        foreach (var id in ids)
        {
            positionsBefore[id] = await QueryPositionAsync(
                id,
                token,
                recoverBlockedAxis: true);
        }

        if (positionsBefore[deviceId] is not int startPosition)
        {
            throw new InvalidOperationException(
                $"设备号 {deviceId} 自动刷新固定电机后仍无位置反馈，" +
                "请复位电机控制板并重新初始化。");
        }

        var targetTenths = isAngleMode
            ? RotatingArmKinematics.OutputAngleToCounts(targetValue)
            : checked((int)Math.Round(
                targetValue * 10.0,
                MidpointRounding.AwayFromZero));
        if (targetTenths == 0)
        {
            throw new ArgumentOutOfRangeException(
                nameof(targetValue),
                "动作值换算后不能为 0。");
        }

        await SendAsync(
            MotorProtocol.BuildTorqueConfiguration(
                deviceId,
                (int)torqueLevel.Value,
                motorNumber: deviceId,
                directionBit.Checked),
            true,
            token);
        AddLog(
            $"设备号 {deviceId} 写入力矩 {torqueLevel.Value:0}/15。");
        await Task.Delay(100, token);

        for (var index = 0; index < 3; index++)
        {
            await SendAsync(
                MotorProtocol.BuildWheelDiameter(deviceId, wheelHundredths),
                true,
                token);
            await Task.Delay(20, token);
        }

        await SendAsync(
            MotorProtocol.BuildSpeed(speed, deviceId, ByteOrderMode.LittleEndian),
            true,
            token);
        await SendAsync(
            MotorProtocol.BuildAcceleration(acceleration, deviceId, ByteOrderMode.LittleEndian),
            true,
            token);
        await SendAsync(MotorProtocol.BuildEnable(deviceId, true), true, token);
        await Task.Delay(100, token);

        int? lastPosition = startPosition;
        var targetAcknowledgement = false;
        var targetStart = FrameCount();
        try
        {
            AddLog(
                $"设备号 {deviceId} 开始动作 " +
                $"{(isAngleMode
                    ? $"输出端 {targetValue:0.###}°（电机侧 " +
                      $"{RotatingArmKinematics.OutputAngleToMotorAngle(targetValue):0.###}°，" +
                      $"减速比 {RotatingArmKinematics.GearRatio:0.###}:1）"
                    : $"{targetValue:0.###} mm")}，" +
                $"目标计数 {targetTenths}，速度 {speed / 10000.0:0.####} m/s。");
            await SendAsync(
                MotorProtocol.BuildTargetPosition(
                    targetTenths,
                    deviceId,
                    MotorProtocol.RelativeTarget,
                    ByteOrderMode.LittleEndian),
                true,
                token);

            for (var attempt = 0; attempt < 350; attempt++)
            {
                await Task.Delay(100, token);
                if (!targetAcknowledgement)
                {
                    targetAcknowledgement = FramesSince(targetStart).Any(frame =>
                        frame.Id == MotorProtocol.AckId &&
                        frame.Data.Length >= 3 &&
                        frame.Data[0] == 0x16 &&
                        frame.Data[1] == 0x04 &&
                        frame.Data[2] == deviceId);
                }

                var current = await QueryPositionAsync(deviceId, token);
                if (current is int value)
                {
                    lastPosition = value;
                    var moved = value - startPosition;
                    if (attempt % 10 == 0)
                    {
                        workState.Text =
                            $"设备号 {deviceId}：位置 {value}，位移 {moved}/{targetTenths}";
                    }

                    var reached = targetTenths > 0
                        ? moved >= targetTenths - PositionTolerance
                        : moved <= targetTenths + PositionTolerance;
                    if (reached)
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
                await SendAsync(MotorProtocol.BuildEnable(deviceId, false), true, CancellationToken.None);
            }
            catch
            {
            }
        }

        await Task.Delay(180, token);
        var selfAfter = await QueryPositionAsync(deviceId, token);
        var selfDelta = selfAfter - startPosition;
        var movedIds = new List<int>();
        foreach (var otherId in ids.Where(id => id != deviceId))
        {
            var before = positionsBefore[otherId];
            var after = await QueryPositionAsync(otherId, token);
            if (before is int beforeValue &&
                after is int afterValue &&
                Math.Abs(afterValue - beforeValue) > PositionTolerance)
            {
                movedIds.Add(otherId);
            }
        }

        if (selfAfter is int finalPosition)
        {
            UpdateDevicePosition(deviceId, finalPosition);
        }
        if (targetAcknowledgement)
        {
            UpdateDeviceAck(deviceId, true);
        }

        var selfMoved = Math.Abs(selfDelta ?? 0) >= 10;
        var targetReached = Math.Abs(selfDelta ?? 0) >= Math.Abs(targetTenths) - 30;
        var result = new MoveResult(
            selfMoved,
            targetReached,
            movedIds.Count > 0,
            movedIds);
        var resultText = !selfMoved
            ? "未检测到运动"
            : movedIds.Count > 0
                ? "发生联动，请复查"
                : targetReached
                    ? "PASS"
                    : "已运动，但未达到目标距离";
        AddLog(
            $"设备号 {deviceId} 结果：{startPosition} → {(selfAfter?.ToString() ?? "无反馈")}，" +
            $"位移 {selfDelta}；其他移动设备 " +
            $"{(movedIds.Count == 0 ? "无" : string.Join(", ", movedIds))}。" +
            $" {resultText}");
        return result;
    }

    private async Task<bool> WaitForMotorAsync(int deviceId, CancellationToken token)
    {
        var heartbeatId = checked((uint)(0x0380 + deviceId));
        for (var attempt = 0; attempt < 25; attempt++)
        {
            var start = FrameCount();
            await SendAsync(MotorProtocol.BuildPositionQuery(deviceId), true, token);
            await Task.Delay(100, token);
            if (FramesSince(start).Any(frame =>
                    frame.Id == heartbeatId ||
                    (frame.Id == MotorProtocol.QueryResponseId &&
                     frame.Data.Length >= 2 &&
                     frame.Data[0] == deviceId &&
                     frame.Data[1] == MotorProtocol.QueryPositionCommand)))
            {
                return true;
            }
        }

        return false;
    }

    private async Task<int?> QueryPositionAsync(
        int deviceId,
        CancellationToken token,
        bool recoverBlockedAxis = false)
    {
        if (!recoverBlockedAxis)
        {
            return await QueryPositionOnceAsync(deviceId, token);
        }

        for (var attempt = 0;
             attempt < PositionQueryRecoveryAttempts;
             attempt++)
        {
            var position = await QueryPositionOnceAsync(deviceId, token);
            if (position is not null)
            {
                if (attempt > 0)
                {
                    AddLog(
                        $"设备号 {deviceId} 的位置反馈已恢复，" +
                        $"当前位置 {position}。");
                }

                return position;
            }

            AddLog(
                $"设备号 {deviceId} 未响应位置查询，" +
                "尝试清除未完成目标以恢复反馈" +
                $"（{attempt + 1}/{PositionQueryRecoveryAttempts}）。");
            await SendAsync(
                MotorProtocol.BuildTargetPosition(
                    0,
                    deviceId,
                    MotorProtocol.RelativeTarget,
                    ByteOrderMode.LittleEndian),
                true,
                token);
            await Task.Delay(
                PositionQueryRecoveryDelayMilliseconds,
                token);
        }

        var reconnectedPosition = await ReconnectCanAndQueryPositionAsync(
            deviceId,
            token);
        if (reconnectedPosition is not null ||
            axisRecoveryInProgress)
        {
            return reconnectedPosition;
        }

        axisRecoveryInProgress = true;
        try
        {
            AddLog(
                $"设备号 {deviceId} 串口重连后仍无位置反馈，" +
                "按已保存 SN 自动重新初始化。");
            if (!await RecoverAxisCommunicationAsync(
                    deviceId,
                    token,
                    verifyPosition: false))
            {
                return null;
            }

            return await QueryPositionOnceAsync(deviceId, token);
        }
        finally
        {
            axisRecoveryInProgress = false;
        }
    }

    private async Task<int?> ReconnectCanAndQueryPositionAsync(
        int deviceId,
        CancellationToken token)
    {
        if (axisReconnectInProgress)
        {
            return null;
        }

        axisReconnectInProgress = true;
        try
        {
            AddLog(
                $"设备号 {deviceId} 位置反馈异常，" +
                "直接重连 CANable2。");
            if (!await ReconnectCanForOperationAsync(token))
            {
                return null;
            }

            var position = await QueryPositionOnceAsync(
                deviceId,
                token);
            if (position is int value)
            {
                AddLog(
                    $"设备号 {deviceId} 重连后恢复位置反馈，" +
                    $"当前位置 {value}。");
            }

            return position;
        }
        catch (OperationCanceledException)
        {
            throw;
        }
        catch (Exception exception)
        {
            AddLog(
                $"设备号 {deviceId} 自动重连失败：" +
                exception.Message);
            return null;
        }
        finally
        {
            axisReconnectInProgress = false;
        }
    }

    private async Task<bool> ReconnectCanForOperationAsync(
        CancellationToken token)
    {
        if (portCombo.SelectedItem is not string port ||
            bitrateCombo.SelectedItem is not CanBitrateOption bitrate)
        {
            AddLog("自动重连失败：当前串口或总线速率无效。");
            return false;
        }

        try
        {
            workState.Text =
                $"通信异常，正在重连 {port} · {bitrate.Name}…";
            await transport.DisconnectAsync();
            await transport.ConnectAsync(port, bitrate, token);
            connectionState.Text = $"已连接 {port} · {bitrate.Name}";
            connectionState.ForeColor = Theme.Positive;
            AddLog($"CANable2 已直接重连：{port} · {bitrate.Name}。");
            return true;
        }
        catch (OperationCanceledException)
        {
            throw;
        }
        catch (Exception exception)
        {
            AddLog($"CANable2 自动重连失败：{exception.Message}");
            connectionState.Text = "未连接";
            connectionState.ForeColor = Theme.Muted;
            return false;
        }
    }

    private async Task<int?> QueryPositionWithRetryAsync(
        int deviceId,
        CancellationToken token,
        int attempts)
    {
        for (var attempt = 0;
             attempt < Math.Max(1, attempts);
             attempt++)
        {
            var position = await QueryPositionOnceAsync(deviceId, token);
            if (position is not null)
            {
                return position;
            }

            if (attempt + 1 < attempts)
            {
                await Task.Delay(10, token);
            }
        }

        return await ReconnectCanAndQueryPositionAsync(
            deviceId,
            token);
    }

    private async Task<IReadOnlyDictionary<int, int>>
        RefreshFixedMotorFeedbackDuringOperationAsync(
            CancellationToken token)
    {
        scanning = true;
        try
        {
            workState.Text = "刷新固定电机：读取 SN 和位置反馈…";
            var start = FrameCount();
            await SendAsync(
                MotorProtocol.BuildSnQuery(),
                true,
                token);
            await Task.Delay(450, token);

            var serialNumbers = FramesSince(start)
                .Where(frame =>
                    frame.Id == MotorProtocol.SnResponseId &&
                    frame.Data.Length >= 7)
                .Select(frame => frame.Data.AsSpan(0, 7).ToArray())
                .Distinct(ByteArrayComparer.Instance)
                .ToList();

            for (var deviceId = ScanIdStart;
                 deviceId <= ScanIdEnd;
                 deviceId++)
            {
                if (ReadTofDeviceIds().Contains(deviceId))
                {
                    continue;
                }

                await SendAsync(
                    MotorProtocol.BuildPositionQuery(deviceId),
                    false,
                    token);
                await Task.Delay(80, token);
            }

            await Task.Delay(150, token);
            var scanFrames = FramesSince(start);
            var heartbeats = scanFrames
                .Where(frame =>
                    frame.Id is >= 0x0380 and < 0x0400)
                .Select(frame =>
                    checked((int)(frame.Id - 0x0380)))
                .Distinct()
                .ToHashSet();
            var positions = new Dictionary<int, int>();
            foreach (var frame in scanFrames.Where(frame =>
                         frame.Id == MotorProtocol.QueryResponseId &&
                         frame.Data.Length >= 6 &&
                         frame.Data[1] ==
                         MotorProtocol.QueryPositionCommand))
            {
                positions[frame.Data[0]] =
                    BinaryPrimitives.ReadInt32LittleEndian(
                        frame.Data.AsSpan(2, 4));
            }

            var recoveredMotors =
                await RecoverMissingFixedMotorsAsync(
                    serialNumbers,
                    positions.Keys.ToHashSet(),
                    token);
            foreach (var (deviceId, result) in recoveredMotors)
            {
                if (result.Seen)
                {
                    heartbeats.Add(deviceId);
                }

                if (result.Position is int position)
                {
                    positions[deviceId] = position;
                }
            }

            var deviceIds = heartbeats
                .Concat(positions.Keys)
                .Where(deviceId =>
                    deviceId is >= ScanIdStart and <= ScanIdEnd)
                .Distinct()
                .OrderBy(deviceId => deviceId)
                .ToList();
            foreach (var deviceId in deviceIds)
            {
                AddDeviceItem(
                    deviceId,
                    heartbeats.Contains(deviceId),
                    positions.TryGetValue(
                        deviceId,
                        out var position)
                        ? position
                        : null,
                    ack: false);
            }

            initialized |= deviceIds.Count > 0;
            AddLog(
                $"固定电机刷新完成：{deviceIds.Count}/5 在线，" +
                $"得到 {positions.Count} 个位置反馈。");
            return positions;
        }
        finally
        {
            scanning = false;
        }
    }

    private async Task<int?> QueryPositionOnceAsync(
        int deviceId,
        CancellationToken token)
    {
        var start = FrameCount();
        await SendAsync(MotorProtocol.BuildPositionQuery(deviceId), false, token);
        var deadline = DateTimeOffset.Now.AddMilliseconds(
            PositionQueryTimeoutMilliseconds);
        while (true)
        {
            var frame = FramesSince(start).LastOrDefault(candidate =>
                candidate.Id == MotorProtocol.QueryResponseId &&
                candidate.Data.Length >= 6 &&
                candidate.Data[0] == deviceId &&
                candidate.Data[1] == MotorProtocol.QueryPositionCommand);
            if (frame is not null)
            {
                var position = BinaryPrimitives.ReadInt32LittleEndian(
                    frame.Data.AsSpan(2, 4));
                UpdateDevicePosition(deviceId, position);
                return position;
            }

            var remainingMilliseconds =
                (deadline - DateTimeOffset.Now).TotalMilliseconds;
            if (remainingMilliseconds <= 0.0)
            {
                return null;
            }

            await Task.Delay(
                Math.Min(
                    PositionQueryPollMilliseconds,
                    Math.Max(
                        1,
                        (int)Math.Ceiling(remainingMilliseconds))),
                token);
        }
    }

    private async Task StopAllAsync()
    {
        if (!transport.IsConnected)
        {
            return;
        }

        operationCancellation?.Cancel();
        await TryReleaseAllAsync(log: true);
        workState.Text = "已向在线设备发送释放命令。";
    }

    private async Task ZeroPositionsAsync()
    {
        if (busy || !transport.IsConnected)
        {
            return;
        }

        var ids = GetActiveDeviceIds()
            .Where(deviceId => !IsGripperSlot(deviceId))
            .ToList();
        if (ids.Count == 0)
        {
            MessageBox.Show(
                this,
                "没有可预置零点的在线电机；钩爪不会执行位置预置。",
                "没有可用电机");
            return;
        }

        if (MessageBox.Show(
                this,
                "将把以下设备号的当前位置定义为初始点 0，不驱动电机：\n" +
                string.Join(", ", ids.Select(id => $"0x{id:X2}")) +
                $"\n\n钩爪（设备号 {GripperDeviceId}）不参与位置预置。确认继续？",
                "初始化位置",
                MessageBoxButtons.YesNo,
                MessageBoxIcon.Information,
                MessageBoxDefaultButton.Button2) != DialogResult.Yes)
        {
            return;
        }

        using var operation = CancellationTokenSource.CreateLinkedTokenSource(
            lifetimeCancellation.Token);
        operationCancellation = operation;
        busy = true;
        UpdateControlState();
        try
        {
            await ZeroPositionsCoreAsync(ids, operation.Token);
        }
        catch (OperationCanceledException)
        {
            AddLog("位置预置已取消。");
        }
        catch (Exception exception)
        {
            workState.Text = $"位置预置失败：{exception.Message}";
            AddLog($"位置预置失败：{exception.Message}");
            MessageBox.Show(
                this,
                exception.Message,
                "位置预置失败",
                MessageBoxButtons.OK,
                MessageBoxIcon.Error);
        }
        finally
        {
            busy = false;
            operationCancellation = null;
            UpdateControlState();
        }
    }

    private async Task ZeroPositionsCoreAsync(
        IReadOnlyCollection<int> ids,
        CancellationToken token)
    {
        if (ids.Count == 0)
        {
            throw new InvalidOperationException(
                "没有可预置零点的电机。");
        }

        movingArmPickupEncoderPosition = null;
        movingArmReversePickupEncoderPosition = null;
        SaveParameters();
        AddLog(
            "位置预置将重置编码坐标，已清除正向和反向取货位置。");

        double? tofOriginMm = null;
        var movingArmDeviceId = Enumerable.Range(1, MotorCount)
            .FirstOrDefault(IsMovingArmSlot);
        if (movingArmDeviceId != 0 &&
            ids.Contains(movingArmDeviceId))
        {
            var measurement = await GetFreshTofMeasurementAsync(
                tofFrontBackDeviceId,
                token);
            if (measurement is { Valid: true })
            {
                tofOriginMm = measurement.DistanceMillimeters;
            }
            else
            {
                ClearMovingArmTofReference();
            }
        }

        foreach (var deviceId in ids)
        {
            await SendAsync(
                MotorProtocol.BuildTargetPosition(
                    0,
                    deviceId,
                    MotorProtocol.PresetCurrentPosition,
                    ByteOrderMode.LittleEndian),
                true,
                token);
            await Task.Delay(30, token);
            UpdateDevicePosition(deviceId, 0);
        }

        if (tofOriginMm is double originMm)
        {
            SetMovingArmTofReference(originMm);
        }

        initialPositionPreset =
            ids.Contains(MovingArmDeviceId) &&
            ids.Contains(RotatingArmDeviceId) &&
            ids.Contains(RightConveyorDeviceId) &&
            ids.Contains(LeftConveyorDeviceId);
        workState.Text =
            (tofOriginMm is not null
                ? "位置预置完成：移动机械臂已记录 TOF 起始距离并显示 0.00 cm；"
                : "位置预置完成：各轴编码位置已设为 0；") +
            (initialPositionPreset
                ? "所有初始轴位置已建立，可执行快捷任务。"
                : "部分电机不在线，快捷任务暂不可用。");
        AddLog(workState.Text);
    }

    private async Task TryReleaseAllAsync(bool log)
    {
        if (!transport.IsConnected)
        {
            return;
        }

        var ids = GetActiveDeviceIds();
        foreach (var deviceId in ids)
        {
            try
            {
                await transport.SendFrameAsync(
                    MotorProtocol.BuildEnable(deviceId, false),
                    CancellationToken.None);
                if (log)
                {
                    AddLog($"已释放设备号 {deviceId}。");
                }
            }
            catch (Exception exception)
            {
                if (log)
                {
                    AddLog($"释放设备号 {deviceId} 失败：{exception.Message}");
                }
            }
        }
    }

    private async Task SendAsync(CanFrame frame, bool logTx, CancellationToken token)
    {
        if (logTx)
        {
            AddLog($"TX  0x{frame.Id:X3} [{frame.Data.Length}] {Convert.ToHexString(frame.Data)}");
        }

        await transport.SendFrameAsync(frame, token);
    }

    private void OnFrameReceived(object? sender, CanFrame frame)
    {
        lock (framesGate)
        {
            frames.Add(frame);
        }

        if (Tof8Protocol.TryDecodeMeasurement(
                frame,
                DateTimeOffset.Now,
                out var measurement))
        {
            UpdateTofMeasurement(measurement);
            return;
        }

        if (Tof8Protocol.TryDecodeStatus(
                frame,
                DateTimeOffset.Now,
                out var tofStatus) &&
            ConsumeExpectedTofStatus(tofStatus))
        {
            PostToUi(() => UpdateTofStatus(tofStatus));
            AddLog(
                $"TOF8 0x{tofStatus.DeviceId:X2} 通道 {tofStatus.Channel}：" +
                DescribeTofStatus(tofStatus));
            return;
        }

        if (scanning || frame.Id is not (0x0312 or 0x041A or
                >= 0x0100 and <= 0x017F))
        {
            return;
        }

        AddLog($"RX  0x{frame.Id:X3} [{frame.Data.Length}] {Convert.ToHexString(frame.Data)}");
    }

    private void UpdateTofMeasurement(Tof8Measurement measurement)
    {
        Tof8Measurement displayMeasurement;
        lock (tofGate)
        {
            if (!measurement.Valid && !measurement.NewData)
            {
                return;
            }

            latestTofByDevice[measurement.DeviceId] = measurement;
            if (measurement.Valid)
            {
                latestValidTofByDevice[measurement.DeviceId] = measurement;
            }

            displayMeasurement =
                measurement.Valid ||
                !latestValidTofByDevice.TryGetValue(
                    measurement.DeviceId,
                    out var previousValid)
                    ? measurement
                    : previousValid;
        }

        PostToUi(() =>
        {
            var isForwardBack =
                measurement.DeviceId == tofFrontBackDeviceId;
            var isLeft =
                measurement.DeviceId == tofLeftDeviceId;
            if (!isForwardBack && !isLeft)
            {
                return;
            }

            var hasPreviousValid = !measurement.Valid &&
                                   displayMeasurement.Valid;
            var positionName = isForwardBack ? "前后" : "左侧";
            var metricLabel = isForwardBack
                ? metricTofAValue
                : metricTofBValue;
            metricLabel.Text = displayMeasurement.Valid
                ? $"{displayMeasurement.DistanceMillimeters:0.0} mm"
                : "无效";
            metricLabel.ForeColor = measurement.Valid
                ? Theme.Text
                : hasPreviousValid
                    ? Theme.Warning
                    : Theme.Danger;
            UpdateTofPairStatus();
            var frontBack = GetLatestValidTofMeasurement(
                tofFrontBackDeviceId);
            var left = GetLatestValidTofMeasurement(
                tofLeftDeviceId);
            distanceChart.Add(
                frontBack is { Valid: true }
                    ? frontBack.DistanceMillimeters
                    : null,
                left is { Valid: true }
                    ? left.DistanceMillimeters
                    : null);
        });

        lock (tofGate)
        {
            lastTofReportLogAtByDevice.TryGetValue(
                measurement.DeviceId,
                out var lastLogAt);
            if (measurement.Kind == Tof8ReportKind.QueryResponse ||
                measurement.ReceivedAt - lastLogAt >=
                TimeSpan.FromMilliseconds(500))
            {
                lastTofReportLogAtByDevice[measurement.DeviceId] =
                    measurement.ReceivedAt;
                var text =
                    $"TOF8 0x{measurement.DeviceId:X2} " +
                    (measurement.Valid
                        ? $"{measurement.DistanceMillimeters:0.0} mm"
                        : "无效距离") +
                    $" raw={measurement.RawDistance} new={(measurement.NewData ? 1 : 0)}";
                AddLog(text);
            }
        }
    }

    private void UpdateTofPairStatus()
    {
        var frontBack = GetLatestTofMeasurement(tofFrontBackDeviceId);
        var left = GetLatestTofMeasurement(tofLeftDeviceId);
        static string Describe(Tof8Measurement? measurement)
        {
            if (measurement is null)
            {
                return "无应答";
            }

            return measurement.Valid ? "有效" : "无效";
        }

        tofStateValue.Text =
            $"前后 0x{tofFrontBackDeviceId:X2} {Describe(frontBack)} / " +
            $"左侧 0x{tofLeftDeviceId:X2} {Describe(left)}";
        if (frontBack is { Valid: true } &&
            left is { Valid: true })
        {
            tofStateValue.ForeColor = Theme.Positive;
        }
        else if (frontBack is null && left is null)
        {
            tofStateValue.ForeColor = Theme.Danger;
        }
        else
        {
            tofStateValue.ForeColor = Theme.Warning;
        }
    }

    private void UpdateTofStatus(Tof8Status status)
    {
        tofStateValue.Text = DescribeTofStatus(status);
        tofStateValue.ForeColor = status.Value == 0 &&
                                  status.Channel is
                                      Tof8Protocol.ResetSensorChannel or
                                      Tof8Protocol.ResetMcuChannel
            ? Theme.Positive
            : Theme.Warning;
    }

    private static string DescribeTofStatus(Tof8Status status)
    {
        return status.Channel switch
        {
            Tof8Protocol.ResolutionChannel when status.Value == 16 =>
                "分辨率 4×4",
            Tof8Protocol.ResolutionChannel when status.Value == 64 =>
                "分辨率 8×8",
            Tof8Protocol.ResolutionChannel =>
                $"分辨率代码 {status.Value}",
            Tof8Protocol.FrequencyChannel => $"刷新频率 {status.Value} Hz",
            Tof8Protocol.ContinuousSwitchChannel =>
                status.Value == 1 ? "连续测距已开启" : "连续测距已关闭",
            Tof8Protocol.ResetSensorChannel when status.Value == 0 =>
                "VL53Lx 复位完成",
            Tof8Protocol.ResetMcuChannel when status.Value == 0 =>
                "MCU 复位完成",
            _ => $"通道 {status.Channel} 返回 0x{status.Value:X2}"
        };
    }

    private void OnLineReceived(object? sender, string line)
    {
        if (line.StartsWith("RX  ", StringComparison.Ordinal) ||
            line.StartsWith("TX  ", StringComparison.Ordinal))
        {
            AppendRunLog(
                $"{DateTime.Now:HH:mm:ss.fff}  {line}\r\n");
            return;
        }

        AddLog(line);
    }

    private void OnTransportFaulted(object? sender, string message)
    {
        StopTofPolling();
        operationCancellation?.Cancel();
        AddLog(message);
        PostToUi(() =>
        {
            connectionState.Text = "CAN 连接故障";
            connectionState.ForeColor = Theme.Danger;
            initialPositionPreset = false;
            busy = false;
            UpdateControlState();
        });
    }

    private void AddSerialNumberItem(byte[] serialNumber)
    {
        var hex = Convert.ToHexString(serialNumber);
        var item = new ListViewItem(hex) { Tag = serialNumber };
        var role = serialNumberByRole
            .FirstOrDefault(pair =>
                string.Equals(
                    pair.Value,
                    hex,
                    StringComparison.OrdinalIgnoreCase))
            .Key;
        item.SubItems.Add(
            role > 0
                ? ActuatorRoleBindings.RoleNames[role - 1]
                : "未绑定");

        serialNumberList.Items.Add(item);
    }

    private void AddDeviceItem(
        int deviceId,
        bool heartbeat,
        int? position,
        bool ack)
    {
        var item = deviceList.Items
            .Cast<ListViewItem>()
            .FirstOrDefault(candidate =>
                candidate.Tag is int id && id == deviceId);
        if (item is null)
        {
            item = new ListViewItem(
                deviceId.ToString(CultureInfo.InvariantCulture))
            {
                Tag = deviceId
            };
            item.SubItems.Add(
                deviceId is >= 1 and <= ActuatorRoleBindings.RoleCount
                    ? ActuatorRoleBindings.RoleNames[deviceId - 1]
                    : "未映射");
            item.SubItems.Add("否");
            item.SubItems.Add("--");
            item.SubItems.Add("--");
            item.SubItems.Add("--");
            deviceList.Items.Add(item);
        }

        item.SubItems[1].Text =
            deviceId is >= 1 and <= ActuatorRoleBindings.RoleCount
                ? ActuatorRoleBindings.RoleNames[deviceId - 1]
                : "未映射";
        item.SubItems[2].Text = heartbeat ? "是" : "否";
        item.SubItems[3].Text =
            position?.ToString(CultureInfo.InvariantCulture) ?? "--";
        item.SubItems[4].Text = ack ? "是" : "--";
        item.SubItems[5].Text =
            serialNumberToDevice
                .FirstOrDefault(pair => pair.Value == deviceId)
                .Key ?? "--";
        RefreshMotorCards();
    }

    private void AddOrUpdateDeviceItem(
        int deviceId,
        bool heartbeat,
        int? position,
        bool ack,
        byte[]? serialNumber = null)
    {
        var item = deviceList.Items
            .Cast<ListViewItem>()
            .FirstOrDefault(candidate => candidate.Tag is int id && id == deviceId);
        if (item is null)
        {
            item = new ListViewItem(deviceId.ToString(CultureInfo.InvariantCulture))
            {
                Tag = deviceId
            };
            item.SubItems.Add(
                deviceId is >= 1 and <= ActuatorRoleBindings.RoleCount
                    ? ActuatorRoleBindings.RoleNames[deviceId - 1]
                    : "未映射");
            item.SubItems.Add("否");
            item.SubItems.Add("--");
            item.SubItems.Add("--");
            item.SubItems.Add("--");
            deviceList.Items.Add(item);
        }

        if (serialNumber is not null)
        {
            item.SubItems[5].Text = Convert.ToHexString(serialNumber);
        }

        item.SubItems[1].Text =
            deviceId is >= 1 and <= ActuatorRoleBindings.RoleCount
                ? ActuatorRoleBindings.RoleNames[deviceId - 1]
                : "未映射";
        if (heartbeat)
        {
            item.SubItems[2].Text = "是";
        }

        if (position is int value)
        {
            item.SubItems[3].Text = value.ToString(CultureInfo.InvariantCulture);
        }

        if (ack)
        {
            item.SubItems[4].Text = "是";
        }

        RefreshMotorCards();
    }

    private void UpdateDevicePosition(int deviceId, int position)
    {
        PostToUi(() =>
        {
            var item = deviceList.Items
                .Cast<ListViewItem>()
                .FirstOrDefault(candidate => candidate.Tag is int id && id == deviceId);
            if (item is not null)
            {
                item.SubItems[3].Text = position.ToString(CultureInfo.InvariantCulture);
            }

            RefreshMotorCards();
        });
    }

    private void UpdateDeviceAck(int deviceId, bool acknowledged)
    {
        PostToUi(() =>
        {
            var item = deviceList.Items
                .Cast<ListViewItem>()
                .FirstOrDefault(candidate => candidate.Tag is int id && id == deviceId);
            if (item is not null)
            {
                item.SubItems[4].Text = acknowledged ? "是" : "--";
            }

            RefreshMotorCards();
        });
    }

    private void OnSerialSelectionChanged()
    {
        if (serialNumberList.SelectedItems.Count != 1)
        {
            selectedSerialNumber.Text = "未选择 SN";
            return;
        }

        var item = serialNumberList.SelectedItems[0];
        selectedSerialNumber.Text = item.Text;
        var serialHex = item.Text.Trim();
        var role = serialNumberByRole
            .FirstOrDefault(pair =>
                string.Equals(
                    pair.Value,
                    serialHex,
                    StringComparison.OrdinalIgnoreCase))
            .Key;
        actuatorRoleCombo.SelectedIndex = role > 0
            ? role - 1
            : -1;
    }

    private void OnDeviceSelectionChanged()
    {
        if (deviceList.SelectedItems.Count == 1 &&
            deviceList.SelectedItems[0].Tag is int deviceId)
        {
            targetDeviceId.Value = deviceId;
            if (deviceId is >= 1 and <=
                ActuatorRoleBindings.RoleCount)
            {
                actuatorRoleCombo.SelectedIndex = deviceId - 1;
            }

            SelectMotorSlot(deviceId, synchronizeDeviceList: false);
        }
    }

    private void SelectMotorSlot(int slotNumber, bool synchronizeDeviceList = true)
    {
        if (slotNumber is < 1 or > MotorCount)
        {
            return;
        }

        if (IsConveyorSlot(slotNumber))
        {
            slotNumber = RightConveyorDeviceId;
        }

        selectedSlot = slotNumber;
        selectedMotorTitle.Text = IsConveyorSlot(slotNumber)
            ? "传送带"
            : $"电机 {slotNumber} · {AxisRoleNames[slotNumber - 1]}";
        metricSelectedMotorValue.Text = IsConveyorSlot(slotNumber)
            ? $"传送带 / 0x{RightConveyorDeviceId:X2} + " +
              $"0x{LeftConveyorDeviceId:X2}"
            : $"{AxisRoleNames[slotNumber - 1]} / 0x{slotNumber:X2}";
        targetDeviceId.Value = slotNumber;
        actuatorRoleCombo.SelectedIndex = slotNumber - 1;
        foreach (var card in motorCards)
        {
            card.Selected = card.SlotNumber == slotNumber ||
                            (IsConveyorSlot(slotNumber) &&
                             IsConveyorSlot(card.SlotNumber));
        }
        UpdateMotionMode();
        UpdateControlState();

        if (synchronizeDeviceList)
        {
            foreach (ListViewItem item in deviceList.Items)
            {
                item.Selected = item.Tag is int id &&
                                (id == slotNumber ||
                                 (IsConveyorSlot(slotNumber) &&
                                  IsConveyorSlot(id)));
            }
        }
    }

    private void RefreshMotorCards()
    {
        var itemsByDevice = deviceList.Items
            .Cast<ListViewItem>()
            .Where(item => item.Tag is int)
            .ToDictionary(item => (int)item.Tag!);
        var onlineCount = itemsByDevice.Values.Count(IsOnline);
        foreach (var card in motorCards)
        {
            if (IsConveyorSlot(card.SlotNumber))
            {
                if (card.SlotNumber == RightConveyorDeviceId)
                {
                    card.SetState(BuildConveyorCardState(itemsByDevice));
                }

                card.Selected = IsConveyorSlot(selectedSlot);
                continue;
            }

            itemsByDevice.TryGetValue(card.SlotNumber, out var item);
            if (item is null)
            {
                card.SetState(new MotorSlotState(
                    Online: false,
                    DeviceId: null,
                    Position: null,
                    SerialNumber: null,
                    StatusText: "未检测"));
                card.Selected = card.SlotNumber == selectedSlot;
                continue;
            }

            var serial = ReadSerial(item);
            var online = IsOnline(item);
            var status = item.SubItems[4].Text == "是"
                ? "在线"
                : online
                    ? "在线"
                    : "离线";
            var position = ReadPosition(item);
            var display = BuildMotorCardDisplay(card.SlotNumber, position);
            card.SetState(new MotorSlotState(
                Online: online,
                DeviceId: card.SlotNumber,
                Position: position,
                SerialNumber: serial,
                StatusText: status,
                DisplayValue: display.Value,
                MeasurementCaption: display.Caption));
            card.Selected = card.SlotNumber == selectedSlot;
        }

        metricMotorValue.Text = $"{onlineCount}/{MotorCount} 在线";
        metricMotorValue.ForeColor = onlineCount > 0
            ? Theme.Text
            : Theme.Muted;

        static bool IsOnline(ListViewItem item)
        {
            return item.SubItems[2].Text == "是" ||
                   item.SubItems[3].Text != "--";
        }

        static int? ReadPosition(ListViewItem item)
        {
            return int.TryParse(
                item.SubItems[3].Text,
                NumberStyles.Integer,
                CultureInfo.InvariantCulture,
                out var position)
                ? position
                : null;
        }

        static string? ReadSerial(ListViewItem item)
        {
            return item.SubItems[5].Text == "--"
                ? null
                : item.SubItems[5].Text;
        }
    }

    private MotorSlotState BuildConveyorCardState(
        IReadOnlyDictionary<int, ListViewItem> itemsByDevice)
    {
        itemsByDevice.TryGetValue(RightConveyorDeviceId, out var rightItem);
        itemsByDevice.TryGetValue(LeftConveyorDeviceId, out var leftItem);
        var rightOnline = rightItem is not null && IsDeviceOnline(rightItem);
        var leftOnline = leftItem is not null && IsDeviceOnline(leftItem);
        var bothOnline = rightOnline && leftOnline;
        var anyOnline = rightOnline || leftOnline;
        var rightPosition = ReadDevicePosition(rightItem);
        var leftPosition = ReadDevicePosition(leftItem);
        var linkedSerialCount =
            (ReadDeviceSerial(rightItem) is not null ? 1 : 0) +
            (ReadDeviceSerial(leftItem) is not null ? 1 : 0);
        var positionText =
            $"L{leftPosition?.ToString(CultureInfo.InvariantCulture) ?? "—"} / " +
            $"R{rightPosition?.ToString(CultureInfo.InvariantCulture) ?? "—"}";
        string displayValue;
        string measurementCaption;
        lock (tofGate)
        {
            if (conveyorTofNetMm is double netMm)
            {
                displayValue =
                    $"{netMm / 10.0:+0.00;-0.00;0.00} cm";
                measurementCaption = "货物净位移 / cm · 左侧 TOF";
            }
            else
            {
                displayValue = positionText;
                measurementCaption = "左侧 / 右侧位置 · 0.1 mm";
            }
        }

        var status = bothOnline
            ? "同步在线"
            : anyOnline
                ? "单侧在线"
                : "离线";
        return new MotorSlotState(
            Online: bothOnline,
            DeviceId: RightConveyorDeviceId,
            Position: rightPosition,
            SerialNumber: ReadDeviceSerial(rightItem),
            StatusText: status,
            DisplayValue: displayValue,
            MeasurementCaption: measurementCaption,
            IdentityText:
                $"设备 {RightConveyorDeviceId} + " +
                $"{LeftConveyorDeviceId} · 传送带 · {status}",
            SerialText: linkedSerialCount == 2
                ? "SN 已关联 2 / 2"
                : $"SN 已关联 {linkedSerialCount} / 2",
            AccessibleDescription:
                $"传送带，{status}，左侧位置 " +
                $"{leftPosition?.ToString(CultureInfo.InvariantCulture) ?? "无"}，" +
                $"右侧位置 " +
                $"{rightPosition?.ToString(CultureInfo.InvariantCulture) ?? "无"}");

        static bool IsDeviceOnline(ListViewItem item)
        {
            return item.SubItems[2].Text == "是" ||
                   item.SubItems[3].Text != "--";
        }

        static int? ReadDevicePosition(ListViewItem? item)
        {
            return item is not null &&
                   int.TryParse(
                       item.SubItems[3].Text,
                       NumberStyles.Integer,
                       CultureInfo.InvariantCulture,
                       out var position)
                ? position
                : null;
        }

        static string? ReadDeviceSerial(ListViewItem? item)
        {
            return item is null || item.SubItems[5].Text == "--"
                ? null
                : item.SubItems[5].Text;
        }
    }

    private List<int> GetActiveDeviceIds()
    {
        return deviceList.Items
            .Cast<ListViewItem>()
            .Select(item => item.Tag)
            .OfType<int>()
            .Where(id => id is >= 1 and < 255)
            .Distinct()
            .OrderBy(id => id)
            .ToList();
    }

    private bool TryReadMotion(
        out double distance,
        out uint speed,
        out uint acceleration,
        out ushort wheelHundredths,
        bool showErrorDialog = true)
    {
        distance = 0;
        speed = 0;
        acceleration = 0;
        wheelHundredths = 0;
        void ShowInputError(string message)
        {
            AddLog(message);
            workState.Text = message;
            if (showErrorDialog)
            {
                MessageBox.Show(
                    this,
                    message,
                    "参数错误");
            }
        }

        double requestedTarget;
        if (IsGripperSlot(selectedSlot))
        {
            var selectedState = clawMotionState.SelectedItem as string;
            requestedTarget = selectedState switch
            {
                GripperExtendedState => GripperTravelCm,
                GripperRetractedState => -GripperTravelCm,
                GripperPartialRetractedState => -GripperPartialRetractTravelCm,
                _ => throw new InvalidOperationException(
                    "请选择钩爪运动状态。")
            };
        }
        else if (!TryReadDouble(distanceMm, out requestedTarget) ||
                 requestedTarget == 0)
        {
            ShowInputError("目标必须是非零数值。");
            return false;
        }

        distance = requestedTarget;

        double speedMetersPerSecondValue;
        double accelerationMetersPerSecond2Value;
        double wheelMm;
        if (IsConveyorSlot(selectedSlot))
        {
            if (!TryReadPositiveDouble(
                    conveyorSpeedMetersPerSecond,
                    out var conveyorSpeed) ||
                !TryReadPositiveDouble(
                    conveyorAccelerationMetersPerSecond2,
                    out var conveyorAcceleration) ||
                !TryReadPositiveDouble(wheelDiameterMm, out wheelMm))
            {
                ShowInputError(
                    "传送带速度、加速度和轮径必须是正数。");
                return false;
            }

            speedMetersPerSecondValue = conveyorSpeed;
            accelerationMetersPerSecond2Value = conveyorAcceleration;
        }
        else if (IsRotatingArmSlot(selectedSlot))
        {
            if (!TryReadPositiveDouble(
                    speedMetersPerSecond,
                    out var rotatingSpeed) ||
                !TryReadPositiveDouble(
                    accelerationMetersPerSecond2,
                    out var rotatingAcceleration))
            {
                ShowInputError("速度和加速度必须是正数。");
                return false;
            }

            speedMetersPerSecondValue = rotatingSpeed;
            accelerationMetersPerSecond2Value = rotatingAcceleration;
            wheelMm = RotatingArmKinematics.WheelDiameterMillimeters;
        }
        else if (!TryReadPositiveDouble(
                     speedMetersPerSecond,
                     out speedMetersPerSecondValue) ||
                 !TryReadPositiveDouble(
                     accelerationMetersPerSecond2,
                     out accelerationMetersPerSecond2Value) ||
                 !TryReadPositiveDouble(wheelDiameterMm, out wheelMm))
        {
            ShowInputError("速度、加速度和轮径必须是正数。");
            return false;
        }

        speed = checked((uint)Math.Round(
            speedMetersPerSecondValue * 10000.0,
            MidpointRounding.AwayFromZero));
        acceleration = checked((uint)Math.Round(
            accelerationMetersPerSecond2Value * 10000.0,
            MidpointRounding.AwayFromZero));
        wheelHundredths = GetWheelHundredthsForSlot(selectedSlot, wheelMm);

        return true;
    }

    private void UpdateMotionMode()
    {
        var isGripper = IsGripperSlot(selectedSlot);
        var isAngle = IsRotatingArmSlot(selectedSlot);
        var isConveyor = IsConveyorSlot(selectedSlot);
        motionActionValue.Text = isAngle
            ? "角度"
            : isGripper
                ? "状态"
                : isConveyor
                    ? "距离 (cm)"
                    : "距离";
        motionValueTitle.Text = isAngle
            ? "目标输出角度(°)"
            : isGripper
                ? "运动状态"
                : isConveyor
                    ? "货物移动距离(cm)"
                    : "目标距离(cm)";
        distanceMm.PlaceholderText = isAngle
            ? "如 90"
            : isConveyor
                ? "如 10；负值反向"
                : "如 50";
        distanceMm.Visible = !isGripper;
        clawMotionState.Visible = isGripper;
        conveyorSpeedTitle.Visible = isConveyor;
        conveyorSpeedMetersPerSecond.Visible = isConveyor;
        conveyorAccelerationTitle.Visible = isConveyor;
        conveyorAccelerationMetersPerSecond2.Visible = isConveyor;
        if (motionParameters is not null)
        {
            motionParameters.RowStyles[0].Height = isConveyor ? 38F : 0F;
            motionParameters.RowStyles[1].Height = isConveyor ? 38F : 0F;
        }

        if (motionSectionTable is not null)
        {
            motionSectionTable.RowStyles[1].Height =
                isConveyor ? 188F : 112F;
            motionSectionTable.PerformLayout();
        }

        countsPerTurn.Enabled =
            !busy && isAngle;
    }

    private (string? Value, string? Caption) BuildMotorCardDisplay(
        int slotNumber,
        int? position)
    {
        if (IsGripperSlot(slotNumber))
        {
            return (gripperState, "机械状态");
        }

        if (IsMovingArmSlot(slotNumber))
        {
            lock (tofGate)
            {
                if (movingArmTofNetMm is not double netMm)
                {
                    return ("—", "TOF 净位移 / cm（请先预置 0）");
                }

                return (
                    $"{netMm / 10.0:+0.00;-0.00;0.00} cm",
                    "TOF 净位移 / cm");
            }
        }

        if (position is not int rawPosition)
        {
            return (null, null);
        }

        if (IsRotatingArmSlot(slotNumber))
        {
            var angle = RotatingArmKinematics.CountsToOutputAngle(
                rawPosition);
            return (
                $"{angle:+0.0;-0.0;0.0}°",
                $"当前输出角度 / 减速比 " +
                $"{RotatingArmKinematics.GearRatio:0.###}:1");
        }

        return (null, null);
    }

    private static bool IsMovingArmSlot(int slotNumber)
    {
        return slotNumber == MovingArmDeviceId;
    }

    private static bool IsGripperSlot(int slotNumber)
    {
        return slotNumber == GripperDeviceId;
    }

    private static bool IsRightConveyorSlot(int slotNumber)
    {
        return slotNumber == RightConveyorDeviceId;
    }

    private static bool IsLeftConveyorSlot(int slotNumber)
    {
        return slotNumber == LeftConveyorDeviceId;
    }

    private static bool IsConveyorSlot(int slotNumber)
    {
        return IsRightConveyorSlot(slotNumber) ||
               IsLeftConveyorSlot(slotNumber);
    }

    private static bool IsRotatingArmSlot(int slotNumber)
    {
        return slotNumber == RotatingArmDeviceId;
    }

    private static double GetWheelDiameterMmForSlot(
        int slotNumber,
        double configuredWheelMm)
    {
        return IsRotatingArmSlot(slotNumber)
            ? RotatingArmKinematics.WheelDiameterMillimeters
            : configuredWheelMm;
    }

    private static ushort GetWheelHundredthsForSlot(
        int slotNumber,
        double configuredWheelMm)
    {
        return checked((ushort)Math.Round(
            GetWheelDiameterMmForSlot(slotNumber, configuredWheelMm) * 100.0,
            MidpointRounding.AwayFromZero));
    }

    private static uint ParseMetersPerSecondToProtocol(
        string text,
        string name)
    {
        if (!double.TryParse(
                text.Trim(),
                NumberStyles.Float,
                CultureInfo.InvariantCulture,
                out var value) ||
            !double.IsFinite(value) ||
            value <= 0)
        {
            throw new FormatException($"{name}必须是大于 0 的数值。");
        }

        var protocolValue = Math.Round(
            value * 10000.0,
            MidpointRounding.AwayFromZero);
        if (protocolValue > uint.MaxValue)
        {
            throw new OverflowException($"{name}超出协议允许范围。");
        }

        return checked((uint)protocolValue);
    }

    private static string ConvertLegacyMillimetersToMeters(string text)
    {
        if (!double.TryParse(
                text.Trim(),
                NumberStyles.Float,
                CultureInfo.InvariantCulture,
                out var millimetersPerSecond) ||
            !double.IsFinite(millimetersPerSecond))
        {
            return text;
        }

        return (millimetersPerSecond / 1000.0).ToString(
            "0.####",
            CultureInfo.InvariantCulture);
    }

    private static bool TryReadDouble(TextBox box, out double value)
    {
        return double.TryParse(
            box.Text.Trim(),
            NumberStyles.Float,
            CultureInfo.InvariantCulture,
            out value) &&
            double.IsFinite(value);
    }

    private static bool TryReadPositiveDouble(TextBox box, out double value)
    {
        return TryReadDouble(box, out value) && value > 0;
    }

    private static string NonBlankOrDefault(
        string? value,
        string fallback)
    {
        return string.IsNullOrWhiteSpace(value)
            ? fallback
            : value.Trim();
    }

    private int FrameCount()
    {
        lock (framesGate)
        {
            return frames.Count;
        }
    }

    private IReadOnlyList<CanFrame> FramesSince(int index)
    {
        lock (framesGate)
        {
            return frames.Skip(index).ToArray();
        }
    }

    private void AddLog(string text)
    {
        var line = $"{DateTime.Now:HH:mm:ss.fff}  {text}\r\n";
        AppendRunLog(line);
    }

    private void AppendRunLog(string line)
    {
        try
        {
            lock (runLogGate)
            {
                File.AppendAllText(runLogPath, line);
            }
        }
        catch
        {
        }
    }

    private void PostToUi(Action action)
    {
        if (IsDisposed || Disposing)
        {
            return;
        }

        if (InvokeRequired)
        {
            try
            {
                BeginInvoke(action);
            }
            catch (InvalidOperationException)
            {
            }
        }
        else
        {
            action();
        }
    }

    private void UpdateControlState()
    {
        var connected = transport.IsConnected;
        portCombo.Enabled = !connected && !busy;
        bitrateCombo.Enabled = !connected && !busy;
        refreshButton.Enabled = !connected && !busy;
        connectButton.Enabled = !busy;
        connectButton.Text = connected ? "断开 CAN" : "连接 CAN";
        initializeMotorsButton.Enabled = connected && !busy;
        initializeMotorsButton.Text = initialized ? "重新初始化" : "初始化电机";
        scanButton.Enabled = connected && !busy;
        bindButton.Enabled = connected && !busy;
        autoBindButton.Enabled = connected && !busy;
        moveSelectedButton.Enabled = connected && initialized && !busy;
        singleAxisJogButton.Enabled =
            connected && initialized && !busy;
        zeroPositionsButton.Enabled = connected && !busy;
        deviceInitializationButton.Enabled =
            connected && initialized && !busy;
        takeGoodsButton.Enabled =
            connected && initialized && !busy;
        reverseTakeGoodsButton.Enabled =
            connected && initialized && !busy;
        deliverGoodsButton.Enabled =
            connected && initialized && !busy;
        reverseDeliverGoodsButton.Enabled =
            connected && initialized && !busy;
        startTofButton.Enabled = connected && !busy;
        stopTofButton.Enabled = connected && !busy;
        resetTofButton.Enabled = connected && !busy;
        tofRoiStart.Enabled = !busy;
        tofRoiEnd.Enabled = !busy;
        tofLightThreshold.Enabled = !busy;
        tofRotation.Enabled = !busy;
        tofMode.Enabled = !busy;
        tofFrontBackDeviceIdBox.Enabled = !busy;
        tofLeftDeviceIdBox.Enabled = !busy;
        countsPerTurn.Enabled =
            !busy && IsRotatingArmSlot(selectedSlot);
        clawMotionState.Enabled = !busy;
        distanceMm.Enabled = !busy &&
                             !IsGripperSlot(selectedSlot);
        conveyorSpeedMetersPerSecond.Enabled =
            !busy && IsConveyorSlot(selectedSlot);
        conveyorAccelerationMetersPerSecond2.Enabled =
            !busy && IsConveyorSlot(selectedSlot);
        stopAllButton.Enabled = connected;
        if (!connected)
        {
            connectionState.Text = "未连接";
            connectionState.ForeColor = Theme.Muted;
        }
        else if (!connectionState.Text.StartsWith("已连接", StringComparison.Ordinal))
        {
            connectionState.ForeColor = Theme.Positive;
        }
    }

    private async void OnFormClosing(object? sender, FormClosingEventArgs e)
    {
        if (allowClose)
        {
            return;
        }

        e.Cancel = true;
        allowClose = true;
        SaveParameters();
        operationCancellation?.Cancel();
        StopTofPolling();
        try
        {
            await TryReleaseAllAsync(log: false);
            await transport.DisconnectAsync();
            transport.FrameReceived -= OnFrameReceived;
            transport.LineReceived -= OnLineReceived;
            transport.Faulted -= OnTransportFaulted;
        }
        finally
        {
            Close();
        }
    }

    private enum QuickTaskDirection
    {
        Forward,
        Reverse
    }

    private sealed record MoveResult(
        bool SelfMoved,
        bool TargetReached,
        bool OtherMoved,
        IReadOnlyList<int> MovedDeviceIds);

    private sealed class StoredWorkbenchSettings
    {
        public string Distance { get; init; } = "10";
        public string Speed { get; init; } = "0.02";
        public string Acceleration { get; init; } = "0.05";
        public string ConveyorSpeed { get; init; } = "0.2";
        public string ConveyorAcceleration { get; init; } = "0.5";
        public int SpeedUnitVersion { get; init; }
        public string WheelDiameter { get; init; } = "75.5";
        public string CountsPerTurn { get; init; } = "2372";
        public string GripperState { get; init; } = "收回";
        public int RotatingArmAngleUnitVersion { get; init; }
        public int TorqueLevel { get; init; } = 1;
        public bool DirectionBit { get; init; } = true;
        public Dictionary<int, double> CountsPerMillimeterByDevice { get; init; } = new();
        public int? MovingArmPickupEncoderPosition { get; init; }
        public int? MovingArmReversePickupEncoderPosition { get; init; }
        public Dictionary<int, string> SerialNumberByActuatorRole { get; init; } = new();
        public int ActuatorMappingVersion { get; init; }
        public int MotionMode { get; init; }
        public string TofRoiStart { get; init; } = "0x11";
        public string TofRoiEnd { get; init; } = "0x22";
        public string TofLightThreshold { get; init; } = "0xFF";
        public string TofRotation { get; init; } = "0x00";
        public string TofMode { get; init; } = "0x05";
        public string TofFrontBackDeviceIdText { get; init; } = "25";
        public string TofLeftDeviceIdText { get; init; } = "26";
    }

    private sealed record BindResult(
        bool Seen,
        int? Position,
        bool Acknowledged);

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
