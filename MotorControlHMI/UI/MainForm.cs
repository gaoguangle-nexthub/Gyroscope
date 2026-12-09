using System.Collections.Concurrent;
using System.Globalization;
using System.IO.Ports;
using System.Text.Json;
using MotorControlHMI.Models;
using MotorControlHMI.Protocol;
using MotorControlHMI.Services;

namespace MotorControlHMI.UI;

internal sealed class MainForm : Form
{
    private readonly bool demoMode;
    private readonly MotorController controller;
    private readonly CancellationTokenSource lifetimeCancellation = new();
    private readonly ConcurrentQueue<MotorSample> pendingSamples = new();
    private readonly ConcurrentQueue<CanFrame> pendingFrames = new();
    private readonly ConcurrentQueue<string> pendingLogs = new();
    private readonly System.Windows.Forms.Timer uiTimer;
    private readonly string settingsPath;

    private readonly ComboBox portCombo = Theme.ComboBox();
    private readonly ComboBox bitrateCombo = Theme.ComboBox();
    private readonly FlatButton refreshButton = new("刷新");
    private readonly FlatButton connectButton = new("连接 CAN", primary: true);
    private readonly FlatButton multiMotorButton = new("飞箱调试台");
    private readonly Label connectionState = Theme.Label("未连接", 9F, Theme.Muted, FontStyle.Bold);

    private readonly TextBox deviceIdBox = Theme.TextBox();
    private readonly TextBox queryDeviceIdBox = Theme.TextBox("255");
    private readonly TextBox countsPerTurnBox = Theme.TextBox();
    private readonly TextBox speedBox = Theme.TextBox("100");
    private readonly TextBox accelerationBox = Theme.TextBox("100");
    private readonly TextBox toleranceBox = Theme.TextBox("10");
    private readonly TextBox settleBox = Theme.TextBox("3");
    private readonly TextBox timeoutBox = Theme.TextBox("30000");
    private readonly TextBox pollBox = Theme.TextBox("100");
    private readonly ComboBox byteOrderCombo = Theme.ComboBox();
    private readonly ComboBox responseLayoutCombo = Theme.ComboBox();
    private readonly CheckBox safetyCheck = new();
    private readonly Label profileWarning = Theme.Label(
        "设备号和电机轴一圈位置计数必须填写后才能运动。",
        8.5F,
        Theme.Warning);

    private readonly FlatButton enableButton = new("使能电机");
    private readonly FlatButton releaseButton = new("释放电机");
    private readonly FlatButton rotatePositiveButton = new("正向旋转 360°", primary: true);
    private readonly FlatButton rotateNegativeButton = new("反向旋转 360°");
    private readonly FlatButton initializeButton = new("查询设备 ID");
    private readonly FlatButton stopButton = new("停止并释放", primary: false) { Danger = true };

    private readonly TextBox amplitudeBox = Theme.TextBox("45");
    private readonly TextBox dwellBox = Theme.TextBox("1000");
    private readonly TextBox cyclesBox = Theme.TextBox("0");
    private readonly FlatButton runBackAndForthButton = new("开始往返运行", primary: true);
    private readonly TextBox initializationFrameBox = Theme.TextBox();
    private readonly TextBox wheelDiameterBox = Theme.TextBox("75.5");
    private readonly FlatButton sendInitializationButton = new("执行五步出厂初始化", primary: true);
    private readonly CheckBox scanInitializationIdsCheck = new();

    private readonly AngleDial dial = new();
    private readonly Label positionValue = MetricValue("--");
    private readonly Label turnsValue = MetricValue("--");
    private readonly Label statusValue = MetricValue("未连接");
    private readonly Label errorValue = MetricValue("无");
    private readonly Label feedbackAgeValue = MetricValue("--");
    private readonly Label torqueFeedbackValue = MetricValue("--");
    private readonly NumericUpDown torqueLevelBox = Theme.NumberBox(
        MotorTorqueLimits.MaximumLevel,
        MotorTorqueLimits.MinimumLevel,
        MotorTorqueLimits.MaximumLevel);
    private readonly Label torqueConfigValue = Theme.Label(
        "Byte3 FF · 15/15",
        8.5F,
        Theme.Muted);
    private readonly FlatButton applyTorqueButton = new("应用力矩", primary: false);
    private readonly MotorTrendChart trendChart = new();
    private readonly Label chartState = Theme.Label("等待实时位置", 8.5F, Theme.Muted);
    private readonly RichTextBox eventLog = new();
    private readonly ListView frameList = new();
    private readonly Label footerText = Theme.Label(
        "CAN 1 Mbit/s · 所有运动命令均要求位置反馈判定到位",
        8.5F,
        Theme.Faint);

    private MotorProfile currentProfile = MotorProfile.Default;
    private Task? activeOperation;
    private CancellationTokenSource? userOperationCancellation;
    private DateTimeOffset? lastSampleAt;
    private bool updatingProfile;
    private bool closing;
    private bool wasConnected;
    private bool initializationRunning;
    private double? targetAngle;

    public MainForm(bool demoMode)
    {
        this.demoMode = demoMode;
        settingsPath = Path.Combine(
            Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData),
            "MotorControlHMI",
            "motor-profile.json");

        Text = demoMode ? "电机 CAN 控制台 - 演示模式" : "电机 CAN 控制台";
        StartPosition = FormStartPosition.CenterScreen;
        MinimumSize = new Size(1180, 760);
        Size = new Size(1460, 900);
        WindowState = FormWindowState.Maximized;
        BackColor = Theme.Ground;
        ForeColor = Theme.Text;
        Font = Theme.Ui(9F);
        AutoScaleMode = AutoScaleMode.Dpi;
        KeyPreview = true;
        DoubleBuffered = true;

        controller = new MotorController(
            demoMode ? new DemoMotorTransport() : new SlcanTransport());
        controller.SampleReceived += OnSampleReceived;
        controller.FrameReceived += OnFrameReceived;
        controller.StatusChanged += OnControllerStatusChanged;
        controller.DeviceDetected += OnDeviceDetected;
        controller.ErrorRaised += OnControllerError;
        controller.TargetAngleChanged += OnTargetAngleChanged;
        controller.DiagnosticReceived += OnDiagnosticReceived;

        BuildLayout();
        LoadSettings();
        UpdateProfileFromControls(showErrors: false);
        UpdateControlState();

        uiTimer = new System.Windows.Forms.Timer { Interval = 50 };
        uiTimer.Tick += OnUiTimerTick;
        uiTimer.Start();

        FormClosing += OnFormClosing;
        Shown += OnShown;
    }

    private void BuildLayout()
    {
        var root = new TableLayoutPanel
        {
            Dock = DockStyle.Fill,
            BackColor = Theme.Ground,
            Padding = new Padding(22, 14, 22, 12),
            ColumnCount = 1,
            RowCount = 3,
            Margin = Padding.Empty
        };
        root.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100F));
        root.RowStyles.Add(new RowStyle(SizeType.Absolute, 82F));
        root.RowStyles.Add(new RowStyle(SizeType.Percent, 100F));
        root.RowStyles.Add(new RowStyle(SizeType.Absolute, 28F));
        root.Controls.Add(BuildHeader(), 0, 0);
        root.Controls.Add(BuildBody(), 0, 1);
        root.Controls.Add(footerText, 0, 2);
        Controls.Add(root);
    }

    private Control BuildHeader()
    {
        var header = new TableLayoutPanel
        {
            Dock = DockStyle.Fill,
            ColumnCount = 2,
            RowCount = 1,
            Margin = Padding.Empty,
            Padding = Padding.Empty,
            BackColor = Theme.Ground
        };
        header.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 46F));
        header.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 54F));

        var identity = new TableLayoutPanel
        {
            Dock = DockStyle.Fill,
            ColumnCount = 1,
            RowCount = 3,
            Margin = Padding.Empty,
            Padding = new Padding(2, 4, 0, 0)
        };
        identity.RowStyles.Add(new RowStyle(SizeType.Absolute, 35F));
        identity.RowStyles.Add(new RowStyle(SizeType.Absolute, 24F));
        identity.RowStyles.Add(new RowStyle(SizeType.Percent, 100F));
        identity.Controls.Add(
            Theme.Label("MOTION / CAN STUDIO", 19F, Theme.Text, FontStyle.Bold),
            0,
            0);
        identity.Controls.Add(
            Theme.Label(
                demoMode ? "独立电机控制上位机 · 硬件仿真" : "独立电机控制上位机 · CANable2 / SLCAN",
                9F,
                Theme.Muted),
            0,
            1);
        identity.Controls.Add(connectionState, 0, 2);

        var quickConnect = new TableLayoutPanel
        {
            Dock = DockStyle.Fill,
            ColumnCount = 6,
            RowCount = 1,
            Margin = Padding.Empty,
            Padding = new Padding(0, 18, 0, 18)
        };
        quickConnect.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 132F));
        quickConnect.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 126F));
        quickConnect.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 70F));
        quickConnect.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100F));
        quickConnect.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 110F));
        quickConnect.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 126F));

        portCombo.Width = 120;
        portCombo.Height = 34;
        bitrateCombo.Width = 114;
        bitrateCombo.Height = 34;
        foreach (var bitrate in CanBitrateOption.All)
        {
            bitrateCombo.Items.Add(bitrate);
        }

        bitrateCombo.DisplayMember = nameof(CanBitrateOption.Name);
        bitrateCombo.SelectedIndex = 0;
        quickConnect.Controls.Add(portCombo, 0, 0);
        quickConnect.Controls.Add(bitrateCombo, 1, 0);
        quickConnect.Controls.Add(refreshButton, 2, 0);
        quickConnect.Controls.Add(new Panel { Dock = DockStyle.Fill, Margin = Padding.Empty }, 3, 0);
        quickConnect.Controls.Add(connectButton, 4, 0);
        quickConnect.Controls.Add(multiMotorButton, 5, 0);
        header.Controls.Add(identity, 0, 0);
        header.Controls.Add(quickConnect, 1, 0);

        refreshButton.Click += (_, _) => RefreshPorts();
        connectButton.Click += async (_, _) => await ToggleConnectionAsync();
        multiMotorButton.Click += (_, _) => OpenMultiMotorWorkbench();
        return header;
    }

    private void OpenMultiMotorWorkbench()
    {
        if (demoMode)
        {
            MessageBox.Show(
                this,
                "飞箱调试台只连接真实 CANable2，不支持演示传输。",
                "飞箱调试台",
                MessageBoxButtons.OK,
                MessageBoxIcon.Information);
            return;
        }

        if (controller.IsConnected)
        {
            MessageBox.Show(
                this,
                "请先断开当前单电机页面的 CAN 连接，再打开飞箱调试台。",
                "串口正在使用",
                MessageBoxButtons.OK,
                MessageBoxIcon.Warning);
            return;
        }

        using var workbench = new MultiMotorWorkbenchForm();
        workbench.ShowDialog(this);
    }

    private Control BuildBody()
    {
        var body = new TableLayoutPanel
        {
            Dock = DockStyle.Fill,
            ColumnCount = 2,
            RowCount = 1,
            Margin = Padding.Empty,
            Padding = Padding.Empty,
            BackColor = Theme.Ground
        };
        body.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 408F));
        body.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100F));

        var leftScroll = new Panel
        {
            Dock = DockStyle.Fill,
            AutoScroll = true,
            BackColor = Theme.Ground,
            Padding = new Padding(0, 0, 10, 0),
            Margin = new Padding(0, 0, 10, 0)
        };
        var leftStack = new FlowLayoutPanel
        {
            Dock = DockStyle.Top,
            AutoSize = true,
            AutoSizeMode = AutoSizeMode.GrowAndShrink,
            FlowDirection = FlowDirection.TopDown,
            WrapContents = false,
            BackColor = Theme.Ground,
            Margin = Padding.Empty,
            Padding = Padding.Empty
        };
        leftStack.SizeChanged += (_, _) =>
        {
            foreach (Control child in leftStack.Controls)
            {
                child.Width = Math.Max(300, leftScroll.ClientSize.Width - 20);
            }
        };

        leftStack.Controls.Add(BuildProfileCard());
        leftStack.Controls.Add(BuildManualActionsCard());
        leftStack.Controls.Add(BuildBackAndForthCard());
        leftStack.Controls.Add(BuildManualInitializationCard());
        leftStack.Controls.Add(BuildSafetyCard());
        leftScroll.Controls.Add(leftStack);

        body.Controls.Add(leftScroll, 0, 0);
        body.Controls.Add(BuildWorkspace(), 1, 0);
        return body;
    }

    private Control BuildProfileCard()
    {
        var card = new CardPanel { Height = 469 };
        var table = new TableLayoutPanel
        {
            Dock = DockStyle.Fill,
            ColumnCount = 2,
            RowCount = 1,
            Margin = Padding.Empty,
            Padding = Padding.Empty
        };
        table.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 154F));
        table.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100F));
        table.RowStyles.Add(new RowStyle(SizeType.Absolute, 38F));
        table.Controls.Add(
            Theme.Label("电机与协议参数", 11F, Theme.Text, FontStyle.Bold),
            0,
            0);
        table.SetColumnSpan(table.GetControlFromPosition(0, 0)!, 2);

        AddSettingRow(table, "控制设备号", deviceIdBox);
        AddSettingRow(table, "查询设备号", queryDeviceIdBox);
        AddSettingRow(table, "一圈位置计数", countsPerTurnBox);
        AddSettingRow(table, "速度 (0.1 mm/s)", speedBox);
        AddSettingRow(table, "加速度", accelerationBox);
        AddSettingRow(table, "到位容差", toleranceBox);
        AddSettingRow(table, "稳定采样次数", settleBox);
        AddSettingRow(table, "运动超时 (ms)", timeoutBox);
        AddSettingRow(table, "位置轮询 (ms)", pollBox);

        byteOrderCombo.Items.AddRange(
        [
            new Choice<ByteOrderMode>("小端 (推荐)", ByteOrderMode.LittleEndian),
            new Choice<ByteOrderMode>("大端", ByteOrderMode.BigEndian)
        ]);
        byteOrderCombo.SelectedIndex = 0;
        AddSettingRow(table, "数值字节序", byteOrderCombo);

        responseLayoutCombo.Items.AddRange(
        [
            new Choice<PositionResponseLayout>(
                "自动识别",
                PositionResponseLayout.Auto),
            new Choice<PositionResponseLayout>(
                "Data[0-3] 数值",
                PositionResponseLayout.ValueAtStart),
            new Choice<PositionResponseLayout>(
                "命令+设备+数值",
                PositionResponseLayout.CommandDeviceValue),
            new Choice<PositionResponseLayout>(
                "设备+命令+数值",
                PositionResponseLayout.DeviceCommandValue)
        ]);
        responseLayoutCombo.SelectedIndex = 0;
        AddSettingRow(table, "位置应答布局", responseLayoutCombo);

        safetyCheck.Text = "已核对设备号、一圈位置计数、速度/加速度及接线";
        safetyCheck.ForeColor = Theme.Text;
        safetyCheck.Font = Theme.Ui(8.5F);
        safetyCheck.BackColor = Theme.Surface;
        safetyCheck.Dock = DockStyle.Fill;
        safetyCheck.Margin = new Padding(0, 4, 0, 2);
        table.RowCount++;
        table.RowStyles.Add(new RowStyle(SizeType.Absolute, 32F));
        table.Controls.Add(safetyCheck, 0, table.RowCount - 1);
        table.SetColumnSpan(safetyCheck, 2);

        table.RowCount++;
        table.RowStyles.Add(new RowStyle(SizeType.Absolute, 28F));
        table.Controls.Add(profileWarning, 0, table.RowCount - 1);
        table.SetColumnSpan(profileWarning, 2);

        card.Controls.Add(table);
        foreach (Control control in new Control[]
                 {
                     deviceIdBox, queryDeviceIdBox, countsPerTurnBox, speedBox, accelerationBox,
                     toleranceBox, settleBox, timeoutBox, pollBox
                 })
        {
            control.TextChanged += OnProfileControlChanged;
        }

        byteOrderCombo.SelectedIndexChanged += OnProfileControlChanged;
        responseLayoutCombo.SelectedIndexChanged += OnProfileControlChanged;
        safetyCheck.CheckedChanged += (_, _) => UpdateControlState();
        return card;
    }

    private Control BuildManualActionsCard()
    {
        var card = new CardPanel { Height = 242 };
        var table = new TableLayoutPanel
        {
            Dock = DockStyle.Fill,
            ColumnCount = 2,
            RowCount = 4,
            Margin = Padding.Empty,
            Padding = Padding.Empty
        };
        table.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 50F));
        table.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 50F));
        table.RowStyles.Add(new RowStyle(SizeType.Absolute, 38F));
        table.RowStyles.Add(new RowStyle(SizeType.Absolute, 44F));
        table.RowStyles.Add(new RowStyle(SizeType.Absolute, 44F));
        table.RowStyles.Add(new RowStyle(SizeType.Absolute, 52F));
        var title = Theme.Label("单次控制", 11F, Theme.Text, FontStyle.Bold);
        table.Controls.Add(title, 0, 0);
        table.SetColumnSpan(title, 2);
        table.Controls.Add(enableButton, 0, 1);
        table.Controls.Add(releaseButton, 1, 1);
        table.Controls.Add(rotatePositiveButton, 0, 2);
        table.Controls.Add(rotateNegativeButton, 1, 2);
        table.Controls.Add(initializeButton, 0, 3);
        table.Controls.Add(stopButton, 1, 3);

        enableButton.Click += async (_, _) =>
            await RunShortCommandAsync(
                "使能",
                token => controller.EnableAsync(token));
        releaseButton.Click += async (_, _) =>
            await RunShortCommandAsync(
                "释放",
                token => controller.ReleaseAsync(token));
        rotatePositiveButton.Click += async (_, _) =>
            await StartRotationAsync(1);
        rotateNegativeButton.Click += async (_, _) =>
            await StartRotationAsync(-1);
        initializeButton.Click += async (_, _) => await InitializeMotorAsync();
        stopButton.Click += async (_, _) => await StopMotionAsync();
        card.Controls.Add(table);
        return card;
    }

    private Control BuildBackAndForthCard()
    {
        var card = new CardPanel { Height = 248 };
        var table = new TableLayoutPanel
        {
            Dock = DockStyle.Fill,
            ColumnCount = 2,
            RowCount = 5,
            Margin = Padding.Empty,
            Padding = Padding.Empty
        };
        table.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 154F));
        table.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100F));
        table.RowStyles.Add(new RowStyle(SizeType.Absolute, 38F));
        table.RowStyles.Add(new RowStyle(SizeType.Absolute, 36F));
        table.RowStyles.Add(new RowStyle(SizeType.Absolute, 36F));
        table.RowStyles.Add(new RowStyle(SizeType.Absolute, 36F));
        table.RowStyles.Add(new RowStyle(SizeType.Absolute, 52F));
        var title = Theme.Label("定时往返", 11F, Theme.Text, FontStyle.Bold);
        table.Controls.Add(title, 0, 0);
        table.SetColumnSpan(title, 2);
        AddFixedRow(table, 1, "角度幅值 (°)", amplitudeBox);
        AddFixedRow(table, 2, "端点停留 (ms)", dwellBox);
        AddFixedRow(table, 3, "循环次数 (0=无限)", cyclesBox);
        table.Controls.Add(runBackAndForthButton, 0, 4);
        table.SetColumnSpan(runBackAndForthButton, 2);
        runBackAndForthButton.Click += async (_, _) => await StartBackAndForthAsync();
        card.Controls.Add(table);
        return card;
    }

    private Control BuildManualInitializationCard()
    {
        var card = new CardPanel { Height = 238 };
        var table = new TableLayoutPanel
        {
            Dock = DockStyle.Fill,
            ColumnCount = 2,
            RowCount = 5,
            Margin = Padding.Empty,
            Padding = Padding.Empty
        };
        table.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 118F));
        table.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100F));
        table.RowStyles.Add(new RowStyle(SizeType.Absolute, 38F));
        table.RowStyles.Add(new RowStyle(SizeType.Absolute, 34F));
        table.RowStyles.Add(new RowStyle(SizeType.Absolute, 44F));
        table.RowStyles.Add(new RowStyle(SizeType.Absolute, 32F));
        table.RowStyles.Add(new RowStyle(SizeType.Percent, 100F));

        var title = Theme.Label("出厂初始化", 11F, Theme.Text, FontStyle.Bold);
        table.Controls.Add(title, 0, 0);
        table.SetColumnSpan(title, 2);
        table.Controls.Add(Theme.Label("驱动轮径 (mm)", 8.5F, Theme.Muted), 0, 1);
        table.Controls.Add(wheelDiameterBox, 1, 1);
        table.Controls.Add(sendInitializationButton, 0, 2);
        table.SetColumnSpan(sendInitializationButton, 2);
        var note = Theme.Label(
            "顺序：读 SN → 6 ms 内绑定设备号 → 写正确参数 → 轮径×3 → 等 0x0381。",
            8F,
            Theme.Faint);
        table.Controls.Add(note, 0, 3);
        table.SetColumnSpan(note, 2);
        sendInitializationButton.Click += async (_, _) =>
            await CommissionMotorFromUiAsync();
        card.Controls.Add(table);
        return card;
    }

    private static Control BuildSafetyCard()
    {
        var card = new CardPanel { Height = 126 };
        var text = Theme.Label(
            "安全边界\n" +
            "• 运动前会先使能并设置速度、加速度。\n" +
            "• 360° 使用相对目标；往返先归零，再发送绝对端点。\n" +
            "• 停止、异常、窗口关闭都会请求释放电机。",
            8.5F,
            Theme.Muted);
        text.Padding = new Padding(2, 4, 0, 0);
        card.Controls.Add(text);
        return card;
    }

    private Control BuildWorkspace()
    {
        var workspace = new TableLayoutPanel
        {
            Dock = DockStyle.Fill,
            ColumnCount = 1,
            RowCount = 3,
            Margin = Padding.Empty,
            Padding = Padding.Empty,
            BackColor = Theme.Ground
        };
        workspace.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100F));
        workspace.RowStyles.Add(new RowStyle(SizeType.Absolute, 180F));
        workspace.RowStyles.Add(new RowStyle(SizeType.Percent, 100F));
        workspace.RowStyles.Add(new RowStyle(SizeType.Absolute, 230F));
        workspace.Controls.Add(BuildMetricsCard(), 0, 0);
        workspace.Controls.Add(BuildChartCard(), 0, 1);
        workspace.Controls.Add(BuildDiagnosticsCard(), 0, 2);
        return workspace;
    }

    private Control BuildMetricsCard()
    {
        var card = new CardPanel
        {
            Dock = DockStyle.Fill,
            Height = 170,
            Margin = new Padding(0, 0, 0, 10)
        };
        var table = new TableLayoutPanel
        {
            Dock = DockStyle.Fill,
            ColumnCount = 4,
            RowCount = 3,
            Margin = Padding.Empty,
            Padding = Padding.Empty
        };
        table.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 190F));
        table.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 34F));
        table.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 33F));
        table.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 33F));
        table.RowStyles.Add(new RowStyle(SizeType.Absolute, 50F));
        table.RowStyles.Add(new RowStyle(SizeType.Absolute, 50F));
        table.RowStyles.Add(new RowStyle(SizeType.Percent, 100F));
        table.Controls.Add(dial, 0, 0);
        table.SetRowSpan(dial, 3);

        table.Controls.Add(MetricBlock("当前位置 (0.1 mm)", positionValue), 1, 0);
        table.Controls.Add(MetricBlock("累计圈数", turnsValue), 2, 0);
        table.Controls.Add(MetricBlock("反馈时效", feedbackAgeValue), 3, 0);
        table.Controls.Add(MetricBlock("运行状态", statusValue), 1, 1);
        table.Controls.Add(MetricBlock("电机错误", errorValue), 2, 1);
        table.Controls.Add(MetricBlock("实时力矩", torqueFeedbackValue), 3, 1);
        table.Controls.Add(BuildTorqueStrip(), 1, 2);
        table.SetColumnSpan(table.GetControlFromPosition(1, 2)!, 3);
        card.Controls.Add(table);
        return card;
    }

    private Control BuildTorqueStrip()
    {
        var strip = new TableLayoutPanel
        {
            Dock = DockStyle.Fill,
            ColumnCount = 4,
            RowCount = 1,
            Margin = new Padding(6, 2, 6, 0),
            Padding = Padding.Empty,
            BackColor = Theme.Surface
        };
        strip.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 92F));
        strip.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 72F));
        strip.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 116F));
        strip.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100F));
        strip.Controls.Add(Theme.Label("力矩上限", 8.5F, Theme.Muted), 0, 0);
        strip.Controls.Add(torqueLevelBox, 1, 0);
        strip.Controls.Add(applyTorqueButton, 2, 0);
        strip.Controls.Add(torqueConfigValue, 3, 0);
        torqueLevelBox.ValueChanged += (_, _) => UpdateTorqueConfigurationLabel();
        applyTorqueButton.Click += async (_, _) => await ApplyTorqueConfigurationAsync();
        return strip;
    }

    private Control BuildChartCard()
    {
        var card = new CardPanel
        {
            Dock = DockStyle.Fill,
            Margin = new Padding(0, 0, 0, 10)
        };
        var table = new TableLayoutPanel
        {
            Dock = DockStyle.Fill,
            ColumnCount = 3,
            RowCount = 2,
            Margin = Padding.Empty,
            Padding = Padding.Empty
        };
        table.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100F));
        table.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 84F));
        table.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 84F));
        table.RowStyles.Add(new RowStyle(SizeType.Absolute, 38F));
        table.RowStyles.Add(new RowStyle(SizeType.Percent, 100F));
        table.Controls.Add(
            Theme.Label("实时角度曲线 · 0°～360°", 11F, Theme.Text, FontStyle.Bold),
            0,
            0);
        table.Controls.Add(chartState, 1, 0);
        var clearChart = new FlatButton("清空");
        clearChart.Click += (_, _) => trendChart.Clear();
        table.Controls.Add(clearChart, 2, 0);
        table.Controls.Add(trendChart, 0, 1);
        table.SetColumnSpan(trendChart, 3);
        card.Controls.Add(table);
        return card;
    }

    private Control BuildDiagnosticsCard()
    {
        var card = new CardPanel
        {
            Dock = DockStyle.Fill,
            Height = 220,
            Margin = Padding.Empty
        };
        var tabs = new TabControl
        {
            Dock = DockStyle.Fill,
            Font = Theme.Ui(9F),
            Padding = new Point(16, 5)
        };
        var logTab = new TabPage("事件日志")
        {
            BackColor = Theme.Surface
        };
        eventLog.Dock = DockStyle.Fill;
        eventLog.ReadOnly = true;
        eventLog.BorderStyle = BorderStyle.None;
        eventLog.BackColor = Theme.Surface;
        eventLog.ForeColor = Theme.Muted;
        eventLog.Font = Theme.Numeric(8.5F);
        eventLog.DetectUrls = false;
        logTab.Controls.Add(eventLog);

        var frameTab = new TabPage("CAN 原始报文")
        {
            BackColor = Theme.Surface
        };
        frameList.Dock = DockStyle.Fill;
        frameList.View = View.Details;
        frameList.FullRowSelect = true;
        frameList.GridLines = false;
        frameList.HideSelection = false;
        frameList.BackColor = Theme.Surface;
        frameList.ForeColor = Theme.Muted;
        frameList.Font = Theme.Numeric(8.5F);
        frameList.Columns.Add("时间", 105);
        frameList.Columns.Add("ID", 80);
        frameList.Columns.Add("DLC", 48);
        frameList.Columns.Add("数据", 260);
        frameList.Columns.Add("解析", 260);
        frameTab.Controls.Add(frameList);

        tabs.TabPages.Add(logTab);
        tabs.TabPages.Add(frameTab);
        card.Controls.Add(tabs);
        return card;
    }

    private static TableLayoutPanel MetricBlock(string title, Label value)
    {
        var block = new TableLayoutPanel
        {
            Dock = DockStyle.Fill,
            ColumnCount = 1,
            RowCount = 2,
            Margin = new Padding(6, 0, 6, 0),
            Padding = Padding.Empty
        };
        block.RowStyles.Add(new RowStyle(SizeType.Absolute, 24F));
        block.RowStyles.Add(new RowStyle(SizeType.Percent, 100F));
        block.Controls.Add(Theme.Label(title, 8.5F, Theme.Faint), 0, 0);
        block.Controls.Add(value, 0, 1);
        return block;
    }

    private static Label MetricValue(string text)
    {
        return Theme.Label(text, 13F, Theme.Text, FontStyle.Bold);
    }

    private static void AddSettingRow(
        TableLayoutPanel table,
        string label,
        Control input)
    {
        var row = table.RowCount;
        table.RowCount++;
        table.RowStyles.Add(new RowStyle(SizeType.Absolute, 31F));
        table.Controls.Add(Theme.Label(label, 8.5F, Theme.Muted), 0, row);
        table.Controls.Add(input, 1, row);
    }

    private static void AddFixedRow(
        TableLayoutPanel table,
        int row,
        string label,
        Control input)
    {
        table.Controls.Add(Theme.Label(label, 8.5F, Theme.Muted), 0, row);
        table.Controls.Add(input, 1, row);
    }

    private async void OnShown(object? sender, EventArgs e)
    {
        if (demoMode)
        {
            portCombo.Items.Clear();
            portCombo.Items.Add("DEMO");
            portCombo.SelectedIndex = 0;
            refreshButton.Enabled = false;
            bitrateCombo.Enabled = false;
            countsPerTurnBox.Text = "3600";
            deviceIdBox.Text = "1";
            queryDeviceIdBox.Text = "1";
            safetyCheck.Checked = true;
            await ToggleConnectionAsync();
            if (controller.IsConnected)
            {
                await controller.SendMotorInitializationAsync(
                    MotorProtocol.BuildTorqueConfiguration(
                        1,
                        MotorTorqueLimits.MaximumLevel).Data,
                    lifetimeCancellation.Token);
                await InitializeMotorAsync();
            }
        }
        else
        {
            RefreshPorts();
            AppendLog("就绪。连接后先手动发送 0x0316 初始化帧，再检查新心跳和查询设备 ID。");
        }
    }

    private void RefreshPorts()
    {
        var selected = portCombo.SelectedItem as string;
        portCombo.Items.Clear();
        foreach (var name in SerialPort.GetPortNames().OrderBy(value => value))
        {
            portCombo.Items.Add(name);
        }

        if (portCombo.Items.Count == 0)
        {
            AppendLog("未发现串口。请检查 CANable2 驱动和 USB 连接。");
            return;
        }

        var preferred = selected is not null && portCombo.Items.Contains(selected)
            ? selected
            : portCombo.Items.Cast<string>().Contains("COM4")
                ? "COM4"
                : Convert.ToString(portCombo.Items[0], CultureInfo.InvariantCulture);
        portCombo.SelectedItem = preferred;
        AppendLog($"发现串口：{string.Join(", ", portCombo.Items.Cast<string>())}");
    }

    private async Task ToggleConnectionAsync()
    {
        if (activeOperation is { IsCompleted: false })
        {
            return;
        }

        if (controller.IsConnected)
        {
            await StopMotionAsync();
            await controller.DisconnectAsync();
            AppendLog("CAN 连接已断开。");
            UpdateControlState();
            return;
        }

        var port = portCombo.SelectedItem?.ToString();
        if (!demoMode && string.IsNullOrWhiteSpace(port))
        {
            MessageBox.Show(
                this,
                "请选择 CANable2 所在的串口。",
                "无法连接",
                MessageBoxButtons.OK,
                MessageBoxIcon.Warning);
            return;
        }

        UpdateProfileFromControls(showErrors: false);
        controller.SetProfile(currentProfile);
        connectButton.Enabled = false;

        try
        {
            var bitrate =
                bitrateCombo.SelectedItem as CanBitrateOption ??
                CanBitrateOption.All[0];
            await controller.ConnectAsync(
                demoMode ? "DEMO" : port!,
                bitrate,
                currentProfile,
                lifetimeCancellation.Token);
            AppendLog($"已连接 {controller.DisplayName}。");
            AppendLog("等待手动初始化。该电机可能只有收到初始化命令后才开始发送心跳。");
            wasConnected = true;
        }
        catch (Exception exception)
        {
            AppendLog($"连接失败：{exception.Message}");
            MessageBox.Show(
                this,
                exception.Message,
                "CAN 连接失败",
                MessageBoxButtons.OK,
                MessageBoxIcon.Error);
        }
        finally
        {
            UpdateControlState();
        }
    }

    private async Task WaitForInitializationHeartbeatAsync()
    {
        if (!controller.IsConnected || initializationRunning)
        {
            return;
        }

        initializationRunning = true;
        UpdateControlState();
        AppendLog("初始化帧已发送，等待设备开始上报心跳。");
        try
        {
            var deviceId = await controller.CheckHeartbeatOnlyAsync(
                3000,
                lifetimeCancellation.Token);
            if (deviceId is int detected)
            {
                queryDeviceIdBox.Text = detected.ToString(CultureInfo.InvariantCulture);
                AppendLog($"初始化后心跳检测成功，查询设备号 {detected}。");
            }
            else
            {
                AppendLog("初始化后暂未收到心跳，继续用位置查询确认设备 ID。");
            }
        }
        catch (OperationCanceledException)
        {
            AppendLog("初始化后心跳检测已取消。");
        }
        catch (Exception exception)
        {
            AppendLog($"初始化后心跳检测失败：{exception.Message}");
        }
        finally
        {
            initializationRunning = false;
            UpdateControlState();
        }
    }

    private async Task InitializeMotorAsync()
    {
        if (!controller.IsConnected || initializationRunning)
        {
            return;
        }

        UpdateProfileFromControls(showErrors: false);
        var knownId = currentProfile.QueryDeviceId is >= 0 and <= 255
            ? currentProfile.QueryDeviceId
            : (int?)null;
        var scanStart = knownId ?? 0;
        var scanEnd = knownId ?? 255;
        initializationRunning = true;
        UpdateControlState();
        AppendLog(
            knownId is null
                ? "开始手动初始化：当前 ID 未知，将扫描 ID 0～255。"
                : $"开始手动初始化：先检查心跳，再查询指定 ID {knownId}。");
        try
        {
            var result = await controller.InitializeMotorAsync(
                new MotorInitializationOptions(
                    HeartbeatTimeoutMilliseconds: 1000,
                    ProbeDelayMilliseconds: 100,
                    ScanStartId: scanStart,
                    ScanEndId: scanEnd),
                lifetimeCancellation.Token);
            if (result.DeviceId is int deviceId)
            {
                var expected = deviceId.ToString(CultureInfo.InvariantCulture);
                if (!string.Equals(queryDeviceIdBox.Text.Trim(), expected, StringComparison.Ordinal))
                {
                    queryDeviceIdBox.Text = expected;
                }
            }

            AppendLog(result.Message);
            if (result.DeviceId is null)
            {
                MessageBox.Show(
                    this,
                    result.Message,
                    "电机初始化未完成",
                    MessageBoxButtons.OK,
                    MessageBoxIcon.Warning);
            }
        }
        catch (OperationCanceledException)
        {
            AppendLog("电机初始化已取消。");
        }
        catch (Exception exception)
        {
            AppendLog($"电机初始化失败：{exception.Message}");
            MessageBox.Show(
                this,
                exception.Message,
                "初始化失败",
                MessageBoxButtons.OK,
                MessageBoxIcon.Error);
        }
        finally
        {
            initializationRunning = false;
            UpdateControlState();
        }
    }

    private async Task CommissionMotorFromUiAsync()
    {
        if (!controller.IsConnected || initializationRunning)
        {
            MessageBox.Show(
                this,
                "请先连接 CANable2。",
                "尚未连接",
                MessageBoxButtons.OK,
                MessageBoxIcon.Warning);
            return;
        }

        if (!int.TryParse(deviceIdBox.Text.Trim(), out var deviceId) ||
            deviceId is < 1 or > 255)
        {
            MessageBox.Show(
                this,
                "控制设备号必须是 1～255，当前设备使用 1。",
                "设备号无效",
                MessageBoxButtons.OK,
                MessageBoxIcon.Warning);
            return;
        }

        if (!double.TryParse(
                wheelDiameterBox.Text.Trim(),
                NumberStyles.Float,
                CultureInfo.InvariantCulture,
                out var wheelMm) ||
            wheelMm is <= 0 or > 655.35)
        {
            MessageBox.Show(
                this,
                "驱动轮径必须是 0～655.35 mm。当前设备使用 75.5 mm。",
                "轮径无效",
                MessageBoxButtons.OK,
                MessageBoxIcon.Warning);
            return;
        }

        var answer = MessageBox.Show(
            this,
            $"将执行五步出厂初始化：\n" +
            $"读取 SN → 绑定设备号 {deviceId} → " +
            $"写电机参数（力矩上限 {torqueLevelBox.Value:0}/15）→ " +
            $"写轮径 {wheelMm:0.00} mm × 3 → 等待心跳。\n\n" +
            "操作过程中电机会短暂使能但不会发送位置目标。确认继续？",
            "确认出厂初始化",
            MessageBoxButtons.YesNo,
            MessageBoxIcon.Warning,
            MessageBoxDefaultButton.Button2);
        if (answer != DialogResult.Yes)
        {
            return;
        }

        initializationRunning = true;
        UpdateControlState();
        try
        {
            var wheelHundredths = checked((ushort)Math.Round(
                wheelMm * 100,
                MidpointRounding.AwayFromZero));
            var result = await controller.CommissionMotorAsync(
                deviceId,
                wheelHundredths,
                lifetimeCancellation.Token);
            deviceIdBox.Text = deviceId.ToString(CultureInfo.InvariantCulture);
            queryDeviceIdBox.Text = deviceId.ToString(CultureInfo.InvariantCulture);
            UpdateProfileFromControls(showErrors: false);
            AppendLog(result.Message);
            if (!result.HeartbeatSeen)
            {
                MessageBox.Show(
                    this,
                    result.Message,
                    "出厂初始化未完成",
                    MessageBoxButtons.OK,
                    MessageBoxIcon.Warning);
            }
        }
        catch (OperationCanceledException)
        {
            AppendLog("出厂初始化已取消。");
        }
        catch (Exception exception)
        {
            AppendLog($"出厂初始化失败：{exception.Message}");
            MessageBox.Show(
                this,
                exception.Message,
                "出厂初始化失败",
                MessageBoxButtons.OK,
                MessageBoxIcon.Error);
        }
        finally
        {
            initializationRunning = false;
            UpdateControlState();
        }
    }

    private async Task ApplyTorqueConfigurationAsync()
    {
        UpdateProfileFromControls(showErrors: true);
        if (!controller.IsConnected || initializationRunning)
        {
            MessageBox.Show(
                this,
                "请先连接 CANable2。",
                "尚未连接",
                MessageBoxButtons.OK,
                MessageBoxIcon.Warning);
            return;
        }

        if (!safetyCheck.Checked)
        {
            MessageBox.Show(
                this,
                "请先勾选安全确认，再写入电机初始化参数。",
                "需要安全确认",
                MessageBoxButtons.OK,
                MessageBoxIcon.Warning);
            return;
        }

        var torqueLevel = (int)torqueLevelBox.Value;
        var answer = MessageBox.Show(
            this,
            $"将通过 0x{MotorProtocol.InitializeMotorId:X3} 写入力矩上限：\n" +
            $"控制设备号：{currentProfile.DeviceId}\n" +
            $"力矩等级：{torqueLevel}/{MotorTorqueLimits.MaximumLevel}\n" +
            $"Byte3：{torqueLevel:X}{torqueLevel:X}\n\n" +
            "该命令会修改电机初始化参数，厂家协议没有 ACK。\n" +
            "写入后程序会用新的位置反馈确认通信仍然正常。确认继续？",
            "确认写入力矩参数",
            MessageBoxButtons.YesNo,
            MessageBoxIcon.Warning,
            MessageBoxDefaultButton.Button2);
        if (answer != DialogResult.Yes)
        {
            return;
        }

        initializationRunning = true;
        UpdateControlState();
        try
        {
            await controller.ApplyTorqueConfigurationAsync(
                torqueLevel,
                lifetimeCancellation.Token);
            AppendLog(
                $"力矩上限已写入 {torqueLevel}/{MotorTorqueLimits.MaximumLevel}，" +
                $"Byte3={torqueLevel:X}{torqueLevel:X}。");
        }
        catch (OperationCanceledException)
        {
            AppendLog("写入力矩参数已取消。");
        }
        catch (Exception exception)
        {
            AppendLog($"写入力矩参数失败：{exception.Message}");
            MessageBox.Show(
                this,
                exception.Message,
                "写入力矩参数失败",
                MessageBoxButtons.OK,
                MessageBoxIcon.Error);
        }
        finally
        {
            initializationRunning = false;
            UpdateControlState();
        }
    }

    private async Task SendManualInitializationAsync()
    {
        if (!controller.IsConnected || initializationRunning)
        {
            MessageBox.Show(
                this,
                "请先连接 CANable2。",
                "尚未连接",
                MessageBoxButtons.OK,
                MessageBoxIcon.Warning);
            return;
        }

        if (!TryParseHexBytes(initializationFrameBox.Text, out var data) || data.Length != 8)
        {
            MessageBox.Show(
                this,
                "初始化帧必须是 8 字节十六进制，例如 B4 BF CF AA 00 5F 00 01。",
                "初始化帧格式错误",
                MessageBoxButtons.OK,
                MessageBoxIcon.Warning);
            return;
        }

        var preview = string.Join(" ", data.Select(value => $"{value:X2}"));
        var scanIds = scanInitializationIdsCheck.Checked;
        var answer = MessageBox.Show(
            this,
            $"即将发送标准帧 0x{MotorProtocol.InitializeMotorId:X3}\n" +
            $"DLC：8\n模板：{preview}\n" +
            (scanIds
                ? "将保持 Data[0..6] 不变，依次令 Data[7]=0～255 发送，并在每组后查询反馈。\n\n"
                : $"帧内设备号：{data[7]}\n\n") +
            "该命令会写入电机初始化参数，且厂家协议不提供 ACK。确认执行？",
            "确认手动初始化",
            MessageBoxButtons.YesNo,
            MessageBoxIcon.Warning,
            MessageBoxDefaultButton.Button2);
        if (answer != DialogResult.Yes)
        {
            return;
        }

        if (scanIds)
        {
            await RunInitializationIdScanAsync(data);
            return;
        }

        initializationRunning = true;
        UpdateControlState();
        try
        {
            await controller.SendMotorInitializationAsync(
                data,
                lifetimeCancellation.Token);
            deviceIdBox.Text = data[7].ToString(CultureInfo.InvariantCulture);
            var configuredTorqueLevel = (data[3] >> 4) & 0x0F;
            if (configuredTorqueLevel is >= MotorTorqueLimits.MinimumLevel
                and <= MotorTorqueLimits.MaximumLevel)
            {
                torqueLevelBox.Value = configuredTorqueLevel;
            }
            UpdateProfileFromControls(showErrors: false);
            AppendLog(
                $"已发送初始化帧 0x{MotorProtocol.InitializeMotorId:X3}：{preview}");
        }
        catch (Exception exception)
        {
            AppendLog($"初始化帧发送失败：{exception.Message}");
            MessageBox.Show(
                this,
                exception.Message,
                "初始化帧发送失败",
                MessageBoxButtons.OK,
                MessageBoxIcon.Error);
            return;
        }
        finally
        {
            initializationRunning = false;
            UpdateControlState();
        }

        try
        {
            await Task.Delay(300, lifetimeCancellation.Token);
            await WaitForInitializationHeartbeatAsync();
            await InitializeMotorAsync();
        }
        catch (OperationCanceledException)
        {
            AppendLog("初始化后的通信验证已取消。");
        }
    }

    private async Task RunInitializationIdScanAsync(byte[] template)
    {
        initializationRunning = true;
        UpdateControlState();
        try
        {
            AppendLog("开始 0x0316 初始化 ID 扫描：范围 0～255，每个 ID 同时尝试位置查询。");
            var result = await controller.InitializeWithIdScanAsync(
                template,
                new MotorInitializationOptions(
                    ProbeDelayMilliseconds: 180,
                    ScanStartId: 0,
                    ScanEndId: 255),
                lifetimeCancellation.Token);
            AppendLog(result.Message);
            if (result.DeviceId is int detected)
            {
                queryDeviceIdBox.Text = detected.ToString(CultureInfo.InvariantCulture);
            }
            else
            {
                MessageBox.Show(
                    this,
                    result.Message,
                    "初始化 ID 扫描未完成",
                    MessageBoxButtons.OK,
                    MessageBoxIcon.Warning);
            }
        }
        catch (OperationCanceledException)
        {
            AppendLog("初始化 ID 扫描已取消。");
        }
        catch (Exception exception)
        {
            AppendLog($"初始化 ID 扫描失败：{exception.Message}");
            MessageBox.Show(
                this,
                exception.Message,
                "初始化 ID 扫描失败",
                MessageBoxButtons.OK,
                MessageBoxIcon.Error);
        }
        finally
        {
            initializationRunning = false;
            UpdateControlState();
        }
    }

    private void OnProfileControlChanged(object? sender, EventArgs e)
    {
        if (updatingProfile)
        {
            return;
        }

        UpdateProfileFromControls(showErrors: false);
    }

    private void UpdateTorqueConfigurationLabel()
    {
        var torqueLevel = (int)torqueLevelBox.Value;
        var percent = torqueLevel * 100 / MotorTorqueLimits.MaximumLevel;
        torqueConfigValue.Text =
            $"Byte3 {torqueLevel:X}{torqueLevel:X} · {torqueLevel}/" +
            $"{MotorTorqueLimits.MaximumLevel}（约 {percent}%）";
        torqueConfigValue.ForeColor = torqueLevel == currentProfile.TorqueLevel
            ? Theme.Positive
            : Theme.Warning;
    }

    private void UpdateProfileFromControls(bool showErrors)
    {
        if (TryReadProfile(out var profile, out var error, allowIncomplete: true))
        {
            currentProfile = profile;
            controller.SetProfile(profile);
            profileWarning.Text = profile.IsControlReady
                ? "设备参数已填写；运动前仍需勾选上方安全确认。"
                : error;
            profileWarning.ForeColor = profile.IsControlReady
                ? Theme.Positive
                : Theme.Warning;
        }
        else
        {
            profileWarning.Text = error;
            profileWarning.ForeColor = Theme.Warning;
            if (showErrors)
            {
                MessageBox.Show(
                    this,
                    error,
                    "参数无效",
                    MessageBoxButtons.OK,
                    MessageBoxIcon.Warning);
            }
        }

        UpdateControlState();
    }

    private bool TryReadProfile(
        out MotorProfile profile,
        out string error,
        bool allowIncomplete)
    {
        profile = currentProfile;
        error = string.Empty;

        var deviceText = deviceIdBox.Text.Trim();
        var deviceId = -1;
        if (deviceText.Length > 0)
        {
            try
            {
                deviceId = ParseDeviceId(deviceText);
                if (deviceId is < 0 or > 255)
                {
                    throw new FormatException("设备号必须在 0～255 之间");
                }
            }
            catch (Exception exception)
            {
                error = $"设备号无效：{exception.Message}";
                if (!allowIncomplete)
                {
                    return false;
                }
            }
        }

        var queryDeviceText = queryDeviceIdBox.Text.Trim();
        var queryDeviceId = -1;
        if (queryDeviceText.Length > 0)
        {
            try
            {
                queryDeviceId = ParseDeviceId(queryDeviceText);
                if (queryDeviceId is < 0 or > 255)
                {
                    throw new FormatException("查询设备号必须在 0～255 之间");
                }
            }
            catch (Exception exception)
            {
                error = $"查询设备号无效：{exception.Message}";
                if (!allowIncomplete)
                {
                    return false;
                }
            }
        }

        if (!double.TryParse(
                wheelDiameterBox.Text.Trim(),
                NumberStyles.Float,
                CultureInfo.InvariantCulture,
                out var wheelDiameterMm) ||
            wheelDiameterMm is <= 0 or > 655.35)
        {
            error = "驱动轮径必须是 0～655.35 mm。";
            if (!allowIncomplete)
            {
                return false;
            }

            wheelDiameterMm = 75.5;
        }

        var countsOk = TryReadUInt(countsPerTurnBox, "一圈位置计数", out var counts, out error);
        var speedOk = TryReadUInt(speedBox, "速度", out var speed, out error);
        var accelerationOk = TryReadUInt(accelerationBox, "加速度", out var acceleration, out error);
        var toleranceOk = TryReadInt(toleranceBox, "到位容差", out var tolerance, out error);
        var settleOk = TryReadInt(settleBox, "稳定采样次数", out var settle, out error);
        var timeoutOk = TryReadInt(timeoutBox, "运动超时", out var timeout, out error);
        var pollOk = TryReadInt(pollBox, "位置轮询", out var poll, out error);
        if (!countsOk || !speedOk || !accelerationOk ||
            !toleranceOk || !settleOk || !timeoutOk || !pollOk)
        {
            if (!allowIncomplete)
            {
                return false;
            }

            counts = Math.Max(counts, 0);
            speed = Math.Max(speed, 1);
            acceleration = Math.Max(acceleration, 1);
            tolerance = Math.Max(tolerance, 0);
            settle = Math.Max(settle, 1);
            timeout = Math.Max(timeout, 500);
            poll = Math.Clamp(poll, 20, 5000);
        }

        if (counts == 0 && !allowIncomplete)
        {
            error = "一圈位置计数必须大于 0。";
            return false;
        }

        if (speed == 0 || acceleration == 0)
        {
            error = "速度和加速度必须大于 0。";
            if (!allowIncomplete)
            {
                return false;
            }
        }

        if (tolerance < 0 || settle < 1 || timeout < 500 || poll is < 20 or > 5000)
        {
            error = "容差、稳定次数、超时或轮询周期超出允许范围。";
            if (!allowIncomplete)
            {
                return false;
            }
        }

        var byteOrder = (byteOrderCombo.SelectedItem as Choice<ByteOrderMode>)?.Value
            ?? ByteOrderMode.LittleEndian;
        var layout = (responseLayoutCombo.SelectedItem as Choice<PositionResponseLayout>)?.Value
            ?? PositionResponseLayout.Auto;
        profile = new MotorProfile
        {
            DeviceId = deviceId,
            QueryDeviceId = queryDeviceId,
            DriverWheelHundredthsMm = checked((ushort)Math.Round(
                wheelDiameterMm * 100,
                MidpointRounding.AwayFromZero)),
            CountsPerTurn = counts,
            SpeedTenthsMmPerSecond = Math.Max(1U, speed),
            AccelerationTenthsMmPerSecond2 = Math.Max(1U, acceleration),
            TorqueLevel = Math.Clamp(
                (int)torqueLevelBox.Value,
                MotorTorqueLimits.MinimumLevel,
                MotorTorqueLimits.MaximumLevel),
            PositionTolerance = Math.Max(0, tolerance),
            SettleReads = Math.Max(1, settle),
            MoveTimeoutMilliseconds = Math.Max(500, timeout),
            PollIntervalMilliseconds = Math.Clamp(poll, 20, 5000),
            ByteOrder = byteOrder,
            PositionLayout = layout
        };

        if (!profile.IsControlReady && deviceText.Length == 0)
        {
            error = "尚未填写控制设备号；查询设备号可保持 255。";
        }
        else if (!profile.IsControlReady && queryDeviceText.Length == 0)
        {
            error = "请填写查询设备号，当前设备可填 255。";
        }
        else if (!profile.IsControlReady && counts == 0)
        {
            error = "请填写电机轴一圈对应的位置计数后才能运动。";
        }

        UpdateTorqueConfigurationLabel();
        return true;
    }

    private static bool TryReadUInt(
        TextBox box,
        string name,
        out uint value,
        out string error)
    {
        if (uint.TryParse(box.Text.Trim(), NumberStyles.Integer, CultureInfo.InvariantCulture, out value))
        {
            error = string.Empty;
            return true;
        }

        error = $"{name}必须是非负整数。";
        value = 0;
        return false;
    }

    private static bool TryReadInt(
        TextBox box,
        string name,
        out int value,
        out string error)
    {
        if (int.TryParse(box.Text.Trim(), NumberStyles.Integer, CultureInfo.InvariantCulture, out value))
        {
            error = string.Empty;
            return true;
        }

        error = $"{name}必须是整数。";
        value = 0;
        return false;
    }

    private static int ParseDeviceId(string text)
    {
        if (text.StartsWith("0x", StringComparison.OrdinalIgnoreCase))
        {
            return int.Parse(text[2..], NumberStyles.HexNumber, CultureInfo.InvariantCulture);
        }

        return int.Parse(text, NumberStyles.Integer, CultureInfo.InvariantCulture);
    }

    private static bool TryParseHexBytes(string text, out byte[] data)
    {
        data = [];
        var compact = new System.Text.StringBuilder(16);
        foreach (var character in text)
        {
            if (character is ' ' or '-' or ':')
            {
                continue;
            }

            if (!Uri.IsHexDigit(character))
            {
                return false;
            }

            compact.Append(character);
        }

        if (compact.Length == 0 || compact.Length % 2 != 0)
        {
            return false;
        }

        try
        {
            data = Convert.FromHexString(compact.ToString());
            return true;
        }
        catch (FormatException)
        {
            return false;
        }
    }

    private async Task StartRotationAsync(int direction)
    {
        if (!ValidateMotionStart())
        {
            return;
        }

        var directionText = direction > 0 ? "正向" : "反向";
        var answer = MessageBox.Show(
            this,
            $"将按当前速度/加速度{directionText}旋转一整圈。\n" +
            $"设备号：{currentProfile.DeviceId}\n" +
            $"一圈位置计数：{currentProfile.CountsPerTurn}\n\n确认电机周围无障碍并继续？",
            "确认旋转 360°",
            MessageBoxButtons.YesNo,
            MessageBoxIcon.Warning,
            MessageBoxDefaultButton.Button2);
        if (answer != DialogResult.Yes)
        {
            return;
        }

        await RunMotionAsync(
            "360° 旋转",
            token => controller.Rotate360Async(direction, token));
    }

    private async Task StartBackAndForthAsync()
    {
        if (!ValidateMotionStart())
        {
            return;
        }

        if (!double.TryParse(
                amplitudeBox.Text.Trim(),
                NumberStyles.Float,
                CultureInfo.InvariantCulture,
                out var amplitude) ||
            !int.TryParse(
                dwellBox.Text.Trim(),
                NumberStyles.Integer,
                CultureInfo.InvariantCulture,
                out var dwell) ||
            !int.TryParse(
                cyclesBox.Text.Trim(),
                NumberStyles.Integer,
                CultureInfo.InvariantCulture,
                out var cycles))
        {
            MessageBox.Show(
                this,
                "往返角度、停留时间或循环次数格式无效。",
                "参数无效",
                MessageBoxButtons.OK,
                MessageBoxIcon.Warning);
            return;
        }

        var cycleText = cycles == 0 ? "无限循环" : $"{cycles} 次";
        var answer = MessageBox.Show(
            this,
            $"往返角度：±{amplitude:0.###}°\n" +
            $"端点停留：{dwell} ms\n" +
            $"循环：{cycleText}\n\n" +
            "启动后会先使能、设置速度/加速度并归零。确认继续？",
            "确认往返运行",
            MessageBoxButtons.YesNo,
            MessageBoxIcon.Warning,
            MessageBoxDefaultButton.Button2);
        if (answer != DialogResult.Yes)
        {
            return;
        }

        await RunMotionAsync(
            "往返运行",
            token => controller.RunBackAndForthAsync(
                amplitude,
                dwell,
                cycles,
                token));
    }

    private bool ValidateMotionStart()
    {
        UpdateProfileFromControls(showErrors: true);
        if (!controller.IsConnected)
        {
            MessageBox.Show(
                this,
                "请先连接 CANable2。",
                "尚未连接",
                MessageBoxButtons.OK,
                MessageBoxIcon.Warning);
            return false;
        }

        if (!currentProfile.IsControlReady)
        {
            MessageBox.Show(
                this,
                profileWarning.Text,
                "参数未就绪",
                MessageBoxButtons.OK,
                MessageBoxIcon.Warning);
            return false;
        }

        if (!safetyCheck.Checked)
        {
            MessageBox.Show(
                this,
                "请先勾选安全确认，明确设备号、一圈位置计数、速度/加速度和接线已经核对。",
                "需要安全确认",
                MessageBoxButtons.OK,
                MessageBoxIcon.Warning);
            return false;
        }

        if (activeOperation is { IsCompleted: false })
        {
            MessageBox.Show(
                this,
                "已有运动任务正在运行。",
                "任务冲突",
                MessageBoxButtons.OK,
                MessageBoxIcon.Information);
            return false;
        }

        return true;
    }

    private async Task RunMotionAsync(
        string name,
        Func<CancellationToken, Task> operation)
    {
        if (activeOperation is { IsCompleted: false })
        {
            return;
        }

        userOperationCancellation = new CancellationTokenSource();
        activeOperation = operation(userOperationCancellation.Token);
        UpdateControlState();
        try
        {
            await activeOperation;
        }
        catch (OperationCanceledException)
        {
            AppendLog($"{name}已取消。");
        }
        catch (Exception exception)
        {
            AppendLog($"{name}失败：{exception.Message}");
            MessageBox.Show(
                this,
                exception.Message,
                $"{name}失败",
                MessageBoxButtons.OK,
                MessageBoxIcon.Error);
        }
        finally
        {
            userOperationCancellation.Dispose();
            userOperationCancellation = null;
            activeOperation = null;
            UpdateControlState();
        }
    }

    private async Task RunShortCommandAsync(
        string name,
        Func<CancellationToken, Task> operation)
    {
        try
        {
            UpdateProfileFromControls(showErrors: true);
            await operation(lifetimeCancellation.Token);
            AppendLog($"{name}命令已完成。");
        }
        catch (Exception exception)
        {
            AppendLog($"{name}失败：{exception.Message}");
            MessageBox.Show(
                this,
                exception.Message,
                $"{name}失败",
                MessageBoxButtons.OK,
                MessageBoxIcon.Error);
        }
    }

    private async Task StopMotionAsync()
    {
        userOperationCancellation?.Cancel();
        await controller.StopAsync();
        AppendLog("已请求停止并释放电机。");
    }

    private void OnSampleReceived(object? sender, MotorSample sample)
    {
        pendingSamples.Enqueue(sample);
    }

    private void OnFrameReceived(object? sender, CanFrame frame)
    {
        pendingFrames.Enqueue(frame);
    }

    private void OnControllerStatusChanged(object? sender, string status)
    {
        pendingLogs.Enqueue($"{DateTime.Now:HH:mm:ss.fff}  {status}");
        PostToUi(() =>
        {
            statusValue.Text = status;
            statusValue.ForeColor = status.Contains("故障", StringComparison.Ordinal) ||
                                    status.Contains("失败", StringComparison.Ordinal)
                ? Theme.Danger
                : status.Contains("已停止", StringComparison.Ordinal) ||
                  status.Contains("未连接", StringComparison.Ordinal)
                    ? Theme.Muted
                    : Theme.Accent;
            UpdateControlState();
        });
    }

    private void OnControllerError(object? sender, string message)
    {
        pendingLogs.Enqueue($"{DateTime.Now:HH:mm:ss.fff}  错误  {message}");
        PostToUi(() =>
        {
            errorValue.Text = message;
            errorValue.ForeColor = Theme.Danger;
        });
    }

    private void OnDiagnosticReceived(object? sender, string line)
    {
        pendingLogs.Enqueue($"{DateTime.Now:HH:mm:ss.fff}  {line}");
    }

    private void OnDeviceDetected(object? sender, int deviceId)
    {
        PostToUi(() =>
        {
            if (!string.IsNullOrWhiteSpace(queryDeviceIdBox.Text))
            {
                return;
            }

            queryDeviceIdBox.Text = deviceId.ToString(CultureInfo.InvariantCulture);
            AppendLog($"从总线帧自动发现查询设备号 {deviceId}。");
        });
    }

    private void OnTargetAngleChanged(object? sender, double? angle)
    {
        PostToUi(() =>
        {
            targetAngle = angle;
            dial.TargetAngle = angle;
            trendChart.TargetAngle = angle;
            trendChart.Invalidate();
        });
    }

    private void OnUiTimerTick(object? sender, EventArgs e)
    {
        var addedSample = false;
        torqueFeedbackValue.Text = controller.LatestTorque is int torqueValue
            ? torqueValue.ToString(CultureInfo.InvariantCulture)
            : "--";
        torqueFeedbackValue.ForeColor = controller.LatestTorque.HasValue
            ? Theme.Accent
            : Theme.Muted;
        while (pendingSamples.TryDequeue(out var sample))
        {
            lastSampleAt = sample.ReceivedAt;
            dial.Angle = sample.AngleDegrees;
            positionValue.Text = sample.Position.ToString(CultureInfo.InvariantCulture);
            turnsValue.Text = double.IsFinite(sample.CumulativeAngleDegrees)
                ? $"{sample.CumulativeAngleDegrees / 360.0:0.000} 圈"
                : "--";
            errorValue.Text = "无";
            errorValue.ForeColor = Theme.Positive;
            trendChart.AddSample(sample.ReceivedAt, sample.AngleDegrees);
            addedSample = true;
        }

        if (addedSample)
        {
            chartState.Text = "实时";
            chartState.ForeColor = Theme.Positive;
        }

        if (lastSampleAt is DateTimeOffset latest)
        {
            var age = DateTimeOffset.Now - latest;
            feedbackAgeValue.Text = $"{age.TotalMilliseconds:0} ms";
            feedbackAgeValue.ForeColor = age > TimeSpan.FromSeconds(1.2)
                ? Theme.Warning
                : Theme.Positive;
        }

        while (pendingFrames.TryDequeue(out var frame))
        {
            AddFrameRow(frame);
        }

        while (pendingLogs.TryDequeue(out var log))
        {
            AppendLog(log);
        }

        if (wasConnected && !controller.IsConnected)
        {
            wasConnected = false;
            AppendLog("检测到 CAN 连接已断开。");
            UpdateControlState();
        }
    }

    private void AddFrameRow(CanFrame frame)
    {
        if (frameList.Items.Count > 2000)
        {
            frameList.Items.RemoveAt(0);
        }

        var decoded = frame.Id switch
        {
            MotorProtocol.QueryResponseId => "位置应答",
            MotorProtocol.AckId => "参数 ACK",
            MotorProtocol.SetTargetPositionId => "目标位置",
            MotorProtocol.SetSpeedId => "速度",
            MotorProtocol.SetAccelerationId => "加速度",
            MotorProtocol.InitializeMotorId => "手动初始化",
            MotorProtocol.ReleaseOrEnableId => "使能/释放",
            _ when currentProfile.DeviceId is >= 0 and <= 255 &&
                   frame.Id == checked((uint)(MotorProtocol.TorqueFeedbackBaseId +
                                              currentProfile.DeviceId)) => "力矩反馈",
            >= 0x0100 and <= 0x017F => "电机错误",
            >= 0x0380 and < 0x0400 => "心跳/状态",
            >= 0x0441 and <= 0x047F => "候选心跳/状态",
            >= 0x0420 and < 0x0440 => "剩余位移",
            _ => ""
        };

        var item = new ListViewItem(frame.ReceivedAt.ToString("HH:mm:ss.fff"));
        item.SubItems.Add($"0x{frame.Id:X3}");
        item.SubItems.Add(frame.Data.Length.ToString(CultureInfo.InvariantCulture));
        item.SubItems.Add(Convert.ToHexString(frame.Data));
        item.SubItems.Add(decoded);
        item.ForeColor = frame.Id == MotorProtocol.QueryResponseId
            ? Theme.Text
            : Theme.Muted;
        frameList.Items.Add(item);
        if (frameList.Items.Count > 0)
        {
            item.EnsureVisible();
        }
    }

    private void AppendLog(string message)
    {
        if (eventLog.IsDisposed)
        {
            return;
        }

        eventLog.AppendText($"{message}{Environment.NewLine}");
        if (eventLog.TextLength > 120000)
        {
            eventLog.Select(0, 30000);
            eventLog.SelectedText = string.Empty;
        }

        eventLog.SelectionStart = eventLog.TextLength;
        eventLog.ScrollToCaret();
    }

    private void PostToUi(Action action)
    {
        if (closing || IsDisposed)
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
        if (closing)
        {
            return;
        }

        var connected = controller.IsConnected;
        var operationRunning = controller.IsOperationActive ||
                               activeOperation is { IsCompleted: false };
        var controlReady =
            connected &&
            currentProfile.IsControlReady &&
            safetyCheck.Checked &&
            !initializationRunning &&
            !operationRunning;
        var torqueConfigurationReady =
            connected &&
            currentProfile.DeviceId is >= 0 and <= 255 &&
            safetyCheck.Checked &&
            !initializationRunning &&
            !operationRunning;

        connectButton.Text = connected
            ? demoMode ? "停止演示" : "断开 CAN"
            : demoMode ? "启动演示" : "连接 CAN";
        connectButton.Enabled = !operationRunning && !initializationRunning;
        connectionState.Text = connected
            ? $"● 已连接  {portCombo.SelectedItem}  ·  {((CanBitrateOption?)bitrateCombo.SelectedItem)?.Name ?? ""}"
            : "● 未连接";
        connectionState.ForeColor = connected ? Theme.Positive : Theme.Muted;

        enableButton.Enabled = controlReady;
        releaseButton.Enabled = controlReady;
        rotatePositiveButton.Enabled = controlReady;
        rotateNegativeButton.Enabled = controlReady;
        runBackAndForthButton.Enabled = controlReady;
        stopButton.Enabled = connected && operationRunning;
        initializeButton.Enabled = connected && !operationRunning && !initializationRunning;
        initializeButton.Text = initializationRunning ? "查询中…" : "查询设备 ID";
        applyTorqueButton.Enabled = torqueConfigurationReady;

        foreach (Control control in new Control[]
                 {
                     deviceIdBox, queryDeviceIdBox, countsPerTurnBox, speedBox, accelerationBox,
                     toleranceBox, settleBox, timeoutBox, pollBox, torqueLevelBox,
                     wheelDiameterBox,
                     byteOrderCombo, responseLayoutCombo
                 })
        {
            control.Enabled = !operationRunning && !initializationRunning;
        }

        byteOrderCombo.Enabled = !operationRunning && !initializationRunning && !demoMode;
        sendInitializationButton.Enabled =
            connected && !operationRunning && !initializationRunning;
        refreshButton.Enabled = !demoMode && !operationRunning && !initializationRunning;
        bitrateCombo.Enabled = !demoMode && !operationRunning && !initializationRunning;
        portCombo.Enabled = !demoMode && !operationRunning && !initializationRunning;
        safetyCheck.Enabled = !operationRunning;
    }

    private void LoadSettings()
    {
        TryLoadSettingsFile();
        if (string.IsNullOrWhiteSpace(deviceIdBox.Text))
        {
            deviceIdBox.PlaceholderText = "如 01 或 0x01";
        }

        countsPerTurnBox.PlaceholderText = "实测值，未知请留空";
        wheelDiameterBox.Text = "75.5";
    }

    private void TryLoadSettingsFile()
    {
        if (!File.Exists(settingsPath))
        {
            return;
        }

        try
        {
            var settings = JsonSerializer.Deserialize<StoredSettings>(
                File.ReadAllText(settingsPath));
            if (settings is null)
            {
                return;
            }

            updatingProfile = true;
            var profile = settings.Profile;
            deviceIdBox.Text = profile.DeviceId >= 0
                ? profile.DeviceId.ToString(CultureInfo.InvariantCulture)
                : string.Empty;
            queryDeviceIdBox.Text = profile.QueryDeviceId >= 0
                ? profile.QueryDeviceId.ToString(CultureInfo.InvariantCulture)
                : string.Empty;
            wheelDiameterBox.Text =
                (profile.DriverWheelHundredthsMm / 100.0).ToString(
                    "0.00",
                    CultureInfo.InvariantCulture);
            countsPerTurnBox.Text = profile.CountsPerTurn > 0
                ? profile.CountsPerTurn.ToString(CultureInfo.InvariantCulture)
                : string.Empty;
            speedBox.Text = profile.SpeedTenthsMmPerSecond.ToString(CultureInfo.InvariantCulture);
            accelerationBox.Text =
                profile.AccelerationTenthsMmPerSecond2.ToString(CultureInfo.InvariantCulture);
            torqueLevelBox.Value = Math.Clamp(
                profile.TorqueLevel,
                MotorTorqueLimits.MinimumLevel,
                MotorTorqueLimits.MaximumLevel);
            toleranceBox.Text = profile.PositionTolerance.ToString(CultureInfo.InvariantCulture);
            settleBox.Text = profile.SettleReads.ToString(CultureInfo.InvariantCulture);
            timeoutBox.Text = profile.MoveTimeoutMilliseconds.ToString(CultureInfo.InvariantCulture);
            pollBox.Text = profile.PollIntervalMilliseconds.ToString(CultureInfo.InvariantCulture);
            byteOrderCombo.SelectedIndex = profile.ByteOrder == ByteOrderMode.BigEndian ? 1 : 0;
            responseLayoutCombo.SelectedIndex = (int)profile.PositionLayout;
            UpdateTorqueConfigurationLabel();
        }
        catch (Exception exception)
        {
            AppendLog($"读取保存参数失败：{exception.Message}");
        }
        finally
        {
            updatingProfile = false;
        }
    }

    private void SaveSettings()
    {
        try
        {
            if (!TryReadProfile(out var profile, out _, allowIncomplete: true))
            {
                return;
            }

            var directory = Path.GetDirectoryName(settingsPath)!;
            Directory.CreateDirectory(directory);
            var settings = new StoredSettings(profile);
            File.WriteAllText(
                settingsPath,
                JsonSerializer.Serialize(
                    settings,
                    new JsonSerializerOptions { WriteIndented = true }));
        }
        catch
        {
            // Closing the application must not be blocked by settings I/O.
        }
    }

    private async void OnFormClosing(object? sender, FormClosingEventArgs e)
    {
        if (closing)
        {
            return;
        }

        e.Cancel = true;
        closing = true;
        uiTimer.Stop();
        SaveSettings();
        userOperationCancellation?.Cancel();
        lifetimeCancellation.Cancel();
        try
        {
            await controller.DisposeAsync();
        }
        catch
        {
        }
        finally
        {
            uiTimer.Dispose();
            userOperationCancellation?.Dispose();
            lifetimeCancellation.Dispose();
            closing = false;
            FormClosing -= OnFormClosing;
            Close();
        }
    }

    protected override void OnKeyDown(KeyEventArgs e)
    {
        if (e.KeyCode == Keys.Escape && controller.IsOperationActive)
        {
            _ = StopMotionAsync();
            e.Handled = true;
        }

        base.OnKeyDown(e);
    }

    protected override void Dispose(bool disposing)
    {
        if (disposing)
        {
            foreach (var control in
                     new Control[]
                     {
                         deviceIdBox, countsPerTurnBox, speedBox, accelerationBox,
                         toleranceBox, settleBox, timeoutBox, pollBox, torqueLevelBox,
                         byteOrderCombo, responseLayoutCombo
                     })
            {
                foreach (Control child in control.Controls)
                {
                    child.Dispose();
                }

                control.Dispose();
            }
        }

        base.Dispose(disposing);
    }

    private sealed record StoredSettings(MotorProfile Profile);

    private sealed record Choice<T>(string Label, T Value)
    {
        public override string ToString() => Label;
    }
}
