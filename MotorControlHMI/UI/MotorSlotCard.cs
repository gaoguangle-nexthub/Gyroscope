using System.ComponentModel;
using System.Drawing.Drawing2D;
using System.Globalization;

namespace MotorControlHMI.UI;

internal sealed record MotorSlotState(
    bool Online,
    int? DeviceId,
    int? MotorNumber,
    int? Position,
    string? SerialNumber,
    string StatusText,
    string? DisplayValue = null,
    string? MeasurementCaption = null,
    string? IdentityText = null,
    string? SerialText = null,
    string? AccessibleDescription = null);

internal sealed class MotorSlotCard : Control
{
    private readonly Label roleLabel;
    private readonly Label statusLabel;
    private readonly Label positionLabel;
    private readonly Label measurementLabel;
    private readonly Label identityLabel;
    private readonly Label serialLabel;
    private MotorSlotState state = new(
        Online: false,
        DeviceId: null,
        MotorNumber: null,
        Position: null,
        SerialNumber: null,
        StatusText: "待测");
    private bool selected;

    public MotorSlotCard(int slotNumber, string roleName = "测试电机")
    {
        SlotNumber = slotNumber;
        RoleName = roleName;
        Height = 190;
        MinimumSize = new Size(80, 190);
        Dock = DockStyle.Fill;
        Margin = new Padding(6);
        BackColor = Theme.Ground;
        AccessibleName = $"{roleName}，设备号 {slotNumber}";
        AccessibleDescription = "点击选择此执行器";
        Cursor = Cursors.Hand;
        TabStop = true;
        SetStyle(
            ControlStyles.AllPaintingInWmPaint |
            ControlStyles.OptimizedDoubleBuffer |
            ControlStyles.ResizeRedraw |
            ControlStyles.UserPaint |
            ControlStyles.Selectable |
            ControlStyles.SupportsTransparentBackColor,
            true);

        var layout = new TableLayoutPanel
        {
            Dock = DockStyle.Fill,
            BackColor = Color.Transparent,
            ColumnCount = 1,
            RowCount = 6,
            Padding = new Padding(16, 12, 16, 12),
            Margin = Padding.Empty
        };
        layout.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100F));
        layout.RowStyles.Add(new RowStyle(SizeType.Absolute, 40F));
        layout.RowStyles.Add(new RowStyle(SizeType.Percent, 100F));
        layout.RowStyles.Add(new RowStyle(SizeType.Absolute, 58F));
        layout.RowStyles.Add(new RowStyle(SizeType.Absolute, 24F));
        layout.RowStyles.Add(new RowStyle(SizeType.Absolute, 26F));
        layout.RowStyles.Add(new RowStyle(SizeType.Absolute, 24F));

        var header = new TableLayoutPanel
        {
            Dock = DockStyle.Fill,
            BackColor = Color.Transparent,
            ColumnCount = 2,
            RowCount = 1,
            Margin = Padding.Empty,
            Padding = Padding.Empty
        };
        header.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100F));
        header.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 0F));
        roleLabel = new BufferedLabel
        {
            Text = roleName,
            Dock = DockStyle.Fill,
            AutoSize = false,
            AutoEllipsis = true,
            Font = Theme.Ui(16F, FontStyle.Bold),
            ForeColor = Theme.Text,
            BackColor = Color.Transparent,
            TextAlign = ContentAlignment.MiddleLeft,
            UseMnemonic = false,
            Margin = Padding.Empty
        };
        statusLabel = new BufferedLabel
        {
            Text = "● 待测",
            Dock = DockStyle.Fill,
            AutoSize = false,
            Font = Theme.Ui(9.5F),
            ForeColor = Theme.Muted,
            BackColor = Color.Transparent,
            TextAlign = ContentAlignment.MiddleRight,
            UseMnemonic = false,
            Margin = Padding.Empty
        };
        statusLabel.Visible = false;
        header.Controls.Add(roleLabel, 0, 0);
        header.Controls.Add(statusLabel, 1, 0);
        layout.Controls.Add(header, 0, 0);

        positionLabel = new BufferedLabel
        {
            Text = "—",
            Dock = DockStyle.Fill,
            AutoSize = false,
            AutoEllipsis = true,
            Font = Theme.Numeric(26F),
            ForeColor = Theme.Muted,
            BackColor = Color.Transparent,
            TextAlign = ContentAlignment.MiddleLeft,
            UseMnemonic = false,
            Margin = Padding.Empty
        };
        layout.Controls.Add(positionLabel, 0, 2);

        measurementLabel = new BufferedLabel
        {
            Text = "位置 / 0.1 mm",
            Dock = DockStyle.Fill,
            AutoSize = false,
            Font = Theme.Ui(10F),
            ForeColor = Theme.Muted,
            BackColor = Color.Transparent,
            TextAlign = ContentAlignment.MiddleLeft,
            UseMnemonic = false,
            Margin = Padding.Empty
        };
        layout.Controls.Add(measurementLabel, 0, 3);

        identityLabel = new BufferedLabel
        {
            Text = $"电机 {slotNumber} · 尚未绑定",
            Dock = DockStyle.Fill,
            AutoSize = false,
            AutoEllipsis = true,
            Font = Theme.Ui(10F),
            ForeColor = Theme.Muted,
            BackColor = Color.Transparent,
            TextAlign = ContentAlignment.MiddleLeft,
            UseMnemonic = false,
            Margin = Padding.Empty
        };
        layout.Controls.Add(identityLabel, 0, 4);

        serialLabel = new BufferedLabel
        {
            Text = "SN 未关联",
            Dock = DockStyle.Fill,
            AutoSize = false,
            AutoEllipsis = true,
            Font = Theme.Numeric(9.5F),
            ForeColor = Theme.Faint,
            BackColor = Color.Transparent,
            TextAlign = ContentAlignment.MiddleLeft,
            UseMnemonic = false,
            Margin = Padding.Empty
        };
        layout.Controls.Add(serialLabel, 0, 5);
        Controls.Add(layout);
        ForwardChildClicks(this);
    }

    public int SlotNumber { get; }
    public string RoleName { get; }

    [DefaultValue(false)]
    [DesignerSerializationVisibility(DesignerSerializationVisibility.Hidden)]
    public bool Selected
    {
        get => selected;
        set
        {
            if (selected == value)
            {
                return;
            }

            selected = value;
            Invalidate();
        }
    }

    [Browsable(false)]
    [DesignerSerializationVisibility(DesignerSerializationVisibility.Hidden)]
    public MotorSlotState State => state;

    public void SetState(MotorSlotState value)
    {
        if (state == value)
        {
            return;
        }

        state = value;
        statusLabel.Text = $"● {value.StatusText}";
        statusLabel.ForeColor = value.Online ? Theme.Positive : Theme.Muted;
        positionLabel.Text =
            value.DisplayValue ??
            value.Position?.ToString(CultureInfo.InvariantCulture) ??
            "—";
        measurementLabel.Text =
            value.MeasurementCaption ?? "位置 / 0.1 mm";
        positionLabel.ForeColor = value.Online ? Theme.Text : Theme.Muted;
        identityLabel.Text = value.IdentityText ??
            (value.DeviceId is int deviceId
                ? $"电机 {SlotNumber} · 设备 {deviceId} · " +
                  $"马达 {value.MotorNumber?.ToString(CultureInfo.InvariantCulture) ?? "—"} · " +
                  value.StatusText
                : $"电机 {SlotNumber} · 尚未绑定 · {value.StatusText}");
        serialLabel.Text = value.SerialText ??
            (string.IsNullOrWhiteSpace(value.SerialNumber)
                ? "SN 未关联"
                : $"SN {value.SerialNumber}");
        AccessibleDescription = value.AccessibleDescription ??
            (value.Online
                ? $"在线，位置 {positionLabel.Text}"
                : "当前未检测到");
    }

    protected override void OnClick(EventArgs e)
    {
        Focus();
        base.OnClick(e);
    }

    protected override void OnKeyDown(KeyEventArgs e)
    {
        if (e.KeyCode is Keys.Enter or Keys.Space)
        {
            OnClick(EventArgs.Empty);
            e.Handled = true;
        }

        base.OnKeyDown(e);
    }

    protected override void OnPaint(PaintEventArgs e)
    {
        Theme.Prepare(e.Graphics);
        var bounds = new Rectangle(0, 0, Width - 1, Height - 1);
        using var path = RoundedRectangle(bounds, 6);
        using var fill = new SolidBrush(Theme.Surface);
        using var border = new Pen(selected ? Theme.Accent : Theme.Border, 1F);
        e.Graphics.FillPath(fill, path);
        e.Graphics.DrawPath(border, path);
        if (selected)
        {
            using var accent = new Pen(Theme.Accent, 2F);
            e.Graphics.DrawLine(accent, 12, Height - 2, Width - 13, Height - 2);
        }
    }

    protected override void OnGotFocus(EventArgs e)
    {
        Invalidate();
        base.OnGotFocus(e);
    }

    protected override void OnLostFocus(EventArgs e)
    {
        Invalidate();
        base.OnLostFocus(e);
    }

    private static GraphicsPath RoundedRectangle(Rectangle bounds, int radius)
    {
        var path = new GraphicsPath();
        var diameter = radius * 2;
        path.AddArc(bounds.Left, bounds.Top, diameter, diameter, 180, 90);
        path.AddArc(bounds.Right - diameter, bounds.Top, diameter, diameter, 270, 90);
        path.AddArc(bounds.Right - diameter, bounds.Bottom - diameter, diameter, diameter, 0, 90);
        path.AddArc(bounds.Left, bounds.Bottom - diameter, diameter, diameter, 90, 90);
        path.CloseFigure();
        return path;
    }

    private void ForwardChildClicks(Control parent)
    {
        foreach (Control child in parent.Controls)
        {
            child.Cursor = Cursors.Hand;
            child.Click += (_, _) => OnClick(EventArgs.Empty);
            ForwardChildClicks(child);
        }
    }
}
