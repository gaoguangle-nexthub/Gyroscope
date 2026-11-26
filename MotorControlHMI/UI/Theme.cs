using System.Drawing.Drawing2D;
using System.ComponentModel;

namespace MotorControlHMI.UI;

internal static class Theme
{
    public static readonly Color Ground = Color.FromArgb(9, 15, 23);
    public static readonly Color Surface = Color.FromArgb(17, 27, 39);
    public static readonly Color SurfaceRaised = Color.FromArgb(23, 36, 51);
    public static readonly Color Border = Color.FromArgb(38, 56, 74);
    public static readonly Color Grid = Color.FromArgb(28, 44, 61);
    public static readonly Color Text = Color.FromArgb(232, 242, 249);
    public static readonly Color Muted = Color.FromArgb(143, 163, 184);
    public static readonly Color Faint = Color.FromArgb(93, 114, 135);
    public static readonly Color Accent = Color.FromArgb(34, 211, 216);
    public static readonly Color AccentDark = Color.FromArgb(13, 105, 112);
    public static readonly Color Positive = Color.FromArgb(74, 222, 128);
    public static readonly Color Warning = Color.FromArgb(251, 191, 36);
    public static readonly Color Danger = Color.FromArgb(248, 113, 113);

    public static Font Ui(float size, FontStyle style = FontStyle.Regular)
    {
        return new Font("Microsoft YaHei UI", size, style, GraphicsUnit.Point);
    }

    public static Font Numeric(float size, FontStyle style = FontStyle.Regular)
    {
        return new Font("Cascadia Mono", size, style, GraphicsUnit.Point);
    }

    public static void Prepare(Graphics graphics)
    {
        graphics.SmoothingMode = SmoothingMode.AntiAlias;
        graphics.TextRenderingHint =
            System.Drawing.Text.TextRenderingHint.ClearTypeGridFit;
        graphics.PixelOffsetMode = PixelOffsetMode.HighQuality;
    }

    public static Label Label(
        string text,
        float size = 9F,
        Color? color = null,
        FontStyle style = FontStyle.Regular)
    {
        return new Label
        {
            Text = text,
            AutoSize = false,
            Dock = DockStyle.Fill,
            Font = Ui(size, style),
            ForeColor = color ?? Text,
            TextAlign = ContentAlignment.MiddleLeft,
            Margin = Padding.Empty
        };
    }

    public static TextBox TextBox(string value = "")
    {
        return new TextBox
        {
            Text = value,
            BorderStyle = BorderStyle.FixedSingle,
            BackColor = SurfaceRaised,
            ForeColor = Text,
            Font = Numeric(9.5F),
            Dock = DockStyle.Fill,
            Margin = new Padding(0, 2, 0, 2)
        };
    }

    public static ComboBox ComboBox()
    {
        return new ComboBox
        {
            DropDownStyle = ComboBoxStyle.DropDownList,
            FlatStyle = FlatStyle.Flat,
            BackColor = SurfaceRaised,
            ForeColor = Text,
            Font = Ui(9F),
            Dock = DockStyle.Fill,
            Margin = new Padding(0, 2, 0, 2)
        };
    }

    public static NumericUpDown NumberBox(
        decimal value,
        decimal minimum,
        decimal maximum)
    {
        return new NumericUpDown
        {
            Value = Math.Clamp(value, minimum, maximum),
            Minimum = minimum,
            Maximum = maximum,
            Increment = 1,
            DecimalPlaces = 0,
            ThousandsSeparator = false,
            BorderStyle = BorderStyle.FixedSingle,
            BackColor = SurfaceRaised,
            ForeColor = Text,
            Font = Numeric(9.5F, FontStyle.Bold),
            Dock = DockStyle.Fill,
            Margin = new Padding(0, 4, 8, 4),
            TextAlign = HorizontalAlignment.Center
        };
    }
}

internal sealed class FlatButton : Button
{
    private readonly bool primary;
    private bool hovered;

    public FlatButton(string text, bool primary = false)
    {
        this.primary = primary;
        Text = text;
        Height = 36;
        Dock = DockStyle.Fill;
        FlatStyle = FlatStyle.Flat;
        FlatAppearance.BorderSize = 1;
        FlatAppearance.BorderColor = primary ? Theme.Accent : Theme.Border;
        BackColor = primary ? Theme.Accent : Theme.SurfaceRaised;
        ForeColor = primary ? Theme.Ground : Theme.Text;
        Font = Theme.Ui(9F, FontStyle.Bold);
        Cursor = Cursors.Hand;
        TabStop = true;
        UseVisualStyleBackColor = false;
        Margin = new Padding(0, 3, 0, 3);
        SetStyle(
            ControlStyles.AllPaintingInWmPaint |
            ControlStyles.OptimizedDoubleBuffer |
            ControlStyles.UserPaint,
            true);
    }

    [Browsable(false)]
    [DesignerSerializationVisibility(DesignerSerializationVisibility.Hidden)]
    public bool Danger { get; init; }

    protected override void OnMouseEnter(EventArgs e)
    {
        hovered = true;
        Invalidate();
        base.OnMouseEnter(e);
    }

    protected override void OnMouseLeave(EventArgs e)
    {
        hovered = false;
        Invalidate();
        base.OnMouseLeave(e);
    }

    protected override void OnEnabledChanged(EventArgs e)
    {
        Cursor = Enabled ? Cursors.Hand : Cursors.Default;
        Invalidate();
        base.OnEnabledChanged(e);
    }

    protected override void OnPaint(PaintEventArgs e)
    {
        Theme.Prepare(e.Graphics);
        var bounds = new Rectangle(0, 0, Width - 1, Height - 1);
        using var path = RoundedRectangle(bounds, 7);
        var baseColor = Danger
            ? Theme.Danger
            : primary
                ? Theme.Accent
                : Theme.SurfaceRaised;
        var color = !Enabled
            ? Blend(baseColor, Theme.Ground, 0.55F)
            : hovered
                ? Blend(baseColor, Color.White, 0.10F)
                : baseColor;
        using var fill = new SolidBrush(color);
        using var border = new Pen(
            Danger ? Theme.Danger : primary ? Theme.Accent : Theme.Border,
            hovered ? 1.5F : 1F);
        e.Graphics.FillPath(fill, path);
        e.Graphics.DrawPath(border, path);

        using var textBrush = new SolidBrush(
            !Enabled
                ? Theme.Faint
                : primary || Danger
                    ? Theme.Ground
                    : Theme.Text);
        var flags =
            TextFormatFlags.HorizontalCenter |
            TextFormatFlags.VerticalCenter |
            TextFormatFlags.EndEllipsis;
        TextRenderer.DrawText(e.Graphics, Text, Font, bounds, textBrush.Color, flags);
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

    private static Color Blend(Color first, Color second, float ratio)
    {
        ratio = Math.Clamp(ratio, 0F, 1F);
        return Color.FromArgb(
            (int)(first.R + ((second.R - first.R) * ratio)),
            (int)(first.G + ((second.G - first.G) * ratio)),
            (int)(first.B + ((second.B - first.B) * ratio)));
    }
}

internal sealed class CardPanel : Panel
{
    public CardPanel()
    {
        BackColor = Theme.Surface;
        Padding = new Padding(16);
        Margin = new Padding(0, 0, 0, 10);
        SetStyle(
            ControlStyles.AllPaintingInWmPaint |
            ControlStyles.OptimizedDoubleBuffer |
            ControlStyles.ResizeRedraw |
            ControlStyles.UserPaint,
            true);
    }

    protected override void OnPaint(PaintEventArgs e)
    {
        base.OnPaint(e);
        Theme.Prepare(e.Graphics);
        using var border = new Pen(Theme.Border);
        e.Graphics.DrawRectangle(border, 0, 0, Width - 1, Height - 1);
    }
}
