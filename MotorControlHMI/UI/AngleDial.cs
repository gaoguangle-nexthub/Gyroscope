using System.Drawing.Drawing2D;
using System.ComponentModel;

namespace MotorControlHMI.UI;

internal sealed class AngleDial : Control
{
    private double? angle;
    private double? targetAngle;

    public AngleDial()
    {
        SetStyle(
            ControlStyles.AllPaintingInWmPaint |
            ControlStyles.OptimizedDoubleBuffer |
            ControlStyles.ResizeRedraw |
            ControlStyles.UserPaint |
            ControlStyles.SupportsTransparentBackColor,
            true);
        BackColor = Color.Transparent;
        MinimumSize = new Size(150, 150);
    }

    [Browsable(false)]
    [DesignerSerializationVisibility(DesignerSerializationVisibility.Hidden)]
    public double? Angle
    {
        get => angle;
        set
        {
            angle = value;
            Invalidate();
        }
    }

    [Browsable(false)]
    [DesignerSerializationVisibility(DesignerSerializationVisibility.Hidden)]
    public double? TargetAngle
    {
        get => targetAngle;
        set
        {
            targetAngle = value;
            Invalidate();
        }
    }

    protected override void OnPaint(PaintEventArgs e)
    {
        base.OnPaint(e);
        Theme.Prepare(e.Graphics);
        var graphics = e.Graphics;
        var size = Math.Min(Width, Height) - 20F;
        var center = new PointF(Width / 2F, Height / 2F);
        var radius = Math.Max(20F, (size / 2F) - 14F);
        var bounds = new RectangleF(
            center.X - radius,
            center.Y - radius,
            radius * 2,
            radius * 2);

        using var background = new SolidBrush(Theme.SurfaceRaised);
        graphics.FillEllipse(background, bounds);
        using var ring = new Pen(Theme.Grid, 8F);
        graphics.DrawEllipse(ring, bounds);

        for (var degrees = 0; degrees < 360; degrees += 30)
        {
            var radians = ((degrees - 90) * Math.PI) / 180.0;
            var outer = new PointF(
                center.X + ((radius - 7F) * (float)Math.Cos(radians)),
                center.Y + ((radius - 7F) * (float)Math.Sin(radians)));
            var innerLength = degrees % 90 == 0 ? 18F : 10F;
            var inner = new PointF(
                center.X + ((radius - 7F - innerLength) * (float)Math.Cos(radians)),
                center.Y + ((radius - 7F - innerLength) * (float)Math.Sin(radians)));
            using var tick = new Pen(
                degrees % 90 == 0 ? Theme.Muted : Theme.Faint,
                degrees % 90 == 0 ? 2F : 1F);
            graphics.DrawLine(tick, outer, inner);
        }

        if (targetAngle is double target && double.IsFinite(target))
        {
            DrawMarker(graphics, center, radius, target, Theme.Warning, 5F);
        }

        using var hub = new SolidBrush(Theme.Accent);
        graphics.FillEllipse(hub, center.X - 7F, center.Y - 7F, 14F, 14F);

        if (angle is double current && double.IsFinite(current))
        {
            var radians = ((current - 90) * Math.PI) / 180.0;
            var end = new PointF(
                center.X + ((radius - 27F) * (float)Math.Cos(radians)),
                center.Y + ((radius - 27F) * (float)Math.Sin(radians)));
            using var needle = new Pen(Theme.Accent, 4F)
            {
                StartCap = LineCap.Round,
                EndCap = LineCap.Round
            };
            graphics.DrawLine(needle, center, end);

            using var valueFont = Theme.Numeric(20F, FontStyle.Bold);
            using var unitFont = Theme.Ui(8F);
            var valueText = $"{current:0.0}";
            var valueSize = graphics.MeasureString(valueText, valueFont);
            graphics.DrawString(
                valueText,
                valueFont,
                Brushes.White,
                center.X - (valueSize.Width / 2F),
                center.Y + 22F);
            var unitSize = graphics.MeasureString("°", unitFont);
            graphics.DrawString(
                "°",
                unitFont,
                new SolidBrush(Theme.Muted),
                center.X + (valueSize.Width / 2F) - 1F,
                center.Y + 25F);
        }
        else
        {
            using var emptyFont = Theme.Ui(9F);
            using var emptyBrush = new SolidBrush(Theme.Faint);
            var text = "等待位置反馈";
            var textSize = graphics.MeasureString(text, emptyFont);
            graphics.DrawString(
                text,
                emptyFont,
                emptyBrush,
                center.X - (textSize.Width / 2F),
                center.Y + 24F);
        }
    }

    private static void DrawMarker(
        Graphics graphics,
        PointF center,
        float radius,
        double markerAngle,
        Color color,
        float width)
    {
        var radians = ((markerAngle - 90) * Math.PI) / 180.0;
        var start = new PointF(
            center.X + ((radius + 2F) * (float)Math.Cos(radians)),
            center.Y + ((radius + 2F) * (float)Math.Sin(radians)));
        var end = new PointF(
            center.X + ((radius + 10F) * (float)Math.Cos(radians)),
            center.Y + ((radius + 10F) * (float)Math.Sin(radians)));
        using var pen = new Pen(color, width)
        {
            StartCap = LineCap.Round,
            EndCap = LineCap.Round
        };
        graphics.DrawLine(pen, start, end);
    }
}
