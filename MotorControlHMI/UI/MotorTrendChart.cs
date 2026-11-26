using System.Drawing.Drawing2D;
using System.ComponentModel;
using MotorControlHMI.Models;
using MotorControlHMI.Protocol;

namespace MotorControlHMI.UI;

internal sealed class MotorTrendChart : Control
{
    private readonly List<TrendPoint> samples = [];

    public MotorTrendChart()
    {
        SetStyle(
            ControlStyles.AllPaintingInWmPaint |
            ControlStyles.OptimizedDoubleBuffer |
            ControlStyles.ResizeRedraw |
            ControlStyles.UserPaint,
            true);
        BackColor = Theme.Surface;
        MinimumSize = new Size(300, 180);
    }

    [Browsable(false)]
    [DesignerSerializationVisibility(DesignerSerializationVisibility.Hidden)]
    public TimeSpan Window { get; set; } = TimeSpan.FromSeconds(30);

    [Browsable(false)]
    [DesignerSerializationVisibility(DesignerSerializationVisibility.Hidden)]
    public double? TargetAngle { get; set; }

    [Browsable(false)]
    [DesignerSerializationVisibility(DesignerSerializationVisibility.Hidden)]
    public bool Paused { get; set; }

    public void AddSample(DateTimeOffset receivedAt, double angle)
    {
        if (Paused || !double.IsFinite(angle))
        {
            return;
        }

        samples.Add(new TrendPoint(receivedAt, MotorProtocol.NormalizeAngle(angle)));
        Prune(receivedAt);
        Invalidate();
    }

    public void Clear()
    {
        samples.Clear();
        Invalidate();
    }

    protected override void OnPaint(PaintEventArgs e)
    {
        base.OnPaint(e);
        Theme.Prepare(e.Graphics);
        var graphics = e.Graphics;
        var plot = new RectangleF(
            56F,
            18F,
            Math.Max(20F, Width - 78F),
            Math.Max(20F, Height - 58F));

        DrawGrid(graphics, plot);
        if (TargetAngle is double target && double.IsFinite(target))
        {
            var normalized = MotorProtocol.NormalizeAngle(target);
            var y = plot.Bottom - (plot.Height * (float)(normalized / 360.0));
            using var targetPen = new Pen(Color.FromArgb(190, Theme.Warning), 1F)
            {
                DashStyle = DashStyle.Dash
            };
            graphics.DrawLine(targetPen, plot.Left, y, plot.Right, y);
            graphics.DrawString(
                $"目标 {normalized:0.0}°",
                Theme.Ui(8F),
                new SolidBrush(Theme.Warning),
                plot.Right - 76F,
                Math.Max(plot.Top, y - 18F));
        }

        var now = DateTimeOffset.Now;
        var start = now - Window;
        var visible = samples.Where(item => item.Time >= start).ToArray();
        if (visible.Length == 0)
        {
            using var emptyFont = Theme.Ui(9F);
            using var emptyBrush = new SolidBrush(Theme.Faint);
            const string message = "等待实时角度数据";
            var size = graphics.MeasureString(message, emptyFont);
            graphics.DrawString(
                message,
                emptyFont,
                emptyBrush,
                plot.Left + ((plot.Width - size.Width) / 2F),
                plot.Top + ((plot.Height - size.Height) / 2F));
            return;
        }

        using var linePen = new Pen(Theme.Accent, 2.2F)
        {
            StartCap = LineCap.Round,
            EndCap = LineCap.Round,
            LineJoin = LineJoin.Round
        };
        PointF? previous = null;
        TrendPoint? previousPoint = null;
        foreach (var point in visible)
        {
            var mapped = Map(plot, start, now, point);
            var continuousTime =
                previousPoint is not null &&
                (point.Time - previousPoint.Value.Time) < TimeSpan.FromMilliseconds(600);
            var continuousAngle =
                previousPoint is null ||
                Math.Abs(point.Angle - previousPoint.Value.Angle) < 180.0;
            if (previous is not null && continuousTime && continuousAngle)
            {
                graphics.DrawLine(linePen, previous.Value, mapped);
            }

            previous = mapped;
            previousPoint = point;
        }

        var latest = visible[^1];
        var latestPoint = Map(plot, start, now, latest);
        using var marker = new SolidBrush(Theme.Text);
        graphics.FillEllipse(marker, latestPoint.X - 3F, latestPoint.Y - 3F, 6F, 6F);
    }

    private void DrawGrid(Graphics graphics, RectangleF plot)
    {
        using var gridPen = new Pen(Theme.Grid);
        using var labelFont = Theme.Numeric(8F);
        using var labelBrush = new SolidBrush(Theme.Faint);
        const int verticalSteps = 4;
        for (var index = 0; index <= verticalSteps; index++)
        {
            var ratio = index / (float)verticalSteps;
            var y = plot.Top + (plot.Height * ratio);
            graphics.DrawLine(gridPen, plot.Left, y, plot.Right, y);
            var value = 360 - (int)Math.Round(360 * ratio);
            var text = $"{value}°";
            var size = graphics.MeasureString(text, labelFont);
            graphics.DrawString(
                text,
                labelFont,
                labelBrush,
                plot.Left - size.Width - 9F,
                y - (size.Height / 2F));
        }

        const int horizontalSteps = 5;
        for (var index = 0; index < horizontalSteps; index++)
        {
            var ratio = index / (float)(horizontalSteps - 1);
            var x = plot.Left + (plot.Width * ratio);
            graphics.DrawLine(gridPen, x, plot.Top, x, plot.Bottom);
            var seconds = Window.TotalSeconds * (1 - ratio);
            var text = index == horizontalSteps - 1 ? "现在" : $"-{seconds:0} s";
            var size = graphics.MeasureString(text, labelFont);
            var left = Math.Clamp(
                x - (size.Width / 2F),
                plot.Left,
                plot.Right - size.Width);
            graphics.DrawString(text, labelFont, labelBrush, left, plot.Bottom + 10F);
        }
    }

    private PointF Map(
        RectangleF plot,
        DateTimeOffset start,
        DateTimeOffset now,
        TrendPoint point)
    {
        var xRatio = (float)Math.Clamp(
            (point.Time - start).TotalMilliseconds /
            Math.Max(1, (now - start).TotalMilliseconds),
            0,
            1);
        var yRatio = (float)Math.Clamp(point.Angle / 360.0, 0, 1);
        return new PointF(
            plot.Left + (plot.Width * xRatio),
            plot.Bottom - (plot.Height * yRatio));
    }

    private void Prune(DateTimeOffset now)
    {
        var cutoff = now - TimeSpan.FromSeconds(90);
        var removeCount = 0;
        while (removeCount < samples.Count && samples[removeCount].Time < cutoff)
        {
            removeCount++;
        }

        if (removeCount > 0)
        {
            samples.RemoveRange(0, removeCount);
        }
    }

    private readonly record struct TrendPoint(DateTimeOffset Time, double Angle);
}
