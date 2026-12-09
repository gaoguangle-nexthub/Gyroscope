using System.Drawing.Drawing2D;

namespace MotorControlHMI.UI;

internal sealed class DualDistanceTrendChart : Control
{
    private readonly Queue<(DateTimeOffset At, double? FrontBack, double? Left)> samples = new();
    private readonly object gate = new();
    private readonly Pen gridPen = new(Theme.Grid);
    private readonly Pen frontBackPen = new(Theme.Accent, 2F);
    private readonly Pen leftPen = new(Theme.Positive, 2F);

    public DualDistanceTrendChart()
    {
        Dock = DockStyle.Fill;
        BackColor = Theme.Surface;
        Margin = Padding.Empty;
        DoubleBuffered = true;
        SetStyle(
            ControlStyles.AllPaintingInWmPaint |
            ControlStyles.OptimizedDoubleBuffer |
            ControlStyles.ResizeRedraw |
            ControlStyles.UserPaint,
            true);
    }

    public void Add(double? frontBack, double? left)
    {
        lock (gate)
        {
            samples.Enqueue((DateTimeOffset.Now, frontBack, left));
            var cutoff = DateTimeOffset.Now.AddSeconds(-60);
            while (samples.Count > 0 && samples.Peek().At < cutoff)
            {
                samples.Dequeue();
            }
        }

        Invalidate();
    }

    public void Clear()
    {
        lock (gate)
        {
            samples.Clear();
        }

        Invalidate();
    }

    protected override void OnPaint(PaintEventArgs e)
    {
        base.OnPaint(e);
        Theme.Prepare(e.Graphics);
        e.Graphics.Clear(Theme.Surface);
        var plot = new Rectangle(58, 28, Math.Max(120, Width - 78), Math.Max(100, Height - 64));
        using var border = new Pen(Theme.Border);
        e.Graphics.DrawRectangle(border, plot);

        for (var index = 0; index <= 4; index++)
        {
            var y = plot.Top + (plot.Height * index / 4F);
            e.Graphics.DrawLine(gridPen, plot.Left, y, plot.Right, y);
            var label = ((4 - index) * 25).ToString("0");
            TextRenderer.DrawText(
                e.Graphics,
                label,
                Theme.Numeric(8.5F),
                new Rectangle(4, (int)y - 10, 48, 20),
                Theme.Muted,
                TextFormatFlags.Right | TextFormatFlags.VerticalCenter);
        }

        DrawLegend(e.Graphics, plot);

        (DateTimeOffset At, double? FrontBack, double? Left)[] data;
        lock (gate)
        {
            data = samples.ToArray();
        }

        if (data.Length < 2)
        {
            TextRenderer.DrawText(
                e.Graphics,
                "等待 TOF25 / TOF26 测距数据",
                Theme.Ui(11F),
                plot,
                Theme.Muted,
                TextFormatFlags.HorizontalCenter | TextFormatFlags.VerticalCenter);
            return;
        }

        var maximum = data
            .SelectMany(value => new[] { value.FrontBack, value.Left })
            .Where(value => value is > 0)
            .Select(value => value!.Value)
            .DefaultIfEmpty(100)
            .Max();
        maximum = Math.Max(100, Math.Ceiling(maximum / 100.0) * 100);
        var start = DateTimeOffset.Now.AddSeconds(-60);
        DrawSeries(
            e.Graphics,
            plot,
            data,
            start,
            maximum,
            frontBackPen,
            value => value.FrontBack);
        DrawSeries(
            e.Graphics,
            plot,
            data,
            start,
            maximum,
            leftPen,
            value => value.Left);
    }

    private void DrawLegend(Graphics graphics, Rectangle plot)
    {
        const int lineLength = 20;
        const int lineToLabel = 7;
        const int itemGap = 22;
        const int legendY = 11;
        using var font = Theme.Ui(9F, FontStyle.Bold);
        var frontTextSize = TextRenderer.MeasureText("前后", font);
        var leftTextSize = TextRenderer.MeasureText("左侧", font);
        var totalWidth =
            lineLength + lineToLabel + frontTextSize.Width +
            itemGap +
            lineLength + lineToLabel + leftTextSize.Width;
        var x = Math.Max(plot.Left + 12, plot.Right - totalWidth - 12);
        var y = plot.Top + legendY;

        DrawLegendItem(
            graphics,
            x,
            y,
            lineLength,
            lineToLabel,
            "前后",
            frontBackPen.Color,
            font);
        x += lineLength + lineToLabel + frontTextSize.Width + itemGap;
        DrawLegendItem(
            graphics,
            x,
            y,
            lineLength,
            lineToLabel,
            "左侧",
            leftPen.Color,
            font);
    }

    private static void DrawLegendItem(
        Graphics graphics,
        int x,
        int y,
        int lineLength,
        int lineToLabel,
        string label,
        Color color,
        Font font)
    {
        using var pen = new Pen(color, 2F);
        graphics.DrawLine(pen, x, y, x + lineLength, y);
        var textSize = TextRenderer.MeasureText(label, font);
        TextRenderer.DrawText(
            graphics,
            label,
            font,
            new Rectangle(
                x + lineLength + lineToLabel,
                y - (textSize.Height / 2),
                textSize.Width + 2,
                textSize.Height),
            color,
            TextFormatFlags.Left | TextFormatFlags.VerticalCenter);
    }

    private static void DrawSeries(
        Graphics graphics,
        Rectangle plot,
        IReadOnlyList<(DateTimeOffset At, double? FrontBack, double? Left)> data,
        DateTimeOffset start,
        double maximum,
        Pen pen,
        Func<(DateTimeOffset At, double? FrontBack, double? Left), double?> selector)
    {
        PointF? previous = null;
        foreach (var sample in data)
        {
            var value = selector(sample);
            if (value is null || value <= 0 || !double.IsFinite(value.Value))
            {
                previous = null;
                continue;
            }

            var x = plot.Left + plot.Width *
                Math.Clamp(
                    (sample.At - start).TotalSeconds / 60.0,
                    0,
                    1);
            var y = plot.Bottom -
                    plot.Height * Math.Clamp(value.Value / maximum, 0, 1);
            var point = new PointF((float)x, (float)y);
            if (previous is PointF last)
            {
                graphics.DrawLine(pen, last, point);
            }

            previous = point;
        }
    }

    protected override void Dispose(bool disposing)
    {
        if (disposing)
        {
            gridPen.Dispose();
            frontBackPen.Dispose();
            leftPen.Dispose();
        }

        base.Dispose(disposing);
    }
}
