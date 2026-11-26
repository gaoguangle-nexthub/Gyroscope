using System.Text.Json.Serialization;

namespace MotorControlHMI.Models;

internal enum ByteOrderMode
{
    LittleEndian,
    BigEndian
}

internal enum PositionResponseLayout
{
    Auto,
    ValueAtStart,
    CommandDeviceValue,
    DeviceCommandValue
}

internal sealed record MotorProfile
{
    public int DeviceId { get; init; } = 1;
    public int QueryDeviceId { get; init; } = 1;
    public uint CountsPerTurn { get; init; }
    public uint SpeedTenthsMmPerSecond { get; init; } = 200;
    public uint AccelerationTenthsMmPerSecond2 { get; init; } = 4000;
    public ushort DriverWheelHundredthsMm { get; init; } = 7550;
    public int TorqueLevel { get; init; } = MotorTorqueLimits.MaximumLevel;
    public int PositionTolerance { get; init; } = 10;
    public int SettleReads { get; init; } = 3;
    public int MoveTimeoutMilliseconds { get; init; } = 30000;
    public int PollIntervalMilliseconds { get; init; } = 100;
    public ByteOrderMode ByteOrder { get; init; } = ByteOrderMode.LittleEndian;
    public PositionResponseLayout PositionLayout { get; init; } = PositionResponseLayout.Auto;

    [JsonIgnore]
    public bool IsControlReady =>
        DeviceId is >= 0 and <= 255 &&
        QueryDeviceId is >= 0 and <= 255 &&
        CountsPerTurn > 0 &&
        PositionTolerance >= 0 &&
        MoveTimeoutMilliseconds >= 500;

    public static MotorProfile Default { get; } = new();
}

internal static class MotorTorqueLimits
{
    public const int MinimumLevel = 1;
    public const int MaximumLevel = 15;
}

internal sealed record CanFrame(
    DateTimeOffset ReceivedAt,
    uint Id,
    bool IsExtended,
    byte[] Data);

internal sealed record MotorSample(
    DateTimeOffset ReceivedAt,
    int Position,
    double AngleDegrees,
    double CumulativeAngleDegrees,
    uint FrameId,
    PositionResponseLayout ResolvedLayout);

internal sealed record AckInfo(
    int? LittleEndianOriginalId,
    int? BigEndianOriginalId,
    int? DeviceId,
    byte[] Data);

internal sealed record CanBitrateOption(string Name, string SlcanCode)
{
    public static IReadOnlyList<CanBitrateOption> All { get; } =
    [
        new("1 Mbit/s", "S8"),
        new("750 kbit/s", "S7"),
        new("500 kbit/s", "S6"),
        new("250 kbit/s", "S5"),
        new("125 kbit/s", "S4"),
        new("100 kbit/s", "S3"),
        new("50 kbit/s", "S2"),
        new("20 kbit/s", "S1"),
        new("10 kbit/s", "S0")
    ];
}

internal sealed record MotorInitializationOptions(
    int HeartbeatTimeoutMilliseconds = 2500,
    int ProbeDelayMilliseconds = 100,
    int ScanStartId = 0,
    int ScanEndId = 255);

internal sealed record MotorInitializationResult(
    bool HeartbeatSeen,
    int? DeviceId,
    bool PositionResponded,
    string Message);
