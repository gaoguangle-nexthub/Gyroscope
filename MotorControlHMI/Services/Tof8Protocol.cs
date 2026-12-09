using System.Buffers.Binary;
using MotorControlHMI.Models;

namespace MotorControlHMI.Services;

internal enum Tof8ReportKind
{
    QueryResponse,
    AutomaticDistance,
    AutomaticDistanceAndTemperature
}

internal sealed record Tof8Measurement(
    DateTimeOffset ReceivedAt,
    int DeviceId,
    int Channel,
    ushort RawDistance,
    bool NewData,
    bool Valid,
    Tof8ReportKind Kind,
    byte[] Data)
{
    public double DistanceMillimeters => RawDistance / 10.0;

    public string ValidityText => Valid ? "有效" : "无效";
}

internal sealed record Tof8Status(
    DateTimeOffset ReceivedAt,
    int DeviceId,
    int Channel,
    byte Value,
    byte[] Data);

internal static class Tof8Protocol
{
    public const uint ConfigureId = 0x0316;
    public const uint RequestId = 0x0408;
    public const uint ResponseId = 0x0409;
    public const uint DistanceReportId = 0x0793;
    public const uint DistanceTemperatureReportId = 0x0794;

    public const byte ResetSensorChannel = 0x08;
    public const byte ResetMcuChannel = 0x09;
    public const byte ContinuousSwitchChannel = 0x0A;
    public const byte SingleStartChannel = 0x0B;
    public const byte MeasurementChannel = 0x0C;
    public const byte ResolutionChannel = 0x0F;
    public const byte FrequencyChannel = 0x10;

    public const byte RoiStartDefault = 0x11;
    public const byte RoiEndDefault = 0x22;
    public const byte LightThresholdDefault = 0xFF;
    public const byte Mode4X4AlwaysMeasure = 0x05;

    public static CanFrame BuildConfiguration(
        int deviceId,
        byte roiStart = RoiStartDefault,
        byte roiEnd = RoiEndDefault,
        byte rotation = 0,
        byte lightThreshold = LightThresholdDefault,
        byte mode = Mode4X4AlwaysMeasure)
    {
        ValidateDeviceId(deviceId);
        return NewFrame(
            ConfigureId,
            [
                roiStart,
                roiEnd,
                0x00,
                lightThreshold,
                rotation,
                mode,
                0x00,
                checked((byte)deviceId)
            ]);
    }

    public static CanFrame BuildContinuousSwitch(int deviceId, bool enabled)
    {
        ValidateDeviceId(deviceId);
        return NewFrame(
            RequestId,
            [
                checked((byte)deviceId),
                ContinuousSwitchChannel,
                enabled ? (byte)0x01 : (byte)0x00,
                RoiStartDefault,
                RoiEndDefault,
                0x00,
                0x00,
                0x00
            ]);
    }

    public static CanFrame BuildMeasurementRequest(int deviceId)
    {
        ValidateDeviceId(deviceId);
        return NewFrame(
            RequestId,
            [
                checked((byte)deviceId),
                MeasurementChannel,
                0,
                0,
                0,
                0,
                0,
                0
            ]);
    }

    public static CanFrame BuildSingleMeasurementStart(int deviceId)
    {
        ValidateDeviceId(deviceId);
        return NewFrame(
            RequestId,
            [
                checked((byte)deviceId),
                SingleStartChannel,
                0,
                0,
                0,
                0,
                0,
                0
            ]);
    }

    public static CanFrame BuildReset(int deviceId, bool resetMcu)
    {
        ValidateDeviceId(deviceId);
        return NewFrame(
            RequestId,
            [
                checked((byte)deviceId),
                resetMcu ? ResetMcuChannel : ResetSensorChannel,
                0,
                0,
                0,
                0,
                0,
                0
            ]);
    }

    public static CanFrame BuildStatusQuery(int deviceId, byte channel)
    {
        ValidateDeviceId(deviceId);
        return NewFrame(
            RequestId,
            [
                checked((byte)deviceId),
                channel,
                0,
                0,
                0,
                0,
                0,
                0
            ]);
    }

    public static bool TryDecodeMeasurement(
        CanFrame frame,
        DateTimeOffset receivedAt,
        out Tof8Measurement measurement)
    {
        measurement = default!;
        if (frame.IsExtended || frame.Data.Length < 4)
        {
            return false;
        }

        if (frame.Id == ResponseId)
        {
            var data = frame.Data;
            if (data[1] != MeasurementChannel)
            {
                return false;
            }

            var raw = BinaryPrimitives.ReadUInt16LittleEndian(
                data.AsSpan(2, 2));
            measurement = new Tof8Measurement(
                receivedAt,
                data[0],
                data[1],
                raw,
                data.Length > 4 && data[4] == 0x01,
                IsValidRawDistance(raw),
                Tof8ReportKind.QueryResponse,
                data);
            return true;
        }

        if (frame.Id is not (DistanceReportId or
            DistanceTemperatureReportId))
        {
            return false;
        }

        var reportData = frame.Data;
        var distance = BinaryPrimitives.ReadUInt16LittleEndian(
            reportData.AsSpan(2, 2));
        measurement = new Tof8Measurement(
            receivedAt,
            reportData[0],
            MeasurementChannel,
            distance,
            true,
            IsValidRawDistance(distance),
            frame.Id == DistanceReportId
                ? Tof8ReportKind.AutomaticDistance
                : Tof8ReportKind.AutomaticDistanceAndTemperature,
            reportData);
        return true;
    }

    public static bool TryDecodeStatus(
        CanFrame frame,
        DateTimeOffset receivedAt,
        out Tof8Status status)
    {
        status = default!;
        if (frame.IsExtended ||
            frame.Id != ResponseId ||
            frame.Data.Length < 3)
        {
            return false;
        }

        var data = frame.Data;
        if (data[1] is not (
                ResolutionChannel or
                FrequencyChannel or
                ContinuousSwitchChannel or
                ResetSensorChannel or
                ResetMcuChannel))
        {
            return false;
        }

        status = new Tof8Status(
            receivedAt,
            data[0],
            data[1],
            data[2],
            data);
        return true;
    }

    public static bool IsValidRawDistance(ushort rawDistance) =>
        rawDistance > 10 &&
        rawDistance is not 8888 and not 9999;

    public static bool TryParseByte(string text, out byte value)
    {
        text = text.Trim();
        if (text.StartsWith("0x", StringComparison.OrdinalIgnoreCase))
        {
            text = text[2..];
        }

        return byte.TryParse(
            text,
            System.Globalization.NumberStyles.HexNumber,
            System.Globalization.CultureInfo.InvariantCulture,
            out value);
    }

    public static bool TryParseDeviceId(string text, out byte value)
    {
        text = text.Trim();
        if (text.StartsWith("0x", StringComparison.OrdinalIgnoreCase))
        {
            return TryParseByte(text, out value);
        }

        return byte.TryParse(
                   text,
                   System.Globalization.NumberStyles.Integer,
                   System.Globalization.CultureInfo.InvariantCulture,
                   out value) ||
               TryParseByte(text, out value);
    }

    private static CanFrame NewFrame(uint id, byte[] data) =>
        new(DateTimeOffset.Now, id, false, data);

    private static void ValidateDeviceId(int deviceId)
    {
        if (deviceId is < 1 or > 255)
        {
            throw new ArgumentOutOfRangeException(
                nameof(deviceId),
                "TOF8 设备号必须在 1～255 之间。");
        }
    }
}
