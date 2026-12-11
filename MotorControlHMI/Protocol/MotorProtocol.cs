using System.Buffers.Binary;
using System.Globalization;
using MotorControlHMI.Models;

namespace MotorControlHMI.Protocol;

internal static class MotorProtocol
{
    public const uint QueryPositionId = 0x0408;
    public const uint QueryResponseId = 0x0409;
    public const uint ReleaseOrEnableId = 0x0413;
    public const uint SetAccelerationId = 0x0414;
    public const uint SetSpeedId = 0x0415;
    public const uint SetTargetPositionId = 0x0416;
    public const uint SetSlaveAccelerationId = 0x0417;
    public const uint SetSlaveSpeedId = 0x0418;
    public const uint SetSlaveTargetPositionId = 0x0419;
    public const uint AckId = 0x041A;
    public const uint InitializeMotorId = 0x0316;
    public const uint QuerySnId = 0x060D;
    public const uint SnResponseId = 0x0312;
    public const uint BindDeviceId = 0x0313;
    public const uint TorqueFeedbackBaseId = 0x0440;

    public const byte QueryPositionCommand = 0x08;
    public const byte EnableCommand = 0x5A;
    public const byte ReleaseCommand = 0x4A;
    public const byte DefaultTorqueGainByte = 0xCF;

    public const byte RelativeTarget = 0x00;
    public const byte AbsoluteTarget = 0x05;
    public const byte HomeTarget = 0x0A;
    public const byte PresetCurrentPosition = 0x0B;
    public const ushort MotionCompleteNotice = 0x1234;
    public const ushort CommunicationInterruptedError = 0x0108;

    private static readonly IReadOnlyDictionary<ushort, string> ErrorDescriptions =
        new Dictionary<ushort, string>
        {
            [0x0102] = "任务未完成，未达到目标点",
            [0x0104] = "堵转",
            [0x0105] = "超温",
            [0x0107] = "欠压",
            [CommunicationInterruptedError] = "电机与主控通信中断"
        };

    public static CanFrame BuildPositionQuery(int deviceId)
    {
        ValidateDeviceId(deviceId);
        return NewFrame(QueryPositionId, [checked((byte)deviceId), QueryPositionCommand]);
    }

    public static CanFrame BuildTargetPosition(
        int target,
        int deviceId,
        byte targetType,
        ByteOrderMode byteOrder)
    {
        ValidateDeviceId(deviceId);
        var data = new byte[6];
        WriteInt32(data.AsSpan(0, 4), target, byteOrder);
        data[4] = checked((byte)deviceId);
        data[5] = targetType;
        return NewFrame(SetTargetPositionId, data);
    }

    public static CanFrame BuildSlaveTargetPosition(
        int target,
        int deviceId,
        ByteOrderMode byteOrder)
    {
        ValidateDeviceId(deviceId);
        var data = new byte[5];
        WriteInt32(data.AsSpan(0, 4), target, byteOrder);
        data[4] = checked((byte)deviceId);
        return NewFrame(SetSlaveTargetPositionId, data);
    }

    public static int MetersToTenthsMillimeters(double meters)
    {
        var tenths = Math.Round(
            meters * 10000.0,
            MidpointRounding.AwayFromZero);
        if (!double.IsFinite(tenths) ||
            tenths < int.MinValue ||
            tenths > int.MaxValue)
        {
            throw new ArgumentOutOfRangeException(
                nameof(meters),
                "距离换算后的协议值超出 s32 范围。");
        }

        return checked((int)tenths);
    }

    public static CanFrame BuildSpeed(uint speed, int deviceId, ByteOrderMode byteOrder)
    {
        ValidateDeviceId(deviceId);
        var data = new byte[5];
        WriteUInt32(data.AsSpan(0, 4), speed, byteOrder);
        data[4] = checked((byte)deviceId);
        return NewFrame(SetSpeedId, data);
    }

    public static CanFrame BuildSlaveSpeed(
        uint speed,
        int deviceId,
        ByteOrderMode byteOrder)
    {
        ValidateDeviceId(deviceId);
        var data = new byte[5];
        WriteUInt32(data.AsSpan(0, 4), speed, byteOrder);
        data[4] = checked((byte)deviceId);
        return NewFrame(SetSlaveSpeedId, data);
    }

    public static CanFrame BuildAcceleration(
        uint acceleration,
        int deviceId,
        ByteOrderMode byteOrder)
    {
        ValidateDeviceId(deviceId);
        var data = new byte[5];
        WriteUInt32(data.AsSpan(0, 4), acceleration, byteOrder);
        data[4] = checked((byte)deviceId);
        return NewFrame(SetAccelerationId, data);
    }

    public static CanFrame BuildSlaveAcceleration(
        uint acceleration,
        int deviceId,
        ByteOrderMode byteOrder)
    {
        ValidateDeviceId(deviceId);
        var data = new byte[5];
        WriteUInt32(data.AsSpan(0, 4), acceleration, byteOrder);
        data[4] = checked((byte)deviceId);
        return NewFrame(SetSlaveAccelerationId, data);
    }

    public static CanFrame BuildEnable(int deviceId, bool enable)
    {
        ValidateDeviceId(deviceId);
        return NewFrame(
            ReleaseOrEnableId,
            [
                enable ? EnableCommand : ReleaseCommand,
                0,
                0,
                0,
                checked((byte)deviceId)
            ]);
    }

    public static CanFrame BuildMotorInitialization(ReadOnlySpan<byte> data)
    {
        if (data.Length != 8)
        {
            throw new ArgumentException(
                "电机初始化帧必须是 8 字节。",
                nameof(data));
        }

        return NewFrame(InitializeMotorId, data.ToArray());
    }

    public static CanFrame BuildTorqueConfiguration(
        int deviceId,
        int torqueLevel,
        int motorNumber = 1,
        bool directionBit = true)
    {
        ValidateDeviceId(deviceId);
        if (torqueLevel is < MotorTorqueLimits.MinimumLevel or
            > MotorTorqueLimits.MaximumLevel)
        {
            throw new ArgumentOutOfRangeException(
                nameof(torqueLevel),
                $"力矩上限必须在 {MotorTorqueLimits.MinimumLevel}～" +
                $"{MotorTorqueLimits.MaximumLevel} 之间。");
        }

        if (motorNumber is < 0 or > 15)
        {
            throw new ArgumentOutOfRangeException(
                nameof(motorNumber),
                "马达号必须在 0～15 之间。");
        }

        var currentByte = checked((byte)((torqueLevel << 4) | torqueLevel));
        return NewFrame(
            InitializeMotorId,
            [
                0xB4,
                0xCF,
                DefaultTorqueGainByte,
                currentByte,
                0x00,
                0x5F,
                checked((byte)((directionBit ? 0x80 : 0x00) | motorNumber)),
                checked((byte)deviceId)
            ]);
    }

    public static CanFrame BuildSnQuery()
    {
        return NewFrame(QuerySnId, [0x07]);
    }

    public static CanFrame BuildBindDevice(ReadOnlySpan<byte> sn, int deviceId)
    {
        if (sn.Length != 7)
        {
            throw new ArgumentException("SN 必须是 7 字节。", nameof(sn));
        }

        ValidateDeviceId(deviceId);
        var data = new byte[8];
        sn.CopyTo(data);
        data[7] = checked((byte)deviceId);
        return NewFrame(BindDeviceId, data);
    }

    public static CanFrame BuildWheelDiameter(
        int deviceId,
        ushort wheelHundredthsMm)
    {
        ValidateDeviceId(deviceId);
        var data = new byte[4];
        data[0] = checked((byte)deviceId);
        data[1] = 0x24;
        BinaryPrimitives.WriteUInt16LittleEndian(data.AsSpan(2, 2), wheelHundredthsMm);
        return NewFrame(QueryPositionId, data);
    }

    public static bool TryDecodePosition(
        CanFrame frame,
        MotorProfile profile,
        out MotorSample sample,
        out string reason)
    {
        sample = default!;
        reason = string.Empty;

        if (frame.IsExtended)
        {
            reason = "位置应答必须是标准帧";
            return false;
        }

        if (frame.Id != QueryResponseId)
        {
            reason = $"不是 0x{QueryResponseId:X3} 位置应答";
            return false;
        }

        if (profile.QueryDeviceId is < 0 or > 255)
        {
            reason = "尚未设置查询设备号";
            return false;
        }

        if (!TryResolvePositionLayout(
                frame.Data,
                profile,
                out var offset,
                out var resolvedLayout,
                out reason))
        {
            return false;
        }

        var position = ReadInt32(frame.Data.AsSpan(offset, 4), profile.ByteOrder);
        var angle = profile.CountsPerTurn == 0
            ? double.NaN
            : (position * 360.0) / profile.CountsPerTurn;

        sample = new MotorSample(
            frame.ReceivedAt,
            position,
            NormalizeAngle(angle),
            angle,
            frame.Id,
            resolvedLayout);
        return true;
    }

    public static bool TryDecodeAck(CanFrame frame, out AckInfo ack)
    {
        ack = default!;
        if (frame.IsExtended ||
            frame.Id != AckId ||
            frame.Data.Length < 2 ||
            frame.Data.Length > 3)
        {
            return false;
        }

        ack = new AckInfo(
            BinaryPrimitives.ReadUInt16LittleEndian(frame.Data.AsSpan(0, 2)),
            BinaryPrimitives.ReadUInt16BigEndian(frame.Data.AsSpan(0, 2)),
            frame.Data.Length >= 3 ? frame.Data[2] : null,
            frame.Data);
        return true;
    }

    public static bool TryDecodeMotorError(CanFrame frame, out ushort code, out string description)
    {
        code = 0;
        description = string.Empty;
        if (frame.IsExtended ||
            frame.Id is < 0x0100 or > 0x017F ||
            frame.Data.Length != 2)
        {
            return false;
        }

        var little = BinaryPrimitives.ReadUInt16LittleEndian(frame.Data);
        var big = BinaryPrimitives.ReadUInt16BigEndian(frame.Data);
        if (ErrorDescriptions.TryGetValue(little, out var littleDescription))
        {
            code = little;
            description = littleDescription;
            return true;
        }

        if (ErrorDescriptions.TryGetValue(big, out var bigDescription))
        {
            code = big;
            description = bigDescription;
            return true;
        }

        code = little;
        description = "未知错误码";
        return true;
    }

    public static bool TryDecodeMotionError(
        CanFrame frame,
        int deviceId,
        out ushort code,
        out string description)
    {
        code = 0;
        description = string.Empty;
        if (deviceId is < 0 or > 255 ||
            frame.Id != checked(0x0100u + (uint)deviceId) ||
            !TryDecodeMotorError(frame, out code, out description))
        {
            return false;
        }

        return code != MotionCompleteNotice;
    }

    public static bool TryDecodeTorqueFeedback(
        CanFrame frame,
        int deviceId,
        ByteOrderMode byteOrder,
        out short torqueValue)
    {
        torqueValue = 0;
        if (frame.IsExtended ||
            deviceId is < 0 or > 255 ||
            frame.Id != checked(TorqueFeedbackBaseId + (uint)deviceId) ||
            frame.Data.Length < 4)
        {
            return false;
        }

        torqueValue = byteOrder == ByteOrderMode.LittleEndian
            ? BinaryPrimitives.ReadInt16LittleEndian(frame.Data.AsSpan(2, 2))
            : BinaryPrimitives.ReadInt16BigEndian(frame.Data.AsSpan(2, 2));
        return true;
    }

    public static bool TryDetectDeviceId(CanFrame frame, out int deviceId)
    {
        deviceId = -1;
        if (frame.IsExtended)
        {
            return false;
        }

        if (frame.Id is >= 0x0380 and < 0x0400)
        {
            deviceId = checked((int)(frame.Id - 0x0380));
            return deviceId > 0;
        }

        if (frame.Id is >= 0x0420 and < 0x0440)
        {
            deviceId = checked((int)(frame.Id - 0x0420));
            return deviceId > 0;
        }

        if (frame.Id is >= 0x0441 and <= 0x047F && frame.Data.Length != 4)
        {
            deviceId = checked((int)(frame.Id - 0x0380));
            return deviceId > 0;
        }

        if (TryDecodeAck(frame, out var ack) && ack.DeviceId is > 0)
        {
            deviceId = ack.DeviceId.Value;
            return true;
        }

        return false;
    }

    public static double NormalizeAngle(double angle)
    {
        if (!double.IsFinite(angle))
        {
            return double.NaN;
        }

        var normalized = angle % 360.0;
        if (normalized < 0)
        {
            normalized += 360.0;
        }

        if (normalized >= 360.0)
        {
            normalized = 0.0;
        }

        return normalized;
    }

    public static string FormatSlcanFrame(CanFrame frame)
    {
        if (frame.IsExtended)
        {
            return $"T{frame.Id:X8}{frame.Data.Length:X1}{Convert.ToHexString(frame.Data)}\r";
        }

        return $"t{frame.Id:X3}{frame.Data.Length:X1}{Convert.ToHexString(frame.Data)}\r";
    }

    public static bool TryParseSlcanFrame(
        string line,
        DateTimeOffset receivedAt,
        out CanFrame frame)
    {
        frame = default!;
        var text = line.Trim('\0', ' ', '\r', '\n');
        if (text.Length < 5 || (text[0] != 't' && text[0] != 'T'))
        {
            return false;
        }

        var isExtended = text[0] == 'T';
        var idLength = isExtended ? 8 : 3;
        var lengthIndex = 1 + idLength;
        if (text.Length <= lengthIndex ||
            !uint.TryParse(
                text.AsSpan(1, idLength),
                NumberStyles.HexNumber,
                CultureInfo.InvariantCulture,
                out var id) ||
            !byte.TryParse(
                text.AsSpan(lengthIndex, 1),
                NumberStyles.HexNumber,
                CultureInfo.InvariantCulture,
                out var dataLength) ||
            dataLength > 8)
        {
            return false;
        }

        var dataOffset = lengthIndex + 1;
        if (text.Length != dataOffset + (dataLength * 2))
        {
            return false;
        }

        var data = new byte[dataLength];
        for (var index = 0; index < dataLength; index++)
        {
            if (!byte.TryParse(
                    text.AsSpan(dataOffset + (index * 2), 2),
                    NumberStyles.HexNumber,
                    CultureInfo.InvariantCulture,
                    out data[index]))
            {
                return false;
            }
        }

        frame = new CanFrame(receivedAt, id, isExtended, data);
        return true;
    }

    public static void WriteInt32(Span<byte> destination, int value, ByteOrderMode byteOrder)
    {
        if (byteOrder == ByteOrderMode.LittleEndian)
        {
            BinaryPrimitives.WriteInt32LittleEndian(destination, value);
        }
        else
        {
            BinaryPrimitives.WriteInt32BigEndian(destination, value);
        }
    }

    public static void WriteUInt32(Span<byte> destination, uint value, ByteOrderMode byteOrder)
    {
        if (byteOrder == ByteOrderMode.LittleEndian)
        {
            BinaryPrimitives.WriteUInt32LittleEndian(destination, value);
        }
        else
        {
            BinaryPrimitives.WriteUInt32BigEndian(destination, value);
        }
    }

    public static int ReadInt32(ReadOnlySpan<byte> source, ByteOrderMode byteOrder)
    {
        return byteOrder == ByteOrderMode.LittleEndian
            ? BinaryPrimitives.ReadInt32LittleEndian(source)
            : BinaryPrimitives.ReadInt32BigEndian(source);
    }

    public static uint ReadUInt32(ReadOnlySpan<byte> source, ByteOrderMode byteOrder)
    {
        return byteOrder == ByteOrderMode.LittleEndian
            ? BinaryPrimitives.ReadUInt32LittleEndian(source)
            : BinaryPrimitives.ReadUInt32BigEndian(source);
    }

    private static bool TryResolvePositionLayout(
        byte[] data,
        MotorProfile profile,
        out int offset,
        out PositionResponseLayout resolvedLayout,
        out string reason)
    {
        offset = 0;
        resolvedLayout = profile.PositionLayout;
        reason = string.Empty;

        if (profile.PositionLayout == PositionResponseLayout.ValueAtStart)
        {
            if (data.Length < 4)
            {
                reason = $"位置应答 DLC={data.Length}，至少需要 4 字节";
                return false;
            }

            return true;
        }

        if (profile.PositionLayout == PositionResponseLayout.CommandDeviceValue)
        {
            if (data.Length < 6)
            {
                reason = $"位置应答 DLC={data.Length}，命令+设备+数值布局需要 6 字节";
                return false;
            }

            offset = 2;
            return true;
        }

        if (profile.PositionLayout == PositionResponseLayout.DeviceCommandValue)
        {
            if (data.Length < 6)
            {
                reason = $"位置应答 DLC={data.Length}，设备+命令+数值布局需要 6 字节";
                return false;
            }

            offset = 2;
            return true;
        }

        // Auto mode intentionally requires a recognizable suffix or a
        // compact 4-byte response. This avoids treating protocol headers as
        // a huge signed position when the vendor response is still unknown.
        var device = checked((byte)profile.QueryDeviceId);
        if (data.Length == 4)
        {
            resolvedLayout = PositionResponseLayout.ValueAtStart;
            return true;
        }

        if (data.Length >= 6)
        {
            if ((data[0] == QueryPositionCommand && data[1] == device) ||
                (data[0] == device && data[1] == QueryPositionCommand))
            {
                offset = 2;
                resolvedLayout = data[0] == QueryPositionCommand
                    ? PositionResponseLayout.CommandDeviceValue
                    : PositionResponseLayout.DeviceCommandValue;
                return true;
            }
        }

        if (data.Length >= 5 && data[4] == device)
        {
            offset = 0;
            resolvedLayout = PositionResponseLayout.ValueAtStart;
            return true;
        }

        if (data.Length >= 6 &&
            data[4] == QueryPositionCommand &&
            data[5] == device)
        {
            offset = 0;
            resolvedLayout = PositionResponseLayout.ValueAtStart;
            return true;
        }

        reason =
            $"无法自动判断 DLC={data.Length} 的位置应答布局（{Convert.ToHexString(data)}），" +
            "请在设置中显式选择布局";
        return false;
    }

    private static CanFrame NewFrame(uint id, byte[] data)
    {
        return new CanFrame(DateTimeOffset.Now, id, false, data);
    }

    private static void ValidateDeviceId(int deviceId)
    {
        if (deviceId is < 0 or > 255)
        {
            throw new ArgumentOutOfRangeException(nameof(deviceId), "设备号必须在 0～255 之间。");
        }
    }
}
