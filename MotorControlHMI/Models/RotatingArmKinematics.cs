namespace MotorControlHMI.Models;

internal static class RotatingArmKinematics
{
    public const double WheelDiameterMillimeters = 225.0;
    public const double ProtocolCountsPerMillimeter = 10.0;
    public const double GearRatio = 35.0;
    // Measured after device initialization at the negative mechanical limit.
    public const double InitialLimitToForwardPickupAngleDegrees = 115.0;
    public const double InitialLimitToReversePickupAngleDegrees =
        InitialLimitToForwardPickupAngleDegrees + 180.0;

    public static double MotorCountsPerTurn =>
        Math.PI *
        WheelDiameterMillimeters *
        ProtocolCountsPerMillimeter;

    public static double OutputCountsPerTurn =>
        MotorCountsPerTurn * GearRatio;

    public static double OutputAngleToMotorAngle(double outputAngleDegrees)
    {
        if (!double.IsFinite(outputAngleDegrees))
        {
            throw new ArgumentOutOfRangeException(
                nameof(outputAngleDegrees),
                "输出端角度必须是有限数值。");
        }

        return outputAngleDegrees * GearRatio;
    }

    public static double MotorAngleToOutputAngle(double motorAngleDegrees)
    {
        if (!double.IsFinite(motorAngleDegrees))
        {
            throw new ArgumentOutOfRangeException(
                nameof(motorAngleDegrees),
                "电机侧角度必须是有限数值。");
        }

        return motorAngleDegrees / GearRatio;
    }

    public static int OutputAngleToCounts(double outputAngleDegrees)
    {
        var raw = OutputCountsPerTurn * outputAngleDegrees / 360.0;
        if (!double.IsFinite(raw) ||
            raw < int.MinValue ||
            raw > int.MaxValue)
        {
            throw new OverflowException("角度换算后的位置超出协议 s32 范围。");
        }

        return checked((int)Math.Round(
            raw,
            MidpointRounding.AwayFromZero));
    }

    public static double CountsToOutputAngle(int counts)
    {
        return counts * 360.0 / OutputCountsPerTurn;
    }
}
