namespace MotorControlHMI.Models;

internal static class GripperMotion
{
    public const double CountsPerMillimeter = 100.0;
    public const double PartialRetractTravelMillimeters = 40.0;

    public static bool CanAdvanceToNextState(
        bool targetReached,
        bool selfMoved,
        bool allowPhysicalStop)
    {
        return targetReached || (allowPhysicalStop && selfMoved);
    }

    public static int TargetPositionUnits(double distanceMillimeters)
    {
        return checked((int)Math.Round(
            Math.Abs(distanceMillimeters) * CountsPerMillimeter,
            MidpointRounding.AwayFromZero));
    }
}
