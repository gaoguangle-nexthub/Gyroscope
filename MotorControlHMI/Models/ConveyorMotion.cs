namespace MotorControlHMI.Models;

internal static class ConveyorMotion
{
    public static int RelativeTargetCounts(
        int interfaceDirection,
        double distanceMillimeters,
        double countsPerMillimeter)
    {
        if (interfaceDirection == 0)
        {
            throw new ArgumentOutOfRangeException(
                nameof(interfaceDirection));
        }

        if (!double.IsFinite(distanceMillimeters) ||
            distanceMillimeters <= 0 ||
            !double.IsFinite(countsPerMillimeter) ||
            countsPerMillimeter <= 0)
        {
            throw new ArgumentOutOfRangeException(
                nameof(distanceMillimeters));
        }

        return checked((int)Math.Round(
            Math.Sign(interfaceDirection) *
            distanceMillimeters *
            countsPerMillimeter,
            MidpointRounding.AwayFromZero));
    }

    public static double TofStopLeadMillimeters(
        double speedMillimetersPerSecond,
        double accelerationMillimetersPerSecond2)
    {
        var speed = Math.Max(1.0, speedMillimetersPerSecond);
        var acceleration = Math.Max(
            1.0,
            accelerationMillimetersPerSecond2);
        var brakingDistance = speed * speed / (2.0 * acceleration);
        const double communicationMarginSeconds = 0.25;
        return brakingDistance +
               (speed * communicationMarginSeconds) +
               1.0;
    }
}
