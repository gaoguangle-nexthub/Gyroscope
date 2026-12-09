namespace MotorControlHMI.Models;

internal static class QuickTaskPickupPosition
{
    public static bool TryGetDeliveryTarget(
        int? pickupEncoderPosition,
        out int targetPosition)
    {
        if (pickupEncoderPosition is not int recordedPosition)
        {
            targetPosition = 0;
            return false;
        }

        targetPosition = recordedPosition;
        return true;
    }
}
