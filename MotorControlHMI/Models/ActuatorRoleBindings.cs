namespace MotorControlHMI.Models;

internal static class ActuatorRoleBindings
{
    public const int RightConveyorRole = 1;
    public const int MovingArmRole = 2;
    public const int LeftConveyorRole = 3;
    public const int RotatingArmRole = 4;
    public const int GripperRole = 5;
    public const int RoleCount = 5;

    public static readonly string[] RoleNames =
    [
        "右传送带",
        "移动机械臂",
        "左传送带",
        "旋转机械臂",
        "钩爪"
    ];

    public static Dictionary<int, string> CreateDefaultSerialNumbers()
    {
        return new Dictionary<int, string>
        {
            [RightConveyorRole] = "17050407F5AE00",
            [MovingArmRole] = "18031C07E3FD00",
            [LeftConveyorRole] = "17050A0752B800",
            [RotatingArmRole] = "17061E0791FC00",
            [GripperRole] = "17061D07EEF900"
        };
    }

    public static IReadOnlyDictionary<int, byte[]> ResolveAssignments(
        IReadOnlyList<byte[]> detectedSerialNumbers,
        IReadOnlyDictionary<int, string> serialNumberByRole)
    {
        var detectedBySerialNumber = detectedSerialNumbers
            .Where(serialNumber => serialNumber.Length == 7)
            .GroupBy(
                Convert.ToHexString,
                StringComparer.OrdinalIgnoreCase)
            .ToDictionary(
                group => group.Key,
                group => group.First(),
                StringComparer.OrdinalIgnoreCase);
        var assignments = new Dictionary<int, byte[]>();
        var usedSerialNumbers = new HashSet<string>(
            StringComparer.OrdinalIgnoreCase);
        for (var role = 1; role <= RoleCount; role++)
        {
            if (!serialNumberByRole.TryGetValue(role, out var serialText) ||
                !TryParseSerialNumber(serialText, out var serialNumber))
            {
                continue;
            }

            var serialHex = Convert.ToHexString(serialNumber);
            if (!detectedBySerialNumber.TryGetValue(
                    serialHex,
                    out var detectedSerialNumber) ||
                !usedSerialNumbers.Add(serialHex))
            {
                continue;
            }

            assignments[role] = detectedSerialNumber;
        }

        return assignments;
    }

    public static bool TryParseSerialNumber(
        string? serialText,
        out byte[] serialNumber)
    {
        serialNumber = [];
        var normalized = new string(
            (serialText ?? string.Empty)
                .Where(Uri.IsHexDigit)
                .ToArray());
        if (normalized.Length != 14)
        {
            return false;
        }

        try
        {
            serialNumber = Convert.FromHexString(normalized);
            return serialNumber.Length == 7;
        }
        catch (FormatException)
        {
            return false;
        }
    }

}
