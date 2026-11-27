namespace Celluveyor.Core.Models;

/// <summary>High-level conveyor execution state synchronized with the STM32 Master.</summary>
public enum SystemState : byte
{
    Stopped = 0,
    Running = 1
}

/// <summary>Conveyor operating mode selected on the HMI.</summary>
public enum OperatingMode : byte
{
    None   = 0,
    Auto   = 1,
    Manual = 2,
    Test   = 3
}

/// <summary>Diagnostic control sub-mode used exclusively in <see cref="OperatingMode.Test"/>.</summary>
public enum TestControlMode : short
{
    None     = 0,
    Position = 1,
    Velocity = 2
}

/// <summary>Logical double-width coordinate of a hexagonal conveyor cell.</summary>
public readonly record struct GridCoordinate(short X, short Y)
{
    public static readonly GridCoordinate Invalid = new(-1, -1);
}

/// <summary>Pixel coordinate representing a calibrated cell center in the cropped camera view.</summary>
public readonly record struct PixelPoint(int X, int Y);

/// <summary>Result of overhead computer-vision box localization and QR decoding.</summary>
public readonly record struct VisionObservation(
    int DetectedCellId,
    int BoxAngleDegrees,
    int CenterX,
    int CenterY,
    int BoxCount,
    string? QrPayload);

/// <summary>Binary command structure serialized into a 16-byte UART frame for the STM32 Master.</summary>
public sealed record ConveyorCommand
{
    public const int MaxPathLength = 4;
    public const sbyte InvalidCellSlot = -1;

    public SystemState State { get; init; } = SystemState.Stopped;
    public OperatingMode Mode { get; init; } = OperatingMode.None;
    public short AngleOrSetpoint { get; init; }
    public short PosXOrTestControl { get; init; }
    public short PosY { get; init; }
    public sbyte[] Path { get; init; } = { InvalidCellSlot, InvalidCellSlot, InvalidCellSlot, InvalidCellSlot };
    public byte Reserved { get; init; }

    public static sbyte[] FromCellPath(IReadOnlyList<int>? oneBasedCellIds)
    {
        var slots = new sbyte[MaxPathLength] { InvalidCellSlot, InvalidCellSlot, InvalidCellSlot, InvalidCellSlot };
        if (oneBasedCellIds is null)
        {
            return slots;
        }

        var count = Math.Min(oneBasedCellIds.Count, MaxPathLength);
        for (int i = 0; i < count; i++)
        {
            slots[i] = checked((sbyte)oneBasedCellIds[i]);
        }

        return slots;
    }
}

/// <summary>Configurable sorting rule mapping a QR code label to a 1-based destination cell ID.</summary>
public sealed class SortingRuleConfig
{
    public string CategoryName { get; set; } = string.Empty;
    public string QrMatchText { get; set; } = string.Empty;
    public int DestinationCellId { get; set; }
}

/// <summary>Externalized application configuration (camera calibration, cell centers, sorting rules).</summary>
public sealed class CelluveyorAppConfig
{
    public string ReportTitle { get; set; } = "CELLUVEYOR - Omnidirectional Sorting System Production Log";
    public string LogDirectory { get; set; } = "logs";
    public int LogIntervalMs { get; set; } = 5000;
    public int DefaultBaudRate { get; set; } = 115200;
    public int CameraIndex { get; set; } = 0;
    public int ResolutionIndex { get; set; } = 1;
    public int CropX { get; set; } = 576;
    public int CropY { get; set; } = 139;
    public int CropWidth { get; set; } = 720;
    public int CropHeight { get; set; } = 862;
    public int CellMatchRadiusPx { get; set; } = 25;
    public int MaxTestVelocityRpm { get; set; } = 170;

    public List<PixelPoint> CellCentersPx { get; set; } =
    [
        new(100, 373), new(198, 373), new(303, 373),
        new(149, 283), new(254, 283),
        new(99, 196),  new(204, 196), new(309, 196),
        new(150, 111), new(250, 111)
    ];

    public List<SortingRuleConfig> SortingRules { get; set; } =
    [
        new() { CategoryName = "Type 1", QrMatchText = "Type 1", DestinationCellId = 9 },
        new() { CategoryName = "Type 2", QrMatchText = "Type 2", DestinationCellId = 8 },
        new() { CategoryName = "Type 3", QrMatchText = "Type 3", DestinationCellId = 6 }
    ];
}
