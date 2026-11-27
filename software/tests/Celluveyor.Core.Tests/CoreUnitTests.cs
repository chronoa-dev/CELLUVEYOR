using System.Text;
using Celluveyor.Core.Models;
using Celluveyor.Core.Pathfinding;
using Celluveyor.Core.Protocol;
using Celluveyor.Core.Services;
using Xunit;

namespace Celluveyor.Core.Tests;

public sealed class CoreUnitTests
{
    [Fact]
    public void Crc8Smbus_StandardCheckVector_Matches0xF4()
    {
        byte[] data = Encoding.ASCII.GetBytes("123456789");
        Assert.Equal(0xF4, UartFrameCodec.ComputeCrc8(data));
    }

    [Fact]
    public void UartFrameCodec_MatchesCrossLanguageGoldenFrameAndRejectsCorruption()
    {
        // Identical golden test vector verified in firmware/tests/test_main.c
        var command = new ConveyorCommand
        {
            State             = SystemState.Running,
            Mode              = OperatingMode.Auto,
            AngleOrSetpoint   = -45,
            PosXOrTestControl = 2,
            PosY              = 4,
            Path              = [1, 4, 7, 9],
            Reserved          = 0
        };

        byte[] wire = UartFrameCodec.Encode(command);

        Assert.Equal(UartFrameCodec.FrameSize, wire.Length);
        Assert.Equal(0xAA, wire[0]);
        Assert.Equal(0x55, wire[1]);
        Assert.Equal(0xD3, wire[4]); // -45 LE low byte
        Assert.Equal(0xFF, wire[5]); // -45 LE high byte

        Assert.True(UartFrameCodec.TryDecode(wire, out var decoded));
        Assert.NotNull(decoded);
        Assert.Equal(command.State, decoded!.State);
        Assert.Equal(command.Mode, decoded.Mode);
        Assert.Equal(command.AngleOrSetpoint, decoded.AngleOrSetpoint);
        Assert.Equal(command.PosXOrTestControl, decoded.PosXOrTestControl);
        Assert.Equal(command.PosY, decoded.PosY);
        Assert.Equal(command.Path, decoded.Path);

        // Single-bit flip must fail CRC verification
        wire[7] ^= 0x04;
        Assert.False(UartFrameCodec.TryDecode(wire, out _));
    }

    [Fact]
    public void HexGridPathPlanner_AllPairsHaveDiameterAtMostFourWaypoints()
    {
        var planner = new HexGridPathPlanner();

        for (int src = 1; src <= HexGridPathPlanner.CellCount; src++)
        {
            for (int dst = 1; dst <= HexGridPathPlanner.CellCount; dst++)
            {
                var path = planner.FindShortestPath(src, dst);
                Assert.Equal(src, path[0]);
                Assert.Equal(dst, path[^1]);
                Assert.InRange(path.Count, 1, ConveyorCommand.MaxPathLength);
            }
        }
    }

    [Theory]
    [InlineData(0, 0)]
    [InlineData(45, 45)]
    [InlineData(-45, -45)]
    [InlineData(120, -60)]  // Fixed quadrant II reflection bug (legacy gave +60)
    [InlineData(-120, 60)]
    [InlineData(180, 0)]
    public void NormalizeBoxAngle_MapsAllQuadrantsConsistently(double rawDeg, int expectedDeg)
    {
        Assert.Equal(expectedDeg, HexGridPathPlanner.NormalizeBoxAngle(rawDeg));
    }

    [Fact]
    public void AutoSortingEngine_CountsStrictlyOnArrivalAndSupportsRepeatedCategories()
    {
        var planner = new HexGridPathPlanner();
        var config  = new CelluveyorAppConfig();
        var engine  = new AutoSortingEngine(planner, config.SortingRules);

        // 1. Package 1 (Type 1) placed on input cell [1] -> routes to [9]
        var dispatch1 = engine.Step(new VisionObservation(1, 10, 100, 373, 1, "Type 1"));
        Assert.True(dispatch1.ShouldDispatchPath);
        Assert.Equal(9, dispatch1.ActiveDestinationCellId);
        Assert.Equal(0, engine.GetSortedCount("Type 1"));

        // 2. Package 1 still sitting at cell [1] or mid-transit at [4] must NOT increment count prematurely!
        var stillAtSource = engine.Step(new VisionObservation(1, 10, 100, 373, 1, "Type 1"));
        Assert.False(stillAtSource.PackageArrived);
        Assert.Equal(0, engine.GetSortedCount("Type 1"));

        var midTransit = engine.Step(new VisionObservation(4, 10, 149, 283, 1, null));
        Assert.False(midTransit.PackageArrived);
        Assert.Equal(0, engine.GetSortedCount("Type 1"));

        // 3. Package 1 reaches destination cell [9] -> increments Type 1 count and resets to WaitingForPackage
        var arrived1 = engine.Step(new VisionObservation(9, 12, 150, 111, 1, null));
        Assert.True(arrived1.PackageArrived);
        Assert.Equal(AutoSortingPhase.WaitingForPackage, arrived1.Phase);
        Assert.Equal(1, engine.GetSortedCount("Type 1"));

        // 4. Second Type 1 package arrives at input cell [2] -> must dispatch cleanly (no stuck flag!)
        var dispatch2 = engine.Step(new VisionObservation(2, -5, 198, 373, 1, "Type 1"));
        Assert.True(dispatch2.ShouldDispatchPath);
        Assert.Equal(9, dispatch2.ActiveDestinationCellId);

        var arrived2 = engine.Step(new VisionObservation(9, 0, 150, 111, 1, null));
        Assert.True(arrived2.PackageArrived);
        Assert.Equal(2, engine.GetSortedCount("Type 1"));
        Assert.Equal(2, engine.TotalSortedCount);
    }
}
