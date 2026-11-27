using Celluveyor.Core.Models;

namespace Celluveyor.Core.Pathfinding;

/// <summary>
/// Represents the 10-cell hexagonal conveyor topology and computes shortest cell-to-cell paths via Dijkstra.
/// All public cell IDs are 1-based [1..10] matching physical CAN node IDs.
/// </summary>
public sealed class HexGridPathPlanner
{
    public const int CellCount = 10;

    private static readonly GridCoordinate[] CoordinatesByCellId =
    [
        GridCoordinate.Invalid, // 0: no box
        new(0, 0), // [1]
        new(0, 2), // [2]
        new(0, 4), // [3]
        new(1, 1), // [4]
        new(1, 3), // [5]
        new(2, 0), // [6]
        new(2, 2), // [7]
        new(2, 4), // [8]
        new(3, 1), // [9]
        new(3, 3)  // [10]
    ];

    private static readonly int[,] AdjacencyMatrix =
    {
        { 0, 1, 0, 1, 0, 0, 0, 0, 0, 0 }, // [1]
        { 1, 0, 1, 1, 1, 0, 0, 0, 0, 0 }, // [2]
        { 0, 1, 0, 0, 1, 0, 0, 0, 0, 0 }, // [3]
        { 1, 1, 0, 0, 1, 1, 1, 0, 0, 0 }, // [4]
        { 0, 1, 1, 1, 0, 0, 1, 1, 0, 0 }, // [5]
        { 0, 0, 0, 1, 0, 0, 1, 0, 1, 0 }, // [6]
        { 0, 0, 0, 1, 1, 1, 0, 1, 1, 1 }, // [7]
        { 0, 0, 0, 0, 1, 0, 1, 0, 0, 1 }, // [8]
        { 0, 0, 0, 0, 0, 1, 1, 0, 0, 1 }, // [9]
        { 0, 0, 0, 0, 0, 0, 1, 1, 1, 0 }  // [10]
    };

    /// <summary>Returns the double-width grid coordinate for a 1-based cell ID [0..10].</summary>
    public GridCoordinate GetCoordinate(int cellId)
    {
        if (cellId < 1 || cellId > CellCount)
        {
            return GridCoordinate.Invalid;
        }
        return CoordinatesByCellId[cellId];
    }

    /// <summary>
    /// Computes the shortest path (inclusive of source and destination) as 1-based cell IDs [1..10].
    /// </summary>
    public IReadOnlyList<int> FindShortestPath(int sourceCellId, int destinationCellId)
    {
        if (sourceCellId < 1 || sourceCellId > CellCount)
        {
            throw new ArgumentOutOfRangeException(nameof(sourceCellId), "Cell ID must be in [1..10].");
        }
        if (destinationCellId < 1 || destinationCellId > CellCount)
        {
            throw new ArgumentOutOfRangeException(nameof(destinationCellId), "Cell ID must be in [1..10].");
        }

        int src = sourceCellId - 1;
        int dst = destinationCellId - 1;

        var dist = new int[CellCount];
        var visited = new bool[CellCount];
        var prev = new int[CellCount];

        for (int i = 0; i < CellCount; i++)
        {
            dist[i] = int.MaxValue;
            prev[i] = -1;
        }

        dist[src] = 0;

        for (int step = 0; step < CellCount; step++)
        {
            int u = -1;
            int best = int.MaxValue;
            for (int v = 0; v < CellCount; v++)
            {
                if (!visited[v] && dist[v] < best)
                {
                    best = dist[v];
                    u = v;
                }
            }

            if (u == -1 || u == dst)
            {
                break;
            }

            visited[u] = true;

            for (int v = 0; v < CellCount; v++)
            {
                int weight = AdjacencyMatrix[u, v];
                if (!visited[v] && weight > 0 && dist[u] != int.MaxValue && dist[u] + weight < dist[v])
                {
                    dist[v] = dist[u] + weight;
                    prev[v] = u;
                }
            }
        }

        var path = new List<int>();
        for (int cur = dst; cur != -1; cur = prev[cur])
        {
            path.Add(cur + 1);
        }

        path.Reverse();
        return path;
    }

    /// <summary>Normalizes raw line orientation angle from [-180, 180] into [-90, 90] without quadrant reflection bugs.</summary>
    public static int NormalizeBoxAngle(double rawAngleDegrees)
    {
        int angle = (int)Math.Round(rawAngleDegrees);
        while (angle > 90)
        {
            angle -= 180;
        }
        while (angle < -90)
        {
            angle += 180;
        }
        return angle;
    }
}
