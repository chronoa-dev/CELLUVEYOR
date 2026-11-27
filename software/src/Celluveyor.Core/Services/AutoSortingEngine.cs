using Celluveyor.Core.Models;
using Celluveyor.Core.Pathfinding;

namespace Celluveyor.Core.Services;

/// <summary>Execution phase of the automated QR-driven package sorting state machine.</summary>
public enum AutoSortingPhase
{
    WaitingForPackage = 0,
    RoutingPackage    = 1
}

/// <summary>Snapshot of automated sorting decision produced for a single vision tick.</summary>
public sealed record AutoSortingStepResult(
    AutoSortingPhase Phase,
    bool ShouldDispatchPath,
    IReadOnlyList<int>? DispatchedPath,
    string? ActiveCategory,
    int ActiveDestinationCellId,
    bool PackageArrived);

/// <summary>
/// Deterministic finite state machine for AUTO mode sorting.
/// Replaces the legacy Form1 loop bugs (premature destination reset, stuck flags, and missed counts).
/// </summary>
public sealed class AutoSortingEngine
{
    private static readonly int[] InputCellIds = [1, 2, 3];

    private readonly HexGridPathPlanner _planner;
    private readonly IReadOnlyList<SortingRuleConfig> _rules;
    private readonly Dictionary<string, int> _sortedCounts = new(StringComparer.OrdinalIgnoreCase);

    public AutoSortingPhase Phase { get; private set; } = AutoSortingPhase.WaitingForPackage;
    public string? ActiveCategory { get; private set; }
    public int ActiveDestinationCellId { get; private set; }
    public IReadOnlyList<int>? ActivePath { get; private set; }

    public AutoSortingEngine(HexGridPathPlanner planner, IReadOnlyList<SortingRuleConfig> rules)
    {
        _planner = planner ?? throw new ArgumentNullException(nameof(planner));
        _rules   = rules   ?? throw new ArgumentNullException(nameof(rules));

        foreach (var rule in _rules)
        {
            _sortedCounts.TryAdd(rule.CategoryName, 0);
        }
    }

    public int GetSortedCount(string categoryName) =>
        _sortedCounts.TryGetValue(categoryName, out int count) ? count : 0;

    public int TotalSortedCount => _sortedCounts.Values.Sum();

    public IReadOnlyDictionary<string, int> SortedCounts => _sortedCounts;

    public void ResetSession()
    {
        Phase                   = AutoSortingPhase.WaitingForPackage;
        ActiveCategory          = null;
        ActiveDestinationCellId = 0;
        ActivePath              = null;
    }

    /// <summary>
    /// Evaluates the latest overhead vision observation and returns the state transition
    /// (dispatching a new path or recording destination arrival).
    /// </summary>
    public AutoSortingStepResult Step(VisionObservation observation)
    {
        if (Phase == AutoSortingPhase.WaitingForPackage)
        {
            bool isAtInputZone = InputCellIds.Contains(observation.DetectedCellId);
            if (isAtInputZone && !string.IsNullOrWhiteSpace(observation.QrPayload))
            {
                var matchedRule = _rules.FirstOrDefault(r =>
                    string.Equals(r.QrMatchText, observation.QrPayload.Trim(), StringComparison.OrdinalIgnoreCase));

                if (matchedRule is not null)
                {
                    var path = _planner.FindShortestPath(observation.DetectedCellId, matchedRule.DestinationCellId);
                    Phase                   = AutoSortingPhase.RoutingPackage;
                    ActiveCategory          = matchedRule.CategoryName;
                    ActiveDestinationCellId = matchedRule.DestinationCellId;
                    ActivePath              = path;

                    return new AutoSortingStepResult(
                        Phase,
                        ShouldDispatchPath: true,
                        DispatchedPath: path,
                        ActiveCategory,
                        ActiveDestinationCellId,
                        PackageArrived: false);
                }
            }

            return new AutoSortingStepResult(Phase, false, null, null, 0, false);
        }

        // Phase == RoutingPackage: wait strictly until package reaches ActiveDestinationCellId
        if (observation.DetectedCellId == ActiveDestinationCellId && ActiveDestinationCellId > 0)
        {
            string? completedCategory = ActiveCategory;
            int completedDest = ActiveDestinationCellId;

            if (completedCategory is not null)
            {
                _sortedCounts[completedCategory] = GetSortedCount(completedCategory) + 1;
            }

            Phase                   = AutoSortingPhase.WaitingForPackage;
            ActiveCategory          = null;
            ActiveDestinationCellId = 0;
            ActivePath              = null;

            return new AutoSortingStepResult(
                Phase,
                ShouldDispatchPath: false,
                DispatchedPath: null,
                ActiveCategory: completedCategory,
                ActiveDestinationCellId: completedDest,
                PackageArrived: true);
        }

        return new AutoSortingStepResult(
            Phase,
            ShouldDispatchPath: false,
            DispatchedPath: null,
            ActiveCategory,
            ActiveDestinationCellId,
            PackageArrived: false);
    }
}
