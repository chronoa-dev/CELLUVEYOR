using Celluveyor.Core.Models;
using OfficeOpenXml;
using OfficeOpenXml.Style;

namespace Celluveyor.Infrastructure.Logging;

/// <summary>Immutable telemetry record written periodically to the production Excel log.</summary>
public readonly record struct ProductionLogEntry(
    DateTime Timestamp,
    OperatingMode Mode,
    SystemState State,
    int ConveyorSpeedRpm,
    int Type1Count,
    int Type2Count,
    int Type3Count);

/// <summary>Abstraction for persistent production telemetry logging.</summary>
public interface IProductionLogger
{
    string CurrentLogFilePath { get; }
    void AppendEntry(ProductionLogEntry entry);
}

/// <summary>
/// Thread-safe EPPlus Excel production logger writing to a portable relative directory.
/// </summary>
public sealed class ExcelProductionLogger : IProductionLogger
{
    private readonly object _fileLock = new();
    private readonly CelluveyorAppConfig _config;
    private readonly string _logDirectory;

    public string CurrentLogFilePath =>
        Path.Combine(_logDirectory, $"{DateTime.Now:yyyy-MM-dd}_Celluveyor_ProductionLog.xlsx");

    public ExcelProductionLogger(CelluveyorAppConfig config, string baseDirectory)
    {
        _config       = config ?? throw new ArgumentNullException(nameof(config));
        _logDirectory = Path.IsPathRooted(config.LogDirectory)
            ? config.LogDirectory
            : Path.Combine(baseDirectory, config.LogDirectory);

        ExcelPackage.LicenseContext = LicenseContext.NonCommercial;
    }

    public void AppendEntry(ProductionLogEntry entry)
    {
        lock (_fileLock)
        {
            Directory.CreateDirectory(_logDirectory);
            var fileInfo = new FileInfo(CurrentLogFilePath);

            using var package = new ExcelPackage(fileInfo);
            var ws = package.Workbook.Worksheets.Count > 0
                ? package.Workbook.Worksheets[0]
                : CreateWorksheetWithHeader(package);

            int nextRow = ws.Dimension is null ? 4 : ws.Dimension.End.Row + 1;
            ws.Cells[nextRow, 1].Value = entry.Timestamp.ToString("yyyy-MM-dd HH:mm:ss");
            ws.Cells[nextRow, 2].Value = entry.State == SystemState.Running ? entry.Mode.ToString().ToUpperInvariant() : "IDLE";
            ws.Cells[nextRow, 3].Value = entry.ConveyorSpeedRpm;
            ws.Cells[nextRow, 4].Value = entry.Type1Count;
            ws.Cells[nextRow, 5].Value = entry.Type2Count;
            ws.Cells[nextRow, 6].Value = entry.Type3Count;
            ws.Cells[nextRow, 7].Value = entry.Type1Count + entry.Type2Count + entry.Type3Count;

            ApplyThinBorders(ws.Cells[3, 1, nextRow, 7]);
            ws.Cells.AutoFitColumns();
            package.Save();
        }
    }

    private ExcelWorksheet CreateWorksheetWithHeader(ExcelPackage package)
    {
        var ws = package.Workbook.Worksheets.Add("Production Log");

        ws.Cells[1, 1, 1, 7].Merge = true;
        ws.Cells[1, 1].Value = _config.ReportTitle;
        ws.Cells[1, 1].Style.Font.Bold = true;
        ws.Cells[1, 1].Style.Font.Size = 13;
        ws.Cells[1, 1].Style.HorizontalAlignment = ExcelHorizontalAlignment.Center;

        ws.Cells[2, 1, 2, 7].Merge = true;
        ws.Cells[2, 1].Value = $"Generated: {DateTime.Now:yyyy-MM-dd}";
        ws.Cells[2, 1].Style.HorizontalAlignment = ExcelHorizontalAlignment.Center;

        string[] headers =
        [
            "Timestamp",
            "Operating Mode",
            "Conveyor Speed (RPM)",
            "Type 1 Sorted",
            "Type 2 Sorted",
            "Type 3 Sorted",
            "Total Sorted"
        ];

        for (int col = 0; col < headers.Length; col++)
        {
            ws.Cells[3, col + 1].Value = headers[col];
        }

        ws.Cells[3, 1, 3, 7].Style.Font.Bold = true;
        ws.Cells[3, 1, 3, 7].Style.HorizontalAlignment = ExcelHorizontalAlignment.Center;
        ApplyThinBorders(ws.Cells[1, 1, 3, 7]);
        return ws;
    }

    private static void ApplyThinBorders(ExcelRange range)
    {
        range.Style.Border.Top.Style    = ExcelBorderStyle.Thin;
        range.Style.Border.Bottom.Style = ExcelBorderStyle.Thin;
        range.Style.Border.Left.Style   = ExcelBorderStyle.Thin;
        range.Style.Border.Right.Style  = ExcelBorderStyle.Thin;
    }
}
