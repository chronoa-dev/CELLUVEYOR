using Celluveyor.Core.Pathfinding;
using Celluveyor.Core.Services;
using Celluveyor.Infrastructure.Configuration;
using Celluveyor.Infrastructure.Logging;
using Celluveyor.Infrastructure.Serial;
using Celluveyor.Infrastructure.Vision;

namespace Celluveyor.Desktop;

internal static class Program
{
    [STAThread]
    private static void Main()
    {
        ApplicationConfiguration.Initialize();

        string baseDir    = AppContext.BaseDirectory;
        string configPath = Path.Combine(baseDir, "Config", "celluveyor.config.json");
        var config        = JsonConfigRepository.LoadOrCreateDefault(configPath);

        var planner       = new HexGridPathPlanner();
        var autoEngine    = new AutoSortingEngine(planner, config.SortingRules);
        using var serial  = new SerialPortTransport();
        using var vision  = new CameraVisionPipeline(config);
        var logger        = new ExcelProductionLogger(config, baseDir);

        Application.Run(new MainForm(config, planner, autoEngine, serial, vision, logger));
    }
}
