using System.Text.Json;
using Celluveyor.Core.Models;

namespace Celluveyor.Infrastructure.Configuration;

/// <summary>Loads and persists external JSON configuration without hardcoded machine paths.</summary>
public static class JsonConfigRepository
{
    private static readonly JsonSerializerOptions SerializerOptions = new()
    {
        WriteIndented = true,
        PropertyNameCaseInsensitive = true
    };

    public static CelluveyorAppConfig LoadOrCreateDefault(string configPath)
    {
        try
        {
            if (File.Exists(configPath))
            {
                string json = File.ReadAllText(configPath);
                var loaded = JsonSerializer.Deserialize<CelluveyorAppConfig>(json, SerializerOptions);
                if (loaded is not null && loaded.CellCentersPx.Count == 10)
                {
                    return loaded;
                }
            }
        }
        catch
        {
            // Fall through and recreate default configuration cleanly
        }

        var defaults = new CelluveyorAppConfig();
        try
        {
            string? dir = Path.GetDirectoryName(configPath);
            if (!string.IsNullOrWhiteSpace(dir))
            {
                Directory.CreateDirectory(dir);
            }
            File.WriteAllText(configPath, JsonSerializer.Serialize(defaults, SerializerOptions));
        }
        catch
        {
            // Non-fatal if running from a read-only directory
        }

        return defaults;
    }
}
