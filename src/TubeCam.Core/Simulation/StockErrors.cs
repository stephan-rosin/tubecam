using System.Globalization;
using TubeCam.Core.Diagnostics;
using TubeCam.Core.Toolpaths;

namespace TubeCam.Core.Simulation;

/// <summary>Messages of the Stock Simulation.</summary>
public static class StockErrors
{
    public static Diagnostic NoToolpaths => Diagnostic.Error("The Stock Simulation needs at least one Toolpath.");

    public static Diagnostic NoCuts =>
        Diagnostic.Error("The Toolpaths machine no Cut, so there is no region around a Cut to simulate.");

    public static Diagnostic DifferentTube(int toolpathIndex) =>
        Diagnostic.Error(
            $"Toolpath {toolpathIndex} machines another Tube than Toolpath 0; the Stock Simulation shows one Tube.");

    public static Diagnostic SpacingTooFine(double spacing, long dexels, double finest) =>
        Diagnostic.Error(
            $"Dexel Spacing {ToolpathErrors.Format(spacing)} mm is too fine for the region around the Cuts: it needs " +
            $"{dexels.ToString("N0", CultureInfo.InvariantCulture)} dexels. Use at least {ToolpathErrors.Format(finest)} mm.");
}
