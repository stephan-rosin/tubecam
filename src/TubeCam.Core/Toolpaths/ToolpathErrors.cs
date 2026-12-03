using System.Globalization;
using TubeCam.Core.Diagnostics;

namespace TubeCam.Core.Toolpaths;

/// <summary>Messages about Tool, Toolpath and operation inputs.</summary>
public static class ToolpathErrors
{
    public static Diagnostic NotPositive(string input, double value) =>
        Diagnostic.Error($"{input} must be greater than zero, but is {Format(value)}.");

    public static Diagnostic MinPointSpacingRaised(double given) =>
        Diagnostic.Warning(
            $"Min Point Spacing {Format(given)} mm is below the floor of {Format(PointDensity.SpacingFloor)} mm; " +
            $"{Format(PointDensity.SpacingFloor)} mm is used.");

    public static Diagnostic NoPart =>
        Diagnostic.Error("The Cut has no Part to check the Toolpath against; take the Cut from the Cut component.");

    /// <summary>The warning that turns an operation orange while its Toolpath has Gouges.</summary>
    public static Diagnostic Gouges(IReadOnlyList<Gouge> gouges)
    {
        var deepest = gouges.MaxBy(g => g.Penetration)!;
        var count = gouges.Count == 1 ? "1 Gouge" : $"{gouges.Count} Gouges";
        return Diagnostic.Warning(
            $"{count}: the tool enters the Part up to {Format(deepest.Penetration)} mm (plane {deepest.PlaneIndex}). " +
            "See the Gouges output; Robot Output refuses this Toolpath.",
            deepest.Location);
    }

    internal static string Format(double value) => value.ToString("0.###", CultureInfo.InvariantCulture);
}
