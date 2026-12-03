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

    internal static string Format(double value) => value.ToString("0.###", CultureInfo.InvariantCulture);
}
