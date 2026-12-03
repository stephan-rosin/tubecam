using System.Globalization;
using TubeCam.Core.Diagnostics;

namespace TubeCam.Core.Toolpaths;

/// <summary>Messages about Tool, Toolpath and operation inputs.</summary>
public static class ToolpathErrors
{
    public static Diagnostic NotPositive(string input, double value) =>
        Diagnostic.Error($"{input} must be greater than zero, but is {Format(value)}.");

    public static Diagnostic Negative(string input, double value) =>
        Diagnostic.Error($"{input} must not be negative, but is {Format(value)}.");

    /// <param name="required">Longest engaged Ruling plus Overrun (mm).</param>
    public static Diagnostic FluteTooShortForFinishing(double fluteLength, double required) =>
        Diagnostic.Error(
            $"Flute Length {Format(fluteLength)} mm is shorter than the longest engaged Ruling plus Overrun, " +
            $"{Format(required)} mm, which the Finishing Pass cuts in one run. Use a tool with at least " +
            $"{Format(required)} mm of flute or turn the Finishing Pass off.");

    public static Diagnostic RetractNotAboveSafety(double retractDistance, double safetyDistance) =>
        Diagnostic.Error(
            $"Retract Distance {Format(retractDistance)} mm must be larger than Safety Distance " +
            $"{Format(safetyDistance)} mm, so the feed switch lies below the Retract Surface.");

    /// <param name="rampAngle">Radians; the message gives degrees.</param>
    public static Diagnostic RampAngleOutOfRange(double rampAngle) =>
        Diagnostic.Error(
            $"Ramp Angle must be greater than 0 and at most 90 degrees, but is {Format(rampAngle * 180 / Math.PI)}.");

    public static Diagnostic MinPointSpacingRaised(double given) =>
        Diagnostic.Warning(
            $"Min Point Spacing {Format(given)} mm is below the floor of {Format(PointDensity.SpacingFloor)} mm; " +
            $"{Format(PointDensity.SpacingFloor)} mm is used.");

    internal static string Format(double value) => value.ToString("0.###", CultureInfo.InvariantCulture);
}
