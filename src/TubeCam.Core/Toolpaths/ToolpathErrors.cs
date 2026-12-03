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

    public static Diagnostic TabsDoNotFit(int count) =>
        Diagnostic.Error(
            $"{count} Tabs do not fit along the Wall Faces clear of the Corners and the Lead In region. " +
            "Use fewer Tabs, a smaller Tab Width or Tab Positions.");

    public static Diagnostic TabNotClear(Geometry.Point position) =>
        Diagnostic.Warning(
            "A Tab Position puts a Tab on a Corner, at a chain end or in the Lead In region; move it along the Wall Faces.",
            position);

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
