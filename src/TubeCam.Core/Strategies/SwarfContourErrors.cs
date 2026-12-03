using TubeCam.Core.Diagnostics;
using TubeCam.Core.Geometry;
using static TubeCam.Core.Toolpaths.ToolpathErrors;

namespace TubeCam.Core.Strategies;

/// <summary>Messages of Swarf Contour about Corners, twisted Wall Faces and narrow openings.</summary>
public static class SwarfContourErrors
{
    public static Diagnostic InnerCornerTooSharp(int faceBefore, int faceAfter, double radius, double toolRadius, Point location) =>
        Diagnostic.Warning(
            $"Inner Corner between Wall Faces {faceBefore} and {faceAfter} has radius {Format(radius)} mm, " +
            $"below the tool radius; it needs at least {Format(toolRadius)} mm. The tool stops where it touches " +
            "both faces and material remains in the Corner.",
            location);

    public static Diagnostic FlankDeviation(int face, double deviation, double swarfTolerance, Point location) =>
        Diagnostic.Warning(
            $"The tool flank deviates up to {Format(deviation)} mm from twisted Wall Face {face}, more than the " +
            $"Swarf Tolerance of {Format(swarfTolerance)} mm.",
            location);

    public static Diagnostic NarrowOpening(int face, double width, double toolDiameter, Point location) =>
        Diagnostic.Error(
            $"The opening is narrower than the tool diameter of {Format(toolDiameter)} mm at Wall Face {face} " +
            $"(about {Format(width)} mm); choose a smaller Tool.",
            location);

    public static Diagnostic GougeToleranceBelowSwarfTolerance(double gougeTolerance, double swarfTolerance) =>
        Diagnostic.Warning(
            $"Gouge Tolerance {Format(gougeTolerance)} mm is below Swarf Tolerance + {Format(SwarfContour.MinGougeMargin)} mm " +
            $"({Format(swarfTolerance + SwarfContour.MinGougeMargin)} mm), so intended contact with the Wall Faces may be reported as Gouges.");
}
