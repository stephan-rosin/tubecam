using TubeCam.Core.Diagnostics;
using TubeCam.Core.Toolpaths;

namespace TubeCam.Core.Strategies;

/// <summary>What Swarf Contour tells the user about the geometry it cannot cut exactly.</summary>
internal static class SwarfChecks
{
    /// <summary>A warning for every inner Corner whose radius is below the tool radius.</summary>
    public static IEnumerable<Diagnostic> InnerCorners(SwarfPlacement placement, Tool tool) => placement.InnerCorners
        .Where(c => c.Radius < tool.Radius)
        .Select(c => SwarfContourErrors.InnerCornerTooSharp(c.FaceBefore, c.FaceAfter, c.Radius, tool.Radius, c.Location));
}
