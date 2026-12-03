using TubeCam.Core.Geometry;
using TubeCam.Core.Toolpaths;

namespace TubeCam.Core.Parts;

/// <summary>
/// Tests the tool cylinder up to its Stick-out against the Part at every Toolpath Plane and at poses interpolated
/// on the move into it, the midpoint always among them.
/// </summary>
public static class GougeCheck
{
    /// <summary>
    /// Largest dip (mm) of the swept tool between two tested poses below the union of the two tool cylinders; it
    /// sets the spacing of the interpolated poses, √(8 · R · dip), which never exceeds half a move.
    /// </summary>
    private const double SweepDip = 0.01;

    /// <summary>A Gouge needs positive penetration, so clearances need not be measured far; a near limit keeps it fast.</summary>
    private const double ClearanceOfInterest = 0.1;

    /// <summary>
    /// One Gouge per Toolpath Plane where the deepest penetration of the plane or of the move into it from the plane
    /// before exceeds <paramref name="gougeTolerance"/>, in plane order.
    /// </summary>
    public static IReadOnlyList<Gouge> Find(IReadOnlyList<Plane> planes, Part part, Tool tool, double gougeTolerance)
    {
        var spacing = Math.Sqrt(8 * tool.Radius * SweepDip);
        var gouges = new Gouge?[planes.Count];
        Parallel.For(0, planes.Count, i =>
        {
            var deepest = Test(part, tool, planes[i].Origin, planes[i].ZAxis);
            if (i > 0)
            {
                foreach (var (tip, axis) in Between(planes[i - 1], planes[i], tool.StickOut, spacing))
                {
                    var found = Test(part, tool, tip, axis);
                    if (found.Depth > deepest.Depth) deepest = found;
                }
            }
            if (deepest.Depth > gougeTolerance) gouges[i] = new Gouge(i, deepest.Depth, deepest.Location);
        });
        return gouges.OfType<Gouge>().ToList();
    }

    private static PartPenetration Test(Part part, Tool tool, Point tip, Vector axis) =>
        part.Penetration(tip, axis, tool.Radius, tool.StickOut, ClearanceOfInterest);

    /// <summary>
    /// Poses strictly between two planes, evenly spaced so neither the tip nor the far end of the tool moves more
    /// than <paramref name="spacing"/> between them; always an odd number, so the midpoint is one of them.
    /// </summary>
    private static IEnumerable<(Point Tip, Vector Axis)> Between(Plane from, Plane to, double length, double spacing)
    {
        var tipMove = from.Origin.DistanceTo(to.Origin);
        var topMove = (from.Origin - from.ZAxis * length).DistanceTo(to.Origin - to.ZAxis * length);
        var steps = 2 * Math.Max(1, (int)Math.Ceiling(Math.Max(tipMove, topMove) / (2 * spacing)));
        for (var k = 1; k < steps; k++)
        {
            var s = (double)k / steps;
            var axis = from.ZAxis * (1 - s) + to.ZAxis * s;
            // Opposite axes have no interpolated direction; keep the earlier one rather than skip the pose.
            yield return (Point.Interpolate(from.Origin, to.Origin, s),
                axis.Length > 1e-9 ? axis.Unitize() : from.ZAxis);
        }
    }
}
