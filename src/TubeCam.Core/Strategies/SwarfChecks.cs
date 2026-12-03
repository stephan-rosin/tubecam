using TubeCam.Core.Cuts;
using TubeCam.Core.Diagnostics;
using TubeCam.Core.Geometry;
using TubeCam.Core.Toolpaths;

namespace TubeCam.Core.Strategies;

/// <summary>What Swarf Contour tells the user about the geometry it cannot cut exactly.</summary>
internal static class SwarfChecks
{
    /// <summary>Spacing of the poses and Rulings compared by the narrow-opening check (millimetres).</summary>
    private const double NarrowStep = 0.25;

    /// <summary>
    /// How far the tool may reach into the Wall Faces elsewhere before the opening counts as narrower than the tool
    /// (millimetres). The sampled Wall Faces' piecewise constant normals shift poses by a few hundredths.
    /// </summary>
    private const double NarrowTolerance = 0.05;

    /// <summary>A warning for every inner Corner whose radius is below the tool radius.</summary>
    public static IEnumerable<Diagnostic> InnerCorners(SwarfPlacement placement, Tool tool) => placement.InnerCorners
        .Where(c => c.Radius < tool.Radius && !c.SidesFace)
        .Select(c => SwarfContourErrors.InnerCornerTooSharp(c.FaceBefore, c.FaceAfter, c.Radius, tool.Radius, c.Location));

    /// <summary>
    /// A warning at the place where the tool flank deviates most from the Wall Face along the engaged Ruling, if
    /// that exceeds <paramref name="tolerance"/>: on twisted faces a cylinder through both offset Ruling ends cannot
    /// lie on the whole Ruling. Poses in Corners do not lie on a Ruling and are left out.
    /// </summary>
    public static Diagnostic? FlankDeviation(CutChain chain, SwarfPlacement placement, double radius, double tolerance)
    {
        const int alongSamples = 10;
        var count = Math.Max(1, (int)Math.Ceiling(chain.Length / NarrowStep));
        var worst = (Deviation: 0.0, T: 0.0, At: default(Point));
        for (var k = 0; k <= count; k++)
        {
            var t = Math.Min(chain.Length * k / count, chain.Length - SwarfPlacement.BoundaryOffset);
            var pose = placement.Place(t, radius);
            if (!pose.OnRuling) continue;
            var axis = new Line(pose.Top, pose.Bottom);
            var ruling = chain.RulingAt(t);
            for (var j = 0; j <= alongSamples; j++)
            {
                var point = ruling.PointAt((double)j / alongSamples);
                var deviation = Math.Abs(axis.DistanceTo(point, false) - radius);
                if (deviation > worst.Deviation) worst = (deviation, t, point);
            }
        }
        return worst.Deviation > tolerance
            ? SwarfContourErrors.FlankDeviation(chain.FaceAt(worst.T), worst.Deviation, tolerance, worst.At)
            : null;
    }

    /// <summary>
    /// The narrowest place where the tool at full radius, placed along the chain, would cut into the Wall Faces
    /// elsewhere by more than <see cref="NarrowTolerance"/>; null if the tool fits everywhere. Rulings within a
    /// quarter turn of the tool's circumference along the chain are its own neighbourhood and are left out: Corners
    /// there are handled by the placement.
    /// </summary>
    public static Diagnostic? NarrowOpening(CutChain chain, SwarfPlacement placement, Tool tool)
    {
        const double tolerance = NarrowTolerance;
        var radius = tool.Radius;
        if (placement.InnerCorners.Where(c => c.SidesFace && 2 * c.Radius < tool.Diameter - tolerance).MinBy(c => c.Radius) is { } uTurn)
            return SwarfContourErrors.NarrowOpening(uTurn.FaceBefore == uTurn.FaceAfter ? uTurn.FaceBefore : FaceOf(chain, uTurn), 2 * uTurn.Radius, tool.Diameter, uTurn.Location);

        var count = Math.Max(1, (int)Math.Ceiling(chain.Length / NarrowStep));
        var samples = Enumerable.Range(0, chain.IsClosed ? count : count + 1)
            .Select(k => chain.Length * k / count)
            .ToList();
        var rulings = samples.Select(t => (T: t, Ruling: chain.RulingAt(t))).ToList();
        var neighbourhood = Math.PI * radius / 2;

        var worst = (Penetration: tolerance, T: double.NaN);
        foreach (var t in samples)
        {
            var pose = placement.Place(t, radius);
            var axis = new Line(pose.Top, pose.Bottom);
            var centre = axis.PointAt(0.5);
            foreach (var (u, ruling) in rulings)
            {
                if (ChainDistance(chain, t, u) < neighbourhood) continue;
                var reach = radius + (axis.Length + ruling.Length) / 2;
                if (centre.DistanceTo(ruling.PointAt(0.5)) > reach + worst.Penetration) continue;
                var penetration = radius - SegmentDistance(axis, ruling);
                if (penetration > worst.Penetration) worst = (penetration, t);
            }
        }
        if (double.IsNaN(worst.T)) return null;
        return SwarfContourErrors.NarrowOpening(
            chain.FaceAt(worst.T), tool.Diameter - worst.Penetration, tool.Diameter, chain.RulingAt(worst.T).PointAt(0.5));
    }

    private static int FaceOf(CutChain chain, InnerCorner corner) =>
        corner.Start == corner.End ? corner.FaceAfter : chain.FaceAt((corner.Start + corner.End) / 2);

    private static double ChainDistance(CutChain chain, double a, double b)
    {
        var d = Math.Abs(a - b);
        return chain.IsClosed ? Math.Min(d, chain.Length - d) : d;
    }

    /// <summary>The shortest distance between two segments.</summary>
    private static double SegmentDistance(Line p, Line q)
    {
        var d1 = p.Direction;
        var d2 = q.Direction;
        var r = p.From - q.From;
        var a = d1.Dot(d1);
        var e = d2.Dot(d2);
        var f = d2.Dot(r);
        double s, t;
        if (a <= 1e-18 && e <= 1e-18) return p.From.DistanceTo(q.From);
        if (a <= 1e-18)
        {
            s = 0;
            t = Math.Clamp(f / e, 0, 1);
        }
        else
        {
            var c = d1.Dot(r);
            if (e <= 1e-18)
            {
                t = 0;
                s = Math.Clamp(-c / a, 0, 1);
            }
            else
            {
                var b = d1.Dot(d2);
                var denominator = a * e - b * b;
                s = denominator > 1e-18 ? Math.Clamp((b * f - c * e) / denominator, 0, 1) : 0;
                t = (b * s + f) / e;
                if (t < 0)
                {
                    t = 0;
                    s = Math.Clamp(-c / a, 0, 1);
                }
                else if (t > 1)
                {
                    t = 1;
                    s = Math.Clamp((b - c) / a, 0, 1);
                }
            }
        }
        return p.PointAt(s).DistanceTo(q.PointAt(t));
    }
}
