using TubeCam.Core.Geometry;
using TubeCam.Core.Tubes;

namespace TubeCam.Core.Strategies;

/// <summary>The flat end of a flat end mill: a disc of the tool radius at the tip, normal to the tool axis.</summary>
internal static class TipDisc
{
    /// <summary>
    /// The deepest tip position along <paramref name="axis"/> from <paramref name="top"/>, between 0 and
    /// <paramref name="boundary"/>, at which the tip disc stays out of the Part side of <paramref name="face"/>
    /// (a tangent plane whose normal points into the Part).
    /// </summary>
    public static double DeepestAbove(Plane face, Point top, Vector axis, double radius, double boundary)
    {
        var normal = face.ZAxis;
        var descent = axis.Dot(normal);
        if (descent <= 1e-12) return boundary;
        // The disc point furthest along the normal lies one radius out along the normal's part across the axis.
        var reach = radius * normal.ProjectPerpendicularTo(axis).Length;
        var deepest = (-reach - face.SignedDistanceTo(top)) / descent;
        return Math.Clamp(deepest, 0, boundary);
    }

    /// <summary>
    /// Depth along the tool axis from <paramref name="top"/> to the highest point of the Tube's inner surface under
    /// the tip disc, so a Tab keeps its height of material across the whole kerf; <paramref name="fallback"/> if the
    /// axis does not reach the inner surface.
    /// </summary>
    public static double HighestInnerDepth(Tube tube, Point top, Vector axis, double radius, double fallback)
    {
        const int ringSamples = 24;
        const double march = 0.25;
        var inner = tube.Inner;
        var u = tube.Frame.XAxis.ProjectPerpendicularTo(axis);
        if (u.Length < 1e-6) u = tube.Frame.YAxis.ProjectPerpendicularTo(axis);
        u = u.Unitize();
        var v = axis.Cross(u).Unitize();
        var limit = fallback + 4 * radius;
        var best = double.PositiveInfinity;
        for (var k = 0; k <= ringSamples; k++)
        {
            var angle = 2 * Math.PI * k / ringSamples;
            var start = k == ringSamples ? top : top + (u * Math.Cos(angle) + v * Math.Sin(angle)) * radius;
            double lo = 0, hi = double.NaN;
            for (var s = march; s <= limit; s += march)
            {
                if (inner.SignedDistance(start + axis * s) < 0) { hi = s; break; }
                lo = s;
            }
            if (double.IsNaN(hi)) continue;
            for (var i = 0; i < 30; i++)
            {
                var mid = (lo + hi) / 2;
                if (inner.SignedDistance(start + axis * mid) < 0) hi = mid; else lo = mid;
            }
            best = Math.Min(best, hi);
        }
        return double.IsPositiveInfinity(best) ? fallback : best;
    }
}
