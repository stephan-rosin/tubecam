using TubeCam.Core.Geometry;
using TubeCam.Core.Tubes;

namespace TubeCam.Core.Cuts;

/// <summary>
/// Rulings of a planar Wall Face: the direction blends linearly, by arc length along the outer boundary, from the
/// lateral edge at the start to the one at the end, so the tool axis does not jump at a Corner. A lateral edge that
/// is not straight or has no neighbouring Wall Face is replaced by the negative Wall Normal projected into the plane.
/// </summary>
internal static class PlanarRulings
{
    /// <summary>The inner end of the Ruling through each outer boundary point.</summary>
    public static Point[] InnerEnds(Tube tube, WallFace face, bool startHasNeighbour, bool endHasNeighbour)
    {
        var outer = face.Outer.Points;
        var inner = face.Inner.Points;
        var normal = PolygonNormal(outer.Concat(inner.Reverse()).ToList());

        Vector Edge(bool straight, bool hasNeighbour, Point o, Point i) => straight && hasNeighbour
            ? (i - o).Unitize()
            : (-tube.WallNormal(o)).ProjectPerpendicularTo(normal).Unitize();

        var startUsesEdge = face.StartEdgeStraight && startHasNeighbour;
        var endUsesEdge = face.EndEdgeStraight && endHasNeighbour;
        var d0 = Edge(face.StartEdgeStraight, startHasNeighbour, outer[0], inner[0]);
        var d1 = Edge(face.EndEdgeStraight, endHasNeighbour, outer[^1], inner[^1]);

        var arc = new double[outer.Count];
        for (var k = 1; k < outer.Count; k++) arc[k] = arc[k - 1] + outer[k].DistanceTo(outer[k - 1]);
        var total = arc[^1];

        var ends = new Point[outer.Count];
        for (var k = 0; k < outer.Count; k++)
        {
            var f = total > 0 ? arc[k] / total : 0;
            ends[k] = Hit(outer[k], d0 * (1 - f) + d1 * f, inner, normal);
        }
        // The edge itself ends exactly at the inner boundary's end; keep it so neighbours share the Ruling.
        if (startUsesEdge) ends[0] = inner[0];
        if (endUsesEdge) ends[^1] = inner[^1];
        return ends;
    }

    /// <summary>
    /// Where the in-plane line from <paramref name="origin"/> along <paramref name="direction"/> first meets the
    /// inner boundary. Failing that, the extended end segments count, since a fallback direction may pass just
    /// beyond them; failing that too, the inner boundary point nearest the line.
    /// </summary>
    private static Point Hit(Point origin, Vector direction, IReadOnlyList<Point> inner, Vector normal)
    {
        var e1 = direction.Unitize();
        var e2 = normal.Cross(e1);
        var local = inner.Select(p => (X: (p - origin).Dot(e1), Y: (p - origin).Dot(e2))).ToArray();

        double First(bool extendEnds)
        {
            var best = double.PositiveInfinity;
            for (var k = 0; k + 1 < local.Length; k++)
            {
                var (a, b) = (local[k], local[k + 1]);
                if (a.Y == b.Y) continue;
                var s = a.Y / (a.Y - b.Y);
                var low = extendEnds && k == 0 ? double.NegativeInfinity : -1e-9;
                var high = extendEnds && k + 2 == local.Length ? double.PositiveInfinity : 1 + 1e-9;
                if (s < low || s > high) continue;
                var along = a.X + s * (b.X - a.X);
                if (along > 0 && along < best) best = along;
            }
            return best;
        }

        var hit = First(false);
        if (double.IsPositiveInfinity(hit)) hit = First(true);
        if (!double.IsPositiveInfinity(hit)) return origin + e1 * hit;
        var nearest = Enumerable.Range(0, local.Length).MinBy(k => Math.Abs(local[k].Y));
        return inner[nearest];
    }

    private static Vector PolygonNormal(IReadOnlyList<Point> polygon)
    {
        var sum = Vector.Zero;
        for (var k = 0; k < polygon.Count; k++)
            sum += (polygon[k] - polygon[0]).Cross(polygon[(k + 1) % polygon.Count] - polygon[0]);
        return sum.Unitize();
    }
}
