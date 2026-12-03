using TubeCam.Core.Geometry;

namespace TubeCam.Core.Strategies;

/// <summary>
/// The Part function of a tool reaching beyond the Tube, evaluated in batch along one fixed axis: for a disc in the
/// plane normal to the axis, the shallowest Part surface point whose projection lies in the disc. A flat end mill of
/// radius R with its tip at depth d keeps clearance c from the Part (penetration ≤ −c by the Part function, the
/// tool reaching beyond the Tube) exactly when no Part point within R + c of its axis lies shallower than d + c.
/// </summary>
internal sealed class ShadowColumns
{
    private readonly (double U, double V, double W)[] _vertices;
    private readonly (int A, int B, int C)[] _faces;
    private readonly List<int>[] _bins;
    private readonly double _binSize;
    private readonly double _u0;
    private readonly double _v0;
    private readonly int _countU;
    private readonly int _countV;
    private readonly double _radius;

    /// <param name="radius">Radius of the disc around each queried position.</param>
    public ShadowColumns(TriangleMesh surface, Plane frame, ClearingGrid grid, double radius)
    {
        _radius = radius;
        _vertices = surface.Vertices.Select(p =>
        {
            var local = frame.ToLocal(p);
            return (local.X, local.Y, local.Z);
        }).ToArray();
        _faces = surface.Faces.ToArray();

        _binSize = Math.Max(2 * radius, 4 * grid.Spacing);
        _u0 = grid.U0 - radius;
        _v0 = grid.V0 - radius;
        _countU = (int)Math.Ceiling((grid.CountU * grid.Spacing + 2 * radius) / _binSize) + 1;
        _countV = (int)Math.Ceiling((grid.CountV * grid.Spacing + 2 * radius) / _binSize) + 1;
        _bins = new List<int>[_countU * _countV];
        for (var f = 0; f < _faces.Length; f++)
        {
            var (a, b, c) = (_vertices[_faces[f].A], _vertices[_faces[f].B], _vertices[_faces[f].C]);
            var i0 = Bin(Math.Min(a.U, Math.Min(b.U, c.U)), _u0);
            var i1 = Bin(Math.Max(a.U, Math.Max(b.U, c.U)), _u0);
            var j0 = Bin(Math.Min(a.V, Math.Min(b.V, c.V)), _v0);
            var j1 = Bin(Math.Max(a.V, Math.Max(b.V, c.V)), _v0);
            if (i1 < 0 || j1 < 0 || i0 >= _countU || j0 >= _countV) continue;
            for (var j = Math.Max(0, j0); j <= Math.Min(_countV - 1, j1); j++)
                for (var i = Math.Max(0, i0); i <= Math.Min(_countU - 1, i1); i++)
                    (_bins[j * _countU + i] ??= []).Add(f);
        }
    }

    /// <summary>The shallowest depth of Part surface within the disc around (u, v); positive infinity when none.</summary>
    public double ShallowestPart(double u, double v)
    {
        var best = double.PositiveInfinity;
        var i0 = Math.Max(0, Bin(u - _radius, _u0));
        var i1 = Math.Min(_countU - 1, Bin(u + _radius, _u0));
        var j0 = Math.Max(0, Bin(v - _radius, _v0));
        var j1 = Math.Min(_countV - 1, Bin(v + _radius, _v0));
        // A triangle spanning several bins is met several times; the minimum does not mind.
        for (var j = j0; j <= j1; j++)
            for (var i = i0; i <= i1; i++)
            {
                if (_bins[j * _countU + i] is not { } bin) continue;
                foreach (var f in bin)
                {
                    var (a, b, c) = (_vertices[_faces[f].A], _vertices[_faces[f].B], _vertices[_faces[f].C]);
                    best = Math.Min(best, MinDepth(a, b, c, u, v, _radius, best));
                }
            }
        return best;
    }

    private int Bin(double x, double origin) => (int)Math.Floor((x - origin) / _binSize);

    /// <summary>
    /// The smallest depth W over the points of the triangle whose projection lies in the disc. W is linear on the
    /// triangle and the set is convex, so the minimum lies at a corner in the disc, where an edge leaves the disc,
    /// or at the disc point furthest down the gradient if the triangle covers it.
    /// </summary>
    private static double MinDepth(
        (double U, double V, double W) a, (double U, double V, double W) b, (double U, double V, double W) c,
        double u, double v, double r, double bound)
    {
        if (Math.Min(a.W, Math.Min(b.W, c.W)) >= bound) return bound;
        if (Math.Max(a.U, Math.Max(b.U, c.U)) < u - r || Math.Min(a.U, Math.Min(b.U, c.U)) > u + r
            || Math.Max(a.V, Math.Max(b.V, c.V)) < v - r || Math.Min(a.V, Math.Min(b.V, c.V)) > v + r)
            return double.PositiveInfinity;

        var best = double.PositiveInfinity;
        best = Math.Min(best, Edge(a, b, u, v, r));
        best = Math.Min(best, Edge(b, c, u, v, r));
        best = Math.Min(best, Edge(c, a, u, v, r));

        var (e1u, e1v, e1w) = (b.U - a.U, b.V - a.V, b.W - a.W);
        var (e2u, e2v, e2w) = (c.U - a.U, c.V - a.V, c.W - a.W);
        var det = e1u * e2v - e1v * e2u;
        if (Math.Abs(det) > 1e-14)
        {
            // Gradient of W over (u, v) on the triangle's plane.
            var gu = (e1w * e2v - e2w * e1v) / det;
            var gv = (e2w * e1u - e1w * e2u) / det;
            var g = Math.Sqrt(gu * gu + gv * gv);
            var (pu, pv) = g > 1e-14 ? (u - r * gu / g, v - r * gv / g) : (u, v);
            var s = ((pu - a.U) * e2v - (pv - a.V) * e2u) / det;
            var t = ((pv - a.V) * e1u - (pu - a.U) * e1v) / det;
            if (s >= 0 && t >= 0 && s + t <= 1) best = Math.Min(best, a.W + s * e1w + t * e2w);
        }
        return best;
    }

    /// <summary>The smaller depth at the ends of the part of the edge whose projection lies in the disc.</summary>
    private static double Edge((double U, double V, double W) p, (double U, double V, double W) q, double u, double v, double r)
    {
        var (du, dv) = (q.U - p.U, q.V - p.V);
        var (fu, fv) = (p.U - u, p.V - v);
        var A = du * du + dv * dv;
        var C = fu * fu + fv * fv - r * r;
        if (A < 1e-24) return C <= 0 ? Math.Min(p.W, q.W) : double.PositiveInfinity;
        var B = 2 * (fu * du + fv * dv);
        var disc = B * B - 4 * A * C;
        if (disc < 0) return double.PositiveInfinity;
        var root = Math.Sqrt(disc);
        var t0 = Math.Max(0, (-B - root) / (2 * A));
        var t1 = Math.Min(1, (-B + root) / (2 * A));
        if (t0 > t1) return double.PositiveInfinity;
        return Math.Min(p.W + (q.W - p.W) * t0, p.W + (q.W - p.W) * t1);
    }
}
