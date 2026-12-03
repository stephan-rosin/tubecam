namespace TubeCam.Core.Geometry;

/// <summary>A triangle; its normal follows the right-hand rule over A, B, C.</summary>
public readonly record struct Triangle(Point A, Point B, Point C)
{
    public Vector Normal => (B - A).Cross(C - A).Unitize();

    public double Area => 0.5 * (B - A).Cross(C - A).Length;

    public BoundingBox BoundingBox => BoundingBox.Empty.Union(A).Union(B).Union(C);

    // Ericson, Real-Time Collision Detection, 5.1.5: Voronoi regions of vertices, edges and face.
    public Point ClosestPoint(Point p)
    {
        var ab = B - A;
        var ac = C - A;
        var ap = p - A;
        var d1 = ab.Dot(ap);
        var d2 = ac.Dot(ap);
        if (d1 <= 0 && d2 <= 0) return A;

        var bp = p - B;
        var d3 = ab.Dot(bp);
        var d4 = ac.Dot(bp);
        if (d3 >= 0 && d4 <= d3) return B;

        var vc = d1 * d4 - d3 * d2;
        if (vc <= 0 && d1 >= 0 && d3 <= 0) return A + ab * (d1 / (d1 - d3));

        var cp = p - C;
        var d5 = ab.Dot(cp);
        var d6 = ac.Dot(cp);
        if (d6 >= 0 && d5 <= d6) return C;

        var vb = d5 * d2 - d1 * d6;
        if (vb <= 0 && d2 >= 0 && d6 <= 0) return A + ac * (d2 / (d2 - d6));

        var va = d3 * d6 - d5 * d4;
        if (va <= 0 && d4 - d3 >= 0 && d5 - d6 >= 0)
            return B + (C - B) * ((d4 - d3) / ((d4 - d3) + (d5 - d6)));

        var denom = 1 / (va + vb + vc);
        return A + ab * (vb * denom) + ac * (vc * denom);
    }

    /// <summary>
    /// Möller–Trumbore. Returns the ray parameter t ≥ 0 (in multiples of <paramref name="direction"/>)
    /// where the ray meets the triangle, or null.
    /// </summary>
    public double? IntersectRay(Point origin, Vector direction)
    {
        var e1 = B - A;
        var e2 = C - A;
        var p = direction.Cross(e2);
        var det = e1.Dot(p);
        if (Math.Abs(det) < Tolerance.Zero) return null;
        var inv = 1 / det;
        var s = origin - A;
        var u = s.Dot(p) * inv;
        if (u < 0 || u > 1) return null;
        var q = s.Cross(e1);
        var v = direction.Dot(q) * inv;
        if (v < 0 || u + v > 1) return null;
        var t = e2.Dot(q) * inv;
        return t >= 0 ? t : null;
    }
}
