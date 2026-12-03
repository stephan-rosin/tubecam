namespace TubeCam.Core.Geometry;

/// <summary>
/// An ellipse in <see cref="Plane"/> around its origin with semi-axis <see cref="A"/> along the plane's X
/// and <see cref="B"/> along its Y. Parameter t gives the point (A cos t, B sin t).
/// </summary>
public readonly record struct Ellipse
{
    public Ellipse(Plane plane, double a, double b)
    {
        ArgumentOutOfRangeException.ThrowIfNegativeOrZero(a);
        ArgumentOutOfRangeException.ThrowIfNegativeOrZero(b);
        Plane = plane;
        A = a;
        B = b;
    }

    public Plane Plane { get; }
    public double A { get; }
    public double B { get; }

    public Point Center => Plane.Origin;

    public Point PointAt(double t) => Plane.PointAt(A * Math.Cos(t), B * Math.Sin(t));

    /// <summary>Unit normal in the ellipse's plane, pointing outward.</summary>
    public Vector NormalAt(double t) =>
        (Plane.XAxis * (B * Math.Cos(t)) + Plane.YAxis * (A * Math.Sin(t))).Unitize();

    /// <summary>Parameter of the closest point to <paramref name="point"/> projected into the plane.</summary>
    public double ClosestParameter(Point point)
    {
        var local = Plane.ToLocal(point);
        var swap = A < B;
        var (e0, e1) = swap ? (B, A) : (A, B);
        var (y0, y1) = swap ? (local.Y, local.X) : (local.X, local.Y);

        var (x0, x1) = ClosestInFirstQuadrant(e0, e1, Math.Abs(y0), Math.Abs(y1));
        x0 = Math.CopySign(x0, y0);
        x1 = Math.CopySign(x1, y1);

        var (u, v) = swap ? (x1, x0) : (x0, x1);
        return Math.Atan2(v / B, u / A);
    }

    public Point ClosestPoint(Point point) => PointAt(ClosestParameter(point));

    // Eberly, "Distance from a Point to an Ellipse, an Ellipsoid, or a Hyperellipsoid" (Geometric Tools):
    // robust bisection for e0 >= e1 > 0 and y0, y1 >= 0.
    private static (double X0, double X1) ClosestInFirstQuadrant(double e0, double e1, double y0, double y1)
    {
        if (y1 > 0)
        {
            if (y0 <= 0) return (0, e1);
            var z0 = y0 / e0;
            var z1 = y1 / e1;
            var g = z0 * z0 + z1 * z1 - 1;
            if (g == 0) return (y0, y1);
            var r0 = (e0 / e1) * (e0 / e1);
            var s = Root(r0, z0, z1, g);
            return (r0 * y0 / (s + r0), y1 / (s + 1));
        }

        var numer0 = e0 * y0;
        var denom0 = e0 * e0 - e1 * e1;
        if (numer0 >= denom0) return (e0, 0);
        var xde0 = numer0 / denom0;
        return (e0 * xde0, e1 * Math.Sqrt(1 - xde0 * xde0));
    }

    private static double Root(double r0, double z0, double z1, double g)
    {
        var n0 = r0 * z0;
        var s0 = z1 - 1;
        var s1 = g < 0 ? 0 : Math.Sqrt(n0 * n0 + z1 * z1) - 1;
        var s = 0.0;
        for (var i = 0; i < 1100; i++)
        {
            s = 0.5 * (s0 + s1);
            if (s == s0 || s == s1) break;
            var ratio0 = n0 / (s + r0);
            var ratio1 = z1 / (s + 1);
            g = ratio0 * ratio0 + ratio1 * ratio1 - 1;
            if (g > 0) s0 = s;
            else if (g < 0) s1 = s;
            else break;
        }
        return s;
    }
}
