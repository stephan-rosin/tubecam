namespace TubeCam.Core.Geometry;

public readonly record struct Point(double X, double Y, double Z)
{
    public static Point Origin => new(0, 0, 0);

    public static Vector operator -(Point a, Point b) => new(a.X - b.X, a.Y - b.Y, a.Z - b.Z);
    public static Point operator +(Point p, Vector v) => new(p.X + v.X, p.Y + v.Y, p.Z + v.Z);
    public static Point operator -(Point p, Vector v) => new(p.X - v.X, p.Y - v.Y, p.Z - v.Z);

    public double DistanceTo(Point other) => (other - this).Length;

    /// <summary>The point at parameter <paramref name="t"/> on the segment, 0 at <paramref name="a"/>, 1 at <paramref name="b"/>.</summary>
    public static Point Interpolate(Point a, Point b, double t) => a + (b - a) * t;

    public bool IsEqualTo(Point other, double tolerance) => DistanceTo(other) <= tolerance;
}
