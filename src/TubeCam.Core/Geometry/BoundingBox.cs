namespace TubeCam.Core.Geometry;

/// <summary>An axis-aligned box. <see cref="Empty"/> contains nothing and is the identity for <see cref="Union(BoundingBox)"/>.</summary>
public readonly record struct BoundingBox(Point Min, Point Max)
{
    public static BoundingBox Empty => new(
        new Point(double.PositiveInfinity, double.PositiveInfinity, double.PositiveInfinity),
        new Point(double.NegativeInfinity, double.NegativeInfinity, double.NegativeInfinity));

    public bool IsEmpty => Min.X > Max.X || Min.Y > Max.Y || Min.Z > Max.Z;

    public Point Center => Point.Interpolate(Min, Max, 0.5);

    public Vector Diagonal => Max - Min;

    public static BoundingBox FromPoints(IEnumerable<Point> points) =>
        points.Aggregate(Empty, (box, p) => box.Union(p));

    public BoundingBox Union(Point p) => new(
        new Point(Math.Min(Min.X, p.X), Math.Min(Min.Y, p.Y), Math.Min(Min.Z, p.Z)),
        new Point(Math.Max(Max.X, p.X), Math.Max(Max.Y, p.Y), Math.Max(Max.Z, p.Z)));

    public BoundingBox Union(BoundingBox other) => other.IsEmpty ? this : Union(other.Min).Union(other.Max);

    public BoundingBox Inflate(double amount) =>
        new(Min - new Vector(amount, amount, amount), Max + new Vector(amount, amount, amount));

    public bool Contains(Point p) =>
        p.X >= Min.X && p.X <= Max.X && p.Y >= Min.Y && p.Y <= Max.Y && p.Z >= Min.Z && p.Z <= Max.Z;

    /// <summary>True when the boxes share at least one point, touching included.</summary>
    public bool Intersects(BoundingBox other) =>
        Min.X <= other.Max.X && Max.X >= other.Min.X &&
        Min.Y <= other.Max.Y && Max.Y >= other.Min.Y &&
        Min.Z <= other.Max.Z && Max.Z >= other.Min.Z;

    /// <summary>Distance from the point to the box, 0 inside.</summary>
    public double DistanceTo(Point p)
    {
        var dx = Math.Max(Math.Max(Min.X - p.X, 0), p.X - Max.X);
        var dy = Math.Max(Math.Max(Min.Y - p.Y, 0), p.Y - Max.Y);
        var dz = Math.Max(Math.Max(Min.Z - p.Z, 0), p.Z - Max.Z);
        return Math.Sqrt(dx * dx + dy * dy + dz * dz);
    }

    /// <summary>True when the ray from <paramref name="origin"/> along <paramref name="direction"/> (t ≥ 0) meets the box.</summary>
    public bool IntersectsRay(Point origin, Vector direction)
    {
        double tMin = 0, tMax = double.PositiveInfinity;
        return Slab(origin.X, direction.X, Min.X, Max.X, ref tMin, ref tMax)
            && Slab(origin.Y, direction.Y, Min.Y, Max.Y, ref tMin, ref tMax)
            && Slab(origin.Z, direction.Z, Min.Z, Max.Z, ref tMin, ref tMax);
    }

    private static bool Slab(double o, double d, double min, double max, ref double tMin, ref double tMax)
    {
        if (Math.Abs(d) < Tolerance.Zero) return o >= min && o <= max;
        var t1 = (min - o) / d;
        var t2 = (max - o) / d;
        if (t1 > t2) (t1, t2) = (t2, t1);
        tMin = Math.Max(tMin, t1);
        tMax = Math.Min(tMax, t2);
        return tMin <= tMax;
    }
}
