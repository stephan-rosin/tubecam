namespace TubeCam.Core.Geometry;

/// <summary>A segment from <see cref="From"/> to <see cref="To"/>, parameterised 0 to 1.</summary>
public readonly record struct Line(Point From, Point To)
{
    public Vector Direction => To - From;

    public double Length => Direction.Length;

    public Point PointAt(double t) => Point.Interpolate(From, To, t);

    public double ClosestParameter(Point point, bool limited = true)
    {
        var d = Direction;
        var lengthSquared = d.SquaredLength;
        if (lengthSquared < Tolerance.Zero * Tolerance.Zero) return 0;
        var t = (point - From).Dot(d) / lengthSquared;
        return limited ? Math.Clamp(t, 0, 1) : t;
    }

    public Point ClosestPoint(Point point, bool limited = true) => PointAt(ClosestParameter(point, limited));

    public double DistanceTo(Point point, bool limited = true) => ClosestPoint(point, limited).DistanceTo(point);

    /// <summary>Lengthens the segment by <paramref name="atStart"/> before From and <paramref name="atEnd"/> after To.</summary>
    public Line Extend(double atStart, double atEnd)
    {
        var u = Direction.Unitize();
        return new Line(From - u * atStart, To + u * atEnd);
    }
}
