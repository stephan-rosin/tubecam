namespace TubeCam.Core.Geometry;

/// <summary>An orthonormal, right-handed frame.</summary>
public readonly record struct Plane
{
    /// <summary>
    /// X follows <paramref name="xDirection"/>; Y is <paramref name="yDirection"/> made perpendicular to X.
    /// </summary>
    public Plane(Point origin, Vector xDirection, Vector yDirection)
    {
        var x = xDirection.Unitize();
        var y = yDirection.ProjectPerpendicularTo(x);
        if (y.Length < 1e-9 * yDirection.Length || y.Length < Tolerance.Zero)
            throw new ArgumentException("The plane's directions are parallel.", nameof(yDirection));
        Origin = origin;
        XAxis = x;
        YAxis = y.Unitize();
        ZAxis = XAxis.Cross(YAxis);
    }

    public Point Origin { get; }
    public Vector XAxis { get; }
    public Vector YAxis { get; }
    public Vector ZAxis { get; }

    public static Plane WorldXY => new(Point.Origin, Vector.XAxis, Vector.YAxis);

    public static Plane FromNormal(Point origin, Vector normal)
    {
        var x = normal.Perpendicular();
        return new Plane(origin, x, normal.Cross(x));
    }

    public Point PointAt(double x, double y, double z = 0) => Origin + XAxis * x + YAxis * y + ZAxis * z;

    /// <summary>Coordinates of a world point in this plane's frame.</summary>
    public Point ToLocal(Point world)
    {
        var d = world - Origin;
        return new Point(d.Dot(XAxis), d.Dot(YAxis), d.Dot(ZAxis));
    }

    public Vector ToLocal(Vector world) => new(world.Dot(XAxis), world.Dot(YAxis), world.Dot(ZAxis));

    public Vector ToWorld(Vector local) => XAxis * local.X + YAxis * local.Y + ZAxis * local.Z;

    public double SignedDistanceTo(Point point) => (point - Origin).Dot(ZAxis);

    public Point ClosestPoint(Point point) => point - ZAxis * SignedDistanceTo(point);
}
