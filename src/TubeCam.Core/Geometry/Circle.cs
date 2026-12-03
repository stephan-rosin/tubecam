namespace TubeCam.Core.Geometry;

/// <summary>A circle in <see cref="Plane"/> around its origin; angle 0 lies on the plane's X axis.</summary>
public readonly record struct Circle
{
    public Circle(Plane plane, double radius)
    {
        ArgumentOutOfRangeException.ThrowIfNegativeOrZero(radius);
        Plane = plane;
        Radius = radius;
    }

    public Plane Plane { get; }
    public double Radius { get; }

    public Point Center => Plane.Origin;

    public double Circumference => 2 * Math.PI * Radius;

    public Point PointAt(double angle) => Plane.PointAt(Radius * Math.Cos(angle), Radius * Math.Sin(angle));

    /// <summary>Unit normal in the circle's plane, pointing away from the centre.</summary>
    public Vector NormalAt(double angle) => Plane.XAxis * Math.Cos(angle) + Plane.YAxis * Math.Sin(angle);

    /// <summary>Angle of the closest point; for a point on the axis, angle 0.</summary>
    public double ClosestParameter(Point point)
    {
        var local = Plane.ToLocal(point);
        return Math.Atan2(local.Y, local.X);
    }

    public Point ClosestPoint(Point point) => PointAt(ClosestParameter(point));
}
