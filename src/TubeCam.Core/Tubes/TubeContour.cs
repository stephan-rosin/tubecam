using TubeCam.Core.Geometry;

namespace TubeCam.Core.Tubes;

/// <summary>
/// A closed, convex cross-section curve of a <see cref="Tube"/> in a plane normal to the axis. Points given
/// to its queries are projected into that plane first. The parameter runs over [0, 2π).
/// </summary>
public abstract class TubeContour
{
    private protected TubeContour()
    {
    }

    /// <summary>The cross-section plane; its origin is the contour's centre.</summary>
    public abstract Plane Plane { get; }

    public Point Center => Plane.Origin;

    public abstract Point PointAt(double t);

    /// <summary>Unit outward normal in the contour's plane.</summary>
    public abstract Vector NormalAt(double t);

    public abstract double ClosestParameter(Point point);

    public Point ClosestPoint(Point point) => PointAt(ClosestParameter(point));

    /// <summary>In-plane distance to the contour, negative inside.</summary>
    public abstract double SignedDistance(Point point);

    /// <summary>The contour moved by <paramref name="distance"/> along its normal, positive outward.</summary>
    public abstract TubeContour Offset(double distance);

    /// <summary>The same contour with its centre moved to <paramref name="center"/>.</summary>
    public abstract TubeContour MoveTo(Point center);

    /// <summary>
    /// Distance from <paramref name="origin"/> along the in-plane part of <paramref name="direction"/> to the
    /// contour, or null when the ray misses it.
    /// </summary>
    public double? DistanceAlongRay(Point origin, Vector direction)
    {
        var start = Plane.ClosestPoint(origin);
        var u = direction.ProjectPerpendicularTo(Plane.ZAxis).Unitize();
        var reach = 4 * (Math.Abs(SignedDistance(start)) + (start - Center).Length + 1);
        var s = 0.0;
        // Sphere tracing: the signed distance never exceeds the true distance to the contour, so stepping by it
        // cannot jump over the contour.
        for (var i = 0; i < 10_000 && s < reach; i++)
        {
            var d = Math.Abs(SignedDistance(start + u * s));
            if (d < 1e-10) return s;
            s += d;
        }
        return null;
    }

    public IReadOnlyList<Point> Sample(int count) =>
        Enumerable.Range(0, count).Select(i => PointAt(2 * Math.PI * i / count)).ToArray();

    /// <summary>A circle when the semi-axes are equal within <paramref name="tolerance"/>, otherwise the ellipse.</summary>
    public static TubeContour FromEllipse(Ellipse ellipse, double tolerance) =>
        Math.Abs(ellipse.A - ellipse.B) <= tolerance
            ? new CircleContour(new Circle(ellipse.Plane, (ellipse.A + ellipse.B) / 2))
            : new EllipseContour(ellipse);
}

public sealed class CircleContour(Circle circle) : TubeContour
{
    public Circle Circle { get; } = circle;

    public override Plane Plane => Circle.Plane;

    public override Point PointAt(double t) => Circle.PointAt(t);

    public override Vector NormalAt(double t) => Circle.NormalAt(t);

    public override double ClosestParameter(Point point) => Circle.ClosestParameter(point);

    public override double SignedDistance(Point point)
    {
        var local = Plane.ToLocal(point);
        return Math.Sqrt(local.X * local.X + local.Y * local.Y) - Circle.Radius;
    }

    public override TubeContour Offset(double distance) => new CircleContour(new Circle(Plane, Circle.Radius + distance));

    public override TubeContour MoveTo(Point center) =>
        new CircleContour(new Circle(new Plane(center, Plane.XAxis, Plane.YAxis), Circle.Radius));
}

public sealed class EllipseContour(Ellipse ellipse) : TubeContour
{
    public Ellipse Ellipse { get; } = ellipse;

    public override Plane Plane => Ellipse.Plane;

    public override Point PointAt(double t) => Ellipse.PointAt(t);

    public override Vector NormalAt(double t) => Ellipse.NormalAt(t);

    public override double ClosestParameter(Point point) => Ellipse.ClosestParameter(point);

    public override double SignedDistance(Point point)
    {
        var projected = Plane.ClosestPoint(point);
        var distance = projected.DistanceTo(ClosestPoint(projected));
        var local = Plane.ToLocal(projected);
        var inside = Math.Pow(local.X / Ellipse.A, 2) + Math.Pow(local.Y / Ellipse.B, 2) < 1;
        return inside ? -distance : distance;
    }

    public override TubeContour Offset(double distance) => new OffsetContour(this, distance);

    public override TubeContour MoveTo(Point center) =>
        new EllipseContour(new Ellipse(new Plane(center, Plane.XAxis, Plane.YAxis), Ellipse.A, Ellipse.B));
}

/// <summary>
/// The constant normal offset of an ellipse, e.g. the inner contour of an elliptical Tube formed from round tube.
/// Exact as long as an inward offset stays below the ellipse's smallest radius of curvature.
/// </summary>
public sealed class OffsetContour : TubeContour
{
    internal OffsetContour(EllipseContour @base, double distance)
    {
        Base = @base;
        Distance = distance;
    }

    public EllipseContour Base { get; }

    /// <summary>Offset along the base's normal, positive outward.</summary>
    public double Distance { get; }

    public override Plane Plane => Base.Plane;

    public override Point PointAt(double t) => Base.PointAt(t) + Base.NormalAt(t) * Distance;

    public override Vector NormalAt(double t) => Base.NormalAt(t);

    public override double ClosestParameter(Point point) => Base.ClosestParameter(point);

    public override double SignedDistance(Point point) => Base.SignedDistance(point) - Distance;

    public override TubeContour Offset(double distance) => new OffsetContour(Base, Distance + distance);

    public override TubeContour MoveTo(Point center) => new OffsetContour((EllipseContour)Base.MoveTo(center), Distance);
}
