using TubeCam.Core.Diagnostics;
using TubeCam.Core.Geometry;

namespace TubeCam.Core.Tubes;

/// <summary>
/// The straight, thick-walled workpiece: an outer and an inner contour swept along a straight axis between two
/// end faces. Both contours lie on the start end face, in the plane of the <see cref="Frame"/>'s Y and Z.
/// </summary>
public sealed class Tube
{
    private const int BreakThroughSamples = 360;

    private Tube(Plane frame, double length, TubeContour outer, TubeContour inner)
    {
        Frame = frame;
        Length = length;
        Outer = outer;
        Inner = inner;
    }

    /// <summary>
    /// Origin on the axis at the centre of the start end face, X along the axis into the Tube, Y along the major
    /// semi-axis (for a circle: world Z projected into the cross-section, or world Y for a vertical axis).
    /// </summary>
    public Plane Frame { get; }

    /// <summary>From the centre of the start end face to the centre of the other end face.</summary>
    public Line Axis => new(Frame.Origin, Frame.Origin + Frame.XAxis * Length);

    public double Length { get; }

    /// <summary>A <see cref="CircleContour"/> or an <see cref="EllipseContour"/>.</summary>
    public TubeContour Outer { get; }

    /// <summary>A circle, an ellipse, or an <see cref="OffsetContour"/> of the outer contour.</summary>
    public TubeContour Inner { get; }

    /// <param name="axis">Joins the centres of the two end faces, in either order.</param>
    /// <param name="outer">A circle or ellipse in a plane normal to the axis, centred on it.</param>
    /// <param name="inner">A circle or ellipse in a plane normal to the axis, or an offset of <paramref name="outer"/>.</param>
    /// <param name="flip">Start at the end face farther from the world origin.</param>
    public static Result<Tube> Create(Line axis, TubeContour outer, TubeContour inner, double tolerance, bool flip = false)
    {
        if (outer is OffsetContour)
            throw new ArgumentException("The outer contour must be a circle or an ellipse.", nameof(outer));

        var fromIsNearer = axis.From.DistanceTo(Point.Origin) <= axis.To.DistanceTo(Point.Origin);
        var (start, end) = fromIsNearer != flip ? (axis.From, axis.To) : (axis.To, axis.From);
        var x = (end - start).Unitize();

        var offAxis = (inner.Center - outer.Center).ProjectPerpendicularTo(x).Length;
        if (offAxis > tolerance) return Result<Tube>.Failure(TubeErrors.NonCoaxialBore(offAxis));

        var placedOuter = PlaceOuter(Normalise(outer, tolerance), start, x);
        var placedInner = inner switch
        {
            OffsetContour offset => placedOuter.Offset(offset.Distance),
            _ => PlaceInner(Normalise(inner, tolerance), start, x),
        };

        if (placedInner.Sample(BreakThroughSamples).Any(p => placedOuter.SignedDistance(p) > -tolerance))
            return Result<Tube>.Failure(TubeErrors.BoreBreaksThrough);

        var frame = new Plane(start, x, placedOuter.Plane.XAxis);
        return Result<Tube>.Success(new Tube(frame, start.DistanceTo(end), placedOuter, placedInner));
    }

    /// <summary>Outward normal of the outer contour at the point's closest outer point, perpendicular to the axis.</summary>
    public Vector WallNormal(Point point) => Outer.NormalAt(Outer.ClosestParameter(point));

    /// <summary>
    /// Distance from the outer contour point closest to <paramref name="point"/>, along the inward Wall Normal,
    /// to the inner contour.
    /// </summary>
    public double WallThickness(Point point)
    {
        var t = Outer.ClosestParameter(point);
        return Inner.DistanceAlongRay(Outer.PointAt(t), -Outer.NormalAt(t))
            ?? throw new InvalidOperationException("The inward Wall Normal misses the inner contour.");
    }

    /// <summary>Whether the point lies in the wall material, boundary included.</summary>
    public bool IsInsideWall(Point point)
    {
        var along = (point - Frame.Origin).Dot(Frame.XAxis);
        return along >= 0 && along <= Length
            && Outer.SignedDistance(point) <= 0
            && Inner.SignedDistance(point) >= 0;
    }

    /// <summary>The outer contour moved by <paramref name="distance"/> along the Wall Normal, positive outward.</summary>
    public TubeContour OffsetOuter(double distance) => Outer.Offset(distance);

    /// <summary>
    /// Whether <paramref name="other"/> is this Tube or one with the same frame, length and contours, as two Tube
    /// components on the same Brep give.
    /// </summary>
    public bool IsSameAs(Tube other)
    {
        if (ReferenceEquals(this, other)) return true;
        const double tolerance = 1e-9;
        bool Near(Point p, Point q) => p.DistanceTo(q) <= tolerance;
        bool NearV(Vector u, Vector v) => (u - v).Length <= tolerance;
        return Near(Frame.Origin, other.Frame.Origin)
            && NearV(Frame.XAxis, other.Frame.XAxis)
            && NearV(Frame.YAxis, other.Frame.YAxis)
            && Math.Abs(Length - other.Length) <= tolerance
            && Outer.Sample(16).Zip(other.Outer.Sample(16)).All(p => Near(p.First, p.Second))
            && Inner.Sample(16).Zip(other.Inner.Sample(16)).All(p => Near(p.First, p.Second));
    }

    private static TubeContour Normalise(TubeContour contour, double tolerance) =>
        contour is EllipseContour e ? TubeContour.FromEllipse(e.Ellipse, tolerance) : contour;

    private static TubeContour PlaceOuter(TubeContour outer, Point start, Vector x)
    {
        switch (outer)
        {
            case CircleContour c:
                return new CircleContour(new Circle(CrossSection(start, x, CircleFrameY(x)), c.Circle.Radius));
            case EllipseContour e:
                var (major, a, b) = MajorAxis(e.Ellipse, x);
                var reference = CircleFrameY(x);
                var side = major.Dot(reference);
                // A major axis at right angles to the reference gets its sign from the reference turned by 90°.
                if (Math.Abs(side) < 1e-9) side = major.Dot(reference.Cross(x));
                var y = side < 0 ? -major : major;
                return new EllipseContour(new Ellipse(CrossSection(start, x, y), a, b));
            default:
                throw new ArgumentException("The outer contour must be a circle or an ellipse.", nameof(outer));
        }
    }

    private static TubeContour PlaceInner(TubeContour inner, Point start, Vector x)
    {
        switch (inner)
        {
            case CircleContour c:
                return new CircleContour(new Circle(CrossSection(start, x, CircleFrameY(x)), c.Circle.Radius));
            case EllipseContour e:
                var (major, a, b) = MajorAxis(e.Ellipse, x);
                return new EllipseContour(new Ellipse(CrossSection(start, x, major), a, b));
            default:
                throw new ArgumentException("Unknown inner contour.", nameof(inner));
        }
    }

    /// <summary>A plane whose X is <paramref name="y"/> and whose normal is the axis direction.</summary>
    private static Plane CrossSection(Point origin, Vector axis, Vector y) => new(origin, y, axis.Cross(y));

    private static (Vector Major, double A, double B) MajorAxis(Ellipse ellipse, Vector axis)
    {
        var (direction, a, b) = ellipse.A >= ellipse.B
            ? (ellipse.Plane.XAxis, ellipse.A, ellipse.B)
            : (ellipse.Plane.YAxis, ellipse.B, ellipse.A);
        return (direction.ProjectPerpendicularTo(axis).Unitize(), a, b);
    }

    private static Vector CircleFrameY(Vector axis)
    {
        var projectedZ = Vector.ZAxis.ProjectPerpendicularTo(axis);
        // Below this the axis is vertical for every practical purpose and world Z gives no direction.
        return projectedZ.Length > 1e-9
            ? projectedZ.Unitize()
            : Vector.YAxis.ProjectPerpendicularTo(axis).Unitize();
    }
}
