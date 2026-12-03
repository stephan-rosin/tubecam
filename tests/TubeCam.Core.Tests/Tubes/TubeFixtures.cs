using TubeCam.Core.Geometry;
using TubeCam.Core.Tubes;

namespace TubeCam.Core.Tests.Tubes;

/// <summary>Synthetic Tubes along world X from x = 100 to x = 400.</summary>
public static class TubeFixtures
{
    public const double DocTolerance = 0.001;

    public static readonly Line AxisAlongX = new(new Point(100, 0, 0), new Point(400, 0, 0));

    /// <summary>Cross-section plane at <paramref name="center"/>, X along world Y, Y along world Z.</summary>
    public static Plane SectionAt(Point center) => new(center, Vector.YAxis, Vector.ZAxis);

    /// <summary>OD 50, ID 40.</summary>
    public static Tube Circular(bool flip = false) =>
        Tube.Create(
            AxisAlongX,
            new CircleContour(new Circle(SectionAt(AxisAlongX.From), 25)),
            new CircleContour(new Circle(SectionAt(AxisAlongX.From), 20)),
            DocTolerance,
            flip).Value;

    /// <summary>Outer ellipse a = 40 along world Z, b = 25 along world Y; inner ellipse 35 by 20.</summary>
    public static Tube EllipticalWithEllipticalBore() =>
        Tube.Create(
            AxisAlongX,
            OuterEllipse(),
            new EllipseContour(new Ellipse(SectionAt(AxisAlongX.From), 20, 35)),
            DocTolerance).Value;

    /// <summary>Outer ellipse a = 40 along world Z, b = 25 along world Y; inner contour 3 mm inward.</summary>
    public static Tube EllipticalWithOffsetBore() =>
        Tube.Create(AxisAlongX, OuterEllipse(), OuterEllipse().Offset(-3), DocTolerance).Value;

    public static EllipseContour OuterEllipse() => new(new Ellipse(SectionAt(AxisAlongX.From), 25, 40));
}
