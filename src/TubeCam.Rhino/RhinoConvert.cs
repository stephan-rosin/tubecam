using Rhino.Geometry;
using TubeCam.Core.Tubes;
using CoreLine = TubeCam.Core.Geometry.Line;
using CorePlane = TubeCam.Core.Geometry.Plane;
using CorePoint = TubeCam.Core.Geometry.Point;
using CoreVector = TubeCam.Core.Geometry.Vector;

namespace TubeCam.Rhino;

/// <summary>Converts between core geometry and RhinoCommon geometry.</summary>
public static class RhinoConvert
{
    private const int OffsetContourSamples = 256;

    public static CorePoint ToCore(Point3d p) => new(p.X, p.Y, p.Z);

    public static CoreVector ToCore(Vector3d v) => new(v.X, v.Y, v.Z);

    public static CorePlane ToCore(Plane plane) => new(ToCore(plane.Origin), ToCore(plane.XAxis), ToCore(plane.YAxis));

    public static Point3d ToRhino(CorePoint p) => new(p.X, p.Y, p.Z);

    public static Vector3d ToRhino(CoreVector v) => new(v.X, v.Y, v.Z);

    public static Plane ToRhino(CorePlane plane) =>
        new(ToRhino(plane.Origin), ToRhino(plane.XAxis), ToRhino(plane.YAxis));

    public static Line ToRhino(CoreLine line) => new(ToRhino(line.From), ToRhino(line.To));

    /// <summary>A circle or ellipse as such; an offset contour as a periodic curve through dense samples.</summary>
    public static Curve ToCurve(TubeContour contour) => contour switch
    {
        CircleContour c => new ArcCurve(new Circle(ToRhino(c.Plane), c.Circle.Radius)),
        EllipseContour e => new Ellipse(ToRhino(e.Plane), e.Ellipse.A, e.Ellipse.B).ToNurbsCurve(),
        _ => Interpolated(contour),
    };

    private static Curve Interpolated(TubeContour contour)
    {
        var points = contour.Sample(OffsetContourSamples).Select(ToRhino).ToList();
        // Rhino closes a periodic interpolation only when the last point repeats the first.
        points.Add(points[0]);
        return Curve.CreateInterpolatedCurve(points, 3, CurveKnotStyle.ChordPeriodic);
    }
}
