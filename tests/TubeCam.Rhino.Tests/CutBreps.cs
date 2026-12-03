using Rhino.Geometry;
using static TubeCam.Rhino.Tests.TubeBreps;

namespace TubeCam.Rhino.Tests;

/// <summary>
/// A Tube along world Z from z = 0 to 300, OD 50, ID 40, and Cut Bodies through its wall on the +Y side
/// (outer surface at y = 25, inner at y = 20 on the Y axis).
/// </summary>
public static class CutBreps
{
    public static Brep Tube() => Prism(300, [Circle(25), Circle(20)]);

    public static Brep Box(double x0, double x1, double y0, double y1, double z0, double z1) =>
        Brep.CreateFromBox(new BoundingBox(x0, y0, z0, x1, y1, z1));

    /// <summary>A window x −10..10, z 100..140 through the +Y wall.</summary>
    public static Brep BoxWindow() => Box(-10, 10, 10, 40, 100, 140);

    /// <summary>A notch x −5..5 from the start end face up to z = 30 through the +Y wall.</summary>
    public static Brep EndNotch() => Box(-5, 5, 10, 40, -10, 30);

    /// <summary>A slot along Z, width 12, round ends centred at z = 130 and 170: two planes and two half cylinders.</summary>
    public static Brep Slot()
    {
        Point3d P(double x, double z) => new(x, 10, z);
        var segments = new Curve[]
        {
            new LineCurve(P(-6, 130), P(-6, 170)),
            new ArcCurve(new Arc(P(-6, 170), P(0, 176), P(6, 170))),
            new LineCurve(P(6, 170), P(6, 130)),
            new ArcCurve(new Arc(P(6, 130), P(0, 124), P(-6, 130))),
        };
        return ExtrudedAlongY(segments, 30);
    }

    /// <summary>A round hole of radius 6 at z = 150 along Y: one closed cylindrical face.</summary>
    public static Brep RoundHole() =>
        new Cylinder(new Circle(new Plane(new Point3d(0, 10, 150), Vector3d.YAxis), 6), 30).ToBrep(true, true);

    /// <summary>
    /// A saddle notch at the start end face: a cylinder of radius 15 along Y whose axis lies in the end face,
    /// with its seam below the Tube's end.
    /// </summary>
    public static Brep SaddleNotch()
    {
        // X axis −Z puts the seam at z = −15; the normal X × Y = −Y runs the cylinder from y = 40 to y = 10.
        var plane = new Plane(new Point3d(0, 40, 0), -Vector3d.ZAxis, Vector3d.XAxis);
        return new Cylinder(new Circle(plane, 15), 30).ToBrep(true, true);
    }

    /// <summary>A cone with its apex in the bore at y = 5 and its base outside at y = 40: one conical face.</summary>
    public static Brep ConicalHole() =>
        new Cone(new Plane(new Point3d(0, 5, 200), Vector3d.YAxis), 35, 9).ToBrep(true);

    /// <summary>A ball through the wall: a doubly curved face.</summary>
    public static Brep Ball() => new Sphere(new Point3d(0, 22.5, 250), 8).ToBrep();

    /// <summary>A closed profile at y = 10 extruded along +Y, one face per segment, with planar caps.</summary>
    private static Brep ExtrudedAlongY(Curve[] segments, double length)
    {
        var profile = Curve.JoinCurves(segments, Tol).Single();
        var pieces = segments.Select(s => Surface.CreateExtrusion(s, Vector3d.YAxis * length).ToBrep()).ToList();
        var top = profile.DuplicateCurve();
        top.Translate(0, length, 0);
        pieces.AddRange(Brep.CreatePlanarBreps([profile], Tol));
        pieces.AddRange(Brep.CreatePlanarBreps([top], Tol));
        return Join(pieces);
    }
}
