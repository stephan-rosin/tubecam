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

    /// <summary>
    /// The box window x −10..10, z 100..140 whose side near z = 140 is a twisted bilinear face: its Ruling across the
    /// wall at x = −10 runs from z = 140 − <paramref name="twist"/> at y = 10 to z = 140 + twist at y = 40, the one at
    /// x = 10 the other way round. Both families of its isocurves are straight lines; <paramref name="turned"/>
    /// swaps which of them runs along u.
    /// </summary>
    public static Brep TwistedWindow(double twist = 3, bool turned = false)
    {
        var (x0, x1, y0, y1, z0, z1) = (-10.0, 10.0, 10.0, 40.0, 100.0, 140.0);
        var a = new Point3d(x0, y0, z1 - twist);
        var b = new Point3d(x1, y0, z1 + twist);
        var c = new Point3d(x1, y1, z1 - twist);
        var d = new Point3d(x0, y1, z1 + twist);
        Brep Quad(Point3d p, Point3d q, Point3d r, Point3d s) => Brep.CreateFromCornerPoints(p, q, r, s, Tol);
        var (a0, b0, c0, d0) = (new Point3d(x0, y0, z0), new Point3d(x1, y0, z0), new Point3d(x1, y1, z0), new Point3d(x0, y1, z0));
        return Join(
        [
            turned ? Quad(b, c, d, a) : Quad(a, b, c, d),
            Quad(a0, b0, c0, d0),
            Quad(a0, b0, b, a),
            Quad(b0, c0, c, b),
            Quad(c0, d0, d, c),
            Quad(d0, a0, a, d),
        ]);
    }

    /// <summary>A ball through the wall: a doubly curved face.</summary>
    public static Brep Ball() => new Sphere(new Point3d(0, 22.5, 250), 8).ToBrep();

    /// <summary>
    /// A box window x −10..10, z 100..140 whose planar faces lie on surfaces far larger than the faces, as Brep
    /// booleans leave them.
    /// </summary>
    public static Brep TrimmedBoxWindow() =>
        Brep.CreateBooleanIntersection(Box(-10, 10, 10, 40, -1e4, 1e4), Box(-1e4, 1e4, -1e4, 1e4, 100, 140), Tol).Single();

    /// <summary>
    /// The box window x −10..10, z 100..140 cut off at the Tube surfaces, as a modeller leaves a Cut Body that cannot
    /// stick out of the Tube: its caps lie on the cylinders of radius 25 + <paramref name="outerOffset"/> and
    /// 20 + <paramref name="innerOffset"/>.
    /// </summary>
    public static Brep FlushBoxWindow(double outerOffset, double innerOffset) =>
        Brep.CreateBooleanIntersection(BoxWindow(), Prism(300, [Circle(25 + outerOffset), Circle(20 + innerOffset)]), Tol).Single();

    /// <summary>
    /// A window x −5..5, z 140..160 through the +Y wall, chamfered at 45° above a Wall Kink at y = 22.5: faces
    /// x = −5, z = 160, x = 5, z = 140 below the kink, and above it a chamfer face on each side.
    /// </summary>
    public static Brep ChamferedWindow()
    {
        Point3d[] Rectangle(double y, double grow) =>
        [
            new(-5 - grow, y, 140 - grow), new(-5 - grow, y, 160 + grow), new(5 + grow, y, 160 + grow), new(5 + grow, y, 140 - grow),
        ];
        var (bottom, kink, top) = (Rectangle(10, 0), Rectangle(22.5, 0), Rectangle(40, 17.5));
        var faces = new List<Brep>();
        foreach (var (lower, upper) in new[] { (bottom, kink), (kink, top) })
            for (var i = 0; i < 4; i++)
            {
                var j = (i + 1) % 4;
                faces.Add(Brep.CreateFromCornerPoints(lower[i], lower[j], upper[j], upper[i], Tol));
            }
        faces.Add(Brep.CreateFromCornerPoints(bottom[0], bottom[1], bottom[2], bottom[3], Tol));
        faces.Add(Brep.CreateFromCornerPoints(top[0], top[1], top[2], top[3], Tol));
        return Join(faces);
    }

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
