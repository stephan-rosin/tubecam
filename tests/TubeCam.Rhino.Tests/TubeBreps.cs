using Rhino.Geometry;

namespace TubeCam.Rhino.Tests;

/// <summary>Tube-like solids built in code, profiles in world XY, extruded along +Z unless stated.</summary>
public static class TubeBreps
{
    public const double Tol = 0.001;

    public static Curve Circle(double radius, double x = 0, double y = 0) =>
        new ArcCurve(new Circle(new Point3d(x, y, 0), radius));

    /// <summary>Major semi-axis <paramref name="a"/> along world X.</summary>
    public static Curve Ellipse(double a, double b) => new Ellipse(Plane.WorldXY, a, b).ToNurbsCurve();

    /// <summary>A circle made of two half arcs, as in a STEP import.</summary>
    public static Curve SplitCircle(double radius)
    {
        var circle = new Circle(radius);
        var halves = new Curve[] { new ArcCurve(new Arc(circle, new Interval(0, Math.PI))), new ArcCurve(new Arc(circle, new Interval(Math.PI, 2 * Math.PI))) };
        return Curve.JoinCurves(halves, Tol).Single();
    }

    public static Curve Rectangle(double width, double height) =>
        new Rectangle3d(Plane.WorldXY, new Interval(-width / 2, width / 2), new Interval(-height / 2, height / 2)).ToNurbsCurve();

    /// <summary>The inward constant normal offset of a closed planar curve.</summary>
    public static Curve InwardOffset(Curve curve, double distance)
    {
        var candidates = new[] { distance, -distance }
            .SelectMany(d => curve.Offset(Plane.WorldXY, d, Tol / 10, CurveOffsetCornerStyle.None) ?? [])
            .Where(c => c.IsClosed);
        return candidates.OrderBy(c => c.GetLength()).First();
    }

    /// <summary>
    /// Every segment of every profile becomes its own lateral face; planar caps at z = 0 and z = length
    /// unless <paramref name="capTop"/> is false.
    /// </summary>
    public static Brep Prism(double length, Curve[] profiles, bool capTop = true)
    {
        var pieces = new List<Brep>();
        foreach (var profile in profiles)
            foreach (var segment in profile.DuplicateSegments().DefaultIfEmpty(profile))
                pieces.Add(Surface.CreateExtrusion(segment, Vector3d.ZAxis * length).ToBrep());
        pieces.AddRange(Brep.CreatePlanarBreps(profiles, Tol));
        if (capTop)
        {
            var top = profiles.Select(p => { var c = p.DuplicateCurve(); c.Translate(0, 0, length); return c; });
            pieces.AddRange(Brep.CreatePlanarBreps(top, Tol));
        }
        return Join(pieces);
    }

    public static Brep Join(IEnumerable<Brep> pieces)
    {
        var joined = Brep.JoinBreps(pieces, Tol).Single();
        if (joined.SolidOrientation == BrepSolidOrientation.Inward) joined.Flip();
        return joined;
    }

    /// <summary>The solid moved so that its local +Z axis runs from <paramref name="start"/> along <paramref name="direction"/>.</summary>
    public static Brep Placed(Brep brep, Point3d start, Vector3d direction)
    {
        var placed = brep.DuplicateBrep();
        var target = new Plane(start, direction);
        placed.Transform(Transform.PlaneToPlane(Plane.WorldXY, target));
        return placed;
    }
}
