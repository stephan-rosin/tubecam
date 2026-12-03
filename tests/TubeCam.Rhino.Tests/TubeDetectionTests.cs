using Rhino.Geometry;
using Rhino.Testing.Fixtures;
using TubeCam.Core.Tubes;
using static TubeCam.Rhino.Tests.TubeBreps;
using CorePoint = TubeCam.Core.Geometry.Point;
using CoreVector = TubeCam.Core.Geometry.Vector;

namespace TubeCam.Rhino.Tests;

[RhinoTestFixture]
public class TubeDetectionTests
{
    private const double Close = 1e-3;

    [Test]
    public void Circular_tube_gives_its_axis_contours_and_frame()
    {
        var direction = new Vector3d(1, 2, 0.5);
        var brep = Placed(Prism(310, [Circle(25.5), Circle(20.5)]), new Point3d(50, 20, 10), direction);
        direction.Unitize();
        // A Rhino struct captured by an assertion lambda ends up in a closure class whose layout needs RhinoCommon
        // before Rhino.Testing has loaded it, and NUnit then fails to load the whole assembly.
        var expectedX = RhinoConvert.ToCore(direction);

        var result = TubeDetection.Detect(brep, Tol);

        Assert.That(result.HasValue, Is.True, string.Join("; ", result.Diagnostics.Select(d => d.Message)));
        var tube = result.Value;
        Assert.Multiple(() =>
        {
            Assert.That(tube.Outer, Is.TypeOf<CircleContour>());
            Assert.That(((CircleContour)tube.Outer).Circle.Radius, Is.EqualTo(25.5).Within(Close));
            Assert.That(((CircleContour)tube.Inner).Circle.Radius, Is.EqualTo(20.5).Within(Close));
            Assert.That(tube.Length, Is.EqualTo(310).Within(Close));
            Assert.That(tube.Frame.Origin.IsEqualTo(new CorePoint(50, 20, 10), Close), Is.True, tube.Frame.Origin.ToString());
            Assert.That(tube.Frame.XAxis.IsEqualTo(expectedX, 1e-6), Is.True);
            Assert.That(tube.Frame.YAxis.Dot(CoreVector.ZAxis), Is.GreaterThan(0));
            Assert.That(tube.WallThickness(tube.Frame.Origin + tube.Frame.YAxis * 25.5), Is.EqualTo(5).Within(Close));
        });
    }

    [Test]
    public void Flip_moves_the_frame_to_the_far_end_face()
    {
        var brep = Placed(Prism(310, [Circle(25.5), Circle(20.5)]), new Point3d(50, 20, 10), Vector3d.XAxis);

        var tube = TubeDetection.Detect(brep, Tol, flip: true).Value;

        Assert.Multiple(() =>
        {
            Assert.That(tube.Frame.Origin.IsEqualTo(new CorePoint(360, 20, 10), Close), Is.True, tube.Frame.Origin.ToString());
            Assert.That(tube.Frame.XAxis.IsEqualTo(-CoreVector.XAxis, 1e-6), Is.True);
        });
    }

    [Test]
    public void Elliptical_tube_with_elliptical_bore()
    {
        var brep = Prism(200, [Ellipse(40, 25), Ellipse(34, 19)]);

        var tube = TubeDetection.Detect(brep, Tol).Value;

        Assert.Multiple(() =>
        {
            Assert.That(tube.Outer, Is.TypeOf<EllipseContour>());
            Assert.That(tube.Inner, Is.TypeOf<EllipseContour>());
            Assert.That(((EllipseContour)tube.Outer).Ellipse.A, Is.EqualTo(40).Within(Close));
            Assert.That(((EllipseContour)tube.Outer).Ellipse.B, Is.EqualTo(25).Within(Close));
            Assert.That(((EllipseContour)tube.Inner).Ellipse.A, Is.EqualTo(34).Within(Close));
            Assert.That(Math.Abs(tube.Frame.YAxis.X), Is.EqualTo(1).Within(1e-6), "Y along the major semi-axis");
            Assert.That(tube.WallThickness(new CorePoint(0, 25, 100)), Is.EqualTo(6).Within(Close));
        });
    }

    [Test]
    public void Elliptical_tube_with_normal_offset_bore()
    {
        var outer = Ellipse(40, 25);
        var brep = Prism(200, [outer, InwardOffset(outer, 3)]);

        var tube = TubeDetection.Detect(brep, Tol).Value;

        Assert.Multiple(() =>
        {
            Assert.That(tube.Inner, Is.TypeOf<OffsetContour>());
            Assert.That(((OffsetContour)tube.Inner).Distance, Is.EqualTo(-3).Within(Close));
            Assert.That(tube.WallThickness(new CorePoint(28, 18, 100)), Is.EqualTo(3).Within(Close));
        });
    }

    [Test]
    public void Outer_and_inner_surface_split_into_several_faces()
    {
        var brep = Prism(150, [SplitCircle(25.5), SplitCircle(20.5)]);
        Assume.That(brep.Faces.Count, Is.EqualTo(6));

        var tube = TubeDetection.Detect(brep, Tol).Value;

        Assert.That(((CircleContour)tube.Outer).Circle.Radius, Is.EqualTo(25.5).Within(Close));
        Assert.That(((CircleContour)tube.Inner).Circle.Radius, Is.EqualTo(20.5).Within(Close));
    }

    [Test]
    public void Open_solid_is_refused()
    {
        var brep = Prism(100, [Circle(25), Circle(20)], capTop: false);

        AssertRefused(brep, "not a closed solid");
    }

    [Test]
    public void Solid_bar_is_refused_as_having_no_cavity()
    {
        AssertRefused(Prism(100, [Circle(25)]), "no bore");
    }

    [Test]
    public void Two_bores_are_refused()
    {
        AssertRefused(Prism(100, [Circle(25), Circle(8, -10), Circle(8, 10)]), "more than one");
    }

    [Test]
    public void Bent_tube_is_refused()
    {
        var rail = new ArcCurve(new Arc(new Point3d(0, 0, 0), new Point3d(100, 40, 0), new Point3d(200, 0, 0)));
        var bent = Brep.CreateThickPipe(rail, 20, 25, false, PipeCapMode.Flat, true, Tol, 0.01).Single();

        AssertRefused(bent, "not straight");
    }

    [Test]
    public void Conical_tube_is_refused_as_varying_cross_section()
    {
        var bottom = Circle(25);
        var top = new ArcCurve(new Circle(new Plane(new Point3d(0, 0, 100), Vector3d.ZAxis), 30));
        var cone = Brep.CreateFromLoft([bottom, top], Point3d.Unset, Point3d.Unset, LoftType.Straight, false).Single();
        var bore = Surface.CreateExtrusion(Circle(20), Vector3d.ZAxis * 100).ToBrep();
        var topBore = Circle(20);
        topBore.Translate(0, 0, 100);
        var caps = Brep.CreatePlanarBreps([bottom, Circle(20)], Tol).Concat(Brep.CreatePlanarBreps([top, topBore], Tol));

        AssertRefused(Join([cone, bore, .. caps]), "varies along the axis");
    }

    [Test]
    public void Rectangular_tube_is_refused_for_its_outer_contour()
    {
        AssertRefused(Prism(100, [Rectangle(60, 40), Rectangle(50, 30)]), "outer contour is neither");
    }

    [Test]
    public void Square_outer_contour_around_a_round_bore_is_refused()
    {
        AssertRefused(Prism(100, [Rectangle(60, 60), Circle(20)]), "outer contour is neither");
    }

    [Test]
    public void Rectangular_bore_is_refused_as_inner_contour_not_allowed()
    {
        AssertRefused(Prism(100, [Circle(30), Rectangle(20, 20)]), "inner contour is not allowed");
    }

    [Test]
    public void Off_centre_bore_is_refused_as_non_coaxial()
    {
        AssertRefused(Prism(100, [Circle(25), Circle(18, 2, 0)]), "not coaxial");
    }

    [Test]
    public void Bore_breaking_through_the_outer_contour_is_refused()
    {
        var c = Curve.CreateBooleanDifference(Circle(25), Circle(20, 8, 0), Tol).Single();

        AssertRefused(Prism(100, [c]), "breaks through");
    }

    [Test]
    public void Contours_convert_to_rhino_curves_on_the_start_end_face()
    {
        var outer = Ellipse(40, 25);
        var tube = TubeDetection.Detect(Prism(200, [outer, InwardOffset(outer, 3)]), Tol).Value;

        var inner = RhinoConvert.ToCurve(tube.Inner);
        var points = inner.DivideByCount(50, true).Select(t => RhinoConvert.ToCore(inner.PointAt(t)));

        Assert.Multiple(() =>
        {
            Assert.That(inner.IsClosed, Is.True);
            Assert.That(ContourFit.MaxDeviation(tube.Inner, points), Is.LessThan(Tol));
            Assert.That(RhinoConvert.ToCurve(tube.Outer).TryGetEllipse(out _, Tol), Is.True);
        });
    }

    private static void AssertRefused(Brep brep, string reason)
    {
        var result = TubeDetection.Detect(brep, Tol);

        Assert.That(result.HasValue, Is.False, "detected a Tube");
        Assert.That(result.Diagnostics.Select(d => d.Message), Has.Some.Contains(reason));
    }
}
