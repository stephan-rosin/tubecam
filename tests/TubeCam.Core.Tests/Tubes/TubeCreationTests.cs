using TubeCam.Core.Geometry;
using TubeCam.Core.Tubes;
using static TubeCam.Core.Tests.Tubes.TubeFixtures;

namespace TubeCam.Core.Tests.Tubes;

public class TubeCreationTests
{
    private const double Tol = 1e-9;

    [Test]
    public void Ellipse_with_equal_semi_axes_within_tolerance_is_a_circle()
    {
        var almostRound = new EllipseContour(new Ellipse(SectionAt(AxisAlongX.From), 25 + DocTolerance / 2, 25));
        var inner = new CircleContour(new Circle(SectionAt(AxisAlongX.From), 20));

        var tube = Tube.Create(AxisAlongX, almostRound, inner, DocTolerance).Value;

        Assert.That(tube.Outer, Is.TypeOf<CircleContour>());
        Assert.That(((CircleContour)tube.Outer).Circle.Radius, Is.EqualTo(25 + DocTolerance / 4).Within(Tol));
    }

    [Test]
    public void Ellipse_with_semi_axes_differing_by_more_than_tolerance_stays_an_ellipse()
    {
        var ellipse = new EllipseContour(new Ellipse(SectionAt(AxisAlongX.From), 25 + 2 * DocTolerance, 25));

        Assert.That(TubeContour.FromEllipse(ellipse.Ellipse, DocTolerance), Is.TypeOf<EllipseContour>());
    }

    [Test]
    public void Start_end_face_is_the_one_nearer_the_world_origin()
    {
        var reversed = new Line(AxisAlongX.To, AxisAlongX.From);
        var tube = Tube.Create(
            reversed,
            new CircleContour(new Circle(SectionAt(reversed.From), 25)),
            new CircleContour(new Circle(SectionAt(reversed.From), 20)),
            DocTolerance).Value;

        Assert.Multiple(() =>
        {
            Assert.That(tube.Frame.Origin.IsEqualTo(new Point(100, 0, 0), Tol), Is.True);
            Assert.That(tube.Frame.XAxis.IsEqualTo(Vector.XAxis, Tol), Is.True);
            Assert.That(tube.Axis.From.IsEqualTo(new Point(100, 0, 0), Tol), Is.True);
            Assert.That(tube.Axis.To.IsEqualTo(new Point(400, 0, 0), Tol), Is.True);
            Assert.That(tube.Length, Is.EqualTo(300).Within(Tol));
        });
    }

    [Test]
    public void Flip_starts_at_the_other_end_face()
    {
        var tube = Circular(flip: true);

        Assert.Multiple(() =>
        {
            Assert.That(tube.Frame.Origin.IsEqualTo(new Point(400, 0, 0), Tol), Is.True);
            Assert.That(tube.Frame.XAxis.IsEqualTo(-Vector.XAxis, Tol), Is.True);
            Assert.That(tube.Outer.Center.IsEqualTo(new Point(400, 0, 0), Tol), Is.True);
        });
    }

    [Test]
    public void Circular_frame_y_is_world_z_projected_into_the_cross_section()
    {
        var axis = new Line(new Point(0, 0, 0), new Point(100, 0, 100));
        var section = new Plane(axis.From, Vector.YAxis, new Vector(-1, 0, 1));
        var tube = Tube.Create(
            axis,
            new CircleContour(new Circle(section, 25)),
            new CircleContour(new Circle(section, 20)),
            DocTolerance).Value;

        Assert.Multiple(() =>
        {
            Assert.That(tube.Frame.YAxis.IsEqualTo(new Vector(-1, 0, 1).Unitize(), Tol), Is.True, tube.Frame.YAxis.ToString());
            Assert.That(tube.Frame.ZAxis.IsEqualTo(Vector.YAxis * -1, Tol), Is.True, tube.Frame.ZAxis.ToString());
        });
    }

    [Test]
    public void Circular_frame_y_falls_back_to_world_y_for_a_vertical_axis()
    {
        var axis = new Line(new Point(0, 0, 10), new Point(0, 0, 310));
        var section = Plane.WorldXY;
        var tube = Tube.Create(
            axis,
            new CircleContour(new Circle(section, 25)),
            new CircleContour(new Circle(section, 20)),
            DocTolerance).Value;

        Assert.Multiple(() =>
        {
            Assert.That(tube.Frame.Origin.IsEqualTo(new Point(0, 0, 10), Tol), Is.True);
            Assert.That(tube.Frame.XAxis.IsEqualTo(Vector.ZAxis, Tol), Is.True);
            Assert.That(tube.Frame.YAxis.IsEqualTo(Vector.YAxis, Tol), Is.True);
        });
    }

    [Test]
    public void Elliptical_frame_y_follows_the_major_semi_axis()
    {
        var tilted = new Plane(AxisAlongX.From, new Vector(0, 1, -1), new Vector(0, 1, 1));
        var outer = new EllipseContour(new Ellipse(tilted, 25, 40));
        var tube = Tube.Create(AxisAlongX, outer, outer.Offset(-3), DocTolerance).Value;

        Assert.Multiple(() =>
        {
            Assert.That(tube.Frame.YAxis.IsEqualTo(new Vector(0, 1, 1).Unitize(), Tol), Is.True, tube.Frame.YAxis.ToString());
            Assert.That(tube.Frame.ZAxis.IsEqualTo(new Vector(0, -1, 1).Unitize(), Tol), Is.True);
        });
    }

    [Test]
    public void Bore_off_the_axis_is_refused_as_non_coaxial()
    {
        var offCenter = SectionAt(new Point(100, 1, 0));
        var result = Tube.Create(
            AxisAlongX,
            new CircleContour(new Circle(SectionAt(AxisAlongX.From), 25)),
            new CircleContour(new Circle(offCenter, 20)),
            DocTolerance);

        Assert.That(result.HasValue, Is.False);
        Assert.That(result.Diagnostics.Single().Message, Does.Contain("not coaxial"));
    }

    [Test]
    public void Bore_reaching_the_outer_contour_is_refused_as_breaking_through()
    {
        var result = Tube.Create(
            AxisAlongX,
            OuterEllipse(),
            new CircleContour(new Circle(SectionAt(AxisAlongX.From), 30)),
            DocTolerance);

        Assert.That(result.HasValue, Is.False);
        Assert.That(result.Diagnostics.Single().Message, Does.Contain("breaks through"));
    }

    [Test]
    public void Contours_sit_on_the_start_end_face()
    {
        var tube = EllipticalWithOffsetBore();

        Assert.Multiple(() =>
        {
            Assert.That(tube.Outer.Center.IsEqualTo(new Point(100, 0, 0), Tol), Is.True);
            Assert.That(tube.Inner, Is.TypeOf<OffsetContour>());
            Assert.That(tube.Inner.PointAt(0).X, Is.EqualTo(100).Within(Tol));
        });
    }
}
