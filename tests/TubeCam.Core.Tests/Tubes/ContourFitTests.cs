using TubeCam.Core.Geometry;
using TubeCam.Core.Tubes;
using static TubeCam.Core.Tests.Tubes.TubeFixtures;

namespace TubeCam.Core.Tests.Tubes;

public class ContourFitTests
{
    private static readonly Plane Section = SectionAt(new Point(250, 3, -2));

    private static List<Point> Sample(Func<double, Point> at, int count = 97) =>
        Enumerable.Range(0, count).Select(i => at(2 * Math.PI * i / count)).ToList();

    [Test]
    public void Points_on_a_rotated_ellipse_fit_that_ellipse()
    {
        var rotated = new Plane(Section.Origin, new Vector(0, 3, 4), new Vector(0, -4, 3));
        var points = Sample(t => rotated.PointAt(18 * Math.Cos(t), 31 * Math.Sin(t)));

        var fit = ContourFit.FitCircleOrEllipse(points, Section, DocTolerance);

        Assert.That(fit, Is.TypeOf<EllipseContour>());
        var ellipse = ((EllipseContour)fit!).Ellipse;
        Assert.Multiple(() =>
        {
            Assert.That(ellipse.A, Is.EqualTo(31).Within(1e-6));
            Assert.That(ellipse.B, Is.EqualTo(18).Within(1e-6));
            Assert.That(ellipse.Center.IsEqualTo(Section.Origin, 1e-6), Is.True);
            Assert.That(Math.Abs(ellipse.Plane.XAxis.Dot(new Vector(0, -0.8, 0.6))), Is.EqualTo(1).Within(1e-9));
        });
    }

    [Test]
    public void Points_on_a_circle_fit_a_circle()
    {
        var points = Sample(t => Section.PointAt(20.5 * Math.Cos(t), 20.5 * Math.Sin(t)));

        var fit = ContourFit.FitCircleOrEllipse(points, Section, DocTolerance);

        Assert.That(fit, Is.TypeOf<CircleContour>());
        Assert.That(((CircleContour)fit!).Circle.Radius, Is.EqualTo(20.5).Within(1e-6));
    }

    [Test]
    public void Points_on_a_rectangle_fit_neither_circle_nor_ellipse()
    {
        var corners = new[] { (-30.0, -20.0), (30.0, -20.0), (30.0, 20.0), (-30.0, 20.0) };
        var points = new List<Point>();
        for (var c = 0; c < 4; c++)
        {
            var (x0, y0) = corners[c];
            var (x1, y1) = corners[(c + 1) % 4];
            for (var i = 0; i < 25; i++)
                points.Add(Section.PointAt(x0 + (x1 - x0) * i / 25, y0 + (y1 - y0) * i / 25));
        }

        Assert.That(ContourFit.FitCircleOrEllipse(points, Section, DocTolerance), Is.Null);
    }

    [Test]
    public void Inner_points_at_constant_normal_distance_fit_the_offset_of_the_outer_contour()
    {
        var outer = new EllipseContour(new Ellipse(Section, 40, 25));
        var inner = outer.Offset(-3);
        var points = Sample(inner.PointAt);

        var fit = ContourFit.FitInner(points, outer, DocTolerance);

        Assert.That(fit, Is.TypeOf<OffsetContour>());
        Assert.That(((OffsetContour)fit!).Distance, Is.EqualTo(-3).Within(1e-6));
    }

    [Test]
    public void Inner_points_on_an_ellipse_fit_that_ellipse()
    {
        var outer = new EllipseContour(new Ellipse(Section, 40, 25));
        var points = Sample(t => Section.PointAt(35 * Math.Cos(t), 20 * Math.Sin(t)));

        var fit = ContourFit.FitInner(points, outer, DocTolerance);

        Assert.That(fit, Is.TypeOf<EllipseContour>());
    }

    [Test]
    public void Square_inner_points_fit_no_allowed_inner_contour()
    {
        var outer = new CircleContour(new Circle(Section, 30));
        var points = new List<Point>();
        for (var i = 0; i < 100; i++)
        {
            var s = -10 + 20.0 * (i % 25) / 25;
            points.Add((i / 25) switch
            {
                0 => Section.PointAt(s, -10),
                1 => Section.PointAt(10, s),
                2 => Section.PointAt(-s, 10),
                _ => Section.PointAt(-10, -s),
            });
        }

        Assert.That(ContourFit.FitInner(points, outer, DocTolerance), Is.Null);
    }
}
