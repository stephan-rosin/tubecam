using TubeCam.Core.Geometry;

namespace TubeCam.Core.Tests.Geometry;

public class CircleEllipseTests
{
    private const double Tol = 1e-9;

    private static readonly Plane Tilted = new(new Point(5, -3, 2), new Vector(0, 1, 1), new Vector(1, 0, 0));

    [Test]
    public void Circle_point_and_outward_normal_at_angle()
    {
        var circle = new Circle(Plane.WorldXY, 25.5);

        Assert.Multiple(() =>
        {
            Assert.That(circle.PointAt(Math.PI / 2).IsEqualTo(new Point(0, 25.5, 0), Tol), Is.True);
            Assert.That(circle.NormalAt(Math.PI).IsEqualTo(-Vector.XAxis, Tol), Is.True);
            Assert.That(circle.Circumference, Is.EqualTo(51 * Math.PI).Within(Tol));
        });
    }

    [Test]
    public void Circle_closest_point_is_radial_after_projection_into_its_plane()
    {
        var circle = new Circle(Tilted, 10);
        var target = Tilted.PointAt(3, 4, 7);

        var closest = circle.ClosestPoint(target);

        Assert.That(closest.IsEqualTo(Tilted.PointAt(6, 8, 0), Tol), Is.True, closest.ToString());
    }

    [Test]
    public void Circle_rejects_non_positive_radius()
    {
        Assert.That(() => new Circle(Plane.WorldXY, 0), Throws.TypeOf<ArgumentOutOfRangeException>());
    }

    [Test]
    public void Ellipse_points_on_its_axes()
    {
        var ellipse = new Ellipse(Plane.WorldXY, 40, 25);

        Assert.Multiple(() =>
        {
            Assert.That(ellipse.PointAt(0).IsEqualTo(new Point(40, 0, 0), Tol), Is.True);
            Assert.That(ellipse.PointAt(Math.PI / 2).IsEqualTo(new Point(0, 25, 0), Tol), Is.True);
            Assert.That(ellipse.NormalAt(Math.PI / 2).IsEqualTo(Vector.YAxis, Tol), Is.True);
        });
    }

    [Test]
    public void Ellipse_normal_is_perpendicular_to_the_tangent_and_outward()
    {
        var ellipse = new Ellipse(Plane.WorldXY, 40, 25);

        for (var t = 0.1; t < 2 * Math.PI; t += 0.37)
        {
            var tangent = ellipse.PointAt(t + 1e-6) - ellipse.PointAt(t - 1e-6);
            var normal = ellipse.NormalAt(t);
            Assert.That(normal.Dot(tangent.Unitize()), Is.EqualTo(0).Within(1e-6), $"t={t}");
            Assert.That(normal.Dot(ellipse.PointAt(t) - Point.Origin), Is.GreaterThan(0), $"t={t}");
        }
    }

    [TestCase(0, 10, 0, 2)]
    [TestCase(9, 0, 4, 0)]
    [TestCase(0, 0.5, 0, 2)]
    public void Ellipse_closest_point_on_symmetry_axes(double px, double py, double cx, double cy)
    {
        var ellipse = new Ellipse(Plane.WorldXY, 4, 2);

        Assert.That(ellipse.ClosestPoint(new Point(px, py, 3)).IsEqualTo(new Point(cx, cy, 0), Tol), Is.True);
    }

    [Test]
    public void Ellipse_closest_point_is_the_foot_of_a_normal_and_beats_dense_sampling()
    {
        var ellipse = new Ellipse(Tilted, 40, 25);
        var targets = new[] { (50.0, 30.0), (-12.0, 7.0), (3.0, -1.0), (-41.0, -26.0), (0.2, 24.0) };

        foreach (var (u, v) in targets)
        {
            var target = Tilted.PointAt(u, v);
            var t = ellipse.ClosestParameter(target);
            var foot = ellipse.PointAt(t);
            var sampled = Enumerable.Range(0, 20000)
                .Min(i => ellipse.PointAt(2 * Math.PI * i / 20000).DistanceTo(target));

            Assert.That(foot.DistanceTo(target), Is.LessThanOrEqualTo(sampled + 1e-9), $"({u},{v})");
            Assert.That((target - foot).Cross(ellipse.NormalAt(t)).Length, Is.EqualTo(0).Within(1e-7), $"({u},{v})");
        }
    }

    [Test]
    public void Ellipse_with_longer_Y_semi_axis_finds_closest_points()
    {
        var ellipse = new Ellipse(Plane.WorldXY, 2, 4);
        var target = new Point(-3, 5, 0);
        var foot = ellipse.ClosestPoint(target);
        var sampled = Enumerable.Range(0, 20000)
            .Min(i => ellipse.PointAt(2 * Math.PI * i / 20000).DistanceTo(target));

        Assert.Multiple(() =>
        {
            Assert.That(ellipse.ClosestPoint(new Point(10, 0, 0)).IsEqualTo(new Point(2, 0, 0), Tol), Is.True);
            Assert.That(ellipse.ClosestPoint(new Point(0, -10, 0)).IsEqualTo(new Point(0, -4, 0), Tol), Is.True);
            Assert.That(foot.DistanceTo(target), Is.LessThanOrEqualTo(sampled + 1e-9));
        });
    }

    [Test]
    public void Ellipse_rejects_non_positive_semi_axes()
    {
        Assert.That(() => new Ellipse(Plane.WorldXY, 3, 0), Throws.TypeOf<ArgumentOutOfRangeException>());
    }
}
