using TubeCam.Core.Geometry;

namespace TubeCam.Core.Tests.Geometry;

public class PolylineTests
{
    private const double Tol = 1e-9;

    private static Polyline LShape() => new([new Point(0, 0, 0), new Point(10, 0, 0), new Point(10, 5, 0)]);

    private static Polyline Square() =>
        new([new Point(0, 0, 0), new Point(4, 0, 0), new Point(4, 4, 0), new Point(0, 4, 0), new Point(0, 0, 0)]);

    [Test]
    public void Length_segments_and_closedness()
    {
        Assert.Multiple(() =>
        {
            Assert.That(LShape().Length, Is.EqualTo(15).Within(Tol));
            Assert.That(LShape().SegmentCount, Is.EqualTo(2));
            Assert.That(LShape().Segment(1), Is.EqualTo(new Line(new Point(10, 0, 0), new Point(10, 5, 0))));
            Assert.That(LShape().IsClosed, Is.False);
            Assert.That(Square().IsClosed, Is.True);
        });
    }

    [Test]
    public void Needs_at_least_two_points()
    {
        Assert.That(() => new Polyline([new Point(1, 1, 1)]), Throws.ArgumentException);
    }

    [Test]
    public void Parameter_counts_segments()
    {
        Assert.Multiple(() =>
        {
            Assert.That(LShape().PointAt(0.5).IsEqualTo(new Point(5, 0, 0), Tol), Is.True);
            Assert.That(LShape().PointAt(1.2).IsEqualTo(new Point(10, 1, 0), Tol), Is.True);
            Assert.That(LShape().PointAt(2).IsEqualTo(new Point(10, 5, 0), Tol), Is.True);
        });
    }

    [Test]
    public void Point_at_arc_length()
    {
        Assert.Multiple(() =>
        {
            Assert.That(LShape().PointAtLength(12).IsEqualTo(new Point(10, 2, 0), Tol), Is.True);
            Assert.That(LShape().PointAtLength(99).IsEqualTo(new Point(10, 5, 0), Tol), Is.True);
        });
    }

    [Test]
    public void Closest_parameter_and_point()
    {
        var polyline = LShape();

        Assert.Multiple(() =>
        {
            Assert.That(polyline.ClosestParameter(new Point(12, 3, 1)), Is.EqualTo(1.6).Within(Tol));
            Assert.That(polyline.ClosestPoint(new Point(4, -2, 0)).IsEqualTo(new Point(4, 0, 0), Tol), Is.True);
        });
    }
}
