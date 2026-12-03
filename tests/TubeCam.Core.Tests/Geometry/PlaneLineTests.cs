using TubeCam.Core.Geometry;

namespace TubeCam.Core.Tests.Geometry;

public class PlaneLineTests
{
    private const double Tol = 1e-9;

    [Test]
    public void Plane_from_origin_and_two_directions_is_orthonormal_and_right_handed()
    {
        var plane = new Plane(new Point(1, 2, 3), new Vector(2, 0, 0), new Vector(1, 5, 0));

        Assert.Multiple(() =>
        {
            Assert.That(plane.XAxis.IsEqualTo(Vector.XAxis, Tol), Is.True);
            Assert.That(plane.YAxis.IsEqualTo(Vector.YAxis, Tol), Is.True);
            Assert.That(plane.ZAxis.IsEqualTo(Vector.ZAxis, Tol), Is.True);
        });
    }

    [Test]
    public void Plane_rejects_parallel_directions()
    {
        Assert.That(() => new Plane(Point.Origin, Vector.XAxis, Vector.XAxis * 2), Throws.ArgumentException);
    }

    [Test]
    public void Plane_from_normal_has_that_normal()
    {
        var normal = new Vector(1, 1, 1);
        var plane = Plane.FromNormal(new Point(0, 0, 5), normal);

        Assert.Multiple(() =>
        {
            Assert.That(plane.ZAxis.IsEqualTo(normal.Unitize(), Tol), Is.True);
            Assert.That(plane.XAxis.Dot(plane.ZAxis), Is.EqualTo(0).Within(Tol));
            Assert.That(plane.XAxis.Cross(plane.YAxis).IsEqualTo(plane.ZAxis, Tol), Is.True);
        });
    }

    [Test]
    public void Plane_maps_between_local_and_world_coordinates()
    {
        var plane = new Plane(new Point(10, 0, 0), Vector.YAxis, Vector.ZAxis);
        var world = plane.PointAt(1, 2, 3);

        Assert.Multiple(() =>
        {
            Assert.That(world.IsEqualTo(new Point(13, 1, 2), Tol), Is.True, world.ToString());
            Assert.That(plane.ToLocal(world).IsEqualTo(new Point(1, 2, 3), Tol), Is.True);
        });
    }

    [Test]
    public void Plane_closest_point_and_signed_distance()
    {
        var plane = Plane.FromNormal(new Point(0, 0, 2), Vector.ZAxis);

        Assert.Multiple(() =>
        {
            Assert.That(plane.ClosestPoint(new Point(4, 5, 9)).IsEqualTo(new Point(4, 5, 2), Tol), Is.True);
            Assert.That(plane.SignedDistanceTo(new Point(4, 5, 9)), Is.EqualTo(7).Within(Tol));
            Assert.That(plane.SignedDistanceTo(new Point(4, 5, -1)), Is.EqualTo(-3).Within(Tol));
        });
    }

    [Test]
    public void Line_point_at_parameter_and_length()
    {
        var line = new Line(new Point(0, 0, 0), new Point(10, 0, 0));

        Assert.Multiple(() =>
        {
            Assert.That(line.Length, Is.EqualTo(10));
            Assert.That(line.Direction, Is.EqualTo(new Vector(10, 0, 0)));
            Assert.That(line.PointAt(0.25), Is.EqualTo(new Point(2.5, 0, 0)));
        });
    }

    [Test]
    public void Line_closest_point_clamps_to_the_segment_unless_asked_not_to()
    {
        var line = new Line(new Point(0, 0, 0), new Point(10, 0, 0));

        Assert.Multiple(() =>
        {
            Assert.That(line.ClosestParameter(new Point(4, 3, 0)), Is.EqualTo(0.4).Within(Tol));
            Assert.That(line.ClosestPoint(new Point(15, 3, 0)), Is.EqualTo(new Point(10, 0, 0)));
            Assert.That(line.ClosestPoint(new Point(15, 3, 0), limited: false), Is.EqualTo(new Point(15, 0, 0)));
            Assert.That(line.DistanceTo(new Point(4, 3, 4)), Is.EqualTo(5).Within(Tol));
        });
    }

    [Test]
    public void Line_extends_at_both_ends_by_a_length()
    {
        var extended = new Line(new Point(0, 0, 0), new Point(0, 0, 4)).Extend(1, 2);

        Assert.Multiple(() =>
        {
            Assert.That(extended.From.IsEqualTo(new Point(0, 0, -1), Tol), Is.True);
            Assert.That(extended.To.IsEqualTo(new Point(0, 0, 6), Tol), Is.True);
        });
    }
}
