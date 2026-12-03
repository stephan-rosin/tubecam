using TubeCam.Core.Geometry;

namespace TubeCam.Core.Tests.Geometry;

public class VectorPointTests
{
    private const double Tol = 1e-12;

    [Test]
    public void Vector_arithmetic_dot_and_cross()
    {
        var a = new Vector(1, 2, 3);
        var b = new Vector(4, 5, 6);

        Assert.Multiple(() =>
        {
            Assert.That(a + b, Is.EqualTo(new Vector(5, 7, 9)));
            Assert.That(b - a, Is.EqualTo(new Vector(3, 3, 3)));
            Assert.That(a * 2, Is.EqualTo(new Vector(2, 4, 6)));
            Assert.That(2 * a, Is.EqualTo(new Vector(2, 4, 6)));
            Assert.That(-a, Is.EqualTo(new Vector(-1, -2, -3)));
            Assert.That(a / 2, Is.EqualTo(new Vector(0.5, 1, 1.5)));
            Assert.That(a.Dot(b), Is.EqualTo(32));
            Assert.That(Vector.XAxis.Cross(Vector.YAxis), Is.EqualTo(Vector.ZAxis));
            Assert.That(a.Cross(b), Is.EqualTo(new Vector(-3, 6, -3)));
        });
    }

    [Test]
    public void Vector_length_and_unitize()
    {
        var v = new Vector(3, 4, 0);

        Assert.Multiple(() =>
        {
            Assert.That(v.Length, Is.EqualTo(5));
            Assert.That(v.SquaredLength, Is.EqualTo(25));
            Assert.That(v.Unitize(), Is.EqualTo(new Vector(0.6, 0.8, 0)));
            Assert.That(() => Vector.Zero.Unitize(), Throws.InvalidOperationException);
        });
    }

    [Test]
    public void Angle_between_vectors_in_radians()
    {
        Assert.Multiple(() =>
        {
            Assert.That(Vector.XAxis.AngleTo(Vector.YAxis), Is.EqualTo(Math.PI / 2).Within(Tol));
            Assert.That(Vector.XAxis.AngleTo(new Vector(-2, 0, 0)), Is.EqualTo(Math.PI).Within(Tol));
            Assert.That(new Vector(1, 1, 0).AngleTo(Vector.XAxis), Is.EqualTo(Math.PI / 4).Within(Tol));
        });
    }

    [Test]
    public void Rotation_about_an_axis_is_right_handed()
    {
        var rotated = Vector.XAxis.Rotate(Math.PI / 2, Vector.ZAxis * 3);

        Assert.That(rotated.IsEqualTo(Vector.YAxis, Tol), Is.True, rotated.ToString());
    }

    [Test]
    public void Perpendicular_is_a_unit_vector_at_right_angles()
    {
        foreach (var v in new[] { Vector.XAxis, Vector.ZAxis, new Vector(1, 2, 3), new Vector(0, 0, -7) })
        {
            var p = v.Perpendicular();
            Assert.That(p.Dot(v), Is.EqualTo(0).Within(Tol), v.ToString());
            Assert.That(p.Length, Is.EqualTo(1).Within(Tol), v.ToString());
        }
    }

    [Test]
    public void Projection_onto_a_plane_normal_removes_the_normal_component()
    {
        var projected = new Vector(1, 2, 3).ProjectPerpendicularTo(Vector.ZAxis * 5);

        Assert.That(projected.IsEqualTo(new Vector(1, 2, 0), Tol), Is.True);
    }

    [Test]
    public void Point_and_vector_combine_affinely()
    {
        var p = new Point(1, 1, 1);
        var q = new Point(4, 5, 1);

        Assert.Multiple(() =>
        {
            Assert.That(q - p, Is.EqualTo(new Vector(3, 4, 0)));
            Assert.That(p + new Vector(3, 4, 0), Is.EqualTo(q));
            Assert.That(q - new Vector(3, 4, 0), Is.EqualTo(p));
            Assert.That(p.DistanceTo(q), Is.EqualTo(5));
            Assert.That(Point.Interpolate(p, q, 0.5), Is.EqualTo(new Point(2.5, 3, 1)));
        });
    }
}
