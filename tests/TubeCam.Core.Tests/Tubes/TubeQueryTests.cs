using TubeCam.Core.Geometry;
using TubeCam.Core.Tubes;
using static TubeCam.Core.Tests.Tubes.TubeFixtures;

namespace TubeCam.Core.Tests.Tubes;

public class TubeQueryTests
{
    private const double Tol = 1e-6;

    [Test]
    public void Circular_wall_normal_points_away_from_the_axis_and_thickness_is_the_radius_difference()
    {
        var tube = Circular();
        var onOuter = new Point(250, 25 * Math.Cos(1), 25 * Math.Sin(1));

        Assert.Multiple(() =>
        {
            Assert.That(tube.WallNormal(onOuter).IsEqualTo(new Vector(0, Math.Cos(1), Math.Sin(1)), Tol), Is.True);
            Assert.That(tube.WallThickness(onOuter), Is.EqualTo(5).Within(Tol));
            Assert.That(tube.WallThickness(new Point(120, 0, -60)), Is.EqualTo(5).Within(Tol));
        });
    }

    [Test]
    public void Elliptical_wall_normal_is_the_outer_contour_normal_not_the_direction_from_the_axis()
    {
        var tube = EllipticalWithEllipticalBore();
        // Ellipse y²/25² + z²/40² = 1 at 45°: gradient (2y/625, 2z/1600) normalises to (0.84800, 0.53000).
        var onOuter = new Point(250, 25 * Math.Sqrt(0.5), 40 * Math.Sqrt(0.5));

        var normal = tube.WallNormal(onOuter);

        Assert.Multiple(() =>
        {
            Assert.That(normal.Dot(Vector.XAxis), Is.EqualTo(0).Within(Tol));
            Assert.That(normal.IsEqualTo(new Vector(0, 0.848, 0.530), 1e-3), Is.True, normal.ToString());
            Assert.That(normal.AngleTo(new Vector(0, 25, 40)), Is.GreaterThan(20 * Math.PI / 180));
        });
    }

    [Test]
    public void Elliptical_wall_thickness_is_measured_along_the_inward_wall_normal()
    {
        var tube = EllipticalWithEllipticalBore();
        var onOuter = new Point(250, 25 * Math.Sqrt(0.5), 40 * Math.Sqrt(0.5));

        var thickness = tube.WallThickness(onOuter);
        var onInner = onOuter - tube.WallNormal(onOuter) * thickness;

        Assert.Multiple(() =>
        {
            Assert.That(tube.WallThickness(new Point(250, 0, 40)), Is.EqualTo(5).Within(Tol));
            Assert.That(tube.WallThickness(new Point(250, -25, 0)), Is.EqualTo(5).Within(Tol));
            // The end point of the measurement lies on the inner ellipse y²/20² + z²/35² = 1.
            Assert.That(Math.Pow(onInner.Y / 20, 2) + Math.Pow(onInner.Z / 35, 2), Is.EqualTo(1).Within(1e-6));
        });
    }

    [TestCase(0.0)]
    [TestCase(0.7)]
    [TestCase(2.0)]
    [TestCase(4.0)]
    public void Normal_offset_bore_has_constant_wall_thickness(double angle)
    {
        var tube = EllipticalWithOffsetBore();
        var onOuter = new Point(300, 25 * Math.Cos(angle), 40 * Math.Sin(angle));

        Assert.That(tube.WallThickness(onOuter), Is.EqualTo(3).Within(Tol));
    }

    [Test]
    public void Inside_wall_test_accepts_wall_material_only()
    {
        var tube = Circular();

        Assert.Multiple(() =>
        {
            Assert.That(tube.IsInsideWall(new Point(200, 0, 22)), Is.True, "in the wall");
            Assert.That(tube.IsInsideWall(new Point(200, 0, 25)), Is.True, "on the outer surface");
            Assert.That(tube.IsInsideWall(new Point(200, 0, 10)), Is.False, "in the bore");
            Assert.That(tube.IsInsideWall(new Point(200, 0, 30)), Is.False, "outside");
            Assert.That(tube.IsInsideWall(new Point(99, 0, 22)), Is.False, "beyond the start end face");
            Assert.That(tube.IsInsideWall(new Point(401, 0, 22)), Is.False, "beyond the far end face");
        });
    }

    [Test]
    public void Inside_wall_test_follows_the_elliptical_contours()
    {
        var tube = EllipticalWithOffsetBore();

        Assert.Multiple(() =>
        {
            Assert.That(tube.IsInsideWall(new Point(200, 0, 38.5)), Is.True);
            Assert.That(tube.IsInsideWall(new Point(200, 0, 36.5)), Is.False);
            Assert.That(tube.IsInsideWall(new Point(200, 23.5, 0)), Is.True);
            Assert.That(tube.IsInsideWall(new Point(200, 26, 0)), Is.False);
        });
    }

    [Test]
    public void Outer_contour_offset_keeps_the_distance_along_the_wall_normal()
    {
        var circular = Circular().OffsetOuter(80);
        var elliptical = EllipticalWithEllipticalBore();
        var retract = elliptical.OffsetOuter(80);
        var onOuter = new Point(250, 25 * Math.Cos(0.9), 40 * Math.Sin(0.9));
        var normal = elliptical.WallNormal(onOuter);

        Assert.Multiple(() =>
        {
            Assert.That(circular.SignedDistance(new Point(0, 105, 0)), Is.EqualTo(0).Within(Tol));
            Assert.That(retract.SignedDistance(onOuter + normal * 80), Is.EqualTo(0).Within(Tol));
            Assert.That(retract.SignedDistance(onOuter + normal * 79), Is.EqualTo(-1).Within(Tol));
            Assert.That(retract.NormalAt(retract.ClosestParameter(onOuter + normal * 80)).IsEqualTo(normal, Tol), Is.True);
        });
    }
}
