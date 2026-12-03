using TubeCam.Core.Geometry;
using TubeCam.Core.Linking;
using TubeCam.Core.Tests.Tubes;
using TubeCam.Core.Tubes;

namespace TubeCam.Core.Tests.Linking;

public class RetractSurfaceTests
{
    private const double RetractDistance = 80;

    /// <summary>Axial position measured from the Tube's start face (x = 100 in the fixtures).</summary>
    private static double Along(Tube tube, Point p) => (p - tube.Frame.Origin).Dot(tube.Frame.XAxis);

    [TestCase(0.0)]
    [TestCase(0.4)]
    [TestCase(1.2)]
    [TestCase(Math.PI / 2)]
    [TestCase(2.5)]
    public void On_an_elliptical_Tube_the_surface_lies_at_the_Retract_Distance_from_the_outer_contour(double t)
    {
        var tube = TubeFixtures.EllipticalWithEllipticalBore();
        var surface = new RetractSurface(tube, RetractDistance);
        var onOuter = tube.Outer.PointAt(t) + tube.Frame.XAxis * 150;
        var normal = tube.WallNormal(onOuter);
        var tilted = (normal + tube.Frame.XAxis * 0.3 + normal.Cross(tube.Frame.XAxis) * 0.4).Unitize();

        var alongNormal = surface.Exit(onOuter - normal * 2, normal);
        var alongTilted = surface.Exit(onOuter - normal * 2, tilted);

        Assert.Multiple(() =>
        {
            Assert.That(alongNormal.DistanceTo(onOuter), Is.EqualTo(RetractDistance).Within(1e-6));
            Assert.That(tube.Outer.SignedDistance(alongNormal), Is.EqualTo(RetractDistance).Within(1e-6));
            Assert.That(tube.Outer.SignedDistance(alongTilted), Is.EqualTo(RetractDistance).Within(1e-6));
            Assert.That((alongTilted - (onOuter - normal * 2)).Unitize().IsEqualTo(tilted, 1e-9), Is.True);
        });
    }

    [TestCase(-50.0)]
    [TestCase(-79.0)]
    [TestCase(350.0)]
    [TestCase(379.0)]
    public void Beyond_both_end_faces_the_surface_continues_at_the_Retract_Distance(double along)
    {
        var tube = TubeFixtures.Circular();
        var surface = new RetractSurface(tube, RetractDistance);
        var origin = new Point(100 + along, 0, 0);

        var exit = surface.Exit(origin, Vector.ZAxis);

        Assert.Multiple(() =>
        {
            Assert.That(exit.Z, Is.EqualTo(25 + RetractDistance).Within(1e-6));
            Assert.That(Along(tube, exit), Is.EqualTo(along).Within(1e-9));
        });
    }

    [Test]
    public void A_ray_that_runs_past_the_extension_leaves_through_the_end_plane_at_the_Retract_Distance_beyond_the_end_face()
    {
        var tube = TubeFixtures.Circular();
        var surface = new RetractSurface(tube, RetractDistance);

        var towardsStart = surface.Exit(new Point(120, 0, 22), new Vector(-1, 0, 0.1).Unitize());
        var alongAxis = surface.Exit(new Point(390, 0, 0), Vector.XAxis);

        Assert.Multiple(() =>
        {
            Assert.That(Along(tube, towardsStart), Is.EqualTo(-RetractDistance).Within(1e-9));
            Assert.That(tube.Outer.SignedDistance(towardsStart), Is.LessThan(RetractDistance));
            Assert.That(Along(tube, alongAxis), Is.EqualTo(300 + RetractDistance).Within(1e-9));
        });
    }

    [Test]
    public void The_cross_section_follows_the_outer_contour_offset_by_the_Retract_Distance()
    {
        var tube = TubeFixtures.EllipticalWithEllipticalBore();
        var surface = new RetractSurface(tube, RetractDistance);

        Assert.Multiple(() =>
        {
            Assert.That(surface.RetractDistance, Is.EqualTo(RetractDistance));
            foreach (var p in surface.Contour.Sample(16))
                Assert.That(tube.Outer.SignedDistance(p), Is.EqualTo(RetractDistance).Within(1e-6));
        });
    }
}
