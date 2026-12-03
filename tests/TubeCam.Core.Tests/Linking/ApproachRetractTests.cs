using TubeCam.Core.Geometry;
using TubeCam.Core.Linking;
using TubeCam.Core.Tests.Tubes;
using TubeCam.Core.Toolpaths;
using TubeCam.Core.Tubes;

namespace TubeCam.Core.Tests.Linking;

public class ApproachRetractTests
{
    private static OperationSettings Settings(LinkingSettings? linking = null) => new()
    {
        Tool = Tool.Create(6, 20).Value,
        SpindleSpeed = 18000,
        FeedRate = 1200,
        RobotPosition = new Point(250, -1500, 600),
        Linking = linking ?? new LinkingSettings(),
    };

    /// <summary>Tip on the inner surface of the top wall of the circular Tube (outer radius 25), axis straight down.</summary>
    private static readonly Plane InnerTop = new(new Point(250, 0, 20), Vector.XAxis, -Vector.YAxis);

    [Test]
    public void Approach_rapids_from_the_Retract_Surface_to_the_Safety_Distance_above_the_outer_surface_then_plunges()
    {
        var linker = new Linker(TubeFixtures.Circular(), Settings());

        var approach = linker.Approach(InnerTop);

        Assert.Multiple(() =>
        {
            Assert.That(approach.Select(e => e.Motion), Is.EqualTo(new[] { MotionType.Rapid, MotionType.Rapid, MotionType.Plunge }));
            Assert.That(approach.Select(e => e.FeedRate), Is.EqualTo(new[] { 5000.0, 5000.0, 600.0 }));
            Assert.That(approach.Select(e => e.Plane.Origin.Z), Is.EqualTo(new[] { 105.0, 45.0, 20.0 }).Within(1e-6));
            Assert.That(approach.Select(e => e.Plane.Origin.X), Is.All.EqualTo(250.0).Within(1e-9));
            Assert.That(approach.All(e => e.Plane.XAxis.IsEqualTo(InnerTop.XAxis, 1e-12) && e.Plane.ZAxis.IsEqualTo(InnerTop.ZAxis, 1e-12)), Is.True);
        });
    }

    [Test]
    public void Retract_mirrors_the_Approach_with_retract_feed_to_the_Safety_Distance_then_rapid()
    {
        var linker = new Linker(TubeFixtures.Circular(), Settings());

        var retract = linker.Retract(InnerTop);

        Assert.Multiple(() =>
        {
            Assert.That(retract.Select(e => e.Motion), Is.EqualTo(new[] { MotionType.Retract, MotionType.Rapid }));
            Assert.That(retract.Select(e => e.FeedRate), Is.EqualTo(new[] { 1200.0, 5000.0 }));
            Assert.That(retract.Select(e => e.Plane.Origin.Z), Is.EqualTo(new[] { 45.0, 105.0 }).Within(1e-6));
            Assert.That(retract.All(e => e.Plane.XAxis.IsEqualTo(InnerTop.XAxis, 1e-12)), Is.True);
        });
    }

    [Test]
    public void Feed_rates_follow_the_linking_settings()
    {
        var linking = new LinkingSettings { PlungeFeedRate = 300, RetractFeedRate = 800, RapidFeedRate = 3000 };
        var linker = new Linker(TubeFixtures.Circular(), Settings(linking));

        var approach = linker.Approach(InnerTop);
        var retract = linker.Retract(InnerTop);

        Assert.Multiple(() =>
        {
            Assert.That(approach.Select(e => e.FeedRate), Is.EqualTo(new[] { 3000.0, 3000.0, 300.0 }));
            Assert.That(retract.Select(e => e.FeedRate), Is.EqualTo(new[] { 800.0, 3000.0 }));
        });
    }

    [Test]
    public void On_a_tilted_axis_in_an_elliptical_Tube_the_Safety_Distance_is_measured_along_the_axis_from_the_outer_surface()
    {
        var tube = TubeFixtures.EllipticalWithEllipticalBore();
        var linking = new LinkingSettings { RetractDistance = 60, SafetyDistance = 15 };
        var linker = new Linker(tube, Settings(linking));
        var outerPoint = tube.Outer.PointAt(0.7) + tube.Frame.XAxis * 120;
        var normal = tube.WallNormal(outerPoint);
        var axis = (-normal + tube.Frame.XAxis * 0.4 + normal.Cross(tube.Frame.XAxis) * 0.2).Unitize();
        var first = Plane.FromNormal(outerPoint + axis * 3, axis);

        var approach = linker.Approach(first);

        var onRetract = approach[0].Plane.Origin;
        var atSwitch = approach[1].Plane.Origin;
        Assert.Multiple(() =>
        {
            Assert.That(tube.Outer.SignedDistance(onRetract), Is.EqualTo(60).Within(1e-6));
            Assert.That(tube.Outer.SignedDistance(atSwitch + axis * 15), Is.EqualTo(0).Within(1e-6));
            Assert.That((first.Origin - atSwitch).Unitize().IsEqualTo(axis, 1e-9), Is.True);
            Assert.That((atSwitch - onRetract).Unitize().IsEqualTo(axis, 1e-9), Is.True);
        });
    }

    [Test]
    public void A_start_above_the_outer_surface_switches_at_the_Safety_Distance_above_the_start()
    {
        var linker = new Linker(TubeFixtures.Circular(), Settings());
        var inAir = new Plane(new Point(250, 0, 30), Vector.XAxis, -Vector.YAxis);

        var approach = linker.Approach(inAir);

        Assert.That(approach[1].Plane.Origin.Z, Is.EqualTo(50).Within(1e-9));
    }

    [Test]
    public void Beyond_an_end_face_the_Safety_Distance_is_measured_from_the_outer_surface_extended_past_the_end_face()
    {
        var linker = new Linker(TubeFixtures.Circular(), Settings());
        var beyondStart = new Plane(new Point(60, 0, 18), Vector.XAxis, -Vector.YAxis);

        var approach = linker.Approach(beyondStart);

        Assert.That(approach[1].Plane.Origin.Z, Is.EqualTo(45).Within(1e-6));
    }

    [Test]
    public void Segment_starts_and_ends_on_the_Retract_Surface_around_the_cutting_entries()
    {
        var linker = new Linker(TubeFixtures.Circular(), Settings());
        var second = new Plane(new Point(252, 0, 20), Vector.XAxis, -Vector.YAxis);
        var cutting = new[]
        {
            new ToolpathEntry(InnerTop, MotionType.Feed, 1200),
            new ToolpathEntry(second, MotionType.Feed, 1200),
        };

        var segment = linker.Segment(cutting);

        Assert.Multiple(() =>
        {
            Assert.That(segment.Select(e => e.Motion), Is.EqualTo(new[]
            {
                MotionType.Rapid, MotionType.Rapid, MotionType.Plunge, MotionType.Feed, MotionType.Retract, MotionType.Rapid,
            }));
            Assert.That(segment[2].Plane, Is.EqualTo(InnerTop));
            Assert.That(segment[3].Plane, Is.EqualTo(second));
            Assert.That(segment[^1].Plane.Origin.IsEqualTo(new Point(252, 0, 105), 1e-6), Is.True);
        });
    }
}
