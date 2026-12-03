using TubeCam.Core.Cuts;
using TubeCam.Core.Geometry;
using TubeCam.Core.Diagnostics;
using TubeCam.Core.Linking;
using TubeCam.Core.Output;
using TubeCam.Core.Parts;
using TubeCam.Core.Tests.Cuts;
using TubeCam.Core.Tests.Parts;
using TubeCam.Core.Tests.Tubes;
using TubeCam.Core.Toolpaths;
using TubeCam.Core.Tubes;

namespace TubeCam.Core.Tests.Linking;

public class ToolpathJoiningTests
{
    private const double DocTolerance = 0.001;
    private static readonly Tool Tool6 = Tool.Create(6, 20).Value;

    /// <summary>A Part far away from every Link, so only a test that places one in the way sees Gouges.</summary>
    private static readonly Lazy<Part> FarPart = new(() => Part.FromMesh(MeshFixtures.Box(1000, 1010, 0, 10, 0, 10)));

    private static OperationSettings Settings(
        LinkingSettings? linking = null, Tool? tool = null, double spindle = 18000, double gougeTolerance = 0.05,
        PointDensity? density = null) => new()
        {
            Tool = tool ?? Tool6,
            SpindleSpeed = spindle,
            FeedRate = 1200,
            RobotPosition = new Point(250, -1500, 600),
            Linking = linking ?? new LinkingSettings(),
            GougeTolerance = gougeTolerance,
            Density = density ?? PointDensity.Default,
        };

    private static Cut CircularCut(Part? part = null) =>
        Cut.Create(CutFixtures.Tube, CutFixtures.BoxWindow(), DocTolerance).Value.WithPart(part ?? FarPart.Value);

    private static Cut EllipticalCut() =>
        Cut.Create(TubeFixtures.EllipticalWithEllipticalBore(), EllipticalBoxWindow(), DocTolerance).Value
            .WithPart(FarPart.Value);

    /// <summary>The planar box window x 200..240, y -10..10 through the top wall of the elliptical Tube.</summary>
    private static WallFace[] EllipticalBoxWindow()
    {
        static double Outer(double y) => 40 * Math.Sqrt(1 - y * y / (25 * 25));
        static double Inner(double y) => 35 * Math.Sqrt(1 - y * y / (20 * 20));
        static WallFace Face(Func<double, Point> at)
        {
            var samples = Enumerable.Range(0, 201).Select(i => i / 200.0).ToList();
            return WallFace.Planar(
                new Polyline(samples.Select(s => at(s) with { Z = Outer(at(s).Y) })),
                new Polyline(samples.Select(s => at(s) with { Z = Inner(at(s).Y) })));
        }

        return
        [
            Face(s => new Point(200, -10 + 20 * s, 0)),
            Face(s => new Point(200 + 40 * s, 10, 0)),
            Face(s => new Point(240, 10 - 20 * s, 0)),
            Face(s => new Point(240 - 40 * s, -10, 0)),
        ];
    }

    /// <summary>
    /// A stand-in for an Operation's Toolpath at <paramref name="x"/> along the axis, on the side of the Tube in the
    /// direction <paramref name="degrees"/> in the world YZ plane from +Y towards +Z: from its own Retract Surface
    /// straight down the Wall Normal onto the outer surface and back, tool axis along the inward Wall Normal.
    /// </summary>
    private static Toolpath Operation(Cut cut, double degrees, double x, OperationSettings? settings = null)
    {
        settings ??= Settings();
        var tube = cut.Tube;
        var direction = new Vector(0, Math.Cos(Degrees(degrees)), Math.Sin(Degrees(degrees)));
        var theta = tube.Outer.ClosestParameter(tube.Frame.Origin + direction * 1000);
        var along = x - tube.Frame.Origin.X;
        var axis = -tube.Outer.NormalAt(theta);
        var onOuter = tube.Outer.PointAt(theta) + tube.Frame.XAxis * along;
        var onSurface = new RetractSurface(tube, settings.Linking.RetractDistance).Contour.PointAt(theta)
            + tube.Frame.XAxis * along;
        var poses = new[] { new ToolPose(onSurface, axis), new ToolPose(onOuter, axis), new ToolPose(onSurface, axis) };
        var planes = settings.PlaneBuilder.Build(poses);
        MotionType[] motions = [MotionType.Rapid, MotionType.Plunge, MotionType.Retract];
        return new Toolpath(
            planes.Zip(motions, (p, m) => new ToolpathEntry(p, m, settings.FeedRateFor(m))), settings, [cut]);
    }

    private static JoinedToolpath Join(params Toolpath[] toolpaths)
    {
        var result = ToolpathJoining.Join(toolpaths);
        Assert.That(result.HasValue, Is.True, string.Join("; ", result.Diagnostics.Select(d => d.Message)));
        return result.Value;
    }

    /// <summary>The entries between the last entry of <paramref name="first"/> and the first of <paramref name="second"/>.</summary>
    private static List<ToolpathEntry> LinkOf(Toolpath joined, Toolpath first, Toolpath second) =>
        joined.Entries.Skip(first.Entries.Count).Take(joined.Entries.Count - first.Entries.Count - second.Entries.Count).ToList();

    private static double Degrees(double degrees) => degrees * Math.PI / 180;

    [Test]
    public void A_Link_on_a_circular_Tube_stays_on_the_Retract_Surface_and_takes_the_shorter_way()
    {
        var cut = CircularCut();
        var top = Operation(cut, 90, 220);
        var lowerMinusY = Operation(cut, 210, 300);

        var joined = Join(top, lowerMinusY).Toolpath;

        var link = LinkOf(joined, top, lowerMinusY);
        var surface = new RetractSurface(cut.Tube, 80);
        Assert.Multiple(() =>
        {
            Assert.That(link, Has.Count.GreaterThan(5));
            Assert.That(joined.Entries.Take(top.Entries.Count), Is.EqualTo(top.Entries));
            Assert.That(joined.Entries.Skip(joined.Entries.Count - lowerMinusY.Entries.Count).Select(e => e.Plane),
                Is.EqualTo(lowerMinusY.Entries.Select(e => e.Plane)));
            Assert.That(link.Select(e => surface.Contour.SignedDistance(e.Plane.Origin)), Is.All.EqualTo(0.0).Within(0.01));
            Assert.That(link.Select(e => e.Plane.Origin.X), Is.All.InRange(220.0, 300.0));
            // The shorter way from the top to the lower −Y side passes −Y; the longer one would pass +Y.
            Assert.That(link.Select(e => e.Plane.Origin.Y), Is.All.LessThan(1e-6));
            Assert.That(link.Select(e => e.Motion), Is.All.EqualTo(MotionType.Rapid));
            Assert.That(link.Select(e => e.FeedRate), Is.All.EqualTo(5000.0));
        });
    }

    [Test]
    public void A_Link_on_an_elliptical_Tube_stays_on_the_Retract_Surface_and_takes_the_shorter_way()
    {
        var cut = EllipticalCut();
        var plusY = Operation(cut, 20, 380);
        var lowerMinusY = Operation(cut, 230, 120);

        var joined = Join(plusY, lowerMinusY).Toolpath;

        var link = LinkOf(joined, plusY, lowerMinusY);
        var surface = new RetractSurface(cut.Tube, 80);
        Assert.Multiple(() =>
        {
            Assert.That(link, Has.Count.GreaterThan(5));
            Assert.That(link.Select(e => surface.Contour.SignedDistance(e.Plane.Origin)), Is.All.EqualTo(0.0).Within(0.01));
            Assert.That(link.Select(e => e.Plane.Origin.X), Is.All.InRange(120.0, 380.0));
            // From +Y (20°) to 230° the shorter way passes the bottom (−Z); the longer one would pass the top.
            Assert.That(link.Select(e => e.Plane.Origin.Z), Has.Some.LessThan(-100.0));
            Assert.That(link.Select(e => e.Plane.Origin.Z), Is.All.LessThan(60.0));
        });
    }

    [Test]
    public void The_tool_axis_turns_by_at_most_Max_Angle_Step_between_Link_planes_and_keeps_pointing_into_the_Tube()
    {
        var cut = CircularCut();
        var top = Operation(cut, 90, 220);
        var opposite = Operation(cut, 270, 260);

        var joined = Join(top, opposite).Toolpath;

        var span = joined.Entries.Skip(top.Entries.Count - 1)
            .Take(joined.Entries.Count - top.Entries.Count - opposite.Entries.Count + 2).Select(e => e.Plane).ToList();
        var steps = span.Zip(span.Skip(1), (a, b) => a.ZAxis.AngleTo(b.ZAxis)).ToList();
        var inward = span.Select(p => p.ZAxis.Dot(-cut.Tube.WallNormal(p.Origin))).ToList();
        Assert.Multiple(() =>
        {
            Assert.That(steps, Is.All.LessThanOrEqualTo(PointDensity.Default.MaxAngleStep + 1e-9));
            Assert.That(steps.Sum(), Is.EqualTo(Math.PI).Within(0.01), "the axis turns half round");
            Assert.That(inward, Is.All.GreaterThan(0.999));
            Assert.That(span.Zip(span.Skip(1), (a, b) => a.Origin.DistanceTo(b.Origin)).SkipLast(1),
                Is.All.GreaterThanOrEqualTo(PointDensity.Default.MinPointSpacing - 1e-9));
        });
    }

    [Test]
    public void Links_use_the_larger_Retract_Distance_and_the_other_Toolpath_extends_its_axial_move()
    {
        var cut = CircularCut();
        var near = Operation(cut, 90, 220, Settings(new LinkingSettings { RetractDistance = 50 }));
        var far = Operation(cut, 0, 300, Settings(new LinkingSettings { RetractDistance = 120 }));

        var joined = Join(near, far).Toolpath;

        var leaving = joined.Entries[near.Entries.Count - 1].Plane;
        var link = LinkOf(joined, near, far);
        Assert.Multiple(() =>
        {
            Assert.That(leaving.Origin.Z, Is.EqualTo(25 + 120).Within(1e-6), "the near Toolpath retracts on to 120 mm");
            Assert.That(leaving.Origin.X, Is.EqualTo(220).Within(1e-9));
            Assert.That(leaving.ZAxis.IsEqualTo(near.Entries[^1].Plane.ZAxis, 1e-12), Is.True);
            Assert.That(joined.Entries[near.Entries.Count - 2], Is.EqualTo(near.Entries[^2]));
            Assert.That(joined.Entries[^1], Is.EqualTo(far.Entries[^1]));
            Assert.That(link.Select(e => e.Plane.Origin.DistanceTo(new Point(e.Plane.Origin.X, 0, 0))),
                Is.All.EqualTo(25 + 120.0).Within(0.01));
            Assert.That(joined.Settings.Linking.RetractDistance, Is.EqualTo(120));
        });
    }

    [Test]
    public void A_Toolpath_starting_below_the_larger_Retract_Distance_extends_its_Approach()
    {
        var cut = CircularCut();
        var far = Operation(cut, 90, 220, Settings(new LinkingSettings { RetractDistance = 120 }));
        var near = Operation(cut, 0, 300, Settings(new LinkingSettings { RetractDistance = 50 }));

        var joined = Join(far, near).Toolpath;

        var entering = joined.Entries[^near.Entries.Count].Plane;
        Assert.Multiple(() =>
        {
            Assert.That(entering.Origin.Y, Is.EqualTo(25 + 120).Within(1e-6));
            Assert.That(entering.Origin.X, Is.EqualTo(300).Within(1e-9));
            Assert.That(joined.Entries[^(near.Entries.Count - 1)], Is.EqualTo(near.Entries[1]));
        });
    }

    [Test]
    public void Links_use_the_smaller_Rapid_Feed_Rate_and_Gouge_Tolerance_and_the_finer_point_density()
    {
        var cut = CircularCut();
        var coarse = PointDensity.Create(0.1, Degrees(1), 2).Value;
        var fine = PointDensity.Create(0.05, Degrees(3), 0.5).Value;
        var first = Operation(cut, 90, 220, Settings(new LinkingSettings { RapidFeedRate = 3000 }, gougeTolerance: 0.1, density: coarse));
        var second = Operation(cut, 270, 300, Settings(new LinkingSettings { RapidFeedRate = 8000 }, gougeTolerance: 0.02, density: fine));

        var joined = Join(first, second).Toolpath;

        var link = LinkOf(joined, first, second);
        var span = new[] { joined.Entries[first.Entries.Count - 1] }.Concat(link)
            .Append(joined.Entries[^second.Entries.Count]).Select(e => e.Plane).ToList();
        Assert.Multiple(() =>
        {
            Assert.That(link.Select(e => e.FeedRate), Is.All.EqualTo(3000.0));
            Assert.That(joined.Entries[^second.Entries.Count].FeedRate, Is.EqualTo(3000.0), "the Link arrives at rapid");
            Assert.That(joined.Settings.Linking.RapidFeedRate, Is.EqualTo(3000));
            Assert.That(joined.Settings.GougeTolerance, Is.EqualTo(0.02));
            Assert.That(joined.Settings.Density.ChordTolerance, Is.EqualTo(0.05));
            Assert.That(joined.Settings.Density.MaxAngleStep, Is.EqualTo(Degrees(1)).Within(1e-12));
            Assert.That(joined.Settings.Density.MinPointSpacing, Is.EqualTo(0.5));
            Assert.That(span.Zip(span.Skip(1), (a, b) => a.ZAxis.AngleTo(b.ZAxis)), Is.All.LessThanOrEqualTo(Degrees(1) + 1e-9));
        });
    }

    [Test]
    public void Joining_Toolpaths_with_different_Tools_is_an_error()
    {
        var cut = CircularCut();
        var other = Tool.Create(8, 20).Value;

        var result = ToolpathJoining.Join([Operation(cut, 90, 220), Operation(cut, 0, 300, Settings(tool: other))]);

        Assert.Multiple(() =>
        {
            Assert.That(result.HasValue, Is.False);
            Assert.That(result.Diagnostics.Single().Message, Does.Contain("Toolpath 1").And.Contain("Tool"));
        });
    }

    [Test]
    public void Joining_Toolpaths_with_different_Spindle_Speeds_is_an_error()
    {
        var cut = CircularCut();

        var result = ToolpathJoining.Join([Operation(cut, 90, 220), Operation(cut, 0, 300, Settings(spindle: 12000))]);

        Assert.Multiple(() =>
        {
            Assert.That(result.HasValue, Is.False);
            Assert.That(result.Diagnostics.Single().Message, Does.Contain("Toolpath 1").And.Contain("12000 rpm"));
        });
    }

    [Test]
    public void A_Part_in_the_way_of_a_Link_is_reported_as_Link_Gouges_on_the_joined_Toolpath()
    {
        // A block on the Retract Surface at 45° between the top (90°) and +Y (0°), where the Link must pass.
        var inTheWay = Part.FromMesh(MeshFixtures.Box(240, 280, 60, 90, 60, 90));
        var cut = CircularCut(inTheWay);
        var top = Operation(cut, 90, 220);
        var plusY = Operation(cut, 0, 300);

        var result = ToolpathJoining.Join([top, plusY]);

        Assert.That(result.HasValue, Is.True);
        var joined = result.Value;
        Assert.Multiple(() =>
        {
            Assert.That(joined.LinkGouges, Is.Not.Empty);
            Assert.That(joined.LinkGouges.Select(g => g.PlaneIndex), Is.All.InRange(top.Entries.Count - 1, joined.Toolpath.Entries.Count - plusY.Entries.Count + 1));
            Assert.That(joined.LinkGouges.Select(g => g.Penetration), Is.All.GreaterThan(0.05));
            Assert.That(joined.Toolpath.Gouges, Is.EqualTo(joined.LinkGouges));
            Assert.That(result.Diagnostics.Select(d => d.Severity), Has.Some.EqualTo(Severity.Warning));
        });
    }

    [Test]
    public void A_Link_clear_of_the_Part_has_no_Gouges()
    {
        var cut = CircularCut();

        var joined = Join(Operation(cut, 90, 220), Operation(cut, 0, 300));

        Assert.That(joined.LinkGouges, Is.Empty);
    }

    [Test]
    public void The_joined_Toolpath_carries_the_Gouges_of_its_parts_and_Robot_Output_refuses_it()
    {
        var cut = CircularCut();
        var clean = Operation(cut, 90, 220);
        var gouged = Operation(cut, 0, 300);
        gouged = gouged.WithGouges([new Gouge(1, 0.3, gouged.Entries[1].Plane.Origin)]);

        var result = ToolpathJoining.Join([clean, gouged]);

        Assert.That(result.HasValue, Is.True);
        var joined = result.Value.Toolpath;
        var output = RobotOutputConversion.Convert(joined, RobotOutputSettings.For(RobotPreset.KukaPrc));
        Assert.Multiple(() =>
        {
            Assert.That(result.Value.LinkGouges, Is.Empty);
            Assert.That(joined.Gouges.Single().PlaneIndex, Is.EqualTo(joined.Entries.Count - gouged.Entries.Count + 1));
            Assert.That(result.Diagnostics.Single().Message, Does.Contain("Toolpath 1"));
            Assert.That(output.HasValue, Is.False);
            Assert.That(RobotOutputConversion.Convert(Join(clean, Operation(cut, 0, 300)).Toolpath,
                RobotOutputSettings.For(RobotPreset.KukaPrc)).HasValue, Is.True);
        });
    }

    [Test]
    public void Joining_a_joined_Toolpath_keeps_its_parts_Gouges()
    {
        var cut = CircularCut();
        var gouged = Operation(cut, 90, 220);
        gouged = gouged.WithGouges([new Gouge(1, 0.3, gouged.Entries[1].Plane.Origin)]);
        var inner = Join(gouged, Operation(cut, 0, 300)).Toolpath;

        var outer = Join(Operation(cut, 270, 150), inner).Toolpath;

        Assert.That(outer.Gouges.Single().PlaneIndex, Is.EqualTo(outer.Entries.Count - inner.Entries.Count + 1));
    }

    [Test]
    public void A_Link_from_an_end_plane_of_the_Retract_Surface_runs_across_it_to_the_rim_and_on_round_the_Tube()
    {
        var cut = CircularCut();
        var settings = Settings();
        // Tool axis along the Tube axis into the start face: its Retract leaves through the end plane at x = 20.
        var onEndPlane = new Plane(new Point(20, 0, 10), Vector.YAxis, Vector.ZAxis);
        var axial = new Toolpath(
            [new ToolpathEntry(onEndPlane, MotionType.Rapid, 5000), new ToolpathEntry(onEndPlane, MotionType.Rapid, 5000)],
            settings, [cut]);
        var top = Operation(cut, 90, 220);

        var joined = Join(axial, top).Toolpath;

        var surface = new RetractSurface(cut.Tube, 80);
        var link = LinkOf(joined, axial, top);
        bool OnSurface(Point p) =>
            (Math.Abs(p.X - 20) < 1e-6 && surface.Contour.SignedDistance(p) <= 0.01)
            || (Math.Abs(surface.Contour.SignedDistance(p)) < 0.01 && p.X >= 20 - 1e-6);
        Assert.Multiple(() =>
        {
            Assert.That(link.Select(e => e.Plane.Origin).All(OnSurface), Is.True);
            Assert.That(link.Select(e => e.Plane.Origin.Z), Is.All.GreaterThan(10 - 1e-6));
            Assert.That(link.Any(e => e.Plane.Origin.X > 21), Is.True);
        });
    }
}
