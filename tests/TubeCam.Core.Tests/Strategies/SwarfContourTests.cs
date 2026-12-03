using TubeCam.Core.Cuts;
using TubeCam.Core.Diagnostics;
using TubeCam.Core.Geometry;
using TubeCam.Core.Parts;
using TubeCam.Core.Strategies;
using TubeCam.Core.Toolpaths;
using static TubeCam.Core.Tests.Cuts.CutFixtures;

namespace TubeCam.Core.Tests.Strategies;

public class SwarfContourTests
{
    private const double DocTolerance = 0.001;
    private static readonly Tool Tool6 = Tool.Create(6, 20).Value;

    private static OperationSettings Settings(Tool? tool = null, double spindle = 18000, double feed = 1200) => new()
    {
        Tool = tool ?? Tool6,
        SpindleSpeed = spindle,
        FeedRate = feed,
        RobotPosition = new Point(250, -1500, 600),
    };

    private static readonly Lazy<Part> BoxWindowPart = new(() => PartOf(BoxWindowBody()));
    private static readonly Lazy<Part> SlotPart = new(() => PartOf(SlotBody()));
    private static readonly Lazy<Part> DraftedPart = new(() => PartOf(WindowBody(DraftedSides())));

    private static Cut CutOf(Lazy<Part> part, params WallFace[] faces)
    {
        var cut = Cut.Create(Tube, faces, DocTolerance);
        Assert.That(cut.HasValue, Is.True, string.Join("; ", cut.Diagnostics.Select(d => d.Message)));
        return cut.Value.WithPart(part.Value);
    }

    private static Toolpath Plan(Cut cut, OperationSettings? settings = null)
    {
        var result = new SwarfContour { MaxDepthStep = 2, FinishingPass = false, Overrun = 0 }.Plan(cut, settings ?? Settings());
        Assert.That(result.HasValue, Is.True, string.Join("; ", result.Diagnostics.Select(d => d.Message)));
        return result.Value;
    }

    /// <summary>The entries in the material: the Pass, reached by the Approach's plunge, without Approach and Retract.</summary>
    private static List<ToolpathEntry> PassEntries(Toolpath toolpath) =>
        toolpath.Entries.Where(e => e.Motion is MotionType.Plunge or MotionType.Feed).ToList();

    /// <summary>A window whose four sides lean outward by a draft, so Rulings are not vertical.</summary>
    private static Side[] DraftedSides() =>
    [
        SideAt(200, 0, new Vector(-1, 0, -0.3)),
        SideAt(0, 10, new Vector(0, 1, -0.3)),
        SideAt(240, 0, new Vector(1, 0, -0.3)),
        SideAt(0, -10, new Vector(0, -1, -0.3)),
    ];

    /// <summary>The chain parameter whose radius-offset Ruling passes nearest to <paramref name="tip"/>.</summary>
    private static (double T, double Distance) NearestOffsetRuling(CutChain chain, Point tip, double radius)
    {
        var best = (T: 0.0, Distance: double.PositiveInfinity);
        for (var k = 0; k <= 20000; k++)
        {
            var t = chain.Length * k / 20000;
            var ruling = chain.RulingAt(t);
            var offset = new Line(ruling.From - chain.NormalAt(t, 0) * radius, ruling.To - chain.NormalAt(t, 1) * radius);
            var distance = offset.DistanceTo(tip);
            if (distance < best.Distance) best = (t, distance);
        }
        return best;
    }

    [Test]
    public void Tip_lies_on_the_radius_offset_Ruling_and_Z_runs_along_the_Ruling_into_the_material()
    {
        var cut = CutOf(DraftedPart, PlanarWindow(DraftedSides()));
        var chain = cut.Chain().Value;

        var planes = PassEntries(Plan(cut)).Select(e => e.Plane).ToList();

        Assert.Multiple(() =>
        {
            Assert.That(planes, Has.Count.GreaterThan(8));
            foreach (var (plane, i) in planes.Select((p, i) => (p, i)))
            {
                var (t, distance) = NearestOffsetRuling(chain, plane.Origin, Tool6.Radius);
                Assert.That(distance, Is.LessThan(0.01), $"plane {i}");
                var ruling = chain.RulingAt(t).Direction.Unitize();
                Assert.That(plane.ZAxis.AngleTo(ruling), Is.LessThan(1e-3), $"plane {i}");
                Assert.That(plane.ZAxis.Dot(WallNormalAt(chain.RulingAt(t).From)), Is.LessThan(0), $"plane {i}");
            }
        });
    }

    [Test]
    public void Flank_lies_on_the_opening_side_of_its_drafted_Wall_Face_at_the_tool_radius()
    {
        var sides = DraftedSides();
        var cut = CutOf(DraftedPart, PlanarWindow(sides));
        var chain = cut.Chain().Value;

        var planes = PassEntries(Plan(cut)).Select(e => e.Plane).ToList();

        Assert.Multiple(() =>
        {
            foreach (var (plane, i) in planes.Select((p, i) => (p, i)))
            {
                var (t, _) = NearestOffsetRuling(chain, plane.Origin, Tool6.Radius);
                var side = sides[chain.FaceAt(t)];
                var top = plane.Origin - plane.ZAxis * chain.RulingAt(t).Length;
                // Signed distance to the face plane, positive into the Part.
                Assert.That((plane.Origin - side.Origin).Dot(side.Normal), Is.EqualTo(-Tool6.Radius).Within(1e-3), $"plane {i} tip");
                Assert.That((top - side.Origin).Dot(side.Normal), Is.EqualTo(-Tool6.Radius).Within(1e-3), $"plane {i} top");
            }
        });
    }

    [Test]
    public void Flank_never_crosses_the_Wall_Faces_of_a_slot()
    {
        var planes = Plan(CutOf(SlotPart, Slot())).Entries.Select(e => e.Plane).ToList();

        Assert.Multiple(() =>
        {
            foreach (var (plane, i) in planes.Select((p, i) => (p, i)))
            {
                // The slot is a stadium of half width 6 around x 230..270; the tool axis keeps the radius from it.
                var middle = new Line(new Point(230, 0, 0), new Point(270, 0, 0));
                var flat = new Point(plane.Origin.X, plane.Origin.Y, 0);
                Assert.That(middle.DistanceTo(flat), Is.EqualTo(6 - Tool6.Radius).Within(1e-3), $"plane {i}");
                Assert.That(plane.ZAxis.IsEqualTo(-Vector.ZAxis, 1e-9), Is.True, $"plane {i}");
            }
        });
    }

    [Test]
    public void Toolpath_carries_Tool_Spindle_Speed_Cut_settings_and_no_Gouges()
    {
        var cut = CutOf(SlotPart, Slot());
        var settings = Settings(spindle: 24000);

        var toolpath = Plan(cut, settings);

        Assert.Multiple(() =>
        {
            Assert.That(toolpath.Tool, Is.SameAs(Tool6));
            Assert.That(toolpath.SpindleSpeed, Is.EqualTo(24000));
            Assert.That(toolpath.Cuts, Is.EqualTo(new[] { cut }));
            Assert.That(toolpath.Settings, Is.SameAs(settings));
            Assert.That(toolpath.Gouges, Is.Empty);
        });
    }

    [Test]
    public void Neighbouring_planes_respect_the_point_density()
    {
        var toolpath = Plan(CutOf(SlotPart, Slot()));
        var density = toolpath.Settings.Density;
        var planes = toolpath.Entries.Select(e => e.Plane).ToList();

        Assert.Multiple(() =>
        {
            foreach (var (a, b) in planes.Zip(planes.Skip(1)))
            {
                Assert.That(a.ZAxis.AngleTo(b.ZAxis), Is.LessThanOrEqualTo(density.MaxAngleStep));
                Assert.That(a.Origin.DistanceTo(b.Origin), Is.GreaterThanOrEqualTo(density.MinPointSpacing - 1e-9));
            }
        });
    }

    [Test]
    public void The_flank_at_the_sharp_inner_Corners_of_a_box_window_is_reported_as_Gouges_with_a_warning()
    {
        // Until inner Corners are handled, the full-radius flank cuts into the next face at each of the four Corners.
        var result = new SwarfContour { MaxDepthStep = 2 }.Plan(CutOf(BoxWindowPart, BoxWindow()), Settings());

        Assert.That(result.HasValue, Is.True);
        var gouges = result.Value.Gouges;
        var corners = new[] { new Point(200, -10, 0), new Point(200, 10, 0), new Point(240, 10, 0), new Point(240, -10, 0) };
        Assert.Multiple(() =>
        {
            Assert.That(result.Diagnostics.Single().Severity, Is.EqualTo(Severity.Warning));
            Assert.That(result.Diagnostics.Single().Message, Does.Contain($"{gouges.Count} Gouges"));
            Assert.That(gouges.Select(g => g.Penetration), Is.All.GreaterThan(0.05));
            Assert.That(gouges.Select(g => g.PlaneIndex), Is.Ordered.And.Unique);
            foreach (var corner in corners)
                Assert.That(gouges.Any(g => Flat(g.Location).DistanceTo(corner) < Tool6.Diameter), Is.True, $"corner {corner}");
            foreach (var gouge in gouges)
                Assert.That(corners.Min(c => Flat(gouge.Location).DistanceTo(c)), Is.LessThan(Tool6.Diameter), $"gouge at {gouge.Location}");
        });
    }

    [Test]
    public void The_Toolpath_starts_and_ends_on_the_Retract_Surface_with_Approach_and_Retract_along_the_tool_axis()
    {
        var toolpath = Plan(CutOf(DraftedPart, PlanarWindow(DraftedSides())));
        var entries = toolpath.Entries;
        var tube = toolpath.Cuts.Single().Tube;

        Assert.Multiple(() =>
        {
            Assert.That(entries.Take(3).Select(e => e.Motion), Is.EqualTo(new[] { MotionType.Rapid, MotionType.Rapid, MotionType.Plunge }));
            Assert.That(entries.TakeLast(2).Select(e => e.Motion), Is.EqualTo(new[] { MotionType.Retract, MotionType.Rapid }));
            Assert.That(entries.Skip(3).SkipLast(2).Select(e => e.Motion), Has.All.Matches<MotionType>(m => m is MotionType.Plunge or MotionType.Feed));
            Assert.That(tube.Outer.SignedDistance(entries[0].Plane.Origin), Is.EqualTo(80).Within(1e-6));
            Assert.That(tube.Outer.SignedDistance(entries[^1].Plane.Origin), Is.EqualTo(80).Within(1e-6));
            var first = entries[2].Plane;
            var last = entries[^3].Plane;
            Assert.That((first.Origin - entries[0].Plane.Origin).Unitize().IsEqualTo(first.ZAxis, 1e-9), Is.True);
            Assert.That((entries[^1].Plane.Origin - last.Origin).Unitize().IsEqualTo(-last.ZAxis, 1e-9), Is.True);
        });
    }

    [Test]
    public void Every_entry_carries_the_feed_rate_of_its_motion_type()
    {
        var settings = Settings(feed: 1000) with { Linking = new LinkingSettings { RapidFeedRate = 4000, RetractFeedRate = 700 } };

        var toolpath = Plan(CutOf(BoxWindowPart, BoxWindow()), settings);

        var expected = new Dictionary<MotionType, double>
        {
            [MotionType.Rapid] = 4000,
            [MotionType.Plunge] = 500,
            [MotionType.Feed] = 1000,
            [MotionType.Retract] = 700,
        };
        Assert.That(toolpath.Entries.Select(e => e.FeedRate), Is.EqualTo(toolpath.Entries.Select(e => expected[e.Motion])));
    }

    [TestCase(20, 20)]
    [TestCase(15, 20)]
    public void A_Retract_Distance_not_larger_than_the_Safety_Distance_is_an_error(double retract, double safety)
    {
        var settings = Settings() with { Linking = new LinkingSettings { RetractDistance = retract, SafetyDistance = safety } };

        var result = new SwarfContour { MaxDepthStep = 2 }.Plan(CutOf(BoxWindowPart, BoxWindow()), settings);

        Assert.Multiple(() =>
        {
            Assert.That(result.HasValue, Is.False);
            var error = result.Diagnostics.Single();
            Assert.That(error.Severity, Is.EqualTo(Severity.Error));
            Assert.That(error.Message, Does.Contain("Retract Distance").And.Contain("Safety Distance").And.Contain("larger"));
        });
    }

    [TestCase("Safety Distance")]
    [TestCase("Plunge Feed Rate")]
    [TestCase("Retract Feed Rate")]
    [TestCase("Rapid Feed Rate")]
    public void Non_positive_linking_inputs_are_refused_naming_the_input(string input)
    {
        var linking = input switch
        {
            "Safety Distance" => new LinkingSettings { SafetyDistance = 0 },
            "Plunge Feed Rate" => new LinkingSettings { PlungeFeedRate = 0 },
            "Retract Feed Rate" => new LinkingSettings { RetractFeedRate = -1 },
            _ => new LinkingSettings { RapidFeedRate = 0 },
        };

        var result = new SwarfContour { MaxDepthStep = 2 }.Plan(CutOf(BoxWindowPart, BoxWindow()), Settings() with { Linking = linking });

        Assert.Multiple(() =>
        {
            Assert.That(result.HasValue, Is.False);
            Assert.That(result.Diagnostics.Single().Message, Does.StartWith(input));
        });
    }

    [Test]
    public void A_Cut_without_a_Part_is_refused()
    {
        var cut = Cut.Create(Tube, Slot(), DocTolerance).Value;

        var result = new SwarfContour { MaxDepthStep = 2 }.Plan(cut, Settings());

        Assert.Multiple(() =>
        {
            Assert.That(result.HasValue, Is.False);
            Assert.That(result.Diagnostics.Single().Message, Does.Contain("Part"));
        });
    }

    [Test]
    public void A_Gouge_Tolerance_that_is_not_positive_is_refused()
    {
        var result = new SwarfContour { MaxDepthStep = 2 }.Plan(
            CutOf(SlotPart, Slot()), Settings() with { GougeTolerance = 0 });

        Assert.That(result.Diagnostics.Single().Message, Does.Contain("Gouge Tolerance"));
    }

    private static Point Flat(Point p) => new(p.X, p.Y, 0);

    [TestCase(0, 18000, 1200, "Max Depth Step")]
    [TestCase(2, 0, 1200, "Spindle Speed")]
    [TestCase(2, 18000, -5, "Feed Rate")]
    public void Non_positive_inputs_are_refused_naming_the_input(double maxDepthStep, double spindle, double feed, string input)
    {
        var result = new SwarfContour { MaxDepthStep = maxDepthStep }.Plan(CutOf(BoxWindowPart, BoxWindow()), Settings(spindle: spindle, feed: feed));

        Assert.Multiple(() =>
        {
            Assert.That(result.HasValue, Is.False);
            Assert.That(result.Diagnostics.Single().Message, Does.Contain(input));
            Assert.That(result.Diagnostics.Single().Severity, Is.EqualTo(Severity.Error));
        });
    }
}
