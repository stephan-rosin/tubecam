using TubeCam.Core.Cuts;
using TubeCam.Core.Geometry;
using TubeCam.Core.Parts;
using TubeCam.Core.Strategies;
using TubeCam.Core.Tests.Tubes;
using TubeCam.Core.Toolpaths;
using static TubeCam.Core.Tests.Cuts.CutFixtures;

namespace TubeCam.Core.Tests.Strategies;

/// <summary>Swarf Contour finishing: Wall Allowance, Finishing Pass, Lead In/Out, Overrun and Finishing Feed Rate.</summary>
public class SwarfContourFinishingTests
{
    private const double DocTolerance = 0.001;
    private const double Feed = 1200;
    private const double FinishingFeed = 800;
    private static readonly Tool Tool6 = Tool.Create(6, 20).Value;

    /// <summary>The inner rim of the face y = 10 of the box window, where its vertical Rulings end.</summary>
    private static readonly double LongFaceBottom = Height(InnerRadius, 10);

    private static OperationSettings Settings(Tool? tool = null) => new()
    {
        Tool = tool ?? Tool6,
        SpindleSpeed = 18000,
        FeedRate = Feed,
        RobotPosition = new Point(250, -1500, 600),
    };

    private static Cut CutOf(TriangleMesh body, params WallFace[] faces)
    {
        var tube = TubeFixtures.Circular();
        var cut = Cut.Create(tube, faces, DocTolerance);
        Assert.That(cut.HasValue, Is.True, string.Join("; ", cut.Diagnostics.Select(d => d.Message)));
        return cut.Value.WithPart(Part.Compose(tube, [body]));
    }

    private static Toolpath Plan(Cut cut, SwarfContour strategy, OperationSettings? settings = null)
    {
        var result = strategy.Plan(cut, settings ?? Settings());
        Assert.That(result.HasValue, Is.True, string.Join("; ", result.Diagnostics.Select(d => d.Message)));
        return result.Value;
    }

    private static List<ToolpathEntry> Cutting(Toolpath toolpath) =>
        toolpath.Entries.Where(e => e.Motion is MotionType.Plunge or MotionType.Feed).ToList();

    private static readonly SwarfContour Finishing = new() { MaxDepthStep = 2, FinishingFeedRate = FinishingFeed };

    private static bool IsFinishing(ToolpathEntry e) => e.Motion == MotionType.Feed && e.FeedRate == FinishingFeed;

    /// <summary>
    /// Sharp inner Corners of the box window are not trimmed yet (ticket 012): the last Ruling of a face is offset
    /// from that face only, so tips near a Corner leave the offset of the other face.
    /// </summary>
    private static bool NearBoxCorner(Point tip) =>
        new[] { 200.0, 240.0 }.Any(x => new[] { -10.0, 10.0 }.Any(y => new Vector(tip.X - x, tip.Y - y, 0).Length < 2 * Tool6.Radius));

    /// <summary>The Finishing Pass and the move that arrives at its first plane, the descent at the roughing offset.</summary>
    private static List<Point> FinishingFromDescent(List<ToolpathEntry> cutting) =>
        cutting.Skip(cutting.FindIndex(IsFinishing) - 1).Where(e => e.Motion == MotionType.Plunge || IsFinishing(e))
            .Select(e => e.Plane.Origin).ToList();

    [Test]
    public void Roughing_Passes_keep_the_Wall_Allowance_and_the_Finishing_Pass_touches_the_faces_over_full_depth_plus_Overrun()
    {
        var cutting = Cutting(Plan(CutOf(SwarfContourRoughingTests.WindowBox, BoxWindow()), Finishing));
        var lastRoughing = cutting.FindLastIndex(e => e.Motion == MotionType.Feed && e.FeedRate == Feed);
        var roughing = cutting.Take(lastRoughing + 1).Select(e => e.Plane.Origin).Where(p => !NearBoxCorner(p)).ToList();
        var finishing = cutting.Where(IsFinishing).Select(e => e.Plane.Origin).Where(p => !NearBoxCorner(p)).ToList();

        Assert.Multiple(() =>
        {
            Assert.That(roughing, Has.Count.GreaterThan(10));
            Assert.That(roughing.Max(p => Math.Abs(p.Y)), Is.EqualTo(6.8).Within(1e-6), "R + 0.2 from the faces y = ±10");
            Assert.That(roughing.Max(p => Math.Abs(p.X - 220)), Is.LessThanOrEqualTo(16.8 + 1e-6), "R + 0.2 from the faces x = 200, 240");
            Assert.That(roughing.Min(p => p.Z), Is.GreaterThan(LongFaceBottom - 1e-6), "no Overrun on roughing Passes");

            Assert.That(finishing.Max(p => Math.Abs(p.Y)), Is.EqualTo(7).Within(1e-6));
            Assert.That(finishing.Max(p => Math.Abs(p.X - 220)), Is.LessThanOrEqualTo(17 + 1e-6));
            var onLongFace = cutting.Where(IsFinishing).Select(e => e.Plane.Origin).Where(p => Math.Abs(p.Y - 7) < 1e-6).ToList();
            Assert.That(onLongFace.Select(p => p.Z), Is.All.EqualTo(LongFaceBottom - 1).Within(1e-6), "full depth plus 1 mm Overrun");
            Assert.That(onLongFace.Min(p => p.X), Is.EqualTo(200).Within(0.06), "the whole face, up to its Corners");
            Assert.That(onLongFace.Max(p => p.X), Is.EqualTo(240).Within(0.06), "thinning may cut the Corner by the chord tolerance");
        });
    }

    [Test]
    public void Closed_chain_Lead_In_blends_onto_the_face_over_Lead_Length_and_the_overlap_runs_Lead_Length_past_the_start()
    {
        // Climb on the face y = 10 travels towards −x from the start x = 220; Lead Length is the tool diameter.
        var finishing = FinishingFromDescent(Cutting(Plan(CutOf(SwarfContourRoughingTests.WindowBox, BoxWindow()), Finishing)));
        var leadIn = finishing.TakeWhile(p => p.Y < 7 - 1e-9).Append(finishing.First(p => p.Y >= 7 - 1e-9)).ToList();
        var lastContact = finishing.FindLastIndex(p => p.Y >= 7 - 1e-9);
        var leadOut = finishing.Skip(lastContact).ToList();

        Assert.Multiple(() =>
        {
            Assert.That(leadIn[0].X, Is.EqualTo(220).Within(1e-6));
            Assert.That(leadIn[0].Y, Is.EqualTo(6.8).Within(1e-6));
            Assert.That(leadIn[^1].X, Is.EqualTo(214).Within(1e-6), "on the face after one Lead Length");
            Assert.That(leadIn.Zip(leadIn.Skip(1)).All(p => p.Second.Y >= p.First.Y && p.Second.X < p.First.X), Is.True, "monotonic, forward");
            Assert.That(finishing[lastContact].X, Is.EqualTo(214).Within(1e-6), "overlap ends one Lead Length past the start");
            Assert.That(leadOut[^1].X, Is.EqualTo(208).Within(1e-6));
            Assert.That(leadOut[^1].Y, Is.EqualTo(6.8).Within(1e-6));
            Assert.That(leadOut.Zip(leadOut.Skip(1)).All(p => p.Second.Y <= p.First.Y && p.Second.X < p.First.X), Is.True, "monotonic, forward");
        });
    }

    [Test]
    public void A_set_Lead_Length_sets_where_the_Lead_In_reaches_the_face()
    {
        var settings = Settings() with { Linking = new LinkingSettings { LeadLength = 10 } };

        var finishing = Cutting(Plan(CutOf(SwarfContourRoughingTests.WindowBox, BoxWindow()), Finishing, settings)).Where(IsFinishing).Select(e => e.Plane.Origin).ToList();

        Assert.That(finishing.First(p => p.Y >= 7 - 1e-9).X, Is.EqualTo(210).Within(1e-6));
    }

    [Test]
    public void Open_chain_Finishing_Pass_runs_one_way_and_moves_onto_and_off_the_wall_perpendicular_to_it()
    {
        // The notch y −5..5 up to x = 150 is open at x = 100. Climb runs in along y = −5 and out along y = +5, both
        // ends beyond the end face at x = 77.
        var finishing = FinishingFromDescent(Cutting(Plan(CutOf(SwarfContourRoughingTests.NotchBox, BoxNotch()), Finishing)));
        var beyond = StartFaceX - (Tool6.Radius + 20);
        var depth = finishing[1].Z;

        Assert.Multiple(() =>
        {
            Assert.That(finishing[0].IsEqualTo(new Point(beyond, -1.8, depth), 1e-6), Is.True, $"{finishing[0]}");
            Assert.That(finishing[1].IsEqualTo(new Point(beyond, -2, depth), 1e-6), Is.True, $"{finishing[1]}");
            Assert.That(finishing[^2].IsEqualTo(new Point(beyond, 2, depth), 1e-6), Is.True, $"{finishing[^2]}");
            Assert.That(finishing[^1].IsEqualTo(new Point(beyond, 1.8, depth), 1e-6), Is.True, $"{finishing[^1]}");
            var between = finishing.Skip(1).SkipLast(1).ToList();
            Assert.That(between, Has.All.Matches<Point>(p => Math.Abs(Math.Abs(p.Y) - 2) < 1e-6 || Math.Abs(p.X - 147) < 1e-6), "on the walls");
            var sides = between.Select(p => Math.Sign(p.Y)).Where(s => s != 0).ToList();
            Assert.That(sides.Zip(sides.Skip(1)).Count(p => p.First != p.Second), Is.EqualTo(1), "in along y = −5, out along y = +5");
            var inward = between.Where(p => Math.Abs(p.Y + 2) < 1e-6).Select(p => p.X).ToList();
            var outward = between.Where(p => Math.Abs(p.Y - 2) < 1e-6).Select(p => p.X).ToList();
            Assert.That(inward, Is.Ordered.Ascending);
            Assert.That(outward, Is.Ordered.Descending);
        });
    }

    [Test]
    public void The_Finishing_Pass_with_its_Lead_In_Out_and_overlap_runs_at_the_Finishing_Feed_Rate()
    {
        var cutting = Cutting(Plan(CutOf(SwarfContourRoughingTests.WindowBox, BoxWindow()), Finishing));
        var lastRoughing = cutting.FindLastIndex(e => e.Motion == MotionType.Feed && e.FeedRate == Feed);
        var afterRoughing = cutting.Skip(lastRoughing + 1).ToList();

        Assert.Multiple(() =>
        {
            Assert.That(afterRoughing.Where(e => e.Motion == MotionType.Feed), Has.All.Matches<ToolpathEntry>(IsFinishing));
            Assert.That(afterRoughing.Count(IsFinishing), Is.GreaterThan(8));
            Assert.That(cutting.Where(e => Math.Abs(e.Plane.Origin.Y) > 6.8 + 1e-6 && !NearBoxCorner(e.Plane.Origin)),
                Has.All.Matches<ToolpathEntry>(IsFinishing),
                "every move closer to the faces than the Wall Allowance");
        });
    }

    [Test]
    public void Finishing_Feed_Rate_defaults_to_the_Feed_Rate()
    {
        var cutting = Cutting(Plan(CutOf(SwarfContourRoughingTests.WindowBox, BoxWindow()), new SwarfContour { MaxDepthStep = 2 }));

        Assert.That(cutting.Where(e => e.Motion == MotionType.Feed).Select(e => e.FeedRate), Is.All.EqualTo(Feed));
    }

    [Test]
    public void Without_a_Finishing_Pass_there_is_no_Wall_Allowance_and_the_last_roughing_Pass_takes_the_Overrun()
    {
        var cut = CutOf(SwarfContourRoughingTests.WindowBox, BoxWindow());
        var cutting = Cutting(Plan(cut, Finishing with { FinishingPass = false }));
        var tips = cutting.Select(e => e.Plane.Origin).ToList();
        var awayFromCorners = tips.Where(p => !NearBoxCorner(p)).ToList();

        // The Rulings are vertical: those of the faces x = 200, 240 (tips at x = 203, 237) end at the inner rim at the
        // tip's y, the others at y = ±10. Rims are sampled polylines, so heights hold to about 1e-3.
        static bool AtOverrunDepth(Point tip) =>
            Math.Abs(tip.Z - (Height(InnerRadius, Math.Abs(tip.X - 220) > 16.9 && Math.Abs(tip.X - 220) < 17.1 ? tip.Y : 10) - 1)) < 1e-3;
        var deepTravel = tips.Zip(tips.Skip(1))
            .Where(p => AtOverrunDepth(p.First) && AtOverrunDepth(p.Second))
            .Sum(p => p.First.DistanceTo(p.Second));
        // One loop of the tip is about 2 × (40 + 20) mm plus the jumps at the four Corners; a Finishing Pass would
        // add another loop at that depth.
        Assert.Multiple(() =>
        {
            Assert.That(cutting.Where(e => e.Motion == MotionType.Feed).Select(e => e.FeedRate), Is.All.EqualTo(Feed));
            Assert.That(awayFromCorners.Max(p => Math.Abs(p.Y)), Is.EqualTo(7).Within(1e-6));
            Assert.That(awayFromCorners.Count(p => Math.Abs(p.Y) > 6.8 + 1e-6 && Math.Abs(p.Y) < 7 - 1e-6), Is.Zero, "no Lead In");
            Assert.That(tips.Min(p => p.Z), Is.EqualTo(LongFaceBottom - 1).Within(1e-6));
            Assert.That(deepTravel, Is.InRange(120, 180));
        });
    }

    [TestCase(3)]
    [TestCase(90)]
    public void On_a_round_hole_the_Finishing_Pass_loops_once_with_overlap_and_keeps_the_point_density(double rampDegrees)
    {
        // The tip circles at radius 2 inside the hole of radius 5; Lead In, overlap and Lead Out cover 3 × 6 mm.
        var settings = Settings() with { Linking = new LinkingSettings { RampAngle = rampDegrees * Math.PI / 180 } };
        var toolpath = Plan(CutOf(SwarfContourRoughingTests.HoleBody, CylinderHole(250, 5)), Finishing, settings);
        var entries = toolpath.Entries.ToList();
        var finishing = entries.Skip(entries.FindIndex(IsFinishing) - 1).Where(e => e.Motion == MotionType.Plunge || IsFinishing(e))
            .Select(e => e.Plane).ToList();
        var density = toolpath.Settings.Density;

        double Radial(Plane p) => new Vector(p.Origin.X - 250, p.Origin.Y, 0).Length;
        var travel = finishing.Zip(finishing.Skip(1)).Sum(p => p.First.Origin.DistanceTo(p.Second.Origin));
        Assert.Multiple(() =>
        {
            Assert.That(Radial(finishing[0]), Is.EqualTo(1.8).Within(1e-3), "descends at the roughing offset");
            Assert.That(Radial(finishing[^1]), Is.EqualTo(1.8).Within(1e-3), "off the wall by the Wall Allowance");
            Assert.That(finishing.Count(p => Radial(p) > 2 - 1e-3), Is.GreaterThan(5));
            Assert.That(travel, Is.EqualTo(2 * Math.PI * 2 + 2 * 6).Within(1), "one loop of the tip, overlap and Lead Out; thinned chords cut the arcs");
            var planes = toolpath.Entries.Select(e => e.Plane).ToList();
            foreach (var (a, b) in planes.Zip(planes.Skip(1)))
            {
                Assert.That(a.ZAxis.AngleTo(b.ZAxis), Is.LessThanOrEqualTo(density.MaxAngleStep));
                Assert.That(a.Origin.DistanceTo(b.Origin), Is.GreaterThanOrEqualTo(density.MinPointSpacing - 1e-9), $"{a.Origin} to {b.Origin}");
            }
        });
    }

    [Test]
    public void The_Finishing_Pass_on_a_slot_touches_the_Part_without_Gouges()
    {
        var toolpath = Plan(CutOf(SlotBody(), Slot()), Finishing);

        Assert.Multiple(() =>
        {
            Assert.That(toolpath.Entries.Count(IsFinishing), Is.GreaterThan(10));
            Assert.That(toolpath.Gouges, Is.Empty);
        });
    }

    [Test]
    public void A_flute_shorter_than_the_longest_Ruling_plus_Overrun_is_an_error_naming_the_required_length()
    {
        // The longest Rulings, at y = ±10, run from z = sqrt(525) to sqrt(300): 5.592 mm, plus 1 mm Overrun.
        var shortFlute = Tool.Create(6, 6).Value;

        var refused = Finishing.Plan(CutOf(SwarfContourRoughingTests.WindowBox, BoxWindow()), Settings(shortFlute));
        var withoutFinishing = (Finishing with { FinishingPass = false }).Plan(CutOf(SwarfContourRoughingTests.WindowBox, BoxWindow()), Settings(shortFlute));

        Assert.Multiple(() =>
        {
            Assert.That(refused.HasValue, Is.False);
            Assert.That(refused.Diagnostics.Single().Message, Does.Contain("6.592 mm").And.Contain("Flute Length 6 mm"));
            Assert.That(withoutFinishing.HasValue, Is.True);
        });
    }

    [TestCase("Wall Allowance")]
    [TestCase("Overrun")]
    public void Negative_finishing_distances_are_refused_naming_the_input(string input)
    {
        var strategy = input == "Overrun" ? Finishing with { Overrun = -1 } : Finishing with { WallAllowance = -0.1 };

        var result = strategy.Plan(CutOf(SwarfContourRoughingTests.WindowBox, BoxWindow()), Settings());

        Assert.That(result.Diagnostics.Single().Message, Does.StartWith(input));
    }

    [TestCase("Finishing Feed Rate")]
    [TestCase("Lead Length")]
    public void Non_positive_finishing_inputs_are_refused_naming_the_input(string input)
    {
        var strategy = input == "Finishing Feed Rate" ? Finishing with { FinishingFeedRate = 0 } : Finishing;
        var settings = input == "Lead Length" ? Settings() with { Linking = new LinkingSettings { LeadLength = 0 } } : Settings();

        var result = strategy.Plan(CutOf(SwarfContourRoughingTests.WindowBox, BoxWindow()), settings);

        Assert.That(result.Diagnostics.Single().Message, Does.StartWith(input));
    }
}
