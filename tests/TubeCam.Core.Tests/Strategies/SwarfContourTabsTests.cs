using TubeCam.Core.Cuts;
using TubeCam.Core.Geometry;
using TubeCam.Core.Parts;
using TubeCam.Core.Strategies;
using TubeCam.Core.Tests.Tubes;
using TubeCam.Core.Toolpaths;
using static TubeCam.Core.Tests.Cuts.CutFixtures;

namespace TubeCam.Core.Tests.Strategies;

/// <summary>Swarf Contour Tabs: placement by count or positions, and the lift of every Pass inside a Tab.</summary>
public class SwarfContourTabsTests
{
    private const double DocTolerance = 0.001;
    private const double FinishingFeed = 800;
    private static readonly Tool Tool6 = Tool.Create(6, 20).Value;

    /// <summary>The inner rim of the faces y = ±10 of the box window, where their vertical Rulings end.</summary>
    private static readonly double LongFaceBottom = Height(InnerRadius, 10);

    private static readonly SwarfContour Finishing = new() { MaxDepthStep = 2, FinishingFeedRate = FinishingFeed };

    private static OperationSettings Settings() => new()
    {
        Tool = Tool6,
        SpindleSpeed = 18000,
        FeedRate = 1200,
        RobotPosition = new Point(250, -1500, 600),
    };

    private static Cut CutOf(TriangleMesh body, params WallFace[] faces)
    {
        var tube = TubeFixtures.Circular();
        var cut = Cut.Create(tube, faces, DocTolerance);
        Assert.That(cut.HasValue, Is.True, string.Join("; ", cut.Diagnostics.Select(d => d.Message)));
        return cut.Value.WithPart(Part.Compose(tube, [body]));
    }

    private static Cut BoxWindowCut => CutOf(SwarfContourRoughingTests.WindowBox, BoxWindow());

    /// <summary>Planes kept at least every 0.5 mm and at every kink, so lifted regions show to about 0.5 mm.</summary>
    private static OperationSettings DenseSettings() => Settings() with { Density = PointDensity.Create(0.001, minPointSpacing: 0.5).Value };

    private static Cut BoxNotchCut => CutOf(SwarfContourRoughingTests.NotchBox, BoxNotch());

    private static Toolpath Plan(Cut cut, SwarfContour strategy, OperationSettings? settings = null)
    {
        var result = strategy.Plan(cut, settings ?? Settings());
        Assert.That(result.HasValue, Is.True, string.Join("; ", result.Diagnostics.Select(d => d.Message)));
        return result.Value;
    }

    private static List<ToolpathEntry> Cutting(Toolpath toolpath) =>
        toolpath.Entries.Where(e => e.Motion is MotionType.Plunge or MotionType.Feed).ToList();

    private static bool IsFinishing(ToolpathEntry e) => e.Motion == MotionType.Feed && e.FeedRate == FinishingFeed;

    /// <summary>
    /// The highest the tip may lie on the face y = 10 at <paramref name="x"/> next to a Tab centred at
    /// <paramref name="centre"/>: Tab Height above the inner rim over Tab Width, then down at 45°.
    /// </summary>
    /// <summary>
    /// Tab tip height: Tab Height above the highest inner surface under the tip disc, which lies at the kerf edge
    /// away from the Wall Face (y = 4 for the tool centre at y = 7).
    /// </summary>
    private static double TabBase(double height, double toolY = 7) => Height(InnerRadius, toolY - Tool6.Radius) + height;

    private static double TabZ(double x, double centre, double width = 5, double height = 1, double toolY = 7) =>
        TabBase(height, toolY) - Math.Max(0, Math.Abs(x - centre) - width / 2 - Tool6.Radius);

    [Test]
    public void Inside_a_Tab_every_Pass_keeps_its_tip_Tab_Height_above_the_inner_rim_over_Tab_Width_with_45_degree_flanks()
    {
        var strategy = Finishing with { TabPositions = [new Point(230, 10, 23)] };

        var cutting = Cutting(Plan(BoxWindowCut, strategy));

        // Roughing runs at y = 6.8 (Wall Allowance), the Finishing Pass at y = 7; both on the face y = 10.
        var roughing = cutting.Where(e => !IsFinishing(e) && Math.Abs(e.Plane.Origin.Y - 6.8) < 1e-6)
            .Select(e => e.Plane.Origin).Where(p => p.X > 210 && p.X < 236).ToList();
        // The tool stops at x = 237 where it touches the face x = 240 too; the Tab's flank end beyond that lies in
        // the inner Corner, where the tool stands at the Corner and plunges to full depth.
        var finishing = cutting.Where(e => IsFinishing(e) && Math.Abs(e.Plane.Origin.Y - 7) < 1e-6)
            .Select(e => e.Plane.Origin).Where(p => p.X > 222 && p.X < 237 - 1e-6).ToList();
        Assert.Multiple(() =>
        {
            Assert.That(roughing.Where(p => p.Z < TabZ(p.X, 230, toolY: 6.8) - 1e-6), Is.Empty, "no Pass enters the Tab");
            Assert.That(roughing.Where(p => Math.Abs(p.X - 230) < 6 && Math.Abs(p.Z - TabZ(p.X, 230, toolY: 6.8)) < 1e-6),
                Is.Not.Empty, "the last roughing Pass runs on the Tab");

            // The Finishing Pass is 1 mm below the inner rim outside the Tab and follows the Tab exactly inside it.
            foreach (var p in finishing)
                Assert.That(p.Z, Is.EqualTo(Math.Max(LongFaceBottom - 1, TabZ(p.X, 230))).Within(1e-6), $"{p}");
            // Thinning may cut the kinks by the Chord Tolerance, so the profile is checked between the planes.
            var ordered = finishing.OrderBy(p => p.X).ToList();
            for (var x = ordered[0].X + 0.01; x <= ordered[^1].X; x += 0.1)
            {
                var b = ordered.FindIndex(p => p.X >= x);
                var (p0, p1) = (ordered[b - 1], ordered[b]);
                var z = p0.Z + (p1.Z - p0.Z) * (x - p0.X) / (p1.X - p0.X);
                Assert.That(z, Is.EqualTo(Math.Max(LongFaceBottom - 1, TabZ(x, 230))).Within(0.06), $"45° flanks at x = {x}");
            }
        });
    }

    /// <summary>Tab Width plus a 45° flank on each side from the Finishing Pass's depth (Overrun 1) to the Tab.</summary>
    private static double Footprint(double width = 5) => width + 2 * Tool6.Radius + 2 * (1 + 1 + Height(InnerRadius, 4) - Height(InnerRadius, 10));

    /// <summary>
    /// The chain parameter ranges where the Finishing Pass, on the Wall Faces, lies above full depth plus Overrun:
    /// each is one Tab with its flanks.
    /// </summary>
    private static List<(double Start, double End)> LiftedRanges(Cut cut, Toolpath toolpath, double width = 5)
    {
        var chain = cut.Chain().Value;
        var lifted = new List<double>();
        foreach (var tip in Cutting(toolpath).Where(IsFinishing).Select(e => e.Plane.Origin))
        {
            if (NearCorner(chain, tip)) continue;
            var (t, depth, beyond, distance) = OnExtendedOffsetRuling(chain, tip);
            if (distance < 1e-4 && depth < beyond - 1e-4) lifted.Add(t);
        }
        // Collinear planes are thinned away, so a Tab's flat top may show only at its ends.
        var ranges = new List<(double Start, double End)>();
        foreach (var t in lifted.Order())
        {
            if (ranges.Count > 0 && t - ranges[^1].End < Footprint(width) * 0.75) ranges[^1] = (ranges[^1].Start, t);
            else ranges.Add((t, t));
        }
        return ranges;
    }

    /// <summary>
    /// Where a tip lies on the radius-offset Rulings extended past their inner end by the Overrun: chain parameter,
    /// depth from the outer end, the full depth plus Overrun there, and the distance.
    /// </summary>
    private static (double T, double Depth, double Beyond, double Distance) OnExtendedOffsetRuling(CutChain chain, Point tip)
    {
        var best = (T: 0.0, Depth: 0.0, Beyond: 0.0, Distance: double.PositiveInfinity);
        void Try(double t)
        {
            var ruling = SwarfContourRoughingTests.OffsetRuling(chain, t, Tool6.Radius);
            var extended = ruling.Extend(0, 1 + 1e-3);
            var distance = extended.DistanceTo(tip);
            if (distance < best.Distance) best = (t, extended.ClosestParameter(tip) * extended.Length, ruling.Length + 1, distance);
        }

        const int coarse = 4000;
        for (var k = 0; k <= coarse; k++) Try(chain.Length * k / coarse);
        var step = chain.Length / coarse;
        var centre = best.T;
        for (var k = -1000; k <= 1000; k++) Try(centre + step * k / 500);
        return best;
    }

    /// <summary>Tips near a Corner are ambiguous between the offset Rulings of its two faces.</summary>
    private static bool NearCorner(CutChain chain, Point tip) =>
        chain.Corners.Any(c => c.Ruling.ClosestPoint(tip).DistanceTo(tip) < Tool6.Radius + 2);

    private static double Centre((double Start, double End) range) => (range.Start + range.End) / 2;

    /// <summary>The Lead In and overlap of the box window: two Lead Lengths back from the start x = 220 on y = 10 (Climb).</summary>
    private static (double Start, double End) BoxLeadRegion(CutChain chain)
    {
        var start = chain.ClosestParameter(new Point(220, 10, Height(OuterRadius, 10)));
        return (start - 2 * Tool6.Diameter, start);
    }

    private static void AssertClear((double Start, double End) range, IEnumerable<double> corners, (double Start, double End) lead, double width = 5)
    {
        // The detected range may miss the outermost 0.5 mm of each flank; its centre is exact to about that.
        var (from, to) = (Centre(range) - Footprint(width) / 2 - 0.6, Centre(range) + Footprint(width) / 2 + 0.6);
        Assert.That(to - from, Is.GreaterThan(range.End - range.Start), "the range is one Tab");
        foreach (var corner in corners) Assert.That(corner < from || corner > to, Is.True, $"Corner {corner} in Tab {from}..{to}");
        Assert.That(to < lead.Start || from > lead.End, Is.True, $"Lead In region {lead} in Tab {from}..{to}");
    }

    [Test]
    public void A_Tab_leaves_Tab_Height_of_material_across_the_whole_kerf_on_the_curved_Tube()
    {
        var strategy = Finishing with { TabPositions = [new Point(230, 10, 23)] };
        var plateau = Cutting(Plan(BoxWindowCut, strategy)).Where(IsFinishing)
            .Select(e => e.Plane.Origin).Where(p => Math.Abs(p.Y - 7) < 1e-6 && Math.Abs(p.X - 230) <= 5.5)
            .ToList();

        Assert.That(plateau, Is.Not.Empty);
        foreach (var tip in plateau)
            for (var y = 10 - 2 * Tool6.Radius; y <= 10; y += 0.25)
                Assert.That(tip.Z - Height(InnerRadius, y), Is.GreaterThanOrEqualTo(1 - 0.06), $"material at y = {y} under {tip}");
    }

    [Test]
    public void Tabs_by_count_are_spaced_evenly_along_the_outer_boundary_clear_of_Corners_and_the_Lead_In_region()
    {
        var cut = BoxWindowCut;
        var chain = cut.Chain().Value;

        var ranges = LiftedRanges(cut, Plan(cut, Finishing with { TabCount = 2, TabWidth = 1 }, DenseSettings()), 1);

        Assert.That(ranges, Has.Count.EqualTo(2), string.Join(", ", ranges));
        Assert.Multiple(() =>
        {
            Assert.That(Centre(ranges[1]) - Centre(ranges[0]), Is.EqualTo(chain.Length / 2).Within(1));
            foreach (var range in ranges)
            {
                Assert.That(range.End - range.Start, Is.InRange(Footprint(1) - 6, Footprint(1) + 1.2), $"Tab Width plus flanks, clipped near Corners {range}");
                AssertClear(range, chain.Corners.Select(c => c.Parameter).Append(chain.Length), BoxLeadRegion(chain), 1);
            }
        });
    }

    [Test]
    public void Tabs_that_cannot_lie_evenly_move_clear_of_Corners_and_the_Lead_In_region()
    {
        var cut = BoxWindowCut;
        var chain = cut.Chain().Value;

        var ranges = LiftedRanges(cut, Plan(cut, Finishing with { TabCount = 3, TabWidth = 1 }, DenseSettings()), 1);

        Assert.That(ranges, Has.Count.EqualTo(3), string.Join(", ", ranges));
        Assert.Multiple(() =>
        {
            foreach (var range in ranges)
                AssertClear(range, chain.Corners.Select(c => c.Parameter).Append(chain.Length), BoxLeadRegion(chain), 1);
        });
    }

    [Test]
    public void Tabs_on_an_open_chain_lie_evenly_between_its_ends_clear_of_Corners()
    {
        var cut = BoxNotchCut;
        var chain = cut.Chain().Value;

        var ranges = LiftedRanges(cut, Plan(cut, Finishing with { TabCount = 2 }, DenseSettings()));

        Assert.That(ranges, Has.Count.EqualTo(2), string.Join(", ", ranges));
        Assert.Multiple(() =>
        {
            Assert.That(Centre(ranges[0]), Is.EqualTo(chain.Length / 4).Within(1));
            Assert.That(Centre(ranges[1]), Is.EqualTo(chain.Length * 3 / 4).Within(1));
            foreach (var range in ranges)
                AssertClear(range, chain.Corners.Select(c => c.Parameter).Concat([0, chain.Length]), (-1, -1));
        });
    }

    [Test]
    public void Tab_Positions_override_Tab_Count()
    {
        var cut = BoxWindowCut;
        var chain = cut.Chain().Value;

        var ranges = LiftedRanges(cut, Plan(cut, Finishing with { TabCount = 3, TabPositions = [new Point(230, 10, 23)] }, DenseSettings()));

        Assert.That(ranges, Has.Count.EqualTo(1), string.Join(", ", ranges));
        Assert.That(Centre(ranges[0]), Is.EqualTo(chain.ClosestParameter(new Point(230, 10, 23))).Within(3));
    }

    [Test]
    public void Tab_Count_0_gives_no_Tabs()
    {
        var cut = BoxWindowCut;

        Assert.That(LiftedRanges(cut, Plan(cut, Finishing with { TabCount = 0 }, DenseSettings())), Is.Empty);
    }

    [Test]
    public void More_Tabs_than_fit_clear_of_Corners_and_the_Lead_In_region_are_an_error()
    {
        var result = (Finishing with { TabCount = 12 }).Plan(BoxWindowCut, Settings());

        Assert.That(result.HasValue, Is.False);
        Assert.That(result.Diagnostics.Single().Message, Does.StartWith("12 Tabs do not fit"));
    }

    [Test]
    public void A_Tab_Position_on_a_Corner_is_kept_with_a_warning_at_the_position()
    {
        var position = new Point(240, 10, 23);

        var result = (Finishing with { TabPositions = [position] }).Plan(BoxWindowCut, Settings());

        Assert.That(result.HasValue, Is.True);
        var warning = result.Diagnostics.Single(d => d.Message.Contains("Tab Position"));
        Assert.That(warning.Severity, Is.EqualTo(TubeCam.Core.Diagnostics.Severity.Warning));
        Assert.That(warning.Location, Is.EqualTo(position));
    }

    [TestCase(-1, 5, 1, "Tab Count must not be negative")]
    [TestCase(1, 0, 1, "Tab Width must be greater than zero")]
    [TestCase(1, 5, 0, "Tab Height must be greater than zero")]
    public void Invalid_Tab_inputs_are_refused(int count, double width, double height, string message)
    {
        var result = (Finishing with { TabCount = count, TabWidth = width, TabHeight = height }).Plan(BoxWindowCut, Settings());

        Assert.That(result.HasValue, Is.False);
        Assert.That(result.Diagnostics.Select(d => d.Message), Has.Some.StartsWith(message));
    }
}
