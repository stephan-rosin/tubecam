using TubeCam.Core.Cuts;
using TubeCam.Core.Geometry;
using TubeCam.Core.Parts;
using TubeCam.Core.Tests.Parts;
using TubeCam.Core.Strategies;
using TubeCam.Core.Tests.Tubes;
using TubeCam.Core.Toolpaths;
using static TubeCam.Core.Tests.Cuts.CutFixtures;

namespace TubeCam.Core.Tests.Strategies;

/// <summary>Roughing Passes of Swarf Contour: Depth Steps, Ramps, direction, start and notch ends.</summary>
public class SwarfContourRoughingTests
{
    private const double DocTolerance = 0.001;
    private static readonly Tool Tool6 = Tool.Create(6, 20).Value;
    private static readonly double Tan3 = Math.Tan(3 * Math.PI / 180);

    /// <summary>Roughing alone: no Finishing Pass, so no Wall Allowance, and no Overrun on the last Pass.</summary>
    private static readonly SwarfContour RoughingOnly = new() { MaxDepthStep = 2, FinishingPass = false, Overrun = 0 };

    private static OperationSettings Settings(double rampDegrees = 3) => new()
    {
        Tool = Tool6,
        SpindleSpeed = 18000,
        FeedRate = 1200,
        RobotPosition = new Point(250, -1500, 600),
        Linking = new LinkingSettings { RampAngle = rampDegrees * Math.PI / 180 },
    };

    /// <summary>The Cut Body of the box windows, from inside the bore to above both fixture Tubes.</summary>
    internal static TriangleMesh WindowBox => MeshFixtures.Box(200, 240, -10, 10, 10, 50);

    internal static TriangleMesh NotchBox => MeshFixtures.Box(90, 150, -5, 5, 10, 50);

    internal static TriangleMesh HoleBody
    {
        get
        {
            var circle = Enumerable.Range(0, 256)
                .Select(i => (X: 250 + 5 * Math.Cos(2 * Math.PI * i / 256), Y: 5 * Math.Sin(2 * Math.PI * i / 256)))
                .ToList();
            return MeshFixtures.Prism(
                circle.Select(p => new Point(p.X, p.Y, 10)).ToList(),
                circle.Select(p => new Point(p.X, p.Y, 50)).ToList());
        }
    }

    private static Cut CutOf(TubeCam.Core.Tubes.Tube tube, TriangleMesh body, params WallFace[] faces)
    {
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

    /// <summary>The entries between the Approach's last rapid and the Retract.</summary>
    private static List<ToolpathEntry> Cutting(Toolpath toolpath) =>
        toolpath.Entries.Where(e => e.Motion is MotionType.Plunge or MotionType.Feed).ToList();

    /// <summary>
    /// A box window x 200..240, y −10..10 in the top of the elliptical Tube (outer 40 by 25, bore 35 by 20, major
    /// axes along world Z). Its vertical Rulings are 5 mm long at y = 0 and about 6.35 mm at y = ±10.
    /// </summary>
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

    /// <summary>Where a tip lies on the radius-offset Rulings: chain parameter, fraction of the depth and distance.</summary>
    internal static (double T, double Fraction, double Distance) OnOffsetRuling(CutChain chain, Point tip, double radius)
    {
        var best = (T: 0.0, Fraction: 0.0, Distance: double.PositiveInfinity);
        void Try(double t)
        {
            var segment = OffsetRuling(chain, t, radius);
            var fraction = segment.ClosestParameter(tip);
            var distance = segment.PointAt(fraction).DistanceTo(tip);
            if (distance < best.Distance) best = (t, fraction, distance);
        }

        const int coarse = 4000;
        for (var k = 0; k <= coarse; k++) Try(chain.Length * k / coarse);
        var step = chain.Length / coarse;
        var centre = best.T;
        for (var k = -1000; k <= 1000; k++) Try(centre + step * k / 500);
        return best;
    }

    private static bool NearBoxCorner(Point tip) =>
        new[] { 200.0, 240.0 }.Any(x => new[] { -10.0, 10.0 }.Any(y => new Vector(tip.X - x, tip.Y - y, 0).Length < 2 * Tool6.Radius));

    internal static Line OffsetRuling(CutChain chain, double t, double radius)
    {
        var ruling = chain.RulingAt(t);
        return new Line(ruling.From - chain.NormalAt(t, 0) * radius, ruling.To - chain.NormalAt(t, 1) * radius);
    }

    [Test]
    public void Feed_Passes_lie_at_equal_shares_of_the_local_Ruling_on_a_wall_of_varying_thickness()
    {
        var cut = CutOf(TubeFixtures.EllipticalWithEllipticalBore(), WindowBox, EllipticalBoxWindow());
        var chain = cut.Chain().Value;
        var lengths = Enumerable.Range(0, 400).Select(k => chain.RulingAt(chain.Length * k / 400).Length).ToList();
        Assert.That(lengths.Max(), Is.InRange(6.1, 8.0), "fixture: longest Ruling needs four Passes of 2 mm");
        Assert.That(lengths.Min(), Is.LessThan(lengths.Max() - 1), "fixture: the wall thickness varies");

        // Near the sharp inner Corners the offset planes of both faces meet, so a tip there has no single Ruling
        // (Corners are handled separately).
        var feeds = Cutting(Plan(cut, RoughingOnly))
            .Where(e => e.Motion == MotionType.Feed && !NearBoxCorner(e.Plane.Origin));

        var fractions = feeds.Select(e => OnOffsetRuling(chain, e.Plane.Origin, Tool6.Radius)).ToList();
        Assert.Multiple(() =>
        {
            Assert.That(fractions.Select(f => f.Distance), Is.All.LessThan(0.01));
            var levels = fractions.Select(f => Math.Round(f.Fraction * 4) / 4).Distinct().Order();
            Assert.That(levels, Is.EqualTo(new[] { 0.25, 0.5, 0.75, 1.0 }));
            Assert.That(fractions.Select(f => Math.Abs(f.Fraction * 4 - Math.Round(f.Fraction * 4))), Is.All.LessThan(1e-3));
            // The local Depth Step is a quarter of the local Ruling, never more than Max Depth Step.
            Assert.That(lengths.Select(l => l / 4), Is.All.LessThanOrEqualTo(2));
        });
    }

    [Test]
    public void Ramps_descend_along_the_path_at_the_Ramp_Angle_as_plunge_moves()
    {
        // On the face y = 10 of the box window the outer rim is straight at z = sqrt(625 - 100) and the Rulings are
        // vertical, so the depth along the Ruling is the drop in z of the tip, which runs at y = 7.
        var cutting = Cutting(Plan(CutOf(TubeFixtures.Circular(), WindowBox, BoxWindow()), RoughingOnly));
        static bool OnLongFace(Point tip) => Math.Abs(tip.Y - 7) < 1e-6 && tip.X > 200 - 1e-6 && tip.X < 240 + 1e-6;

        var ramps = cutting.Zip(cutting.Skip(1))
            .Where(p => p.Second.Motion == MotionType.Plunge && OnLongFace(p.First.Plane.Origin) && OnLongFace(p.Second.Plane.Origin))
            .ToList();

        Assert.Multiple(() =>
        {
            Assert.That(ramps, Has.Count.GreaterThanOrEqualTo(3), "one Ramp per Pass starts mid-face");
            foreach (var (a, b) in ramps)
            {
                var drop = a.Plane.Origin.Z - b.Plane.Origin.Z;
                var travel = Math.Abs(b.Plane.Origin.X - a.Plane.Origin.X);
                Assert.That(drop / travel, Is.EqualTo(Tan3).Within(1e-6), $"{a.Plane.Origin} to {b.Plane.Origin}");
            }
        });
    }

    [Test]
    public void A_90_degree_Ramp_Angle_plunges_along_the_Ruling_at_the_start_and_needs_no_wedge_cleanup()
    {
        var cut = CutOf(TubeFixtures.Circular(), WindowBox, BoxWindow());
        var chain = cut.Chain().Value;

        var cutting = Cutting(Plan(cut, RoughingOnly, Settings(rampDegrees: 90)));

        var plunges = cutting.Zip(cutting.Skip(1)).Where(p => p.Second.Motion == MotionType.Plunge).ToList();
        var start = new Point(220, 7, Height(OuterRadius, 10));
        Assert.Multiple(() =>
        {
            Assert.That(plunges, Has.Count.EqualTo(3), "three Passes");
            foreach (var (a, b) in plunges)
            {
                var move = b.Plane.Origin - a.Plane.Origin;
                Assert.That(move.Unitize().IsEqualTo(b.Plane.ZAxis, 1e-9), Is.True, $"{a.Plane.Origin} to {b.Plane.Origin}");
                Assert.That(new Point(b.Plane.Origin.X, b.Plane.Origin.Y, start.Z).IsEqualTo(start, 1e-6), Is.True);
            }
            var last = OnOffsetRuling(chain, cutting[^1].Plane.Origin, Tool6.Radius);
            Assert.That(cutting[^1].Plane.Origin.X, Is.EqualTo(220).Within(1e-6));
            Assert.That(last.Fraction, Is.EqualTo(1).Within(1e-6));
        });
    }

    [Test]
    public void After_the_last_Ramp_every_place_of_the_loop_is_cut_at_full_depth()
    {
        var cut = CutOf(TubeFixtures.Circular(), WindowBox, BoxWindow());
        var chain = cut.Chain().Value;

        var cutting = Cutting(Plan(cut, RoughingOnly));

        var atFullDepth = cutting.Select(e => OnOffsetRuling(chain, e.Plane.Origin, Tool6.Radius).Fraction > 1 - 1e-4).ToList();
        var fullDepthMoves = Enumerable.Range(1, cutting.Count - 1)
            .Where(i => atFullDepth[i - 1] && atFullDepth[i])
            .Select(i => new Line(cutting[i - 1].Plane.Origin, cutting[i].Plane.Origin))
            .ToList();
        Assert.Multiple(() =>
        {
            Assert.That(atFullDepth[^1], Is.True);
            for (var t = 0.0; t < chain.Length; t += 0.5)
            {
                var bottom = OffsetRuling(chain, t, Tool6.Radius).To;
                if (NearBoxCorner(bottom)) continue;
                Assert.That(fullDepthMoves.Min(m => m.DistanceTo(bottom)), Is.LessThan(0.06), $"t {t}: {bottom}");
            }
        });
    }

    [TestCase(MillingDirection.Climb, -1)]
    [TestCase(MillingDirection.Conventional, 1)]
    public void Climb_keeps_the_Part_on_the_right_seen_from_outside_and_Conventional_on_the_left(MillingDirection direction, int xSign)
    {
        // On the face y = 10 the Part lies at y > 10: seen from above it is on the right when travelling towards −x.
        var cutting = Cutting(Plan(CutOf(TubeFixtures.Circular(), WindowBox, BoxWindow()), RoughingOnly with { MillingDirection = direction }));

        var moves = cutting.Zip(cutting.Skip(1))
            .Where(p => Math.Abs(p.First.Plane.Origin.Y - 7) < 1e-6 && Math.Abs(p.Second.Plane.Origin.Y - 7) < 1e-6)
            .Select(p => p.Second.Plane.Origin.X - p.First.Plane.Origin.X)
            .Where(dx => Math.Abs(dx) > 1e-9)
            .ToList();

        Assert.That(moves, Has.Count.GreaterThan(3));
        Assert.That(moves.Select(Math.Sign), Is.All.EqualTo(xSign));
    }

    [Test]
    public void A_closed_chain_starts_in_the_middle_of_its_longest_Wall_Face_at_depth_0()
    {
        var first = Cutting(Plan(CutOf(TubeFixtures.Circular(), WindowBox, BoxWindow()), RoughingOnly))[0];

        Assert.That(first.Plane.Origin.IsEqualTo(new Point(220, 7, Height(OuterRadius, 10)), 1e-6), Is.True, $"{first.Plane.Origin}");
    }

    [Test]
    public void A_Start_Point_moves_the_start_to_the_closest_point_of_the_outer_boundary()
    {
        var strategy = RoughingOnly with { StartPoint = new Point(230, -14, 30) };

        var first = Cutting(Plan(CutOf(TubeFixtures.Circular(), WindowBox, BoxWindow()), strategy))[0];

        Assert.That(first.Plane.Origin.IsEqualTo(new Point(230, -7, Height(OuterRadius, 10)), 1e-6), Is.True, $"{first.Plane.Origin}");
    }

    [Test]
    public void Passes_on_a_notch_zigzag_beyond_the_end_face_with_free_air_descents_and_horizontal_feed_in()
    {
        // The notch y −5..5 up to x = 150 is open at the start end face x = 100. Its 5.1 mm Rulings need 3 Passes.
        var cutting = Cutting(Plan(CutOf(TubeFixtures.Circular(), NotchBox, BoxNotch()), RoughingOnly));
        var beyond = StartFaceX - (Tool6.Radius + 20);
        bool Outside(ToolpathEntry e) => Math.Abs(e.Plane.Origin.X - beyond) < 1e-6;

        var outsideSides = cutting.Where(Outside).Select(e => Math.Sign(e.Plane.Origin.Y)).ToList();
        var turns = outsideSides.Zip(outsideSides.Skip(1)).Count(p => p.First != p.Second);
        var descents = cutting.Skip(1).Where(e => e.Motion == MotionType.Plunge).ToList();
        Assert.Multiple(() =>
        {
            // Climb with the Part on the right seen from outside: in along y = −5, out along y = +5.
            Assert.That(cutting[0].Plane.Origin.IsEqualTo(new Point(beyond, -2, Height(OuterRadius, 5)), 1e-6), Is.True, $"{cutting[0].Plane.Origin}");
            Assert.That(Outside(cutting[^1]), Is.True, $"{cutting[^1].Plane.Origin}");
            Assert.That(turns, Is.EqualTo(3), "three Passes, each from one end to the other");
            Assert.That(descents, Has.Count.EqualTo(3));
            Assert.That(descents, Has.All.Matches<ToolpathEntry>(Outside), "no Ramp in the material");
            foreach (var i in Enumerable.Range(1, cutting.Count - 2).Where(i => cutting[i].Motion == MotionType.Plunge))
            {
                var feedIn = cutting[i + 1];
                Assert.That(feedIn.Motion, Is.EqualTo(MotionType.Feed));
                Assert.That(feedIn.Plane.Origin.Z, Is.EqualTo(cutting[i].Plane.Origin.Z).Within(1e-6), "horizontal");
                Assert.That(feedIn.Plane.Origin.X, Is.GreaterThan(beyond + 1));
            }
        });
    }

    [Test]
    public void A_Ramp_longer_than_the_loop_keeps_descending_into_the_next_loop_and_ends_at_full_depth()
    {
        // The tip circles at radius 2 inside a hole of radius 5, about 12.6 mm per loop; a 1.7 mm Depth Step at 3°
        // needs a Ramp of about 32 mm.
        var cut = CutOf(TubeFixtures.Circular(), HoleBody, CylinderHole(250, 5));
        var chain = cut.Chain().Value;

        var cutting = Cutting(Plan(cut, RoughingOnly));

        // The hole is a 256-gon, so the measured depth fraction is accurate to about 0.003.
        const double accuracy = 0.003;
        var depths = cutting.Select(e => OnOffsetRuling(chain, e.Plane.Origin, Tool6.Radius).Fraction).ToList();
        Assert.Multiple(() =>
        {
            Assert.That(depths.Zip(depths.Skip(1)).All(p => p.Second >= p.First - accuracy), Is.True, "never climbs back");
            Assert.That(depths[^1], Is.EqualTo(1).Within(accuracy));
            var fullDepthTravel = cutting.Zip(cutting.Skip(1)).Zip(depths.Zip(depths.Skip(1)))
                .Where(p => p.Second.First > 1 - accuracy && p.Second.Second > 1 - accuracy)
                .Sum(p => p.First.First.Plane.Origin.DistanceTo(p.First.Second.Plane.Origin));
            Assert.That(fullDepthTravel, Is.GreaterThan(2 * Math.PI * 2 * 0.99), "one whole loop at full depth");
        });
    }

    [TestCase(0)]
    [TestCase(91)]
    public void A_Ramp_Angle_outside_0_to_90_degrees_is_refused(double degrees)
    {
        var result = RoughingOnly.Plan(CutOf(TubeFixtures.Circular(), WindowBox, BoxWindow()), Settings(degrees));

        Assert.Multiple(() =>
        {
            Assert.That(result.HasValue, Is.False);
            Assert.That(result.Diagnostics.Single().Message, Does.StartWith("Ramp Angle").And.Contain("90"));
        });
    }
}
