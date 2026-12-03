using TubeCam.Core.Cuts;
using TubeCam.Core.Geometry;
using TubeCam.Core.Parts;
using TubeCam.Core.Strategies;
using TubeCam.Core.Tests.Parts;
using TubeCam.Core.Toolpaths;
using static TubeCam.Core.Tests.Cuts.CutFixtures;

namespace TubeCam.Core.Tests.Strategies;

/// <summary>Swarf Contour on chains selected from Cuts with Wall Faces stacked through the wall.</summary>
public class SwarfContourStackedTests
{
    private const double DocTolerance = 0.001;
    private const double HoleX = 250;
    private const double KinkRadius = 6;
    private const double KinkHeight = 22.5;
    private static readonly double Degree = Math.PI / 180;
    private static readonly Tool Tool4 = Tool.Create(4, 20).Value;
    private static readonly SwarfContour RoughingOnly = new() { MaxDepthStep = 1, FinishingPass = false, Overrun = 0 };

    private static OperationSettings Settings() => new()
    {
        Tool = Tool4,
        SpindleSpeed = 18000,
        FeedRate = 1200,
        RobotPosition = new Point(250, -1500, 600),
    };

    /// <summary>
    /// A <see cref="StackedHole"/> with its Part: the Cut Body follows both faces, lofted through the
    /// Wall Kink.
    /// </summary>
    private static Cut StackedHoleCut(double upperOverhang, double lowerOverhang)
    {
        var cut = Cut.Create(Tube, StackedHole(HoleX, KinkRadius, KinkHeight, upperOverhang, lowerOverhang), DocTolerance);
        Assert.That(cut.HasValue, Is.True, string.Join("; ", cut.Diagnostics.Select(d => d.Message)));
        List<Point> Loop(double z, double overhang)
        {
            var radius = KinkRadius - (z - KinkHeight) * Math.Tan(overhang);
            return Enumerable.Range(0, 256)
                .Select(i => new Point(HoleX + radius * Math.Cos(2 * Math.PI * i / 256), radius * Math.Sin(2 * Math.PI * i / 256), z))
                .ToList();
        }
        var body = MeshFixtures.Loft(Loop(10, lowerOverhang), Loop(KinkHeight, lowerOverhang), Loop(30, upperOverhang));
        return cut.Value.WithPart(Part.Compose(Tube, [body]));
    }

    private static Toolpath Plan(Cut cut, SwarfContour strategy)
    {
        var result = strategy.Plan(cut, Settings());
        Assert.That(result.HasValue, Is.True, string.Join("; ", result.Diagnostics.Select(d => d.Message)));
        return result.Value;
    }

    private static List<ToolpathEntry> Cutting(Toolpath toolpath) =>
        toolpath.Entries.Where(e => e.Motion is MotionType.Plunge or MotionType.Feed).ToList();

    [Test]
    public void Depth_Steps_of_the_chain_below_a_Wall_Kink_are_measured_from_the_Wall_Kink()
    {
        // A 45° chamfer above a vertical hole of radius 6; the face below it reaches 2.5 to 3.4 mm from the kink
        // to the bore, so 1 mm steps give four Passes.
        var cut = StackedHoleCut(-45 * Degree, 0);

        var toolpath = Plan(cut, RoughingOnly with { WallFaceIndices = [1] });

        var cutting = Cutting(toolpath);
        var depths = cutting.Select(e => KinkHeight - e.Plane.Origin.Z).ToList();
        Assert.Multiple(() =>
        {
            Assert.That(toolpath.Gouges, Is.Empty);
            Assert.That(depths[0], Is.EqualTo(0).Within(1e-9), "the first Pass ramps in from the Wall Kink");
            Assert.That(depths.Min(), Is.GreaterThanOrEqualTo(-1e-9), "no Pass above the Wall Kink");
            Assert.That(cutting.Select(e => Radial(e.Plane.Origin)), Is.All.EqualTo(KinkRadius - Tool4.Radius).Within(1e-3));
            // At y = 0 the Ruling runs from the kink to the bore at z = 20: 2.5 mm in four equal Depth Steps.
            var atYZero = cutting.Where(e => Math.Abs(e.Plane.Origin.Y) < 1e-6 && e.Motion == MotionType.Feed)
                .Select(e => Math.Round((KinkHeight - e.Plane.Origin.Z) / 0.625, 6))
                .Distinct().Order();
            Assert.That(atYZero, Is.SubsetOf(new[] { 1.0, 2.0, 3.0, 4.0 }));
            Assert.That(depths.Max(), Is.EqualTo(KinkHeight - Height(InnerRadius, KinkRadius)).Within(1e-3));
        });
    }

    [Test]
    public void Without_Inner_Clear_the_last_Pass_has_no_Overrun_and_its_tip_disc_stops_at_the_face_below()
    {
        // The lip edge leans 10° over the hole and the face below it only 5°, so the lip edge is not Inner Clear.
        var cut = StackedHoleCut(10 * Degree, 5 * Degree);

        var toolpath = Plan(cut, new SwarfContour { MaxDepthStep = 1, Overrun = 1, WallFaceIndices = [0] });

        var cutting = Cutting(toolpath);
        var deepest = cutting.Select(e => DiscPenetration(e.Plane)).ToList();
        Assert.Multiple(() =>
        {
            Assert.That(toolpath.Gouges, Is.Empty, string.Join("; ", toolpath.Gouges.Select(g => $"{g.Penetration} at {g.Location}")));
            // The fixture's 256-gon departs from the analytic cone by up to 0.0005 mm.
            Assert.That(deepest.Max(), Is.LessThanOrEqualTo(1e-3), "the tip disc never enters the face below");
            // As deep as possible: at its deepest the disc touches the face below.
            Assert.That(deepest.Max(), Is.EqualTo(0).Within(1e-3));
            Assert.That(cutting.Min(e => e.Plane.Origin.Z), Is.GreaterThan(KinkHeight - 1), "no Overrun below the Wall Kink");
        });
    }

    [Test]
    public void Where_the_face_is_Inner_Clear_the_last_Pass_keeps_its_Overrun()
    {
        var cut = StackedHoleCut(-45 * Degree, 0);

        var toolpath = Plan(cut, new SwarfContour { MaxDepthStep = 1, Overrun = 1, WallFaceIndices = [1] });

        var lowest = Cutting(toolpath).Min(e => e.Plane.Origin.Z);
        // Vertical Rulings: at y = ±4 (the tip's offset) the bore lies at z = sqrt(400 - 36) below the Rim point.
        Assert.That(lowest, Is.EqualTo(Height(InnerRadius, KinkRadius) - 1).Within(1e-3));
    }

    [Test]
    public void Without_a_selection_or_with_a_face_that_is_not_Outer_Clear_the_operation_is_refused_with_the_Cut_error()
    {
        var cut = StackedHoleCut(10 * Degree, 5 * Degree);

        var all = RoughingOnly.Plan(cut, Settings());
        var selected = (RoughingOnly with { WallFaceIndices = [1] }).Plan(cut, Settings());

        Assert.Multiple(() =>
        {
            Assert.That(all.HasValue, Is.False);
            Assert.That(all.Diagnostics.Single().Message, Does.Contain("stacked"));
            Assert.That(selected.HasValue, Is.False);
            Assert.That(selected.Diagnostics.Single().Message, Does.StartWith("Wall Face 1 is not Outer Clear"));
        });
    }

    [Test]
    public void An_open_chain_between_Wall_Faces_ramps_from_each_turnaround_and_cleans_up_back_along_the_path()
    {
        // The lower band of a chamfered box window, three sides: an open chain whose ends meet the fourth lower face,
        // not a Tube end face. Its longest Ruling (2.9 mm at y = ±6) needs three 1 mm Depth Steps.
        var faces = StackedBox(-30 * Degree, 0);
        var cut = Cut.Create(Tube, faces, DocTolerance).Value.WithPart(Part.Compose(Tube, [MeshFixtures.Box(200, 240, -6, 6, 10, 30)]));
        var chain = cut.Chain([3, 5, 7]).Value;

        var cutting = Cutting(Plan(cut, RoughingOnly with { WallFaceIndices = [3, 5, 7] }));

        var t = cutting.Select(e => chain.ClosestParameter(e.Plane.Origin with { Z = 22 })).ToList();
        var ends = Enumerable.Range(0, cutting.Count).Where(i => t[i] < 1e-6 || t[i] > chain.Length - 1e-6).ToList();
        var lastPlunge = cutting.FindLastIndex(e => e.Motion == MotionType.Plunge);
        Assert.Multiple(() =>
        {
            Assert.That(ends.Select(i => t[i] < 1 ? 0 : 1).Distinct().Count(), Is.EqualTo(2), "the Passes reach both chain ends");
            // Each Pass after the first begins at the turnaround it arrived at, ramping down along the path.
            foreach (var i in ends.Where(i => i > 0 && i < lastPlunge))
                Assert.That(cutting[i + 1].Motion, Is.EqualTo(MotionType.Plunge), $"after the turnaround at entry {i}");
            foreach (var (a, b) in cutting.Zip(cutting.Skip(1)).Where(p => p.Second.Motion == MotionType.Plunge))
            {
                var drop = a.Plane.Origin.Z - b.Plane.Origin.Z;
                var travel = (b.Plane.Origin - a.Plane.Origin).ProjectPerpendicularTo(Vector.ZAxis).Length;
                Assert.That(drop, Is.LessThanOrEqualTo(Math.Tan(3 * Degree) * travel + 1e-9), $"{a.Plane.Origin} to {b.Plane.Origin}");
            }
            // The last Pass ramped, so the tool runs back along the whole path at full depth.
            var cleanup = cutting.Skip(lastPlunge + 1).ToList();
            Assert.That(cleanup, Has.All.Matches<ToolpathEntry>(e => e.Motion == MotionType.Feed));
            Assert.That(t[^1] < 1e-6 || t[^1] > chain.Length - 1e-6, Is.True, "cleanup ends at a chain end");
            Assert.That(Math.Abs(t[^1] - t[lastPlunge]), Is.GreaterThan(1), "cleanup runs back along the path");
        });
    }

    private static double Radial(Point p) => new Vector(p.X - HoleX, p.Y, 0).Length;

    /// <summary>
    /// How far the tool's tip disc reaches into the face below the Wall Kink of the lip hole (a cone leaning 5° over
    /// the hole from the kink circle downward), measured along that face's normal near the disc.
    /// </summary>
    private static double DiscPenetration(Plane plane)
    {
        var tip = plane.Origin;
        var radial = new Vector(tip.X - HoleX, tip.Y, 0).Unitize();
        var kink = new Point(HoleX, 0, KinkHeight) + radial * KinkRadius;
        var normal = radial * Math.Cos(5 * Degree) + Vector.ZAxis * Math.Sin(5 * Degree);
        var axis = plane.ZAxis;
        return (tip - kink).Dot(normal) + Tool4.Radius * normal.ProjectPerpendicularTo(axis).Length;
    }
}
