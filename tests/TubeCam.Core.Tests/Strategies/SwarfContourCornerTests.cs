using TubeCam.Core.Cuts;
using TubeCam.Core.Diagnostics;
using TubeCam.Core.Geometry;
using TubeCam.Core.Parts;
using TubeCam.Core.Strategies;
using TubeCam.Core.Toolpaths;
using static TubeCam.Core.Tests.Cuts.CutFixtures;

namespace TubeCam.Core.Tests.Strategies;

/// <summary>Swarf Contour at Corners, on twisted Wall Faces and in narrow openings.</summary>
public class SwarfContourCornerTests
{
    private const double DocTolerance = 0.001;
    private static readonly Tool Tool6 = Tool.Create(6, 20).Value;

    private static readonly Lazy<Part> BoxWindowPart = new(() => PartOf(BoxWindowBody()));
    private static readonly Lazy<Part> LWindowPart = new(() => PartOf(LWindowBody()));
    private static readonly Lazy<Part> RoundedWindowPart = new(() => PartOf(RoundedWindowBody(2)));
    private static readonly Lazy<Part> SlotPart = new(() => PartOf(SlotBody()));
    private static readonly Lazy<Part> TwistedPart = new(() => PartOf(TwistedWindowBody(Twist)));

    /// <summary>The lean of the twisted face's end Rulings across their 20 mm height (millimetres).</summary>
    private const double Twist = 2;

    private static OperationSettings Settings(Tool? tool = null) => new()
    {
        Tool = tool ?? Tool6,
        SpindleSpeed = 18000,
        FeedRate = 1200,
        RobotPosition = new Point(250, -1500, 600),
    };

    private static Cut CutOf(Lazy<Part> part, params WallFace[] faces)
    {
        var cut = Cut.Create(Tube, faces, DocTolerance);
        Assert.That(cut.HasValue, Is.True, string.Join("; ", cut.Diagnostics.Select(d => d.Message)));
        return cut.Value.WithPart(part.Value);
    }

    private static Result<Toolpath> Plan(Cut cut, OperationSettings? settings = null, SwarfContour? strategy = null) =>
        (strategy ?? new SwarfContour { MaxDepthStep = 2 }).Plan(cut, settings ?? Settings());

    private static List<Plane> PassPlanes(Toolpath toolpath) => toolpath.Entries
        .Where(e => e.Motion is MotionType.Plunge or MotionType.Feed)
        .Select(e => e.Plane)
        .ToList();

    private static Point Flat(Point p) => new(p.X, p.Y, 0);

    [Test]
    public void At_the_sharp_inner_Corners_of_a_box_window_the_tool_touches_both_faces_and_a_warning_names_each_Corner()
    {
        var result = Plan(CutOf(BoxWindowPart, BoxWindow()));

        Assert.That(result.HasValue, Is.True, string.Join("; ", result.Diagnostics.Select(d => d.Message)));
        var toolpath = result.Value;
        var planes = PassPlanes(toolpath);
        // Where the tool touches both sides of a Corner, its axis is the tool radius inside both side planes.
        var cornerAxes = new[] { new Point(203, -7, 0), new Point(203, 7, 0), new Point(237, 7, 0), new Point(237, -7, 0) };
        var warnings = result.Diagnostics.Where(d => d.Message.Contains("Corner")).ToList();
        Assert.Multiple(() =>
        {
            Assert.That(toolpath.Gouges, Is.Empty);
            Assert.That(result.Diagnostics.Select(d => d.Severity), Is.All.EqualTo(Severity.Warning));
            // Thinning may drop the corner pose itself, within the Chord Tolerance.
            foreach (var corner in cornerAxes)
                Assert.That(planes.Min(p => Flat(p.Origin).DistanceTo(corner)), Is.LessThan(PointDensity.Default.ChordTolerance), $"corner {corner}");
            foreach (var plane in planes)
            {
                var flat = Flat(plane.Origin);
                Assert.That(flat.X, Is.InRange(203 - 1e-6, 237 + 1e-6));
                Assert.That(flat.Y, Is.InRange(-7 - 1e-6, 7 + 1e-6));
            }

            Assert.That(warnings, Has.Count.EqualTo(4));
            foreach (var warning in warnings)
            {
                Assert.That(warning.Message, Does.Contain("radius 0 mm").And.Contain("3 mm").And.Contain("Wall Faces"));
                Assert.That(cornerAxes.Min(c => Flat(warning.Location!.Value).DistanceTo(c)), Is.LessThan(5));
            }
        });
    }

    [Test]
    public void At_an_outer_Corner_the_tool_rolls_about_the_Corner_edge_with_the_axis_within_Max_Angle_Step()
    {
        var result = Plan(CutOf(LWindowPart, PlanarWindow(LWindowSides())));

        Assert.That(result.HasValue, Is.True, string.Join("; ", result.Diagnostics.Select(d => d.Message)));
        var toolpath = result.Value;
        var planes = toolpath.Entries.Select(e => e.Plane).ToList();
        var corner = new Point(220, 0, 0);
        // On the arc between the offsets of the faces y = 0 and x = 220. Roughing Passes roll at the tool radius plus
        // Wall Allowance, the Finishing Pass at the tool radius, each lifted by about the Chord Tolerance so that
        // thinned chords stay out of the Corner.
        var onArc = PassPlanes(toolpath)
            .Where(p => Flat(p.Origin).DistanceTo(corner) < 4 && p.Origin.X < 220 - 1e-6 && p.Origin.Y < -1e-6)
            .ToList();
        Assert.Multiple(() =>
        {
            Assert.That(toolpath.Gouges, Is.Empty);
            Assert.That(result.Diagnostics.Where(d => d.Message.Contains("Corner between Wall Faces 2 and 3")), Is.Empty);
            foreach (var plane in onArc)
                Assert.That(Flat(plane.Origin).DistanceTo(corner), Is.InRange(3.05 - 1e-9, 3.06).Or.InRange(3.25 - 1e-9, 3.26), $"{plane.Origin}");
            Assert.That(onArc, Has.Count.GreaterThanOrEqualTo(4), "the axis sweeps from one face's Ruling to the next");
            foreach (var (a, b) in planes.Zip(planes.Skip(1)))
                Assert.That(a.ZAxis.AngleTo(b.ZAxis), Is.LessThanOrEqualTo(PointDensity.Default.MaxAngleStep + 1e-12));
        });
    }

    [Test]
    public void A_rounded_inner_Corner_below_the_tool_radius_warns_with_its_radius_and_leaves_no_Gouge()
    {
        var result = Plan(CutOf(RoundedWindowPart, RoundedWindow(2)));

        Assert.That(result.HasValue, Is.True, string.Join("; ", result.Diagnostics.Select(d => d.Message)));
        var warnings = result.Diagnostics.Where(d => d.Message.Contains("Corner")).ToList();
        Assert.Multiple(() =>
        {
            Assert.That(result.Value.Gouges, Is.Empty);
            Assert.That(warnings, Has.Count.EqualTo(4));
            foreach (var warning in warnings)
                Assert.That(warning.Message, Does.Contain("radius 2 mm").And.Contain("at least 3 mm"));
            // The tool stops where it touches both straight faces, 3 mm inside each.
            foreach (var plane in PassPlanes(result.Value))
            {
                Assert.That(plane.Origin.X, Is.InRange(203 - 1e-6, 237 + 1e-6));
                Assert.That(plane.Origin.Y, Is.InRange(-7 - 1e-6, 7 + 1e-6));
            }
        });
    }

    [Test]
    public void Tangent_Corners_and_round_ends_at_least_the_tool_radius_need_nothing()
    {
        var result = Plan(CutOf(SlotPart, Slot()));

        Assert.That(result.HasValue, Is.True);
        Assert.Multiple(() =>
        {
            Assert.That(result.Diagnostics, Is.Empty);
            Assert.That(result.Value.Gouges, Is.Empty);
        });
    }

    [Test]
    public void A_slot_narrower_than_the_tool_diameter_is_an_error_naming_the_place()
    {
        var result = Plan(CutOf(SlotPart, Slot(halfWidth: 2.5)));

        Assert.That(result.HasValue, Is.False);
        var error = result.Diagnostics.Single();
        Assert.Multiple(() =>
        {
            Assert.That(error.Severity, Is.EqualTo(Severity.Error));
            Assert.That(error.Message, Does.Contain("narrower than the tool diameter of 6 mm").And.Contain("Wall Face"));
            Assert.That(error.Message, Does.Contain("about 5 mm"));
            Assert.That(error.Location, Is.Not.Null);
            Assert.That(Math.Abs(error.Location!.Value.Y), Is.LessThanOrEqualTo(2.5 + 1e-6));
            Assert.That(error.Location!.Value.X, Is.InRange(227.5 - 1e-6, 272.5 + 1e-6));
        });
    }

    [Test]
    public void A_box_window_narrower_than_the_tool_diameter_is_an_error_naming_the_place()
    {
        var narrow = PlanarWindow(
        [
            SideAt(200, 0, -Vector.XAxis),
            SideAt(0, 2.5, Vector.YAxis),
            SideAt(240, 0, Vector.XAxis),
            SideAt(0, -2.5, -Vector.YAxis),
        ]);

        var result = Plan(CutOf(BoxWindowPart, narrow));

        Assert.That(result.HasValue, Is.False);
        var error = result.Diagnostics.Single();
        Assert.Multiple(() =>
        {
            Assert.That(error.Severity, Is.EqualTo(Severity.Error));
            Assert.That(error.Message, Does.Contain("narrower than the tool diameter").And.Contain("about 5 mm"));
            Assert.That(error.Message, Does.Match("Wall Face [0-3]"));
            Assert.That(Math.Abs(error.Location!.Value.Y), Is.LessThanOrEqualTo(2.5 + 1e-6));
            Assert.That(error.Location!.Value.X, Is.InRange(200 - 1e-6, 240 + 1e-6));
        });
    }

    [Test]
    public void A_slot_slightly_wider_than_the_tool_is_machined_without_Gouges()
    {
        // The roughing offset (tool radius plus Wall Allowance) does not fit around the round ends: there the
        // roughing Passes stay midway between the straight faces.
        var part = new Lazy<Part>(() => PartOf(SlotBody(halfWidth: 3.1)));

        var result = Plan(CutOf(part, Slot(halfWidth: 3.1)));

        Assert.That(result.HasValue, Is.True, string.Join("; ", result.Diagnostics.Select(d => d.Message)));
        Assert.Multiple(() =>
        {
            Assert.That(result.Diagnostics, Is.Empty);
            Assert.That(result.Value.Gouges, Is.Empty);
        });
    }

    [Test]
    public void On_a_twisted_Wall_Face_the_axis_passes_through_both_offset_Ruling_ends_without_Gouges()
    {
        var cut = CutOf(TwistedPart, TwistedWindow(Twist));
        var chain = cut.Chain().Value;
        var twisted = chain.Faces.Single(f => f.Index == 1);

        var result = Plan(cut);

        Assert.That(result.HasValue, Is.True, string.Join("; ", result.Diagnostics.Select(d => d.Message)));
        var onTwisted = 0;
        Assert.Multiple(() =>
        {
            Assert.That(result.Value.Gouges, Is.Empty);
            foreach (var plane in PassPlanes(result.Value))
            {
                // Away from the Corners: the Ruling whose offset outer end the axis passes, at either roughing or
                // finishing offset, must have its offset inner end on the axis too.
                if (plane.Origin.X < 206 || plane.Origin.X > 234 || plane.Origin.Y < 0) continue;
                var axis = new Line(plane.Origin, plane.Origin + plane.ZAxis);
                foreach (var radius in new[] { Tool6.Radius, Tool6.Radius + 0.2 })
                {
                    Point Top(double t) => chain.RulingAt(t).From - chain.NormalAt(t, 0) * radius;
                    var t = Enumerable.Range(0, 8001).Select(k => twisted.Start + (twisted.End - twisted.Start) * k / 8000.0)
                        .MinBy(t => axis.DistanceTo(Top(t), false));
                    if (axis.DistanceTo(Top(t), false) > 0.01) continue;
                    var bottom = chain.RulingAt(t).To - chain.NormalAt(t, 1) * radius;
                    Assert.That(axis.DistanceTo(bottom, false), Is.LessThan(0.01), $"{plane.Origin}");
                    onTwisted++;
                }
            }
        });
        Assert.That(onTwisted, Is.GreaterThan(20));
    }

    [Test]
    public void Flank_deviation_on_a_twisted_Wall_Face_above_the_Swarf_Tolerance_warns_with_the_place()
    {
        var cut = CutOf(TwistedPart, TwistedWindow(Twist));

        // This twist leaves about 0.0013 mm along the Ruling: within the default Swarf Tolerance, above a tight one.
        var tight = Plan(cut, strategy: new SwarfContour { MaxDepthStep = 2, SwarfTolerance = 0.001 });
        var loose = Plan(cut);

        var warning = tight.Diagnostics.Single(d => d.Message.Contains("deviates"));
        Assert.Multiple(() =>
        {
            Assert.That(warning.Severity, Is.EqualTo(Severity.Warning));
            Assert.That(warning.Message, Does.Contain("twisted Wall Face 1").And.Contain("Swarf Tolerance of 0.001 mm"));
            var at = warning.Location!.Value;
            Assert.That(at.X, Is.InRange(200, 240));
            Assert.That(at.Y, Is.InRange(10 - Twist, 10 + Twist));
            Assert.That(loose.Diagnostics.Where(d => d.Message.Contains("deviates")), Is.Empty);
        });
    }

    [Test]
    public void A_Gouge_Tolerance_below_Swarf_Tolerance_plus_0_01_mm_warns()
    {
        var below = Plan(CutOf(SlotPart, Slot()), Settings() with { GougeTolerance = 0.025 });
        var atLimit = Plan(CutOf(SlotPart, Slot()), Settings() with { GougeTolerance = 0.03 });

        Assert.Multiple(() =>
        {
            var warning = below.Diagnostics.Single();
            Assert.That(warning.Severity, Is.EqualTo(Severity.Warning));
            Assert.That(warning.Message, Does.Contain("Gouge Tolerance 0.025 mm").And.Contain("Swarf Tolerance"));
            Assert.That(atLimit.Diagnostics, Is.Empty);
        });
    }

    [Test]
    public void A_Swarf_Tolerance_that_is_not_positive_is_refused()
    {
        var result = Plan(CutOf(SlotPart, Slot()), strategy: new SwarfContour { MaxDepthStep = 2, SwarfTolerance = 0 });

        Assert.Multiple(() =>
        {
            Assert.That(result.HasValue, Is.False);
            Assert.That(result.Diagnostics.Single().Message, Does.StartWith("Swarf Tolerance"));
        });
    }
}
