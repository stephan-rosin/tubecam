using TubeCam.Core.Cuts;
using TubeCam.Core.Diagnostics;
using TubeCam.Core.Geometry;
using TubeCam.Core.Parts;
using TubeCam.Core.Strategies;
using TubeCam.Core.Tests.Parts;
using TubeCam.Core.Toolpaths;
using static TubeCam.Core.Tests.Cuts.CutFixtures;

namespace TubeCam.Core.Tests.Strategies;

/// <summary>Clearing: Shadow Rule region, Layers, rings, entry from air, one orientation and validation.</summary>
public class ClearingTests
{
    private const double DocTolerance = 0.001;

    /// <summary>Longer than any distance from a tip in the fixture Tube to beyond the Tube.</summary>
    private const double BeyondTube = 200;

    private static readonly Tool Tool6 = Tool.Create(6, 20).Value;

    private static readonly Lazy<Cut> BoxWindowCut = new(() => CutOf(MeshFixtures.Box(200, 240, -10, 10, 10, 50), BoxWindow()));

    /// <summary>
    /// An L-shaped window: the box window without its quadrant x &gt; 220, y &gt; 0, so the Part has a convex corner
    /// at (220, 0) reaching into the opening.
    /// </summary>
    private static readonly Lazy<Cut> LWindowCut = new(() =>
    {
        var faces = PlanarWindow(
        [
            SideAt(200, 0, -Vector.XAxis),
            SideAt(0, 10, Vector.YAxis),
            SideAt(220, 0, Vector.XAxis),
            SideAt(0, 0, Vector.YAxis),
            SideAt(240, 0, Vector.XAxis),
            SideAt(0, -10, -Vector.YAxis),
        ]);
        var cut = Cut.Create(Tube, faces, DocTolerance);
        Assert.That(cut.HasValue, Is.True, string.Join("; ", cut.Diagnostics.Select(d => d.Message)));
        return cut.Value.WithPart(Part.Compose(Tube,
            [MeshFixtures.Box(200, 220, -10, 10, 10, 50), MeshFixtures.Box(220, 240, -10, 0, 10, 50)]));
    });

    private static readonly Lazy<Cut> NotchCut = new(() => CutOf(MeshFixtures.Box(90, 150, -5, 5, 10, 50), BoxNotch()));

    /// <summary>
    /// The box window x 200..240, y −10..10 in the top of the elliptical Tube with a 3 mm offset bore (outer top at
    /// z = 40, inner top at z = 37).
    /// </summary>
    private static readonly Lazy<Cut> OffsetBoreWindowCut = new(() =>
    {
        var tube = TubeCam.Core.Tests.Tubes.TubeFixtures.EllipticalWithOffsetBore();
        double Outer(double y) => 40 * Math.Sqrt(1 - y * y / (25 * 25));
        double Inner(double y) => tube.Inner.DistanceAlongRay(new Point(150, y, 0), Vector.ZAxis)!.Value;
        WallFace Face(Func<double, Point> at)
        {
            var samples = Enumerable.Range(0, 201).Select(i => i / 200.0).ToList();
            return WallFace.Planar(
                new Polyline(samples.Select(s => at(s) with { Z = Outer(at(s).Y) })),
                new Polyline(samples.Select(s => at(s) with { Z = Inner(at(s).Y) })));
        }

        var faces = new[]
        {
            Face(s => new Point(200, -10 + 20 * s, 0)),
            Face(s => new Point(200 + 40 * s, 10, 0)),
            Face(s => new Point(240, 10 - 20 * s, 0)),
            Face(s => new Point(240 - 40 * s, -10, 0)),
        };
        var cut = Cut.Create(tube, faces, DocTolerance);
        Assert.That(cut.HasValue, Is.True, string.Join("; ", cut.Diagnostics.Select(d => d.Message)));
        return cut.Value.WithPart(Part.Compose(tube, [MeshFixtures.Box(200, 240, -10, 10, 20, 60)]));
    });

    private static OperationSettings Settings(Tool? tool = null) => new()
    {
        Tool = tool ?? Tool6,
        SpindleSpeed = 18000,
        FeedRate = 1200,
        RobotPosition = new Point(250, -1500, 600),
    };

    private static Cut CutOf(TriangleMesh body, params WallFace[] faces)
    {
        var cut = Cut.Create(Tube, faces, DocTolerance);
        Assert.That(cut.HasValue, Is.True, string.Join("; ", cut.Diagnostics.Select(d => d.Message)));
        return cut.Value.WithPart(Part.Compose(Tube, [body]));
    }

    private static Toolpath Plan(Cut cut, Clearing strategy, OperationSettings? settings = null)
    {
        var result = strategy.Plan(cut, settings ?? Settings());
        Assert.That(result.HasValue, Is.True, Messages(result));
        return result.Value;
    }

    private static List<ToolpathEntry> Cutting(Toolpath toolpath) =>
        toolpath.Entries.Where(e => e.Motion == MotionType.Feed).ToList();

    /// <summary>Depth of a tip along the Tool Axis, measured from the Tube top (z = 25) for the straight-down axis.</summary>
    private static double Depth(Point tip) => OuterRadius - tip.Z;

    /// <summary>The Layers of a straight-down Clearing: cutting tips grouped by depth, shallowest first.</summary>
    private static List<List<Point>> Layers(Toolpath toolpath) => Cutting(toolpath)
        .Select(e => e.Plane.Origin)
        .GroupBy(p => Math.Round(Depth(p), 6))
        .OrderBy(g => g.Key)
        .Select(g => g.ToList())
        .ToList();

    /// <summary>Tips along every Feed move, at most <paramref name="spacing"/> apart.</summary>
    private static IEnumerable<Point> FeedMoves(Toolpath toolpath, double spacing)
    {
        var entries = toolpath.Entries;
        for (var i = 1; i < entries.Count; i++)
        {
            if (entries[i].Motion != MotionType.Feed) continue;
            var (from, to) = (entries[i - 1].Plane.Origin, entries[i].Plane.Origin);
            var steps = Math.Max(1, (int)Math.Ceiling(from.DistanceTo(to) / spacing));
            for (var k = 1; k <= steps; k++) yield return Point.Interpolate(from, to, (double)k / steps);
        }
    }

    /// <summary>
    /// The rings in cutting order with their Layer index: each run of Feed moves with the plane it starts from
    /// (the plunge target of the Approach, or the air position it feeds in from).
    /// </summary>
    private static List<(int Layer, List<Point> Ring)> Rings(Toolpath toolpath)
    {
        var depths = Layers(toolpath).Select(l => Math.Round(Depth(l[0]), 6)).ToList();
        var rings = new List<(int, List<Point>)>();
        var entries = toolpath.Entries;
        for (var i = 1; i < entries.Count; i++)
        {
            if (entries[i].Motion != MotionType.Feed || entries[i - 1].Motion == MotionType.Feed) continue;
            var ring = new List<Point> { entries[i - 1].Plane.Origin };
            for (var j = i; j < entries.Count && entries[j].Motion == MotionType.Feed; j++) ring.Add(entries[j].Plane.Origin);
            rings.Add((depths.IndexOf(Math.Round(Depth(ring[^1]), 6)), ring));
        }
        return rings;
    }

    /// <summary>Signed area of a closed ring seen from the spindle, looking down the straight-down Tool Axis.</summary>
    private static double AreaSeenFromSpindle(IReadOnlyList<Point> ring)
    {
        var area = 0.0;
        for (var i = 0; i < ring.Count - 1; i++) area += ring[i].X * ring[i + 1].Y - ring[i + 1].X * ring[i].Y;
        return area / 2;
    }

    private static double DistanceToPolyline(Point p, IReadOnlyList<Point> polyline) =>
        Enumerable.Range(0, polyline.Count - 1).Min(i => new Line(polyline[i], polyline[i + 1]).DistanceTo(p));

    private static string Messages(Result<Toolpath> result) => string.Join("; ", result.Diagnostics.Select(d => d.Message));

    [Test]
    public void A_Max_Layer_Step_longer_than_the_flute_length_is_an_error()
    {
        var result = new Clearing { MaxLayerStep = 25 }.Plan(BoxWindowCut.Value, Settings());

        Assert.That(result.HasValue, Is.False);
        Assert.That(Messages(result), Does.Contain("Max Layer Step 25 mm is longer than the flute length 20 mm"));
    }

    [Test]
    public void Every_tool_position_keeps_the_Wall_Allowance_from_the_Part_over_the_whole_tool_to_beyond_the_Tube()
    {
        var cut = BoxWindowCut.Value;
        var toolpath = Plan(cut, new Clearing { MaxLayerStep = 3 });

        Assert.That(Cutting(toolpath), Is.Not.Empty);
        foreach (var entry in toolpath.Entries)
        {
            var penetration = cut.Part!.Penetration(entry.Plane.Origin, entry.Plane.ZAxis, Tool6.Radius, BeyondTube);
            Assert.That(penetration.Depth, Is.LessThanOrEqualTo(-0.5 + 1e-9), $"tip {entry.Plane.Origin}");
        }
    }

    [Test]
    public void The_tool_keeps_the_Wall_Allowance_along_every_cutting_move([Values("box", "L")] string window)
    {
        var cut = window == "box" ? BoxWindowCut.Value : LWindowCut.Value;
        var tips = FeedMoves(Plan(cut, new Clearing { MaxLayerStep = 3 }), 0.5).ToList();

        var worst = tips.AsParallel()
            .Select(tip => (Tip: tip, cut.Part!.Penetration(tip, -Vector.ZAxis, Tool6.Radius, BeyondTube).Depth))
            .MaxBy(t => t.Depth);
        Assert.That(worst.Depth, Is.LessThanOrEqualTo(-0.5 + 1e-9), $"tip {worst.Tip}");
    }

    [Test]
    public void Every_position_of_a_deeper_Layer_is_allowed_on_every_shallower_Layer()
    {
        var cut = BoxWindowCut.Value;
        var layers = Layers(Plan(cut, new Clearing { MaxLayerStep = 3 }));

        Assert.That(layers, Has.Count.GreaterThan(1));
        for (var k = 1; k < layers.Count; k++)
            foreach (var tip in layers[k])
                for (var shallower = 0; shallower < k; shallower++)
                {
                    var above = new Point(tip.X, tip.Y, OuterRadius - Depth(layers[shallower][0]));
                    var penetration = cut.Part!.Penetration(above, -Vector.ZAxis, Tool6.Radius, BeyondTube);
                    Assert.That(penetration.Depth, Is.LessThanOrEqualTo(-0.5 + 1e-9), $"tip {tip} on Layer {shallower}");
                }
    }

    [Test]
    public void Layers_are_equal_no_deeper_than_Max_Layer_Step_and_start_one_Layer_below_the_highest_Tube_material()
    {
        var depths = Layers(Plan(BoxWindowCut.Value, new Clearing { MaxLayerStep = 3 })).Select(l => Depth(l[0])).ToList();

        var step = depths[0];
        Assert.That(step, Is.LessThanOrEqualTo(3 + 1e-9));
        for (var k = 1; k < depths.Count; k++) Assert.That(depths[k] - depths[k - 1], Is.EqualTo(step).Within(1e-6));
        // Not more Layers than needed for the total depth.
        Assert.That((depths.Count - 1) * 3, Is.LessThan(depths[^1]));
    }

    [Test]
    public void The_last_Layer_reaches_Overrun_past_the_deepest_inner_surface_under_the_tool()
    {
        var layers = Layers(Plan(BoxWindowCut.Value, new Clearing { MaxLayerStep = 3, Overrun = 1 }));

        // Deepest inner surface point under any cutting tool disc: the inner circle at the disc edge furthest from y = 0.
        var deepestInner = layers.SelectMany(l => l)
            .Max(tip => OuterRadius - Height(InnerRadius, Math.Min(InnerRadius, Math.Abs(tip.Y) + Tool6.Radius)));
        Assert.That(Depth(layers[^1][0]), Is.EqualTo(deepestInner + 1).Within(0.3));
        Assert.That(Depth(layers[^1][0]), Is.GreaterThanOrEqualTo(deepestInner + 1 - 1e-6));
    }

    [Test]
    public void The_tool_cuts_only_where_Tube_material_lies_in_the_slab_of_its_Layer()
    {
        var toolpath = Plan(BoxWindowCut.Value, new Clearing { MaxLayerStep = 3 });
        var step = Depth(Layers(toolpath)[0][0]);

        foreach (var tip in FeedMoves(toolpath, 0.5))
        {
            // Grid positions may sit a fraction of a millimetre off the material, so look a little wider. The
            // fixture wall is 20 <= sqrt(y² + z²) <= 25, so the disc × slab meets it when the radii of its (y, z)
            // rectangle overlap that range.
            var reach = Tool6.Radius + 0.3;
            var (y0, y1, z0, z1) = (tip.Y - reach, tip.Y + reach, tip.Z, tip.Z + step);
            var nearY = y0 > 0 ? y0 : y1 < 0 ? -y1 : 0;
            var nearZ = z0 > 0 ? z0 : z1 < 0 ? -z1 : 0;
            var farY = Math.Max(Math.Abs(y0), Math.Abs(y1));
            var farZ = Math.Max(Math.Abs(z0), Math.Abs(z1));
            var found = Math.Sqrt(nearY * nearY + nearZ * nearZ) <= OuterRadius
                && Math.Sqrt(farY * farY + farZ * farZ) >= InnerRadius;
            Assert.That(found, Is.True, $"air cut at {tip}");
        }
    }

    [Test]
    public void Rings_are_closed_and_run_in_climb_with_the_material_on_the_right_seen_from_the_spindle()
    {
        var rings = Rings(Plan(BoxWindowCut.Value, new Clearing { MaxLayerStep = 3 }));

        Assert.That(rings, Is.Not.Empty);
        foreach (var (_, ring) in rings)
        {
            Assert.That(ring[0].DistanceTo(ring[^1]), Is.LessThan(1e-9));
            // Counterclockwise seen from above around the cleared area: the wall material is on the right.
            Assert.That(AreaSeenFromSpindle(ring), Is.GreaterThan(0));
        }
    }

    [Test]
    public void Rings_of_a_Layer_run_from_the_innermost_outward_spaced_by_the_Stepover()
    {
        var rings = Rings(Plan(BoxWindowCut.Value, new Clearing { MaxLayerStep = 3, Stepover = 2 }))
            .Where(r => r.Layer == 0).Select(r => r.Ring).ToList();

        Assert.That(rings, Has.Count.GreaterThanOrEqualTo(3));
        for (var k = 1; k < rings.Count; k++)
        {
            Assert.That(AreaSeenFromSpindle(rings[k]), Is.GreaterThan(AreaSeenFromSpindle(rings[k - 1])));
            foreach (var p in rings[k - 1])
                Assert.That(DistanceToPolyline(p, rings[k]), Is.EqualTo(2).Within(0.1), $"ring {k - 1} at {p}");
        }
    }

    [Test]
    public void The_last_ring_of_a_Layer_follows_the_region_boundary()
    {
        var cut = BoxWindowCut.Value;
        var last = Rings(Plan(cut, new Clearing { MaxLayerStep = 3 })).Last(r => r.Layer == 0).Ring;

        // Along the window sides the boundary is where the Shadow Rule stops the tool; the grid and the smoothing
        // keep the ring a little inside it.
        var clearance = last.Min(tip => -cut.Part!.Penetration(tip, -Vector.ZAxis, Tool6.Radius, BeyondTube).Depth);
        Assert.That(clearance, Is.InRange(0.5, 0.5 + 0.75));
        Assert.That(last.Max(p => p.X) - last.Min(p => p.X), Is.EqualTo(40 - 2 * 3.5).Within(1.5));
        Assert.That(last.Max(p => p.Y) - last.Min(p => p.Y), Is.EqualTo(20 - 2 * 3.5).Within(1.5));
    }

    [Test]
    public void A_box_window_Clearing_has_no_Gouges()
    {
        var result = new Clearing { MaxLayerStep = 3 }.Plan(BoxWindowCut.Value, Settings());

        Assert.That(result.Value.Gouges, Is.Empty);
        Assert.That(result.Diagnostics, Is.Empty);
    }

    [Test]
    public void All_planes_share_one_orientation_with_Z_along_the_default_Tool_Axis_into_the_Tube()
    {
        var planes = Plan(BoxWindowCut.Value, new Clearing { MaxLayerStep = 3 }).Entries.Select(e => e.Plane).ToList();

        foreach (var plane in planes)
        {
            Assert.That(plane.ZAxis.IsEqualTo(-Vector.ZAxis, 1e-9), Is.True, $"{plane.ZAxis}");
            Assert.That(plane.XAxis.IsEqualTo(planes[0].XAxis, 1e-12), Is.True, $"{plane.XAxis}");
        }
        // X faces the Robot Position (250, −1500, 600) as seen from the Cut centre (220, 0, 25).
        Assert.That(planes[0].XAxis.Dot(new Vector(30, -1500, 0).Unitize()), Is.GreaterThan(0.999));
    }

    [Test]
    public void A_tilted_Tool_Axis_keeps_one_orientation_and_the_Shadow_Rule_along_that_axis()
    {
        var cut = BoxWindowCut.Value;
        var axis = new Vector(0.3, 0, -1).Unitize();
        var toolpath = Plan(cut, new Clearing { MaxLayerStep = 3, ToolAxis = axis });

        Assert.That(Cutting(toolpath), Is.Not.Empty);
        foreach (var entry in toolpath.Entries)
        {
            Assert.That(entry.Plane.ZAxis.IsEqualTo(axis, 1e-9), Is.True);
            Assert.That(entry.Plane.XAxis.IsEqualTo(toolpath.Entries[0].Plane.XAxis, 1e-12), Is.True);
        }
        var worst = FeedMoves(toolpath, 0.5).AsParallel()
            .Max(tip => cut.Part!.Penetration(tip, axis, Tool6.Radius, BeyondTube).Depth);
        Assert.That(worst, Is.LessThanOrEqualTo(-0.5 + 1e-9));
        Assert.That(toolpath.Gouges, Is.Empty);
    }

    [Test]
    public void A_Cut_no_allowed_tool_position_reaches_is_not_reachable_from_this_Tool_Axis()
    {
        var result = new Clearing { MaxLayerStep = 3 }.Plan(BoxWindowCut.Value, Settings(Tool.Create(20, 30).Value));

        Assert.That(result.HasValue, Is.False);
        Assert.That(Messages(result), Does.Contain("Cut not reachable from this Tool Axis"));
    }

    [Test]
    public void Where_the_Layer_region_reaches_over_air_the_tool_descends_there_and_feeds_sideways_in()
    {
        var toolpath = Plan(NotchCut.Value, new Clearing { MaxLayerStep = 3 });
        var entries = toolpath.Entries;
        var layerStarts = Enumerable.Range(1, entries.Count - 1)
            .Where(i => entries[i].Motion == MotionType.Feed && entries[i - 1].Motion == MotionType.Plunge)
            .ToList();

        Assert.That(layerStarts, Is.Not.Empty);
        foreach (var i in layerStarts)
        {
            var (descent, feedIn) = (entries[i - 1].Plane.Origin, entries[i].Plane.Origin);
            Assert.That(descent.Z, Is.EqualTo(feedIn.Z).Within(1e-9), "feeds in at the Layer depth");
            Assert.That(descent.DistanceTo(feedIn), Is.GreaterThan(0));
            // The descent runs in free air: no Tube material under the tool disc down to the Layer.
            for (var z = descent.Z; z <= OuterRadius; z += 0.25)
                for (var a = 0; a < 16; a++)
                    for (var r = 0.0; r <= Tool6.Radius; r += Tool6.Radius / 4)
                    {
                        var p = new Point(descent.X + r * Math.Cos(a * Math.PI / 8), descent.Y + r * Math.Sin(a * Math.PI / 8), z);
                        Assert.That(Tube.IsInsideWall(p), Is.False, $"descent at {descent} meets material at {p}");
                    }
        }
        Assert.That(toolpath.Gouges, Is.Empty);
    }

    [Test]
    public void Without_air_on_the_Layer_the_Approach_reaches_the_first_ring_at_its_start()
    {
        var entries = Plan(BoxWindowCut.Value, new Clearing { MaxLayerStep = 3 }).Entries;

        for (var i = 1; i < entries.Count; i++)
        {
            if (entries[i].Motion != MotionType.Feed || entries[i - 1].Motion == MotionType.Feed) continue;
            Assert.That(entries[i - 1].Motion, Is.EqualTo(MotionType.Plunge));
            Assert.That(entries[i - 2].Plane.Origin.X, Is.EqualTo(entries[i - 1].Plane.Origin.X).Within(1e-9), "straight down");
            Assert.That(entries[i - 2].Plane.Origin.Y, Is.EqualTo(entries[i - 1].Plane.Origin.Y).Within(1e-9), "straight down");
        }
    }

    [Test]
    public void On_an_elliptical_Tube_with_an_offset_bore_the_Clearing_breaks_through_keeping_the_Wall_Allowance()
    {
        var cut = OffsetBoreWindowCut.Value;
        var toolpath = Plan(cut, new Clearing { MaxLayerStep = 3 });

        var tips = FeedMoves(toolpath, 0.5).ToList();
        var worst = tips.AsParallel().Max(tip => cut.Part!.Penetration(tip, -Vector.ZAxis, Tool6.Radius, BeyondTube).Depth);
        Assert.That(worst, Is.LessThanOrEqualTo(-0.5 + 1e-9));
        Assert.That(toolpath.Gouges, Is.Empty);
        // Highest Tube material at z = 40; the last Layer lies Overrun below the inner surface under the outermost tips.
        Assert.That(tips.Max(t => t.Z), Is.LessThan(40));
        Assert.That(tips.Min(t => t.Z), Is.LessThan(cut.Tube.Inner.DistanceAlongRay(new Point(150, 6.5, 0), Vector.ZAxis)!.Value - 0.9));
    }

    [Test]
    public void Stepover_Wall_Allowance_and_Overrun_outside_their_ranges_are_errors()
    {
        var result = new Clearing { MaxLayerStep = 3, Stepover = 7, WallAllowance = -0.1, Overrun = -1 }
            .Plan(BoxWindowCut.Value, Settings());

        Assert.That(result.HasValue, Is.False);
        Assert.That(Messages(result), Does.Contain("Stepover 7 mm is wider than the tool diameter 6 mm"));
        Assert.That(Messages(result), Does.Contain("Wall Allowance must not be negative"));
        Assert.That(Messages(result), Does.Contain("Overrun must not be negative"));
    }

    [TestCase(0, 0, 1)]
    [TestCase(0, 1, 0)]
    [TestCase(0, 0, 0)]
    public void A_Tool_Axis_that_does_not_point_into_the_Tube_at_the_Cut_centre_is_an_error(double x, double y, double z)
    {
        var result = new Clearing { MaxLayerStep = 3, ToolAxis = new Vector(x, y, z) }.Plan(BoxWindowCut.Value, Settings());

        Assert.That(result.HasValue, Is.False);
        Assert.That(Messages(result), Does.Contain("Tool Axis does not point into the Tube at the Cut centre"));
    }
}
