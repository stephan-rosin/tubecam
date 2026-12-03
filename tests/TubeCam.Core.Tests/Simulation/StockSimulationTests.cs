using TubeCam.Core.Cuts;
using TubeCam.Core.Diagnostics;
using TubeCam.Core.Geometry;
using TubeCam.Core.Simulation;
using TubeCam.Core.Tests.Tubes;
using TubeCam.Core.Toolpaths;
using static TubeCam.Core.Tests.Cuts.CutFixtures;

namespace TubeCam.Core.Tests.Simulation;

public class StockSimulationTests
{
    private const double DocTolerance = 0.001;
    private const double Spacing = 0.5;
    private static readonly Tool Tool6 = Tool.Create(6, 20).Value;
    private static readonly Tool Tool4 = Tool.Create(4, 15, 25).Value;

    private static Cut CutOf(params WallFace[] faces)
    {
        var cut = Cut.Create(Tube, faces, DocTolerance);
        Assert.That(cut.HasValue, Is.True, string.Join("; ", cut.Diagnostics.Select(d => d.Message)));
        return cut.Value;
    }

    private static OperationSettings Settings(Tool tool) => new()
    {
        Tool = tool,
        SpindleSpeed = 18000,
        FeedRate = 1200,
        RobotPosition = new Point(250, -1500, 600),
    };

    /// <summary>A Toolpath through the given tips with the tool axis along <paramref name="intoMaterial"/>.</summary>
    private static Toolpath PathThrough(Cut cut, Tool tool, Vector intoMaterial, params Point[] tips) => new(
        tips.Select(t => new ToolpathEntry(Plane.FromNormal(t, intoMaterial), MotionType.Feed, 1200)),
        Settings(tool),
        [cut]);

    /// <summary>A rectangle loop inside the box window (x 200..240, y −10..10) at height z, tool pointing down.</summary>
    private static Toolpath Loop(Cut cut, Tool tool, double z, double inset) => PathThrough(cut, tool, -Vector.ZAxis,
        new Point(200 + inset, -10 + inset, z),
        new Point(240 - inset, -10 + inset, z),
        new Point(240 - inset, 10 - inset, z),
        new Point(200 + inset, 10 - inset, z),
        new Point(200 + inset, -10 + inset, z));

    private static StockSimulation Simulate(
        IReadOnlyList<Toolpath> toolpaths, double spacing = Spacing, int? checkpointInterval = null)
    {
        var result = StockSimulation.Create(toolpaths, spacing, checkpointInterval);
        Assert.That(result.HasValue, Is.True, string.Join("; ", result.Diagnostics.Select(d => d.Message)));
        return result.Value;
    }

    private static IEnumerable<Dexel> AllDexels(TriDexelStock stock) =>
        Enum.GetValues<DexelAxis>().SelectMany(stock.Dexels);

    [Test]
    public void Stamps_follow_the_Toolpaths_in_order_at_most_an_eighth_of_the_tool_diameter_apart()
    {
        var cut = CutOf(BoxWindow());
        var first = Loop(cut, Tool6, 23, 3);
        var second = PathThrough(cut, Tool4, new Vector(0.2, 0, -1).Unitize(),
            new Point(210, 0, 21), new Point(230, 0, 21));

        var stamps = Simulate([first, second]).Stamps;

        var firstCount = stamps.TakeWhile(s => s.Radius == 3).Count();
        Assert.Multiple(() =>
        {
            Assert.That(stamps[0].Tip, Is.EqualTo(first.Entries[0].Plane.Origin));
            Assert.That(stamps[firstCount - 1].Tip, Is.EqualTo(first.Entries[^1].Plane.Origin));
            Assert.That(stamps[firstCount].Tip, Is.EqualTo(second.Entries[0].Plane.Origin));
            Assert.That(stamps[^1].Tip, Is.EqualTo(second.Entries[^1].Plane.Origin));
            Assert.That(stamps.Skip(firstCount).All(s => s.Radius == 2 && s.Length == 25));
            Assert.That(stamps.Take(firstCount).All(s => s.Length == 20));
            Assert.That(stamps[^1].Axis.AngleTo(-second.Entries[^1].Plane.ZAxis), Is.LessThan(1e-9));
            for (var i = 1; i < stamps.Count; i++)
            {
                if (i == firstCount) continue;
                var spacing = stamps[i].Tip.DistanceTo(stamps[i - 1].Tip);
                Assert.That(spacing, Is.LessThanOrEqualTo(2 * stamps[i].Radius / 8 + 1e-9), $"stamp {i}");
            }
        });
    }

    [Test]
    public void Scrubbing_to_any_Position_gives_the_stock_of_replaying_the_stamps_from_the_start()
    {
        var cut = CutOf(BoxWindow());
        var toolpaths = new[]
        {
            Loop(cut, Tool6, 24, 3),
            Loop(cut, Tool6, 22, 3),
            PathThrough(cut, Tool4, new Vector(0.3, -0.2, -1).Unitize(), new Point(205, -5, 21), new Point(235, 6, 20.5)),
        };
        var simulation = Simulate(toolpaths, checkpointInterval: 7);

        Assert.Multiple(() =>
        {
            foreach (var position in new[] { 0.3, 1.0, 0.31, 0.32, 0.305, 0.7, 0.0, 0.55, 0.56, 0.2, 0.95, 0.5, 0.505 })
            {
                var stock = simulation.StockAt(position);
                var applied = (int)Math.Round(position * simulation.Stamps.Count);
                var replay = TriDexelStock.Create(cut.Tube, simulation.Domain, Spacing);
                foreach (var stamp in simulation.Stamps.Take(applied)) replay.Subtract(stamp);

                var actual = AllDexels(stock).ToList();
                var expected = AllDexels(replay).ToList();
                Assert.That(actual, Has.Count.EqualTo(expected.Count));
                var differing = actual.Zip(expected).Count(p => !p.First.Material.SequenceEqual(p.Second.Material));
                Assert.That(differing, Is.Zero, $"position {position}");
            }
            Assert.That(simulation.CheckpointCount, Is.GreaterThan(10));
        });
    }

    [Test]
    public void Toolpaths_apply_in_order_to_one_stock()
    {
        var cut = CutOf(BoxWindow());
        var shallow = Loop(cut, Tool6, 24, 3);
        var deep = Loop(cut, Tool6, 21, 3);
        var simulation = Simulate([shallow, deep]);
        var probe = new Point(203, 0, 22.5);

        bool HasMaterialAt(TriDexelStock stock, Point p)
        {
            var dexel = stock.Dexels(DexelAxis.X).MinBy(d => (d.Origin + d.Direction * (p - d.Origin).Dot(d.Direction)).DistanceTo(p))!;
            var s = (p - dexel.Origin).Dot(dexel.Direction);
            return dexel.Material.Any(iv => iv.Start <= s && s <= iv.End);
        }

        var afterShallow = simulation.Stamps.Count(s => s.Tip.Z == 24) / (double)simulation.Stamps.Count;
        Assert.Multiple(() =>
        {
            Assert.That(HasMaterialAt(simulation.StockAt(0), probe), Is.True);
            Assert.That(HasMaterialAt(simulation.StockAt(afterShallow), probe), Is.True, "the shallow loop stays above");
            Assert.That(HasMaterialAt(simulation.StockAt(1), probe), Is.False, "the deep loop removes it");
        });
    }

    [Test]
    public void The_domain_is_the_Cut_grown_by_the_tool_diameter_and_a_margin_within_the_Tube()
    {
        var cut = CutOf(BoxWindow());
        var simulation = Simulate([Loop(cut, Tool6, 23, 3)]);
        var frame = cut.Tube.Frame;
        // Local: x along world X from 100, y = world z, z = −world y. Window x 200..240 → local 100..140.
        var domain = simulation.Domain;
        var grow = Tool6.Diameter + StockSimulation.Margin;

        Assert.Multiple(() =>
        {
            Assert.That(domain.Min.X, Is.EqualTo(100 - grow).Within(1e-9));
            Assert.That(domain.Max.X, Is.InRange(140 + grow, 140 + grow + Spacing));
            Assert.That(domain.Min.Z, Is.EqualTo(-10 - grow).Within(1e-9));
            Assert.That(domain.Max.Y, Is.InRange(25, 25 + 2 * Spacing), "clipped to the outer contour");
            Assert.That(domain.Min.Y, Is.EqualTo(Height(InnerRadius, 10) - grow).Within(1e-3));
            foreach (var p in cut.WallFaces.SelectMany(f => f.Outer.Points.Concat(f.Inner.Points)))
                Assert.That(domain.Contains(frame.ToLocal(p)));
        });
    }

    [Test]
    public void The_domain_of_a_notch_open_at_the_start_end_face_reaches_beyond_the_end_face()
    {
        var cut = CutOf(BoxNotch());
        var simulation = Simulate([PathThrough(cut, Tool6, -Vector.ZAxis, new Point(95, 0, 23), new Point(140, 0, 23))]);

        Assert.That(simulation.Domain.Min.X, Is.InRange(-Spacing - 1e-9, -1e-9));
    }

    [Test]
    public void The_rest_of_the_Tube_lies_on_the_Tube_surface_outside_the_domain_and_covers_it()
    {
        var cut = CutOf(BoxNotch());
        var simulation = Simulate([PathThrough(cut, Tool6, -Vector.ZAxis, new Point(95, 0, 23), new Point(140, 0, 23))]);
        var tube = cut.Tube;
        var frame = tube.Frame;
        var rest = simulation.RestOfTube;
        var inner = simulation.Domain.Inflate(-Spacing);
        var outer = simulation.Domain.Inflate(Spacing);

        Assert.Multiple(() =>
        {
            foreach (var v in rest.Vertices)
            {
                var local = frame.ToLocal(v);
                var r = Math.Sqrt(local.Y * local.Y + local.Z * local.Z);
                var onSurface = Math.Abs(r - OuterRadius) < 0.01 || Math.Abs(r - InnerRadius) < 0.01
                    || Math.Abs(local.X) < 1e-6 || Math.Abs(local.X - tube.Length) < 1e-6;
                Assert.That(onSurface, $"{local}");
            }
            for (var f = 0; f < rest.TriangleCount; f++)
            {
                var t = rest.Triangle(f);
                var center = frame.ToLocal(Point.Interpolate(t.A, Point.Interpolate(t.B, t.C, 0.5), 2.0 / 3));
                Assert.That(inner.Contains(center), Is.False, $"triangle {f} at {center}");
            }

            var samples = 0;
            for (var i = 0; i < 400; i++)
            {
                var angle = 2 * Math.PI * i / 400;
                foreach (var radius in new[] { OuterRadius, InnerRadius })
                {
                    foreach (var x in new[] { 1.0, 37.3, 150, 299 })
                    {
                        var local = new Point(x, radius * Math.Cos(angle), radius * Math.Sin(angle));
                        if (outer.Contains(local)) continue;
                        samples++;
                        var hit = rest.Tree.ClosestPoint(frame.PointAt(local.X, local.Y, local.Z));
                        Assert.That(hit.Distance, Is.LessThan(0.01), $"{local}");
                    }
                }
            }
            Assert.That(samples, Is.GreaterThan(2000));
        });
    }

    [Test]
    public void Without_Toolpaths_there_is_nothing_to_simulate()
    {
        var result = StockSimulation.Create([], Spacing);

        Assert.That(result.Diagnostics.Single().Message, Is.EqualTo(StockErrors.NoToolpaths.Message));
    }

    [Test]
    public void A_Dexel_Spacing_of_zero_is_refused()
    {
        var cut = CutOf(BoxWindow());

        var result = StockSimulation.Create([Loop(cut, Tool6, 23, 3)], 0);

        Assert.That(result.Diagnostics.Single().Message, Is.EqualTo("Dexel Spacing must be greater than zero, but is 0."));
    }

    [Test]
    public void A_Dexel_Spacing_too_fine_for_the_domain_is_refused_with_the_finest_usable_spacing()
    {
        var cut = CutOf(BoxWindow());

        var result = StockSimulation.Create([Loop(cut, Tool6, 23, 3)], 0.005);

        Assert.Multiple(() =>
        {
            Assert.That(result.HasValue, Is.False);
            Assert.That(result.Diagnostics.Single().Message, Does.StartWith("Dexel Spacing 0.005 mm is too fine"));
        });
    }

    [Test]
    public void Toolpaths_on_different_Tubes_are_refused_and_named()
    {
        var cut = CutOf(BoxWindow());
        var otherTube = TubeFixtures.Circular(flip: true);
        var otherCut = Cut.Create(otherTube, BoxWindow(), DocTolerance).Value;

        var result = StockSimulation.Create([Loop(cut, Tool6, 23, 3), Loop(otherCut, Tool6, 23, 3)], Spacing);

        Assert.That(result.Diagnostics.Single().Message, Is.EqualTo(StockErrors.DifferentTube(1).Message));
    }

    [Test]
    public void Toolpaths_on_equal_Tubes_built_separately_share_one_stock()
    {
        var cut = CutOf(BoxWindow());
        var twin = Cut.Create(TubeFixtures.Circular(), BoxWindow(), DocTolerance).Value;

        var result = StockSimulation.Create([Loop(cut, Tool6, 23, 3), Loop(twin, Tool6, 22, 3)], Spacing);

        Assert.That(result.HasValue, Is.True);
    }

    [Test]
    public void Toolpaths_without_a_Cut_leave_no_region_to_simulate()
    {
        var cut = CutOf(BoxWindow());
        var toolpath = new Toolpath(Loop(cut, Tool6, 23, 3).Entries, Settings(Tool6), []);

        var result = StockSimulation.Create([toolpath], Spacing);

        Assert.That(result.Diagnostics.Single().Message, Is.EqualTo(StockErrors.NoCuts.Message));
    }
}
