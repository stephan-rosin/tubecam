using System.Diagnostics;
using TubeCam.Core.Cuts;
using TubeCam.Core.Geometry;
using TubeCam.Core.Simulation;
using TubeCam.Core.Tests.Tubes;
using TubeCam.Core.Toolpaths;
using TubeCam.Core.Tubes;

namespace TubeCam.Core.Tests.Simulation;

/// <summary>
/// The reference case of the Stock Simulation prototype (wayfinder ticket 009): an elliptical Tube 80 × 50 with a
/// 6 mm wall, a 40 × 24 mm window on the minor-axis side, an 8 mm tool pocketing it in 2 mm depth levels with
/// offset loops (about a thousand stamps). Timing depends on the machine, so it runs only when selected:
/// <c>dotnet test tests/TubeCam.Core.Tests -c Release --filter TestCategory=Benchmark</c>.
/// </summary>
[Explicit("Timing-sensitive; run locally in Release.")]
[Category("Benchmark")]
public class StockSimulationBenchmark
{
    private const double WindowX0 = 80;
    private const double WindowX1 = 120;
    private const double HalfWidth = 12;

    [TestCase(0.0)]
    [TestCase(15.0)]
    public void A_scrub_at_the_default_spacing_stays_near_30_ms(double tiltDegrees)
    {
        var tube = Tube.Create(
            TubeFixtures.AxisAlongX, TubeFixtures.OuterEllipse(), TubeFixtures.OuterEllipse().Offset(-6),
            TubeFixtures.DocTolerance).Value;
        var cut = Cut.Create(tube, Window(tube), TubeFixtures.DocTolerance);
        Assert.That(cut.HasValue, Is.True, string.Join("; ", cut.Diagnostics.Select(d => d.Message)));
        var toolpath = Pocket(cut.Value, Tool.Create(8, 40).Value, tiltDegrees * Math.PI / 180);

        var build = Stopwatch.StartNew();
        var simulation = StockSimulation.Create([toolpath]).Value;
        simulation.MeshAt(1);
        build.Stop();

        var random = new Random(9);
        for (var i = 0; i < 5; i++) simulation.MeshAt(random.NextDouble());
        var times = new List<double>();
        var triangles = 0;
        for (var i = 0; i < 60; i++)
        {
            var position = random.NextDouble();
            var watch = Stopwatch.StartNew();
            triangles = simulation.MeshAt(position).TriangleCount;
            times.Add(watch.Elapsed.TotalMilliseconds);
        }

        var mean = times.Average();
        var stock = simulation.StockAt(1);
        TestContext.Out.WriteLine(
            $"tilt {tiltDegrees}°: {simulation.Stamps.Count} stamps, {simulation.CheckpointCount} checkpoints, " +
            $"first solution {build.Elapsed.TotalMilliseconds:0} ms, scrub mean {mean:0.0} ms, " +
            $"median {times.Order().ElementAt(times.Count / 2):0.0} ms, max {times.Max():0.0} ms, ~{triangles} triangles, " +
            $"domain {stock.Domain.Diagonal}");
        Assert.That(mean, Is.LessThan(45), "near 30 ms per scrub");
    }

    /// <summary>
    /// Four planar Wall Faces at local x = 80 and 120 and local y = ±12, through the wall around local +Z.
    /// </summary>
    private static WallFace[] Window(Tube tube)
    {
        var frame = tube.Frame;
        Point Rim(TubeContour contour, double x, double y) =>
            frame.PointAt(x, y, 0) + frame.ZAxis * contour.DistanceAlongRay(frame.PointAt(x, y, 0), frame.ZAxis)!.Value;

        WallFace Face(Func<double, (double X, double Y)> at)
        {
            var samples = Enumerable.Range(0, 161).Select(i => at(i / 160.0)).ToList();
            return WallFace.Planar(
                new Polyline(samples.Select(s => Rim(tube.Outer, s.X, s.Y))),
                new Polyline(samples.Select(s => Rim(tube.Inner, s.X, s.Y))));
        }

        return
        [
            Face(f => (WindowX0, -HalfWidth + 2 * HalfWidth * f)),
            Face(f => (WindowX0 + (WindowX1 - WindowX0) * f, HalfWidth)),
            Face(f => (WindowX1, HalfWidth - 2 * HalfWidth * f)),
            Face(f => (WindowX1 - (WindowX1 - WindowX0) * f, -HalfWidth)),
        ];
    }

    /// <summary>Offset loops inside out at 2 mm depth levels, step-over 0.8 D, with a diagonal plunge between levels.</summary>
    private static Toolpath Pocket(Cut cut, Tool tool, double tilt)
    {
        var tube = cut.Tube;
        var frame = tube.Frame;
        var into = (-frame.ZAxis).Rotate(tilt, frame.XAxis);
        // 1 mm below the lowest inner rim point of the window, at its sides.
        var bottom = tube.Inner.DistanceAlongRay(frame.PointAt(0, HalfWidth, 0), frame.ZAxis)!.Value - 1;
        var tips = new List<Point>();
        var centerX = (WindowX0 + WindowX1) / 2;
        for (var z = 26.0; z > bottom - 1e-9; z -= 2)
        {
            var insets = new List<double>();
            for (var inset = tool.Radius; inset < HalfWidth; inset += 0.8 * tool.Diameter) insets.Add(inset);
            insets.Reverse();
            foreach (var inset in insets)
            {
                var (x0, x1, y0, y1) = (WindowX0 + inset, WindowX1 - inset, -HalfWidth + inset, HalfWidth - inset);
                tips.AddRange([new(x0, y0, z), new(x1, y0, z), new(x1, y1, z), new(x0, y1, z), new(x0, y0, z)]);
            }
            tips.Add(new Point(centerX, 0, z - 2));
        }
        var entries = tips.Select(t => new ToolpathEntry(
            Plane.FromNormal(frame.PointAt(t.X, t.Y, t.Z), into), MotionType.Feed, 1200));
        var settings = new OperationSettings
        {
            Tool = tool,
            SpindleSpeed = 18000,
            FeedRate = 1200,
            RobotPosition = new Point(0, -1500, 600),
        };
        return new Toolpath(entries, settings, [cut]);
    }
}
