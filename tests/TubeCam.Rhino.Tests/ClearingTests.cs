using Rhino.Testing.Fixtures;
using TubeCam.Core.Strategies;
using TubeCam.Core.Toolpaths;
using static TubeCam.Rhino.Tests.TubeBreps;
using CorePoint = TubeCam.Core.Geometry.Point;

namespace TubeCam.Rhino.Tests;

[RhinoTestFixture]
public class ClearingTests
{
    [Test]
    public void A_detected_box_window_is_cleared_straight_in_keeping_the_Wall_Allowance_without_Gouges_in_Rhino()
    {
        var tube = TubeDetection.Detect(CutBreps.Tube(), Tol).Value;
        var part = PartBuilder.Build(tube, [CutBreps.BoxWindow()], Tol).Value.Part;
        var cut = CutDetection.Detect(tube, [CutBreps.BoxWindow()], Tol).Value.Single().WithPart(part);
        var settings = new OperationSettings
        {
            Tool = Tool.Create(6, 20).Value,
            SpindleSpeed = 18000,
            FeedRate = 1200,
            RobotPosition = new CorePoint(0, 1500, 600),
        };

        var toolpath = new Clearing { MaxLayerStep = 3 }.Plan(cut, settings);
        Assert.That(toolpath.HasValue, Is.True, string.Join("; ", toolpath.Diagnostics.Select(d => d.Message)));

        var planes = toolpath.Value.Entries
            .Select(e => RhinoConvert.ToCore(RhinoConvert.ToRhino(e.Plane)))
            .ToList();
        var cutting = toolpath.Value.Entries.Where(e => e.Motion == MotionType.Feed).ToList();
        // The window x −10..10, z 100..140 lies on the +Y side, so the default Tool Axis is −Y.
        Assert.Multiple(() =>
        {
            Assert.That(cutting, Has.Count.GreaterThan(10));
            Assert.That(toolpath.Value.Gouges, Is.Empty);
            foreach (var (plane, i) in planes.Select((p, i) => (p, i)))
            {
                Assert.That(plane.ZAxis.Y, Is.EqualTo(-1).Within(1e-9), $"plane {i}");
                Assert.That(plane.XAxis.IsEqualTo(planes[0].XAxis, 1e-9), Is.True, $"plane {i}");
                var penetration = part.Penetration(plane.Origin, plane.ZAxis, 3, 200);
                Assert.That(penetration.Depth, Is.LessThanOrEqualTo(-0.5 + 1e-6), $"plane {i}");
            }
            // Breaks through: the deepest Layer lies below the inner surface (y = 20 on the Y axis) by the Overrun.
            Assert.That(cutting.Min(e => e.Plane.Origin.Y), Is.LessThan(20 - 0.9));
        });
    }
}
