using Rhino.Testing.Fixtures;
using TubeCam.Core.Strategies;
using TubeCam.Core.Toolpaths;
using static TubeCam.Rhino.Tests.TubeBreps;
using CoreLine = TubeCam.Core.Geometry.Line;
using CorePoint = TubeCam.Core.Geometry.Point;

namespace TubeCam.Rhino.Tests;

[RhinoTestFixture]
public class SwarfContourTests
{
    [Test]
    public void A_detected_slot_gives_Toolpath_Planes_that_keep_the_tool_radius_from_its_Wall_Faces_and_no_Gouges_in_Rhino()
    {
        var tube = TubeDetection.Detect(CutBreps.Tube(), Tol).Value;
        var part = PartBuilder.Build(tube, [CutBreps.Slot()], Tol).Value.Part;
        var cut = CutDetection.Detect(tube, [CutBreps.Slot()], Tol).Value.Single().WithPart(part);
        var settings = new OperationSettings
        {
            Tool = Tool.Create(6, 20).Value,
            SpindleSpeed = 18000,
            FeedRate = 1200,
            RobotPosition = new CorePoint(0, 1500, 600),
        };

        var toolpath = new SwarfContour { MaxDepthStep = 2, FinishingPass = false }.Plan(cut, settings);
        Assert.That(toolpath.HasValue, Is.True, string.Join("; ", toolpath.Diagnostics.Select(d => d.Message)));

        // Round-trip through Rhino planes as the components output them.
        var planes = toolpath.Value.Entries
            .Select(e => RhinoConvert.ToCore(RhinoConvert.ToRhino(e.Plane)))
            .ToList();
        // The slot is a stadium of half width 6 around z 130..170 on the +Y side; rulings run along −Y.
        var middle = new CoreLine(new CorePoint(0, 0, 130), new CorePoint(0, 0, 170));
        Assert.Multiple(() =>
        {
            Assert.That(planes, Has.Count.GreaterThan(10));
            Assert.That(toolpath.Value.Gouges, Is.Empty);
            foreach (var (plane, i) in planes.Select((p, i) => (p, i)))
            {
                var flat = new CorePoint(plane.Origin.X, 0, plane.Origin.Z);
                Assert.That(middle.DistanceTo(flat), Is.EqualTo(3).Within(0.01), $"plane {i}");
                Assert.That(plane.ZAxis.Y, Is.EqualTo(-1).Within(1e-4), $"plane {i}");
                Assert.That(plane.XAxis.Dot(plane.ZAxis), Is.EqualTo(0).Within(1e-9), $"plane {i}");
            }
        });
    }

    [TestCase(false)]
    [TestCase(true)]
    public void A_detected_window_with_a_twisted_face_and_sharp_inner_Corners_is_machined_without_Gouges_in_Rhino(bool turned)
    {
        var body = CutBreps.TwistedWindow(3, turned);
        var tube = TubeDetection.Detect(CutBreps.Tube(), Tol).Value;
        var part = PartBuilder.Build(tube, [body], Tol).Value.Part;
        var cut = CutDetection.Detect(tube, [body], Tol).Value.Single().WithPart(part);
        var settings = new OperationSettings
        {
            Tool = Tool.Create(6, 20).Value,
            SpindleSpeed = 18000,
            FeedRate = 1200,
            RobotPosition = new CorePoint(0, 1500, 600),
        };

        var toolpath = new SwarfContour { MaxDepthStep = 2 }.Plan(cut, settings);

        Assert.That(toolpath.HasValue, Is.True, string.Join("; ", toolpath.Diagnostics.Select(d => d.Message)));
        Assert.Multiple(() =>
        {
            Assert.That(toolpath.Value.Gouges, Is.Empty);
            Assert.That(toolpath.Diagnostics.Count(d => d.Message.Contains("Inner Corner")), Is.EqualTo(4));
            Assert.That(toolpath.Diagnostics.Where(d => !d.Message.Contains("Inner Corner")), Is.Empty);
        });
    }
}
