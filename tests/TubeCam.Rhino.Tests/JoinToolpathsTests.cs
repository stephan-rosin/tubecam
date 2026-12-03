using Rhino.Geometry;
using Rhino.Testing.Fixtures;
using TubeCam.Core.Cuts;
using TubeCam.Core.Linking;
using TubeCam.Core.Output;
using TubeCam.Core.Strategies;
using TubeCam.Core.Toolpaths;
using static TubeCam.Rhino.Tests.TubeBreps;
using CorePoint = TubeCam.Core.Geometry.Point;

namespace TubeCam.Rhino.Tests;

[RhinoTestFixture]
public class JoinToolpathsTests
{
    /// <summary>A round hole of radius 6 at z = 230 through the −X wall.</summary>
    private static Brep MinusXHole() =>
        new Cylinder(new Circle(new Plane(new Point3d(-10, 0, 230), -Vector3d.XAxis), 6), 30).ToBrep(true, true);

    [Test]
    public void Swarf_Contours_on_two_detected_Cuts_join_round_the_Tube_without_Gouges_and_reach_Robot_Output()
    {
        var tube = TubeDetection.Detect(CutBreps.Tube(), Tol).Value;
        Brep[] bodies = [CutBreps.Slot(), MinusXHole()];
        var part = PartBuilder.Build(tube, bodies, Tol).Value.Part;
        var cuts = CutDetection.Detect(tube, bodies, Tol).Value.Select(c => c.WithPart(part)).ToList();
        var settings = new OperationSettings
        {
            Tool = Tool.Create(6, 20).Value,
            SpindleSpeed = 18000,
            FeedRate = 1200,
            RobotPosition = new CorePoint(0, 1500, 600),
        };
        var toolpaths = cuts.Select(c => Plan(c, settings)).ToList();

        var result = ToolpathJoining.Join(toolpaths);

        Assert.That(result.HasValue, Is.True, string.Join("; ", result.Diagnostics.Select(d => d.Message)));
        var joined = result.Value.Toolpath;
        var link = joined.Entries.Skip(toolpaths[0].Entries.Count)
            .Take(joined.Entries.Count - toolpaths[0].Entries.Count - toolpaths[1].Entries.Count)
            .Select(e => e.Plane.Origin).ToList();
        Assert.Multiple(() =>
        {
            Assert.That(result.Value.LinkGouges, Is.Empty);
            Assert.That(joined.Gouges, Is.Empty);
            Assert.That(link, Has.Count.GreaterThan(5));
            Assert.That(link.Select(p => Math.Sqrt(p.X * p.X + p.Y * p.Y)), Is.All.EqualTo(25 + 80.0).Within(0.01));
            // From the +Y wall to the −X wall the shorter way passes the quadrant x < 0, y > 0.
            Assert.That(link.Select(p => p.X), Is.All.LessThan(1e-6));
            Assert.That(link.Select(p => p.Y), Is.All.GreaterThan(-1e-6));
            Assert.That(RobotOutputConversion.Convert(joined, RobotOutputSettings.For(RobotPreset.KukaPrc)).HasValue, Is.True);
        });
    }

    private static Toolpath Plan(Cut cut, OperationSettings settings)
    {
        var toolpath = new SwarfContour { MaxDepthStep = 2 }.Plan(cut, settings);
        Assert.That(toolpath.HasValue, Is.True, string.Join("; ", toolpath.Diagnostics.Select(d => d.Message)));
        return toolpath.Value;
    }
}
