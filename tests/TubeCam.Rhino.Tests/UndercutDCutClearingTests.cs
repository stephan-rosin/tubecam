using Rhino.Testing.Fixtures;
using TubeCam.Core.Strategies;
using TubeCam.Core.Toolpaths;
using static TubeCam.Rhino.Tests.TubeBreps;
using CorePoint = TubeCam.Core.Geometry.Point;

namespace TubeCam.Rhino.Tests;

/// <summary>The owner's remodelled undercut D-cut from <c>samples/cell.gh</c> (mm; Tube 310 long, OD 51, ID 41).</summary>
[RhinoTestFixture]
public class UndercutDCutClearingTests
{
    [Test]
    public void A_second_Clearing_with_a_tilted_Tool_Axis_reaches_material_behind_the_lip_without_Gouges()
    {
        var tube = TubeDetection.Detect(CellSample.Brep("Tube"), Tol).Value;
        var body = CellSample.Brep("Cut Body");
        var part = PartBuilder.Build(tube, [body], Tol).Value.Part;
        var detected = CutDetection.Detect(tube, [body], Tol);
        Assert.That(detected.HasValue, Is.True, string.Join("; ", detected.Diagnostics.Select(d => d.Message)));
        var cut = detected.Value.Single().WithPart(part);
        var (_, undercutRuling) = UndercutSampleTests.UndercutFace(cut);
        var settings = new OperationSettings
        {
            Tool = Tool.Create(3.175, 12).Value,
            SpindleSpeed = 18000,
            FeedRate = 1200,
            RobotPosition = new CorePoint(2500, -700, 1500),
        };

        var straight = new Clearing { MaxLayerStep = 2 }.Plan(cut, settings);
        var tilted = new Clearing { MaxLayerStep = 2, ToolAxis = -undercutRuling }.Plan(cut, settings);
        Assert.That(straight.HasValue, Is.True, string.Join("; ", straight.Diagnostics.Select(d => d.Message)));
        Assert.That(tilted.HasValue, Is.True, string.Join("; ", tilted.Diagnostics.Select(d => d.Message)));

        // Behind the lip: tips of the tilted Clearing from which the straight Tool Axis would meet the Part.
        var straightAxis = straight.Value.Entries[0].Plane.ZAxis;
        var radius = settings.Tool.Radius;
        var behind = tilted.Value.Entries
            .Where(e => e.Motion == MotionType.Feed)
            .Select(e => e.Plane.Origin)
            .Count(tip => part.Penetration(tip, straightAxis, radius, 200).Depth > 0);
        var gouges = tilted.Value.Gouges;
        TestContext.Out.WriteLine($"straight: {straight.Value.Entries.Count} entries, {straight.Value.Gouges.Count} Gouges; " +
            $"tilted along {undercutRuling}: {tilted.Value.Entries.Count} entries, {behind} Feed tips behind the lip, {gouges.Count} Gouges" +
            (gouges.Count > 0 ? $", deepest {gouges.Max(g => g.Penetration):F3} mm at {gouges.MaxBy(g => g.Penetration)!.Location}" : ""));
        Assert.Multiple(() =>
        {
            Assert.That(behind, Is.GreaterThan(0), "reaches material behind the lip");
            Assert.That(gouges, Is.Empty);
        });
    }
}
