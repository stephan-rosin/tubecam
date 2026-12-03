using Rhino.FileIO;
using Rhino.Geometry;
using Rhino.Testing.Fixtures;
using TubeCam.Core.Strategies;
using TubeCam.Core.Toolpaths;
using static TubeCam.Rhino.Tests.TubeBreps;
using CorePoint = TubeCam.Core.Geometry.Point;
using CoreVector = TubeCam.Core.Geometry.Vector;

namespace TubeCam.Rhino.Tests;

/// <summary>
/// The owner's undercut D-cut (`samples/undercut-d-cut.3dm`, mm): the file holds the cut Part only, so the uncut Tube
/// (along world Z from 0 to 310, OD 51, ID 41) is rebuilt and the Cut Body is the Tube minus the Part.
/// </summary>
[RhinoTestFixture]
public class UndercutDCutClearingTests
{
    /// <summary>The Rulings of the remodelled undercut face, pointing out through the opening.</summary>
    private static readonly CoreVector UndercutRuling = new CoreVector(-0.261, -0.579, 0.772).Unitize();

    [Test]
    public void A_second_Clearing_with_a_tilted_Tool_Axis_reaches_material_behind_the_lip_without_Gouges()
    {
        var path = Path.Combine(TestContext.CurrentContext.TestDirectory, "..", "..", "..", "..", "..", "samples", "undercut-d-cut.3dm");
        var partBrep = File3dm.Read(Path.GetFullPath(path)).Objects.Select(o => o.Geometry).OfType<Brep>().Single();
        var tubeBrep = Prism(310, [Circle(25.5), Circle(20.5)]);
        var cutBodies = Brep.CreateBooleanDifference(tubeBrep, partBrep, Tol);
        Assert.That(cutBodies, Is.Not.Null.And.Not.Empty, "Tube minus Part");

        var tube = TubeDetection.Detect(tubeBrep, Tol).Value;
        var part = PartBuilder.Build(tube, cutBodies, Tol).Value.Part;
        var detected = CutDetection.Detect(tube, cutBodies, Tol);
        // The D-cut has stacked Wall Faces under its lip, which the Cut model accepts from ticket 010 on.
        Assume.That(detected.HasValue, Is.True, string.Join("; ", detected.Diagnostics.Select(d => d.Message)));
        var cut = detected.Value.Single().WithPart(part);
        var settings = new OperationSettings
        {
            Tool = Tool.Create(3.175, 12).Value,
            SpindleSpeed = 18000,
            FeedRate = 1200,
            RobotPosition = new CorePoint(0, 1500, 600),
        };

        var straight = new Clearing { MaxLayerStep = 2 }.Plan(cut, settings);
        var tilted = new Clearing { MaxLayerStep = 2, ToolAxis = -UndercutRuling }.Plan(cut, settings);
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
            $"tilted: {tilted.Value.Entries.Count} entries, {behind} Feed tips behind the lip, {gouges.Count} Gouges" +
            (gouges.Count > 0 ? $", deepest {gouges.Max(g => g.Penetration):F3} mm at {gouges.MaxBy(g => g.Penetration)!.Location}" : ""));
        Assert.Multiple(() =>
        {
            Assert.That(behind, Is.GreaterThan(0), "reaches material behind the lip");
            Assert.That(gouges, Is.Empty);
        });
    }
}
