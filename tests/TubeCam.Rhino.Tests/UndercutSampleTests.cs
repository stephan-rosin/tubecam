using Rhino.Testing.Fixtures;
using TubeCam.Core.Strategies;
using TubeCam.Core.Toolpaths;
using static TubeCam.Rhino.Tests.TubeBreps;
using CorePoint = TubeCam.Core.Geometry.Point;

namespace TubeCam.Rhino.Tests;

/// <summary>The owner's undercut D-cut (mm; Tube 310 long, OD 51, ID 41) from <c>samples/cell.gh</c>.</summary>
[RhinoTestFixture]
public class UndercutSampleTests
{
    /// <summary>Wall Face indices of the remodelled undercut face (Cut Body faces 6 and 7, one general cylinder).</summary>
    private static readonly int[] UndercutFace = [6, 7];

    // Ticket 010 leaves this open: detection refuses faces 3, 4, 5 and 7 of the sample, whose straight lines run into
    // side edges (and on face 3 from the outer surface back to it) instead of from boundary to boundary.
    [Test]
    [Explicit("The Cut model does not yet accept Rulings that end on a side edge; see ticket 010.")]
    public void The_remodelled_Outer_Clear_undercut_face_is_machined_by_Swarf_Contour_without_Gouges()
    {
        var tube = TubeDetection.Detect(CellSample.Brep("Tube"), Tol);
        Assert.That(tube.HasValue, Is.True, string.Join("; ", tube.Diagnostics.Select(d => d.Message)));
        var body = CellSample.Brep("Cut Body");
        var cuts = CutDetection.Detect(tube.Value, [body], Tol);
        Assert.That(cuts.HasValue, Is.True, string.Join("; ", cuts.Diagnostics.Select(d => d.Message)));
        var part = PartBuilder.Build(tube.Value, [body], Tol).Value.Part;
        var cut = cuts.Value.Single().WithPart(part);
        Assert.That(UndercutFace.All(cut.IsOuterClear), Is.True, "the remodelled undercut face is Outer Clear");

        var settings = new OperationSettings
        {
            Tool = Tool.Create(3.175, 12).Value,
            SpindleSpeed = 24000,
            FeedRate = 600,
            RobotPosition = new CorePoint(2500, -700, 1500),
        };
        var toolpath = new SwarfContour { MaxDepthStep = 2, WallFaceIndices = UndercutFace }.Plan(cut, settings);

        Assert.That(toolpath.HasValue, Is.True, string.Join("; ", toolpath.Diagnostics.Select(d => d.Message)));
        var gouges = toolpath.Value.Gouges;
        Assert.That(gouges, Is.Empty, string.Join("; ", gouges.Take(20).Select(g => $"{g.Penetration:F3} mm at {g.Location}")));
    }
}
