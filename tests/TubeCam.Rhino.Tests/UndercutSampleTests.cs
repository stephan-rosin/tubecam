using Rhino.Testing.Fixtures;
using TubeCam.Core.Cuts;
using TubeCam.Core.Strategies;
using TubeCam.Core.Toolpaths;
using static TubeCam.Rhino.Tests.TubeBreps;
using CorePoint = TubeCam.Core.Geometry.Point;
using CoreVector = TubeCam.Core.Geometry.Vector;

namespace TubeCam.Rhino.Tests;

/// <summary>The owner's remodelled undercut D-cut (mm; Tube 310 long, OD 51, ID 41) from <c>samples/cell.gh</c>.</summary>
[RhinoTestFixture]
public class UndercutSampleTests
{
    /// <summary>
    /// The remodelled undercut face under the lip: the Wall Face whose Rulings lean furthest from the Wall Normal,
    /// with its middle Ruling's direction out through the opening.
    /// </summary>
    internal static (int Index, CoreVector Ruling) UndercutFace(Cut cut)
    {
        var chain = cut.Chain().Value;
        return chain.Faces
            .Select(f =>
            {
                var ruling = chain.RulingAt((f.Start + f.End) / 2);
                var outward = (ruling.From - ruling.To).Unitize();
                return (f.Index, Ruling: outward, Lean: outward.Dot(cut.Tube.WallNormal(ruling.From)));
            })
            .MinBy(f => f.Lean) is var (index, direction, _) ? (index, direction) : default;
    }

    [Test]
    public void The_remodelled_D_cut_is_one_band_of_Wall_Faces_without_its_faces_on_the_Tube_surfaces()
    {
        var tube = TubeDetection.Detect(CellSample.Brep("Tube"), Tol).Value;
        var body = CellSample.Brep("Cut Body");

        var cuts = CutDetection.Detect(tube, [body], Tol);

        Assert.That(cuts.HasValue, Is.True, string.Join("; ", cuts.Diagnostics.Select(d => d.Message)));
        var cut = cuts.Value.Single();
        var chain = cut.Chain();
        Assert.Multiple(() =>
        {
            // Cut Body faces 6 and 7 lie on the outer and inner surface; faces 0 to 5 span the wall.
            Assert.That(cut.WallFaces, Has.Count.EqualTo(6));
            Assert.That(cut.WallKinks, Is.Empty);
            Assert.That(chain.HasValue && chain.Value.IsClosed, Is.True, string.Join("; ", chain.Diagnostics.Select(d => d.Message)));
        });
    }

    [Test]
    public void The_remodelled_Outer_Clear_undercut_face_is_machined_by_Swarf_Contour_without_Gouges()
    {
        var tube = TubeDetection.Detect(CellSample.Brep("Tube"), Tol);
        Assert.That(tube.HasValue, Is.True, string.Join("; ", tube.Diagnostics.Select(d => d.Message)));
        var body = CellSample.Brep("Cut Body");
        var cuts = CutDetection.Detect(tube.Value, [body], Tol);
        Assert.That(cuts.HasValue, Is.True, string.Join("; ", cuts.Diagnostics.Select(d => d.Message)));
        var part = PartBuilder.Build(tube.Value, [body], Tol).Value.Part;
        var cut = cuts.Value.Single().WithPart(part);
        var (undercut, _) = UndercutFace(cut);
        Assert.That(cut.IsOuterClear(undercut), Is.True, $"the remodelled undercut face {undercut} is Outer Clear");

        var settings = new OperationSettings
        {
            Tool = Tool.Create(3.175, 12).Value,
            SpindleSpeed = 24000,
            FeedRate = 600,
            RobotPosition = new CorePoint(2500, -700, 1500),
        };
        // No Wall Kinks: the one closed chain of all Wall Faces, the undercut face among them, needs no selection.
        var toolpath = new SwarfContour { MaxDepthStep = 2 }.Plan(cut, settings);

        Assert.That(toolpath.HasValue, Is.True, string.Join("; ", toolpath.Diagnostics.Select(d => d.Message)));
        var gouges = toolpath.Value.Gouges;
        TestContext.Out.WriteLine($"undercut face {undercut}: {toolpath.Value.Entries.Count} entries, {gouges.Count} Gouges" +
            (gouges.Count > 0 ? $", deepest {gouges.Max(g => g.Penetration):F3} mm at {gouges.MaxBy(g => g.Penetration)!.Location}" : ""));
        Assert.That(gouges, Is.Empty, string.Join("; ", gouges.Take(20).Select(g => $"{g.Penetration:F3} mm at {g.Location}")));
    }
}
