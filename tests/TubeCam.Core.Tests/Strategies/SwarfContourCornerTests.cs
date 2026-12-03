using TubeCam.Core.Cuts;
using TubeCam.Core.Diagnostics;
using TubeCam.Core.Geometry;
using TubeCam.Core.Parts;
using TubeCam.Core.Strategies;
using TubeCam.Core.Toolpaths;
using static TubeCam.Core.Tests.Cuts.CutFixtures;

namespace TubeCam.Core.Tests.Strategies;

/// <summary>Swarf Contour at Corners, on twisted Wall Faces and in narrow openings.</summary>
public class SwarfContourCornerTests
{
    private const double DocTolerance = 0.001;
    private static readonly Tool Tool6 = Tool.Create(6, 20).Value;

    private static readonly Lazy<Part> BoxWindowPart = new(() => PartOf(BoxWindowBody()));

    private static OperationSettings Settings(Tool? tool = null) => new()
    {
        Tool = tool ?? Tool6,
        SpindleSpeed = 18000,
        FeedRate = 1200,
        RobotPosition = new Point(250, -1500, 600),
    };

    private static Cut CutOf(Lazy<Part> part, params WallFace[] faces)
    {
        var cut = Cut.Create(Tube, faces, DocTolerance);
        Assert.That(cut.HasValue, Is.True, string.Join("; ", cut.Diagnostics.Select(d => d.Message)));
        return cut.Value.WithPart(part.Value);
    }

    private static Result<Toolpath> Plan(Cut cut, OperationSettings? settings = null, SwarfContour? strategy = null) =>
        (strategy ?? new SwarfContour { MaxDepthStep = 2 }).Plan(cut, settings ?? Settings());

    private static List<Plane> PassPlanes(Toolpath toolpath) => toolpath.Entries
        .Where(e => e.Motion is MotionType.Plunge or MotionType.Feed)
        .Select(e => e.Plane)
        .ToList();

    private static Point Flat(Point p) => new(p.X, p.Y, 0);

    [Test]
    public void At_the_sharp_inner_Corners_of_a_box_window_the_tool_touches_both_faces_and_a_warning_names_each_Corner()
    {
        var result = Plan(CutOf(BoxWindowPart, BoxWindow()));

        Assert.That(result.HasValue, Is.True, string.Join("; ", result.Diagnostics.Select(d => d.Message)));
        var toolpath = result.Value;
        var planes = PassPlanes(toolpath);
        // Where the tool touches both sides of a Corner, its axis is the tool radius inside both side planes.
        var cornerAxes = new[] { new Point(203, -7, 0), new Point(203, 7, 0), new Point(237, 7, 0), new Point(237, -7, 0) };
        var warnings = result.Diagnostics.Where(d => d.Message.Contains("Corner")).ToList();
        Assert.Multiple(() =>
        {
            Assert.That(toolpath.Gouges, Is.Empty);
            Assert.That(result.Diagnostics.Select(d => d.Severity), Is.All.EqualTo(Severity.Warning));
            // Thinning may drop the corner pose itself, within the Chord Tolerance.
            foreach (var corner in cornerAxes)
                Assert.That(planes.Min(p => Flat(p.Origin).DistanceTo(corner)), Is.LessThan(PointDensity.Default.ChordTolerance), $"corner {corner}");
            foreach (var plane in planes)
            {
                var flat = Flat(plane.Origin);
                Assert.That(flat.X, Is.InRange(203 - 1e-6, 237 + 1e-6));
                Assert.That(flat.Y, Is.InRange(-7 - 1e-6, 7 + 1e-6));
            }

            Assert.That(warnings, Has.Count.EqualTo(4));
            foreach (var warning in warnings)
            {
                Assert.That(warning.Message, Does.Contain("radius 0 mm").And.Contain("3 mm").And.Contain("Wall Faces"));
                Assert.That(cornerAxes.Min(c => Flat(warning.Location!.Value).DistanceTo(c)), Is.LessThan(5));
            }
        });
    }
}
