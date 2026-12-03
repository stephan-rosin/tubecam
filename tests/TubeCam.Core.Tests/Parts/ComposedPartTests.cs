using TubeCam.Core.Geometry;
using TubeCam.Core.Parts;
using static TubeCam.Core.Tests.Cuts.CutFixtures;
using static TubeCam.Core.Tests.Parts.MeshFixtures;

namespace TubeCam.Core.Tests.Parts;

/// <summary>
/// The Part composed from the fixture Tube (axis X 100..400, R 25, r 20) and the box window Cut Body
/// x 200..240, y −10..10 through the top wall.
/// </summary>
public class ComposedPartTests
{
    private static readonly Part Composed = Part.Compose(Tube, [Box(200, 240, -10, 10, 10, 30)]);
    private static readonly Vector Down = -Vector.ZAxis;

    [TestCase(150, 0, 22, true, TestName = "Top wall beside the window is Part")]
    [TestCase(220, 0, 22, false, TestName = "Top wall inside the window is not Part")]
    [TestCase(220, 0, -22, true, TestName = "Bottom wall below the window is Part")]
    [TestCase(220, 0, 0, false, TestName = "The bore is not Part")]
    [TestCase(220, 0, 27, false, TestName = "Outside the Tube is not Part")]
    [TestCase(90, 0, 22, false, TestName = "Beyond the start end face is not Part")]
    [TestCase(220, 15, 17, true, TestName = "Wall beside the window across the Tube is Part")]
    public void Contains_the_wall_outside_the_Cut_Body(double x, double y, double z, bool expected)
    {
        Assert.That(Composed.Contains(new Point(x, y, z)), Is.EqualTo(expected));
    }

    [Test]
    public void Tool_in_the_window_is_clear_of_the_side_by_its_gap()
    {
        var result = Composed.Penetration(new Point(203.5, 0, 15), Down, radius: 3, length: 20);

        Assert.That(result.Depth, Is.EqualTo(-0.5).Within(0.006));
    }

    [Test]
    public void Tool_overlapping_a_side_of_the_window_penetrates_by_the_overlap()
    {
        var result = Composed.Penetration(new Point(202.7, 0, 15), Down, radius: 3, length: 20);

        Assert.Multiple(() =>
        {
            Assert.That(result.Depth, Is.EqualTo(0.3).Within(0.006));
            Assert.That(result.Location.X, Is.EqualTo(200).Within(0.006));
        });
    }

    [Test]
    public void Tip_reaching_into_the_opposite_wall_penetrates()
    {
        // Overrun through the bore: the tip 0.4 mm below the inner surface of the bottom wall at z = −20.
        var result = Composed.Penetration(new Point(220, 0, -20.4), Down, radius: 1, length: 50);

        // The curved inner surface rises away from the axis, so the deepest point lies off the axis.
        Assert.That(result.Depth, Is.EqualTo(0.409).Within(0.006));
    }

    [Test]
    public void Tool_lying_wholly_in_the_wall_penetrates_by_its_radius()
    {
        var result = Composed.Penetration(new Point(150, 0, 21), Down, radius: 1, length: 2);

        Assert.That(result.Depth, Is.EqualTo(1).Within(1e-9));
    }
}
