using TubeCam.Core.Geometry;
using TubeCam.Core.Parts;
using TubeCam.Core.Toolpaths;
using static TubeCam.Core.Tests.Cuts.CutFixtures;
using static TubeCam.Core.Tests.Parts.MeshFixtures;

namespace TubeCam.Core.Tests.Parts;

public class GougeCheckTests
{
    private const double GougeTolerance = 0.05;
    private static readonly Part Cube = Part.FromMesh(Box(0, 10, 0, 10, 0, 10));
    private static readonly Tool Tool2 = Tool.Create(2, 20, 30).Value;
    private static readonly Tool Tool6 = Tool.Create(6, 20).Value;

    /// <summary>A Toolpath Plane with the tool pointing straight down.</summary>
    private static Plane Down(double x, double y, double z) => new(new Point(x, y, z), Vector.XAxis, -Vector.YAxis);

    [Test]
    public void A_Toolpath_clear_of_the_Part_has_no_Gouges()
    {
        var planes = new[] { Down(-3, 5, -5), Down(-3, 13, -5), Down(5, 13, -5) };

        Assert.That(GougeCheck.Find(planes, Cube, Tool2, GougeTolerance), Is.Empty);
    }

    [Test]
    public void A_Gouge_between_two_clear_planes_is_found_on_the_move_and_reported_at_the_plane_it_leads_to()
    {
        // Both planes keep 2 mm from the cube; the straight move between them runs through it.
        var planes = new[] { Down(-3, 5, -5), Down(13, 5, -5) };
        Assert.That(GougeCheck.Find([planes[0]], Cube, Tool2, GougeTolerance), Is.Empty);
        Assert.That(GougeCheck.Find([planes[1]], Cube, Tool2, GougeTolerance), Is.Empty);

        var gouges = GougeCheck.Find(planes, Cube, Tool2, GougeTolerance);

        Assert.Multiple(() =>
        {
            Assert.That(gouges, Has.Count.EqualTo(1));
            Assert.That(gouges[0].PlaneIndex, Is.EqualTo(1));
            Assert.That(gouges[0].Penetration, Is.EqualTo(1).Within(1e-6));
        });
    }

    [Test]
    public void Contact_within_the_Gouge_Tolerance_is_not_a_Gouge()
    {
        // The flank 0.03 mm into the face x = 10.
        var planes = new[] { Down(11 - 0.03, 2, -5), Down(11 - 0.03, 8, -5) };

        Assert.That(GougeCheck.Find(planes, Cube, Tool2, GougeTolerance), Is.Empty);
    }

    [Test]
    public void Penetration_beyond_the_Gouge_Tolerance_is_a_Gouge_at_every_plane_with_its_depth_and_place()
    {
        var planes = new[] { Down(11 - 0.08, 2, -5), Down(11 - 0.08, 8, -5) };

        var gouges = GougeCheck.Find(planes, Cube, Tool2, GougeTolerance);

        Assert.Multiple(() =>
        {
            Assert.That(gouges.Select(g => g.PlaneIndex), Is.EqualTo(new[] { 0, 1 }));
            Assert.That(gouges.Select(g => g.Penetration), Is.All.EqualTo(0.08).Within(1e-6));
            Assert.That(gouges.Select(g => g.Location.X), Is.All.EqualTo(10.0).Within(1e-6));
        });
    }

    [Test]
    public void Tool_tangent_to_a_machined_Wall_Face_on_the_opening_side_is_not_a_Gouge()
    {
        var part = Part.Compose(Tube, [Box(200, 240, -10, 10, 10, 30)]);
        // Flank against the Wall Face x = 200 from inside the window, tip in the bore.
        var planes = new[] { Down(203, -5, 15), Down(203, 0, 15), Down(203, 5, 15) };

        Assert.That(GougeCheck.Find(planes, part, Tool6, GougeTolerance), Is.Empty);
    }

    [Test]
    public void Tool_offset_to_the_wrong_side_of_a_Wall_Face_gouges_it()
    {
        var part = Part.Compose(Tube, [Box(200, 240, -10, 10, 10, 30)]);
        // The same flank offset by the radius into the Part instead of into the opening.
        var planes = new[] { Down(197, -5, 15), Down(197, 0, 15), Down(197, 5, 15) };

        var gouges = GougeCheck.Find(planes, part, Tool6, GougeTolerance);

        Assert.Multiple(() =>
        {
            Assert.That(gouges.Select(g => g.PlaneIndex), Is.EqualTo(new[] { 0, 1, 2 }));
            Assert.That(gouges.Select(g => g.Penetration), Is.All.GreaterThan(2.9));
        });
    }
}
