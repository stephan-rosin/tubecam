using TubeCam.Core.Geometry;
using TubeCam.Core.Parts;
using static TubeCam.Core.Tests.Parts.MeshFixtures;

namespace TubeCam.Core.Tests.Parts;

/// <summary>The Part function on a 10 mm cube Part, x, y, z from 0 to 10.</summary>
public class PartPenetrationTests
{
    private static readonly Part Cube = Part.FromMesh(Box(0, 10, 0, 10, 0, 10));
    private static readonly Vector Down = -Vector.ZAxis;

    [Test]
    public void Tip_disc_sunk_into_the_top_face_penetrates_by_its_depth()
    {
        var result = Cube.Penetration(new Point(5, 5, 9.3), Down, radius: 1, length: 20);

        Assert.Multiple(() =>
        {
            Assert.That(result.Depth, Is.EqualTo(0.7).Within(1e-6));
            Assert.That(result.Location.Z, Is.EqualTo(10).Within(1e-6));
        });
    }

    [Test]
    public void Tip_above_the_top_face_is_clear_by_its_gap()
    {
        var result = Cube.Penetration(new Point(5, 5, 12.5), Down, radius: 1, length: 20);

        Assert.Multiple(() =>
        {
            Assert.That(result.Depth, Is.EqualTo(-2.5).Within(1e-6));
            Assert.That(result.Location.Z, Is.EqualTo(10).Within(1e-6));
        });
    }

    [Test]
    public void Flank_overlapping_a_side_face_penetrates_by_the_overlap()
    {
        // A long tool passing the face x = 10 with its axis 0.6 mm outside it.
        var result = Cube.Penetration(new Point(10.6, 5, -5), Down, radius: 1, length: 30);

        Assert.Multiple(() =>
        {
            Assert.That(result.Depth, Is.EqualTo(0.4).Within(1e-6));
            Assert.That(result.Location.X, Is.EqualTo(10).Within(1e-6));
        });
    }

    [Test]
    public void Flank_beside_a_side_face_is_clear_by_the_gap()
    {
        var result = Cube.Penetration(new Point(11.75, 5, -5), Down, radius: 1, length: 30);

        Assert.That(result.Depth, Is.EqualTo(-0.75).Within(1e-6));
    }

    [Test]
    public void Tip_disc_pushed_into_a_side_face_penetrates_by_its_depth()
    {
        // Horizontal tool pointing in −X, tip 0.3 mm inside the face x = 10.
        var result = Cube.Penetration(new Point(9.7, 5, 5), -Vector.XAxis, radius: 2, length: 20);

        Assert.Multiple(() =>
        {
            Assert.That(result.Depth, Is.EqualTo(0.3).Within(1e-6));
            Assert.That(result.Location.X, Is.EqualTo(10).Within(1e-6));
        });
    }

    [Test]
    public void Only_the_Stick_out_counts_so_material_behind_it_is_ignored()
    {
        // The tool hangs down from z = 13 to 11: the cube lies 1 mm beyond the tip, and the length ends above it.
        var result = Cube.Penetration(new Point(5, 5, 11), Down, radius: 1, length: 2);

        Assert.That(result.Depth, Is.EqualTo(-1).Within(1e-6));
    }

    [Test]
    public void Tool_lying_wholly_inside_the_Part_penetrates_by_its_radius()
    {
        var result = Cube.Penetration(new Point(5, 5, 4), Down, radius: 1.5, length: 3);

        Assert.That(result.Depth, Is.EqualTo(1.5).Within(1e-6));
    }

    [Test]
    public void Short_tool_wholly_inside_penetrates_by_its_length()
    {
        var result = Cube.Penetration(new Point(5, 5, 4), Down, radius: 2, length: 0.5);

        Assert.That(result.Depth, Is.EqualTo(0.5).Within(1e-6));
    }

    [Test]
    public void Clearance_beyond_the_search_distance_is_reported_as_the_search_distance()
    {
        var result = Cube.Penetration(new Point(5, 5, 30), Down, radius: 1, length: 5, searchDistance: 3);

        Assert.That(result.Depth, Is.EqualTo(-3));
    }

    [Test]
    public void Slanted_tool_pointing_at_an_edge_is_clear_by_the_distance_from_its_tip()
    {
        // Axis at 45° in the x–z plane towards the top edge x = 10, z = 10.
        var result = Cube.Penetration(new Point(10.5, 5, 10.5), new Vector(-1, 0, -1), radius: 1, length: 20);

        Assert.That(result.Depth, Is.EqualTo(-0.5 * Math.Sqrt(2)).Within(1e-6));
    }

    [Test]
    public void Slanted_tool_with_an_edge_against_its_flank_penetrates_by_the_overlap()
    {
        // Axis at 45° in the x–z plane, passing the top edge x = 10, z = 10 at 0.8 mm on its outer bisector.
        var up = new Vector(-1, 0, 1).Unitize();
        var outward = new Vector(1, 0, 1).Unitize();
        var tip = new Point(10, 5, 10) + outward * 0.8 - up * 3;

        var result = Cube.Penetration(tip, -up, radius: 1, length: 20);

        Assert.Multiple(() =>
        {
            Assert.That(result.Depth, Is.EqualTo(0.2).Within(1e-6));
            Assert.That(result.Location.DistanceTo(new Point(10, result.Location.Y, 10)), Is.LessThan(1e-6));
        });
    }
}
