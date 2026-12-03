using TubeCam.Core.Cuts;
using TubeCam.Core.Geometry;
using static TubeCam.Core.Tests.Cuts.CutFixtures;

namespace TubeCam.Core.Tests.Cuts;

public class StackedWallFaceTests
{
    private const double DocTolerance = 0.001;
    private static readonly double Degree = Math.PI / 180;

    private static Cut CutOf(params WallFace[] faces)
    {
        var cut = Cut.Create(Tube, faces, DocTolerance);
        Assert.That(cut.HasValue, Is.True, string.Join("; ", cut.Diagnostics.Select(d => d.Message)));
        return cut.Value;
    }

    [Test]
    public void A_chamfer_above_a_round_hole_gives_a_Wall_Kink_with_both_faces_clear()
    {
        var cut = CutOf(StackedHole(250, 6, 22.5, -45 * Degree, 0));

        Assert.Multiple(() =>
        {
            Assert.That(cut.WallKinks, Is.EqualTo(new[] { new WallKink(0, 1) }));
            Assert.That(cut.IsOuterClear(0), Is.True, "upper face outer clear");
            Assert.That(cut.IsInnerClear(0), Is.True, "upper face inner clear: the chamfer recedes from the hole below");
            Assert.That(cut.IsOuterClear(1), Is.True, "lower face outer clear: the chamfer opens above it");
            Assert.That(cut.IsInnerClear(1), Is.True, "lower face inner clear");
        });
    }

    [Test]
    public void A_lip_overhanging_the_opening_makes_the_face_below_it_not_Outer_Clear_and_the_lip_not_Inner_Clear()
    {
        // The lip edge leans 10° over the hole, the face below only 5°: material projects over the lower face.
        var cut = CutOf(StackedHole(250, 6, 22.5, 10 * Degree, 5 * Degree));

        Assert.Multiple(() =>
        {
            Assert.That(cut.WallKinks, Is.EqualTo(new[] { new WallKink(0, 1) }));
            Assert.That(cut.IsOuterClear(0), Is.True, "the lip edge starts at the Outer Rim");
            Assert.That(cut.IsInnerClear(0), Is.False, "the lip edge extended runs into the material below the kink");
            Assert.That(cut.IsOuterClear(1), Is.False, "the face below extended runs into the lip");
            Assert.That(cut.IsInnerClear(1), Is.True, "the face below ends at the Inner Rim");
        });
    }

    [Test]
    public void Plain_Rims_leave_every_face_clear_and_give_no_Wall_Kinks()
    {
        var cut = CutOf(BoxWindow());

        Assert.Multiple(() =>
        {
            Assert.That(cut.WallKinks, Is.Empty);
            Assert.That(Enumerable.Range(0, 4).All(cut.IsOuterClear), Is.True);
            Assert.That(Enumerable.Range(0, 4).All(cut.IsInnerClear), Is.True);
        });
    }

    [Test]
    public void The_lip_case_reports_the_face_below_the_Wall_Kink_where_the_lip_is_not_Inner_Clear()
    {
        var cut = CutOf(StackedHole(250, 6, 22.5, 10 * Degree, 5 * Degree));
        var chain = cut.Chain([0]).Value;

        var plane = chain.LowerFaceAt(chain.Length / 3);

        Assert.That(plane, Is.Not.Null);
        var ruling = chain.RulingAt(chain.Length / 3);
        var radial = new Vector(ruling.To.X - 250, ruling.To.Y, 0).Unitize();
        var expectedNormal = radial * Math.Cos(5 * Degree) + Vector.ZAxis * Math.Sin(5 * Degree);
        Assert.Multiple(() =>
        {
            Assert.That(plane!.Value.Origin.DistanceTo(ruling.To), Is.LessThan(0.01), "on the Wall Kink");
            Assert.That(plane.Value.ZAxis.IsEqualTo(expectedNormal, 1e-3), Is.True, plane.Value.ZAxis.ToString());
            Assert.That(chain.Faces.Single().IsInnerClear, Is.False);
        });
    }

    [Test]
    public void A_box_window_chamfered_all_round_gives_four_Wall_Kinks_and_closed_upper_and_lower_chains()
    {
        var cut = CutOf(StackedBox(-30 * Degree, 0));

        var upper = cut.Chain([6, 2, 0, 4]);
        var lower = cut.Chain([1, 3, 5, 7]);
        Assert.Multiple(() =>
        {
            Assert.That(cut.WallKinks, Is.EqualTo(new[] { new WallKink(0, 1), new WallKink(2, 3), new WallKink(4, 5), new WallKink(6, 7) }));
            Assert.That(Enumerable.Range(0, 8).All(i => cut.IsOuterClear(i) && cut.IsInnerClear(i)), Is.True);
            Assert.That(upper.HasValue && lower.HasValue, Is.True);
            Assert.That(upper.Value.IsClosed && lower.Value.IsClosed, Is.True);
            Assert.That(upper.Value.Faces.Select(f => f.Index), Is.EqualTo(new[] { 0, 2, 4, 6 }));
            Assert.That(lower.Value.Faces.Select(f => f.Index), Is.EqualTo(new[] { 1, 3, 5, 7 }));
            // The lower chain starts at the Wall Kink, the upper one ends there.
            Assert.That(lower.Value.OuterBoundary.Points.All(p => Math.Abs(p.Z - 22) < 1e-9), Is.True);
            Assert.That(upper.Value.InnerBoundary.Points.All(p => Math.Abs(p.Z - 22) < 1e-9), Is.True);
            Assert.That(lower.Value.RulingAt(1).Direction.Unitize().IsEqualTo(-Vector.ZAxis, 1e-6), Is.True);
            // Part on the left: seen from above the outer boundary runs clockwise around the opening.
            Assert.That(SignedAreaXY(lower.Value.OuterBoundary.Points), Is.LessThan(0));
            Assert.That(SignedAreaXY(upper.Value.OuterBoundary.Points), Is.LessThan(0));
        });
    }

    [Test]
    public void A_selection_of_one_side_of_the_lower_band_is_an_open_chain_between_its_neighbours()
    {
        var cut = CutOf(StackedBox(-30 * Degree, 0));

        var chain = cut.Chain([5, 3, 7]).Value;

        Assert.Multiple(() =>
        {
            Assert.That(chain.IsClosed, Is.False);
            Assert.That(chain.Faces.Select(f => f.Index), Is.EqualTo(new[] { 3, 5, 7 }));
            Assert.That(chain.Corners.Select(c => (c.FaceBefore, c.FaceAfter)), Is.EqualTo(new[] { (3, 5), (5, 7) }));
        });
    }

    [Test]
    public void Without_a_selection_a_Cut_with_stacked_faces_asks_for_one()
    {
        var cut = CutOf(StackedBox(-30 * Degree, 0));

        var chain = cut.Chain();

        Assert.Multiple(() =>
        {
            Assert.That(chain.HasValue, Is.False);
            Assert.That(chain.Diagnostics.Single().Message, Does.Contain("stacked").And.Contain("Select"));
        });
    }

    [TestCase(new[] { 0, 4 }, TestName = "Faces on opposite sides are not a chain")]
    [TestCase(new[] { 0, 1 }, TestName = "Stacked faces are not a chain")]
    [TestCase(new[] { 0, 2, 2 }, TestName = "A face selected twice is not a chain")]
    [TestCase(new[] { 1, 3, 5, 7, 0 }, TestName = "A band with a face of another band is not a chain")]
    public void A_selection_that_is_not_a_chain_of_neighbours_is_an_error(int[] selection)
    {
        var cut = CutOf(StackedBox(-30 * Degree, 0));

        var chain = cut.Chain(selection);

        Assert.Multiple(() =>
        {
            Assert.That(chain.HasValue, Is.False);
            Assert.That(chain.Diagnostics.Single().Message, Does.Contain("do not form a chain of side-by-side neighbours"));
        });
    }

    [Test]
    public void Selecting_a_face_that_does_not_exist_is_an_error()
    {
        var chain = CutOf(BoxWindow()).Chain([1, 4]);

        Assert.That(chain.Diagnostics.Single().Message, Does.Contain("no Wall Face 4"));
    }

    [Test]
    public void Selecting_a_face_that_is_not_Outer_Clear_names_it_and_asks_for_remodelling()
    {
        var cut = CutOf(StackedBox(10 * Degree, 5 * Degree));

        var chain = cut.Chain([1, 3, 5, 7]);

        Assert.Multiple(() =>
        {
            Assert.That(chain.HasValue, Is.False);
            Assert.That(chain.Diagnostics, Has.Count.EqualTo(4));
            var first = chain.Diagnostics[0];
            Assert.That(first.Message, Does.StartWith("Wall Face 1 is not Outer Clear")
                .And.Contain("Rulings").And.Contain("run into the Part").And.Contain("Remodel"));
            Assert.That(first.Location, Is.Not.Null);
        });
    }

    [Test]
    public void One_stepped_side_between_full_faces_joins_both_its_faces_to_their_neighbours()
    {
        // Faces: 0 at x = 200, 1 and 2 the chamfer and the face below it at y = 6, 3 at x = 240, 4 at y = −6.
        var cut = CutOf(StackedWindow(
        [
            FullSide(200, 0, -Vector.XAxis),
            SteppedSide(0, 6, Vector.YAxis, 22, -30 * Degree, 0),
            FullSide(240, 0, Vector.XAxis),
            FullSide(0, -6, -Vector.YAxis),
        ], 22));

        var outer = cut.Chain([0, 1, 3, 4]);
        var lower = cut.Chain([2]);
        Assert.Multiple(() =>
        {
            Assert.That(cut.WallKinks, Is.EqualTo(new[] { new WallKink(1, 2) }));
            Assert.That(outer.Value.IsClosed, Is.True);
            Assert.That(outer.Value.Faces.Select(f => f.Index), Is.EqualTo(new[] { 0, 1, 3, 4 }));
            Assert.That(lower.Value.IsClosed, Is.False);
            Assert.That(cut.Chain([0, 2, 3]).HasValue, Is.True, "the face below the kink is beside the full faces too");
        });
    }

    [TestCase(-0.005, 0.005)]
    [TestCase(0.005, -0.005)]
    public void Boundaries_modelled_within_the_modelling_tolerance_of_the_Tube_surfaces_reach_them(double outerOffset, double innerOffset)
    {
        static Polyline Offset(Polyline rim, double by) =>
            new(rim.Points.Select(p => p + new Vector(0, p.Y, p.Z).Unitize() * by));
        var faces = BoxWindow().Select(f => WallFace.Planar(Offset(f.Outer, outerOffset), Offset(f.Inner, innerOffset))).ToArray();

        var cut = CutOf(faces);

        Assert.Multiple(() =>
        {
            Assert.That(Cut.ModellingTolerance(DocTolerance), Is.EqualTo(0.01).Within(1e-12));
            Assert.That(cut.WallKinks, Is.Empty, "no face is taken for one stacked below another");
            Assert.That(cut.Chain().Value.IsClosed, Is.True);
        });
    }

    private static double SignedAreaXY(IReadOnlyList<Point> points)
    {
        var area = 0.0;
        for (var k = 0; k + 1 < points.Count; k++)
            area += points[k].X * points[k + 1].Y - points[k + 1].X * points[k].Y;
        return area / 2;
    }
}
