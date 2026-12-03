using TubeCam.Core.Cuts;
using TubeCam.Core.Geometry;
using static TubeCam.Core.Tests.Cuts.CutFixtures;

namespace TubeCam.Core.Tests.Cuts;

public class CutChainTests
{
    private const double Tol = 1e-6;
    private const double DocTolerance = 0.001;

    private static CutChain ChainOf(params WallFace[] faces)
    {
        var cut = Cut.Create(Tube, faces, DocTolerance);
        Assert.That(cut.HasValue, Is.True, string.Join("; ", cut.Diagnostics.Select(d => d.Message)));
        var chain = cut.Value.Chain();
        Assert.That(chain.HasValue, Is.True, string.Join("; ", chain.Diagnostics.Select(d => d.Message)));
        return chain.Value;
    }

    private static IEnumerable<double> Stations(CutChain chain, int count = 97) =>
        Enumerable.Range(0, count).Select(i => chain.Length * (i + 0.37) / count);

    [Test]
    public void Rulings_of_a_cylindrical_hole_run_from_the_outer_to_the_inner_surface()
    {
        var chain = ChainOf(CylinderHole(250, 8));

        Assert.Multiple(() =>
        {
            Assert.That(chain.IsClosed, Is.True);
            foreach (var t in Stations(chain))
            {
                var ruling = chain.RulingAt(t);
                Assert.That(Tube.Outer.SignedDistance(ruling.From), Is.EqualTo(0).Within(1e-3), $"t = {t}");
                Assert.That(Tube.Inner.SignedDistance(ruling.To), Is.EqualTo(0).Within(1e-3), $"t = {t}");
                Assert.That(ruling.Direction.Unitize().IsEqualTo(-Vector.ZAxis, Tol), Is.True, $"t = {t}");
            }
        });
    }

    [Test]
    public void Planar_rulings_of_a_box_window_run_from_the_outer_to_the_inner_surface()
    {
        var chain = ChainOf(BoxWindow());

        Assert.Multiple(() =>
        {
            Assert.That(chain.IsClosed, Is.True);
            Assert.That(chain.Faces, Has.Count.EqualTo(4));
            foreach (var t in Stations(chain))
            {
                var ruling = chain.RulingAt(t);
                Assert.That(Tube.Outer.SignedDistance(ruling.From), Is.EqualTo(0).Within(1e-3), $"t = {t}");
                Assert.That(Tube.Inner.SignedDistance(ruling.To), Is.EqualTo(0).Within(1e-3), $"t = {t}");
                // Vertical sides: every lateral edge is vertical, so every blended Ruling is too.
                Assert.That(ruling.Direction.Unitize().IsEqualTo(-Vector.ZAxis, 1e-6), Is.True, $"t = {t}");
            }
        });
    }

    [Test]
    public void A_closed_chain_has_the_part_on_the_left_whatever_order_and_direction_the_faces_come_in()
    {
        var box = BoxWindow();
        WallFace[] shuffled = [Reversed(box[2]), box[0], Reversed(box[3]), box[1]];

        foreach (var faces in new[] { box, shuffled, box.Select(Reversed).Reverse().ToArray() })
        {
            var chain = ChainOf(faces);
            // Seen from above (the Wall Normal is about +Z on top), the Part on the left makes the outer boundary
            // run clockwise around the opening: negative area in world XY.
            Assert.That(SignedAreaXY(chain.OuterBoundary.Points), Is.LessThan(0));
            Assert.That(chain.Faces[0].Index, Is.EqualTo(0), "a closed chain starts at the lowest face index");
        }
    }

    [Test]
    public void Face_normals_point_into_the_part()
    {
        var chain = ChainOf(BoxWindow());
        // Faces of BoxWindow: 0 at x = 200, 1 at y = 10, 2 at x = 240, 3 at y = −10.
        var expected = new Dictionary<int, Vector>
        {
            [0] = -Vector.XAxis,
            [1] = Vector.YAxis,
            [2] = Vector.XAxis,
            [3] = -Vector.YAxis,
        };

        Assert.Multiple(() =>
        {
            foreach (var face in chain.Faces)
                foreach (var along in new[] { 0, 0.5, 1 })
                {
                    var t = face.Start + 0.3 * (face.End - face.Start);
                    var normal = chain.NormalAt(t, along);
                    Assert.That(normal.IsEqualTo(expected[face.Index], 1e-6), Is.True, $"face {face.Index}: {normal}");
                    Assert.That(chain.FaceAt(t), Is.EqualTo(face.Index));
                }
        });
    }

    [Test]
    public void A_notch_gives_an_open_chain_from_end_face_to_end_face_with_the_part_on_the_left()
    {
        var notch = BoxNotch();
        var chain = ChainOf(Reversed(notch[2]), notch[1], Reversed(notch[0]));

        var start = chain.RulingAt(0).From;
        var end = chain.RulingAt(chain.Length).From;
        Assert.Multiple(() =>
        {
            Assert.That(chain.IsClosed, Is.False);
            Assert.That(chain.Faces.Select(f => f.Index), Is.EqualTo(new[] { 2, 1, 0 }));
            // Walking from (100, 5) to (150, 5) the opening (y < 5) is on the right, the Part on the left.
            Assert.That(start.X, Is.EqualTo(StartFaceX).Within(1e-9));
            Assert.That(start.Y, Is.EqualTo(5).Within(1e-9));
            Assert.That(end.X, Is.EqualTo(StartFaceX).Within(1e-9));
            Assert.That(end.Y, Is.EqualTo(-5).Within(1e-9));
            Assert.That(chain.NormalAt(chain.Faces[1].Start + 1).IsEqualTo(Vector.XAxis, 1e-6), Is.True);
            Assert.That(chain.OuterBoundary.IsClosed, Is.False);
        });
    }

    [Test]
    public void Planar_ruling_direction_blends_linearly_between_the_lateral_edges_without_a_jump_at_corners()
    {
        // Sides x = 200 and x = 240 lean outward by 15° and 5°, so the edges shared with y = ±10 are tilted.
        var (a, b) = (15 * Math.PI / 180, 5 * Math.PI / 180);
        Side[] sides =
        [
            SideAt(200, 0, new Vector(-Math.Cos(a), 0, -Math.Sin(a))),
            SideAt(0, 10, Vector.YAxis),
            SideAt(240, 0, new Vector(Math.Cos(b), 0, -Math.Sin(b))),
            SideAt(0, -10, -Vector.YAxis),
        ];
        var chain = ChainOf(PlanarWindow(sides));
        var face = chain.Faces.Single(f => f.Index == 1);
        // Edge lines of the planes, pointing down into the wall.
        var startEdge = Down(sides[0].Normal.Cross(sides[1].Normal));
        var endEdge = Down(sides[1].Normal.Cross(sides[2].Normal));
        var corner = chain.Corners.Single(c => c.FaceAfter == 1).Parameter;

        Assert.Multiple(() =>
        {
            Assert.That(Direction(chain, face.Start).IsEqualTo(startEdge, 1e-6), Is.True, "start edge");
            Assert.That(Direction(chain, face.End - 1e-9).IsEqualTo(endEdge, 1e-6), Is.True, "end edge");
            Assert.That(Direction(chain, (face.Start + face.End) / 2).IsEqualTo((startEdge + endEdge).Unitize(), 1e-6), Is.True, "middle");
            Assert.That(Direction(chain, corner - 1e-3).AngleTo(Direction(chain, corner + 1e-3)), Is.LessThan(1e-3), "no jump at the corner");
        });
    }

    [Test]
    public void A_lateral_edge_without_a_neighbouring_face_falls_back_to_the_negative_wall_normal_projected_into_the_plane()
    {
        // The side through (100, 5) is skewed by 5° about Z, so it meets the end face at an oblique angle and its
        // edge there is not the fallback direction.
        var skew = 5 * Math.PI / 180;
        var tilted = new Vector(Math.Sin(skew), Math.Cos(skew), 0);
        var chain = ChainOf(PlanarWindow(
        [
            SideAt(StartFaceX, 5, tilted),
            SideAt(150, 0, Vector.XAxis),
            SideAt(0, -5, -Vector.YAxis),
        ], notch: true));

        var outer = chain.RulingAt(0).From;
        var fallback = (-WallNormalAt(outer)).ProjectPerpendicularTo(tilted).Unitize();
        var endFaceEdge = Down(tilted.Cross(Vector.XAxis));

        Assert.Multiple(() =>
        {
            Assert.That(outer.Y, Is.GreaterThan(4), "the chain starts on the skewed side");
            Assert.That(Direction(chain, 0).IsEqualTo(fallback, 1e-6), Is.True, Direction(chain, 0).ToString());
            Assert.That(fallback.AngleTo(endFaceEdge), Is.GreaterThan(1e-3));
        });
    }

    [Test]
    public void Corners_of_a_box_window_are_sharp_and_lie_on_the_shared_edges()
    {
        var chain = ChainOf(BoxWindow());

        Assert.Multiple(() =>
        {
            Assert.That(chain.Corners, Has.Count.EqualTo(4));
            foreach (var corner in chain.Corners)
            {
                Assert.That(corner.IsSharp, Is.True);
                Assert.That(Math.Abs(corner.Ruling.From.X - 220), Is.EqualTo(20).Within(1e-9));
                Assert.That(Math.Abs(corner.Ruling.From.Y), Is.EqualTo(10).Within(1e-9));
                Assert.That(chain.RulingAt(corner.Parameter).From.IsEqualTo(corner.Ruling.From, 1e-9), Is.True);
            }
            Assert.That(chain.Corners.Select(c => (c.FaceBefore, c.FaceAfter)),
                Is.EquivalentTo(new[] { (3, 0), (0, 1), (1, 2), (2, 3) }));
        });
    }

    [TestCase(128)]
    [TestCase(24)]
    public void Corners_between_planes_and_round_slot_ends_are_tangent(int arcSamples)
    {
        var chain = ChainOf(Slot(arcSamples));

        Assert.Multiple(() =>
        {
            Assert.That(chain.Corners, Has.Count.EqualTo(4));
            Assert.That(chain.Corners.Select(c => c.IsSharp), Is.All.False);
        });
    }

    [Test]
    public void A_notch_has_corners_only_between_its_faces()
    {
        var chain = ChainOf(BoxNotch());

        Assert.That(chain.Corners.Select(c => (c.FaceBefore, c.FaceAfter)), Is.EqualTo(new[] { (0, 1), (1, 2) }));
    }

    [Test]
    public void A_gap_between_wall_faces_is_refused_naming_a_face_beside_it()
    {
        var box = BoxWindow();

        var cut = Cut.Create(Tube, [box[0], box[1], box[2]], DocTolerance);

        Assert.Multiple(() =>
        {
            Assert.That(cut.HasValue, Is.False);
            var error = cut.Diagnostics.Single();
            Assert.That(error.Message, Does.Contain("gap-free band").And.Contain("Wall Face 0"));
            Assert.That(error.Location, Is.Not.Null);
        });
    }

    [Test]
    public void Wall_faces_of_two_separate_openings_are_refused_with_the_hint_to_split()
    {
        var cut = Cut.Create(Tube, [CylinderHole(150, 5), .. BoxWindow()], DocTolerance);

        Assert.Multiple(() =>
        {
            Assert.That(cut.HasValue, Is.False);
            Assert.That(cut.Diagnostics.Single().Message, Does.Contain("more than one separate region").And.Contain("Split"));
        });
    }

    [Test]
    public void The_wall_face_center_lies_in_the_middle_of_the_wall_on_its_face()
    {
        var cut = Cut.Create(Tube, BoxWindow(), DocTolerance).Value;

        var center = cut.WallFaceCenter(1);

        Assert.Multiple(() =>
        {
            Assert.That(center.Y, Is.EqualTo(10).Within(1e-9));
            Assert.That(center.X, Is.EqualTo(220).Within(0.1));
            Assert.That(center.Z, Is.EqualTo((Height(OuterRadius, 10) + Height(InnerRadius, 10)) / 2).Within(1e-6));
        });
    }

    [Test]
    public void Cut_body_errors_name_the_cut_body()
    {
        var error = CutErrors.ForCutBody(3, CutErrors.DoublyCurved(2));

        Assert.That(error.Message, Does.StartWith("Cut Body 3: Wall Face 2 is doubly curved"));
    }

    private static Vector Direction(CutChain chain, double t) => chain.RulingAt(t).Direction.Unitize();

    private static Vector Down(Vector v) => (v.Z <= 0 ? v : -v).Unitize();

    private static double SignedAreaXY(IReadOnlyList<Point> points)
    {
        var area = 0.0;
        for (var k = 0; k + 1 < points.Count; k++)
            area += points[k].X * points[k + 1].Y - points[k + 1].X * points[k].Y;
        return area / 2;
    }
}
