using Rhino.Geometry;
using Rhino.Testing.Fixtures;
using TubeCam.Core.Cuts;
using TubeCam.Core.Tubes;
using static TubeCam.Rhino.Tests.CutBreps;
using static TubeCam.Rhino.Tests.TubeBreps;

namespace TubeCam.Rhino.Tests;

[RhinoTestFixture]
public class CutDetectionTests
{
    private static Tube DetectedTube() => TubeDetection.Detect(CutBreps.Tube(), Tol).Value;

    private static CutChain ChainOf(Brep body, out Cut cut)
    {
        var result = CutDetection.Detect(DetectedTube(), [body], Tol);
        Assert.That(result.HasValue, Is.True, string.Join("; ", result.Diagnostics.Select(d => d.Message)));
        cut = result.Value.Single();
        return cut.Chain().Value;
    }

    /// <summary>Every sampled Ruling starts on the outer and ends on the inner surface.</summary>
    private static void AssertRulingsCrossTheWall(Tube tube, CutChain chain)
    {
        Assert.Multiple(() =>
        {
            for (var k = 0; k < 64; k++)
            {
                var t = chain.Length * (k + 0.5) / 64;
                var ruling = chain.RulingAt(t);
                Assert.That(tube.Outer.SignedDistance(ruling.From), Is.EqualTo(0).Within(0.01), $"t = {t}");
                Assert.That(tube.Inner.SignedDistance(ruling.To), Is.EqualTo(0).Within(0.01), $"t = {t}");
            }
        });
    }

    [Test]
    public void Planar_window_gives_four_wall_faces_and_drops_the_caps_outside_and_in_the_bore()
    {
        var chain = ChainOf(BoxWindow(), out var cut);

        Assert.Multiple(() =>
        {
            Assert.That(cut.WallFaces, Has.Count.EqualTo(4));
            Assert.That(cut.WallFaces.Select(f => f.IsPlanar), Is.All.True);
            Assert.That(chain.IsClosed, Is.True);
            Assert.That(chain.Corners.Select(c => c.IsSharp), Is.All.True);
            for (var k = 0; k < 16; k++)
            {
                var t = chain.Length * (k + 0.5) / 16;
                var from = chain.RulingAt(t).From;
                var awayFromOpening = new TubeCam.Core.Geometry.Vector(from.X, 0, from.Z - 120);
                Assert.That(chain.NormalAt(t).Dot(awayFromOpening), Is.GreaterThan(0), $"normal into the Part at t = {t}");
            }
        });
        AssertRulingsCrossTheWall(cut.Tube, chain);
    }

    [Test]
    public void Cylindrical_slot_gives_planes_and_half_cylinders_with_tangent_corners()
    {
        var chain = ChainOf(Slot(), out var cut);

        Assert.Multiple(() =>
        {
            Assert.That(cut.WallFaces, Has.Count.EqualTo(4));
            Assert.That(cut.WallFaces.Count(f => f.IsPlanar), Is.EqualTo(2));
            Assert.That(chain.IsClosed, Is.True);
            Assert.That(chain.Corners.Select(c => c.IsSharp), Is.All.False);
        });
        AssertRulingsCrossTheWall(cut.Tube, chain);
    }

    [Test]
    public void Round_hole_is_one_closed_cylindrical_wall_face()
    {
        var chain = ChainOf(RoundHole(), out var cut);

        Assert.Multiple(() =>
        {
            Assert.That(cut.WallFaces, Has.Count.EqualTo(1));
            Assert.That(chain.IsClosed, Is.True);
            Assert.That(chain.Corners, Is.Empty);
            // Rulings of the cylinder run along its axis, world Y.
            Assert.That(Math.Abs(chain.RulingAt(3).Direction.Unitize().Y), Is.EqualTo(1).Within(1e-6));
        });
        AssertRulingsCrossTheWall(cut.Tube, chain);
    }

    [TestCase(false)]
    [TestCase(true)]
    public void Twisted_ruled_wall_face_is_detected_with_its_Rulings_across_the_wall(bool turned)
    {
        var body = TwistedWindow(3, turned);
        var chain = ChainOf(body, out var cut);

        var twisted = cut.WallFaces.Select((f, i) => (Face: f, Index: i)).Single(f => !f.Face.IsPlanar);
        var face = chain.Faces.Single(f => f.Index == twisted.Index);
        var rulings = Enumerable.Range(0, 9).Select(k => chain.RulingAt(face.Start + (face.End - face.Start) * (k + 0.5) / 9)).ToList();
        var lean = rulings.Select(r => r.Direction.Unitize().Z).ToList();
        var points = rulings.SelectMany(r => new[] { r.From, r.PointAt(0.5), r.To }).Select(RhinoConvert.ToRhino).ToList();
        Assert.Multiple(() =>
        {
            Assert.That(cut.WallFaces, Has.Count.EqualTo(4));
            Assert.That(chain.IsClosed, Is.True);
            foreach (var point in points)
                Assert.That(body.ClosestPoint(point).DistanceTo(point), Is.LessThan(0.01), "on the twisted face");
            // The Rulings lean one way at one end of the face and the other way at the other: twisted.
            Assert.That(lean.Max() - lean.Min(), Is.GreaterThan(0.1));
            Assert.That(Math.Sign(lean[0]), Is.Not.EqualTo(Math.Sign(lean[^1])));
        });
        AssertRulingsCrossTheWall(cut.Tube, chain);
    }

    [Test]
    public void Conical_hole_has_rulings_towards_the_apex()
    {
        var chain = ChainOf(ConicalHole(), out var cut);

        var ruling = chain.RulingAt(chain.Length / 3);
        var towardsApex = new TubeCam.Core.Geometry.Point(0, 5, 200) - ruling.From;
        Assert.That(ruling.Direction.AngleTo(towardsApex), Is.LessThan(1e-4));
        AssertRulingsCrossTheWall(cut.Tube, chain);
    }

    [Test]
    public void Saddle_notch_is_an_open_chain_ending_at_the_end_face()
    {
        var chain = ChainOf(SaddleNotch(), out var cut);

        Assert.Multiple(() =>
        {
            Assert.That(cut.WallFaces, Has.Count.EqualTo(1));
            Assert.That(chain.IsClosed, Is.False);
            Assert.That(chain.RulingAt(0).From.Z, Is.EqualTo(0).Within(0.01));
            Assert.That(chain.RulingAt(chain.Length).From.Z, Is.EqualTo(0).Within(0.01));
        });
        AssertRulingsCrossTheWall(cut.Tube, chain);
    }

    [Test]
    public void End_notch_is_an_open_chain_of_three_planar_faces()
    {
        var chain = ChainOf(EndNotch(), out var cut);

        Assert.Multiple(() =>
        {
            Assert.That(cut.WallFaces, Has.Count.EqualTo(3));
            Assert.That(chain.IsClosed, Is.False);
            Assert.That(chain.Corners, Has.Count.EqualTo(2));
        });
        AssertRulingsCrossTheWall(cut.Tube, chain);
    }

    [Test]
    public void One_cut_per_cut_body_in_input_order()
    {
        var result = CutDetection.Detect(DetectedTube(), [RoundHole(), BoxWindow()], Tol);

        Assert.Multiple(() =>
        {
            Assert.That(result.HasValue, Is.True, string.Join("; ", result.Diagnostics.Select(d => d.Message)));
            Assert.That(result.Value.Select(c => c.WallFaces.Count), Is.EqualTo(new[] { 1, 4 }));
        });
    }

    [Test]
    public void Open_cut_body_is_refused()
    {
        var open = BoxWindow();
        open.Faces.RemoveAt(0);

        AssertRefused([open], "Cut Body 0: The Cut Body is not a closed solid");
    }

    [Test]
    public void Cut_body_away_from_the_tube_is_refused()
    {
        AssertRefused([BoxWindow(), Box(100, 120, 0, 20, 50, 70)], "Cut Body 1: The Cut Body does not touch the Tube wall");
    }

    [Test]
    public void Blind_pocket_is_refused()
    {
        AssertRefused([Box(-5, 5, 22, 40, 100, 120)], "blind pocket");
    }

    [Test]
    public void Cross_hole_through_both_walls_is_refused_with_the_hint_to_split()
    {
        AssertRefused([Box(-5, 5, -40, 40, 100, 120)], "more than one separate region");
    }

    [Test]
    public void Overlapping_cut_bodies_are_refused_with_the_hint_to_union()
    {
        AssertRefused([BoxWindow(), Box(5, 20, 10, 40, 120, 160)], "Cut Body 0: The Cut Body touches or overlaps Cut Body 1");
    }

    [Test]
    public void Doubly_curved_wall_face_is_refused_with_its_index()
    {
        AssertRefused([Ball()], "Wall Face 0 is doubly curved");
    }

    [Test]
    public void Planar_faces_on_surfaces_much_larger_than_the_faces_are_detected()
    {
        var chain = ChainOf(TrimmedBoxWindow(), out var cut);

        Assert.Multiple(() =>
        {
            Assert.That(cut.WallFaces, Has.Count.EqualTo(4));
            Assert.That(chain.IsClosed, Is.True);
        });
    }

    [Test]
    public void A_chamfered_window_gives_stacked_Wall_Faces_with_Wall_Kinks_and_a_chain_per_band()
    {
        var result = CutDetection.Detect(DetectedTube(), [ChamferedWindow()], Tol);
        Assert.That(result.HasValue, Is.True, string.Join("; ", result.Diagnostics.Select(d => d.Message)));
        var cut = result.Value.Single();

        var lower = cut.WallKinks.Select(k => k.LowerFace).ToList();
        var upper = cut.WallKinks.Select(k => k.UpperFace).ToList();
        var lowerChain = cut.Chain(lower);
        var upperChain = cut.Chain(upper);
        Assert.Multiple(() =>
        {
            Assert.That(cut.WallFaces, Has.Count.EqualTo(8));
            Assert.That(cut.WallKinks, Has.Count.EqualTo(4));
            Assert.That(lower.Concat(upper).Distinct().Count(), Is.EqualTo(8));
            Assert.That(Enumerable.Range(0, 8).All(i => cut.IsOuterClear(i) && cut.IsInnerClear(i)), Is.True);
            Assert.That(cut.Chain().HasValue, Is.False, "stacked faces need a selection");
            Assert.That(lowerChain.HasValue && lowerChain.Value.IsClosed, Is.True, string.Join("; ", lowerChain.Diagnostics.Select(d => d.Message)));
            Assert.That(upperChain.HasValue && upperChain.Value.IsClosed, Is.True, string.Join("; ", upperChain.Diagnostics.Select(d => d.Message)));
            for (var k = 0; k < 32; k++)
            {
                var t = lowerChain.Value.Length * (k + 0.5) / 32;
                var ruling = lowerChain.Value.RulingAt(t);
                Assert.That(ruling.From.Y, Is.EqualTo(22.5).Within(0.01), $"lower chain starts at the kink, t = {t}");
                Assert.That(cut.Tube.Inner.SignedDistance(ruling.To), Is.EqualTo(0).Within(0.01), $"t = {t}");
                Assert.That(upperChain.Value.RulingAt(t).To.Y, Is.EqualTo(22.5).Within(0.01), $"upper chain ends at the kink, t = {t}");
            }
        });
    }

    [TestCase(-0.005, 0.005)]
    [TestCase(0.005, -0.005)]
    public void Faces_lying_on_the_Tube_surfaces_within_the_modelling_tolerance_are_not_Wall_Faces(double outerOffset, double innerOffset)
    {
        var chain = ChainOf(FlushBoxWindow(outerOffset, innerOffset), out var cut);

        Assert.Multiple(() =>
        {
            Assert.That(cut.WallFaces, Has.Count.EqualTo(4));
            Assert.That(cut.WallFaces.Select(f => f.IsPlanar), Is.All.True);
            Assert.That(cut.WallKinks, Is.Empty);
            Assert.That(chain.IsClosed, Is.True);
        });
        AssertRulingsCrossTheWall(cut.Tube, chain);
    }

    [Test]
    public void A_face_well_inside_the_wall_is_a_Wall_Face_and_leaves_a_blind_pocket()
    {
        AssertRefused([FlushBoxWindow(-0.05, 0)], "blind pocket");
    }

    private static void AssertRefused(Brep[] bodies, string reason)
    {
        var result = CutDetection.Detect(DetectedTube(), bodies, Tol);

        Assert.That(result.HasValue, Is.False, "detected the Cuts");
        Assert.That(result.Diagnostics.Select(d => d.Message), Has.Some.Contains(reason));
    }
}
