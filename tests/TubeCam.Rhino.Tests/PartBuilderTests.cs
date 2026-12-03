using Rhino.Geometry;
using Rhino.Testing.Fixtures;
using TubeCam.Core.Tubes;
using static TubeCam.Rhino.Tests.TubeBreps;
using CorePoint = TubeCam.Core.Geometry.Point;
using CoreVector = TubeCam.Core.Geometry.Vector;

namespace TubeCam.Rhino.Tests;

/// <summary>The Part of <see cref="CutBreps.Tube"/> minus a box window and a slot.</summary>
[RhinoTestFixture]
public class PartBuilderTests
{
    /// <summary>A window x −10..10, z 40..80 and the slot around z 124..176, both through the +Y wall.</summary>
    private static Brep[] Bodies() => [CutBreps.Box(-10, 10, 10, 40, 40, 80), CutBreps.Slot()];

    private static Tube DetectedTube() => TubeDetection.Detect(CutBreps.Tube(), Tol).Value;

    private static PartBuild Built()
    {
        var result = PartBuilder.Build(DetectedTube(), Bodies(), Tol);
        Assert.That(result.HasValue, Is.True, string.Join("; ", result.Diagnostics.Select(d => d.Message)));
        return result.Value;
    }

    /// <summary>Points on a grid around the window and the slot, none within 0.05 mm of a surface.</summary>
    private static IEnumerable<CorePoint> Probes()
    {
        static bool Near(double value, double surface) => Math.Abs(value - surface) < 0.05;
        for (var x = -13.0; x <= 13; x += 1.3)
            for (var y = 17.0; y <= 27; y += 0.7)
                for (var z = 35.0; z <= 180; z += 2.9)
                {
                    var p = new CorePoint(x + 0.013, y + 0.017, z + 0.011);
                    var r = Math.Sqrt(p.X * p.X + p.Y * p.Y);
                    var toArc = Math.Min(
                        Math.Sqrt(p.X * p.X + (p.Z - 130) * (p.Z - 130)),
                        Math.Sqrt(p.X * p.X + (p.Z - 170) * (p.Z - 170)));
                    if (Near(r, 20) || Near(r, 25) || Near(toArc, 6)) continue;
                    yield return p;
                }
    }

    [Test]
    public void The_Brep_boolean_gives_one_closed_mesh_and_no_warning()
    {
        var result = PartBuilder.Build(DetectedTube(), Bodies(), Tol);

        Assert.Multiple(() =>
        {
            Assert.That(result.HasValue, Is.True);
            Assert.That(result.Diagnostics, Is.Empty);
            Assert.That(result.Value.IsComposed, Is.False);
            Assert.That(result.Value.Mesh, Is.Not.Null);
            Assert.That(result.Value.Mesh!.IsClosed, Is.True);
        });
    }

    [TestCase(0, 22, 100, true, TestName = "Wall between the window and the slot is Part")]
    [TestCase(0, 22, 60, false, TestName = "Wall inside the window is not Part")]
    [TestCase(0, 22, 150, false, TestName = "Wall inside the slot is not Part")]
    [TestCase(0, -22, 60, true, TestName = "Opposite wall is Part")]
    [TestCase(0, 0, 60, false, TestName = "Bore is not Part")]
    public void The_meshed_Part_contains_the_wall_outside_the_Cut_Bodies(double x, double y, double z, bool expected)
    {
        Assert.That(Built().Part.Contains(new CorePoint(x, y, z)), Is.EqualTo(expected));
    }

    [Test]
    public void The_composed_Part_gives_the_same_inside_and_outside_answers_as_the_meshed_one()
    {
        var meshed = Built();
        var composed = PartBuilder.Compose(DetectedTube(), Bodies());

        var probes = Probes().ToList();
        var differing = probes.Where(p => meshed.Part.Contains(p) != composed.Part.Contains(p)).ToList();

        Assert.Multiple(() =>
        {
            Assert.That(composed.IsComposed, Is.True);
            Assert.That(probes.Count(meshed.Part.Contains), Is.GreaterThan(100));
            Assert.That(probes.Count(p => !meshed.Part.Contains(p)), Is.GreaterThan(100));
            Assert.That(differing, Is.Empty);
        });
    }

    [Test]
    public void The_composed_Part_gives_the_same_penetrations_as_the_meshed_one()
    {
        var meshed = Built().Part;
        var composed = PartBuilder.Compose(DetectedTube(), Bodies()).Part;
        // A tool along −Y through the window, close to its side x = −10, at several offsets.
        var down = new CoreVector(0, -1, 0);

        Assert.Multiple(() =>
        {
            foreach (var x in new[] { -8.5, -7.0, -6.9, -6.5, 0.0 })
            {
                var tip = new CorePoint(x, 19, 60);
                var a = meshed.Penetration(tip, down, 3, 20);
                var b = composed.Penetration(tip, down, 3, 20);
                Assert.That(b.Depth, Is.EqualTo(a.Depth).Within(0.012), $"x = {x}");
            }
        });
    }
}
