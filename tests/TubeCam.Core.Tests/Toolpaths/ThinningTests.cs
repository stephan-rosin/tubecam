using TubeCam.Core.Diagnostics;
using TubeCam.Core.Geometry;
using TubeCam.Core.Toolpaths;

namespace TubeCam.Core.Tests.Toolpaths;

public class ThinningTests
{
    private static readonly PointDensity Defaults = PointDensity.Create().Value;

    private static double Radians(double degrees) => degrees * Math.PI / 180;

    private static IReadOnlyList<ToolPose> Arc(double radius, double step, Func<double, Vector>? axis = null)
    {
        var count = (int)Math.Ceiling(Math.PI * radius / step);
        return Enumerable.Range(0, count + 1).Select(i =>
        {
            var a = Math.PI * i / count;
            return new ToolPose(new Point(radius * Math.Cos(a), radius * Math.Sin(a), 0), axis?.Invoke(a) ?? -Vector.ZAxis);
        }).ToList();
    }

    private static double DistanceToPath(Point p, IReadOnlyList<ToolPose> path) =>
        new Polyline(path.Select(q => q.Tip)).ClosestPoint(p).DistanceTo(p);

    private static IEnumerable<(ToolPose A, ToolPose B)> Neighbours(IReadOnlyList<ToolPose> poses) =>
        poses.Zip(poses.Skip(1));

    [Test]
    public void Defaults_are_the_spec_values()
    {
        Assert.Multiple(() =>
        {
            Assert.That(Defaults.ChordTolerance, Is.EqualTo(0.05));
            Assert.That(Defaults.MaxAngleStep, Is.EqualTo(Radians(2)).Within(1e-15));
            Assert.That(Defaults.MinPointSpacing, Is.EqualTo(1.0));
        });
    }

    [Test]
    public void First_and_last_pose_are_kept_and_a_straight_line_needs_nothing_between()
    {
        var line = Enumerable.Range(0, 501).Select(i => new ToolPose(new Point(0.1 * i, 0, 0), -Vector.ZAxis)).ToList();

        var thinned = Defaults.Thin(line);

        Assert.That(thinned, Is.EqualTo(new[] { line[0], line[^1] }));
    }

    [Test]
    public void Chord_deviation_stays_within_the_Chord_Tolerance()
    {
        var arc = Arc(20, 0.01);

        var thinned = Defaults.Thin(arc);

        Assert.Multiple(() =>
        {
            Assert.That(thinned.Count, Is.LessThan(arc.Count / 50));
            Assert.That(arc.Max(p => DistanceToPath(p.Tip, thinned)), Is.LessThanOrEqualTo(Defaults.ChordTolerance));
        });
    }

    [Test]
    public void Spacing_stays_at_least_Min_Point_Spacing_even_where_the_chord_would_need_closer_points()
    {
        // On a 1 mm radius a 1 mm chord deviates 0.13 mm, beyond the Chord Tolerance.
        var arc = Arc(1, 0.01);

        var thinned = Defaults.Thin(arc);

        Assert.That(Neighbours(thinned).Min(n => n.A.Tip.DistanceTo(n.B.Tip)), Is.GreaterThanOrEqualTo(Defaults.MinPointSpacing - 1e-9));
    }

    [TestCase(0.5)]
    [TestCase(1.3)]
    [TestCase(2.2)]
    [TestCase(2.9)]
    public void The_last_pose_keeps_Min_Point_Spacing_on_an_arc_too_tight_for_the_Chord_Tolerance(double angle)
    {
        // On a 3 mm radius a 1 mm chord deviates about 0.04 mm and a 1.5 mm chord 0.1 mm.
        var count = (int)Math.Ceiling(angle * 3 / 0.01);
        var arc = Enumerable.Range(0, count + 1)
            .Select(i => new ToolPose(new Point(3 * Math.Cos(angle * i / count), 3 * Math.Sin(angle * i / count), 0), -Vector.ZAxis))
            .ToList();

        var thinned = Defaults.Thin(arc);

        Assert.That(Neighbours(thinned).Min(n => n.A.Tip.DistanceTo(n.B.Tip)), Is.GreaterThanOrEqualTo(Defaults.MinPointSpacing - 1e-9));
    }

    [Test]
    public void Tool_axis_step_stays_within_Max_Angle_Step_and_forces_points_closer_than_Min_Point_Spacing()
    {
        // The axis turns 30° over 5 mm, so 2° steps lie 0.33 mm apart.
        var poses = Enumerable.Range(0, 501).Select(i =>
        {
            var x = 0.01 * i;
            return new ToolPose(new Point(x, 0, 0), new Vector(Math.Sin(Radians(6 * x)), 0, -Math.Cos(Radians(6 * x))));
        }).ToList();

        var thinned = Defaults.Thin(poses);

        Assert.Multiple(() =>
        {
            Assert.That(Neighbours(thinned).Max(n => n.A.Axis.AngleTo(n.B.Axis)), Is.LessThanOrEqualTo(Defaults.MaxAngleStep + 1e-12));
            Assert.That(Neighbours(thinned).Min(n => n.A.Tip.DistanceTo(n.B.Tip)), Is.LessThan(Defaults.MinPointSpacing));
            Assert.That(thinned.Count, Is.LessThan(30));
        });
    }

    [Test]
    public void An_axis_that_swings_out_and_back_between_two_poses_is_not_skipped()
    {
        var poses = Enumerable.Range(0, 201).Select(i =>
        {
            var x = 0.05 * i;
            var lean = Radians(10 * Math.Sin(Math.PI * x / 10));
            return new ToolPose(new Point(x, 0, 0), new Vector(Math.Sin(lean), 0, -Math.Cos(lean)));
        }).ToList();

        var thinned = Defaults.Thin(poses);

        Assert.That(
            poses.Max(p => thinned.Min(k => k.Axis.AngleTo(p.Axis))),
            Is.LessThanOrEqualTo(Defaults.MaxAngleStep));
    }

    [Test]
    public void Min_Point_Spacing_below_the_floor_is_raised_to_half_a_millimetre_with_a_warning()
    {
        var result = PointDensity.Create(minPointSpacing: 0.2);

        Assert.Multiple(() =>
        {
            Assert.That(result.Value.MinPointSpacing, Is.EqualTo(0.5));
            Assert.That(result.Diagnostics.Single().Severity, Is.EqualTo(Severity.Warning));
            Assert.That(result.Diagnostics.Single().Message, Does.Contain("Min Point Spacing").And.Contain("0.5"));
        });
    }

    [TestCase(0, 2, "Chord Tolerance")]
    [TestCase(0.05, 0, "Max Angle Step")]
    public void Non_positive_limits_are_refused(double chord, double angleDegrees, string input)
    {
        var result = PointDensity.Create(chord, Radians(angleDegrees));

        Assert.That(result.Diagnostics.Single(d => d.Severity == Severity.Error).Message, Does.Contain(input));
    }
}
