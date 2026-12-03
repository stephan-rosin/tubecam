using TubeCam.Core.Geometry;
using TubeCam.Core.Output;
using TubeCam.Core.Toolpaths;

namespace TubeCam.Core.Tests.Output;

public class RobotOutputTests
{
    private static readonly Plane Internal = new(new Point(10, 20, 30), new Vector(1, 0, 0), new Vector(0, 1, 0));

    private static OperationSettings Settings() => new()
    {
        Tool = Tool.Create(6, 20).Value,
        SpindleSpeed = 18000,
        FeedRate = 1200,
        RobotPosition = new Point(250, -1500, 600),
    };

    private static Toolpath PathOf(IEnumerable<ToolpathEntry> entries, IEnumerable<Gouge>? gouges = null) =>
        new(entries, Settings(), [], gouges);

    private static ToolpathEntry Entry(Plane plane, MotionType motion = MotionType.Feed, double feed = 1200) =>
        new(plane, motion, feed);

    private static RobotOutput Convert(Toolpath toolpath, RobotOutputSettings settings) =>
        RobotOutputConversion.Convert(toolpath, settings).Value;

    /// <summary>A tilted plane so that a wrong axis assignment cannot pass by symmetry.</summary>
    private static Plane Tilted()
    {
        var z = new Vector(1, 2, 3).Unitize();
        var x = z.Perpendicular();
        return new Plane(new Point(1, 2, 3), x, z.Cross(x));
    }

    [Test]
    public void Kuka_preset_outputs_the_internal_Z_as_output_X_and_keeps_the_origin()
    {
        var plane = Tilted();

        var output = Convert(PathOf([Entry(plane)]), RobotOutputSettings.For(RobotPreset.KukaPrc));

        var result = output.Planes[0];
        Assert.Multiple(() =>
        {
            Assert.That(result.XAxis.IsEqualTo(plane.ZAxis, 1e-12), Is.True);
            Assert.That(result.Origin, Is.EqualTo(plane.Origin));
            Assert.That(result.ZAxis.Cross(result.XAxis).IsEqualTo(result.YAxis, 1e-12), Is.True);
        });
    }

    [Test]
    public void Robot_Components_preset_outputs_the_internal_plane()
    {
        var plane = Tilted();

        var result = Convert(PathOf([Entry(plane)]), RobotOutputSettings.For(RobotPreset.RobotComponents)).Planes[0];

        Assert.Multiple(() =>
        {
            Assert.That(result.Origin, Is.EqualTo(plane.Origin));
            Assert.That(result.XAxis.IsEqualTo(plane.XAxis, 1e-12), Is.True);
            Assert.That(result.YAxis.IsEqualTo(plane.YAxis, 1e-12), Is.True);
            Assert.That(result.ZAxis.IsEqualTo(plane.ZAxis, 1e-12), Is.True);
        });
    }

    [TestCase(ToolAxis.X, 1)]
    [TestCase(ToolAxis.X, -1)]
    [TestCase(ToolAxis.Y, 1)]
    [TestCase(ToolAxis.Y, -1)]
    [TestCase(ToolAxis.Z, 1)]
    [TestCase(ToolAxis.Z, -1)]
    public void Manual_honours_any_axis_and_sign_with_a_right_handed_frame(ToolAxis axis, int sign)
    {
        var plane = Tilted();
        var settings = new RobotOutputSettings(axis, sign, SpeedUnit.MillimetresPerMinute);

        var result = Convert(PathOf([Entry(plane)]), settings).Planes[0];

        var toolAxis = axis switch { ToolAxis.X => result.XAxis, ToolAxis.Y => result.YAxis, _ => result.ZAxis };
        Assert.Multiple(() =>
        {
            Assert.That(toolAxis.IsEqualTo(plane.ZAxis * sign, 1e-12), Is.True);
            Assert.That(result.Origin, Is.EqualTo(plane.Origin));
            Assert.That(result.XAxis.Cross(result.YAxis).IsEqualTo(result.ZAxis, 1e-12), Is.True);
        });
    }

    [TestCase(SpeedUnit.MillimetresPerMinute, 1200.0)]
    [TestCase(SpeedUnit.MillimetresPerSecond, 20.0)]
    [TestCase(SpeedUnit.MetresPerMinute, 1.2)]
    [TestCase(SpeedUnit.MetresPerSecond, 0.02)]
    public void Speeds_are_the_feed_converted_to_the_Speed_Unit_while_Feeds_stay_in_mm_per_min(SpeedUnit unit, double expected)
    {
        var settings = new RobotOutputSettings(ToolAxis.Z, 1, unit);

        var output = Convert(PathOf([Entry(Internal)]), settings);

        Assert.Multiple(() =>
        {
            Assert.That(output.Speeds[0], Is.EqualTo(expected).Within(1e-12));
            Assert.That(output.Feeds[0], Is.EqualTo(1200));
        });
    }

    [Test]
    public void Presets_set_starting_speed_units_that_can_be_overridden()
    {
        Assert.Multiple(() =>
        {
            Assert.That(RobotOutputSettings.For(RobotPreset.KukaPrc),
                Is.EqualTo(new RobotOutputSettings(ToolAxis.X, 1, SpeedUnit.MetresPerSecond)));
            Assert.That(RobotOutputSettings.For(RobotPreset.RobotComponents),
                Is.EqualTo(new RobotOutputSettings(ToolAxis.Z, 1, SpeedUnit.MillimetresPerSecond)));
            Assert.That(RobotOutputSettings.For(RobotPreset.Manual).SpeedUnit, Is.EqualTo(SpeedUnit.MillimetresPerMinute));
            Assert.That(RobotOutputSettings.For(RobotPreset.KukaPrc) with { SpeedUnit = SpeedUnit.MillimetresPerSecond },
                Is.EqualTo(new RobotOutputSettings(ToolAxis.X, 1, SpeedUnit.MillimetresPerSecond)));
        });
    }

    [Test]
    public void Flat_lists_are_parallel_and_the_Spindle_Speed_is_the_Toolpaths()
    {
        var entries = new[]
        {
            Entry(Internal, MotionType.Rapid, 5000),
            Entry(Internal, MotionType.Plunge, 600),
            Entry(Internal, MotionType.Feed, 1200),
        };

        var output = Convert(PathOf(entries), RobotOutputSettings.For(RobotPreset.Manual));

        Assert.Multiple(() =>
        {
            Assert.That(output.MotionTypes, Is.EqualTo(new[] { MotionType.Rapid, MotionType.Plunge, MotionType.Feed }));
            Assert.That(output.Feeds, Is.EqualTo(new[] { 5000.0, 600.0, 1200.0 }));
            Assert.That(output.Speeds, Is.EqualTo(new[] { 5000.0, 600.0, 1200.0 }));
            Assert.That(output.Planes, Has.Count.EqualTo(3));
            Assert.That(output.SpindleSpeed, Is.EqualTo(18000));
        });
    }

    [Test]
    public void Runs_split_exactly_where_the_speed_changes()
    {
        double[] feeds = [5000, 5000, 600, 1200, 1200, 1200, 600, 600];
        var entries = feeds.Select(f => Entry(Internal, MotionType.Feed, f)).ToArray();

        var output = Convert(PathOf(entries), RobotOutputSettings.For(RobotPreset.Manual));

        Assert.That(output.Runs.Select(r => (r.Start, r.Count)),
            Is.EqualTo(new[] { (0, 2), (2, 1), (3, 3), (6, 2) }));
    }

    [Test]
    public void Equal_speed_after_unit_conversion_but_different_motion_types_stay_in_one_run()
    {
        var entries = new[]
        {
            Entry(Internal, MotionType.Rapid, 1200),
            Entry(Internal, MotionType.Feed, 1200),
        };

        var output = Convert(PathOf(entries), RobotOutputSettings.For(RobotPreset.Manual));

        Assert.That(output.Runs, Has.Count.EqualTo(1));
    }

    [Test]
    public void An_empty_Toolpath_has_no_runs()
    {
        var output = Convert(PathOf([]), RobotOutputSettings.For(RobotPreset.Manual));

        Assert.That(output.Runs, Is.Empty);
    }

    [Test]
    public void A_Toolpath_with_a_Gouge_is_refused_with_an_error_and_no_planes()
    {
        var path = PathOf([Entry(Internal), Entry(Internal)], [new Gouge(1, 0.2, new Point(1, 2, 3))]);

        var result = RobotOutputConversion.Convert(path, RobotOutputSettings.For(RobotPreset.KukaPrc));

        Assert.Multiple(() =>
        {
            Assert.That(result.HasValue, Is.False);
            Assert.That(result.HasErrors, Is.True);
            Assert.That(result.Diagnostics.Single().Message, Does.Contain("Gouge"));
        });
    }

    [Test]
    public void More_than_10000_planes_give_a_warning_but_keep_the_output()
    {
        var entries = Enumerable.Repeat(Entry(Internal), RobotOutputConversion.PlaneWarningThreshold + 1).ToArray();

        var result = RobotOutputConversion.Convert(PathOf(entries), RobotOutputSettings.For(RobotPreset.KukaPrc));

        Assert.Multiple(() =>
        {
            Assert.That(result.HasValue, Is.True);
            Assert.That(result.Diagnostics.Single().Severity, Is.EqualTo(TubeCam.Core.Diagnostics.Severity.Warning));
            Assert.That(result.Value.Planes, Has.Count.EqualTo(10001));
        });
    }

    [Test]
    public void Exactly_10000_planes_give_no_warning()
    {
        var entries = Enumerable.Repeat(Entry(Internal), 10000).ToArray();

        var result = RobotOutputConversion.Convert(PathOf(entries), RobotOutputSettings.For(RobotPreset.KukaPrc));

        Assert.That(result.Diagnostics, Is.Empty);
    }

    [Test]
    public void A_sign_other_than_plus_or_minus_one_is_an_error()
    {
        var result = RobotOutputConversion.Convert(PathOf([Entry(Internal)]),
            new RobotOutputSettings(ToolAxis.Z, 0, SpeedUnit.MillimetresPerMinute));

        Assert.That(result.HasValue, Is.False);
    }
}
