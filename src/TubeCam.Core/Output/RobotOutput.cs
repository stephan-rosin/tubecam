using TubeCam.Core.Diagnostics;
using TubeCam.Core.Geometry;
using TubeCam.Core.Toolpaths;

namespace TubeCam.Core.Output;

public enum RobotPreset
{
    KukaPrc,
    RobotComponents,
    Manual,
}

/// <summary>The axis of the output plane that points along the tool, into the material.</summary>
public enum ToolAxis
{
    X,
    Y,
    Z,
}

public enum SpeedUnit
{
    MillimetresPerMinute,
    MillimetresPerSecond,
    MetresPerMinute,
    MetresPerSecond,
}

/// <param name="Sign">+1 when the output tool axis points into the material, -1 when it points out of it.</param>
public sealed record RobotOutputSettings(ToolAxis Axis, int Sign, SpeedUnit SpeedUnit)
{
    /// <summary>Starting values of a preset; the caller may still change any of them with <c>with</c>.</summary>
    public static RobotOutputSettings For(RobotPreset preset) => preset switch
    {
        RobotPreset.KukaPrc => new(ToolAxis.X, 1, SpeedUnit.MetresPerSecond),
        RobotPreset.RobotComponents => new(ToolAxis.Z, 1, SpeedUnit.MillimetresPerSecond),
        _ => new(ToolAxis.Z, 1, SpeedUnit.MillimetresPerMinute),
    };
}

/// <summary>A run of consecutive Toolpath Planes with the same speed.</summary>
public readonly record struct SpeedRun(int Start, int Count);

public sealed record RobotOutput(
    IReadOnlyList<Plane> Planes,
    IReadOnlyList<MotionType> MotionTypes,
    IReadOnlyList<double> Feeds,
    IReadOnlyList<double> Speeds,
    IReadOnlyList<SpeedRun> Runs,
    double SpindleSpeed);

/// <summary>Converts a Toolpath into the planes, motion types, feeds and speeds a robot plugin takes.</summary>
public static class RobotOutputConversion
{
    public const int PlaneWarningThreshold = 10_000;

    public static Result<RobotOutput> Convert(Toolpath toolpath, RobotOutputSettings settings)
    {
        if (settings.Sign is not (1 or -1))
            return Result<RobotOutput>.Failure(Diagnostic.Error(
                $"Sign must be +1 or -1, but is {settings.Sign}."));
        if (toolpath.Gouges.Count > 0)
            return Result<RobotOutput>.Failure(Diagnostic.Error(
                $"The Toolpath has {toolpath.Gouges.Count} Gouge(s) (first at plane {toolpath.Gouges[0].PlaneIndex}); " +
                "no planes are output while a Gouge exists. Remove the Gouge from the Part, the Cut or the tool path."));

        var entries = toolpath.Entries;
        var planes = entries.Select(e => Reframe(e.Plane, settings)).ToArray();
        var feeds = entries.Select(e => e.FeedRate).ToArray();
        var divisor = SpeedDivisor(settings.SpeedUnit);
        var speeds = feeds.Select(f => f / divisor).ToArray();
        var output = new RobotOutput(
            planes, entries.Select(e => e.Motion).ToArray(), feeds, speeds, Runs(speeds), toolpath.SpindleSpeed);

        return entries.Count > PlaneWarningThreshold
            ? Result<RobotOutput>.Success(output, Diagnostic.Warning(
                $"The Toolpath has {entries.Count} planes, above {PlaneWarningThreshold}; the robot controller may " +
                "struggle to load such a program."))
            : Result<RobotOutput>.Success(output);
    }

    private static double SpeedDivisor(SpeedUnit unit) => unit switch
    {
        SpeedUnit.MillimetresPerMinute => 1,
        SpeedUnit.MillimetresPerSecond => 60,
        SpeedUnit.MetresPerMinute => 1000,
        _ => 60_000,
    };

    /// <summary>
    /// Puts the internal Z (into the material, times Sign) on the chosen output axis and spreads X and Y over the
    /// other two in cyclic order; with a negative sign a second axis is flipped so the frame stays right-handed.
    /// </summary>
    private static Plane Reframe(Plane plane, RobotOutputSettings settings)
    {
        var axes = new Vector[3];
        var index = (int)settings.Axis;
        axes[index] = plane.ZAxis;
        axes[(index + 1) % 3] = plane.XAxis;
        axes[(index + 2) % 3] = plane.YAxis;
        if (settings.Sign < 0)
        {
            axes[index] = -axes[index];
            axes[(index + 2) % 3] = -axes[(index + 2) % 3];
        }
        return new Plane(plane.Origin, axes[0], axes[1]);
    }

    private static List<SpeedRun> Runs(IReadOnlyList<double> speeds)
    {
        var runs = new List<SpeedRun>();
        var start = 0;
        for (var i = 1; i <= speeds.Count; i++)
        {
            if (i < speeds.Count && Math.Abs(speeds[i] - speeds[start]) <= 1e-9 * Math.Max(1, Math.Abs(speeds[start])))
                continue;
            runs.Add(new SpeedRun(start, i - start));
            start = i;
        }
        return runs;
    }
}
