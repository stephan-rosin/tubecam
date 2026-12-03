using TubeCam.Core.Diagnostics;
using TubeCam.Core.Geometry;

namespace TubeCam.Core.Toolpaths;

/// <summary>
/// How densely Toolpath Planes are placed, and the thinning of densely sampled tool poses to that density.
/// </summary>
public sealed record PointDensity
{
    /// <summary>Min Point Spacing is never below this (millimetres).</summary>
    public const double SpacingFloor = 0.5;

    private PointDensity(double chordTolerance, double maxAngleStep, double minPointSpacing)
    {
        ChordTolerance = chordTolerance;
        MaxAngleStep = maxAngleStep;
        MinPointSpacing = minPointSpacing;
    }

    /// <summary>Chord Tolerance 0.05 mm, Max Angle Step 2°, Min Point Spacing 1.0 mm.</summary>
    public static PointDensity Default { get; } = Create().Value;

    /// <summary>Largest deviation of the tip path from the straight move between kept poses (millimetres).</summary>
    public double ChordTolerance { get; }

    /// <summary>Largest tool-axis change between neighbouring kept poses (radians).</summary>
    public double MaxAngleStep { get; }

    /// <summary>Smallest tip distance between neighbouring kept poses unless the axis step forces one (millimetres).</summary>
    public double MinPointSpacing { get; }

    /// <param name="maxAngleStep">Radians; defaults to 2°.</param>
    public static Result<PointDensity> Create(
        double chordTolerance = 0.05, double maxAngleStep = 2 * Math.PI / 180, double minPointSpacing = 1.0)
    {
        var diagnostics = new List<Diagnostic>();
        if (!(chordTolerance > 0)) diagnostics.Add(ToolpathErrors.NotPositive("Chord Tolerance", chordTolerance));
        if (!(maxAngleStep > 0)) diagnostics.Add(ToolpathErrors.NotPositive("Max Angle Step", maxAngleStep * 180 / Math.PI));
        if (diagnostics.Count > 0) return Result<PointDensity>.Failure(diagnostics);
        if (!(minPointSpacing >= SpacingFloor))
        {
            diagnostics.Add(ToolpathErrors.MinPointSpacingRaised(minPointSpacing));
            minPointSpacing = SpacingFloor;
        }
        return Result<PointDensity>.Success(new PointDensity(chordTolerance, maxAngleStep, minPointSpacing), diagnostics);
    }

    /// <summary>
    /// Keeps the first and last pose and, greedily, as few poses between as the limits allow. A pose closer than
    /// Min Point Spacing to the last kept one is dropped unless the axis step forces it; Min Point Spacing wins over
    /// Chord Tolerance where a curve is too tight for both.
    /// </summary>
    public IReadOnlyList<ToolPose> Thin(IReadOnlyList<ToolPose> poses) => ThinIndices(poses).Select(i => poses[i]).ToArray();

    /// <summary>The indices of the poses <see cref="Thin"/> keeps, in order.</summary>
    public IReadOnlyList<int> ThinIndices(IReadOnlyList<ToolPose> poses)
    {
        if (poses.Count <= 2) return Enumerable.Range(0, poses.Count).ToArray();
        var kept = new List<int> { 0 };
        var a = 0;
        while (a < poses.Count - 1)
        {
            a = NextKept(poses, a);
            kept.Add(a);
        }

        if (kept.Count > 2 && poses[kept[^2]].Tip.DistanceTo(poses[kept[^1]].Tip) < MinPointSpacing)
            MovePenultimate(poses, kept);
        return kept;
    }

    /// <summary>
    /// The last pose must stay, so a kept pose too close before it is dropped, or moved back to where both
    /// neighbouring moves keep all limits. Where neither works, Min Point Spacing wins over Chord Tolerance unless the
    /// axis step forbids dropping it.
    /// </summary>
    private void MovePenultimate(IReadOnlyList<ToolPose> poses, List<int> kept)
    {
        var (before, last) = (kept[^3], kept[^1]);
        if (Fits(poses, before, last))
        {
            kept.RemoveAt(kept.Count - 2);
            return;
        }
        for (var b = kept[^2] - 1; b > before; b--)
        {
            if (poses[b].Tip.DistanceTo(poses[last].Tip) < MinPointSpacing) continue;
            if (poses[before].Tip.DistanceTo(poses[b].Tip) < MinPointSpacing) break;
            if (Fits(poses, before, b) && Fits(poses, b, last))
            {
                kept[^2] = b;
                return;
            }
        }
        if (AxisWithinStep(poses, before, last)) kept.RemoveAt(kept.Count - 2);
    }

    private bool Fits(IReadOnlyList<ToolPose> poses, int a, int b) =>
        AxisWithinStep(poses, a, b) && ChordWithinTolerance(poses, a, b);

    private int NextKept(IReadOnlyList<ToolPose> poses, int a)
    {
        var start = poses[a];
        for (var b = a + 1; b < poses.Count; b++)
        {
            if (start.Axis.AngleTo(poses[b].Axis) > MaxAngleStep)
                return b == a + 1 ? b : b - 1;
            var distance = start.Tip.DistanceTo(poses[b].Tip);
            if (distance >= MinPointSpacing && !ChordWithinTolerance(poses, a, b))
                return b == a + 1 || start.Tip.DistanceTo(poses[b - 1].Tip) < MinPointSpacing ? b : b - 1;
        }
        return poses.Count - 1;
    }

    private bool ChordWithinTolerance(IReadOnlyList<ToolPose> poses, int a, int b)
    {
        var chord = new Line(poses[a].Tip, poses[b].Tip);
        for (var i = a + 1; i < b; i++)
            if (chord.DistanceTo(poses[i].Tip) > ChordTolerance) return false;
        return true;
    }

    private bool AxisWithinStep(IReadOnlyList<ToolPose> poses, int a, int b)
    {
        for (var i = a + 1; i <= b; i++)
            if (poses[a].Axis.AngleTo(poses[i].Axis) > MaxAngleStep) return false;
        return true;
    }
}
