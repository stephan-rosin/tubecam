using TubeCam.Core.Cuts;
using TubeCam.Core.Diagnostics;
using TubeCam.Core.Geometry;
using TubeCam.Core.Linking;
using TubeCam.Core.Parts;
using TubeCam.Core.Toolpaths;

namespace TubeCam.Core.Strategies;

/// <summary>
/// Machines a chain of Wall Faces with the tool flank along each Ruling, the tool on the opening side offset by its
/// radius against the face normal into the Part.
/// </summary>
public sealed record SwarfContour : IStrategy
{
    /// <summary>Largest Depth Step along the Ruling (millimetres).</summary>
    public required double MaxDepthStep { get; init; }

    public MillingDirection MillingDirection { get; init; } = MillingDirection.Climb;

    /// <summary>
    /// Where a closed chain starts: the closest point on its outer boundary. Null starts in the middle of the longest
    /// Wall Face. Open chains ignore it.
    /// </summary>
    public Point? StartPoint { get; init; }

    public Result<Toolpath> Plan(Cut cut, OperationSettings settings)
    {
        var errors = settings.Validate().ToList();
        if (!(MaxDepthStep > 0)) errors.Insert(0, ToolpathErrors.NotPositive("Max Depth Step", MaxDepthStep));
        if (errors.Count > 0) return Result<Toolpath>.Failure(errors);

        if (cut.Part is not { } part) return Result<Toolpath>.Failure(ToolpathErrors.NoPart);

        var chainResult = cut.Chain();
        if (!chainResult.HasValue) return Result<Toolpath>.Failure(chainResult.Diagnostics);
        var chain = chainResult.Value;

        var stations = SwarfRoughing.Build(cut, chain, settings, MaxDepthStep, MillingDirection, StartPoint);
        var entries = new Linker(cut.Tube, settings).Segment(Entries(stations, settings));
        var gouges = GougeCheck.Find(entries.Select(e => e.Plane).ToList(), part, settings.Tool, settings.GougeTolerance);
        var diagnostics = chainResult.Diagnostics.ToList();
        diagnostics.AddRange(SwarfChecks.InnerCorners(new SwarfPlacement(chain, settings.Tool.Radius), settings.Tool));
        if (gouges.Count > 0) diagnostics.Add(ToolpathErrors.Gouges(gouges));
        return Result<Toolpath>.Success(new Toolpath(entries, settings, [cut], gouges), diagnostics);
    }

    /// <summary>
    /// Thins every run of stations with one motion type on its own, so the poses where the motion changes (a Ramp's
    /// start and end, a plunge's top and bottom) stay exactly, and builds the planes of all kept poses in one go to
    /// keep the roll continuous.
    /// </summary>
    private static List<ToolpathEntry> Entries(IReadOnlyList<Station> stations, OperationSettings settings)
    {
        var dense = new List<Station> { stations[0] };
        foreach (var station in stations.Skip(1))
            if (!station.Pose.Tip.IsEqualTo(dense[^1].Pose.Tip, 1e-9) || !station.Pose.Axis.IsEqualTo(dense[^1].Pose.Axis, 1e-12))
                dense.Add(station);

        var kept = new List<Station> { dense[0] };
        var runStart = 0;
        for (var i = 1; i < dense.Count; i++)
        {
            if (i < dense.Count - 1 && dense[i + 1].Motion == dense[i].Motion) continue;
            var run = dense.GetRange(runStart, i - runStart + 1).Select(s => s.Pose).ToList();
            kept.AddRange(settings.Density.Thin(run).Skip(1).Select(p => new Station(p, dense[i].Motion)));
            runStart = i;
        }

        var planes = settings.PlaneBuilder.Build(kept.Select(s => s.Pose).ToList());
        return kept.Zip(planes, (s, p) => new ToolpathEntry(p, s.Motion, settings.FeedRateFor(s.Motion))).ToList();
    }
}
