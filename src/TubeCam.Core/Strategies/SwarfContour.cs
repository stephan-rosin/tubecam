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

    /// <summary>Whether a Finishing Pass cuts the full depth plus Overrun after the roughing Passes.</summary>
    public bool FinishingPass { get; init; } = true;

    /// <summary>
    /// Material left on the Wall Faces by the roughing Passes (millimetres); ignored (0) without a Finishing Pass.
    /// </summary>
    public double WallAllowance { get; init; } = 0.2;

    /// <summary>How far the tip passes the inner boundary along the extended Ruling on the last Pass (millimetres).</summary>
    public double Overrun { get; init; } = 1;

    /// <summary>
    /// The Wall Faces to machine, by index: a chain of side-by-side faces, open or closed, in any order. Null or
    /// empty machines all Wall Faces, which a Cut with stacked Wall Faces refuses.
    /// </summary>
    public IReadOnlyList<int>? WallFaceIndices { get; init; }

    /// <summary>Feed rate of the Finishing Pass with its Lead In/Out and overlap (mm/min); null means the Feed Rate.</summary>
    public double? FinishingFeedRate { get; init; }

    /// <summary>How many Tabs are spaced evenly along the outer boundary; ignored when Tab Positions are given.</summary>
    public int TabCount { get; init; }

    /// <summary>Tabs at the closest points of the outer boundary; when not empty they override Tab Count.</summary>
    public IReadOnlyList<Point> TabPositions { get; init; } = [];

    /// <summary>Length of tip path over which a Tab keeps its full Tab Height (millimetres).</summary>
    public double TabWidth { get; init; } = 5;

    /// <summary>Material a Tab leaves above the inner boundary, along the Ruling (millimetres).</summary>
    public double TabHeight { get; init; } = 1;

    /// <summary>Largest deviation of the tool flank from a twisted Wall Face without a warning (millimetres).</summary>
    public double SwarfTolerance { get; init; } = 0.02;

    /// <summary>How far the Gouge Tolerance should exceed the Swarf Tolerance, so intended contact is no Gouge (millimetres).</summary>
    public const double MinGougeMargin = 0.01;

    public Result<Toolpath> Plan(Cut cut, OperationSettings settings)
    {
        var errors = settings.Validate().ToList();
        if (!(MaxDepthStep > 0)) errors.Insert(0, ToolpathErrors.NotPositive("Max Depth Step", MaxDepthStep));
        if (!(WallAllowance >= 0)) errors.Add(ToolpathErrors.Negative("Wall Allowance", WallAllowance));
        if (!(Overrun >= 0)) errors.Add(ToolpathErrors.Negative("Overrun", Overrun));
        if (FinishingFeedRate is { } finishingFeed && !(finishingFeed > 0))
            errors.Add(ToolpathErrors.NotPositive("Finishing Feed Rate", finishingFeed));
        if (TabCount < 0) errors.Add(ToolpathErrors.Negative("Tab Count", TabCount));
        if (!(TabWidth > 0)) errors.Add(ToolpathErrors.NotPositive("Tab Width", TabWidth));
        if (!(TabHeight > 0)) errors.Add(ToolpathErrors.NotPositive("Tab Height", TabHeight));
        if (!(SwarfTolerance > 0)) errors.Add(ToolpathErrors.NotPositive("Swarf Tolerance", SwarfTolerance));
        if (errors.Count > 0) return Result<Toolpath>.Failure(errors);

        if (cut.Part is not { } part) return Result<Toolpath>.Failure(ToolpathErrors.NoPart);

        var chainResult = cut.Chain(WallFaceIndices ?? []);
        if (!chainResult.HasValue) return Result<Toolpath>.Failure(chainResult.Diagnostics);
        var chain = chainResult.Value;

        var required = SwarfPasses.LongestRuling(chain) + Overrun;
        if (FinishingPass && settings.Tool.FluteLength < required - 1e-9)
            return Result<Toolpath>.Failure(ToolpathErrors.FluteTooShortForFinishing(settings.Tool.FluteLength, required));

        var placement = new SwarfPlacement(chain, settings.Tool.Radius, settings.Density);
        if (SwarfChecks.NarrowOpening(chain, placement, settings.Tool) is { } narrow)
            return Result<Toolpath>.Failure(narrow);

        var tabs = SwarfTabs.Place(chain, cut.Tube, settings, this);
        if (!tabs.HasValue) return Result<Toolpath>.Failure(tabs.Diagnostics);

        var stations = SwarfPasses.Build(cut, chain, settings, this, tabs.Value);
        var entries = new Linker(cut.Tube, settings).Segment(Entries(stations, settings, FinishingFeedRate ?? settings.FeedRate));
        var gouges = GougeCheck.Find(entries.Select(e => e.Plane).ToList(), part, settings.Tool, settings.GougeTolerance);
        var diagnostics = chainResult.Diagnostics.Concat(tabs.Diagnostics).ToList();
        if (settings.GougeTolerance < SwarfTolerance + MinGougeMargin - 1e-12)
            diagnostics.Add(SwarfContourErrors.GougeToleranceBelowSwarfTolerance(settings.GougeTolerance, SwarfTolerance));
        diagnostics.AddRange(SwarfChecks.InnerCorners(placement, settings.Tool));
        if (SwarfChecks.FlankDeviation(chain, placement, settings.Tool.Radius, SwarfTolerance) is { } deviation)
            diagnostics.Add(deviation);
        if (gouges.Count > 0) diagnostics.Add(ToolpathErrors.Gouges(gouges));
        return Result<Toolpath>.Success(new Toolpath(entries, settings, [cut], gouges), diagnostics);
    }

    /// <summary>
    /// Thins every run of stations with one motion type and phase on its own, so the poses where they change (a
    /// Ramp's start and end, a plunge's top and bottom, the ends of a Lead In or Out) stay exactly, and builds the
    /// planes of all kept poses in one go to keep the roll continuous.
    /// </summary>
    private static List<ToolpathEntry> Entries(IReadOnlyList<Station> stations, OperationSettings settings, double finishingFeedRate)
    {
        var dense = new List<Station> { stations[0] };
        foreach (var station in stations.Skip(1))
            if (!station.Pose.Tip.IsEqualTo(dense[^1].Pose.Tip, 1e-9) || !station.Pose.Axis.IsEqualTo(dense[^1].Pose.Axis, 1e-12))
                dense.Add(station);

        var kept = new List<Station> { dense[0] };
        var runStart = 0;
        for (var i = 1; i < dense.Count; i++)
        {
            if (i < dense.Count - 1 && dense[i + 1].Motion == dense[i].Motion && dense[i + 1].Phase == dense[i].Phase) continue;
            var run = dense.GetRange(runStart, i - runStart + 1).Select(s => s.Pose).ToList();
            kept.AddRange(settings.Density.Thin(run).Skip(1).Select(p => dense[i] with { Pose = p }));
            runStart = i;
        }

        var planes = settings.PlaneBuilder.Build(kept.Select(s => s.Pose).ToList());
        return kept.Zip(planes, (s, p) => new ToolpathEntry(p, s.Motion, FeedRate(s))).ToList();

        double FeedRate(Station s) =>
            s.Phase != Phase.Roughing && s.Motion == MotionType.Feed ? finishingFeedRate : settings.FeedRateFor(s.Motion);
    }
}
