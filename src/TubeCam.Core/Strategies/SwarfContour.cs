using TubeCam.Core.Cuts;
using TubeCam.Core.Diagnostics;
using TubeCam.Core.Geometry;
using TubeCam.Core.Parts;
using TubeCam.Core.Toolpaths;

namespace TubeCam.Core.Strategies;

/// <summary>
/// Machines a chain of Wall Faces with the tool flank along each Ruling, the tool on the opening side offset by its
/// radius against the face normal into the Part.
/// </summary>
public sealed record SwarfContour : IStrategy
{
    /// <summary>Sampling step along the chain before thinning (millimetres).</summary>
    private const double SampleStep = 0.05;

    /// <summary>Distance before a face boundary at which the face's own last Ruling is sampled.</summary>
    private const double BoundaryOffset = 1e-7;

    /// <summary>Largest Depth Step along the Ruling (millimetres).</summary>
    public required double MaxDepthStep { get; init; }

    public Result<Toolpath> Plan(Cut cut, OperationSettings settings)
    {
        var errors = settings.Validate().ToList();
        if (!(MaxDepthStep > 0)) errors.Insert(0, ToolpathErrors.NotPositive("Max Depth Step", MaxDepthStep));
        if (errors.Count > 0) return Result<Toolpath>.Failure(errors);

        if (cut.Part is not { } part) return Result<Toolpath>.Failure(ToolpathErrors.NoPart);

        var chainResult = cut.Chain();
        if (!chainResult.HasValue) return Result<Toolpath>.Failure(chainResult.Diagnostics);
        var chain = chainResult.Value;

        // Climb milling with an M3 spindle travels against the chain orientation.
        var poses = Parameters(chain).Reverse().Select(t => FullDepthPose(chain, t, settings.Tool.Radius)).ToList();
        if (chain.IsClosed) poses.Add(poses[0]);
        var planes = settings.PlaneBuilder.Build(settings.Density.Thin(poses));
        var entries = planes.Select(p => new ToolpathEntry(p, MotionType.Feed, settings.FeedRate));
        var gouges = GougeCheck.Find(planes, part, settings.Tool, settings.GougeTolerance);
        var diagnostics = chainResult.Diagnostics.ToList();
        if (gouges.Count > 0) diagnostics.Add(ToolpathErrors.Gouges(gouges));
        return Result<Toolpath>.Success(new Toolpath(entries, settings, [cut], gouges), diagnostics);
    }

    /// <summary>
    /// The flank along the Ruling at <paramref name="t"/>: each end of the Ruling offset by the radius along its own
    /// face normal, the tip at the inner end.
    /// </summary>
    private static ToolPose FullDepthPose(CutChain chain, double t, double radius)
    {
        var ruling = chain.RulingAt(t);
        var top = ruling.From - chain.NormalAt(t, 0) * radius;
        var tip = ruling.To - chain.NormalAt(t, 1) * radius;
        return new ToolPose(tip, (tip - top).Unitize());
    }

    /// <summary>
    /// Chain parameters from 0 to the end, densely and at both sides of every face boundary, so a Corner is
    /// sampled at the last Ruling of the face before it and the first of the face after it. A closed chain stops
    /// just before its end, which is its start again.
    /// </summary>
    private static IEnumerable<double> Parameters(CutChain chain)
    {
        var count = (int)Math.Ceiling(chain.Length / SampleStep);
        var last = chain.IsClosed ? count - 1 : count;
        var parameters = Enumerable.Range(0, last + 1).Select(k => chain.Length * k / count).ToList();
        foreach (var face in chain.Faces)
        {
            parameters.Add(face.Start);
            if (face.End - face.Start > 2 * BoundaryOffset) parameters.Add(face.End - BoundaryOffset);
        }
        return parameters.Order().Distinct();
    }
}
