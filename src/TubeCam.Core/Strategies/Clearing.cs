using TubeCam.Core.Cuts;
using TubeCam.Core.Diagnostics;
using TubeCam.Core.Geometry;
using TubeCam.Core.Linking;
using TubeCam.Core.Parts;
using TubeCam.Core.Toolpaths;

namespace TubeCam.Core.Strategies;

/// <summary>
/// Roughs out the whole Cut to chips in Layers normal to a fixed Tool Axis (3+2), only where the whole tool keeps
/// the Wall Allowance from the Part (Shadow Rule), in contour-parallel climb rings from the inside outward.
/// </summary>
public sealed record Clearing : IStrategy
{
    /// <summary>Largest distance between neighbouring Layers along the Tool Axis (millimetres).</summary>
    public required double MaxLayerStep { get; init; }

    /// <summary>
    /// The fixed tool axis, pointing into the material. Null takes the negative Wall Normal at the Cut centre.
    /// </summary>
    public Vector? ToolAxis { get; init; }

    /// <summary>Distance between neighbouring rings (millimetres). Null takes 40 % of the tool diameter.</summary>
    public double? Stepover { get; init; }

    /// <summary>Clearance (millimetres) the whole tool keeps from the Part.</summary>
    public double WallAllowance { get; init; } = 0.5;

    /// <summary>How far (millimetres) the last Layer reaches past the deepest inner surface in the region.</summary>
    public double Overrun { get; init; } = 1;

    public Result<Toolpath> Plan(Cut cut, OperationSettings settings)
    {
        var tool = settings.Tool;
        var stepover = Stepover ?? 0.4 * tool.Diameter;
        var errors = settings.Validate().ToList();
        if (!(MaxLayerStep > 0)) errors.Add(ToolpathErrors.NotPositive("Max Layer Step", MaxLayerStep));
        else if (MaxLayerStep > tool.FluteLength) errors.Add(ClearingErrors.LayerStepLongerThanFlute(MaxLayerStep, tool.FluteLength));
        if (!(stepover > 0)) errors.Add(ToolpathErrors.NotPositive("Stepover", stepover));
        else if (stepover > tool.Diameter) errors.Add(ClearingErrors.StepoverWiderThanTool(stepover, tool.Diameter));
        if (!(WallAllowance >= 0)) errors.Add(ClearingErrors.Negative("Wall Allowance", WallAllowance));
        if (!(Overrun >= 0)) errors.Add(ClearingErrors.Negative("Overrun", Overrun));
        if (errors.Count > 0) return Result<Toolpath>.Failure(errors);

        if (cut.Part is not { } part) return Result<Toolpath>.Failure(ToolpathErrors.NoPart);
        var chainResult = cut.Chain();
        if (!chainResult.HasValue) return Result<Toolpath>.Failure(chainResult.Diagnostics);
        var chain = chainResult.Value;

        var centre = CutCentre(cut, chain);
        var inward = -cut.Tube.WallNormal(centre);
        var axis = ToolAxis ?? inward;
        // A tangential axis would never enter the wall; demand a clear inward component.
        if (!(axis.Length > Tolerance.Zero) || axis.Unitize().Dot(inward) < 1e-6)
            return Result<Toolpath>.Failure(ClearingErrors.AxisNotIntoTube(centre));
        axis = axis.Unitize();

        var frame = Plane.FromNormal(centre, axis);
        var grid = ClearingGrid.Build(cut, chain, part, frame, tool.Radius, WallAllowance, Math.Min(0.25, tool.Radius / 4));
        var cells = Enumerable.Range(0, grid.Candidate.Length).Where(i => grid.Candidate[i]).ToList();

        // Positions where the allowed tool reaches Tube material set the Layers.
        var reaching = cells.Where(i => grid.Allowed[i] > grid.DiscTop[i]).ToList();
        if (reaching.Count == 0) return Result<Toolpath>.Failure(ClearingErrors.NotReachable(centre));
        var top = reaching.Min(i => grid.DiscTop[i]);
        var bottom = reaching.Max(i => Math.Min(grid.Allowed[i], grid.DiscBottom[i])) + Overrun;
        var layerCount = Math.Max(1, (int)Math.Ceiling((bottom - top) / MaxLayerStep - 1e-9));
        var layerStep = (bottom - top) / layerCount;

        // One orientation for the whole operation: the roll rule applied once at the Cut centre.
        var orientation = settings.PlaneBuilder.Build([new ToolPose(centre, axis)])[0];
        Plane PlaneAt((double U, double V) p, double depth) =>
            new(frame.PointAt(p.U, p.V, depth), orientation.XAxis, orientation.YAxis);

        var linker = new Linker(cut.Tube, settings);
        var entries = new List<ToolpathEntry>();
        ToolpathEntry Feed(Plane plane) => new(plane, MotionType.Feed, settings.FeedRate);
        (double U, double V) position = (0, 0);
        for (var k = 1; k <= layerCount; k++)
        {
            var depth = top + k * layerStep;
            var previous = depth - layerStep;
            var travel = cells.Where(i => grid.Allowed[i] >= depth && grid.DiscTop[i] < depth && grid.DiscBottom[i] > previous);
            var air = cells.Where(i => grid.Allowed[i] >= depth && grid.DiscTop[i] >= depth).ToList();
            var pieces = ClearingRings.Build(grid, travel, stepover, tool.Radius, settings.Density.ChordTolerance).ToList();
            while (pieces.Count > 0)
            {
                var from = position;
                var piece = pieces.MinBy(p => p.Rings[0].Min(v => Distance(v, from)))!;
                pieces.Remove(piece);
                for (var r = 0; r < piece.Rings.Count; r++)
                {
                    var ring = piece.Rings[r];
                    var entry = r == 0 ? AirEntry(grid, ring, air, depth) : null;
                    var start = entry?.Vertex ?? Nearest(ring, position);
                    var loop = ring.Skip(start).Concat(ring.Skip(1).Take(start)).ToList();
                    var poses = loop.Select(p => new ToolPose(frame.PointAt(p.U, p.V, depth), axis)).ToList();
                    var kept = settings.Density.Thin(poses);
                    var planes = kept.Select(p => new Plane(p.Tip, orientation.XAxis, orientation.YAxis)).ToList();

                    if (entry is { } e)
                    {
                        entries.AddRange(linker.Approach(PlaneAt(grid.At(e.Cell), depth)));
                        entries.Add(Feed(planes[0]));
                    }
                    else entries.AddRange(linker.Approach(planes[0]));
                    entries.AddRange(planes.Skip(1).Select(Feed));
                    entries.AddRange(linker.Retract(planes[^1]));
                    position = loop[^1];
                }
            }
        }
        if (entries.Count == 0) return Result<Toolpath>.Failure(ClearingErrors.NotReachable(centre));

        var gouges = GougeCheck.Find(entries.Select(e => e.Plane).ToList(), part, tool, settings.GougeTolerance);
        var diagnostics = chainResult.Diagnostics.ToList();
        if (gouges.Count > 0) diagnostics.Add(ToolpathErrors.Gouges(gouges));
        return Result<Toolpath>.Success(new Toolpath(entries, settings, [cut], gouges), diagnostics);
    }

    private static double Distance((double U, double V) a, (double U, double V) b) =>
        Math.Sqrt((a.U - b.U) * (a.U - b.U) + (a.V - b.V) * (a.V - b.V));

    /// <summary>The index of the ring vertex nearest to <paramref name="position"/>, the closing repeat excluded.</summary>
    private static int Nearest(IReadOnlyList<(double U, double V)> ring, (double U, double V) position) =>
        Enumerable.Range(0, ring.Count - 1).MinBy(i => Distance(ring[i], position));

    /// <summary>
    /// An air position on this Layer (no Tube material under the tool disc down to the Layer) from which the tool
    /// can feed straight to a vertex of <paramref name="ring"/> without leaving the positions the Shadow Rule
    /// allows on this Layer; the nearest such pair, or null.
    /// </summary>
    private static (int Cell, int Vertex)? AirEntry(
        ClearingGrid grid, IReadOnlyList<(double U, double V)> ring, IReadOnlyList<int> air, double depth)
    {
        if (air.Count == 0) return null;
        var options = air
            .Select(cell =>
            {
                var p = grid.At(cell);
                var vertex = Nearest(ring, p);
                return (Cell: cell, Vertex: vertex, Distance: Distance(p, ring[vertex]));
            })
            .OrderBy(o => o.Distance)
            .Take(32);
        foreach (var option in options)
            if (StaysAllowed(grid, grid.At(option.Cell), ring[option.Vertex], depth))
                return (option.Cell, option.Vertex);
        return null;
    }

    /// <summary>Whether every cell the straight move passes through is allowed at <paramref name="depth"/>.</summary>
    private static bool StaysAllowed(ClearingGrid grid, (double U, double V) from, (double U, double V) to, double depth)
    {
        var steps = Math.Max(1, (int)Math.Ceiling(Distance(from, to) / (grid.Spacing / 8)));
        for (var k = 0; k <= steps; k++)
        {
            var s = (double)k / steps;
            var cell = grid.CellOf(from.U + (to.U - from.U) * s, from.V + (to.V - from.V) * s);
            if (cell < 0 || !grid.Candidate[cell] || grid.Allowed[cell] < depth) return false;
        }
        return true;
    }

    /// <summary>
    /// The area centroid of the Cut's footprint on the outer surface, bounded by the chain's outer boundary (an open
    /// chain closed by the straight line between its ends), moved onto the outer surface.
    /// </summary>
    private static Point CutCentre(Cut cut, CutChain chain)
    {
        var points = chain.OuterBoundary.Points;
        var loop = chain.IsClosed ? points.Take(points.Count - 1).ToList() : points.ToList();
        var mean = new Vector(loop.Average(p => p.X), loop.Average(p => p.Y), loop.Average(p => p.Z));
        var m = Point.Origin + mean;
        var normal = cut.Tube.WallNormal(m);
        var sum = Vector.Zero;
        var weight = 0.0;
        for (var i = 0; i < loop.Count; i++)
        {
            var a = loop[i];
            var b = loop[(i + 1) % loop.Count];
            var area = (a - m).Cross(b - m).Dot(normal) / 2;
            sum += ((a - Point.Origin) + (b - Point.Origin) + mean) * (area / 3);
            weight += area;
        }
        var centroid = Math.Abs(weight) > 1e-12 ? Point.Origin + sum / weight : m;

        var tube = cut.Tube;
        var along = (centroid - tube.Frame.Origin).Dot(tube.Frame.XAxis);
        return tube.Outer.ClosestPoint(centroid) + tube.Frame.XAxis * along;
    }
}
