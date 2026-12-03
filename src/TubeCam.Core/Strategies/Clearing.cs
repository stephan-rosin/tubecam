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

        var linker = new Linker(cut.Tube, settings);
        var cleared = new ClearedMap(grid, tool.Radius);
        var moves = new ClearingMoves(grid, cleared, linker, settings, orientation);
        var diagnostics = chainResult.Diagnostics.ToList();
        Diagnostic? stopped = null;
        var helixCentres = new List<(double U, double V)>();
        for (var k = 1; k <= layerCount && stopped is null; k++)
        {
            var depth = top + k * layerStep;
            var previous = depth - layerStep;
            var travel = cells.Where(i => grid.Allowed[i] >= depth && grid.DiscTop[i] < depth && grid.DiscBottom[i] > previous);
            // Air: no material left under the tool disc down to the Layer, never there or cleared through by this operation.
            var air = cells.Where(i => grid.Allowed[i] >= depth && cleared.DiscFree(grid.At(i), grid.At(i), depth)).ToList();
            var layer = new Layer(grid, air, depth, previous, tool, settings, helixCentres);
            var planned = ClearingRings.Build(grid, travel, stepover, tool.Radius, settings.Density.ChordTolerance)
                .Select(piece => piece.Rings.Where(r => !IsDegenerate(r, grid.Spacing)).ToList())
                .Where(rings => rings.Count > 0)
                .Select(rings => (Rings: rings, Entry: Entry(layer, rings[0], moves.Position)))
                .ToList();
            if (planned.FirstOrDefault(p => p.Entry is null) is { Rings: { } stuck })
            {
                stopped = ClearingErrors.NoEntry(k, grid.ToWorld(stuck[0][0].U, stuck[0][0].V, depth));
                break;
            }

            while (planned.Count > 0)
            {
                var from = moves.Position;
                var next = planned.MinBy(p => Distance(p.Entry!.Start, from));
                planned.Remove(next);
                var entry = next.Entry!;
                if (Math.Abs(entry.StartDepth - moves.Depth) < 1e-9 && moves.CanStayDown(entry.Start)) moves.Feed([entry.Start]);
                else moves.PlungeTo(entry.Start, entry.StartDepth);
                moves.Move(entry.Descent, MotionType.Plunge);
                moves.Feed(entry.FeedIn);
                for (var r = 0; r < next.Rings.Count; r++)
                {
                    var ring = next.Rings[r];
                    var ringStart = r == 0 ? ring[entry.RingStart] : ClosestOnRing(ring, moves.Position);
                    var loop = Thinned(LoopFrom(ring, ringStart), grid, axis, depth, settings.Density);
                    if (r > 0)
                    {
                        if (moves.CanStayDown(loop[0])) moves.Feed(Distance(loop[0], moves.Position) > 1e-9 ? [loop[0]] : []);
                        else moves.PlungeTo(loop[0], depth);
                    }
                    moves.Feed(loop.Skip(1).ToList());
                }
            }
        }
        moves.RetractToSurface();

        var entries = moves.Entries;
        if (entries.Count == 0)
            return Result<Toolpath>.Failure(stopped is { } s ? Diagnostic.Error(s.Message, s.Location) : ClearingErrors.NotReachable(centre));
        if (stopped is { } warning) diagnostics.Add(warning);

        var gouges = GougeCheck.Find(entries.Select(e => e.Plane).ToList(), part, tool, settings.GougeTolerance);
        if (gouges.Count > 0) diagnostics.Add(ToolpathErrors.Gouges(gouges));
        return Result<Toolpath>.Success(new Toolpath(entries, settings, [cut], gouges), diagnostics);
    }

    /// <summary>What a Layer's entries need to know.</summary>
    private sealed record Layer(
        ClearingGrid Grid, IReadOnlyList<int> Air, double Depth, double Previous, Tool Tool, OperationSettings Settings,
        List<(double U, double V)> HelixCentres);

    /// <summary>
    /// How the tool enters a piece of a Layer: it arrives at <see cref="Start"/> by a plunge along the axis, descends
    /// along <see cref="Descent"/> (plunge moves), feeds along <see cref="FeedIn"/> at the Layer depth and arrives at
    /// the vertex <see cref="RingStart"/> of the piece's first ring.
    /// </summary>
    private sealed record LayerEntry(
        (double U, double V) Start, double StartDepth, IReadOnlyList<(double U, double V, double Depth)> Descent,
        IReadOnlyList<(double U, double V)> FeedIn, int RingStart);

    /// <summary>The first entry that fits: from air, a straight plunge at a 90° Ramp Angle, a helix, a zigzag Ramp; or null.</summary>
    private static LayerEntry? Entry(Layer layer, IReadOnlyList<(double U, double V)> ring, (double U, double V) position)
    {
        if (AirEntry(layer.Grid, ring, layer.Air, layer.Depth) is { } air)
            return new LayerEntry(layer.Grid.At(air.Cell), layer.Depth, [], [ring[air.Vertex]], air.Vertex);
        if (layer.Settings.Linking.RampAngle >= Math.PI / 2 - 1e-9)
        {
            var vertex = Nearest(ring, position);
            return new LayerEntry(ring[vertex], layer.Depth, [], [], vertex);
        }
        return HelixEntry(layer, ring) ?? ZigzagEntry(layer, ring);
    }

    /// <summary>
    /// A helix of path radius R about a centre where every tool position of it is allowed at the Layer depth, from
    /// the previous Layer down at the Ramp Angle, then one flat circle and a feed to the nearest vertex of the ring.
    /// The centre of an earlier Layer is tried first, then the ring's centroid, then its vertices.
    /// </summary>
    private static LayerEntry? HelixEntry(Layer layer, IReadOnlyList<(double U, double V)> ring)
    {
        var grid = layer.Grid;
        var radius = layer.Tool.Radius;
        var cell = grid.Spacing * Math.Sqrt(0.5);
        var vertices = ring.Take(ring.Count - 1).ToList();
        (double U, double V) centroid = (vertices.Average(p => p.U), vertices.Average(p => p.V));
        foreach (var centre in layer.HelixCentres.Append(centroid).Concat(vertices))
        {
            (double U, double V) start = (centre.U + radius, centre.V);
            var vertex = Nearest(ring, centre);
            if (Distance(centre, ring[vertex]) > 2 * radius - 2 * cell) continue;
            if (!AllowedAround(grid, centre, radius + cell, layer.Depth)) continue;
            if (!StaysAllowed(grid, start, ring[vertex], layer.Depth)) continue;

            var perTurn = Math.Max(6, (int)Math.Floor(2 * Math.PI * radius / layer.Settings.Density.MinPointSpacing));
            var drop = layer.Depth - layer.Previous;
            var sweep = drop / (radius * Math.Tan(layer.Settings.Linking.RampAngle));
            var steps = Math.Max(1, (int)Math.Ceiling(sweep / (2 * Math.PI) * perTurn));
            (double U, double V) At(double angle) => (centre.U + radius * Math.Cos(angle), centre.V + radius * Math.Sin(angle));
            // Clockwise about the Tool Axis in the frame: the material outside the circle stays on the climb side.
            var descent = Enumerable.Range(1, steps)
                .Select(i => At(-sweep * i / steps) is var p ? (p.U, p.V, layer.Previous + drop * i / steps) : default)
                .ToList();
            var feedIn = Enumerable.Range(1, perTurn).Select(i => At(-sweep - 2 * Math.PI * i / perTurn)).ToList();
            feedIn.Add(ring[vertex]);
            if (!layer.HelixCentres.Contains(centre)) layer.HelixCentres.Add(centre);
            return new LayerEntry(start, layer.Previous, descent, feedIn, vertex);
        }
        return null;
    }

    /// <summary>
    /// A zigzag Ramp at the Ramp Angle along the longest straight stretch of the ring, at least a tool diameter long,
    /// from the previous Layer down, then once more along it at the Layer depth to remove the last wedge.
    /// </summary>
    private static LayerEntry? ZigzagEntry(Layer layer, IReadOnlyList<(double U, double V)> ring)
    {
        var (a, b) = LongestStraight(ring);
        var length = Distance(ring[a], ring[b]);
        if (length < layer.Tool.Diameter || !StaysAllowed(layer.Grid, ring[a], ring[b], layer.Depth)) return null;

        var drop = layer.Depth - layer.Previous;
        var passes = Math.Max(1, (int)Math.Ceiling(drop / (length * Math.Tan(layer.Settings.Linking.RampAngle)) - 1e-9));
        var descent = Enumerable.Range(1, passes)
            .Select(i => ring[i % 2 == 1 ? b : a] is var p ? (p.U, p.V, layer.Previous + drop * i / passes) : default)
            .ToList();
        var end = passes % 2 == 1 ? a : b;
        return new LayerEntry(ring[a], layer.Previous, descent, [ring[end]], end);
    }

    /// <summary>The first and last vertex of the longest run of segments in one direction (within 1°), the closing repeat excluded.</summary>
    private static (int A, int B) LongestStraight(IReadOnlyList<(double U, double V)> ring)
    {
        var best = (A: 0, B: 1);
        var start = 0;
        for (var i = 1; i <= ring.Count - 1; i++)
        {
            var straight = i < ring.Count - 1 && Angle(ring[i - 1], ring[i], ring[i + 1]) < Math.PI / 180;
            if (straight) continue;
            if (Distance(ring[start], ring[i]) > Distance(ring[best.A], ring[best.B])) best = (start, i);
            start = i;
        }
        return (best.A % (ring.Count - 1), best.B % (ring.Count - 1));
    }

    private static double Angle((double U, double V) a, (double U, double V) b, (double U, double V) c)
    {
        var (u1, v1, u2, v2) = (b.U - a.U, b.V - a.V, c.U - b.U, c.V - b.V);
        return Math.Abs(Math.Atan2(u1 * v2 - v1 * u2, u1 * u2 + v1 * v2));
    }

    /// <summary>Whether every grid position within <paramref name="reach"/> of <paramref name="centre"/> is allowed at <paramref name="depth"/>.</summary>
    private static bool AllowedAround(ClearingGrid grid, (double U, double V) centre, double reach, double depth)
    {
        var h = grid.Spacing;
        var n = (int)Math.Ceiling(reach / h);
        for (var dj = -n; dj <= n; dj++)
            for (var di = -n; di <= n; di++)
            {
                var (u, v) = (centre.U + di * h, centre.V + dj * h);
                if (Math.Sqrt(di * di + dj * dj) * h > reach) continue;
                var cell = grid.CellOf(u, v);
                if (cell < 0 || !grid.Candidate[cell] || grid.Allowed[cell] < depth) return false;
            }
        return true;
    }

    /// <summary>The point of the closed <paramref name="ring"/> closest to <paramref name="position"/>.</summary>
    private static (double U, double V) ClosestOnRing(IReadOnlyList<(double U, double V)> ring, (double U, double V) position)
    {
        var best = ring[0];
        for (var i = 0; i < ring.Count - 1; i++)
        {
            var (a, b) = (ring[i], ring[i + 1]);
            var (du, dv) = (b.U - a.U, b.V - a.V);
            var lengthSquared = du * du + dv * dv;
            var t = lengthSquared > 0 ? Math.Clamp(((position.U - a.U) * du + (position.V - a.V) * dv) / lengthSquared, 0, 1) : 0;
            (double U, double V) p = (a.U + t * du, a.V + t * dv);
            if (Distance(p, position) < Distance(best, position)) best = p;
        }
        return best;
    }

    /// <summary>The closed <paramref name="ring"/> run once round from <paramref name="start"/>, a point on it.</summary>
    private static List<(double U, double V)> LoopFrom(IReadOnlyList<(double U, double V)> ring, (double U, double V) start)
    {
        var segment = Enumerable.Range(0, ring.Count - 1).MinBy(i => DistanceToSegment(start, ring[i], ring[i + 1]));
        var loop = new List<(double U, double V)> { start };
        for (var k = 1; k <= ring.Count - 1; k++)
        {
            var p = ring[(segment + k) % (ring.Count - 1)];
            if (Distance(p, loop[^1]) > 1e-9) loop.Add(p);
        }
        if (Distance(start, loop[^1]) > 1e-9) loop.Add(start);
        else loop[^1] = start;
        return loop;
    }

    private static double DistanceToSegment((double U, double V) p, (double U, double V) a, (double U, double V) b)
    {
        var (du, dv) = (b.U - a.U, b.V - a.V);
        var lengthSquared = du * du + dv * dv;
        var t = lengthSquared > 0 ? Math.Clamp(((p.U - a.U) * du + (p.V - a.V) * dv) / lengthSquared, 0, 1) : 0;
        return Distance(p, (a.U + t * du, a.V + t * dv));
    }

    /// <summary>A ring no wider than a grid cell: a point, not a path.</summary>
    private static bool IsDegenerate(IReadOnlyList<(double U, double V)> ring, double spacing) =>
        ring.Max(p => Distance(p, ring[0])) < spacing;

    /// <summary>
    /// The closed loop thinned like every other path; a small loop keeps at least four corners so it stays a loop.
    /// </summary>
    private static List<(double U, double V)> Thinned(
        IReadOnlyList<(double U, double V)> loop, ClearingGrid grid, Vector axis, double depth, PointDensity density)
    {
        var poses = loop.Select(p => new ToolPose(grid.ToWorld(p.U, p.V, depth), axis)).ToList();
        var kept = density.ThinIndices(poses);
        if (kept.Count < 5) kept = Enumerable.Range(0, 5).Select(i => (int)Math.Round(i * (loop.Count - 1) / 4.0)).Distinct().ToList();
        return kept.Select(i => loop[i]).ToList();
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
    internal static bool StaysAllowed(ClearingGrid grid, (double U, double V) from, (double U, double V) to, double depth)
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
