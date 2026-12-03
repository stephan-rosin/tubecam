using System.Diagnostics;
using TubeCam.Core.Diagnostics;
using TubeCam.Core.Geometry;
using TubeCam.Core.Toolpaths;
using TubeCam.Core.Tubes;

namespace TubeCam.Core.Simulation;

/// <summary>
/// The Tube material remaining after Toolpaths run in order on one stock, scrubbable to any Position. Only a box
/// around the Cuts is simulated (a <see cref="TriDexelStock"/>); the rest of the Tube is shown unchanged.
/// </summary>
public sealed class StockSimulation
{
    public const double DefaultSpacing = 0.25;

    /// <summary>Millimetres the domain extends beyond the Cuts in addition to the largest tool diameter.</summary>
    public const double Margin = 2;

    // Beyond this the dexel arrays alone take hundreds of megabytes.
    private const long MaxDexels = 10_000_000;

    // Stamps replayed after restoring a checkpoint take at most about this long, which leaves the rest of a
    // ~30 ms scrub for meshing.
    private static readonly double ReplayBudgetTicks = Stopwatch.Frequency * 0.010;

    private readonly TriDexelStock _stock;
    private readonly List<(int Applied, StockCheckpoint Checkpoint)> _checkpoints = [];
    private readonly Lazy<TriangleMesh> _rest;
    private readonly int? _checkpointInterval;
    private int _applied;
    private long _ticksSinceCheckpoint;

    private StockSimulation(TriDexelStock stock, IReadOnlyList<ToolStamp> stamps, int? checkpointInterval)
    {
        _stock = stock;
        _checkpointInterval = checkpointInterval;
        Stamps = stamps;
        _checkpoints.Add((0, stock.Checkpoint()));
        var h = stock.Spacing;
        // The stock mesh ends about half a cell inside the domain.
        _rest = new Lazy<TriangleMesh>(() => TubeRest.Build(stock.Tube, stock.Domain.Inflate(-h / 2)));
    }

    public Tube Tube => _stock.Tube;

    /// <summary>The simulated box in Tube Frame coordinates.</summary>
    public BoundingBox Domain => _stock.Domain;

    public double Spacing => _stock.Spacing;

    /// <summary>The tool positions of all Toolpaths in order, at most an eighth of the tool diameter apart.</summary>
    public IReadOnlyList<ToolStamp> Stamps { get; }

    /// <summary>The Tube surface outside the domain, in world coordinates; built once.</summary>
    public TriangleMesh RestOfTube => _rest.Value;

    /// <param name="toolpaths">In machining order; all on one Tube.</param>
    /// <param name="dexelSpacing">Lattice spacing in millimetres.</param>
    /// <param name="checkpointInterval">
    /// Stamps between checkpoints; when null, a checkpoint follows every ~10 ms of stamping.
    /// </param>
    public static Result<StockSimulation> Create(
        IReadOnlyList<Toolpath> toolpaths, double dexelSpacing = DefaultSpacing, int? checkpointInterval = null)
    {
        if (!(dexelSpacing > 0)) return Result<StockSimulation>.Failure(ToolpathErrors.NotPositive("Dexel Spacing", dexelSpacing));
        if (toolpaths.Count == 0) return Result<StockSimulation>.Failure(StockErrors.NoToolpaths);

        var cuts = toolpaths.SelectMany(t => t.Cuts).ToList();
        if (cuts.Count == 0) return Result<StockSimulation>.Failure(StockErrors.NoCuts);
        var tube = cuts[0].Tube;
        for (var i = 0; i < toolpaths.Count; i++)
        {
            if (toolpaths[i].Cuts.Any(c => !SameTube(c.Tube, tube)))
                return Result<StockSimulation>.Failure(StockErrors.DifferentTube(i));
        }

        var domain = DomainAround(tube, toolpaths, dexelSpacing);
        var size = domain.Diagonal;
        double Points(double extent) => Math.Ceiling(extent / dexelSpacing) + 1;
        var (nx, ny, nz) = (Points(size.X), Points(size.Y), Points(size.Z));
        var dexels = ny * nz + nx * nz + nx * ny;
        if (dexels > MaxDexels)
        {
            var finest = Math.Ceiling(dexelSpacing * Math.Sqrt(dexels / MaxDexels) * 1000) / 1000;
            return Result<StockSimulation>.Failure(StockErrors.SpacingTooFine(dexelSpacing, (long)dexels, finest));
        }

        var stock = TriDexelStock.Create(tube, domain, dexelSpacing);
        return Result<StockSimulation>.Success(new StockSimulation(stock, BuildStamps(toolpaths), checkpointInterval));
    }

    /// <summary>Checkpoints taken so far, the one before the first stamp included.</summary>
    public int CheckpointCount => _checkpoints.Count;

    /// <summary>The number of stamps applied at <paramref name="position"/> (0–1, clamped).</summary>
    public int AppliedAt(double position) => (int)Math.Round(Math.Clamp(position, 0, 1) * Stamps.Count);

    /// <summary>
    /// Brings the stock to <paramref name="position"/> (0 before the first stamp, 1 after the last) from the nearest
    /// checkpoint or the current state, and returns it. The stock is live: the next call changes it.
    /// </summary>
    public TriDexelStock StockAt(double position)
    {
        var target = AppliedAt(position);
        var nearest = _checkpoints[UpperCheckpoint(target)];
        if (_applied > target || _applied < nearest.Applied)
        {
            _stock.Restore(nearest.Checkpoint);
            _applied = nearest.Applied;
        }

        while (_applied < target)
        {
            var start = Stopwatch.GetTimestamp();
            _stock.Subtract(Stamps[_applied++]);
            if (_applied <= _checkpoints[^1].Applied) continue;
            _ticksSinceCheckpoint += Stopwatch.GetTimestamp() - start;
            var due = _checkpointInterval is { } k
                ? _applied - _checkpoints[^1].Applied >= k
                : _ticksSinceCheckpoint >= ReplayBudgetTicks;
            if (!due) continue;
            _checkpoints.Add((_applied, _stock.Checkpoint()));
            _ticksSinceCheckpoint = 0;
        }
        return _stock;
    }

    /// <summary>The stock surface at <paramref name="position"/> in world coordinates.</summary>
    public TriangleMesh MeshAt(double position) => StockAt(position).Mesh();

    /// <summary>The index of the last checkpoint taken at or before <paramref name="applied"/> stamps.</summary>
    private int UpperCheckpoint(int applied)
    {
        int lo = 0, hi = _checkpoints.Count - 1;
        while (lo < hi)
        {
            var mid = (lo + hi + 1) / 2;
            if (_checkpoints[mid].Applied <= applied) lo = mid;
            else hi = mid - 1;
        }
        return lo;
    }

    private static BoundingBox DomainAround(Tube tube, IReadOnlyList<Toolpath> toolpaths, double spacing)
    {
        var frame = tube.Frame;
        var cutBox = BoundingBox.FromPoints(toolpaths
            .SelectMany(t => t.Cuts)
            .SelectMany(c => c.WallFaces)
            .SelectMany(f => f.Outer.Points.Concat(f.Inner.Points))
            .Select(frame.ToLocal));
        var grown = cutBox.Inflate(toolpaths.Max(t => t.Tool.Diameter) + Margin);

        // The stock never reaches past the outer contour or the end faces; one spacing more keeps their surface in.
        var section = BoundingBox.FromPoints(tube.Outer.Sample(720).Select(frame.ToLocal)).Inflate(spacing);
        var min = new Point(
            Math.Max(grown.Min.X, -spacing), Math.Max(grown.Min.Y, section.Min.Y), Math.Max(grown.Min.Z, section.Min.Z));
        var max = new Point(
            Math.Min(grown.Max.X, tube.Length + spacing),
            Math.Min(grown.Max.Y, section.Max.Y),
            Math.Min(grown.Max.Z, section.Max.Z));
        return new BoundingBox(min, max);
    }

    private static List<ToolStamp> BuildStamps(IReadOnlyList<Toolpath> toolpaths)
    {
        var stamps = new List<ToolStamp>();
        foreach (var toolpath in toolpaths)
        {
            var tool = toolpath.Tool;
            var step = tool.Diameter / 8;
            ToolStamp? previous = null;
            foreach (var entry in toolpath.Entries)
            {
                var stamp = new ToolStamp(entry.Plane.Origin, -entry.Plane.ZAxis, tool.Radius, tool.StickOut);
                if (previous is { } p)
                {
                    var tipMove = stamp.Tip.DistanceTo(p.Tip);
                    var topMove = Top(stamp).DistanceTo(Top(p));
                    var count = Math.Max(1, (int)Math.Ceiling(Math.Max(tipMove, topMove) / step - 1e-9));
                    for (var s = 1; s < count; s++)
                    {
                        var f = (double)s / count;
                        var axis = p.Axis * (1 - f) + stamp.Axis * f;
                        stamps.Add(stamp with
                        {
                            Tip = Point.Interpolate(p.Tip, stamp.Tip, f),
                            Axis = axis.Length > 1e-9 ? axis.Unitize() : stamp.Axis,
                        });
                    }
                }
                stamps.Add(stamp);
                previous = stamp;
            }
        }
        return stamps;
    }

    private static Point Top(ToolStamp stamp) => stamp.Tip + stamp.Axis * stamp.Length;

    private static bool SameTube(Tube a, Tube b)
    {
        if (ReferenceEquals(a, b)) return true;
        const double tolerance = 1e-9;
        bool Near(Point p, Point q) => p.DistanceTo(q) <= tolerance;
        bool NearV(Vector u, Vector v) => (u - v).Length <= tolerance;
        return Near(a.Frame.Origin, b.Frame.Origin)
            && NearV(a.Frame.XAxis, b.Frame.XAxis)
            && NearV(a.Frame.YAxis, b.Frame.YAxis)
            && Math.Abs(a.Length - b.Length) <= tolerance
            && a.Outer.Sample(16).Zip(b.Outer.Sample(16)).All(p => Near(p.First, p.Second))
            && a.Inner.Sample(16).Zip(b.Inner.Sample(16)).All(p => Near(p.First, p.Second));
    }
}
