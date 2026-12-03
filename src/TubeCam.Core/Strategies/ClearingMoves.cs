using TubeCam.Core.Geometry;
using TubeCam.Core.Linking;
using TubeCam.Core.Toolpaths;

namespace TubeCam.Core.Strategies;

/// <summary>
/// The entries of one Clearing in the making, with where the tool is. Moves between cutting positions stay down
/// inside the region already cleared at the depth, otherwise lift by the Safety Distance where that height is free,
/// otherwise Retract, Link on the Retract Surface and Approach. The operation starts and ends on the Retract Surface.
/// </summary>
internal sealed class ClearingMoves
{
    private readonly ClearingGrid _grid;
    private readonly ClearedMap _cleared;
    private readonly Linker _linker;
    private readonly OperationSettings _settings;
    private readonly Vector _xAxis;
    private readonly Vector _yAxis;
    private readonly List<ToolpathEntry> _entries = [];

    public ClearingMoves(ClearingGrid grid, ClearedMap cleared, Linker linker, OperationSettings settings, Plane orientation)
    {
        _grid = grid;
        _cleared = cleared;
        _linker = linker;
        _settings = settings;
        _xAxis = orientation.XAxis;
        _yAxis = orientation.YAxis;
    }

    public IReadOnlyList<ToolpathEntry> Entries => _entries;

    /// <summary>Whether the tool is in the operation (not on the Retract Surface).</summary>
    public bool IsDown { get; private set; }

    public (double U, double V) Position { get; private set; }

    public double Depth { get; private set; }

    public Plane PlaneAt((double U, double V) p, double depth) =>
        new(_grid.Frame.PointAt(p.U, p.V, depth), _xAxis, _yAxis);

    /// <summary>Moves the tool to <paramref name="target"/> at <paramref name="depth"/>, arriving by a plunge along the axis.</summary>
    public void PlungeTo((double U, double V) target, double depth)
    {
        var plane = PlaneAt(target, depth);
        if (!IsDown) _entries.AddRange(_linker.Approach(plane));
        else
        {
            var height = Depth - _settings.Linking.SafetyDistance;
            if (_cleared.DiscFree(Position, target, height) && Clearing.StaysAllowed(_grid, Position, target, height))
            {
                Add(Position, height, MotionType.Retract);
                Add(target, height, MotionType.Rapid);
                Add(target, depth, MotionType.Plunge);
            }
            else
            {
                var retract = _linker.Retract(PlaneAt(Position, Depth));
                var approach = _linker.Approach(plane);
                _entries.AddRange(retract);
                var axis = _grid.Frame.ZAxis;
                var link = SurfaceLink.Poses(_linker.Surface, new ToolPose(retract[^1].Plane.Origin, axis), new ToolPose(approach[0].Plane.Origin, axis));
                var kept = _settings.Density.ThinIndices(link);
                foreach (var k in kept.Skip(1).Take(kept.Count - 2))
                    _entries.Add(new ToolpathEntry(new Plane(link[k].Tip, _xAxis, _yAxis), MotionType.Rapid, _settings.Linking.RapidFeedRate));
                _entries.AddRange(approach);
            }
        }
        IsDown = true;
        Position = target;
        Depth = depth;
    }

    /// <summary>Whether the tool can feed straight to <paramref name="target"/> at its depth, staying in cleared material.</summary>
    public bool CanStayDown((double U, double V) target) =>
        IsDown && _cleared.CentreInside(Position, target, Depth) && Clearing.StaysAllowed(_grid, Position, target, Depth);

    /// <summary>Moves the tool along <paramref name="path"/> with <paramref name="motion"/>; the first point is the current position.</summary>
    public void Move(IReadOnlyList<(double U, double V, double Depth)> path, MotionType motion)
    {
        foreach (var p in path) Add((p.U, p.V), p.Depth, motion);
    }

    /// <summary>Feeds along <paramref name="path"/> at the current depth, from the current position, and marks it cleared.</summary>
    public void Feed(IReadOnlyList<(double U, double V)> path)
    {
        var swept = new List<(double U, double V)> { Position };
        foreach (var p in path)
        {
            Add(p, Depth, MotionType.Feed);
            swept.Add(p);
        }
        _cleared.Sweep(swept, Depth);
    }

    public void RetractToSurface()
    {
        if (!IsDown) return;
        _entries.AddRange(_linker.Retract(PlaneAt(Position, Depth)));
        IsDown = false;
    }

    private void Add((double U, double V) p, double depth, MotionType motion)
    {
        _entries.Add(new ToolpathEntry(PlaneAt(p, depth), motion, _settings.FeedRateFor(motion)));
        Position = p;
        Depth = depth;
    }
}
