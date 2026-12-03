namespace TubeCam.Core.Strategies;

/// <summary>
/// Per grid position of a Clearing, the deepest tip depth down to which no Tube material is left on the axis line:
/// the original material top until the tool sweeps the position, then the deepest depth it was swept at.
/// </summary>
internal sealed class ClearedMap
{
    private readonly ClearingGrid _grid;
    private readonly double _toolRadius;
    private readonly double[] _free;

    /// <summary>Half a cell diagonal: how far a grid position may lie from any point of its cell.</summary>
    private readonly double _cell;

    public ClearedMap(ClearingGrid grid, double toolRadius)
    {
        _grid = grid;
        _toolRadius = toolRadius;
        _free = (double[])grid.MaterialTop.Clone();
        _cell = grid.Spacing * Math.Sqrt(0.5);
    }

    /// <summary>
    /// Marks what the tool disc removes moving along <paramref name="path"/> at <paramref name="depth"/>. Only
    /// positions whose whole cell lies under the disc count, so the map never claims more than was cut.
    /// </summary>
    public void Sweep(IReadOnlyList<(double U, double V)> path, double depth)
    {
        var reach = _toolRadius - _cell;
        if (reach <= 0) return;
        for (var k = 0; k < path.Count; k++)
            ForCellsNear(path[k], path[Math.Min(k + 1, path.Count - 1)], reach, n => Clear(n, depth));
    }

    /// <summary>Through the near wall nothing is left on the axis line at any depth.</summary>
    private void Clear(int n, double depth) =>
        _free[n] = depth >= _grid.MaterialBottom[n] ? double.PositiveInfinity : Math.Max(_free[n], depth);

    /// <summary>Whether every cell the tool centre passes moving straight at <paramref name="depth"/> is already free there.</summary>
    public bool CentreInside((double U, double V) from, (double U, double V) to, double depth)
    {
        var steps = Math.Max(1, (int)Math.Ceiling(Distance(from, to) / (_grid.Spacing / 4)));
        for (var k = 0; k <= steps; k++)
        {
            var s = (double)k / steps;
            var cell = _grid.CellOf(from.U + (to.U - from.U) * s, from.V + (to.V - from.V) * s);
            if (cell < 0 || _free[cell] < depth - 1e-9) return false;
        }
        return true;
    }

    /// <summary>Whether the whole tool disc moving straight with its tip at <paramref name="depth"/> meets no material left.</summary>
    public bool DiscFree((double U, double V) from, (double U, double V) to, double depth)
    {
        if (!Inside(from) || !Inside(to)) return false;
        var free = true;
        ForCellsNear(from, to, _toolRadius + _cell, n => free &= _free[n] >= depth - 1e-9);
        return free;
    }

    private bool Inside((double U, double V) p) =>
        p.U - _toolRadius - _cell >= _grid.U0 && p.V - _toolRadius - _cell >= _grid.V0 &&
        p.U + _toolRadius + _cell <= _grid.U0 + (_grid.CountU - 1) * _grid.Spacing &&
        p.V + _toolRadius + _cell <= _grid.V0 + (_grid.CountV - 1) * _grid.Spacing;

    /// <summary>Calls <paramref name="action"/> for every cell whose position lies within <paramref name="reach"/> of the segment.</summary>
    private void ForCellsNear((double U, double V) a, (double U, double V) b, double reach, Action<int> action)
    {
        var h = _grid.Spacing;
        var i0 = Math.Max(0, (int)Math.Floor((Math.Min(a.U, b.U) - reach - _grid.U0) / h));
        var i1 = Math.Min(_grid.CountU - 1, (int)Math.Ceiling((Math.Max(a.U, b.U) + reach - _grid.U0) / h));
        var j0 = Math.Max(0, (int)Math.Floor((Math.Min(a.V, b.V) - reach - _grid.V0) / h));
        var j1 = Math.Min(_grid.CountV - 1, (int)Math.Ceiling((Math.Max(a.V, b.V) + reach - _grid.V0) / h));
        var (du, dv) = (b.U - a.U, b.V - a.V);
        var lengthSquared = du * du + dv * dv;
        for (var j = j0; j <= j1; j++)
            for (var i = i0; i <= i1; i++)
            {
                var n = _grid.Index(i, j);
                var (u, v) = _grid.At(n);
                var t = lengthSquared > 0 ? Math.Clamp(((u - a.U) * du + (v - a.V) * dv) / lengthSquared, 0, 1) : 0;
                var (eu, ev) = (u - a.U - t * du, v - a.V - t * dv);
                if (eu * eu + ev * ev <= reach * reach) action(n);
            }
    }

    private static double Distance((double U, double V) a, (double U, double V) b) =>
        Math.Sqrt((a.U - b.U) * (a.U - b.U) + (a.V - b.V) * (a.V - b.V));
}
