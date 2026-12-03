using Clipper2Lib;
using TubeCam.Core.Cuts;
using TubeCam.Core.Geometry;
using TubeCam.Core.Parts;
using TubeCam.Core.Tubes;

namespace TubeCam.Core.Strategies;

/// <summary>
/// The shadow map of a Clearing: a square grid of tool positions in the plane normal to the fixed Tool Axis, with
/// per position the deepest tip depth the Shadow Rule allows and the depth range of Tube material under the tool
/// disc. Depths are measured along the Tool Axis from <see cref="Frame"/>, positive into the Tube.
/// </summary>
internal sealed class ClearingGrid
{
    private ClearingGrid(Plane frame, double spacing, double u0, double v0, int countU, int countV)
    {
        Frame = frame;
        Spacing = spacing;
        U0 = u0;
        V0 = v0;
        CountU = countU;
        CountV = countV;
        var count = countU * countV;
        Candidate = new bool[count];
        Allowed = new double[count];
        DiscTop = new double[count];
        DiscBottom = new double[count];
        MaterialTop = new double[count];
        MaterialBottom = new double[count];
    }

    /// <summary>Origin at the Cut centre, Z the Tool Axis into the material.</summary>
    public Plane Frame { get; }

    public double Spacing { get; }

    public double U0 { get; }

    public double V0 { get; }

    public int CountU { get; }

    public int CountV { get; }

    /// <summary>Whether a grid position lies in the footprint of the Cut's material grown by the tool radius.</summary>
    public bool[] Candidate { get; }

    /// <summary>
    /// The deepest tip depth at which the whole tool anywhere in the position's cell keeps the Wall Allowance from
    /// the Part; positive infinity when no Part lies under the tool at any depth.
    /// </summary>
    public double[] Allowed { get; }

    /// <summary>The shallowest Tube material under the tool disc; positive infinity when there is none.</summary>
    public double[] DiscTop { get; }

    /// <summary>The deepest Tube material of the near wall under the tool disc; negative infinity when there is none.</summary>
    public double[] DiscBottom { get; }

    /// <summary>The shallowest Tube material on the axis line through the position; positive infinity when there is none.</summary>
    public double[] MaterialTop { get; }

    /// <summary>The deepest near-wall Tube material on the axis line through the position; negative infinity when there is none.</summary>
    public double[] MaterialBottom { get; }

    public int Index(int i, int j) => j * CountU + i;

    public (double U, double V) At(int index) => (U0 + index % CountU * Spacing, V0 + index / CountU * Spacing);

    public Point ToWorld(double u, double v, double depth) => Frame.PointAt(u, v, depth);

    /// <summary>The grid index of the cell containing (u, v), or −1 outside the grid.</summary>
    public int CellOf(double u, double v)
    {
        var i = (int)Math.Round((u - U0) / Spacing);
        var j = (int)Math.Round((v - V0) / Spacing);
        return i < 0 || j < 0 || i >= CountU || j >= CountV ? -1 : Index(i, j);
    }

    /// <param name="frame">Origin at the Cut centre, Z the Tool Axis into the material.</param>
    public static ClearingGrid Build(
        Cut cut, CutChain chain, Part part, Plane frame, double toolRadius, double wallAllowance, double spacing)
    {
        var footprint = Footprint(chain, frame);
        // A little beyond the tool radius, so positions whose disc just clears the Cut's material count as air.
        var candidates = Clipper.InflatePaths(footprint, toolRadius + 2 * spacing, JoinType.Round, EndType.Polygon, 2, 4, 0.01);
        var bounds = Clipper.GetBounds(candidates);
        var u0 = Math.Floor((bounds.left - toolRadius) / spacing) * spacing;
        var v0 = Math.Floor((bounds.top - toolRadius) / spacing) * spacing;
        var countU = (int)Math.Ceiling((bounds.right + toolRadius - u0) / spacing) + 1;
        var countV = (int)Math.Ceiling((bounds.bottom + toolRadius - v0) / spacing) + 1;
        var grid = new ClearingGrid(frame, spacing, u0, v0, countU, countV);

        var count = countU * countV;
        var top = grid.MaterialTop;
        var bottom = grid.MaterialBottom;
        Parallel.For(0, count, index =>
        {
            var (u, v) = grid.At(index);
            grid.Candidate[index] = IsInside(candidates, u, v);
            (top[index], bottom[index]) = NearWall(cut.Tube, frame.PointAt(u, v), frame.ZAxis) ?? (double.PositiveInfinity, double.NegativeInfinity);
        });

        var disc = DiscOffsets(toolRadius, spacing);
        var shadow = new ShadowColumns(part.Surface, frame, grid, toolRadius + wallAllowance + spacing * Math.Sqrt(0.5));
        Parallel.For(0, count, index =>
        {
            grid.DiscTop[index] = double.PositiveInfinity;
            grid.DiscBottom[index] = double.NegativeInfinity;
            grid.Allowed[index] = double.NegativeInfinity;
            if (!grid.Candidate[index]) return;
            var (i, j) = (index % countU, index / countU);
            foreach (var (di, dj) in disc)
            {
                var (ni, nj) = (i + di, j + dj);
                if (ni < 0 || nj < 0 || ni >= countU || nj >= countV) continue;
                var n = grid.Index(ni, nj);
                grid.DiscTop[index] = Math.Min(grid.DiscTop[index], top[n]);
                grid.DiscBottom[index] = Math.Max(grid.DiscBottom[index], bottom[n]);
            }
            var (u, v) = grid.At(index);
            grid.Allowed[index] = shadow.ShallowestPart(u, v) - wallAllowance;
        });
        return grid;
    }

    /// <summary>
    /// The projection of the Cut's material along the Tool Axis: the outer and inner boundary loops and the band of
    /// Rulings between them. An open chain's loops are closed by the straight line between its ends.
    /// </summary>
    private static PathsD Footprint(CutChain chain, Plane frame)
    {
        var count = Math.Max(8, (int)Math.Ceiling(chain.Length / 0.5));
        var rulings = new List<Line>();
        for (var k = 0; k <= count; k++) rulings.Add(chain.RulingAt(chain.Length * k / count));
        foreach (var face in chain.Faces)
        {
            rulings.Add(chain.RulingAt(face.Start));
            rulings.Add(chain.RulingAt(Math.Max(face.Start, face.End - 1e-7)));
        }
        rulings = rulings.OrderBy(r => chain.ClosestParameter(r.From)).ToList();

        PointD Project(Point p)
        {
            var local = frame.ToLocal(p);
            return new PointD(local.X, local.Y);
        }

        var paths = new PathsD
        {
            new PathD(rulings.Select(r => Project(r.From))),
            new PathD(rulings.Select(r => Project(r.To))),
        };
        for (var k = 0; k < rulings.Count - 1; k++)
            paths.Add(new PathD
            {
                Project(rulings[k].From), Project(rulings[k + 1].From), Project(rulings[k + 1].To), Project(rulings[k].To),
            });
        return Clipper.Union(paths, FillRule.NonZero);
    }

    private static bool IsInside(PathsD paths, double u, double v)
    {
        var winding = 0;
        var point = new PointD(u, v);
        foreach (var path in paths)
            if (Clipper.PointInPolygon(point, path) != PointInPolygonResult.IsOutside)
                winding += Clipper.IsPositive(path) ? 1 : -1;
        return winding > 0;
    }

    private static List<(int Di, int Dj)> DiscOffsets(double radius, double spacing)
    {
        var reach = (int)Math.Floor(radius / spacing);
        var offsets = new List<(int, int)>();
        for (var dj = -reach; dj <= reach; dj++)
            for (var di = -reach; di <= reach; di++)
                if ((di * di + dj * dj) * spacing * spacing <= radius * radius) offsets.Add((di, dj));
        return offsets;
    }

    /// <summary>
    /// The depth range where the line through <paramref name="origin"/> along <paramref name="axis"/> first runs in
    /// the wall, or null when it misses the wall.
    /// </summary>
    internal static (double Top, double Bottom)? NearWall(Tube tube, Point origin, Vector axis)
    {
        var outer = Inside(tube.Outer, origin, axis);
        var axial = Along(tube, origin, axis);
        if (outer is not { } o || axial is not { } a) return null;
        var (lo, hi) = (Math.Max(o.Lo, a.Lo), Math.Min(o.Hi, a.Hi));
        if (lo >= hi) return null;
        if (Inside(tube.Inner, origin, axis) is not { } bore || bore.Hi <= lo || bore.Lo >= hi) return (lo, hi);
        if (bore.Lo > lo) return (lo, bore.Lo);
        return bore.Hi < hi ? (bore.Hi, hi) : null;
    }

    /// <summary>The parameter range of the line inside a contour (in the contour plane), or null.</summary>
    private static (double Lo, double Hi)? Inside(TubeContour contour, Point origin, Vector axis)
    {
        var plane = contour.Plane;
        var q = plane.ToLocal(origin) - Point.Origin;
        var d = plane.ToLocal(axis);
        switch (contour)
        {
            case CircleContour c:
                return Quadratic(q.X, q.Y, d.X, d.Y, c.Circle.Radius, c.Circle.Radius);
            case EllipseContour e:
                return Quadratic(q.X, q.Y, d.X, d.Y, e.Ellipse.A, e.Ellipse.B);
            default:
                return Numeric(contour, origin, axis, q, d);
        }
    }

    /// <summary>Where (qx + t dx)²/a² + (qy + t dy)²/b² ≤ 1.</summary>
    private static (double Lo, double Hi)? Quadratic(double qx, double qy, double dx, double dy, double a, double b)
    {
        var (px, py, ex, ey) = (qx / a, qy / b, dx / a, dy / b);
        var A = ex * ex + ey * ey;
        var B = 2 * (px * ex + py * ey);
        var C = px * px + py * py - 1;
        if (A < 1e-18) return C <= 0 ? (double.NegativeInfinity, double.PositiveInfinity) : null;
        var disc = B * B - 4 * A * C;
        if (disc <= 0) return null;
        var root = Math.Sqrt(disc);
        return ((-B - root) / (2 * A), (-B + root) / (2 * A));
    }

    /// <summary>For contours without a closed form: the signed distance is convex along a line, so search its minimum and bisect.</summary>
    private static (double Lo, double Hi)? Numeric(TubeContour contour, Point origin, Vector axis, Vector q, Vector d)
    {
        var lateral = Math.Sqrt(d.X * d.X + d.Y * d.Y);
        double F(double t) => contour.SignedDistance(origin + axis * t);
        if (lateral < 1e-9) return F(0) <= 0 ? (double.NegativeInfinity, double.PositiveInfinity) : null;

        var closest = -(q.X * d.X + q.Y * d.Y) / (lateral * lateral);
        var extent = contour.Sample(32).Max(p => p.DistanceTo(contour.Center)) * 1.1 + 1;
        var reach = 2 * extent / lateral;
        var (lo, hi) = (closest - reach, closest + reach);
        var golden = (Math.Sqrt(5) - 1) / 2;
        for (var k = 0; k < 100 && hi - lo > 1e-9; k++)
        {
            var m1 = hi - golden * (hi - lo);
            var m2 = lo + golden * (hi - lo);
            if (F(m1) < F(m2)) hi = m2;
            else lo = m1;
        }
        var deepest = (lo + hi) / 2;
        if (F(deepest) > 0) return null;
        return (Root(F, closest - reach, deepest), Root(F, closest + reach, deepest));
    }

    /// <summary>Bisection between an outside and an inside parameter.</summary>
    private static double Root(Func<double, double> f, double outside, double inside)
    {
        for (var k = 0; k < 100 && Math.Abs(outside - inside) > 1e-9; k++)
        {
            var middle = (outside + inside) / 2;
            if (f(middle) > 0) outside = middle;
            else inside = middle;
        }
        return (outside + inside) / 2;
    }

    /// <summary>The parameter range of the line between the Tube end faces, or null.</summary>
    private static (double Lo, double Hi)? Along(Tube tube, Point origin, Vector axis)
    {
        var a0 = (origin - tube.Frame.Origin).Dot(tube.Frame.XAxis);
        var da = axis.Dot(tube.Frame.XAxis);
        if (Math.Abs(da) < 1e-12)
            return a0 >= 0 && a0 <= tube.Length ? (double.NegativeInfinity, double.PositiveInfinity) : null;
        var (t0, t1) = (-a0 / da, (tube.Length - a0) / da);
        return (Math.Min(t0, t1), Math.Max(t0, t1));
    }
}
