using Clipper2Lib;

namespace TubeCam.Core.Strategies;

/// <summary>
/// The contour-parallel rings of one Layer, in the plane normal to the Tool Axis: the region (a set of grid cells)
/// is turned into polygons that stay inside it, and offset inward by multiples of the Stepover.
/// </summary>
internal static class ClearingRings
{
    /// <summary>Largest distance (mm) of a round join's chords from the true arc.</summary>
    private const double ArcTolerance = 0.002;

    /// <summary>Largest move (mm) of a vertex when the staircase outline of the cells is simplified.</summary>
    private const double SimplifyTolerance = 0.01;

    private const int Precision = 4;

    /// <summary>
    /// One connected piece of the region, as its rings in cutting order: from the innermost outward, the last on
    /// the piece's boundary. Each ring is closed (first point repeated last) and runs in climb: seen from the
    /// spindle, the uncut material lies on the right of the tool.
    /// </summary>
    public sealed record Piece(IReadOnlyList<IReadOnlyList<(double U, double V)>> Rings);

    /// <param name="cells">Grid indices of the region.</param>
    /// <param name="margin">Distance (mm) every ring keeps inside the cells, e.g. the Chord Tolerance of later thinning.</param>
    public static IReadOnlyList<Piece> Build(
        ClearingGrid grid, IEnumerable<int> cells, double stepover, double toolRadius, double margin)
    {
        var region = Outline(grid, cells);
        if (region.Count == 0) return [];

        // Erode, then close: the closing fills the staircase notches and, being no wider than the erosion, keeps
        // the result inside the cells by the margin.
        var h = grid.Spacing;
        var inset = h + margin + SimplifyTolerance + 2 * ArcTolerance;
        var eroded = Offset(region, -inset);
        var smooth = Offset(Offset(eroded, h), -h);
        smooth = Clipper.SimplifyPaths(smooth, SimplifyTolerance, true);

        var pieces = new List<Piece>();
        foreach (var component in Components(smooth))
        {
            var levels = new List<PathsD>();
            var depth = 0.0;
            while (true)
            {
                var level = depth == 0 ? component : Offset(component, -depth);
                if (level.Count == 0) break;
                levels.Add(level);
                var next = depth + stepover;
                // With a Stepover beyond the tool radius the middle could stay uncut; add a ring there.
                if (Offset(component, -next).Count == 0 && stepover > toolRadius && Offset(component, -(depth + toolRadius)).Count > 0)
                    next = depth + toolRadius;
                depth = next;
            }

            var rings = new List<IReadOnlyList<(double U, double V)>>();
            for (var k = levels.Count - 1; k >= 0; k--)
                foreach (var path in levels[k])
                {
                    if (path.Count < 3) continue;
                    // Clipper turns outlines counterclockwise and holes clockwise about the Tool Axis; seen from the
                    // spindle, looking along the axis, that is mirrored, so climb runs every path reversed.
                    var ring = path.AsEnumerable().Reverse().Select(p => (p.x, p.y)).ToList();
                    ring.Add(ring[0]);
                    rings.Add(ring);
                }
            if (rings.Count > 0) pieces.Add(new Piece(rings));
        }
        return pieces;
    }

    /// <summary>The union of the cells' squares.</summary>
    private static PathsD Outline(ClearingGrid grid, IEnumerable<int> cells)
    {
        var h = grid.Spacing;
        var inRegion = new bool[grid.CountU * grid.CountV];
        foreach (var c in cells) inRegion[c] = true;
        var rectangles = new PathsD();
        for (var j = 0; j < grid.CountV; j++)
        {
            var i = 0;
            while (i < grid.CountU)
            {
                if (!inRegion[grid.Index(i, j)]) { i++; continue; }
                var start = i;
                while (i < grid.CountU && inRegion[grid.Index(i, j)]) i++;
                var (u0, v) = grid.At(grid.Index(start, j));
                var u1 = u0 + (i - 1 - start) * h;
                rectangles.Add(Clipper.MakePath([u0 - h / 2, v - h / 2, u1 + h / 2, v - h / 2, u1 + h / 2, v + h / 2, u0 - h / 2, v + h / 2]));
            }
        }
        return Clipper.Union(rectangles, FillRule.NonZero);
    }

    private static PathsD Offset(PathsD paths, double delta) =>
        paths.Count == 0 ? paths : Clipper.InflatePaths(paths, delta, JoinType.Round, EndType.Polygon, 2, Precision, ArcTolerance);

    /// <summary>Each outline with the holes inside it.</summary>
    private static List<PathsD> Components(PathsD paths)
    {
        var outlines = paths.Where(Clipper.IsPositive).Select(p => new PathsD { p }).ToList();
        foreach (var island in paths.Where(p => !Clipper.IsPositive(p)))
        {
            var owner = outlines
                .Where(o => Clipper.PointInPolygon(island[0], o[0], Precision) != PointInPolygonResult.IsOutside)
                .MinBy(o => Math.Abs(Clipper.Area(o[0])));
            owner?.Add(island);
        }
        return outlines;
    }
}
