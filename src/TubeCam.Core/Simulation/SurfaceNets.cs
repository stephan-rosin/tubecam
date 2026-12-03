using TubeCam.Core.Geometry;

namespace TubeCam.Core.Simulation;

/// <summary>
/// Naive surface nets over the lattice of a <see cref="TriDexelStock"/>: a lattice point is inside when its X dexel
/// holds material there; every cell with inside and outside corners gets one vertex at the mean of its edge
/// crossings, taken from the interval ends of the dexel along each edge; every lattice edge between an inside and
/// an outside point gets a quad of the four cells around it. Works one layer of cells at a time, so the scratch
/// memory grows with the cross-section of the domain, not its volume.
/// </summary>
internal sealed class SurfaceNets(TriDexelStock stock)
{
    // Lattice points closer than this fraction of the spacing to an interval end count as inside.
    private const double EndSlack = 1e-4;

    // Twice the area, relative to a cell face, below which a triangle counts as degenerate.
    private const double DegenerateArea = 1e-6;

    private readonly int _nx = stock.Counts[0];
    private readonly int _ny = stock.Counts[1];
    private readonly int _nz = stock.Counts[2];

    public TriangleMesh Build()
    {
        int nx = _nx, ny = _ny, nz = _nz;
        int cx = nx - 1, cy = ny - 1, cz = nz - 1;
        var h = stock.Spacing;
        var inside = new[] { new byte[nx * ny], new byte[nx * ny] };
        var cells = new[] { new int[Math.Max(0, cx * cy)], new int[Math.Max(0, cx * cy)] };
        var local = new List<(double X, double Y, double Z)>(1 << 15);
        var faces = new List<(int, int, int)>(1 << 16);

        FillInside(0, inside[0]);
        for (var k = 0; k < nz; k++)
        {
            var low = inside[k & 1];
            var high = inside[(k + 1) & 1];
            if (k + 1 < nz) FillInside(k + 1, high);
            if (k < cz) BuildCellLayer(k, low, high, cells[k & 1], local);

            if (k >= cz) break;
            var cellsHere = cells[k & 1];
            var cellsBelow = cells[(k + 1) & 1];
            for (var j = 0; j < ny; j++)
            {
                for (var i = 0; i < nx; i++)
                {
                    var p = j * nx + i;
                    var v = low[p];
                    if (k > 0 && i < cx && j > 0 && j < cy && v != low[p + 1])
                    {
                        Quad(faces, cellsBelow[(j - 1) * cx + i], cellsBelow[j * cx + i], cellsHere[j * cx + i],
                            cellsHere[(j - 1) * cx + i], v == 0);
                    }
                    if (k > 0 && j < cy && i > 0 && i < cx && v != low[p + nx])
                    {
                        Quad(faces, cellsBelow[j * cx + i - 1], cellsHere[j * cx + i - 1], cellsHere[j * cx + i],
                            cellsBelow[j * cx + i], v == 0);
                    }
                    if (i > 0 && j > 0 && i < cx && j < cy && v != high[p])
                    {
                        Quad(faces, cellsHere[(j - 1) * cx + i - 1], cellsHere[(j - 1) * cx + i], cellsHere[j * cx + i],
                            cellsHere[j * cx + i - 1], v == 0);
                    }
                }
            }
        }

        var frame = stock.Tube.Frame;
        var min = stock.Min;
        var vertices = local.Select(q => frame.PointAt(min.X + q.X * h, min.Y + q.Y * h, min.Z + q.Z * h)).ToArray();
        return new TriangleMesh(vertices, faces.Where(f => !IsDegenerate(vertices, f)));
    }

    /// <summary>
    /// Where a surface runs through lattice points, crossings sit on cell faces and the vertices of neighbouring
    /// cells coincide or line up; such triangles have no area and make Rhino reject the mesh.
    /// </summary>
    private bool IsDegenerate(Point[] vertices, (int A, int B, int C) face)
    {
        var (a, b, c) = (vertices[face.A], vertices[face.B], vertices[face.C]);
        var h = stock.Spacing;
        return (b - a).Cross(c - a).Length < DegenerateArea * h * h;
    }

    /// <summary>Material at the low end of an edge means the surface faces along +axis; the cells run CCW about it.</summary>
    private static void Quad(List<(int, int, int)> faces, int a, int b, int c, int d, bool flip)
    {
        if (flip) (b, d) = (d, b);
        faces.Add((a, b, c));
        faces.Add((a, c, d));
    }

    private void FillInside(int k, byte[] layer)
    {
        Array.Clear(layer);
        var h = stock.Spacing;
        for (var j = 0; j < _ny; j++)
        {
            var material = stock.Get(0, k * _ny + j);
            if (material is null) continue;
            var row = j * _nx;
            for (var q = 0; q < material.Length; q += 2)
            {
                var first = Math.Max(0, (int)Math.Ceiling(material[q] / h - EndSlack));
                var last = Math.Min(_nx - 1, (int)Math.Floor(material[q + 1] / h + EndSlack));
                for (var i = first; i <= last; i++) layer[row + i] = 1;
            }
        }
    }

    private void BuildCellLayer(int k, byte[] low, byte[] high, int[] cells, List<(double, double, double)> local)
    {
        int nx = _nx, cx = _nx - 1, cy = _ny - 1;
        for (var j = 0; j < cy; j++)
        {
            for (var i = 0; i < cx; i++)
            {
                var p = j * nx + i;
                var mask = low[p] | low[p + 1] << 1 | low[p + nx] << 2 | low[p + nx + 1] << 3
                    | high[p] << 4 | high[p + 1] << 5 | high[p + nx] << 6 | high[p + nx + 1] << 7;
                if (mask == 0 || mask == 255)
                {
                    cells[j * cx + i] = -1;
                    continue;
                }

                double ax = 0, ay = 0, az = 0;
                var n = 0;
                for (var e = 0; e < 4; e++)
                {
                    int dy = e & 1, dz = e >> 1;
                    var b0 = dz << 2 | dy << 1;
                    if ((mask >> b0 & 1) == (mask >> (b0 | 1) & 1)) continue;
                    ax += Crossing(0, (k + dz) * _ny + j + dy, i);
                    ay += dy;
                    az += dz;
                    n++;
                }
                for (var e = 0; e < 4; e++)
                {
                    int dx = e & 1, dz = e >> 1;
                    var b0 = dz << 2 | dx;
                    if ((mask >> b0 & 1) == (mask >> (b0 | 2) & 1)) continue;
                    ax += dx;
                    ay += Crossing(1, (k + dz) * _nx + i + dx, j);
                    az += dz;
                    n++;
                }
                for (var e = 0; e < 4; e++)
                {
                    int dx = e & 1, dy = e >> 1;
                    var b0 = dy << 1 | dx;
                    if ((mask >> b0 & 1) == (mask >> (b0 | 4) & 1)) continue;
                    ax += dx;
                    ay += dy;
                    az += Crossing(2, (j + dy) * _nx + i + dx, k);
                    n++;
                }
                cells[j * cx + i] = local.Count;
                local.Add((i + ax / n, j + ay / n, k + az / n));
            }
        }
    }

    /// <summary>
    /// Where the surface crosses the lattice edge from point <paramref name="step"/> to the next along the dexel,
    /// as a fraction of the spacing: the first interval end on the edge, or the middle when the dexel has none.
    /// </summary>
    private double Crossing(int axis, int dexel, int step)
    {
        var material = stock.Get(axis, dexel);
        if (material is null) return 0.5;
        var h = stock.Spacing;
        var lo = step * h;
        var hi = lo + h;
        foreach (var end in material)
        {
            if (end >= lo && end <= hi) return (end - lo) / h;
        }
        return 0.5;
    }
}
