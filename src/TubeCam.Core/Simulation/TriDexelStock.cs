using TubeCam.Core.Geometry;
using TubeCam.Core.Tubes;

namespace TubeCam.Core.Simulation;

/// <summary>
/// The Tube material inside a box of the Tube Frame as three grids of dexels along the frame's X, Y and Z through
/// the points of a lattice with the given spacing. Tool stamps subtract the exact ray–cylinder interval from each
/// dexel. Dexel arrays are never changed in place and live in copy-on-write blocks, so a checkpoint costs only the
/// blocks changed after it.
/// </summary>
public sealed class TriDexelStock
{
    private const int BlockShift = 6;
    private const int BlockMask = (1 << BlockShift) - 1;

    private readonly Block[][] _grids = new Block[3][];
    private int _generation;
    private int _nextGeneration = 1;

    private TriDexelStock(Tube tube, Point min, double spacing, int[] counts)
    {
        Tube = tube;
        Min = min;
        Spacing = spacing;
        Counts = counts;
    }

    public Tube Tube { get; }

    /// <summary>The first lattice point in Tube Frame coordinates.</summary>
    internal Point Min { get; }

    public double Spacing { get; }

    /// <summary>Lattice points along the Tube Frame's X, Y and Z.</summary>
    internal int[] Counts { get; }

    /// <summary>The simulated box in Tube Frame coordinates: from the first to the last lattice point.</summary>
    public BoundingBox Domain => new(Min, Min + new Vector(Extent(0), Extent(1), Extent(2)));

    /// <param name="domain">The box to simulate, in Tube Frame coordinates; the lattice starts at its minimum.</param>
    public static TriDexelStock Create(Tube tube, BoundingBox domain, double spacing)
    {
        if (!(spacing > 0)) throw new ArgumentOutOfRangeException(nameof(spacing), "The dexel spacing must be positive.");
        var size = domain.Diagonal;
        int Count(double extent) => (int)Math.Ceiling(extent / spacing - 1e-9) + 1;
        var stock = new TriDexelStock(tube, domain.Min, spacing, [Count(size.X), Count(size.Y), Count(size.Z)]);
        stock.Initialise();
        return stock;
    }

    /// <summary>Removes the tool cylinder from the stock.</summary>
    public void Subtract(ToolStamp stamp)
    {
        var frame = Tube.Frame;
        var tip = frame.ToLocal(stamp.Tip) - Min;
        var axis = frame.ToLocal(stamp.Axis).Unitize();
        var top = tip + axis * stamp.Length;
        double[] t = [tip.X, tip.Y, tip.Z];
        double[] u = [axis.X, axis.Y, axis.Z];
        double[] lo = new double[3], hi = new double[3];
        double[] e = [top.X, top.Y, top.Z];
        for (var c = 0; c < 3; c++)
        {
            var reach = stamp.Radius * Math.Sqrt(Math.Max(0, 1 - u[c] * u[c]));
            lo[c] = Math.Min(t[c], e[c]) - reach;
            hi[c] = Math.Max(t[c], e[c]) + reach;
        }

        var cylinder = new Cylinder(t, u, stamp.Radius, stamp.Length);
        for (var a = 0; a < 3; a++)
        {
            var (a1, a2) = Across(a);
            if (!IndexRange(lo[a1], hi[a1], Counts[a1], out var u0, out var u1)) continue;
            if (!IndexRange(lo[a2], hi[a2], Counts[a2], out var v0, out var v1)) continue;
            if (hi[a] < 0 || lo[a] > Extent(a)) continue;
            var nu = Counts[a1];
            for (var v = v0; v <= v1; v++)
            {
                for (var i = u0; i <= u1; i++)
                {
                    var index = v * nu + i;
                    var material = Get(a, index);
                    if (material is null) continue;
                    if (!cylinder.RayInterval(a, a1, i * Spacing, a2, v * Spacing, out var r0, out var r1)) continue;
                    if (r1 <= material[0] || r0 >= material[^1]) continue;
                    Set(a, index, Remove(material, (float)r0, (float)r1));
                }
            }
        }
    }

    /// <summary>A snapshot of the current material that <see cref="Restore"/> returns to.</summary>
    public StockCheckpoint Checkpoint()
    {
        var blocks = _grids.Select(g => (Block[])g.Clone()).ToArray();
        _generation = _nextGeneration++;
        return new StockCheckpoint(this, blocks);
    }

    public void Restore(StockCheckpoint checkpoint)
    {
        if (!ReferenceEquals(checkpoint.Owner, this))
            throw new ArgumentException("The checkpoint belongs to another stock.", nameof(checkpoint));
        for (var a = 0; a < 3; a++) _grids[a] = (Block[])checkpoint.Grids[a].Clone();
        _generation = _nextGeneration++;
    }

    /// <summary>All dexels along one axis, empty ones included.</summary>
    public IEnumerable<Dexel> Dexels(DexelAxis axis)
    {
        var a = (int)axis;
        var (a1, a2) = Across(a);
        var frame = Tube.Frame;
        var direction = a == 0 ? frame.XAxis : a == 1 ? frame.YAxis : frame.ZAxis;
        for (var v = 0; v < Counts[a2]; v++)
        {
            for (var i = 0; i < Counts[a1]; i++)
            {
                var local = new double[3];
                local[a1] = i * Spacing;
                local[a2] = v * Spacing;
                var origin = frame.PointAt(Min.X + local[0], Min.Y + local[1], Min.Z + local[2]);
                var material = Get(a, v * Counts[a1] + i);
                var intervals = new List<(double, double)>();
                if (material is not null)
                {
                    for (var q = 0; q < material.Length; q += 2) intervals.Add((material[q], material[q + 1]));
                }
                yield return new Dexel(axis, origin, direction, Extent(a), intervals);
            }
        }
    }

    /// <summary>The stock surface as a surface-nets mesh in world coordinates, open where it leaves the domain.</summary>
    public TriangleMesh Mesh() => new SurfaceNets(this).Build();

    internal double Extent(int axis) => (Counts[axis] - 1) * Spacing;

    /// <summary>Material of the dexel along <paramref name="axis"/> at lattice index (first across, second across).</summary>
    internal float[]? Get(int axis, int index) => _grids[axis][index >> BlockShift].Dexels[index & BlockMask];

    internal static (int First, int Second) Across(int axis) => axis switch
    {
        0 => (1, 2),
        1 => (0, 2),
        _ => (0, 1),
    };

    private void Set(int axis, int index, float[]? material)
    {
        var grid = _grids[axis];
        var block = grid[index >> BlockShift];
        if (block.Generation != _generation)
        {
            block = new Block((float[]?[])block.Dexels.Clone(), _generation);
            grid[index >> BlockShift] = block;
        }
        block.Dexels[index & BlockMask] = material;
    }

    private bool IndexRange(double lo, double hi, int count, out int first, out int last)
    {
        first = Math.Max(0, (int)Math.Ceiling(lo / Spacing));
        last = Math.Min(count - 1, (int)Math.Floor(hi / Spacing));
        return first <= last;
    }

    private static float[]? Remove(float[] material, float r0, float r1)
    {
        var result = new List<float>(material.Length + 2);
        for (var q = 0; q < material.Length; q += 2)
        {
            float s = material[q], e = material[q + 1];
            if (r1 <= s || r0 >= e)
            {
                result.Add(s);
                result.Add(e);
                continue;
            }
            if (r0 > s)
            {
                result.Add(s);
                result.Add(r0);
            }
            if (r1 < e)
            {
                result.Add(r1);
                result.Add(e);
            }
        }
        return result.Count == 0 ? null : result.ToArray();
    }

    private void Initialise()
    {
        var frame = Tube.Frame;
        var outer = Tube.Outer;
        var inner = Tube.Inner;
        bool InWall(double y, double z)
        {
            var p = frame.PointAt(0, y, z);
            return outer.SignedDistance(p) <= 0 && inner.SignedDistance(p) >= 0;
        }

        var (nx, ny, nz) = (Counts[0], Counts[1], Counts[2]);
        var h = Spacing;
        var alongX = Clip([(float)(-Min.X), (float)(Tube.Length - Min.X)], Extent(0));

        var gx = new float[]?[ny * nz];
        for (var k = 0; k < nz; k++)
        {
            for (var j = 0; j < ny; j++)
            {
                if (InWall(Min.Y + j * h, Min.Z + k * h)) gx[k * ny + j] = alongX;
            }
        }

        bool OnTube(int i)
        {
            var x = Min.X + i * h;
            return x >= 0 && x <= Tube.Length;
        }

        // Y and Z dexels see the same cross-section at every x on the Tube, so they share one array along X.
        var gy = new float[]?[nx * nz];
        for (var k = 0; k < nz; k++)
        {
            var z = Min.Z + k * h;
            var material = Intervals(y => InWall(y, z), Min.Y, Extent(1), h / 4);
            for (var i = 0; i < nx; i++) gy[k * nx + i] = OnTube(i) ? material : null;
        }
        var gz = new float[]?[nx * ny];
        for (var j = 0; j < ny; j++)
        {
            var y = Min.Y + j * h;
            var material = Intervals(z => InWall(y, z), Min.Z, Extent(2), h / 4);
            for (var i = 0; i < nx; i++) gz[j * nx + i] = OnTube(i) ? material : null;
        }

        _grids[0] = ToBlocks(gx);
        _grids[1] = ToBlocks(gy);
        _grids[2] = ToBlocks(gz);
    }

    private Block[] ToBlocks(float[]?[] dexels)
    {
        var blocks = new Block[(dexels.Length + BlockMask) >> BlockShift];
        for (var b = 0; b < blocks.Length; b++)
        {
            var chunk = new float[]?[1 << BlockShift];
            var start = b << BlockShift;
            Array.Copy(dexels, start, chunk, 0, Math.Min(chunk.Length, dexels.Length - start));
            blocks[b] = new Block(chunk, _generation);
        }
        return blocks;
    }

    private static float[]? Clip(float[] interval, double length)
    {
        var s = Math.Max(0f, interval[0]);
        var e = Math.Min((float)length, interval[1]);
        return e > s ? [s, e] : null;
    }

    /// <summary>
    /// Intervals of distance from <paramref name="start"/> over <paramref name="length"/> where
    /// <paramref name="isMaterial"/> holds, found by sampling at <paramref name="step"/> and bisecting the changes.
    /// </summary>
    private static float[]? Intervals(Func<double, bool> isMaterial, double start, double length, double step)
    {
        var ends = new List<float>();
        var previous = isMaterial(start);
        if (previous) ends.Add(0);
        var count = (int)Math.Ceiling(length / step);
        var previousS = 0.0;
        for (var n = 1; n <= count; n++)
        {
            var s = Math.Min(length, n * step);
            var current = isMaterial(start + s);
            if (current != previous)
            {
                double lo = previousS, hi = s;
                for (var it = 0; it < 40; it++)
                {
                    var mid = (lo + hi) / 2;
                    if (isMaterial(start + mid) == previous) lo = mid;
                    else hi = mid;
                }
                ends.Add((float)((lo + hi) / 2));
            }
            previous = current;
            previousS = s;
        }
        if (previous) ends.Add((float)length);
        return ends.Count == 0 ? null : ends.ToArray();
    }

    internal sealed class Block(float[]?[] dexels, int generation)
    {
        public float[]?[] Dexels { get; } = dexels;

        public int Generation { get; } = generation;
    }

    /// <summary>The finite tool cylinder in lattice coordinates (relative to the first lattice point).</summary>
    private readonly struct Cylinder(double[] tip, double[] axis, double radius, double length)
    {
        /// <summary>
        /// The interval of the ray along <paramref name="a"/> through the point with coordinate
        /// <paramref name="c1"/> on axis <paramref name="a1"/> and <paramref name="c2"/> on <paramref name="a2"/>
        /// (0 on <paramref name="a"/>) that lies in the cylinder.
        /// </summary>
        public bool RayInterval(int a, int a1, double c1, int a2, double c2, out double t0, out double t1)
        {
            t0 = double.NegativeInfinity;
            t1 = double.PositiveInfinity;
            var wa = -tip[a];
            var w1 = c1 - tip[a1];
            var w2 = c2 - tip[a2];
            var s0 = wa * axis[a] + w1 * axis[a1] + w2 * axis[a2];
            var pa = wa - axis[a] * s0;
            var p1 = w1 - axis[a1] * s0;
            var p2 = w2 - axis[a2] * s0;
            var ua = axis[a];
            var quadratic = 1 - ua * ua;
            var half = pa;
            var constant = pa * pa + p1 * p1 + p2 * p2 - radius * radius;
            if (quadratic < 1e-12)
            {
                if (constant > 0) return false;
            }
            else
            {
                var discriminant = half * half - quadratic * constant;
                if (discriminant < 0) return false;
                var root = Math.Sqrt(discriminant);
                t0 = (-half - root) / quadratic;
                t1 = (-half + root) / quadratic;
            }
            if (Math.Abs(ua) < 1e-12)
            {
                if (s0 < 0 || s0 > length) return false;
            }
            else
            {
                var ta = -s0 / ua;
                var tb = (length - s0) / ua;
                if (ta > tb) (ta, tb) = (tb, ta);
                t0 = Math.Max(t0, ta);
                t1 = Math.Min(t1, tb);
            }
            return t1 > t0;
        }
    }
}

/// <summary>A snapshot of a <see cref="TriDexelStock"/>; blocks unchanged since are shared, not copied.</summary>
public sealed class StockCheckpoint
{
    internal StockCheckpoint(TriDexelStock owner, TriDexelStock.Block[][] grids)
    {
        Owner = owner;
        Grids = grids;
    }

    internal TriDexelStock Owner { get; }

    internal TriDexelStock.Block[][] Grids { get; }
}
