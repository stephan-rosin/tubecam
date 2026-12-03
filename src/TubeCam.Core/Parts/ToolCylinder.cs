using TubeCam.Core.Geometry;

namespace TubeCam.Core.Parts;

/// <summary>
/// The tool as a cylinder from the tip back towards the holder, with the depth of a point inside it: the distance it
/// would have to move to leave through the flank or the tip disc, min(R − r, h). Outside the cylinder the same
/// formula is negative and its magnitude never exceeds the true clearance, so clearances err on the safe side.
/// </summary>
internal readonly struct ToolCylinder
{
    private const double BisectionResolution = 1e-7;

    private readonly Point _tip;
    private readonly Vector _up;
    private readonly Vector _e1;
    private readonly Vector _e2;

    /// <param name="axis">The tool axis pointing into the material, from the holder towards the tip.</param>
    public ToolCylinder(Point tip, Vector axis, double radius, double length)
    {
        _tip = tip;
        _up = -axis.Unitize();
        _e1 = _up.Perpendicular();
        _e2 = _up.Cross(_e1);
        Radius = radius;
        Length = length;
    }

    public double Radius { get; }

    public double Length { get; }

    /// <summary>The largest depth any point of the cylinder can have.</summary>
    public double MaxDepth => Math.Min(Radius, Length);

    /// <summary>The point on the axis where the depth reaches <see cref="MaxDepth"/>.</summary>
    public Point Core => _tip + _up * MaxDepth;

    /// <summary>A box around the cylinder grown by <paramref name="margin"/> sideways and below the tip.</summary>
    public BoundingBox Bounds(double margin)
    {
        var a = _tip - _up * margin;
        var b = _tip + _up * Length;
        var r = Radius + margin;
        var grow = new Vector(
            r * Math.Sqrt(Math.Max(0, 1 - _up.X * _up.X)),
            r * Math.Sqrt(Math.Max(0, 1 - _up.Y * _up.Y)),
            r * Math.Sqrt(Math.Max(0, 1 - _up.Z * _up.Z)));
        var box = BoundingBox.Empty.Union(a).Union(b);
        return new BoundingBox(box.Min - grow, box.Max + grow);
    }

    /// <summary>
    /// A cheap upper bound of <see cref="MaxOver"/> over everything inside the box, from its bounding sphere;
    /// negative infinity when the box lies wholly beyond <see cref="Length"/>.
    /// </summary>
    public double UpperBound(BoundingBox box)
    {
        var centre = ToLocal(box.Center);
        var spread = 0.5 * box.Diagonal.Length;
        if (centre.H - spread > Length) return double.NegativeInfinity;
        var nearest = Math.Max(0, Math.Sqrt(centre.X * centre.X + centre.Y * centre.Y) - spread);
        return Math.Min(MaxDepth, Math.Min(Radius - nearest, centre.H + spread));
    }

    /// <summary>
    /// The largest depth over the triangle, ignoring the part beyond <see cref="Length"/>, with where it is reached;
    /// null when it does not exceed <paramref name="floor"/>. The depth is concave, so the largest depth t is found
    /// by bisection on whether the triangle reaches h ≥ t within r ≤ R − t.
    /// </summary>
    public (double Depth, Point Location)? MaxOver(Triangle triangle, double floor)
    {
        var upper = MaxDepth;
        if (floor >= upper) return null;
        Span<Local> corners = [ToLocal(triangle.A), ToLocal(triangle.B), ToLocal(triangle.C)];
        Span<Local> clipped = stackalloc Local[5];
        Span<Local> scratch = stackalloc Local[5];

        if (!Reaches(corners, floor, clipped, scratch, out var location)) return null;
        if (Reaches(corners, upper, clipped, scratch, out var top)) return (upper, ToWorld(top));

        double lo = floor, hi = upper;
        while (hi - lo > BisectionResolution)
        {
            var mid = 0.5 * (lo + hi);
            if (Reaches(corners, mid, clipped, scratch, out var at))
            {
                lo = mid;
                location = at;
            }
            else
            {
                hi = mid;
            }
        }
        return (lo, ToWorld(location));
    }

    private readonly record struct Local(double H, double X, double Y)
    {
        public static Local Lerp(Local a, Local b, double t) =>
            new(a.H + (b.H - a.H) * t, a.X + (b.X - a.X) * t, a.Y + (b.Y - a.Y) * t);
    }

    private Local ToLocal(Point p)
    {
        var d = p - _tip;
        return new Local(d.Dot(_up), d.Dot(_e1), d.Dot(_e2));
    }

    private Point ToWorld(Local l) => _tip + _up * l.H + _e1 * l.X + _e2 * l.Y;

    /// <summary>Whether some point of the triangle has t ≤ h ≤ L and r ≤ R − t; if so, the one nearest the axis.</summary>
    private bool Reaches(ReadOnlySpan<Local> corners, double t, Span<Local> clipped, Span<Local> scratch, out Local nearest)
    {
        nearest = default;
        var allowed = Radius - t;
        if (allowed < 0) return false;

        var count = Clip(corners, scratch, 1, -t);
        count = Clip(scratch[..count], clipped, -1, Length);
        if (count == 0) return false;

        var polygon = clipped[..count];
        if (ContainsAxis(polygon, out nearest)) return true;

        var best = double.PositiveInfinity;
        for (var i = 0; i < count; i++)
        {
            var a = polygon[i];
            var b = polygon[(i + 1) % count];
            var (dx, dy) = (b.X - a.X, b.Y - a.Y);
            var lengthSquared = dx * dx + dy * dy;
            var s = lengthSquared > 0 ? Math.Clamp(-(a.X * dx + a.Y * dy) / lengthSquared, 0, 1) : 0;
            var q = Local.Lerp(a, b, s);
            var r2 = q.X * q.X + q.Y * q.Y;
            if (r2 < best)
            {
                best = r2;
                nearest = q;
            }
        }
        return Math.Sqrt(best) <= allowed;
    }

    /// <summary>Whether the axis pierces the convex polygon, and where.</summary>
    private static bool ContainsAxis(ReadOnlySpan<Local> polygon, out Local pierce)
    {
        pierce = default;
        if (polygon.Length < 3) return false;
        // Fan triangles of a convex polygon cover it; barycentric coordinates in the projection give the height.
        for (var i = 1; i < polygon.Length - 1; i++)
        {
            var (a, b, c) = (polygon[0], polygon[i], polygon[i + 1]);
            var det = (b.X - a.X) * (c.Y - a.Y) - (c.X - a.X) * (b.Y - a.Y);
            if (Math.Abs(det) < 1e-18) continue;
            var u = ((-a.X) * (c.Y - a.Y) - (c.X - a.X) * (-a.Y)) / det;
            var v = ((b.X - a.X) * (-a.Y) - (-a.X) * (b.Y - a.Y)) / det;
            if (u < 0 || v < 0 || u + v > 1) continue;
            pierce = new Local(a.H + (b.H - a.H) * u + (c.H - a.H) * v, 0, 0);
            return true;
        }
        return false;
    }

    /// <summary>Sutherland–Hodgman against the half-space sign · h + offset ≥ 0.</summary>
    private static int Clip(ReadOnlySpan<Local> input, Span<Local> output, double sign, double offset)
    {
        double Side(Local l) => sign * l.H + offset;

        var count = 0;
        for (var i = 0; i < input.Length; i++)
        {
            var a = input[i];
            var b = input[(i + 1) % input.Length];
            var (sa, sb) = (Side(a), Side(b));
            if (sa >= 0) output[count++] = a;
            if (sa >= 0 != sb >= 0) output[count++] = Local.Lerp(a, b, sa / (sa - sb));
        }
        return count;
    }
}
