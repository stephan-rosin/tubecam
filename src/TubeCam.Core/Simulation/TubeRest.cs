using TubeCam.Core.Geometry;
using TubeCam.Core.Tubes;

namespace TubeCam.Core.Simulation;

/// <summary>
/// The Tube surface (outer, inner and both end faces) outside a box of the Tube Frame, as a triangle mesh in world
/// coordinates. It is open along the box, where the stock mesh takes over.
/// </summary>
internal static class TubeRest
{
    // Chord length of the sampled contours; the sagitta stays below a few thousandths of a millimetre.
    private const double SampleSpacing = 0.5;

    public static TriangleMesh Build(Tube tube, BoundingBox box)
    {
        var frame = tube.Frame;
        var outer = tube.Outer.Sample(SampleCount(tube.Outer)).Select(frame.ToLocal).ToArray();
        var inner = outer
            .Select(p => frame.ToLocal(tube.Inner.ClosestPoint(frame.PointAt(0, p.Y, p.Z))))
            .ToArray();
        var length = tube.Length;
        var vertices = new List<Point>();
        var faces = new List<(int, int, int)>();

        void Add(Point[] quad, Vector facing)
        {
            foreach (var piece in OutsideOf(box, quad)) AddPolygon(piece, facing, vertices, faces, frame);
        }

        var n = outer.Length;
        for (var i = 0; i < n; i++)
        {
            var j = (i + 1) % n;
            Point At(Point p, double x) => new(x, p.Y, p.Z);
            var outward = new Vector(0, outer[i].Y + outer[j].Y, outer[i].Z + outer[j].Z);
            Add([At(outer[i], 0), At(outer[j], 0), At(outer[j], length), At(outer[i], length)], outward);
            Add([At(inner[i], 0), At(inner[j], 0), At(inner[j], length), At(inner[i], length)], -outward);
            Add([At(outer[i], 0), At(outer[j], 0), At(inner[j], 0), At(inner[i], 0)], -Vector.XAxis);
            Add([At(outer[i], length), At(outer[j], length), At(inner[j], length), At(inner[i], length)], Vector.XAxis);
        }
        return new TriangleMesh(vertices, faces);
    }

    private static int SampleCount(TubeContour contour)
    {
        var coarse = contour.Sample(64);
        var perimeter = coarse.Select((p, i) => p.DistanceTo(coarse[(i + 1) % coarse.Count])).Sum();
        return Math.Clamp((int)Math.Ceiling(perimeter / SampleSpacing), 128, 8192);
    }

    /// <summary>
    /// The parts of a convex polygon outside the box: split off what lies below each minimum and above each maximum
    /// in turn; what remains lies inside and is dropped.
    /// </summary>
    private static IEnumerable<List<Point>> OutsideOf(BoundingBox box, Point[] polygon)
    {
        var rest = polygon.ToList();
        for (var axis = 0; axis < 3 && rest.Count >= 3; axis++)
        {
            var (below, above) = Split(rest, axis, Coordinate(box.Min, axis));
            if (below.Count >= 3) yield return below;
            rest = above;
        }
        for (var axis = 0; axis < 3 && rest.Count >= 3; axis++)
        {
            var (below, above) = Split(rest, axis, Coordinate(box.Max, axis));
            if (above.Count >= 3) yield return above;
            rest = below;
        }
    }

    private static (List<Point> Below, List<Point> Above) Split(List<Point> polygon, int axis, double value)
    {
        var below = new List<Point>();
        var above = new List<Point>();
        for (var i = 0; i < polygon.Count; i++)
        {
            var a = polygon[i];
            var b = polygon[(i + 1) % polygon.Count];
            var da = Coordinate(a, axis) - value;
            var db = Coordinate(b, axis) - value;
            if (da <= 0) below.Add(a);
            if (da >= 0) above.Add(a);
            if (da < 0 && db > 0 || da > 0 && db < 0)
            {
                var crossing = Point.Interpolate(a, b, da / (da - db));
                below.Add(crossing);
                above.Add(crossing);
            }
        }
        return (below, above);
    }

    private static void AddPolygon(
        List<Point> polygon, Vector facing, List<Point> vertices, List<(int, int, int)> faces, Plane frame)
    {
        var normal = Vector.Zero;
        for (var i = 1; i + 1 < polygon.Count; i++)
            normal += (polygon[i] - polygon[0]).Cross(polygon[i + 1] - polygon[0]);
        if (normal.Length < 1e-12) return;
        var flip = normal.Dot(facing) < 0;
        var first = vertices.Count;
        vertices.AddRange(polygon.Select(p => frame.PointAt(p.X, p.Y, p.Z)));
        for (var i = 1; i + 1 < polygon.Count; i++)
        {
            // Clipping can put a polygon corner on the line through two others; that fan triangle has no area.
            if ((polygon[i] - polygon[0]).Cross(polygon[i + 1] - polygon[0]).Length < 1e-9) continue;
            faces.Add(flip ? (first, first + i + 1, first + i) : (first, first + i, first + i + 1));
        }
    }

    private static double Coordinate(Point p, int axis) => axis switch
    {
        0 => p.X,
        1 => p.Y,
        _ => p.Z,
    };
}
