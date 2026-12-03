using TubeCam.Core.Geometry;
using TubeCam.Core.Tubes;

namespace TubeCam.Core.Parts;

/// <summary>How deep a tool cylinder enters the Part (positive) or how far it stays clear of it (negative), and where.</summary>
public readonly record struct PartPenetration(double Depth, Point Location);

/// <summary>
/// The material that must remain: the Tube minus all Cut Bodies. Built from one closed triangle mesh, or composed
/// from the analytic Tube and the Cut Body meshes when the Brep boolean fails.
/// </summary>
public sealed class Part
{
    /// <summary>Clearances up to this distance (mm) are measured; larger ones are reported as this distance.</summary>
    public const double DefaultSearchDistance = 5;

    /// <summary>Chord error of the composed Tube surfaces (mm), as for the meshed Brep.</summary>
    private const double ChordTolerance = 0.005;

    /// <summary>Length of the Tube surface triangles along the axis (mm), so trimming stays local.</summary>
    private const double RingSpacing = 2;

    /// <summary>
    /// Size (mm) below which a composed surface triangle straddling a Cut Body boundary is no longer split; it is kept
    /// if any of its corners or its centre is Part surface, so the Part grows by at most this much, which errs
    /// towards reporting a Gouge. Equal to the chord tolerance, as the meshed Brep would deviate.
    /// </summary>
    private const double TrimSize = ChordTolerance;

    /// <summary>Size (mm) from which a piece is cut along the zero line of its keep function once that is linear.</summary>
    private const double LinearSize = 0.25;

    /// <summary>
    /// Largest difference (mm) between the keep function and its linear interpolation at the edge middles and the
    /// centre for a piece to count as linear; well inside <see cref="TrimSize"/>, by which the cut is moved outward.
    /// </summary>
    private const double LinearityTolerance = 0.0005;

    // Three directions that are not parallel to any axis or diagonal; the majority survives a grazing ray.
    private static readonly Vector[] RayDirections =
    [
        new Vector(0.5773, 0.5779, 0.5768).Unitize(),
        new Vector(-0.6157, 0.2893, 0.7329).Unitize(),
        new Vector(0.1371, -0.8812, 0.4523).Unitize(),
    ];

    private readonly TriangleMesh _surface;
    private readonly Func<Point, bool> _contains;

    private Part(TriangleMesh surface, Func<Point, bool> contains)
    {
        _surface = surface;
        _contains = contains;
    }

    /// <summary>A Part bounded by one closed triangle mesh.</summary>
    public static Part FromMesh(TriangleMesh mesh) => new(mesh, p => IsInside(mesh, p));

    /// <summary>
    /// The Part as the material inside the Tube wall and not inside any Cut Body, for when the Brep boolean fails.
    /// Its surface is the Tube surface outside the Cut Bodies and the Cut Body surfaces inside the wall, trimmed
    /// once here; the trimmed surface lies at most <see cref="TrimSize"/> outside the exact one.
    /// </summary>
    /// <param name="cutBodies">Closed meshes of the Cut Bodies.</param>
    public static Part Compose(Tube tube, IReadOnlyList<TriangleMesh> cutBodies)
    {
        var bodies = cutBodies.Where(b => b.TriangleCount > 0).ToList();
        double OutsideBodies(Point p, TriangleMesh? except)
        {
            var keep = double.PositiveInfinity;
            foreach (var body in bodies)
            {
                if (body == except || !body.BoundingBox.Inflate(keep).Contains(p) && keep < double.PositiveInfinity) continue;
                var distance = body.Tree.ClosestPoint(p).Distance;
                keep = Math.Min(keep, IsInside(body, p) ? -distance : distance);
            }
            return keep;
        }

        var tubeMesh = TubeMesh(tube);
        var work = new List<(Triangle Triangle, Func<Point, double>? Keep)>();
        for (var i = 0; i < tubeMesh.TriangleCount; i++)
        {
            var triangle = tubeMesh.Triangle(i);
            var box = triangle.BoundingBox;
            work.Add((triangle, bodies.Any(b => b.BoundingBox.Intersects(box)) ? p => OutsideBodies(p, null) : null));
        }
        foreach (var body in bodies)
        {
            // Where Cut Bodies overlap, a body's surface inside another body bounds no Part.
            double Keep(Point p) => Math.Min(WallDistance(tube, p), OutsideBodies(p, body));
            for (var i = 0; i < body.TriangleCount; i++) work.Add((body.Triangle(i), Keep));
        }

        var pieces = new List<Triangle>[work.Count];
        Parallel.For(0, work.Count, i =>
        {
            var (triangle, keep) = work[i];
            pieces[i] = keep is null ? [triangle] : Trim(triangle, keep);
        });
        var kept = pieces.SelectMany(p => p).ToList();
        return new Part(Soup(kept), p => tube.IsInsideWall(p) && !bodies.Any(b => IsInside(b, p)));
    }

    /// <summary>The Part's surface triangles; the Clearing shadow map evaluates the Part function on them in batch.</summary>
    internal TriangleMesh Surface => _surface;

    /// <summary>Whether the point lies in the Part material.</summary>
    public bool Contains(Point point) => _contains(point);

    /// <summary>
    /// The largest depth of Part material inside a flat end mill: over all Part points within the cylinder of
    /// <paramref name="radius"/> from the tip back along the axis by <paramref name="length"/>, the distance each
    /// would have to move to leave through the flank or the tip disc. Negative values are the clearance between
    /// cylinder and Part, at most <paramref name="searchDistance"/>; they are exact beside the flank and below the
    /// tip disc, and may understate the clearance diagonally off the rim of the tip disc.
    /// </summary>
    /// <param name="axis">The tool axis pointing into the material, as the Z axis of a Toolpath Plane.</param>
    public PartPenetration Penetration(
        Point tip, Vector axis, double radius, double length, double searchDistance = DefaultSearchDistance)
    {
        if (!(radius > 0)) throw new ArgumentOutOfRangeException(nameof(radius), radius, "The radius must be positive.");
        if (!(length > 0)) throw new ArgumentOutOfRangeException(nameof(length), length, "The length must be positive.");

        var cylinder = new ToolCylinder(tip, axis, radius, length);
        var floor = -Math.Abs(searchDistance);
        var found = Deepest(cylinder, floor) ?? new PartPenetration(floor, tip);

        // No Part surface reaches the core of the tool, so the tool is either wholly inside or the core is clear.
        if (found.Depth < cylinder.MaxDepth && _contains(cylinder.Core))
            return new PartPenetration(cylinder.MaxDepth, cylinder.Core);
        return found;
    }

    /// <summary>
    /// The penetration if it exceeds <paramref name="threshold"/>, else null. Faster than
    /// <see cref="Penetration"/> because nothing at or below the threshold is resolved.
    /// </summary>
    internal PartPenetration? PenetrationAbove(Point tip, Vector axis, double radius, double length, double threshold)
    {
        var cylinder = new ToolCylinder(tip, axis, radius, length);
        if (Deepest(cylinder, threshold) is { } found) return found;
        return threshold < cylinder.MaxDepth && _contains(cylinder.Core)
            ? new PartPenetration(cylinder.MaxDepth, cylinder.Core)
            : null;
    }

    /// <summary>The deepest surface point, searched best first through the bounding-volume tree.</summary>
    private PartPenetration? Deepest(ToolCylinder cylinder, double floor)
    {
        var found = _surface.Tree.Maximum(
            cylinder.UpperBound,
            index => cylinder.MaxOver(_surface.Triangle(index), floor),
            floor);
        return found is { } f ? new PartPenetration(f.Value, f.Location) : null;
    }

    /// <summary>
    /// The part of the triangle where <paramref name="keep"/> is not negative. <paramref name="keep"/> is a signed
    /// lower bound of the distance to where its sign changes. Pieces where the sign changes are split until they
    /// are small and <paramref name="keep"/> is linear over them, then cut along its interpolated zero line moved
    /// outward by <see cref="TrimSize"/>; where it never becomes linear (at a corner of a Cut Body) they are split
    /// down to <see cref="TrimSize"/> and kept whole if any corner or the centre is kept.
    /// </summary>
    private static List<Triangle> Trim(Triangle triangle, Func<Point, double> keep)
    {
        var kept = new List<Triangle>();
        // Neighbouring pieces share corners; evaluate each corner once.
        var known = new Dictionary<Point, double>();
        double Keep(Point p)
        {
            if (!known.TryGetValue(p, out var value)) known[p] = value = keep(p);
            return value;
        }

        var stack = new Stack<Triangle>();
        stack.Push(triangle);
        while (stack.Count > 0)
        {
            var t = stack.Pop();
            var size = Math.Max((t.B - t.A).Length, Math.Max((t.C - t.B).Length, (t.A - t.C).Length));
            var (ka, kb, kc) = (Keep(t.A), Keep(t.B), Keep(t.C));
            // Every point of the triangle lies within its longest edge of each corner.
            if (Math.Min(ka, Math.Min(kb, kc)) > size)
            {
                kept.Add(t);
                continue;
            }
            if (Math.Max(ka, Math.Max(kb, kc)) < -size) continue;

            var ab = Point.Interpolate(t.A, t.B, 0.5);
            var bc = Point.Interpolate(t.B, t.C, 0.5);
            var ca = Point.Interpolate(t.C, t.A, 0.5);
            if (size <= LinearSize
                && IsLinear(Keep(ab), (ka + kb) / 2)
                && IsLinear(Keep(bc), (kb + kc) / 2)
                && IsLinear(Keep(ca), (kc + ka) / 2)
                && IsLinear(keep(Centre(t)), (ka + kb + kc) / 3))
            {
                CutAlongZero(t, ka + TrimSize, kb + TrimSize, kc + TrimSize, kept);
                continue;
            }
            if (size <= TrimSize)
            {
                if (Math.Max(ka, Math.Max(kb, kc)) >= 0 || keep(Centre(t)) >= 0) kept.Add(t);
                continue;
            }

            stack.Push(new Triangle(t.A, ab, ca));
            stack.Push(new Triangle(ab, t.B, bc));
            stack.Push(new Triangle(ca, bc, t.C));
            stack.Push(new Triangle(ab, bc, ca));
        }
        return kept;
    }

    private static bool IsLinear(double value, double interpolated) => Math.Abs(value - interpolated) <= LinearityTolerance;

    /// <summary>Adds the part of the triangle where the linear interpolation of the corner values is not negative.</summary>
    private static void CutAlongZero(Triangle t, double va, double vb, double vc, List<Triangle> kept)
    {
        var corners = new[] { (t.A, va), (t.B, vb), (t.C, vc) };
        var polygon = new List<Point>(4);
        for (var i = 0; i < 3; i++)
        {
            var (p, vp) = corners[i];
            var (q, vq) = corners[(i + 1) % 3];
            if (vp >= 0) polygon.Add(p);
            if (vp >= 0 != vq >= 0) polygon.Add(Point.Interpolate(p, q, vp / (vp - vq)));
        }
        for (var i = 1; i < polygon.Count - 1; i++) kept.Add(new Triangle(polygon[0], polygon[i], polygon[i + 1]));
    }

    private static TriangleMesh Soup(IReadOnlyList<Triangle> triangles) => new(
        triangles.SelectMany(t => new[] { t.A, t.B, t.C }),
        Enumerable.Range(0, triangles.Count).Select(i => (3 * i, 3 * i + 1, 3 * i + 2)));

    private static Point Centre(Triangle t) =>
        new((t.A.X + t.B.X + t.C.X) / 3, (t.A.Y + t.B.Y + t.C.Y) / 3, (t.A.Z + t.B.Z + t.C.Z) / 3);

    /// <summary>Ray parity, decided by the majority of three rays so one grazing an edge cannot flip the answer.</summary>
    private static bool IsInside(TriangleMesh mesh, Point point)
    {
        if (mesh.TriangleCount == 0 || !mesh.BoundingBox.Contains(point)) return false;
        var votes = RayDirections.Count(d => mesh.Tree.Raycast(point, d).Count % 2 == 1);
        return votes >= 2;
    }

    /// <summary>A signed lower bound of the distance to the wall's boundary, positive inside the wall.</summary>
    private static double WallDistance(Tube tube, Point p)
    {
        var along = (p - tube.Frame.Origin).Dot(tube.Frame.XAxis);
        return Math.Min(
            Math.Min(-tube.Outer.SignedDistance(p), tube.Inner.SignedDistance(p)),
            Math.Min(along, tube.Length - along));
    }

    /// <summary>Outer and inner surface and both end faces of the Tube, with corners on the exact contours.</summary>
    private static TriangleMesh TubeMesh(Tube tube)
    {
        var count = SampleCount(tube.Outer, tube.Inner);
        var outer = tube.Outer.Sample(count);
        var inner = tube.Inner.Sample(count);
        var rings = Math.Max(1, (int)Math.Ceiling(tube.Length / RingSpacing));
        var x = tube.Frame.XAxis;

        var vertices = new List<Point>();
        for (var j = 0; j <= rings; j++)
        {
            var shift = x * (tube.Length * j / rings);
            vertices.AddRange(outer.Select(p => p + shift));
            vertices.AddRange(inner.Select(p => p + shift));
        }
        int Outer(int ring, int k) => ring * 2 * count + k % count;
        int Inner(int ring, int k) => ring * 2 * count + count + k % count;

        var faces = new List<(int, int, int)>();
        for (var j = 0; j < rings; j++)
            for (var k = 0; k < count; k++)
            {
                faces.Add((Outer(j, k), Outer(j, k + 1), Outer(j + 1, k + 1)));
                faces.Add((Outer(j, k), Outer(j + 1, k + 1), Outer(j + 1, k)));
                faces.Add((Inner(j, k), Inner(j + 1, k + 1), Inner(j, k + 1)));
                faces.Add((Inner(j, k), Inner(j + 1, k), Inner(j + 1, k + 1)));
            }
        foreach (var j in new[] { 0, rings })
            for (var k = 0; k < count; k++)
            {
                faces.Add((Outer(j, k), Inner(j, k), Inner(j, k + 1)));
                faces.Add((Outer(j, k), Inner(j, k + 1), Outer(j, k + 1)));
            }
        return new TriangleMesh(vertices, faces);
    }

    /// <summary>The fewest samples (doubling from 64) whose chords stay within the chord tolerance on both contours.</summary>
    private static int SampleCount(TubeContour outer, TubeContour inner)
    {
        for (var count = 64; ; count *= 2)
        {
            if (count >= 1 << 16 || ChordError(outer, count) <= ChordTolerance && ChordError(inner, count) <= ChordTolerance)
                return count;
        }
    }

    private static double ChordError(TubeContour contour, int count)
    {
        var points = contour.Sample(count);
        var worst = 0.0;
        for (var k = 0; k < count; k++)
        {
            var middle = Point.Interpolate(points[k], points[(k + 1) % count], 0.5);
            worst = Math.Max(worst, Math.Abs(contour.SignedDistance(middle)));
        }
        return worst;
    }
}
