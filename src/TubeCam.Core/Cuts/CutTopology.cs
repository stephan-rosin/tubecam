using TubeCam.Core.Diagnostics;
using TubeCam.Core.Geometry;
using TubeCam.Core.Tubes;

namespace TubeCam.Core.Cuts;

/// <summary>
/// How the Wall Faces of a Cut hang together: side-by-side neighbours across Corners, stacked faces across Wall
/// Kinks, a consistent orientation with the Part on the left, the Rulings of each face and its clearance flags.
/// </summary>
internal sealed class CutTopology
{
    private readonly int[] _outerPartner;
    private readonly int[] _innerPartner;
    private readonly bool[] _reversed;

    private CutTopology(
        int[] outerPartner,
        int[] innerPartner,
        bool[] reversed,
        List<(int Upper, int Lower, bool SameDirection)> stacks,
        FaceRulings[] faces)
    {
        _outerPartner = outerPartner;
        _innerPartner = innerPartner;
        _reversed = reversed;
        Faces = faces;
        WallKinks = stacks.Select(s => new WallKink(s.Upper, s.Lower)).OrderBy(k => k.UpperFace).ThenBy(k => k.LowerFace).ToArray();
    }

    /// <summary>The Rulings of every Wall Face by index, oriented with the Part on the left, starting at parameter 0.</summary>
    public FaceRulings[] Faces { get; }

    public IReadOnlyList<WallKink> WallKinks { get; }

    /// <param name="joinTolerance">Distance within which boundaries sampled from separate curves coincide.</param>
    public static Result<CutTopology> Analyse(Tube tube, IReadOnlyList<WallFace> wallFaces, double joinTolerance)
    {
        var count = wallFaces.Count;
        var outerOnRim = wallFaces.Select(f => OnContour(tube.Outer, f.Outer.Points, joinTolerance)).ToArray();
        var innerOnRim = wallFaces.Select(f => OnContour(tube.Inner, f.Inner.Points, joinTolerance)).ToArray();
        var outerPartner = Pair(wallFaces, joinTolerance, inner: false);
        var innerPartner = Pair(wallFaces, joinTolerance, inner: true);
        var stacks = Stacks(wallFaces, outerOnRim, innerOnRim, joinTolerance);

        if (KinkGap(wallFaces, outerOnRim, innerOnRim, stacks, joinTolerance) is { } kinkGap) return Result<CutTopology>.Failure(kinkGap);
        if (LateralGap(tube, wallFaces, outerPartner, innerPartner, joinTolerance) is { } lateralGap) return Result<CutTopology>.Failure(lateralGap);

        var reversed = Orient(count, outerPartner, innerPartner, stacks);
        if (reversed is null) return Result<CutTopology>.Failure(CutErrors.MoreThanOneWallRegion);

        var oriented = Enumerable.Range(0, count).Select(i => reversed[i] ? wallFaces[i].Reversed() : wallFaces[i]).ToList();
        if (OpeningLiesLeft(tube, RimLoop(count, outerOnRim, outerPartner, reversed, oriented)))
        {
            for (var i = 0; i < count; i++) reversed[i] = !reversed[i];
            oriented = Enumerable.Range(0, count).Select(i => reversed[i] ? wallFaces[i].Reversed() : wallFaces[i]).ToList();
        }

        var faces = new FaceRulings[count];
        for (var i = 0; i < count; i++)
        {
            var face = oriented[i];
            var (start, end) = reversed[i] ? (2 * i + 1, 2 * i) : (2 * i, 2 * i + 1);
            var inner = face.IsPlanar
                ? PlanarRulings.InnerEnds(tube, face, HasPartner(start), HasPartner(end))
                : face.Inner.Points;
            faces[i] = new FaceRulings(i, face.Outer.Points, inner, 0);
        }

        foreach (var (upper, lower, _) in stacks)
        {
            faces[upper].BelowInner.Add(faces[lower]);
            faces[lower].AboveOuter.Add(faces[upper]);
        }
        foreach (var face in faces) face.Classify(joinTolerance);

        return Result<CutTopology>.Success(new CutTopology(outerPartner, innerPartner, reversed, stacks, faces));

        bool HasPartner(int end) => outerPartner[end] >= 0 || innerPartner[end] >= 0;
    }

    /// <summary>
    /// The chain through the given faces in their side-by-side order, or null if they do not form one path or one
    /// cycle of neighbours.
    /// </summary>
    public CutChain? Chain(IReadOnlyList<int> indices, double cornerAngleTolerance)
    {
        var selected = indices.ToHashSet();
        if (selected.Count != indices.Count) return null;

        var next = new Dictionary<int, List<int>>();
        var previous = indices.ToDictionary(i => i, _ => new List<int>());
        foreach (var a in indices)
        {
            next[a] = Successors(a).Where(selected.Contains).Distinct().ToList();
            if (next[a].Count > 1) return null;
        }
        foreach (var a in indices)
            foreach (var b in next[a])
                previous[b].Add(a);
        if (previous.Values.Any(p => p.Count > 1)) return null;

        var heads = indices.Where(i => previous[i].Count == 0).ToList();
        var isClosed = heads.Count == 0;
        if (heads.Count > 1) return null;
        var first = isClosed ? indices.Min() : heads[0];

        var order = new List<int>();
        for (var face = first; ;)
        {
            order.Add(face);
            if (next[face].Count == 0 || next[face][0] == first) break;
            face = next[face][0];
            if (order.Count > indices.Count) return null;
        }
        if (order.Count != indices.Count) return null;
        if (isClosed && next[order[^1]].SingleOrDefault(-1) != first) return null;

        var rulings = new List<FaceRulings>();
        var start = 0.0;
        foreach (var index in order)
        {
            var face = Faces[index].WithStart(start);
            rulings.Add(face);
            start = face.End;
        }
        return new CutChain(rulings, isClosed, cornerAngleTolerance);
    }

    /// <summary>Faces whose oriented start meets the oriented end of face <paramref name="face"/>.</summary>
    private IEnumerable<int> Successors(int face)
    {
        var end = _reversed[face] ? 2 * face : 2 * face + 1;
        foreach (var partner in new[] { _outerPartner[end], _innerPartner[end] })
        {
            if (partner < 0) continue;
            var other = partner / 2;
            var otherStart = _reversed[other] ? 2 * other + 1 : 2 * other;
            if (partner == otherStart) yield return other;
        }
    }

    private static bool OnContour(TubeContour contour, IReadOnlyList<Point> points, double tolerance) =>
        points.All(p => Math.Abs(contour.SignedDistance(p)) <= tolerance);

    private static (Point Outer, Point Inner) EndPoints(IReadOnlyList<WallFace> faces, int end)
    {
        var face = faces[end / 2];
        return end % 2 == 0 ? (face.Outer.Points[0], face.Inner.Points[0]) : (face.Outer.Points[^1], face.Inner.Points[^1]);
    }

    /// <summary>
    /// End 2i is the start of face i, end 2i + 1 its end. Returns for every end the end whose outer (or inner) point
    /// coincides with its own, or −1; the closest pairs are joined first. Side-by-side faces of one band share both
    /// points; a face beside two stacked faces shares its outer point with the upper and its inner point with the
    /// lower one.
    /// </summary>
    private static int[] Pair(IReadOnlyList<WallFace> faces, double joinTolerance, bool inner)
    {
        var count = 2 * faces.Count;
        Point At(int end) => inner ? EndPoints(faces, end).Inner : EndPoints(faces, end).Outer;
        var candidates = new List<(double Distance, int A, int B)>();
        for (var a = 0; a < count; a++)
            for (var b = a + 1; b < count; b++)
            {
                var distance = At(a).DistanceTo(At(b));
                if (distance <= joinTolerance) candidates.Add((distance, a, b));
            }

        var partner = Enumerable.Repeat(-1, count).ToArray();
        foreach (var (_, a, b) in candidates.OrderBy(c => c.Distance))
        {
            if (partner[a] >= 0 || partner[b] >= 0) continue;
            partner[a] = b;
            partner[b] = a;
        }
        return partner;
    }

    /// <summary>Pairs of faces where the inner boundary of the upper runs along the outer boundary of the lower.</summary>
    private static List<(int Upper, int Lower, bool SameDirection)> Stacks(
        IReadOnlyList<WallFace> faces, bool[] outerOnRim, bool[] innerOnRim, double joinTolerance)
    {
        var stacks = new List<(int Upper, int Lower, bool SameDirection)>();
        for (var upper = 0; upper < faces.Count; upper++)
        {
            if (innerOnRim[upper]) continue;
            for (var lower = 0; lower < faces.Count; lower++)
            {
                if (lower == upper || outerOnRim[lower]) continue;
                var kink = faces[upper].Inner;
                var shared = faces[lower].Outer.Points
                    .Select((p, k) => (Point: p, Index: k))
                    .Where(p => kink.ClosestPoint(p.Point).DistanceTo(p.Point) <= joinTolerance)
                    .ToList();
                if (shared.Count < 2 || Spread(shared.Select(s => s.Point)) <= joinTolerance)
                    continue;

                var middle = shared[shared.Count / 2].Index;
                var lowerPoints = faces[lower].Outer.Points;
                var along = middle + 1 < lowerPoints.Count ? lowerPoints[middle + 1] - lowerPoints[middle] : lowerPoints[middle] - lowerPoints[middle - 1];
                var t = kink.ClosestParameter(lowerPoints[middle]);
                var segment = kink.Segment(Math.Min((int)Math.Floor(t), kink.SegmentCount - 1));
                stacks.Add((upper, lower, along.Dot(segment.Direction) > 0));
            }
        }
        return stacks;
    }

    private static double Spread(IEnumerable<Point> points)
    {
        var list = points.ToList();
        return list.Max(p => p.DistanceTo(list[0]));
    }

    /// <summary>A point of a Wall Kink boundary that no stacked face covers, as a gap error.</summary>
    private static Diagnostic? KinkGap(
        IReadOnlyList<WallFace> faces,
        bool[] outerOnRim,
        bool[] innerOnRim,
        List<(int Upper, int Lower, bool SameDirection)> stacks,
        double joinTolerance)
    {
        for (var i = 0; i < faces.Count; i++)
        {
            if (!innerOnRim[i])
            {
                var below = stacks.Where(s => s.Upper == i).Select(s => faces[s.Lower].Outer).ToList();
                if (Uncovered(faces[i].Inner, below) is { } point) return CutErrors.NotGapFreeBand(i, point);
            }
            if (!outerOnRim[i])
            {
                var above = stacks.Where(s => s.Lower == i).Select(s => faces[s.Upper].Inner).ToList();
                if (Uncovered(faces[i].Outer, above) is { } point) return CutErrors.NotGapFreeBand(i, point);
            }
        }
        return null;

        Point? Uncovered(Polyline boundary, List<Polyline> others)
        {
            foreach (var p in boundary.Points)
                if (!others.Any(o => o.ClosestPoint(p).DistanceTo(p) <= joinTolerance)) return p;
            return null;
        }
    }

    /// <summary>
    /// An end without a neighbour where it needs one, as a gap error: a free end must lie on a Tube end face, or be
    /// the end of a Wall Kink continued by the face stacked on the other side of it.
    /// </summary>
    private static Diagnostic? LateralGap(
        Tube tube, IReadOnlyList<WallFace> faces, int[] outerPartner, int[] innerPartner, double joinTolerance)
    {
        for (var end = 0; end < outerPartner.Length; end++)
        {
            var (outer, inner) = EndPoints(faces, end);
            var face = end / 2;
            if (outerPartner[end] < 0 && !OnEndFace(tube, outer, joinTolerance) && !Continued(outer, f => EndPoints(faces, f).Inner))
                return CutErrors.NotGapFreeBand(face, outer);
            if (innerPartner[end] < 0 && !OnEndFace(tube, inner, joinTolerance) && !Continued(inner, f => EndPoints(faces, f).Outer))
                return CutErrors.NotGapFreeBand(face, inner);

            bool Continued(Point p, Func<int, Point> other) =>
                !OnContour(tube.Outer, [p], joinTolerance) && !OnContour(tube.Inner, [p], joinTolerance)
                && Enumerable.Range(0, outerPartner.Length).Any(f => f / 2 != face && other(f).DistanceTo(p) <= joinTolerance);
        }
        return null;
    }

    private static bool OnEndFace(Tube tube, Point point, double tolerance)
    {
        var along = (point - tube.Frame.Origin).Dot(tube.Frame.XAxis);
        return Math.Abs(along) <= tolerance || Math.Abs(along - tube.Length) <= tolerance;
    }

    /// <summary>
    /// Which faces to turn round so neighbours run on in one direction: an end meets the start of the face beside
    /// it, and stacked faces run the same way along their Wall Kink. Null if not all faces hang together.
    /// </summary>
    private static bool[]? Orient(int count, int[] outerPartner, int[] innerPartner, List<(int Upper, int Lower, bool SameDirection)> stacks)
    {
        var reversed = new bool?[count];
        reversed[0] = false;
        var queue = new Queue<int>([0]);
        while (queue.Count > 0)
        {
            var a = queue.Dequeue();
            var links = new List<(int Face, bool Reversed)>();
            foreach (var end in new[] { 2 * a, 2 * a + 1 })
                foreach (var partner in new[] { outerPartner[end], innerPartner[end] })
                    if (partner >= 0)
                        links.Add((partner / 2, end % 2 == partner % 2 ? !reversed[a]!.Value : reversed[a]!.Value));
            foreach (var (upper, lower, same) in stacks)
            {
                if (upper == a) links.Add((lower, same ? reversed[a]!.Value : !reversed[a]!.Value));
                if (lower == a) links.Add((upper, same ? reversed[a]!.Value : !reversed[a]!.Value));
            }
            foreach (var (face, turned) in links)
            {
                if (reversed[face] is not null) continue;
                reversed[face] = turned;
                queue.Enqueue(face);
            }
        }
        return reversed.Any(r => r is null) ? null : reversed.Select(r => r!.Value).ToArray();
    }

    /// <summary>
    /// The outer boundaries of the faces on the Outer Rim, in the order they follow each other, starting at a free
    /// end if the rim is open.
    /// </summary>
    private static List<Point> RimLoop(int count, bool[] outerOnRim, int[] outerPartner, bool[] reversed, List<WallFace> oriented)
    {
        int Start(int f) => reversed[f] ? 2 * f + 1 : 2 * f;
        int End(int f) => reversed[f] ? 2 * f : 2 * f + 1;
        var rim = Enumerable.Range(0, count).Where(f => outerOnRim[f]).ToList();
        if (rim.Count == 0) return [];
        var first = rim.FirstOrDefault(f => outerPartner[Start(f)] < 0 || !outerOnRim[outerPartner[Start(f)] / 2], rim[0]);

        var points = new List<Point>();
        var visited = new HashSet<int>();
        for (var face = first; visited.Add(face);)
        {
            points.AddRange(oriented[face].Outer.Points);
            var partner = outerPartner[End(face)];
            if (partner < 0 || !outerOnRim[partner / 2]) break;
            face = partner / 2;
        }
        return points;
    }

    /// <summary>
    /// Whether the opening lies to the left of the outer boundary, seen from outside. Measured as the signed area
    /// in (angle around the axis, position along the axis), which is right-handed seen from outside; an open
    /// boundary is closed along the end face it starts and ends on, which bounds the opening of a notch.
    /// </summary>
    private static bool OpeningLiesLeft(Tube tube, IReadOnlyList<Point> outer)
    {
        var previous = double.NaN;
        var unwrapped = 0.0;
        var coordinates = new List<(double Angle, double Along)>();
        foreach (var point in outer)
        {
            var angle = tube.Outer.ClosestParameter(point);
            if (!double.IsNaN(previous))
            {
                var step = angle - previous;
                step -= 2 * Math.PI * Math.Round(step / (2 * Math.PI));
                unwrapped += step;
            }
            else
            {
                unwrapped = angle;
            }
            previous = angle;
            coordinates.Add((unwrapped, (point - tube.Frame.Origin).Dot(tube.Frame.XAxis)));
        }

        var area = 0.0;
        for (var k = 0; k < coordinates.Count; k++)
        {
            var (a, b) = (coordinates[k], coordinates[(k + 1) % coordinates.Count]);
            area += a.Angle * b.Along - b.Angle * a.Along;
        }
        return area > 0;
    }
}
