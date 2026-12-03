using TubeCam.Core.Diagnostics;
using TubeCam.Core.Geometry;
using TubeCam.Core.Parts;
using TubeCam.Core.Tubes;

namespace TubeCam.Core.Cuts;

/// <summary>
/// A single connected opening through the Tube wall, described by its Wall Faces. The index of a Wall Face is its
/// position in the list the Cut was created from.
/// </summary>
public sealed class Cut
{
    // Rhino's default angle tolerance; normals closer than this across a Corner count as tangent-continuous.
    private const double CornerAngleTolerance = Math.PI / 180;

    private readonly CutChain _chain;

    private Cut(Tube tube, IReadOnlyList<WallFace> wallFaces, CutChain chain, Part? part = null)
    {
        Tube = tube;
        WallFaces = wallFaces;
        _chain = chain;
        Part = part;
    }

    public Tube Tube { get; }

    /// <summary>
    /// The Tube minus all Cut Bodies, shared by every Cut of one Cut component; null until the Part is built.
    /// Operations check their Toolpaths for Gouges against it.
    /// </summary>
    public Part? Part { get; }

    /// <summary>This Cut with the Part it belongs to.</summary>
    public Cut WithPart(Part part) => new(Tube, WallFaces, _chain, part);

    public IReadOnlyList<WallFace> WallFaces { get; }

    /// <summary>The chain of all Wall Faces.</summary>
    public Result<CutChain> Chain() => Result<CutChain>.Success(_chain);

    /// <summary>The middle of the Wall Face's middle Ruling, where its index is shown.</summary>
    public Point WallFaceCenter(int index)
    {
        var face = _chain.Faces.Single(f => f.Index == index);
        return _chain.RulingAt((face.Start + face.End) / 2).PointAt(0.5);
    }

    /// <param name="wallFaces">The Wall Faces in any order and direction.</param>
    /// <param name="tolerance">The document's absolute tolerance in millimetres.</param>
    public static Result<Cut> Create(Tube tube, IReadOnlyList<WallFace> wallFaces, double tolerance)
    {
        if (wallFaces.Count == 0) return Result<Cut>.Failure(CutErrors.DoesNotTouchTube);

        // Neighbouring boundaries are sampled from separate intersection curves, each accurate to the tolerance.
        var joinTolerance = 10 * tolerance;
        var partner = MatchEnds(wallFaces, joinTolerance);

        for (var end = 0; end < partner.Length; end++)
        {
            if (partner[end] >= 0) continue;
            var (outer, inner) = EndPoints(wallFaces, end);
            if (!OnEndFace(tube, outer, joinTolerance) || !OnEndFace(tube, inner, joinTolerance))
                return Result<Cut>.Failure(CutErrors.NotGapFreeBand(end / 2, outer));
        }

        var order = Walk(wallFaces.Count, partner, out var isClosed);
        if (order.Count < wallFaces.Count) return Result<Cut>.Failure(CutErrors.MoreThanOneWallRegion);

        var oriented = order.Select(o => o.Reversed ? wallFaces[o.Index].Reversed() : wallFaces[o.Index]).ToList();
        if (OpeningLiesLeft(tube, oriented.SelectMany(f => f.Outer.Points).ToList()))
        {
            order = Reverse(order, isClosed);
            oriented = order.Select(o => o.Reversed ? wallFaces[o.Index].Reversed() : wallFaces[o.Index]).ToList();
        }

        var faces = new List<FaceRulings>();
        var start = 0.0;
        for (var k = 0; k < oriented.Count; k++)
        {
            var face = oriented[k];
            var inner = face.IsPlanar
                ? PlanarRulings.InnerEnds(tube, face, isClosed || k > 0, isClosed || k < oriented.Count - 1)
                : face.Inner.Points;
            var rulings = new FaceRulings(order[k].Index, face.Outer.Points, inner, start);
            faces.Add(rulings);
            start = rulings.End;
        }

        return Result<Cut>.Success(new Cut(tube, wallFaces, new CutChain(faces, isClosed, CornerAngleTolerance)));
    }

    /// <summary>
    /// End 2i is the start of face i, end 2i + 1 its end. Returns for every end the end it meets, or −1. Ends meet
    /// when both their outer and their inner points coincide; the closest pairs are joined first.
    /// </summary>
    private static int[] MatchEnds(IReadOnlyList<WallFace> faces, double joinTolerance)
    {
        var count = 2 * faces.Count;
        var candidates = new List<(double Distance, int A, int B)>();
        for (var a = 0; a < count; a++)
            for (var b = a + 1; b < count; b++)
            {
                var (outerA, innerA) = EndPoints(faces, a);
                var (outerB, innerB) = EndPoints(faces, b);
                var outer = outerA.DistanceTo(outerB);
                if (outer <= joinTolerance && innerA.DistanceTo(innerB) <= joinTolerance) candidates.Add((outer, a, b));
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

    private static (Point Outer, Point Inner) EndPoints(IReadOnlyList<WallFace> faces, int end)
    {
        var face = faces[end / 2];
        return end % 2 == 0 ? (face.Outer.Points[0], face.Inner.Points[0]) : (face.Outer.Points[^1], face.Inner.Points[^1]);
    }

    private static bool OnEndFace(Tube tube, Point point, double tolerance)
    {
        var along = (point - tube.Frame.Origin).Dot(tube.Frame.XAxis);
        return Math.Abs(along) <= tolerance || Math.Abs(along - tube.Length) <= tolerance;
    }

    /// <summary>
    /// The faces reachable from face 0, or from the lower-indexed face with a free end, in chain order. Each ends
    /// list has at most one partner, so the faces form a path or a cycle.
    /// </summary>
    private static List<(int Index, bool Reversed)> Walk(int faceCount, int[] partner, out bool isClosed)
    {
        var free = Enumerable.Range(0, 2 * faceCount).Where(e => partner[e] < 0).ToList();
        isClosed = free.Count == 0;
        // Starting at a free end leaves the face's other end to lead on.
        var (face, reversed) = isClosed ? (0, false) : (free[0] / 2, free[0] % 2 == 1);
        var order = new List<(int, bool)>();
        while (true)
        {
            order.Add((face, reversed));
            var leading = 2 * face + (reversed ? 0 : 1);
            var next = partner[leading];
            if (next < 0 || next / 2 == order[0].Item1 && isClosed) break;
            (face, reversed) = (next / 2, next % 2 == 1);
            if (order.Count > faceCount) break;
        }
        return order;
    }

    private static List<(int Index, bool Reversed)> Reverse(List<(int Index, bool Reversed)> order, bool isClosed)
    {
        var reversed = order.Select(o => (o.Index, !o.Reversed)).Reverse().ToList();
        // A closed chain keeps starting at the same face.
        if (isClosed) reversed = reversed.Skip(reversed.Count - 1).Concat(reversed.Take(reversed.Count - 1)).ToList();
        return reversed;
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
