using TubeCam.Core.Geometry;

namespace TubeCam.Core.Cuts;

/// <summary>A Wall Face in a chain and the range of the chain parameter it covers.</summary>
public sealed record ChainFace(int Index, double Start, double End);

/// <summary>An edge between two side-by-side Wall Faces of a chain, at chain parameter <see cref="Parameter"/>.</summary>
public sealed record Corner(int FaceBefore, int FaceAfter, double Parameter, Line Ruling, bool IsSharp);

/// <summary>
/// A chain of side-by-side Wall Faces described continuously. The parameter t is the arc length along the outer
/// boundary. Orientation: walking along the outer boundary with increasing t on the outer surface, head along the
/// Wall Normal, the Part lies on the left.
/// </summary>
public sealed class CutChain
{
    private readonly FaceRulings[] _faces;

    internal CutChain(IReadOnlyList<FaceRulings> faces, bool isClosed, double cornerAngleTolerance)
    {
        _faces = faces.ToArray();
        IsClosed = isClosed;
        Length = _faces[^1].End;
        Faces = _faces.Select(f => new ChainFace(f.Index, f.Start, f.End)).ToArray();
        OuterBoundary = Boundary(f => f.Outer);
        InnerBoundary = Boundary(f => f.Inner);
        Corners = FindCorners(cornerAngleTolerance);
    }

    /// <summary>The Wall Faces in chain order.</summary>
    public IReadOnlyList<ChainFace> Faces { get; }

    /// <summary>A closed chain runs all around the opening; an open one ends at its first and last face.</summary>
    public bool IsClosed { get; }

    /// <summary>Length of the outer boundary, the end of the parameter range.</summary>
    public double Length { get; }

    /// <summary>The Outer Rim part covered by the chain, in chain direction; closed for a closed chain.</summary>
    public Polyline OuterBoundary { get; }

    /// <summary>The Inner Rim part covered by the chain, in chain direction; closed for a closed chain.</summary>
    public Polyline InnerBoundary { get; }

    /// <summary>The Corners between neighbouring faces of the chain, in chain order.</summary>
    public IReadOnlyList<Corner> Corners { get; }

    /// <summary>
    /// The Ruling at <paramref name="t"/>, from the outer to the inner boundary; extend it with
    /// <see cref="Line.Extend"/>. A closed chain wraps t around; an open one clamps it.
    /// </summary>
    public Line RulingAt(double t)
    {
        var (face, k, f) = Locate(t);
        return face.RulingAt(k, f);
    }

    /// <summary>
    /// Unit normal of the Wall Face at the Ruling at <paramref name="t"/>, pointing into the Part, at
    /// <paramref name="along"/> from the outer (0) to the inner (1) end of the Ruling.
    /// </summary>
    public Vector NormalAt(double t, double along = 0)
    {
        var (face, k, _) = Locate(t);
        return face.NormalAt(k, along);
    }

    /// <summary>The chain parameter of the point on the outer boundary closest to <paramref name="point"/>.</summary>
    public double ClosestParameter(Point point)
    {
        var parameter = OuterBoundary.ClosestParameter(point);
        var segment = Math.Min((int)Math.Floor(parameter), OuterBoundary.SegmentCount - 1);
        var before = Enumerable.Range(0, segment).Sum(i => OuterBoundary.Segment(i).Length);
        return Math.Min(before + (parameter - segment) * OuterBoundary.Segment(segment).Length, Length);
    }

    /// <summary>The Wall Face index at <paramref name="t"/>; at a Corner, the face after it.</summary>
    public int FaceAt(double t) => Locate(t).Face.Index;

    private (FaceRulings Face, int Segment, double Fraction) Locate(double t)
    {
        t = IsClosed ? t - Length * Math.Floor(t / Length) : Math.Clamp(t, 0, Length);
        var face = _faces.LastOrDefault(f => f.Start <= t && f.End > f.Start) ?? _faces[0];
        var (k, fraction) = face.Locate(t - face.Start);
        return (face, k, fraction);
    }

    private Polyline Boundary(Func<FaceRulings, IReadOnlyList<Point>> side)
    {
        var points = new List<Point>(side(_faces[0]));
        foreach (var face in _faces.Skip(1)) points.AddRange(side(face).Skip(1));
        if (IsClosed) points[^1] = points[0];
        return new Polyline(points);
    }

    private IReadOnlyList<Corner> FindCorners(double angleTolerance)
    {
        var corners = new List<Corner>();
        var pairs = Enumerable.Range(1, _faces.Length - 1).Select(i => (_faces[i - 1], _faces[i])).ToList();
        if (IsClosed && _faces.Length > 1) pairs.Add((_faces[^1], _faces[0]));
        foreach (var (before, after) in pairs)
        {
            var angle = Math.Max(
                before.EndNormal(0).AngleTo(after.StartNormal(0)),
                before.EndNormal(1).AngleTo(after.StartNormal(1)));
            var parameter = after == _faces[0] ? 0 : after.Start;
            corners.Add(new Corner(before.Index, after.Index, parameter, after.RulingAt(0, 0), angle > angleTolerance));
        }
        return corners;
    }
}

/// <summary>The synchronised Rulings of one Wall Face in chain direction.</summary>
internal sealed class FaceRulings
{
    private readonly double[] _arc;

    public FaceRulings(int index, IReadOnlyList<Point> outer, IReadOnlyList<Point> inner, double start)
    {
        Index = index;
        Outer = outer;
        Inner = inner;
        _arc = new double[outer.Count];
        for (var k = 1; k < outer.Count; k++) _arc[k] = _arc[k - 1] + outer[k].DistanceTo(outer[k - 1]);
        Start = start;
        End = start + _arc[^1];
    }

    public int Index { get; }
    public IReadOnlyList<Point> Outer { get; }
    public IReadOnlyList<Point> Inner { get; }
    public double Start { get; }
    public double End { get; }

    public (int Segment, double Fraction) Locate(double local)
    {
        var k = Array.BinarySearch(_arc, local);
        if (k < 0) k = ~k - 1;
        k = Math.Clamp(k, 0, _arc.Length - 2);
        // Skip repeated samples so the segment has a direction.
        while (k < _arc.Length - 2 && _arc[k + 1] - _arc[k] <= 0) k++;
        while (k > 0 && _arc[k + 1] - _arc[k] <= 0) k--;
        var length = _arc[k + 1] - _arc[k];
        return (k, length > 0 ? Math.Clamp((local - _arc[k]) / length, 0, 1) : 0);
    }

    public Line RulingAt(int k, double f) => new(
        Point.Interpolate(Outer[k], Outer[k + 1], f),
        Point.Interpolate(Inner[k], Inner[k + 1], f));

    /// <summary>Normal of the bilinear patch between Rulings k and k + 1: tangent along the chain × Ruling.</summary>
    public Vector NormalAt(int k, double along)
    {
        var tangent = (Outer[k + 1] - Outer[k]) * (1 - along) + (Inner[k + 1] - Inner[k]) * along;
        var ruling = (Inner[k] - Outer[k] + (Inner[k + 1] - Outer[k + 1])) / 2;
        return tangent.Cross(ruling).Unitize();
    }

    /// <summary>
    /// Normals at the first and last Ruling, for classifying Corners. A chord's direction lags the boundary's
    /// tangent at its end by half the turn across it, which on a sampled arc would make a tangent Corner look
    /// sharp, so the tangent is extrapolated from the two chords nearest the end.
    /// </summary>
    public Vector StartNormal(double along)
    {
        var k = Locate(0).Segment;
        var first = Chord(k, along);
        var second = k + 2 < Outer.Count && _arc[k + 2] > _arc[k + 1] ? Chord(k + 1, along) : first;
        return (first - (second - first) / 2).Cross(Inner[k] - Outer[k]).Unitize();
    }

    public Vector EndNormal(double along)
    {
        var k = Locate(_arc[^1]).Segment;
        var last = Chord(k, along);
        var before = k > 0 && _arc[k] > _arc[k - 1] ? Chord(k - 1, along) : last;
        return (last + (last - before) / 2).Cross(Inner[k + 1] - Outer[k + 1]).Unitize();
    }

    private Vector Chord(int k, double along) =>
        ((Outer[k + 1] - Outer[k]) * (1 - along) + (Inner[k + 1] - Inner[k]) * along).Unitize();
}
