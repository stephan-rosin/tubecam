using TubeCam.Core.Geometry;

namespace TubeCam.Core.Cuts;

/// <summary>
/// A Wall Face as the adapter samples it: its boundary nearer the outer surface and its boundary nearer the inner
/// surface, both running in the same direction, each starting and ending at the face's lateral edges.
/// </summary>
public sealed class WallFace
{
    private WallFace(Polyline outer, Polyline inner, bool isPlanar, bool startEdgeStraight, bool endEdgeStraight)
    {
        Outer = outer;
        Inner = inner;
        IsPlanar = isPlanar;
        StartEdgeStraight = startEdgeStraight;
        EndEdgeStraight = endEdgeStraight;
    }

    public Polyline Outer { get; }

    public Polyline Inner { get; }

    /// <summary>A planar face gets its Rulings by blending between its lateral edges; its boundaries need not be synchronised.</summary>
    public bool IsPlanar { get; }

    /// <summary>Whether the lateral edge at the start of the boundaries is a straight line (planar faces only).</summary>
    public bool StartEdgeStraight { get; }

    /// <summary>Whether the lateral edge at the end of the boundaries is a straight line (planar faces only).</summary>
    public bool EndEdgeStraight { get; }

    /// <summary>A ruled face: the points of <paramref name="outer"/> and <paramref name="inner"/> with the same index are the ends of one Ruling.</summary>
    public static WallFace Ruled(Polyline outer, Polyline inner)
    {
        if (outer.Points.Count != inner.Points.Count)
            throw new ArgumentException("A ruled Wall Face needs synchronised boundaries with equal point counts.", nameof(inner));
        return new WallFace(outer, inner, false, true, true);
    }

    /// <summary>A planar face. The inner boundary is turned round if it runs against the outer one.</summary>
    public static WallFace Planar(Polyline outer, Polyline inner, bool startEdgeStraight = true, bool endEdgeStraight = true)
    {
        var (o, i) = (outer.Points, inner.Points);
        var against = o[0].DistanceTo(i[^1]) + o[^1].DistanceTo(i[0]) < o[0].DistanceTo(i[0]) + o[^1].DistanceTo(i[^1]);
        return new WallFace(outer, against ? new Polyline(i.Reverse()) : inner, true, startEdgeStraight, endEdgeStraight);
    }

    internal WallFace Reversed() => new(
        new Polyline(Outer.Points.Reverse()),
        new Polyline(Inner.Points.Reverse()),
        IsPlanar,
        EndEdgeStraight,
        StartEdgeStraight);
}
