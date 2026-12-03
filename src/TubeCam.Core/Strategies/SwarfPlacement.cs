using TubeCam.Core.Cuts;
using TubeCam.Core.Geometry;
using TubeCam.Core.Toolpaths;

namespace TubeCam.Core.Strategies;

/// <summary>
/// Where the tool axis of a Swarf Contour runs at chain parameter t: from the outer to the inner end of the engaged
/// Ruling, each end offset against its own face normal (two-point offset). The tool axis ends are called top and
/// bottom.
/// </summary>
/// <param name="Top">The outer end of the Ruling, offset.</param>
/// <param name="Bottom">The inner end of the Ruling, offset.</param>
/// <param name="OnRuling">False where the tool stands in an inner Corner or rolls about an outer one.</param>
internal readonly record struct OffsetRuling(Point Top, Point Bottom, bool OnRuling);

/// <summary>
/// An inner Corner of the opening: a sharp Corner turning towards the opening, or a concave Wall Face between two
/// tangent Corners (a rounded Corner). Where the tool, offset from either side, would cut into the other side, it
/// stands where it touches both sides instead.
/// </summary>
/// <param name="Start">Chain parameter where the Corner begins (the sharp Corner's parameter, or the rounded face's start).</param>
/// <param name="End">Chain parameter where it ends; equal to <paramref name="Start"/> for a sharp Corner.</param>
/// <param name="Apex">The Corner's edge, or the middle Ruling of a rounded Corner, with the normals there.</param>
internal sealed record InnerCorner(
    int FaceBefore,
    int FaceAfter,
    double Start,
    double End,
    double Radius,
    Point Location,
    SidePlanes Before,
    SidePlanes After,
    SidePlanes Apex)
{
    /// <summary>The cosine of the angle between the two sides' normals; near −1 the sides face each other.</summary>
    public double OuterCosine => Before.OuterNormal.Dot(After.OuterNormal);

    public double InnerCosine => Before.InnerNormal.Dot(After.InnerNormal);

    /// <summary>Whether the sides face each other: the opening turns back on itself, like the round end of a slot.</summary>
    public bool SidesFace
    {
        get
        {
            var cosine = Math.Min(OuterCosine, InnerCosine);
            return cosine < 0 && 1 - cosine * cosine < SwarfPlacement.FacingSides;
        }
    }
}

/// <summary>A side of a Corner as two tangent planes, at the outer and at the inner end of its Ruling there.</summary>
internal readonly record struct SidePlanes(Point Outer, Vector OuterNormal, Point Inner, Vector InnerNormal)
{
    public double OuterDistance(Point p) => (p - Outer).Dot(OuterNormal);

    public double InnerDistance(Point p) => (p - Inner).Dot(InnerNormal);
}

/// <summary>A sharp Corner turning towards the Part: the tool rolls about its edge.</summary>
internal sealed record OuterCorner(double Parameter, Line Ruling, SidePlanes Before, SidePlanes After);

/// <summary>
/// Tool placement along a chain: the two-point offset on the Wall Faces, inner Corners where the tool touches both
/// sides, and rolls about outer Corners. A roll occupies the last <see cref="BoundaryOffset"/> of chain parameter
/// before its Corner, so every pose stays a function of t.
/// </summary>
internal sealed class SwarfPlacement
{
    /// <summary>Sampling step along the chain before thinning (millimetres).</summary>
    public const double SampleStep = 0.05;

    /// <summary>Distance before a face boundary at which the face's own last Ruling is sampled.</summary>
    public const double BoundaryOffset = 1e-7;

    /// <summary>Largest tool-axis turn between roll samples, before thinning (radians).</summary>
    private const double RollAngleStep = 0.5 * Math.PI / 180;

    /// <summary>How far an offset end may lie inside the other side of an inner Corner before the Corner takes over.</summary>
    private const double TrimSlack = 1e-6;

    /// <summary>The least turn of a concave face that makes it a rounded Corner: the Cut model's angle tolerance.</summary>
    private const double MinRoundedTurn = Math.PI / 180;

    /// <summary>How much smaller than the offset a measured Corner radius may be and still let the tool through.</summary>
    private const double RadiusSlack = 1e-3;

    /// <summary>How far beyond its ends an inner Corner looks for poses to trim, relative to the plain trim length.</summary>
    private const double TrimReach = 2;

    /// <summary>Below this 1 − cos² of the angle between their normals, the two sides of an inner Corner face each other.</summary>
    public const double FacingSides = 1e-3;

    private readonly CutChain _chain;
    private readonly double _radius;
    private readonly PointDensity _density;

    public SwarfPlacement(CutChain chain, double radius, PointDensity? density = null)
    {
        _chain = chain;
        _radius = radius;
        _density = density ?? PointDensity.Default;
        var (inner, outer) = FindCorners(chain);
        InnerCorners = inner;
        OuterCorners = outer;
    }

    /// <summary>Every inner Corner of the chain, sharp or rounded, whatever its radius.</summary>
    public IReadOnlyList<InnerCorner> InnerCorners { get; }

    public IReadOnlyList<OuterCorner> OuterCorners { get; }

    /// <summary>
    /// Chain parameters from 0 to the end, densely, at both sides of every face boundary and through every roll. A
    /// closed chain stops just before its end, which is its start again.
    /// </summary>
    public IReadOnlyList<double> Parameters()
    {
        var chain = _chain;
        var count = (int)Math.Ceiling(chain.Length / SampleStep);
        var last = chain.IsClosed ? count - 1 : count;
        var parameters = Enumerable.Range(0, last + 1).Select(k => chain.Length * k / count).ToList();
        foreach (var face in chain.Faces)
        {
            parameters.Add(face.Start);
            if (face.End - face.Start > 2 * BoundaryOffset) parameters.Add(face.End - BoundaryOffset);
        }
        foreach (var corner in OuterCorners)
        {
            var end = RollEnd(corner);
            var steps = RollSteps(corner);
            for (var k = 1; k < steps; k++) parameters.Add(end - BoundaryOffset * (1 - (double)k / steps));
        }
        return parameters.Order().Distinct().ToList();
    }

    /// <summary>The tool axis at <paramref name="t"/> for a tool offset by <paramref name="offset"/> from the Wall Faces.</summary>
    public OffsetRuling Place(double t, double offset)
    {
        foreach (var corner in OuterCorners)
        {
            var end = RollEnd(corner);
            if (t > end - BoundaryOffset && t < end) return Roll(corner, (t - (end - BoundaryOffset)) / BoundaryOffset, offset + RollLift(offset));
        }

        var plain = TwoPointOffset(t, offset);
        foreach (var corner in InnerCorners)
        {
            if (corner.Radius >= offset - RadiusSlack) continue;
            var position = PositionOf(corner, t, offset);
            if (position == CornerSide.None || !Violates(corner, plain, offset, position)) continue;
            return corner.SidesFace ? Centred(corner, plain, offset) : CornerPose(corner, offset);
        }
        return plain;
    }

    /// <summary>The axis touching both sides of the Corner at the given offset.</summary>
    public static OffsetRuling CornerPose(InnerCorner corner, double offset) => new(
        Touching(corner.Apex.Outer, corner.Apex.OuterNormal, corner.Before.Outer, corner.Before.OuterNormal, corner.After.Outer, corner.After.OuterNormal, offset),
        Touching(corner.Apex.Inner, corner.Apex.InnerNormal, corner.Before.Inner, corner.Before.InnerNormal, corner.After.Inner, corner.After.InnerNormal, offset),
        false);

    /// <summary>
    /// Between facing sides closer than twice the offset: the tool midway between them, moving along the opening,
    /// up to where it backs off from the apex by the offset.
    /// </summary>
    private static OffsetRuling Centred(InnerCorner corner, OffsetRuling plain, double offset)
    {
        var top = Midway(plain.Top, corner.Before.Outer, corner.Before.OuterNormal, corner.After.Outer, corner.After.OuterNormal);
        var bottom = Midway(plain.Bottom, corner.Before.Inner, corner.Before.InnerNormal, corner.After.Inner, corner.After.InnerNormal);
        var limit = -offset + TrimSlack;
        if (corner.Apex.OuterDistance(top) > limit || corner.Apex.InnerDistance(bottom) > limit) return CornerPose(corner, offset);
        return new OffsetRuling(top, bottom, false);
    }

    private static Point Midway(Point p, Point a, Vector na, Point b, Vector nb) =>
        p - (na - nb) * (((p - a).Dot(na) - (p - b).Dot(nb)) / 4);

    private OffsetRuling TwoPointOffset(double t, double offset)
    {
        var ruling = _chain.RulingAt(t);
        return new OffsetRuling(ruling.From - _chain.NormalAt(t, 0) * offset, ruling.To - _chain.NormalAt(t, 1) * offset, true);
    }

    /// <summary>
    /// The point in the plane through the apex spanned by both side normals that lies <paramref name="offset"/>
    /// outside both side planes.
    /// </summary>
    private static Point Touching(Point apex, Vector apexNormal, Point a, Vector na, Point b, Vector nb, double offset)
    {
        var c = na.Dot(nb);
        var det = 1 - c * c;
        // Facing sides (a U-turn narrower than twice the offset): no point lies the offset outside both, and the
        // normals do not fix the place along the opening, so the tool backs off from the apex by the offset and
        // stays midway between the sides.
        var reference = det < FacingSides ? apex - apexNormal * offset : apex;
        var ra = -offset - (reference - a).Dot(na);
        var rb = -offset - (reference - b).Dot(nb);
        if (det < FacingSides) return reference + (na - nb) * ((ra - rb) / 4);
        var alpha = (ra - c * rb) / det;
        var beta = (rb - c * ra) / det;
        return reference + na * alpha + nb * beta;
    }

    /// <summary>
    /// Whether the pose comes closer than the offset to the side it is not on. A pose is placed from its own face,
    /// whose tangent plane at the Corner says nothing about it where the face is twisted or curved.
    /// </summary>
    private static bool Violates(InnerCorner corner, OffsetRuling pose, double offset, CornerSide position)
    {
        var limit = -offset + TrimSlack;
        var before = position != CornerSide.Before
            && (corner.Before.OuterDistance(pose.Top) > limit || corner.Before.InnerDistance(pose.Bottom) > limit);
        var after = position != CornerSide.After
            && (corner.After.OuterDistance(pose.Top) > limit || corner.After.InnerDistance(pose.Bottom) > limit);
        return before || after;
    }

    private enum CornerSide
    {
        None,
        Before,
        Within,
        After,
    }

    /// <summary>
    /// Where <paramref name="t"/> lies relative to the Corner, if on it or close enough before or after it to need
    /// trimming: on two planes meeting at angle θ between their normals the trim runs offset · tan(θ / 2) along each
    /// side.
    /// </summary>
    private CornerSide PositionOf(InnerCorner corner, double t, double offset)
    {
        var cosine = Math.Max(Math.Min(corner.OuterCosine, corner.InnerCosine), -0.999999);
        var halfAngle = Math.Acos(cosine) / 2;
        var reach = TrimReach * offset * Math.Tan(halfAngle) + offset;
        if (_chain.IsClosed)
        {
            var span = Wrap(corner.End - corner.Start);
            var fromStart = Wrap(t - corner.Start);
            if (fromStart < span) return CornerSide.Within;
            if (fromStart - span <= reach) return CornerSide.After;
            return Wrap(corner.Start - t) <= reach ? CornerSide.Before : CornerSide.None;
        }
        if (t < corner.Start) return t >= corner.Start - reach ? CornerSide.Before : CornerSide.None;
        if (t < corner.End) return CornerSide.Within;
        return t <= corner.End + reach ? CornerSide.After : CornerSide.None;

        double Wrap(double u) => u - _chain.Length * Math.Floor(u / _chain.Length);
    }

    private double RollEnd(OuterCorner corner) => corner.Parameter == 0 ? _chain.Length : corner.Parameter;

    private int RollSteps(OuterCorner corner)
    {
        var angle = Math.Max(
            corner.Before.OuterNormal.AngleTo(corner.After.OuterNormal),
            corner.Before.InnerNormal.AngleTo(corner.After.InnerNormal));
        return Math.Max((int)Math.Ceiling(angle / RollAngleStep), (int)Math.Ceiling(angle * _radius / SampleStep));
    }

    /// <summary>
    /// How far the roll stays out beyond the offset. Thinning keeps chords across the rolled arc that sag inward by
    /// up to the Chord Tolerance, or more where Min Point Spacing forces longer chords than the tolerance allows;
    /// rolling out by that sag keeps every chord out of the Corner, which then keeps at most this much material.
    /// </summary>
    private double RollLift(double offset)
    {
        var chord = _density.MinPointSpacing + 2 * SampleStep;
        return Math.Max(_density.ChordTolerance, chord * chord / (8 * offset));
    }

    /// <summary>The tool rolled about the Corner edge by <paramref name="fraction"/> of the turn from the face before to the face after.</summary>
    private static OffsetRuling Roll(OuterCorner corner, double fraction, double offset) => new(
        corner.Ruling.From - Turn(corner.Before.OuterNormal, corner.After.OuterNormal, fraction) * offset,
        corner.Ruling.To - Turn(corner.Before.InnerNormal, corner.After.InnerNormal, fraction) * offset,
        false);

    private static Vector Turn(Vector from, Vector to, double fraction)
    {
        var axis = from.Cross(to);
        if (axis.Length < 1e-12) return from;
        return from.Rotate(from.AngleTo(to) * fraction, axis.Unitize());
    }

    private static (List<InnerCorner> Inner, List<OuterCorner> Outer) FindCorners(CutChain chain)
    {
        var inner = new List<InnerCorner>();
        var outer = new List<OuterCorner>();
        foreach (var corner in chain.Corners.Where(c => c.IsSharp))
        {
            var before = SideBefore(chain, corner.Parameter);
            var after = SideAfter(chain, corner.Parameter);
            var ruling = corner.Ruling;
            if (TurnsTowardsOpening(before.OuterNormal, after.OuterNormal, ruling.Direction))
                inner.Add(new InnerCorner(
                    corner.FaceBefore, corner.FaceAfter, corner.Parameter, corner.Parameter, 0, ruling.PointAt(0.5),
                    before, after,
                    new SidePlanes(
                        ruling.From, (before.OuterNormal + after.OuterNormal).Unitize(),
                        ruling.To, (before.InnerNormal + after.InnerNormal).Unitize())));
            else
                outer.Add(new OuterCorner(corner.Parameter, ruling, before, after));
        }

        inner.AddRange(RoundedCorners(chain));
        return (inner, outer);
    }

    /// <summary>
    /// Concave Wall Faces whose Corners on both sides are tangent, with their mean radius: the turn of the face
    /// normal over the length of the face's middle line across the Rulings.
    /// </summary>
    private static IEnumerable<InnerCorner> RoundedCorners(CutChain chain)
    {
        for (var i = 0; i < chain.Faces.Count; i++)
        {
            var face = chain.Faces[i];
            var cornerBefore = chain.Corners.FirstOrDefault(c => c.FaceAfter == face.Index);
            var cornerAfter = chain.Corners.FirstOrDefault(c => c.FaceBefore == face.Index);
            if (cornerBefore is null || cornerAfter is null || cornerBefore.IsSharp || cornerAfter.IsSharp) continue;
            if (cornerBefore.FaceBefore == face.Index) continue;

            var (turn, length) = (0.0, 0.0);
            var steps = Math.Max(2, (int)Math.Ceiling((face.End - face.Start) / SampleStep));
            var previous = (Line?)null;
            // Segment normals are constant per sampled segment; starting from the face before and ending at the face
            // after adds the half segments at both ends to the turn.
            var previousNormal = chain.NormalAt(Before(chain, face.Start), 0.5);
            for (var k = 0; k <= steps; k++)
            {
                var t = k == steps ? face.End - BoundaryOffset : face.Start + (face.End - face.Start) * k / steps;
                var ruling = chain.RulingAt(t);
                var normal = chain.NormalAt(t, 0.5);
                if (previous is { } p)
                {
                    var step = ruling.PointAt(0.5) - p.PointAt(0.5);
                    length += step.ProjectPerpendicularTo(ruling.Direction.Unitize()).Length;
                }
                turn += SignedTurn(previousNormal, normal, ruling.Direction);
                previous = ruling;
                previousNormal = normal;
            }
            var after = chain.RulingAt(face.End);
            turn += SignedTurn(previousNormal, chain.NormalAt(face.End, 0.5), after.Direction);
            if (turn <= MinRoundedTurn) continue;

            var middle = (face.Start + face.End) / 2;
            yield return new InnerCorner(
                cornerBefore.FaceBefore, cornerAfter.FaceAfter, face.Start, face.End, length / turn,
                chain.RulingAt(middle).PointAt(0.5), SideBefore(chain, face.Start), SideAfter(chain, face.End),
                SideAfter(chain, middle));
        }
    }

    private static double SignedTurn(Vector from, Vector to, Vector ruling) =>
        (TurnsTowardsOpening(from, to, ruling) ? 1 : -1) * from.AngleTo(to);

    /// <summary>The chain parameter of the last Ruling of the face before <paramref name="t"/>.</summary>
    private static double Before(CutChain chain, double t) => (t <= 0 && chain.IsClosed ? chain.Length : t) - BoundaryOffset;

    /// <summary>The face before chain parameter t at its last Ruling.</summary>
    private static SidePlanes SideBefore(CutChain chain, double t)
    {
        var at = Before(chain, t);
        var ruling = chain.RulingAt(at);
        return new SidePlanes(ruling.From, chain.NormalAt(at, 0), ruling.To, chain.NormalAt(at, 1));
    }

    private static SidePlanes SideAfter(CutChain chain, double t)
    {
        var ruling = chain.RulingAt(t);
        return new SidePlanes(ruling.From, chain.NormalAt(t, 0), ruling.To, chain.NormalAt(t, 1));
    }

    /// <summary>
    /// Whether the chain turns towards the opening from normal <paramref name="before"/> to normal
    /// <paramref name="after"/>; normals point into the Part and the chain runs with the Part on its left.
    /// </summary>
    private static bool TurnsTowardsOpening(Vector before, Vector after, Vector ruling) => before.Cross(after).Dot(ruling) > 0;
}
