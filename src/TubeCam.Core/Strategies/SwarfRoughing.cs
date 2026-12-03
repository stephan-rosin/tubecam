using TubeCam.Core.Cuts;
using TubeCam.Core.Geometry;
using TubeCam.Core.Toolpaths;

namespace TubeCam.Core.Strategies;

/// <summary>A densely sampled tool pose and the motion type of the move that arrives at it.</summary>
internal readonly record struct Station(ToolPose Pose, MotionType Motion);

/// <summary>
/// The roughing Passes of a Swarf Contour as dense stations. Pass k lies at k/N of the local Ruling, N from the
/// longest Ruling and Max Depth Step. The depth changes by Ramps along the path (no retract between Passes), at a
/// closed chain's start point or at the turnarounds of an open chain's zigzag, or by descents in free air beyond a
/// notch end. After the last Ramp the final wedge is cleaned up at full depth.
/// </summary>
internal sealed class SwarfRoughing
{
    /// <summary>Sampling step along the chain before thinning (millimetres).</summary>
    private const double SampleStep = 0.05;

    /// <summary>Distance before a face boundary at which the face's own last Ruling is sampled.</summary>
    private const double BoundaryOffset = 1e-7;

    /// <summary>How far a chain end Ruling may lie from a Tube end face and still be a notch end (millimetres).</summary>
    private const double EndFaceTolerance = 0.01;

    /// <summary>The smallest share of a notch exit along the Tube axis, so a grazing end face gives a finite move.</summary>
    private const double MinExitSlope = 0.2;

    private readonly Cut _cut;
    private readonly CutChain _chain;
    private readonly OperationSettings _settings;
    private readonly int _passCount;
    private readonly double _rampSlope;
    private readonly List<Station> _stations = [];
    private double _fraction;
    private bool _ramped;

    private SwarfRoughing(Cut cut, CutChain chain, OperationSettings settings, double maxDepthStep)
    {
        _cut = cut;
        _chain = chain;
        _settings = settings;
        var longest = Parameters(chain).Max(t => chain.RulingAt(t).Length);
        _passCount = Math.Max(1, (int)Math.Ceiling(longest / maxDepthStep - 1e-9));
        _rampSlope = Math.Tan(settings.Linking.RampAngle);
    }

    /// <summary>A 90° Ramp Angle: each Ramp is a plunge along the Ruling at the start of its Pass.</summary>
    private bool PlungesStraight => _settings.Linking.RampAngle >= Math.PI / 2 - 1e-9;

    private double Radius => _settings.Tool.Radius;

    /// <summary>The roughing stations; the first is the Approach target at depth 0.</summary>
    public static IReadOnlyList<Station> Build(
        Cut cut, CutChain chain, OperationSettings settings, double maxDepthStep, MillingDirection direction,
        Point? startPoint)
    {
        var roughing = new SwarfRoughing(cut, chain, settings, maxDepthStep);
        var sign = direction == MillingDirection.Climb ? -1 : 1;
        if (chain.IsClosed) roughing.Closed(sign, startPoint is { } p ? chain.ClosestParameter(p) : MiddleOfLongestFace(chain));
        else roughing.Open(sign);
        return roughing._stations;
    }

    private static double MiddleOfLongestFace(CutChain chain)
    {
        var face = chain.Faces.MaxBy(f => f.End - f.Start)!;
        return (face.Start + face.End) / 2;
    }

    /// <summary>
    /// Every Pass runs once around from the start point; the Ramp to its depth begins there. After the loop in which
    /// full depth is reached, the tool continues at full depth to where that was reached, one loop later.
    /// </summary>
    private void Closed(int sign, double start)
    {
        var loop = Loop(sign, start);
        Add(start, 0, MotionType.Feed);
        int? reached = null;
        for (var n = 0; reached is null; n++)
        {
            var target = Target(n);
            if (PlungesStraight && _fraction < target)
            {
                _fraction = target;
                Add(start, _fraction, MotionType.Plunge);
                if (_fraction >= 1) reached = 0;
            }
            for (var i = 1; i < loop.Count; i++)
            {
                Step(loop[i - 1], loop[i], target);
                if (reached is null && _fraction >= 1) reached = i;
            }
        }
        for (var i = 1; i <= reached; i++) Add(loop[i], 1, MotionType.Feed);
    }

    /// <summary>
    /// Passes zigzag between the chain ends, the first in the Milling Direction. A notch end is passed beyond the
    /// end face, where the depth changes in free air; elsewhere the next Pass ramps from the turnaround. If the last
    /// Pass ramped, the tool runs back along the path at full depth to clean up the final wedge.
    /// </summary>
    private void Open(int sign)
    {
        var forward = Parameters(_chain).ToList();
        var path = sign < 0 ? Enumerable.Reverse(forward).ToList() : forward;
        for (var n = 0; ; n++)
        {
            _ramped = false;
            var target = Target(n);
            var (from, to) = (path[0], path[^1]);
            if (IsNotchEnd(from))
            {
                if (n == 0) AddBeyond(from, 0, MotionType.Feed);
                if (_fraction < target)
                {
                    _fraction = target;
                    AddBeyond(from, _fraction, MotionType.Plunge);
                }
                Add(from, _fraction, MotionType.Feed);
            }
            else
            {
                if (n == 0) Add(from, 0, MotionType.Feed);
                if (PlungesStraight && _fraction < target)
                {
                    _fraction = target;
                    Add(from, _fraction, MotionType.Plunge);
                }
            }
            for (var i = 1; i < path.Count; i++) Step(path[i - 1], path[i], target);
            if (IsNotchEnd(to)) AddBeyond(to, _fraction, MotionType.Feed);
            path.Reverse();
            if (_fraction < 1) continue;
            if (_ramped) CleanUpBack(path);
            return;
        }
    }

    private void CleanUpBack(IReadOnlyList<double> path)
    {
        if (IsNotchEnd(path[0])) Add(path[0], 1, MotionType.Feed);
        foreach (var t in path.Skip(1)) Add(t, 1, MotionType.Feed);
        if (IsNotchEnd(path[^1])) AddBeyond(path[^1], 1, MotionType.Feed);
    }

    private double Target(int pass) => (double)Math.Min(pass + 1, _passCount) / _passCount;

    /// <summary>
    /// Moves from <paramref name="from"/> to <paramref name="to"/>; below the target depth it descends along the
    /// path, the depth along the Ruling growing by the Ramp slope times the tip travel across the tool axis.
    /// </summary>
    private void Step(double from, double to, double target)
    {
        if (_fraction >= target || PlungesStraight)
        {
            Add(to, _fraction, MotionType.Feed);
            return;
        }
        var previous = Pose(from, _fraction);
        var next = Pose(to, _fraction);
        var travel = (next.Tip - previous.Tip).ProjectPerpendicularTo(next.Axis).Length;
        var depth = _fraction * EngagedLength(from) + _rampSlope * travel;
        _fraction = Math.Min(depth / EngagedLength(to), target);
        _ramped = true;
        Add(to, _fraction, MotionType.Plunge);
    }

    private void Add(double t, double fraction, MotionType motion) => _stations.Add(new Station(Pose(t, fraction), motion));

    private void AddBeyond(double end, double fraction, MotionType motion)
    {
        var pose = Pose(end, fraction);
        _stations.Add(new Station(pose with { Tip = pose.Tip + BeyondEndFace(end) }, motion));
    }

    /// <summary>
    /// The tool on the radius-offset Ruling at <paramref name="t"/>, the tip at <paramref name="fraction"/> of the
    /// way from the outer to the inner end; the axis runs along the offset Ruling.
    /// </summary>
    private ToolPose Pose(double t, double fraction)
    {
        var (top, bottom) = OffsetRuling(t);
        return new ToolPose(Point.Interpolate(top, bottom, fraction), (bottom - top).Unitize());
    }

    private (Point Top, Point Bottom) OffsetRuling(double t)
    {
        var ruling = _chain.RulingAt(t);
        return (ruling.From - _chain.NormalAt(t, 0) * Radius, ruling.To - _chain.NormalAt(t, 1) * Radius);
    }

    private double EngagedLength(double t)
    {
        var (top, bottom) = OffsetRuling(t);
        return top.DistanceTo(bottom);
    }

    /// <summary>Whether the chain ends at <paramref name="t"/> on a Tube end face.</summary>
    private bool IsNotchEnd(double t)
    {
        if (_chain.IsClosed || (t > 0 && t < _chain.Length)) return false;
        return EndFaceOutward(t) is not null;
    }

    /// <summary>The Tube axis direction out of the end face the chain end Ruling at <paramref name="t"/> lies on.</summary>
    private Vector? EndFaceOutward(double t)
    {
        var tube = _cut.Tube;
        var ruling = _chain.RulingAt(t);
        double Along(Point p) => (p - tube.Frame.Origin).Dot(tube.Frame.XAxis);
        bool On(double station) =>
            Math.Abs(Along(ruling.From) - station) <= EndFaceTolerance && Math.Abs(Along(ruling.To) - station) <= EndFaceTolerance;
        if (On(0)) return -tube.Frame.XAxis;
        if (On(tube.Length)) return tube.Frame.XAxis;
        return null;
    }

    /// <summary>
    /// The move from a notch end to beyond its end face by the tool radius plus Safety Distance: along the Wall Face,
    /// across its Ruling, so the flank keeps its offset from the face extended past the end face.
    /// </summary>
    private Vector BeyondEndFace(double end)
    {
        var outward = EndFaceOutward(end)!.Value;
        var along = _chain.RulingAt(end).Direction.Unitize().Cross(_chain.NormalAt(end, 0)).Unitize();
        if (along.Dot(outward) < 0) along = -along;
        var slope = Math.Max(along.Dot(outward), MinExitSlope);
        return along * ((Radius + _settings.Linking.SafetyDistance) / slope);
    }

    /// <summary>
    /// Chain parameters of one loop in travel order, from <paramref name="start"/> around to it again.
    /// </summary>
    private List<double> Loop(int sign, double start)
    {
        var length = _chain.Length;
        double Travel(double t)
        {
            var u = sign * (t - start);
            return u - length * Math.Floor(u / length);
        }

        var loop = Parameters(_chain).Append(start)
            .Select(t => (Travel: t == start ? 0 : Travel(t), T: t))
            .Where(p => p.T == start || p.Travel > 0)
            .OrderBy(p => p.Travel)
            .Select(p => p.T)
            .Distinct()
            .ToList();
        loop.Add(start);
        return loop;
    }

    /// <summary>
    /// Chain parameters from 0 to the end, densely and at both sides of every face boundary, so a Corner is
    /// sampled at the last Ruling of the face before it and the first of the face after it. A closed chain stops
    /// just before its end, which is its start again.
    /// </summary>
    private static IEnumerable<double> Parameters(CutChain chain)
    {
        var count = (int)Math.Ceiling(chain.Length / SampleStep);
        var last = chain.IsClosed ? count - 1 : count;
        var parameters = Enumerable.Range(0, last + 1).Select(k => chain.Length * k / count).ToList();
        foreach (var face in chain.Faces)
        {
            parameters.Add(face.Start);
            if (face.End - face.Start > 2 * BoundaryOffset) parameters.Add(face.End - BoundaryOffset);
        }
        return parameters.Order().Distinct();
    }
}
