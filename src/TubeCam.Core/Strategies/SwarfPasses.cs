using TubeCam.Core.Cuts;
using TubeCam.Core.Geometry;
using TubeCam.Core.Toolpaths;

namespace TubeCam.Core.Strategies;

/// <summary>Which part of a Swarf Contour a station belongs to; feed and thinning runs follow it.</summary>
internal enum Phase
{
    Roughing,
    LeadIn,
    Finishing,
    LeadOut,
}

/// <summary>A densely sampled tool pose, the motion type of the move that arrives at it, and its phase.</summary>
internal readonly record struct Station(ToolPose Pose, MotionType Motion, Phase Phase = Phase.Roughing);

/// <summary>
/// The Passes of a Swarf Contour as dense stations. Roughing Pass k lies at k/N of the local Ruling, N from the
/// longest Ruling and Max Depth Step, Wall Allowance away from the Wall Faces. The depth changes by Ramps along the
/// path (no retract between Passes), at a closed chain's start point or at the turnarounds of an open chain's
/// zigzag, or by descents in free air beyond a notch end. After the last Ramp the final wedge is cleaned up at full
/// depth. The Finishing Pass then cuts full depth plus Overrun at offset 0 with Lead In/Out; without it the last
/// roughing Pass takes the Overrun.
/// </summary>
internal sealed class SwarfPasses
{
    /// <summary>Sampling step along the chain before thinning (millimetres).</summary>
    private const double SampleStep = 0.05;

    /// <summary>Distance before a face boundary at which the face's own last Ruling is sampled.</summary>
    private const double BoundaryOffset = 1e-7;

    /// <summary>How far a chain end Ruling may lie from a Tube end face and still be a notch end (millimetres).</summary>
    private const double EndFaceTolerance = 0.01;

    /// <summary>The smallest share of a notch exit along the Tube axis, so a grazing end face gives a finite move.</summary>
    private const double MinExitSlope = 0.2;

    /// <summary>Shortest chord along which the tip travel of a Lead In/Out and overlap is measured (millimetres).</summary>
    private const double TravelChord = 1;

    private readonly Cut _cut;
    private readonly CutChain _chain;
    private readonly OperationSettings _settings;
    private readonly SwarfContour _strategy;
    private readonly SwarfTabs? _tabs;
    private readonly int _passCount;
    private readonly double _rampSlope;
    private readonly double _allowance;
    private readonly List<Station> _stations = [];
    private double _fraction;
    private bool _ramped;

    private SwarfPasses(Cut cut, CutChain chain, OperationSettings settings, SwarfContour strategy, SwarfTabs? tabs)
    {
        _cut = cut;
        _chain = chain;
        _settings = settings;
        _strategy = strategy;
        _tabs = tabs;
        _passCount = Math.Max(1, (int)Math.Ceiling(LongestRuling(chain) / strategy.MaxDepthStep - 1e-9));
        _rampSlope = Math.Tan(settings.Linking.RampAngle);
        _allowance = strategy.FinishingPass ? strategy.WallAllowance : 0;
    }

    /// <summary>A 90° Ramp Angle: each Ramp is a plunge along the Ruling at the start of its Pass.</summary>
    private bool PlungesStraight => _settings.Linking.RampAngle >= Math.PI / 2 - 1e-9;

    private double Radius => _settings.Tool.Radius;

    private double RoughingOffset => Radius + _allowance;

    /// <summary>The stations of all Passes; the first is the Approach target at depth 0.</summary>
    /// <param name="tabs">Tabs every Pass lifts its tip over; null for none.</param>
    public static IReadOnlyList<Station> Build(
        Cut cut, CutChain chain, OperationSettings settings, SwarfContour strategy, SwarfTabs? tabs = null)
    {
        var passes = new SwarfPasses(cut, chain, settings, strategy, tabs);
        var sign = strategy.MillingDirection == MillingDirection.Climb ? -1 : 1;
        if (chain.IsClosed)
        {
            var start = StartParameter(chain, strategy);
            var loop = passes.Loop(sign, start);
            var reached = passes.Closed(loop);
            if (strategy.FinishingPass) passes.FinishClosed(loop, reached, sign);
        }
        else
        {
            var path = Parameters(chain).ToList();
            if (sign < 0) path.Reverse();
            var endsAtStart = passes.Open(path);
            if (strategy.FinishingPass) passes.FinishOpen(path, endsAtStart);
        }
        return passes._stations;
    }

    /// <summary>The longest Ruling of the chain (millimetres).</summary>
    public static double LongestRuling(CutChain chain) => Parameters(chain).Max(t => chain.RulingAt(t).Length);

    /// <summary>Where a closed chain starts: at the Start Point, else in the middle of its longest Wall Face.</summary>
    public static double StartParameter(CutChain chain, SwarfContour strategy) =>
        strategy.StartPoint is { } p ? chain.ClosestParameter(p) : MiddleOfLongestFace(chain);

    private static double MiddleOfLongestFace(CutChain chain)
    {
        var face = chain.Faces.MaxBy(f => f.End - f.Start)!;
        return (face.Start + face.End) / 2;
    }

    /// <summary>
    /// Every Pass runs once around from the start point; the Ramp to its depth begins there. After the loop in which
    /// full depth is reached, the tool continues at full depth to where that was reached, one loop later.
    /// </summary>
    /// <returns>The index in <paramref name="loop"/> where the tool ends.</returns>
    private int Closed(IReadOnlyList<(double Travel, double T)> loop)
    {
        var start = loop[0].T;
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
                Step(loop[i - 1].T, loop[i].T, target);
                if (reached is null && _fraction >= 1) reached = i;
            }
        }
        for (var i = 1; i <= reached; i++) Add(loop[i].T, 1, MotionType.Feed);
        return reached.Value;
    }

    /// <summary>
    /// Passes zigzag between the chain ends, the first in the Milling Direction. A notch end is passed beyond the
    /// end face, where the depth changes in free air; elsewhere the next Pass ramps from the turnaround. If the last
    /// Pass ramped, the tool runs back along the path at full depth to clean up the final wedge.
    /// </summary>
    /// <returns>Whether the tool ends at the start of <paramref name="path"/>.</returns>
    private bool Open(IReadOnlyList<double> path)
    {
        var travel = path.ToList();
        for (var n = 0; ; n++)
        {
            _ramped = false;
            var target = Target(n);
            var (from, to) = (travel[0], travel[^1]);
            if (IsNotchEnd(from))
            {
                if (n == 0) AddBeyond(from, Pose(from, 0), MotionType.Feed);
                if (_fraction < target)
                {
                    _fraction = target;
                    AddBeyond(from, Pose(from, _fraction), MotionType.Plunge);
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
            for (var i = 1; i < travel.Count; i++) Step(travel[i - 1], travel[i], target);
            if (IsNotchEnd(to)) AddBeyond(to, Pose(to, _fraction), MotionType.Feed);
            travel.Reverse();
            if (_fraction < 1) continue;
            if (!_ramped) return n % 2 == 1;
            RunAtFullDepth(travel);
            return n % 2 == 0;
        }
    }

    /// <summary>Along <paramref name="travel"/> at full roughing depth, from beyond a notch end to beyond the other.</summary>
    private void RunAtFullDepth(IReadOnlyList<double> travel)
    {
        if (IsNotchEnd(travel[0])) Add(travel[0], 1, MotionType.Feed);
        foreach (var t in travel.Skip(1)) Add(t, 1, MotionType.Feed);
        if (IsNotchEnd(travel[^1])) AddBeyond(travel[^1], Pose(travel[^1], 1), MotionType.Feed);
    }

    /// <summary>
    /// Back in the slot at full roughing depth from where roughing ended to the start, then the Finishing Pass: the
    /// tool descends by the Overrun at the roughing offset, blends onto the Wall Faces over the Lead Length, runs
    /// once around, overlaps the Lead In by the Lead Length and blends off over the Lead Length. Lead Length and
    /// overlap are measured along the tip path on the Wall Faces.
    /// </summary>
    private void FinishClosed(IReadOnlyList<(double Travel, double T)> loop, int reached, int sign)
    {
        for (var i = reached - 1; i >= 0; i--) Add(loop[i].T, 1, MotionType.Feed);
        var start = loop[0].T;
        var lead = _settings.LeadLength;
        var allowance = _strategy.WallAllowance;
        _stations.Add(new Station(FinishingPose(start, RoughingOffset), MotionType.Plunge));

        // Tip travel s on the Wall Faces against chain travel u, over as many laps as the overlap and Lead Out need.
        var tipTravel = TipTravel(loop);
        var lap = loop.Select((p, i) => (S: tipTravel[i], U: p.Travel, p.T)).ToList();
        var (tipLoop, chainLoop, _) = lap[^1];
        var end = tipLoop + 2 * lead;
        var travel = new List<(double S, double U, double T)>();
        for (var n = 0; n * tipLoop < end; n++)
            travel.AddRange(lap.Skip(1).Select(p => (n * tipLoop + p.S, n * chainLoop + p.U, p.T)));

        // The blend ends lie between samples; their chain parameter follows the travel linearly between them.
        foreach (var s in new[] { lead, tipLoop + lead, end })
        {
            var after = travel.FindIndex(p => p.S >= s);
            var (s0, u0, _) = after > 0 ? travel[after - 1] : (0, 0, start);
            var (s1, u1, _) = travel[after];
            var u = s1 > s0 ? u0 + (u1 - u0) * (s - s0) / (s1 - s0) : u1;
            travel.Add((s, u, Wrap(start + sign * u)));
        }

        foreach (var (s, _, t) in travel.Where(p => p.S <= end).DistinctBy(p => p.S).OrderBy(p => p.S))
        {
            var (offset, phase) = s <= lead ? (allowance * (1 - s / lead), Phase.LeadIn)
                : s <= tipLoop + lead ? (0, Phase.Finishing)
                : (allowance * (s - tipLoop - lead) / lead, Phase.LeadOut);
            _stations.Add(new Station(FinishingPose(t, Radius + offset), MotionType.Feed, phase));
        }
    }

    /// <summary>
    /// Tip travel on the Wall Faces at each loop sample. Rims are polylines, so the face normal jumps at every vertex
    /// and the densely sampled tip steps back a little there; chords between tips at least
    /// <see cref="TravelChord"/> apart run forward only, and samples between them are interpolated by chain travel.
    /// </summary>
    private double[] TipTravel(IReadOnlyList<(double Travel, double T)> loop)
    {
        var tips = loop.Select(p => FinishingPose(p.T, Radius).Tip).ToList();
        var coarse = new List<int> { 0 };
        for (var i = 1; i < loop.Count - 1; i++)
            if (tips[i].DistanceTo(tips[coarse[^1]]) >= TravelChord) coarse.Add(i);
        coarse.Add(loop.Count - 1);

        var travel = new double[loop.Count];
        for (var k = 1; k < coarse.Count; k++)
        {
            var (a, b) = (coarse[k - 1], coarse[k]);
            travel[b] = travel[a] + tips[a].DistanceTo(tips[b]);
            var (ua, ub) = (loop[a].Travel, loop[b].Travel);
            for (var i = a + 1; i < b; i++)
                travel[i] = ub > ua ? travel[a] + (travel[b] - travel[a]) * (loop[i].Travel - ua) / (ub - ua) : travel[a];
        }
        return travel;
    }

    /// <summary>
    /// Back along the slot at full roughing depth if roughing ended at the far end, then the Finishing Pass one way
    /// in the Milling Direction: descend by the Overrun at the roughing offset, onto the wall perpendicular to it by
    /// the Wall Allowance, along the path, and off the wall the same way. At a notch end this happens beyond the end
    /// face.
    /// </summary>
    private void FinishOpen(IReadOnlyList<double> path, bool endsAtStart)
    {
        var (start, end) = (path[0], path[^1]);
        if (!endsAtStart) RunAtFullDepth(path.Reverse().ToList());

        var startPoses = (Air: FinishingPose(start, RoughingOffset), Wall: FinishingPose(start, Radius));
        if (IsNotchEnd(start))
        {
            AddBeyond(start, startPoses.Air, MotionType.Plunge);
            AddBeyond(start, startPoses.Wall, MotionType.Feed, Phase.LeadIn);
        }
        else
        {
            _stations.Add(new Station(startPoses.Air, MotionType.Plunge));
            _stations.Add(new Station(startPoses.Wall, MotionType.Feed, Phase.LeadIn));
        }
        foreach (var t in path) _stations.Add(new Station(FinishingPose(t, Radius), MotionType.Feed, Phase.Finishing));

        var endPoses = (Wall: FinishingPose(end, Radius), Air: FinishingPose(end, RoughingOffset));
        if (IsNotchEnd(end))
        {
            AddBeyond(end, endPoses.Wall, MotionType.Feed, Phase.Finishing);
            AddBeyond(end, endPoses.Air, MotionType.Feed, Phase.LeadOut);
        }
        else _stations.Add(new Station(endPoses.Air, MotionType.Feed, Phase.LeadOut));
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
        _fraction = Math.Min(Fraction(to, Depth(from, _fraction) + _rampSlope * travel), target);
        _ramped = true;
        Add(to, _fraction, MotionType.Plunge);
    }

    private void Add(double t, double fraction, MotionType motion) => _stations.Add(new Station(Pose(t, fraction), motion));

    private void AddBeyond(double end, ToolPose pose, MotionType motion, Phase phase = Phase.Roughing) =>
        _stations.Add(new Station(pose with { Tip = pose.Tip + BeyondEndFace(end) }, motion, phase));

    /// <summary>
    /// The roughing tool on the offset Ruling at <paramref name="t"/>, the tip at <paramref name="fraction"/> of the
    /// way from the outer to the inner end, and past it by the Overrun on the last Pass without a Finishing Pass.
    /// </summary>
    private ToolPose Pose(double t, double fraction) => PoseAt(t, RoughingOffset, Depth(t, fraction));

    /// <summary>The tool at full depth plus Overrun, <paramref name="offset"/> from the Wall Face.</summary>
    private ToolPose FinishingPose(double t, double offset)
    {
        var (top, bottom) = OffsetRuling(t, offset);
        return PoseAt(t, offset, top.DistanceTo(bottom) + OverrunAt(t));
    }

    /// <summary>
    /// The tool on the Ruling at <paramref name="t"/> offset by <paramref name="offset"/>, tip <paramref name="depth"/>
    /// along it, or less inside a Tab.
    /// </summary>
    private ToolPose PoseAt(double t, double offset, double depth)
    {
        var (top, bottom) = OffsetRuling(t, offset);
        var axis = (bottom - top).Unitize();
        if (_chain.LowerFaceAt(t) is { } lower)
            depth = Math.Min(depth, TipDisc.DeepestAbove(lower, top, axis, Radius, top.DistanceTo(bottom)));
        if (_tabs is not null) depth = Math.Min(depth, _tabs.MaxDepth(t, top.DistanceTo(bottom)));
        return new ToolPose(top + axis * depth, axis);
    }

    /// <summary>
    /// Depth along the roughing offset Ruling at a depth fraction. The Overrun of a last roughing Pass grows over the
    /// last Depth Step, so a Ramp into that Pass keeps its angle.
    /// </summary>
    private double Depth(double t, double fraction)
    {
        var lastStep = Math.Clamp(fraction * _passCount - (_passCount - 1), 0, 1);
        return fraction * EngagedLength(t) + LastRoughingOverrun(t) * lastStep;
    }

    /// <summary>The depth fraction at which <see cref="Depth"/> equals <paramref name="depth"/>.</summary>
    private double Fraction(double t, double depth)
    {
        var length = EngagedLength(t);
        if (depth <= length * (_passCount - 1) / _passCount) return depth / length;
        var overrun = LastRoughingOverrun(t);
        return (depth + overrun * (_passCount - 1)) / (length + overrun * _passCount);
    }

    /// <summary>The Overrun where the face at <paramref name="t"/> is Inner Clear, otherwise 0.</summary>
    private double OverrunAt(double t) => _chain.LowerFaceAt(t) is null ? _strategy.Overrun : 0;

    private double LastRoughingOverrun(double t) => _strategy.FinishingPass ? 0 : OverrunAt(t);

    /// <summary>
    /// The Ruling at <paramref name="t"/> with both ends moved by <paramref name="offset"/> against their own face
    /// normals, onto the opening side.
    /// </summary>
    private (Point Top, Point Bottom) OffsetRuling(double t, double offset)
    {
        var ruling = _chain.RulingAt(t);
        return (ruling.From - _chain.NormalAt(t, 0) * offset, ruling.To - _chain.NormalAt(t, 1) * offset);
    }

    private double EngagedLength(double t)
    {
        var (top, bottom) = OffsetRuling(t, RoughingOffset);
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

    private double Wrap(double t) => t - _chain.Length * Math.Floor(t / _chain.Length);

    /// <summary>
    /// Chain parameters of one loop in travel order with the travel from <paramref name="start"/>, around to it
    /// again (travel = chain length).
    /// </summary>
    private List<(double Travel, double T)> Loop(int sign, double start)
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
            .DistinctBy(p => p.T)
            .ToList();
        loop.Add((length, start));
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
