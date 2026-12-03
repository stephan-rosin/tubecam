using TubeCam.Core.Cuts;
using TubeCam.Core.Diagnostics;
using TubeCam.Core.Geometry;
using TubeCam.Core.Toolpaths;
using TubeCam.Core.Tubes;

namespace TubeCam.Core.Strategies;

/// <summary>
/// The Tabs of a Swarf Contour along its chain. Inside a Tab the tip stays Tab Height above the inner end of the
/// offset Ruling over Tab Width plus the tool diameter of tip path (so Tab Width of material is left at full Tab Height); beside it the allowed depth grows at 45°, one millimetre deeper per
/// millimetre of tip travel across the tool axis.
/// </summary>
internal sealed class SwarfTabs
{
    /// <summary>Half the chain step over which the tip travel per chain parameter is measured (millimetres).</summary>
    private const double ScaleStep = 0.25;

    /// <summary>Step of the chain parameter grid on which Tabs by count are placed (millimetres).</summary>
    private const double GridStep = 0.05;

    private readonly CutChain _chain;
    private readonly double _plateau;
    private readonly double _height;
    private readonly IReadOnlyList<Tab> _tabs;

    /// <param name="Centre">Chain parameter of the Tab's middle.</param>
    /// <param name="Scale">Tip travel across the tool axis per unit of chain parameter at the Tab.</param>
    private readonly record struct Tab(double Centre, double Scale);

    private SwarfTabs(CutChain chain, double width, double radius, double height, IReadOnlyList<Tab> tabs)
    {
        _chain = chain;
        _plateau = width + 2 * radius;
        _height = height;
        _tabs = tabs;
    }

    /// <summary>
    /// Places the Tabs of <paramref name="strategy"/> on <paramref name="chain"/>: at the closest outer-boundary
    /// points of the Tab Positions, with a warning for each that reaches a Corner or the Lead In region, or else
    /// Tab Count Tabs spaced evenly and moved clear of them where needed.
    /// </summary>
    public static Result<SwarfTabs> Place(CutChain chain, Tube tube, OperationSettings settings, SwarfContour strategy)
    {
        var placement = new Placement(chain, tube, settings, strategy);
        var diagnostics = new List<Diagnostic>();
        List<double> centres;
        if (strategy.TabPositions.Count > 0)
        {
            centres = strategy.TabPositions.Select(chain.ClosestParameter).ToList();
            foreach (var (position, centre) in strategy.TabPositions.Zip(centres))
                if (placement.Clearance(centre) < 0) diagnostics.Add(ToolpathErrors.TabNotClear(position));
        }
        else if (strategy.TabCount > 0)
        {
            if (placement.ByCount(strategy.TabCount) is not { } byCount)
                return Result<SwarfTabs>.Failure(ToolpathErrors.TabsDoNotFit(strategy.TabCount));
            centres = byCount;
        }
        else centres = [];

        var tabs = centres.Order().Select(c => new Tab(c, placement.Scale(c))).ToList();
        return Result<SwarfTabs>.Success(new SwarfTabs(chain, strategy.TabWidth, settings.Tool.Radius, strategy.TabHeight, tabs), diagnostics);
    }

    /// <summary>
    /// The deepest the tip may go at <paramref name="t"/> along an offset Ruling of <paramref name="length"/>,
    /// measured from its outer end; infinite away from every Tab.
    /// </summary>
    public double MaxDepth(double t, double length)
    {
        var depth = double.PositiveInfinity;
        foreach (var tab in _tabs)
        {
            var beside = Math.Max(0, Distance(_chain, t, tab.Centre) * tab.Scale - _plateau / 2);
            depth = Math.Min(depth, length - _height + beside);
        }
        return Math.Max(depth, 0);
    }

    private static double Distance(CutChain chain, double a, double b)
    {
        var d = Math.Abs(a - b);
        return chain.IsClosed ? Math.Min(d, chain.Length - d) : d;
    }

    /// <summary>
    /// Where Tabs may lie on a chain. A Tab reaches from its middle by half the Tab Width plus the tool radius plus a flank as long as
    /// the deepest Pass is below the Tab (Tab Height plus Overrun), and keeps the tool radius from every Corner,
    /// from the Lead In and overlap region (two Lead Lengths from a closed chain's start in the Milling
    /// Direction) and from the ends of an open chain.
    /// </summary>
    private sealed class Placement
    {
        private readonly CutChain _chain;
        private readonly Tube _tube;
        private readonly OperationSettings _settings;
        private readonly SwarfContour _strategy;
        private readonly double _reach;
        private readonly double _start;
        private readonly int _sign;
        private readonly double _leadSpan;

        public Placement(CutChain chain, Tube tube, OperationSettings settings, SwarfContour strategy)
        {
            _chain = chain;
            _tube = tube;
            _settings = settings;
            _strategy = strategy;
            _reach = strategy.TabWidth / 2 + settings.Tool.Radius + strategy.TabHeight + strategy.Overrun;
            _sign = strategy.MillingDirection == MillingDirection.Climb ? -1 : 1;
            if (chain.IsClosed)
            {
                _start = SwarfPasses.StartParameter(chain, strategy);
                _leadSpan = 2 * settings.LeadLength / Scale(_start);
            }
        }

        private double Radius => _settings.Tool.Radius;

        /// <summary>How far the Tab centred at <paramref name="centre"/> stays clear; negative where it overlaps.</summary>
        public double Clearance(double centre)
        {
            var half = HalfLength(centre);
            var clearance = _chain.Corners.Select(c => Distance(_chain, centre, c.Parameter))
                .Append(double.PositiveInfinity).Min();
            if (_chain.IsClosed)
            {
                var u = Wrap(_sign * (centre - _start));
                clearance = Math.Min(clearance, u <= _leadSpan ? 0 : Math.Min(u - _leadSpan, _chain.Length - u));
            }
            else clearance = Math.Min(clearance, Math.Min(centre, _chain.Length - centre));
            return clearance - Radius - half;
        }

        /// <summary>
        /// <paramref name="count"/> Tabs evenly spaced, shifted along a closed chain to stay as clear as possible;
        /// each that still overlaps moves to the nearest clear place not taken by another Tab. Null if one finds none.
        /// </summary>
        public List<double>? ByCount(int count)
        {
            var spacing = _chain.Length / count;
            var gridCount = (int)Math.Ceiling(_chain.Length / GridStep);
            var grid = Enumerable.Range(0, _chain.IsClosed ? gridCount : gridCount + 1)
                .Select(k => _chain.Length * k / gridCount).ToArray();
            var clearance = grid.Select(Clearance).ToArray();
            int Nearest(double t) => _chain.IsClosed
                ? (int)Math.Round(Wrap(t) / _chain.Length * gridCount) % gridCount
                : (int)Math.Round(Math.Clamp(t / _chain.Length, 0, 1) * gridCount);

            var shift = _chain.IsClosed
                ? grid.TakeWhile(t => t < spacing).MaxBy(o => Enumerable.Range(0, count).Min(i => clearance[Nearest(o + i * spacing)]))
                : spacing / 2;
            var even = Enumerable.Range(0, count).Select(i => Nearest(shift + i * spacing)).ToList();

            var placed = even.Where(k => clearance[k] >= 0).ToList();
            foreach (var k in even.Where(k => clearance[k] < 0))
            {
                var free = Enumerable.Range(0, grid.Length)
                    .Where(j => clearance[j] >= 0 && placed.All(p => !Overlap(grid[j], grid[p])))
                    .OrderBy(j => Distance(_chain, grid[j], grid[k]))
                    .Select(j => (int?)j)
                    .FirstOrDefault();
                if (free is null) return null;
                placed.Add(free.Value);
            }
            var centres = placed.Select(k => grid[k]).Order().ToList();
            for (var i = 0; i < centres.Count; i++)
                for (var j = i + 1; j < centres.Count; j++)
                    if (Overlap(centres[i], centres[j])) return null;
            return centres;
        }

        /// <summary>Tip travel across the tool axis per unit of chain parameter at <paramref name="t"/>, at Tab depth.</summary>
        public double Scale(double t)
        {
            var (from, to) = _chain.IsClosed
                ? (t - ScaleStep, t + ScaleStep)
                : (Math.Max(0, t - ScaleStep), Math.Min(_chain.Length, t + ScaleStep));
            var (a, axis) = TabTip(from);
            var (b, _) = TabTip(to);
            return Math.Max((b - a).ProjectPerpendicularTo(axis).Length / (to - from), 1e-3);
        }

        private bool Overlap(double a, double b) => Distance(_chain, a, b) < HalfLength(a) + HalfLength(b);

        /// <summary>Chain parameter from a Tab's middle to the end of its flank.</summary>
        private double HalfLength(double centre) => (_reach + Rise(centre)) / Scale(centre);

        /// <summary>How much higher the Tab tip lies than at the Wall Face, where the inner surface rises across the kerf.</summary>
        private double Rise(double t)
        {
            var (top, bottom, axis) = TabAxis(t);
            return Math.Max(top.DistanceTo(bottom) - TipDisc.HighestInnerDepth(_tube, top, axis, Radius, top.DistanceTo(bottom)), 0);
        }

        private (Point Top, Point Bottom, Vector Axis) TabAxis(double t)
        {
            var ruling = _chain.RulingAt(t);
            var top = ruling.From - _chain.NormalAt(t, 0) * Radius;
            var bottom = ruling.To - _chain.NormalAt(t, 1) * Radius;
            return (top, bottom, (bottom - top).Unitize());
        }

        private (Point Tip, Vector Axis) TabTip(double t)
        {
            var (top, bottom, axis) = TabAxis(t);
            var length = TipDisc.HighestInnerDepth(_tube, top, axis, Radius, top.DistanceTo(bottom));
            return (top + axis * Math.Max(length - _strategy.TabHeight, 0), axis);
        }

        private double Wrap(double t) => t - _chain.Length * Math.Floor(t / _chain.Length);
    }
}
