using TubeCam.Core.Geometry;
using TubeCam.Core.Simulation;
using TubeCam.Core.Tubes;

namespace TubeCam.Core.Tests.Simulation;

public static class StockFixtures
{
    /// <summary>
    /// The material along a dexel found by dense sampling of <paramref name="isMaterial"/> and bisection, as
    /// distances from the dexel origin.
    /// </summary>
    public static List<(double Start, double End)> ExpectedMaterial(Dexel dexel, Func<Point, bool> isMaterial)
    {
        const double step = 0.01;
        bool At(double s) => isMaterial(dexel.Origin + dexel.Direction * s);

        double Refine(double lo, double hi, bool loValue)
        {
            for (var i = 0; i < 40; i++)
            {
                var mid = (lo + hi) / 2;
                if (At(mid) == loValue) lo = mid;
                else hi = mid;
            }
            return (lo + hi) / 2;
        }

        var result = new List<(double, double)>();
        var count = (int)Math.Ceiling(dexel.Length / step);
        var previous = At(0);
        double? start = previous ? 0 : null;
        var previousS = 0.0;
        for (var i = 1; i <= count; i++)
        {
            var s = Math.Min(dexel.Length, i * step);
            var current = At(s);
            if (current != previous)
            {
                var edge = Refine(previousS, s, previous);
                if (current) start = edge;
                else
                {
                    result.Add((start!.Value, edge));
                    start = null;
                }
            }
            previous = current;
            previousS = s;
        }
        if (start is { } open) result.Add((open, dexel.Length));
        return result;
    }

    public static void AssertMaterial(Dexel dexel, Func<Point, bool> isMaterial, double tolerance = 2e-4)
    {
        var expected = Significant(ExpectedMaterial(dexel, isMaterial), tolerance);
        var actual = Significant(dexel.Material, tolerance);
        var where = $"dexel {dexel.Axis} at {dexel.Origin}";
        Assert.That(actual, Has.Count.EqualTo(expected.Count), $"{where}: expected {Format(expected)}, got {Format(actual)}");
        for (var i = 0; i < expected.Count; i++)
        {
            Assert.That(actual[i].Start, Is.EqualTo(expected[i].Start).Within(tolerance), where);
            Assert.That(actual[i].End, Is.EqualTo(expected[i].End).Within(tolerance), where);
        }
    }

    /// <summary>Whether <paramref name="p"/> lies in the flat end mill (the Tool cylinder from tip to Stick-out).</summary>
    public static bool InCylinder(ToolStamp stamp, Point p)
    {
        var w = p - stamp.Tip;
        var along = w.Dot(stamp.Axis);
        if (along < 0 || along > stamp.Length) return false;
        return (w - stamp.Axis * along).Length <= stamp.Radius;
    }

    public static Func<Point, bool> TubeMinus(Tube tube, params ToolStamp[] stamps) =>
        p => tube.IsInsideWall(p) && !stamps.Any(s => InCylinder(s, p));

    /// <summary>Drops slivers and closes gaps thinner than twice the tolerance, as at a tangent ray.</summary>
    private static List<(double Start, double End)> Significant(
        IEnumerable<(double Start, double End)> intervals, double tolerance)
    {
        var merged = new List<(double Start, double End)>();
        foreach (var iv in intervals)
        {
            if (merged.Count > 0 && iv.Start - merged[^1].End < 2 * tolerance) merged[^1] = (merged[^1].Start, iv.End);
            else merged.Add(iv);
        }
        return merged.Where(iv => iv.End - iv.Start > 2 * tolerance).ToList();
    }

    private static string Format(IEnumerable<(double Start, double End)> intervals) =>
        string.Join(" ", intervals.Select(iv => $"[{iv.Start:0.####}, {iv.End:0.####}]"));
}
