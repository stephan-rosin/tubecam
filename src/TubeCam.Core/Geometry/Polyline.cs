namespace TubeCam.Core.Geometry;

/// <summary>
/// An immutable sequence of at least two points. It is closed when the last point repeats the first.
/// Parameter t runs from 0 to <see cref="SegmentCount"/>; its integer part is the segment index.
/// </summary>
public sealed class Polyline
{
    private readonly Point[] _points;

    public Polyline(IEnumerable<Point> points)
    {
        _points = points.ToArray();
        if (_points.Length < 2)
            throw new ArgumentException("A polyline needs at least two points.", nameof(points));
    }

    public IReadOnlyList<Point> Points => _points;

    public int SegmentCount => _points.Length - 1;

    public bool IsClosed => _points.Length > 2 && _points[0].IsEqualTo(_points[^1], Tolerance.Zero);

    public double Length => Segments().Sum(s => s.Length);

    public Line Segment(int index) => new(_points[index], _points[index + 1]);

    public IEnumerable<Line> Segments() => Enumerable.Range(0, SegmentCount).Select(Segment);

    public Point PointAt(double t)
    {
        t = Math.Clamp(t, 0, SegmentCount);
        var index = Math.Min((int)Math.Floor(t), SegmentCount - 1);
        return Segment(index).PointAt(t - index);
    }

    /// <summary>The point at arc length <paramref name="length"/> from the start, clamped to the ends.</summary>
    public Point PointAtLength(double length)
    {
        var remaining = Math.Max(length, 0);
        foreach (var segment in Segments())
        {
            var segmentLength = segment.Length;
            if (remaining <= segmentLength && segmentLength > 0)
                return segment.PointAt(remaining / segmentLength);
            remaining -= segmentLength;
        }
        return _points[^1];
    }

    public double ClosestParameter(Point point)
    {
        var best = 0.0;
        var bestDistance = double.PositiveInfinity;
        for (var i = 0; i < SegmentCount; i++)
        {
            var segment = Segment(i);
            var t = segment.ClosestParameter(point);
            var distance = segment.PointAt(t).DistanceTo(point);
            if (distance < bestDistance)
            {
                bestDistance = distance;
                best = i + t;
            }
        }
        return best;
    }

    public Point ClosestPoint(Point point) => PointAt(ClosestParameter(point));
}
