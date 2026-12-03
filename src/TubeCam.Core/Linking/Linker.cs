using TubeCam.Core.Geometry;
using TubeCam.Core.Toolpaths;
using TubeCam.Core.Tubes;

namespace TubeCam.Core.Linking;

/// <summary>
/// Builds the moves between the Retract Surface and the material for one Tube and one Operation's settings.
/// Approach and Retract run straight along the tool axis of the plane they start or end at; the feed switches at
/// the Safety Distance, measured along the tool axis from where the tip reaches the outer surface.
/// </summary>
public sealed class Linker
{
    private readonly OperationSettings _settings;

    public Linker(Tube tube, OperationSettings settings)
    {
        _settings = settings;
        Surface = new RetractSurface(tube, settings.Linking.RetractDistance);
    }

    public RetractSurface Surface { get; }

    private Tube Tube => Surface.Tube;

    /// <summary>
    /// The Approach to <paramref name="first"/>: rapid onto the Retract Surface and down to the Safety Distance,
    /// then plunge to <paramref name="first"/>, which is the last entry.
    /// </summary>
    public IReadOnlyList<ToolpathEntry> Approach(Plane first)
    {
        var (onSurface, atSwitch) = AxialStations(first);
        var entries = new List<ToolpathEntry> { Entry(onSurface, MotionType.Rapid) };
        if (atSwitch is { } p) entries.Add(Entry(p, MotionType.Rapid));
        entries.Add(Entry(first, MotionType.Plunge));
        return entries;
    }

    /// <summary>
    /// The Retract from <paramref name="last"/>, which is not repeated: retract feed up to the Safety Distance, then
    /// rapid onto the Retract Surface.
    /// </summary>
    public IReadOnlyList<ToolpathEntry> Retract(Plane last)
    {
        var (onSurface, atSwitch) = AxialStations(last);
        var entries = new List<ToolpathEntry>();
        if (atSwitch is { } p) entries.Add(Entry(p, MotionType.Retract));
        entries.Add(Entry(onSurface, atSwitch is null ? MotionType.Retract : MotionType.Rapid));
        return entries;
    }

    /// <summary>
    /// <paramref name="cutting"/> wrapped in an Approach to its first plane and a Retract from its last, so it
    /// starts and ends on the Retract Surface. The first cutting entry is reached by the Approach's plunge.
    /// </summary>
    public IReadOnlyList<ToolpathEntry> Segment(IReadOnlyList<ToolpathEntry> cutting)
    {
        if (cutting.Count == 0) return [];
        return [.. Approach(cutting[0].Plane), .. cutting.Skip(1), .. Retract(cutting[^1].Plane)];
    }

    /// <summary>
    /// The planes on the Retract Surface and at the feed switch above <paramref name="plane"/>; the switch is null
    /// when it would not lie below the Retract Surface, so the whole axial move runs at the slower feed.
    /// </summary>
    private (Plane OnSurface, Plane? AtSwitch) AxialStations(Plane plane)
    {
        var up = -plane.ZAxis;
        var onSurface = Surface.Exit(plane.Origin, up);
        var surfaceDistance = onSurface.DistanceTo(plane.Origin);
        var switchDistance = OuterSurfaceDistance(plane.Origin, up) + _settings.Linking.SafetyDistance;
        return (
            Moved(plane, onSurface),
            switchDistance < surfaceDistance ? Moved(plane, plane.Origin + up * switchDistance) : null);
    }

    /// <summary>
    /// Distance along <paramref name="up"/> from <paramref name="tip"/> to the outer surface, extended past the end
    /// faces; zero when the tip is already outside it.
    /// </summary>
    private double OuterSurfaceDistance(Point tip, Vector up)
    {
        if (Tube.Outer.SignedDistance(tip) >= 0) return 0;
        var lateral = up.ProjectPerpendicularTo(Tube.Frame.XAxis).Length;
        if (lateral < 1e-12) return 0;
        return (Tube.Outer.DistanceAlongRay(tip, up) ?? 0) / lateral;
    }

    private ToolpathEntry Entry(Plane plane, MotionType motion) => new(plane, motion, _settings.FeedRateFor(motion));

    private static Plane Moved(Plane plane, Point origin) => new(origin, plane.XAxis, plane.YAxis);
}
