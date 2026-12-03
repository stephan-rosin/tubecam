using TubeCam.Core.Cuts;
using TubeCam.Core.Geometry;

namespace TubeCam.Core.Toolpaths;

public enum MotionType
{
    Rapid,
    Plunge,
    Feed,
    Retract,
}

/// <summary>One Toolpath Plane with its motion type and feed rate (mm/min).</summary>
public readonly record struct ToolpathEntry(Plane Plane, MotionType Motion, double FeedRate);

/// <summary>A place where the tool enters the Part deeper than the Gouge Tolerance.</summary>
public sealed record Gouge(int PlaneIndex, double Penetration, Point Location);

/// <summary>
/// The immutable, ordered sequence of Toolpath Planes of one Operation, with the settings it was planned with
/// (Tool, Spindle Speed and the values joining needs) and the Cuts it machines (and through them Tube and Part).
/// </summary>
public sealed class Toolpath
{
    public Toolpath(
        IEnumerable<ToolpathEntry> entries, OperationSettings settings, IEnumerable<Cut> cuts,
        IEnumerable<Gouge>? gouges = null)
    {
        Entries = entries.ToArray();
        Settings = settings;
        Cuts = cuts.ToArray();
        Gouges = gouges?.ToArray() ?? [];
    }

    public IReadOnlyList<ToolpathEntry> Entries { get; }

    public OperationSettings Settings { get; }

    public Tool Tool => Settings.Tool;

    /// <summary>Revolutions per minute.</summary>
    public double SpindleSpeed => Settings.SpindleSpeed;

    public IReadOnlyList<Cut> Cuts { get; }

    public IReadOnlyList<Gouge> Gouges { get; }

    public Toolpath WithEntries(IEnumerable<ToolpathEntry> entries) => new(entries, Settings, Cuts, Gouges);

    public Toolpath WithGouges(IEnumerable<Gouge> gouges) => new(Entries, Settings, Cuts, gouges);
}
