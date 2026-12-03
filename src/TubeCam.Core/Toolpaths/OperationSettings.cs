using TubeCam.Core.Diagnostics;
using TubeCam.Core.Geometry;

namespace TubeCam.Core.Toolpaths;

/// <summary>
/// Settings every Operation has, whatever its strategy. A Toolpath keeps them, so joining and output can read
/// Tool, Spindle Speed, linking values, Gouge Tolerance and point density from it.
/// </summary>
public sealed record OperationSettings
{
    public required Tool Tool { get; init; }

    /// <summary>Revolutions per minute.</summary>
    public required double SpindleSpeed { get; init; }

    /// <summary>Millimetres per minute.</summary>
    public required double FeedRate { get; init; }

    public required Point RobotPosition { get; init; }

    /// <summary>Radians, right-handed about the tool axis.</summary>
    public double RollOffset { get; init; }

    public PointDensity Density { get; init; } = PointDensity.Default;

    public LinkingSettings Linking { get; init; } = new();

    /// <summary>Millimetres.</summary>
    public double GougeTolerance { get; init; } = 0.05;

    public PlaneBuilder PlaneBuilder => new(RobotPosition, RollOffset);

    /// <summary>Errors for settings no strategy can work with.</summary>
    public IReadOnlyList<Diagnostic> Validate()
    {
        var errors = new List<Diagnostic>();
        if (!(SpindleSpeed > 0)) errors.Add(ToolpathErrors.NotPositive("Spindle Speed", SpindleSpeed));
        if (!(FeedRate > 0)) errors.Add(ToolpathErrors.NotPositive("Feed Rate", FeedRate));
        if (!(GougeTolerance > 0)) errors.Add(ToolpathErrors.NotPositive("Gouge Tolerance", GougeTolerance));
        return errors;
    }
}

/// <summary>The values Approach, Retract and Links use (distances in mm, feed rates in mm/min).</summary>
public sealed record LinkingSettings
{
    public double RetractDistance { get; init; } = 80;

    public double SafetyDistance { get; init; } = 20;

    /// <summary>Null means 50 % of the Operation's Feed Rate.</summary>
    public double? PlungeFeedRate { get; init; }

    /// <summary>Null means the Operation's Feed Rate.</summary>
    public double? RetractFeedRate { get; init; }

    public double RapidFeedRate { get; init; } = 5000;
}
