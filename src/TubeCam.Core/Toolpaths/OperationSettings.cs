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

    /// <summary>Plunge Feed Rate in mm/min, 50 % of the Feed Rate unless set.</summary>
    public double PlungeFeedRate => Linking.PlungeFeedRate ?? FeedRate / 2;

    /// <summary>Retract Feed Rate in mm/min, the Feed Rate unless set.</summary>
    public double RetractFeedRate => Linking.RetractFeedRate ?? FeedRate;

    /// <summary>Lead Length in mm, the tool diameter unless set.</summary>
    public double LeadLength => Linking.LeadLength ?? Tool.Diameter;

    /// <summary>The feed rate (mm/min) that belongs to <paramref name="motion"/>.</summary>
    public double FeedRateFor(MotionType motion) => motion switch
    {
        MotionType.Rapid => Linking.RapidFeedRate,
        MotionType.Plunge => PlungeFeedRate,
        MotionType.Retract => RetractFeedRate,
        _ => FeedRate,
    };

    /// <summary>Errors for settings no strategy can work with.</summary>
    public IReadOnlyList<Diagnostic> Validate()
    {
        var errors = new List<Diagnostic>();
        if (!(SpindleSpeed > 0)) errors.Add(ToolpathErrors.NotPositive("Spindle Speed", SpindleSpeed));
        if (!(FeedRate > 0)) errors.Add(ToolpathErrors.NotPositive("Feed Rate", FeedRate));
        if (!(GougeTolerance > 0)) errors.Add(ToolpathErrors.NotPositive("Gouge Tolerance", GougeTolerance));
        errors.AddRange(Linking.Validate());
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

    /// <summary>
    /// Radians between a Ramp and its path at constant depth; 3° unless set. 90° makes every Ramp a straight
    /// plunge along the tool axis.
    /// </summary>
    public double RampAngle { get; init; } = 3 * Math.PI / 180;

    /// <summary>
    /// Travel (mm) over which a Lead In blends onto the Wall Face and a Lead Out off it; null means the tool diameter.
    /// </summary>
    public double? LeadLength { get; init; }

    /// <summary>Errors for values Approach, Retract and Links cannot work with.</summary>
    public IReadOnlyList<Diagnostic> Validate()
    {
        var errors = new List<Diagnostic>();
        if (!(RetractDistance > 0)) errors.Add(ToolpathErrors.NotPositive("Retract Distance", RetractDistance));
        if (!(SafetyDistance > 0)) errors.Add(ToolpathErrors.NotPositive("Safety Distance", SafetyDistance));
        if (RetractDistance > 0 && SafetyDistance > 0 && RetractDistance <= SafetyDistance)
            errors.Add(ToolpathErrors.RetractNotAboveSafety(RetractDistance, SafetyDistance));
        if (PlungeFeedRate is { } plunge && !(plunge > 0)) errors.Add(ToolpathErrors.NotPositive("Plunge Feed Rate", plunge));
        if (RetractFeedRate is { } retract && !(retract > 0)) errors.Add(ToolpathErrors.NotPositive("Retract Feed Rate", retract));
        if (!(RapidFeedRate > 0)) errors.Add(ToolpathErrors.NotPositive("Rapid Feed Rate", RapidFeedRate));
        if (!(RampAngle > 0 && RampAngle <= Math.PI / 2 + 1e-12)) errors.Add(ToolpathErrors.RampAngleOutOfRange(RampAngle));
        if (LeadLength is { } lead && !(lead > 0)) errors.Add(ToolpathErrors.NotPositive("Lead Length", lead));
        return errors;
    }
}
