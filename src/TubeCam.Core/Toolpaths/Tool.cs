using TubeCam.Core.Diagnostics;

namespace TubeCam.Core.Toolpaths;

/// <summary>
/// A flat end mill. The shank is assumed to have the tool diameter up to the Stick-out; holder and spindle are not
/// modelled.
/// </summary>
public sealed record Tool
{
    private Tool(double diameter, double fluteLength, double stickOut)
    {
        Diameter = diameter;
        FluteLength = fluteLength;
        StickOut = stickOut;
    }

    public double Diameter { get; }

    public double Radius => Diameter / 2;

    public double FluteLength { get; }

    /// <summary>The free length from the tip to the holder.</summary>
    public double StickOut { get; }

    /// <param name="stickOut">Defaults to <paramref name="fluteLength"/>.</param>
    public static Result<Tool> Create(double diameter, double fluteLength, double? stickOut = null)
    {
        var errors = new List<Diagnostic>();
        if (!(diameter > 0)) errors.Add(ToolpathErrors.NotPositive("Diameter", diameter));
        if (!(fluteLength > 0)) errors.Add(ToolpathErrors.NotPositive("Flute Length", fluteLength));
        if (stickOut is { } s && !(s > 0)) errors.Add(ToolpathErrors.NotPositive("Stick-out", s));
        return errors.Count > 0
            ? Result<Tool>.Failure(errors)
            : Result<Tool>.Success(new Tool(diameter, fluteLength, stickOut ?? fluteLength));
    }
}
