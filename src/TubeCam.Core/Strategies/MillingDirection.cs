namespace TubeCam.Core.Strategies;

/// <summary>
/// Travel direction along a Wall Face chain, for a spindle turning clockwise seen from the spindle (M3).
/// </summary>
public enum MillingDirection
{
    /// <summary>Against the chain orientation: the Part lies on the right of the travel seen from outside.</summary>
    Climb,

    /// <summary>With the chain orientation.</summary>
    Conventional,
}
