using TubeCam.Core.Geometry;

namespace TubeCam.Core.Simulation;

/// <summary>The Tube Frame axis a dexel runs along.</summary>
public enum DexelAxis
{
    X,
    Y,
    Z,
}

/// <summary>
/// One ray of a <see cref="TriDexelStock"/>: from <see cref="Origin"/> along <see cref="Direction"/> over
/// <see cref="Length"/>, with the material on it as sorted, disjoint intervals of distance from the origin.
/// </summary>
public sealed record Dexel(
    DexelAxis Axis, Point Origin, Vector Direction, double Length, IReadOnlyList<(double Start, double End)> Material);
