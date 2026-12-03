using TubeCam.Core.Geometry;

namespace TubeCam.Core.Simulation;

/// <summary>
/// One position of the flat end mill: a solid cylinder from <see cref="Tip"/> along <see cref="Axis"/> (unit, from
/// the tip towards the holder) over <see cref="Length"/>, the Stick-out.
/// </summary>
public readonly record struct ToolStamp(Point Tip, Vector Axis, double Radius, double Length);
