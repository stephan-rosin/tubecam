using TubeCam.Core.Geometry;

namespace TubeCam.Core.Toolpaths;

/// <summary>A tool pose: the centre of the tool tip and the unit tool axis pointing into the material.</summary>
public readonly record struct ToolPose(Point Tip, Vector Axis);

/// <summary>
/// Builds Toolpath Planes by the roll rule: origin at the tip, Z the tool axis into the material, X towards the
/// Robot Position projected into the plane normal to Z, then turned by the Roll Offset. Where that projection is
/// too short X keeps the previous plane's X, and X never turns by more than <see cref="MaxRollStep"/> between
/// neighbouring planes.
/// </summary>
public sealed class PlaneBuilder
{
    /// <summary>Largest roll change between neighbouring planes, in radians; larger changes are spread over planes.</summary>
    public const double MaxRollStep = 10 * Math.PI / 180;

    /// <summary>
    /// Within this angle (radians) between the tool axis line and the direction to the robot, the projected
    /// direction is too short to set the roll.
    /// </summary>
    public const double RobotDirectionCone = 10 * Math.PI / 180;

    private readonly Point _robotPosition;
    private readonly double _rollOffset;

    /// <param name="rollOffset">Radians, right-handed about the tool axis.</param>
    public PlaneBuilder(Point robotPosition, double rollOffset)
    {
        _robotPosition = robotPosition;
        _rollOffset = rollOffset;
    }

    /// <param name="previousX">X of the plane before the first pose, e.g. the end of the preceding Toolpath.</param>
    public IReadOnlyList<Plane> Build(IReadOnlyList<ToolPose> poses, Vector? previousX = null)
    {
        var planes = new Plane[poses.Count];
        if (poses.Count == 0) return planes;

        var previous = previousX ?? LeadingX(poses);
        for (var i = 0; i < poses.Count; i++)
        {
            var z = poses[i].Axis.Unitize();
            var kept = Perpendicular(previous, z);
            var x = Target(poses[i]) is { } target ? TurnAtMost(kept, target, z, MaxRollStep) : kept;
            planes[i] = new Plane(poses[i].Tip, x, z.Cross(x));
            previous = x;
        }
        return planes;
    }

    /// <summary>X towards the robot turned by the Roll Offset, or null inside the robot direction cone.</summary>
    private Vector? Target(ToolPose pose)
    {
        var toRobot = _robotPosition - pose.Tip;
        var length = toRobot.Length;
        if (length < Tolerance.Zero) return null;
        var z = pose.Axis.Unitize();
        var projected = toRobot.ProjectPerpendicularTo(z);
        if (projected.Length < length * Math.Sin(RobotDirectionCone)) return null;
        return projected.Unitize().Rotate(_rollOffset, z);
    }

    /// <summary>The first usable target, so planes before it start where the roll rule will be.</summary>
    private Vector LeadingX(IReadOnlyList<ToolPose> poses)
    {
        foreach (var pose in poses)
            if (Target(pose) is { } target) return target;
        return poses[0].Axis.Perpendicular();
    }

    private static Vector Perpendicular(Vector x, Vector z)
    {
        var projected = x.ProjectPerpendicularTo(z);
        return projected.Length > 1e-9 ? projected.Unitize() : z.Perpendicular();
    }

    private static Vector TurnAtMost(Vector from, Vector to, Vector z, double maxAngle)
    {
        var angle = from.AngleTo(to);
        if (angle <= maxAngle) return to;
        var sign = from.Cross(to).Dot(z) >= 0 ? 1 : -1;
        return from.Rotate(sign * maxAngle, z).Unitize();
    }
}
