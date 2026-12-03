using TubeCam.Core.Geometry;
using TubeCam.Core.Toolpaths;

namespace TubeCam.Core.Linking;

/// <summary>
/// The dense tool poses of a Link between two poses on a <see cref="RetractSurface"/>: the shorter way around the
/// Tube on the lateral surface, reached across an end plane straight from and to the rim where an end lies on one.
/// </summary>
internal static class SurfaceLink
{
    private const double SampleSpacing = 0.05;
    private const double ArcSamples = 512;

    /// <summary>Both ends included, exactly as given.</summary>
    public static List<ToolPose> Poses(RetractSurface surface, ToolPose from, ToolPose to)
    {
        var (fromRim, fromTheta, fromAlong) = Foot(surface, from.Tip);
        var (toRim, toTheta, toAlong) = Foot(surface, to.Tip);
        var poses = new List<ToolPose> { from };
        AddStraight(poses, fromRim, from.Axis);

        var delta = ShorterDelta(surface, fromTheta, toTheta);
        var length = Math.Sqrt(Math.Pow(ArcLength(surface, fromTheta, delta), 2) + Math.Pow(toAlong - fromAlong, 2));
        var steps = Math.Max(1, (int)Math.Ceiling(length / SampleSpacing));
        var fromLocal = Local(surface, fromTheta, from.Axis);
        var toLocal = Local(surface, toTheta, to.Axis);
        for (var k = 1; k <= steps; k++)
        {
            var s = (double)k / steps;
            var theta = fromTheta + delta * s;
            poses.Add(new ToolPose(
                OnLateral(surface, theta, fromAlong + (toAlong - fromAlong) * s),
                World(surface, theta, Slerp(fromLocal, toLocal, s))));
        }

        AddStraight(poses, to.Tip, to.Axis);
        poses[^1] = to;
        return poses;
    }

    /// <summary>
    /// The contour parameter and axial position of <paramref name="point"/> on the surface, and the rim point of the
    /// lateral surface there: the point itself on the lateral surface, the nearest rim point on an end plane.
    /// </summary>
    private static (Point Rim, double Theta, double Along) Foot(RetractSurface surface, Point point)
    {
        var theta = surface.Contour.ClosestParameter(point);
        var along = Math.Clamp(surface.Along(point), surface.Start, surface.End);
        return (OnLateral(surface, theta, along), theta, along);
    }

    private static Point OnLateral(RetractSurface surface, double theta, double along) =>
        surface.Contour.PointAt(theta) + surface.Tube.Frame.XAxis * along;

    private static void AddStraight(List<ToolPose> poses, Point to, Vector axis)
    {
        var from = poses[^1].Tip;
        var distance = from.DistanceTo(to);
        if (distance < 1e-9) return;
        var steps = (int)Math.Ceiling(distance / SampleSpacing);
        for (var k = 1; k <= steps; k++) poses.Add(new ToolPose(Point.Interpolate(from, to, (double)k / steps), axis));
    }

    /// <summary>The signed parameter change of the shorter way round the contour, by arc length.</summary>
    private static double ShorterDelta(RetractSurface surface, double from, double to)
    {
        var forward = ((to - from) % (2 * Math.PI) + 2 * Math.PI) % (2 * Math.PI);
        if (forward < 1e-12) return 0;
        var backward = forward - 2 * Math.PI;
        return ArcLength(surface, from, backward) < ArcLength(surface, from, forward) ? backward : forward;
    }

    private static double ArcLength(RetractSurface surface, double from, double delta)
    {
        var length = 0.0;
        var previous = surface.Contour.PointAt(from);
        for (var k = 1; k <= ArcSamples; k++)
        {
            var next = surface.Contour.PointAt(from + delta * k / ArcSamples);
            length += previous.DistanceTo(next);
            previous = next;
        }
        return length;
    }

    /// <summary>
    /// The axis in the frame that turns with the Tube's surface (outward normal, tangent, Tube axis), so the
    /// interpolated axis keeps its attitude to the Tube all the way round instead of sweeping through world space.
    /// </summary>
    private static Vector Local(RetractSurface surface, double theta, Vector axis)
    {
        var (normal, tangent, along) = Frame(surface, theta);
        return new Vector(axis.Dot(normal), axis.Dot(tangent), axis.Dot(along));
    }

    private static Vector World(RetractSurface surface, double theta, Vector local)
    {
        var (normal, tangent, along) = Frame(surface, theta);
        var axis = normal * local.X + tangent * local.Y + along * local.Z;
        return axis.Length > 1e-9 ? axis.Unitize() : -normal;
    }

    private static (Vector Normal, Vector Tangent, Vector Along) Frame(RetractSurface surface, double theta)
    {
        var along = surface.Tube.Frame.XAxis;
        var normal = surface.Contour.NormalAt(theta).Unitize();
        return (normal, along.Cross(normal), along);
    }

    private static Vector Slerp(Vector from, Vector to, double s)
    {
        var angle = from.AngleTo(to);
        if (angle < 1e-9) return from;
        if (Math.PI - angle < 1e-6) return from * (1 - s) + to * s;
        var sin = Math.Sin(angle);
        return from * (Math.Sin((1 - s) * angle) / sin) + to * (Math.Sin(s * angle) / sin);
    }
}
