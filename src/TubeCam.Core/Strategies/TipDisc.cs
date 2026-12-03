using TubeCam.Core.Geometry;

namespace TubeCam.Core.Strategies;

/// <summary>The flat end of a flat end mill: a disc of the tool radius at the tip, normal to the tool axis.</summary>
internal static class TipDisc
{
    /// <summary>
    /// The deepest tip position along <paramref name="axis"/> from <paramref name="top"/>, between 0 and
    /// <paramref name="boundary"/>, at which the tip disc stays out of the Part side of <paramref name="face"/>
    /// (a tangent plane whose normal points into the Part).
    /// </summary>
    public static double DeepestAbove(Plane face, Point top, Vector axis, double radius, double boundary)
    {
        var normal = face.ZAxis;
        var descent = axis.Dot(normal);
        if (descent <= 1e-12) return boundary;
        // The disc point furthest along the normal lies one radius out along the normal's part across the axis.
        var reach = radius * normal.ProjectPerpendicularTo(axis).Length;
        var deepest = (-reach - face.SignedDistanceTo(top)) / descent;
        return Math.Clamp(deepest, 0, boundary);
    }
}
