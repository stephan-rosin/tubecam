using TubeCam.Core.Geometry;
using TubeCam.Core.Tubes;

namespace TubeCam.Core.Linking;

/// <summary>
/// The surface around a <see cref="Tube"/> on which the tool travels between Toolpaths: the outer contour offset
/// along the Wall Normal by the Retract Distance, extended beyond both end faces by the same distance and closed
/// there by planes normal to the axis.
/// </summary>
public sealed class RetractSurface
{
    public RetractSurface(Tube tube, double retractDistance)
    {
        Tube = tube;
        RetractDistance = retractDistance;
        Contour = tube.OffsetOuter(retractDistance);
    }

    public Tube Tube { get; }

    /// <summary>Millimetres from the outer surface along the Wall Normal.</summary>
    public double RetractDistance { get; }

    /// <summary>The cross-section, on the Tube's start face like the Tube's own contours.</summary>
    public TubeContour Contour { get; }

    /// <summary>Axial extent measured from the start face: from −Retract Distance to Length + Retract Distance.</summary>
    public double Start => -RetractDistance;

    public double End => Tube.Length + RetractDistance;

    /// <summary>Position along the Tube axis measured from the start face.</summary>
    public double Along(Point point) => (point - Tube.Frame.Origin).Dot(Tube.Frame.XAxis);

    /// <summary>Where the ray from <paramref name="origin"/>, a point inside the surface, leaves it.</summary>
    public Point Exit(Point origin, Vector direction)
    {
        var u = direction.Unitize();
        var axial = u.Dot(Tube.Frame.XAxis);
        var lateral = Math.Sqrt(Math.Max(0, 1 - axial * axial));

        var distance = double.PositiveInfinity;
        if (lateral > 1e-12 && Contour.DistanceAlongRay(origin, u) is { } inPlane) distance = inPlane / lateral;
        if (Math.Abs(axial) > 1e-12)
        {
            var endPlane = axial < 0 ? Start : End;
            distance = Math.Min(distance, Math.Max(0, (endPlane - Along(origin)) / axial));
        }
        if (double.IsPositiveInfinity(distance))
            throw new InvalidOperationException("The ray does not leave the Retract Surface.");
        return origin + u * distance;
    }
}
