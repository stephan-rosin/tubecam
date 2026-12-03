using TubeCam.Core.Diagnostics;

namespace TubeCam.Core.Tubes;

/// <summary>Reasons why a polysurface is not a valid Tube.</summary>
public static class TubeErrors
{
    public static Diagnostic NotClosedSolid => Diagnostic.Error(
        "The Tube is not a closed solid. Join its faces into one closed polysurface.");

    public static Diagnostic NoCavity => Diagnostic.Error(
        "The solid has no bore running through it (solid bar); a Tube has exactly one.");

    public static Diagnostic MoreThanOneCavity => Diagnostic.Error(
        "The solid has more than one bore or cavity; a Tube has exactly one bore.");

    public static Diagnostic BentAxis => Diagnostic.Error(
        "The Tube's axis is not straight; only straight Tubes are supported.");

    public static Diagnostic VaryingCrossSection => Diagnostic.Error(
        "The cross-section varies along the axis; a Tube has a constant cross-section.");

    public static Diagnostic EndFacesNotPerpendicular => Diagnostic.Error(
        "The Tube needs two planar end faces perpendicular to its axis; mitred or missing end faces are not supported.");

    public static Diagnostic OuterContourNotCircleOrEllipse => Diagnostic.Error(
        "The outer contour is neither a circle nor an ellipse.");

    public static Diagnostic InnerContourNotAllowed => Diagnostic.Error(
        "The inner contour is not allowed: it must be a circle, an ellipse or a constant normal offset of the " +
        "outer contour (a rectangular bore is not).");

    public static Diagnostic NonCoaxialBore(double offset) => Diagnostic.Error(
        $"The bore is not coaxial with the outer contour: its centre is {offset:0.###} mm off the axis.");

    public static Diagnostic BoreBreaksThrough => Diagnostic.Error(
        "The bore breaks through the outer contour; the wall must be closed all around.");
}
