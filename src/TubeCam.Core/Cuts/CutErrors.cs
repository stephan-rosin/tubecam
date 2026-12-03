using TubeCam.Core.Diagnostics;
using TubeCam.Core.Geometry;

namespace TubeCam.Core.Cuts;

/// <summary>Reasons why a Cut Body does not give a Cut.</summary>
public static class CutErrors
{
    public static Diagnostic NotClosed => Diagnostic.Error(
        "The Cut Body is not a closed solid. Join its faces into one closed polysurface.");

    public static Diagnostic DoesNotTouchTube => Diagnostic.Error(
        "The Cut Body does not touch the Tube wall.");

    public static Diagnostic BlindPocket => Diagnostic.Error(
        "The Cut Body does not pierce both the outer and the inner surface of the Tube (blind pocket). " +
        "A Cut must go through the whole wall.");

    public static Diagnostic MoreThanOneWallRegion => Diagnostic.Error(
        "The Cut Body cuts the Tube wall in more than one separate region. Split it into one Cut Body per opening.");

    public static Diagnostic TouchesOtherCutBody(int other, Point? location = null) => Diagnostic.Error(
        $"The Cut Body touches or overlaps Cut Body {other} inside the Tube wall. Union them into one Cut Body.",
        location);

    public static Diagnostic NotGapFreeBand(int wallFace, Point location) => Diagnostic.Error(
        $"The Wall Faces do not form a gap-free band around the opening: Wall Face {wallFace} has no neighbour " +
        "at one side, and the gap is not at a Tube end face.",
        location);

    public static Diagnostic DoublyCurved(int wallFace) => Diagnostic.Error(
        $"Wall Face {wallFace} is doubly curved. Only planar and ruled Wall Faces (planes, cylinders, cones, " +
        "extrusions) can be machined; remodel it as one of these.");

    public static Diagnostic RulingsDoNotCrossWall(int wallFace) => Diagnostic.Error(
        $"Wall Face {wallFace} is ruled, but its straight lines do not run from the outer to the inner surface " +
        "of the Tube, so the tool flank cannot follow them.");

    public static Diagnostic NotThroughWholeWall(int wallFace) => Diagnostic.Error(
        $"Wall Face {wallFace} does not run through the whole wall from the outer to the inner surface. " +
        "Wall Faces stacked through the wall are not supported yet.");

    /// <summary>The diagnostic with the Cut Body it belongs to named in front.</summary>
    public static Diagnostic ForCutBody(int cutBody, Diagnostic diagnostic) =>
        diagnostic with { Message = $"Cut Body {cutBody}: {diagnostic.Message}" };
}
