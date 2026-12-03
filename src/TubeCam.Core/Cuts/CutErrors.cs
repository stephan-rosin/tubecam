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

    public static Diagnostic RulingsLeaveFace(int wallFace) => Diagnostic.Error(
        $"Wall Face {wallFace} is ruled, but some of its straight lines leave the face through a side edge before " +
        "they reach its boundary nearer the inner surface, so the tool flank cannot follow them from boundary to " +
        "boundary.");

    public static Diagnostic NoBoundary(int wallFace, bool outer) => Diagnostic.Error(outer
        ? $"Wall Face {wallFace} neither reaches the outer surface of the Tube nor meets a Wall Face stacked above " +
          "it at one Wall Kink."
        : $"Wall Face {wallFace} neither reaches the inner surface of the Tube nor meets a Wall Face stacked below " +
          "it at one Wall Kink.");

    public static Diagnostic SelectionRequired => Diagnostic.Error(
        "The Cut has Wall Faces stacked through the wall (Wall Kinks). Select a chain of side-by-side Wall Faces " +
        "by index for each Swarf Contour, e.g. the outer faces in one operation and the lower faces in another.");

    public static Diagnostic NotAChain(IReadOnlyList<int> wallFaces) => Diagnostic.Error(
        $"Wall Faces {string.Join(", ", wallFaces)} do not form a chain of side-by-side neighbours. Select faces " +
        "that follow each other around the opening, open or closed, each once and none stacked on another.");

    public static Diagnostic NotOuterClear(int wallFace, Point location) => Diagnostic.Error(
        $"Wall Face {wallFace} is not Outer Clear: its Rulings, extended beyond its outer boundary, run into the " +
        "Part, so the tool shank would cut it. Remodel the face so its Rulings exit clear of the Part.",
        location);

    public static Diagnostic UnknownWallFace(int wallFace, int count) => Diagnostic.Error(
        $"There is no Wall Face {wallFace}; the Cut has Wall Faces 0 to {count - 1}.");

    /// <summary>The diagnostic with the Cut Body it belongs to named in front.</summary>
    public static Diagnostic ForCutBody(int cutBody, Diagnostic diagnostic) =>
        diagnostic with { Message = $"Cut Body {cutBody}: {diagnostic.Message}" };
}
