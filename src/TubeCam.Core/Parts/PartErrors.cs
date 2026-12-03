using TubeCam.Core.Diagnostics;

namespace TubeCam.Core.Parts;

/// <summary>Messages about building the Part.</summary>
public static class PartErrors
{
    public static Diagnostic Composed => Diagnostic.Warning(
        "The Brep boolean of the Tube minus the Cut Bodies failed, so the Part is composed from the Tube and the " +
        "Cut Body meshes. The Gouge check still uses it; there is no Part mesh to preview.");
}
