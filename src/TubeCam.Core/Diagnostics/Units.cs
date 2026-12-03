namespace TubeCam.Core.Diagnostics;

public static class Units
{
    /// <param name="unitName">Name of the document's model unit as Rhino reports it, e.g. "Inches".</param>
    public static Diagnostic NotMillimetres(string unitName) =>
        Diagnostic.Error(
            $"The Rhino document is in {unitName}, but TubeCam works in millimetres. " +
            "Set the document's model units to millimetres.");
}
