using Rhino;
using TubeCam.Core.Diagnostics;

namespace TubeCam.Rhino;

public static class DocumentUnits
{
    /// <summary>An error when the document's model units are not millimetres, otherwise null.</summary>
    public static Diagnostic? Check(RhinoDoc doc) =>
        doc.ModelUnitSystem == UnitSystem.Millimeters
            ? null
            : Units.NotMillimetres(doc.ModelUnitSystem.ToString());
}
