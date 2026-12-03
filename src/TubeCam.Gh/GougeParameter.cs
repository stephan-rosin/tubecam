using System.Drawing;
using Grasshopper.Kernel;
using Rhino.Geometry;

namespace TubeCam.Gh;

/// <summary>Holds the Gouges an operation found and previews them as red points.</summary>
public sealed class GougeParameter : GH_Param<GougeGoo>, IGH_PreviewObject
{
    public GougeParameter()
        : base("Gouge", "G", "A place where the tool enters the Part deeper than the Gouge Tolerance",
            TubeCamComponent.Tab, "Params", GH_ParamAccess.item)
    {
    }

    public override Guid ComponentGuid => new("7e9a8c79-0830-48e1-8a2b-64f2d0676b81");

    public override GH_Exposure Exposure => GH_Exposure.primary;

    protected override Bitmap? Icon => null;

    public bool Hidden { get; set; }

    public bool IsPreviewCapable => true;

    public BoundingBox ClippingBox => Preview_ComputeClippingBox();

    public void DrawViewportWires(IGH_PreviewArgs args) => Preview_DrawWires(args);

    public void DrawViewportMeshes(IGH_PreviewArgs args) => Preview_DrawMeshes(args);
}
