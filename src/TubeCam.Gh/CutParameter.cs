using Grasshopper.Kernel;
using Rhino.Geometry;

namespace TubeCam.Gh;

/// <summary>Holds Cuts produced by the Cut component and previews them.</summary>
public sealed class CutParameter : GH_Param<CutGoo>, IGH_PreviewObject
{
    public CutParameter()
        : base("Cut", "Cut", "A Cut detected by the Cut component", TubeCamComponent.Tab, "Params", GH_ParamAccess.item)
    {
    }

    public override Guid ComponentGuid => new("8e1d4b27-5a3c-4f0b-b6d9-71c2e8a4f305");

    public override GH_Exposure Exposure => GH_Exposure.primary;

    protected override System.Drawing.Bitmap? Icon => null;

    public bool Hidden { get; set; }

    public bool IsPreviewCapable => true;

    public BoundingBox ClippingBox => Preview_ComputeClippingBox();

    public void DrawViewportWires(IGH_PreviewArgs args) => Preview_DrawWires(args);

    public void DrawViewportMeshes(IGH_PreviewArgs args) => Preview_DrawMeshes(args);
}
