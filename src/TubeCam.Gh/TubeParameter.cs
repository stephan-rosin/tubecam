using Grasshopper.Kernel;
using Rhino.Geometry;

namespace TubeCam.Gh;

/// <summary>Holds Tubes produced by the Tube component and previews them.</summary>
public sealed class TubeParameter : GH_Param<TubeGoo>, IGH_PreviewObject
{
    public TubeParameter()
        : base("Tube", "Tube", "A straight Tube detected by the Tube component", TubeCamComponent.Tab, "Params",
            GH_ParamAccess.item)
    {
    }

    public override Guid ComponentGuid => new("6b3f0c55-8f0e-4b8e-9d0a-2f6a5f2c1e47");

    public override GH_Exposure Exposure => GH_Exposure.primary;

    protected override System.Drawing.Bitmap? Icon => null;

    public bool Hidden { get; set; }

    public bool IsPreviewCapable => true;

    public BoundingBox ClippingBox => Preview_ComputeClippingBox();

    public void DrawViewportWires(IGH_PreviewArgs args) => Preview_DrawWires(args);

    public void DrawViewportMeshes(IGH_PreviewArgs args) => Preview_DrawMeshes(args);
}
