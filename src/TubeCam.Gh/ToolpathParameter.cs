using Grasshopper.Kernel;
using Rhino.Geometry;

namespace TubeCam.Gh;

/// <summary>Holds Toolpaths produced by Operations and previews their planes.</summary>
public sealed class ToolpathParameter : GH_Param<ToolpathGoo>, IGH_PreviewObject
{
    public ToolpathParameter()
        : base("Toolpath", "TP", "An ordered sequence of Toolpath Planes", TubeCamComponent.Tab, "Params", GH_ParamAccess.item)
    {
    }

    public override Guid ComponentGuid => new("affd0188-461d-4493-9a27-1d996f45320e");

    public override GH_Exposure Exposure => GH_Exposure.primary;

    protected override System.Drawing.Bitmap? Icon => null;

    public bool Hidden { get; set; }

    public bool IsPreviewCapable => true;

    public BoundingBox ClippingBox => Preview_ComputeClippingBox();

    public void DrawViewportWires(IGH_PreviewArgs args) => Preview_DrawWires(args);

    public void DrawViewportMeshes(IGH_PreviewArgs args) => Preview_DrawMeshes(args);
}
