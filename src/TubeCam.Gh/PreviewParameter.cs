using Grasshopper.Kernel;
using Grasshopper.Kernel.Types;
using Rhino.Geometry;

namespace TubeCam.Gh;

/// <summary>Shared base of the TubeCam parameters whose Goo previews itself in the viewport.</summary>
public abstract class PreviewParameter<TGoo> : GH_Param<TGoo>, IGH_PreviewObject
    where TGoo : class, IGH_Goo
{
    protected PreviewParameter(string name, string nickname, string description)
        : base(name, nickname, description, TubeCamComponent.Tab, "Params", GH_ParamAccess.item)
    {
    }

    public override GH_Exposure Exposure => GH_Exposure.primary;

    protected override System.Drawing.Bitmap? Icon => null;

    public bool Hidden { get; set; }

    public bool IsPreviewCapable => true;

    public BoundingBox ClippingBox => Preview_ComputeClippingBox();

    public void DrawViewportWires(IGH_PreviewArgs args) => Preview_DrawWires(args);

    public void DrawViewportMeshes(IGH_PreviewArgs args) => Preview_DrawMeshes(args);
}
