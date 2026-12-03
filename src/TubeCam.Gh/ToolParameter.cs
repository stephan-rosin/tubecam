using Grasshopper.Kernel;

namespace TubeCam.Gh;

/// <summary>Holds Tools defined by the Tool component.</summary>
public sealed class ToolParameter : GH_Param<ToolGoo>
{
    public ToolParameter()
        : base("Tool", "Tool", "A flat end mill defined by the Tool component", TubeCamComponent.Tab, "Params", GH_ParamAccess.item)
    {
    }

    public override Guid ComponentGuid => new("af2dcc46-e777-46ed-bf22-5732a38c863e");

    public override GH_Exposure Exposure => GH_Exposure.primary;

    protected override System.Drawing.Bitmap? Icon => null;
}
