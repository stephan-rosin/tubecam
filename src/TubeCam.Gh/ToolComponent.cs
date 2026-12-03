using Grasshopper.Kernel;
using TubeCam.Core.Toolpaths;

namespace TubeCam.Gh;

/// <summary>Defines the flat end mill an Operation uses.</summary>
public sealed class ToolComponent : TubeCamComponent
{
    public ToolComponent()
        : base("Tool", "Tool", "Defines a flat end mill by diameter, flute length and Stick-out.", "Setup")
    {
    }

    public override Guid ComponentGuid => new("e9c29db1-1117-4f5d-9208-c3871ba5c9db");

    public override GH_Exposure Exposure => GH_Exposure.primary;

    protected override System.Drawing.Bitmap? Icon => null;

    protected override void RegisterInputParams(GH_InputParamManager pManager)
    {
        pManager.AddNumberParameter("Diameter", "D", "Tool diameter in mm", GH_ParamAccess.item);
        pManager.AddNumberParameter("Flute Length", "FL", "Flute length in mm", GH_ParamAccess.item);
        pManager.AddNumberParameter("Stick-out", "SO",
            "Free length from the tip to the holder in mm; defaults to the flute length", GH_ParamAccess.item);
        pManager[2].Optional = true;
    }

    protected override void RegisterOutputParams(GH_OutputParamManager pManager)
    {
        pManager.AddParameter(new ToolParameter(), "Tool", "T", "The flat end mill", GH_ParamAccess.item);
    }

    protected override void Solve(IGH_DataAccess da)
    {
        var diameter = 0.0;
        var fluteLength = 0.0;
        var stickOut = 0.0;
        if (!da.GetData(0, ref diameter) || !da.GetData(1, ref fluteLength)) return;
        double? given = da.GetData(2, ref stickOut) ? stickOut : null;

        if (TryGetValue(Tool.Create(diameter, fluteLength, given), out var tool)) da.SetData(0, new ToolGoo(tool));
    }
}
