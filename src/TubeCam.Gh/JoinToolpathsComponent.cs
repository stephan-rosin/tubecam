using Grasshopper.Kernel;
using TubeCam.Core.Linking;

namespace TubeCam.Gh;

/// <summary>Joins Toolpaths in machining order into one program with Links on the Retract Surface.</summary>
public sealed class JoinToolpathsComponent : TubeCamComponent
{
    public JoinToolpathsComponent()
        : base("Join Toolpaths", "Join",
            "Joins Toolpaths in machining order into one, with Links the shorter way round the Tube on the Retract " +
            "Surface. All Toolpaths must use the same Tool and Spindle Speed.",
            "Output")
    {
    }

    public override Guid ComponentGuid => new("a068229a-90b9-40d3-9c41-bff0c67a5537");

    public override GH_Exposure Exposure => GH_Exposure.primary;

    protected override System.Drawing.Bitmap? Icon => null;

    protected override void RegisterInputParams(GH_InputParamManager pManager)
    {
        pManager.AddParameter(new ToolpathParameter(), "Toolpaths", "TP", "Toolpaths in machining order, all on one Tube",
            GH_ParamAccess.list);
    }

    protected override void RegisterOutputParams(GH_OutputParamManager pManager)
    {
        pManager.AddParameter(new ToolpathParameter(), "Toolpath", "TP",
            "All Toolpaths joined by Links; it keeps the Gouges of every joined Toolpath", GH_ParamAccess.item);
        pManager.AddParameter(new GougeParameter(), "Gouges", "G",
            "Every Toolpath Plane of a Link where the tool enters the Part deeper than the Gouge Tolerance",
            GH_ParamAccess.list);
    }

    protected override void Solve(IGH_DataAccess da)
    {
        var goos = new List<ToolpathGoo?>();
        if (!da.GetDataList(0, goos)) return;
        var toolpaths = goos.Where(g => g?.Value is not null).Select(g => g!.Value).ToList();

        if (!TryGetValue(ToolpathJoining.Join(toolpaths), out var joined)) return;
        da.SetData(0, new ToolpathGoo(joined.Toolpath));
        da.SetDataList(1, joined.LinkGouges.Select(g => new GougeGoo(g)));
    }
}
