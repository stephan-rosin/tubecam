using Grasshopper.Kernel;
using Rhino.Geometry;
using TubeCam.Core.Simulation;
using TubeCam.Core.Toolpaths;
using TubeCam.Rhino;

namespace TubeCam.Gh;

/// <summary>Shows the Tube material that remains after the Toolpaths have run up to a Position.</summary>
public sealed class StockSimulationComponent : TubeCamComponent
{
    // Kept between solutions so that moving only the Position slider restores a checkpoint instead of rebuilding.
    private Cached? _cached;

    public StockSimulationComponent()
        : base("Stock Simulation", "Stock",
            "Applies the Toolpaths in order to one stock around their Cuts and shows the material that remains at " +
            "the Position; the rest of the Tube is shown unchanged.",
            "Simulation")
    {
    }

    public override Guid ComponentGuid => new("b7d3e5a1-6c2f-4e89-a0b4-3f1d9c7e2a58");

    public override GH_Exposure Exposure => GH_Exposure.primary;

    protected override System.Drawing.Bitmap? Icon => null;

    protected override void RegisterInputParams(GH_InputParamManager pManager)
    {
        pManager.AddParameter(new ToolpathParameter(), "Toolpaths", "TP", "Toolpaths in machining order, all on one Tube",
            GH_ParamAccess.list);
        pManager.AddNumberParameter("Dexel Spacing", "DS",
            "Lattice spacing in mm; finer shows more detail but scrubs slower", GH_ParamAccess.item,
            StockSimulation.DefaultSpacing);
        pManager.AddNumberParameter("Position", "P",
            "0 before the first Toolpath, 1 after the last; positions are spread evenly over the tool's travel",
            GH_ParamAccess.item, 1.0);
    }

    protected override void RegisterOutputParams(GH_OutputParamManager pManager)
    {
        pManager.AddMeshParameter("Stock", "S", "The remaining material around the Cuts", GH_ParamAccess.item);
        pManager.AddMeshParameter("Rest", "R", "The unchanged rest of the Tube", GH_ParamAccess.item);
    }

    protected override void Solve(IGH_DataAccess da)
    {
        var goos = new List<ToolpathGoo?>();
        var spacing = StockSimulation.DefaultSpacing;
        var position = 1.0;
        if (!da.GetDataList(0, goos) || !da.GetData(1, ref spacing) || !da.GetData(2, ref position)) return;
        var toolpaths = goos.Where(g => g?.Value is not null).Select(g => g!.Value).ToList();

        if (_cached is null || !_cached.Matches(toolpaths, spacing))
        {
            _cached = null;
            if (!TryGetValue(StockSimulation.Create(toolpaths, spacing), out var simulation)) return;
            _cached = new Cached(toolpaths, spacing, simulation);
        }

        da.SetData(0, RhinoMeshConvert.ToRhino(_cached.Simulation.MeshAt(position)));
        da.SetData(1, _cached.Rest);
    }

    private sealed class Cached(IReadOnlyList<Toolpath> toolpaths, double spacing, StockSimulation simulation)
    {
        private readonly Lazy<Mesh> _rest = new(() => RhinoMeshConvert.ToRhino(simulation.RestOfTube));

        public StockSimulation Simulation { get; } = simulation;

        public Mesh Rest => _rest.Value;

        public bool Matches(IReadOnlyList<Toolpath> others, double otherSpacing) =>
            otherSpacing == spacing
            && others.Count == toolpaths.Count
            && others.Zip(toolpaths).All(p => ReferenceEquals(p.First, p.Second));
    }
}
