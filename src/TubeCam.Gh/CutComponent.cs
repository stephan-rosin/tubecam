using Grasshopper.Kernel;
using Rhino;
using Rhino.Geometry;
using TubeCam.Rhino;

namespace TubeCam.Gh;

/// <summary>Detects the Wall Faces of every Cut Body in a Tube and previews their indices.</summary>
public sealed class CutComponent : TubeCamComponent
{
    private readonly List<(Point3d Location, string Text)> _labels = [];

    public CutComponent()
        : base("Cut", "Cut",
            "Detects the Wall Faces of each Cut Body in the Tube and gives one Cut per Cut Body, and builds the " +
            "Part every Toolpath is checked against. Previews the index of every Wall Face.",
            "Setup")
    {
    }

    public override Guid ComponentGuid => new("4f9a2c61-d7e3-4b85-9a1f-3c6e0b8d5a72");

    public override GH_Exposure Exposure => GH_Exposure.primary;

    protected override System.Drawing.Bitmap? Icon => null;

    protected override void RegisterInputParams(GH_InputParamManager pManager)
    {
        pManager.AddParameter(new TubeParameter(), "Tube", "T", "The Tube from the Tube component", GH_ParamAccess.item);
        pManager.AddBrepParameter("Cut Bodies", "CB",
            "Closed solids, each describing the material one Cut removes from the Tube", GH_ParamAccess.list);
    }

    protected override void RegisterOutputParams(GH_OutputParamManager pManager)
    {
        pManager.AddParameter(new CutParameter(), "Cuts", "C", "One Cut per Cut Body, in input order", GH_ParamAccess.list);
        pManager.AddMeshParameter("Part", "P",
            "The Part: the Tube minus all Cut Bodies, as meshed for the Gouge check", GH_ParamAccess.item);
    }

    protected override void BeforeSolveInstance()
    {
        _labels.Clear();
        base.BeforeSolveInstance();
    }

    protected override void Solve(IGH_DataAccess da)
    {
        TubeGoo? tube = null;
        var bodies = new List<Brep?>();
        if (!da.GetData(0, ref tube) || tube?.Value is null) return;
        if (!da.GetDataList(1, bodies)) return;

        var tolerance = RhinoDoc.ActiveDoc?.ModelAbsoluteTolerance ?? 0.001;
        if (!TryGetValue(CutDetection.Detect(tube.Value, bodies, tolerance), out var detected)) return;
        if (!TryGetValue(PartBuilder.Build(tube.Value, bodies.OfType<Brep>().ToList(), tolerance), out var part)) return;
        var cuts = detected.Select(c => c.WithPart(part.Part)).ToList();

        foreach (var cut in cuts)
            for (var i = 0; i < cut.WallFaces.Count; i++)
                _labels.Add((RhinoConvert.ToRhino(cut.WallFaceCenter(i)), i.ToString()));
        da.SetDataList(0, cuts.Select(c => new CutGoo(c)));
        if (part.Mesh is not null) da.SetData(1, part.Mesh);
    }

    public override BoundingBox ClippingBox
    {
        get
        {
            var box = base.ClippingBox;
            foreach (var (location, _) in _labels) box.Union(location);
            return box;
        }
    }

    public override void DrawViewportWires(IGH_PreviewArgs args)
    {
        base.DrawViewportWires(args);
        if (Hidden || Locked) return;
        foreach (var (location, text) in _labels) args.Display.DrawDot(location, text);
    }
}
