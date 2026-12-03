using Grasshopper.Kernel;
using Grasshopper.Kernel.Parameters;
using Rhino.Geometry;
using TubeCam.Core.Strategies;
using TubeCam.Core.Toolpaths;
using TubeCam.Rhino;

namespace TubeCam.Gh;

/// <summary>Roughs out a whole Cut in Layers with a fixed Tool Axis (3+2).</summary>
public sealed class ClearingComponent : OperationComponent
{
    private const string ToolAxis = "Tool Axis";
    private const string Stepover = "Stepover";
    private const string WallAllowance = "Wall Allowance";
    private const string Overrun = "Overrun";
    private const string ChordTolerance = "Chord Tolerance";
    private const string MinPointSpacing = "Min Point Spacing";
    private const string RollOffset = "Roll Offset";
    private const string RetractDistance = "Retract Distance";
    private const string SafetyDistance = "Safety Distance";
    private const string PlungeFeedRate = "Plunge Feed Rate";
    private const string RetractFeedRate = "Retract Feed Rate";
    private const string RapidFeedRate = "Rapid Feed Rate";
    private const string RampAngle = "Ramp Angle";
    private const string GougeTolerance = "Gouge Tolerance";

    private static readonly OptionalInput[] Optionals =
    [
        new OptionalInput(ToolAxis, "TA",
            "Fixed tool axis pointing into the material; default the negative Wall Normal at the Cut centre",
            () => new Param_Vector()),
        OptionalInput.Number(Stepover, "SO", "Distance between neighbouring rings in mm; default 40 % of the tool diameter"),
        OptionalInput.Number(WallAllowance, "WA", "Clearance the whole tool keeps from the Part in mm; default 0.5"),
        OptionalInput.Number(Overrun, "OR",
            "Depth of the last Layer past the deepest inner surface in the region in mm; default 1"),
        OptionalInput.Number(ChordTolerance, "CT",
            "Largest deviation of the tip path between Toolpath Planes in mm; default 0.05"),
        OptionalInput.Number(MinPointSpacing, "PS",
            "Smallest distance between Toolpath Planes in mm; default 1.0, at least 0.5"),
        OptionalInput.Number(RollOffset, "RO",
            "Angle in degrees added to the Roll of every Toolpath Plane, right-handed about the tool axis; default 0"),
        OptionalInput.Number(RetractDistance, "RD",
            "Distance of the Retract Surface from the Tube's outer surface along the Wall Normal in mm; default 80"),
        OptionalInput.Number(SafetyDistance, "SD",
            "Distance before the material, along the tool axis, where rapid switches to plunge or retract feed in mm; " +
            "default 20, must be smaller than Retract Distance"),
        OptionalInput.Number(PlungeFeedRate, "PF", "Feed rate into the material in mm/min; default 50 % of Feed Rate"),
        OptionalInput.Number(RetractFeedRate, "RF", "Feed rate out of the material in mm/min; default Feed Rate"),
        OptionalInput.Number(RapidFeedRate, "QF", "Feed rate of rapid moves in mm/min; default 5000"),
        OptionalInput.Number(RampAngle, "RA",
            "Angle in degrees at which the tool descends into a Layer; 90 plunges straight; default 3"),
        OptionalInput.Number(GougeTolerance, "GT",
            "Depth in mm the tool may enter the Part before it counts as a Gouge; default 0.05"),
    ];

    public ClearingComponent()
        : base("Clearing", "Clear",
            "Roughs out a whole Cut to chips in Layers with a fixed Tool Axis (3+2), only where the whole tool keeps " +
            "the Wall Allowance from the Part. Zoom in and use \"+\" for optional inputs.",
            "Operations")
    {
    }

    public override Guid ComponentGuid => new("d4a7c2e9-58b1-4f36-9e0d-1b6f3a8c7e25");

    public override GH_Exposure Exposure => GH_Exposure.primary;

    protected override System.Drawing.Bitmap? Icon => null;

    protected override IReadOnlyList<OptionalInput> OptionalInputs => Optionals;

    protected override void RegisterInputParams(GH_InputParamManager pManager)
    {
        pManager.AddParameter(new CutParameter(), "Cut", "C", "The Cut whose material is cleared", GH_ParamAccess.item);
        pManager.AddParameter(new ToolParameter(), "Tool", "T", "The flat end mill", GH_ParamAccess.item);
        pManager.AddNumberParameter("Max Layer Step", "LS",
            "Largest distance between Layers along the Tool Axis in mm, at most the flute length", GH_ParamAccess.item);
        pManager.AddNumberParameter("Spindle Speed", "S", "Spindle Speed in rpm", GH_ParamAccess.item);
        pManager.AddNumberParameter("Feed Rate", "F", "Feed Rate in mm/min", GH_ParamAccess.item);
        pManager.AddPointParameter("Robot Position", "RP",
            "Where the robot stands; the X axis of the Toolpath Planes faces it from the Cut centre", GH_ParamAccess.item);
    }

    protected override void RegisterOutputParams(GH_OutputParamManager pManager)
    {
        pManager.AddParameter(new ToolpathParameter(), "Toolpath", "TP", "The Toolpath of this Operation", GH_ParamAccess.item);
        pManager.AddParameter(new GougeParameter(), "Gouges", "G",
            "Every Toolpath Plane where the tool enters the Part deeper than the Gouge Tolerance", GH_ParamAccess.list);
    }

    protected override void Solve(IGH_DataAccess da)
    {
        CutGoo? cut = null;
        ToolGoo? tool = null;
        var maxLayerStep = 0.0;
        var spindleSpeed = 0.0;
        var feedRate = 0.0;
        var robot = Point3d.Unset;
        if (!da.GetData(0, ref cut) || cut?.Value is null) return;
        if (!da.GetData(1, ref tool) || tool?.Value is null) return;
        if (!da.GetData(2, ref maxLayerStep) || !da.GetData(3, ref spindleSpeed) || !da.GetData(4, ref feedRate)) return;
        if (!da.GetData(5, ref robot)) return;

        var defaults = PointDensity.Default;
        var density = PointDensity.Create(
            Optional(da, ChordTolerance, defaults.ChordTolerance),
            defaults.MaxAngleStep,
            Optional(da, MinPointSpacing, defaults.MinPointSpacing));
        if (!TryGetValue(density, out var pointDensity)) return;

        var linking = new LinkingSettings();
        var settings = new OperationSettings
        {
            Tool = tool.Value,
            SpindleSpeed = spindleSpeed,
            FeedRate = feedRate,
            RobotPosition = RhinoConvert.ToCore(robot),
            RollOffset = Optional(da, RollOffset, 0.0) * Math.PI / 180,
            Density = pointDensity,
            GougeTolerance = Optional(da, GougeTolerance, 0.05),
            Linking = new LinkingSettings
            {
                RetractDistance = Optional(da, RetractDistance, linking.RetractDistance),
                SafetyDistance = Optional(da, SafetyDistance, linking.SafetyDistance),
                PlungeFeedRate = OptionalOrNull(da, PlungeFeedRate),
                RetractFeedRate = OptionalOrNull(da, RetractFeedRate),
                RapidFeedRate = Optional(da, RapidFeedRate, linking.RapidFeedRate),
                RampAngle = Optional(da, RampAngle, linking.RampAngle * 180 / Math.PI) * Math.PI / 180,
            },
        };
        var axis = Optional(da, ToolAxis, Vector3d.Unset);
        var strategy = new Clearing
        {
            MaxLayerStep = maxLayerStep,
            ToolAxis = axis.IsValid ? RhinoConvert.ToCore(axis) : null,
            Stepover = OptionalOrNull(da, Stepover),
            WallAllowance = Optional(da, WallAllowance, 0.5),
            Overrun = Optional(da, Overrun, 1.0),
        };
        if (!TryGetValue(strategy.Plan(cut.Value, settings), out var toolpath)) return;
        da.SetData(0, new ToolpathGoo(toolpath));
        da.SetDataList(1, toolpath.Gouges.Select(g => new GougeGoo(g)));
    }

    /// <summary>Null when the input is absent or empty, so the default can depend on other inputs.</summary>
    private double? OptionalOrNull(IGH_DataAccess da, string name)
    {
        var value = Optional(da, name, double.NaN);
        return double.IsNaN(value) ? null : value;
    }
}
