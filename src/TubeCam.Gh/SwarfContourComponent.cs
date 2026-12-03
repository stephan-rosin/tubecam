using Grasshopper.Kernel;
using Grasshopper.Kernel.Parameters;
using Rhino.Geometry;
using TubeCam.Core.Strategies;
using TubeCam.Core.Toolpaths;
using TubeCam.Rhino;

namespace TubeCam.Gh;

/// <summary>Machines the Wall Faces of a Cut with the tool flank along each Ruling.</summary>
public sealed class SwarfContourComponent : OperationComponent
{
    private const string RollOffset = "Roll Offset";
    private const string ChordTolerance = "Chord Tolerance";
    private const string MaxAngleStep = "Max Angle Step";
    private const string MinPointSpacing = "Min Point Spacing";
    private const string RetractDistance = "Retract Distance";
    private const string SafetyDistance = "Safety Distance";
    private const string PlungeFeedRate = "Plunge Feed Rate";
    private const string RetractFeedRate = "Retract Feed Rate";
    private const string RapidFeedRate = "Rapid Feed Rate";
    private const string RampAngle = "Ramp Angle";
    private const string MillingDirection = "Milling Direction";
    private const string StartPoint = "Start Point";
    private const string GougeTolerance = "Gouge Tolerance";
    private const string FinishingPass = "Finishing Pass";
    private const string WallAllowance = "Wall Allowance";
    private const string Overrun = "Overrun";
    private const string FinishingFeedRate = "Finishing Feed Rate";
    private const string LeadLength = "Lead Length";
    private const string TabCount = "Tab Count";
    private const string TabPositions = "Tab Positions";
    private const string TabWidth = "Tab Width";
    private const string TabHeight = "Tab Height";
    private const string WallFaceIndices = "Wall Face Indices";
    private const string SwarfTolerance = "Swarf Tolerance";

    private static readonly OptionalInput[] Optionals =
    [
        OptionalInput.Number(RollOffset, "RO",
            "Angle in degrees added to the Roll of every Toolpath Plane, right-handed about the tool axis; default 0"),
        OptionalInput.Number(ChordTolerance, "CT",
            "Largest deviation of the tip path between Toolpath Planes in mm; default 0.05"),
        OptionalInput.Number(MaxAngleStep, "AS",
            "Largest tool-axis change between neighbouring Toolpath Planes in degrees; default 2"),
        OptionalInput.Number(MinPointSpacing, "PS",
            "Smallest distance between Toolpath Planes in mm unless the axis step forces one; default 1.0, at least 0.5"),
        OptionalInput.Number(RetractDistance, "RD",
            "Distance of the Retract Surface from the Tube's outer surface along the Wall Normal in mm; default 80"),
        OptionalInput.Number(SafetyDistance, "SD",
            "Distance before the material, along the tool axis, where rapid switches to plunge or retract feed in mm; " +
            "default 20, must be smaller than Retract Distance"),
        OptionalInput.Number(PlungeFeedRate, "PF", "Feed rate into the material in mm/min; default 50 % of Feed Rate"),
        OptionalInput.Number(RetractFeedRate, "RF", "Feed rate out of the material in mm/min; default Feed Rate"),
        OptionalInput.Number(RapidFeedRate, "QF", "Feed rate of rapid moves in mm/min; default 5000"),
        OptionalInput.Number(RampAngle, "RA",
            "Angle in degrees at which the tool descends along its path to the next Pass; 90 plunges straight; default 3"),
        new OptionalInput(MillingDirection, "MD",
            "0 = Climb (default), 1 = Conventional, for a spindle turning clockwise seen from the spindle (M3)",
            () =>
            {
                var param = new Param_Integer();
                param.AddNamedValue("Climb", 0);
                param.AddNamedValue("Conventional", 1);
                return param;
            }),
        new OptionalInput(StartPoint, "SP",
            "Where a closed chain starts: the closest point on its outer boundary; default the middle of the longest Wall Face",
            () => new Param_Point()),
        OptionalInput.Number(GougeTolerance, "GT",
            "Depth in mm the tool may enter the Part before it counts as a Gouge; default 0.05"),
        new OptionalInput(FinishingPass, "FP",
            "Whether a Finishing Pass cuts the full depth plus Overrun in one run after roughing; default true",
            () => new Param_Boolean()),
        OptionalInput.Number(WallAllowance, "WA",
            "Material the roughing Passes leave on the Wall Faces in mm; default 0.2, 0 without Finishing Pass"),
        OptionalInput.Number(Overrun, "OV",
            "How far the tip passes the inner boundary along the extended Ruling on the last Pass in mm; default 1"),
        OptionalInput.Number(FinishingFeedRate, "FF",
            "Feed rate of the Finishing Pass with its Lead In/Out and overlap in mm/min; default Feed Rate"),
        OptionalInput.Number(LeadLength, "LL",
            "Tip travel over which the Finishing Pass blends onto and off the Wall Faces in mm; default tool diameter"),
        new OptionalInput(TabCount, "TC",
            "How many Tabs hold the Slug, spaced evenly along the outer boundary clear of Corners and the Lead In; default 0",
            () => new Param_Integer()),
        new OptionalInput(TabPositions, "TB",
            "Tabs at the closest points of the outer boundary; override Tab Count",
            () => new Param_Point(), GH_ParamAccess.list),
        OptionalInput.Number(TabWidth, "TW", "Length of tip path over which a Tab keeps its full height in mm; default 5"),
        OptionalInput.Number(TabHeight, "TH", "Material a Tab leaves above the inner boundary in mm; default 1"),
        new OptionalInput(WallFaceIndices, "WF",
            "Indices of the Wall Faces to machine, side-by-side neighbours in any order; required when the Cut has " +
            "stacked Wall Faces; default all Wall Faces",
            () => new Param_Integer(), GH_ParamAccess.list),
        OptionalInput.Number(SwarfTolerance, "ST",
            "Largest deviation of the tool flank from a twisted Wall Face in mm without a warning; default 0.02"),
    ];

    public SwarfContourComponent()
        : base("Swarf Contour", "Swarf",
            "Cuts a slot of tool width along the Wall Faces of a Cut with the tool flank along each Ruling. " +
            "Zoom in and use \"+\" for optional inputs.",
            "Operations")
    {
    }

    public override Guid ComponentGuid => new("4afce85b-6f05-4910-8382-701a29da5e83");

    public override GH_Exposure Exposure => GH_Exposure.primary;

    protected override System.Drawing.Bitmap? Icon => null;

    protected override IReadOnlyList<OptionalInput> OptionalInputs => Optionals;

    protected override void RegisterInputParams(GH_InputParamManager pManager)
    {
        pManager.AddParameter(new CutParameter(), "Cut", "C", "The Cut whose Wall Faces are machined", GH_ParamAccess.item);
        pManager.AddParameter(new ToolParameter(), "Tool", "T", "The flat end mill", GH_ParamAccess.item);
        pManager.AddNumberParameter("Max Depth Step", "DS", "Largest Depth Step along the Ruling in mm", GH_ParamAccess.item);
        pManager.AddNumberParameter("Spindle Speed", "S", "Spindle Speed in rpm", GH_ParamAccess.item);
        pManager.AddNumberParameter("Feed Rate", "F", "Feed Rate in mm/min", GH_ParamAccess.item);
        pManager.AddPointParameter("Robot Position", "RP",
            "Where the robot stands; the X axis of every Toolpath Plane faces it", GH_ParamAccess.item);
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
        var maxDepthStep = 0.0;
        var spindleSpeed = 0.0;
        var feedRate = 0.0;
        var robot = Point3d.Unset;
        if (!da.GetData(0, ref cut) || cut?.Value is null) return;
        if (!da.GetData(1, ref tool) || tool?.Value is null) return;
        if (!da.GetData(2, ref maxDepthStep) || !da.GetData(3, ref spindleSpeed) || !da.GetData(4, ref feedRate)) return;
        if (!da.GetData(5, ref robot)) return;

        var defaults = PointDensity.Default;
        var density = PointDensity.Create(
            Optional(da, ChordTolerance, defaults.ChordTolerance),
            Optional(da, MaxAngleStep, defaults.MaxAngleStep * 180 / Math.PI) * Math.PI / 180,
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
                LeadLength = OptionalOrNull(da, LeadLength),
            },
        };
        var direction = Optional(da, MillingDirection, 0);
        if (direction is not (0 or 1))
        {
            AddRuntimeMessage(GH_RuntimeMessageLevel.Error, "Milling Direction must be 0 (Climb) or 1 (Conventional).");
            return;
        }
        var startPoint = Optional(da, StartPoint, Point3d.Unset);
        var strategy = new SwarfContour
        {
            MaxDepthStep = maxDepthStep,
            MillingDirection = direction == 0 ? TubeCam.Core.Strategies.MillingDirection.Climb : TubeCam.Core.Strategies.MillingDirection.Conventional,
            StartPoint = startPoint.IsValid ? RhinoConvert.ToCore(startPoint) : null,
        };
        strategy = strategy with
        {
            FinishingPass = Optional(da, FinishingPass, strategy.FinishingPass),
            WallAllowance = Optional(da, WallAllowance, strategy.WallAllowance),
            Overrun = Optional(da, Overrun, strategy.Overrun),
            FinishingFeedRate = OptionalOrNull(da, FinishingFeedRate),
            TabCount = Optional(da, TabCount, strategy.TabCount),
            TabPositions = OptionalList<Point3d>(da, TabPositions).Where(p => p.IsValid).Select(p => RhinoConvert.ToCore(p)).ToList(),
            TabWidth = Optional(da, TabWidth, strategy.TabWidth),
            TabHeight = Optional(da, TabHeight, strategy.TabHeight),
            WallFaceIndices = OptionalList<int>(da, WallFaceIndices),
            SwarfTolerance = Optional(da, SwarfTolerance, strategy.SwarfTolerance),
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
