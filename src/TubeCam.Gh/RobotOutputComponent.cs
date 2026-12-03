using Grasshopper.Kernel;
using Grasshopper.Kernel.Data;
using Grasshopper.Kernel.Types;
using TubeCam.Core.Diagnostics;
using TubeCam.Core.Output;
using TubeCam.Rhino;

namespace TubeCam.Gh;

/// <summary>
/// Converts a Toolpath into planes, motion types, feeds and speeds for a robot plugin. The preset only supplies
/// starting values: a Tool Axis, Sign or Speed Unit that is wired overrides the preset's value.
/// </summary>
public sealed class RobotOutputComponent : TubeCamComponent
{
    private static readonly Dictionary<string, RobotPreset> Presets = new(StringComparer.OrdinalIgnoreCase)
    {
        ["KUKA|prc"] = RobotPreset.KukaPrc,
        ["Robot Components"] = RobotPreset.RobotComponents,
        ["Manual"] = RobotPreset.Manual,
    };

    private static readonly Dictionary<string, SpeedUnit> Units = new(StringComparer.OrdinalIgnoreCase)
    {
        ["mm/min"] = SpeedUnit.MillimetresPerMinute,
        ["mm/s"] = SpeedUnit.MillimetresPerSecond,
        ["m/min"] = SpeedUnit.MetresPerMinute,
        ["m/s"] = SpeedUnit.MetresPerSecond,
    };

    public RobotOutputComponent()
        : base("Robot Output", "Robot",
            "Converts a Toolpath into planes, motion types, feeds and speeds for a robot plugin. " +
            "On KUKA set $ADVANCE = 5 and C_DIS at most 0.5 mm so the robot blends the dense points.", "Output")
    {
    }

    public override Guid ComponentGuid => new("5c0f1d3e-7a52-4b6e-9d41-2f8c6a1b7e90");

    public override GH_Exposure Exposure => GH_Exposure.primary;

    protected override System.Drawing.Bitmap? Icon => null;

    protected override void RegisterInputParams(GH_InputParamManager pManager)
    {
        pManager.AddParameter(new ToolpathParameter(), "Toolpath", "TP", "The Toolpath to convert", GH_ParamAccess.item);
        pManager.AddTextParameter("Preset", "P",
            "KUKA|prc (tool axis +X, m/s), Robot Components (+Z, mm/s) or Manual (+Z, mm/min); default KUKA|prc. " +
            "Only sets starting values for the inputs below", GH_ParamAccess.item);
        pManager.AddTextParameter("Tool Axis", "TA",
            "X, Y or Z: the axis of every output plane that points along the tool; default from the preset", GH_ParamAccess.item);
        pManager.AddIntegerParameter("Sign", "S",
            "+1 when that axis points into the material, -1 when it points out of it; default from the preset", GH_ParamAccess.item);
        pManager.AddTextParameter("Speed Unit", "SU",
            "mm/min, mm/s, m/min or m/s; default from the preset", GH_ParamAccess.item);
        for (var i = 1; i < pManager.ParamCount; i++) pManager[i].Optional = true;
    }

    protected override void RegisterOutputParams(GH_OutputParamManager pManager)
    {
        pManager.AddPlaneParameter("Planes", "P", "One plane per Toolpath Plane, in the robot plugin's axis convention", GH_ParamAccess.list);
        pManager.AddTextParameter("Motion Types", "MT", "Rapid, Plunge, Feed or Retract per plane", GH_ParamAccess.list);
        pManager.AddNumberParameter("Feeds", "F", "Feed rate per plane in mm/min", GH_ParamAccess.list);
        pManager.AddNumberParameter("Speeds", "V", "Speed per plane in the Speed Unit", GH_ParamAccess.list);
        pManager.AddPlaneParameter("Plane Tree", "PT", "Planes, one branch per run of equal speed", GH_ParamAccess.tree);
        pManager.AddNumberParameter("Speed Tree", "VT", "Speeds, one branch per run of equal speed", GH_ParamAccess.tree);
        pManager.AddNumberParameter("Spindle Speed", "SS", "Spindle Speed in rpm", GH_ParamAccess.item);
    }

    protected override void Solve(IGH_DataAccess da)
    {
        ToolpathGoo? toolpath = null;
        if (!da.GetData(0, ref toolpath) || toolpath?.Value is null) return;

        var name = string.Empty;
        var preset = RobotPreset.KukaPrc;
        if (da.GetData(1, ref name) && !string.IsNullOrWhiteSpace(name) && !Presets.TryGetValue(name.Trim(), out preset))
        {
            Report([Diagnostic.Error($"Unknown Preset \"{name}\"; use KUKA|prc, Robot Components or Manual.")]);
            return;
        }

        var settings = RobotOutputSettings.For(preset);
        var axis = string.Empty;
        if (da.GetData(2, ref axis) && !string.IsNullOrWhiteSpace(axis))
        {
            if (!Enum.TryParse<ToolAxis>(axis.Trim(), true, out var parsed) || !Enum.IsDefined(parsed))
            {
                Report([Diagnostic.Error($"Unknown Tool Axis \"{axis}\"; use X, Y or Z.")]);
                return;
            }
            settings = settings with { Axis = parsed };
        }
        var sign = 0;
        if (da.GetData(3, ref sign)) settings = settings with { Sign = sign };
        var unit = string.Empty;
        if (da.GetData(4, ref unit) && !string.IsNullOrWhiteSpace(unit))
        {
            if (!Units.TryGetValue(unit.Trim(), out var parsedUnit))
            {
                Report([Diagnostic.Error($"Unknown Speed Unit \"{unit}\"; use mm/min, mm/s, m/min or m/s.")]);
                return;
            }
            settings = settings with { SpeedUnit = parsedUnit };
        }

        if (!TryGetValue(RobotOutputConversion.Convert(toolpath.Value, settings), out var output)) return;

        var planes = output.Planes.Select(p => new GH_Plane(RhinoConvert.ToRhino(p))).ToList();
        var planeTree = new GH_Structure<GH_Plane>();
        var speedTree = new GH_Structure<GH_Number>();
        for (var i = 0; i < output.Runs.Count; i++)
        {
            var run = output.Runs[i];
            var path = new GH_Path(i);
            for (var k = run.Start; k < run.Start + run.Count; k++)
            {
                planeTree.Append(planes[k], path);
                speedTree.Append(new GH_Number(output.Speeds[k]), path);
            }
        }

        da.SetDataList(0, planes);
        da.SetDataList(1, output.MotionTypes.Select(m => m.ToString()));
        da.SetDataList(2, output.Feeds);
        da.SetDataList(3, output.Speeds);
        da.SetDataTree(4, planeTree);
        da.SetDataTree(5, speedTree);
        da.SetData(6, output.SpindleSpeed);
    }
}
