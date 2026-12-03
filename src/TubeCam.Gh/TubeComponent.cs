using Grasshopper.Kernel;
using Rhino;
using Rhino.Geometry;
using TubeCam.Rhino;

namespace TubeCam.Gh;

/// <summary>Detects the Tube in a closed polysurface.</summary>
public sealed class TubeComponent : TubeCamComponent
{
    public TubeComponent()
        : base("Tube", "Tube",
            "Detects a straight Tube with circular or elliptical cross-section in a closed polysurface.",
            "Setup")
    {
    }

    public override Guid ComponentGuid => new("c2d6a0e4-3b71-4f5e-a9c8-5d1e7f04b6a2");

    public override GH_Exposure Exposure => GH_Exposure.primary;

    protected override System.Drawing.Bitmap? Icon => null;

    protected override void RegisterInputParams(GH_InputParamManager pManager)
    {
        pManager.AddBrepParameter("Brep", "B", "The Tube as one closed polysurface", GH_ParamAccess.item);
        pManager.AddBooleanParameter("Flip", "F",
            "Start at the end face farther from the world origin instead of the nearer one", GH_ParamAccess.item, false);
    }

    protected override void RegisterOutputParams(GH_OutputParamManager pManager)
    {
        pManager.AddParameter(new TubeParameter(), "Tube", "T", "The detected Tube", GH_ParamAccess.item);
        pManager.AddPlaneParameter("Tube Frame", "TF",
            "Origin at the start end face centre, X along the axis into the Tube, Y along the major semi-axis",
            GH_ParamAccess.item);
        pManager.AddLineParameter("Axis", "A", "Axis from the start end face to the other end face", GH_ParamAccess.item);
        pManager.AddCurveParameter("Outer Contour", "O", "Outer contour on the start end face", GH_ParamAccess.item);
        pManager.AddCurveParameter("Inner Contour", "I", "Inner contour on the start end face", GH_ParamAccess.item);
    }

    protected override void Solve(IGH_DataAccess da)
    {
        Brep? brep = null;
        var flip = false;
        if (!da.GetData(0, ref brep)) return;
        da.GetData(1, ref flip);

        var tolerance = RhinoDoc.ActiveDoc?.ModelAbsoluteTolerance ?? 0.001;
        if (!TryGetValue(TubeDetection.Detect(brep, tolerance, flip), out var tube)) return;

        da.SetData(0, new TubeGoo(tube));
        da.SetData(1, RhinoConvert.ToRhino(tube.Frame));
        da.SetData(2, RhinoConvert.ToRhino(tube.Axis));
        da.SetData(3, RhinoConvert.ToCurve(tube.Outer));
        da.SetData(4, RhinoConvert.ToCurve(tube.Inner));
    }
}
