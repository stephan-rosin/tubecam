using Grasshopper.Kernel;
using TubeCam.Core.Diagnostics;

namespace TubeCam.Gh;

/// <summary>
/// Emits a chosen diagnostic so the runtime-message mapping and the unit check can be verified in
/// Grasshopper before real components exist.
/// </summary>
public class DiagnosticProbeComponent : TubeCamComponent
{
    public DiagnosticProbeComponent()
        : base("Diagnostic Probe", "Probe",
            "Reports a diagnostic of the chosen severity: error (red, no output), warning (orange, output) or none.",
            "Developer")
    {
    }

    public override Guid ComponentGuid => new("3f4e3e87-4589-43f5-aae0-c40ff5d8cc16");

    protected override System.Drawing.Bitmap? Icon => null;

    protected override void RegisterInputParams(GH_InputParamManager pManager)
    {
        pManager.AddTextParameter("Severity", "S", "none, warning or error", GH_ParamAccess.item, "none");
        pManager.AddTextParameter("Message", "M", "Message text of the diagnostic", GH_ParamAccess.item, "Probe diagnostic");
    }

    protected override void RegisterOutputParams(GH_OutputParamManager pManager)
    {
        pManager.AddIntegerParameter("Value", "V", "1 whenever the probe produces output", GH_ParamAccess.item);
    }

    protected override void Solve(IGH_DataAccess da)
    {
        var severity = "none";
        var message = "";
        da.GetData(0, ref severity);
        da.GetData(1, ref message);

        var result = severity.Trim().ToLowerInvariant() switch
        {
            "none" => Result<int>.Success(1),
            "warning" => Result<int>.Success(1, Diagnostic.Warning(message)),
            "error" => Result<int>.Failure(Diagnostic.Error(message)),
            _ => Result<int>.Failure(Diagnostic.Error($"Unknown severity '{severity}'; use none, warning or error.")),
        };

        if (TryGetValue(result, out var value)) da.SetData(0, value);
    }
}
