using Grasshopper.Kernel;
using Rhino;
using TubeCam.Core.Diagnostics;
using TubeCam.Rhino;

namespace TubeCam.Gh;

/// <summary>
/// Base of every TubeCam component: refuses to run outside a millimetre document and maps core
/// diagnostics to runtime messages (error: red, no output; warning: orange, output kept).
/// </summary>
public abstract class TubeCamComponent : GH_Component
{
    public const string Tab = "TubeCam";

    protected TubeCamComponent(string name, string nickname, string description, string subCategory)
        : base(name, nickname, description, Tab, subCategory)
    {
    }

    protected sealed override void SolveInstance(IGH_DataAccess da)
    {
        if (RhinoDoc.ActiveDoc is { } doc && DocumentUnits.Check(doc) is { } unitError)
        {
            Report([unitError]);
            return;
        }
        Solve(da);
    }

    /// <summary>Reads inputs, calls the core and sets outputs. Runs only in a millimetre document.</summary>
    protected abstract void Solve(IGH_DataAccess da);

    /// <summary>Adds a runtime message per diagnostic. Returns false when an error forbids output.</summary>
    protected bool Report(IEnumerable<Diagnostic> diagnostics)
    {
        var ok = true;
        foreach (var diagnostic in diagnostics)
        {
            var isError = diagnostic.Severity == Severity.Error;
            AddRuntimeMessage(isError ? GH_RuntimeMessageLevel.Error : GH_RuntimeMessageLevel.Warning, diagnostic.Message);
            ok &= !isError;
        }
        return ok;
    }

    /// <summary>Reports the result's diagnostics and yields its value unless it carries an error.</summary>
    protected bool TryGetValue<T>(Result<T> result, out T value)
    {
        Report(result.Diagnostics);
        value = result.HasValue ? result.Value : default!;
        return result.HasValue;
    }
}
