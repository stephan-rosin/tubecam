using System.Drawing;
using Grasshopper.Kernel;

namespace TubeCam.Gh;

public class TubeCamInfo : GH_AssemblyInfo
{
    public override string Name => "TubeCam";

    public override Bitmap? Icon => null;

    public override string Description =>
        "5-axis milling toolpaths for cuts in straight tubes, ending at robot planes.";

    // Never change: saved definitions identify the plug-in by this id.
    public override Guid Id => new("079c1725-0109-4729-86b1-60f5b6b0593f");

    public override string AuthorName => "Stephan Rosin";

    public override string AuthorContact => "";

    public override string AssemblyVersion => GetType().Assembly.GetName().Version?.ToString() ?? "";
}
