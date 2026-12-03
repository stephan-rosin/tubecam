namespace TubeCam.Gh;

/// <summary>Holds Toolpaths produced by Operations and previews their planes.</summary>
public sealed class ToolpathParameter : PreviewParameter<ToolpathGoo>
{
    public ToolpathParameter()
        : base("Toolpath", "TP", "An ordered sequence of Toolpath Planes")
    {
    }

    public override Guid ComponentGuid => new("affd0188-461d-4493-9a27-1d996f45320e");
}
