namespace TubeCam.Gh;

/// <summary>Holds the Gouges an operation found and previews them as red points.</summary>
public sealed class GougeParameter : PreviewParameter<GougeGoo>
{
    public GougeParameter()
        : base("Gouge", "G", "A place where the tool enters the Part deeper than the Gouge Tolerance")
    {
    }

    public override Guid ComponentGuid => new("7e9a8c79-0830-48e1-8a2b-64f2d0676b81");
}
