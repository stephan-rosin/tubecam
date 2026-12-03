namespace TubeCam.Gh;

/// <summary>Holds Cuts produced by the Cut component and previews them.</summary>
public sealed class CutParameter : PreviewParameter<CutGoo>
{
    public CutParameter()
        : base("Cut", "Cut", "A Cut detected by the Cut component")
    {
    }

    public override Guid ComponentGuid => new("8e1d4b27-5a3c-4f0b-b6d9-71c2e8a4f305");
}
