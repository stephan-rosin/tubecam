namespace TubeCam.Gh;

/// <summary>Holds Tubes produced by the Tube component and previews them.</summary>
public sealed class TubeParameter : PreviewParameter<TubeGoo>
{
    public TubeParameter()
        : base("Tube", "Tube", "A straight Tube detected by the Tube component")
    {
    }

    public override Guid ComponentGuid => new("6b3f0c55-8f0e-4b8e-9d0a-2f6a5f2c1e47");
}
