using Grasshopper.Kernel;
using Grasshopper.Kernel.Types;
using Rhino.Geometry;
using TubeCam.Core.Cuts;
using TubeCam.Rhino;

namespace TubeCam.Gh;

/// <summary>A <see cref="Cut"/> in Grasshopper, previewed as the outer and inner boundary of its Wall Faces.</summary>
public sealed class CutGoo : WireGoo<Cut>
{
    public CutGoo()
    {
    }

    public CutGoo(Cut cut)
        : base(cut)
    {
    }

    public override string TypeName => "Cut";

    public override string TypeDescription => "A single connected opening through the Tube wall";

    public override IGH_Goo Duplicate() => new CutGoo(Value);

    public override string ToString()
    {
        if (Value is null) return "Null Cut";
        var chain = Value.Chain();
        var shape = chain.HasValue && !chain.Value.IsClosed ? ", open at a Tube end" : "";
        return $"Cut ({Value.WallFaces.Count} Wall Faces{shape})";
    }

    protected override Curve[] BuildWires(Cut cut) =>
        cut.WallFaces
            .SelectMany(f => new[] { f.Outer, f.Inner })
            .Select(p => (Curve)new PolylineCurve(p.Points.Select(RhinoConvert.ToRhino)))
            .ToArray();
}
