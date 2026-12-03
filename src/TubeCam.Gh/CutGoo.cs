using Grasshopper.Kernel;
using Grasshopper.Kernel.Types;
using Rhino.Geometry;
using TubeCam.Core.Cuts;
using TubeCam.Rhino;

namespace TubeCam.Gh;

/// <summary>A <see cref="Cut"/> in Grasshopper, previewed as the outer and inner boundary of its Wall Faces.</summary>
public sealed class CutGoo : GH_Goo<Cut>, IGH_PreviewData
{
    private Curve[]? _wires;

    public CutGoo()
    {
    }

    public CutGoo(Cut cut)
        : base(cut)
    {
    }

    public override bool IsValid => Value is not null;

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

    public BoundingBox ClippingBox
    {
        get
        {
            var box = BoundingBox.Empty;
            foreach (var wire in Wires()) box.Union(wire.GetBoundingBox(false));
            return box;
        }
    }

    public void DrawViewportWires(GH_PreviewWireArgs args)
    {
        foreach (var wire in Wires()) args.Pipeline.DrawCurve(wire, args.Color, args.Thickness);
    }

    public void DrawViewportMeshes(GH_PreviewMeshArgs args)
    {
    }

    private Curve[] Wires()
    {
        if (Value is null) return [];
        return _wires ??= Value.WallFaces
            .SelectMany(f => new[] { f.Outer, f.Inner })
            .Select(p => (Curve)new PolylineCurve(p.Points.Select(RhinoConvert.ToRhino)))
            .ToArray();
    }
}
