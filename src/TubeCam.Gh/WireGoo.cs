using Grasshopper.Kernel;
using Grasshopper.Kernel.Types;
using Rhino.Geometry;

namespace TubeCam.Gh;

/// <summary>Shared base of the Goos previewed as a cached set of wire curves.</summary>
public abstract class WireGoo<T> : GH_Goo<T>, IGH_PreviewData
{
    private Curve[]? _wires;

    protected WireGoo()
    {
    }

    protected WireGoo(T value)
        : base(value)
    {
    }

    public override bool IsValid => Value is not null;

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

    protected abstract Curve[] BuildWires(T value);

    private Curve[] Wires()
    {
        if (Value is null) return [];
        return _wires ??= BuildWires(Value);
    }
}
