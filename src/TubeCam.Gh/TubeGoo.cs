using Grasshopper.Kernel;
using Grasshopper.Kernel.Types;
using Rhino.Geometry;
using TubeCam.Core.Tubes;
using TubeCam.Rhino;

namespace TubeCam.Gh;

/// <summary>A <see cref="Tube"/> in Grasshopper, previewed as its contours at both end faces and four lines along each surface.</summary>
public sealed class TubeGoo : GH_Goo<Tube>, IGH_PreviewData
{
    private Curve[]? _wires;

    public TubeGoo()
    {
    }

    public TubeGoo(Tube tube)
        : base(tube)
    {
    }

    public override bool IsValid => Value is not null;

    public override string TypeName => "Tube";

    public override string TypeDescription => "A straight Tube with circular or elliptical cross-section";

    public override IGH_Goo Duplicate() => new TubeGoo(Value);

    public override string ToString() => Value is null
        ? "Null Tube"
        : $"Tube ({Describe(Value.Outer)} outside, {Describe(Value.Inner)} inside, {Value.Length:0.###} mm long)";

    public override bool CastTo<TQ>(ref TQ target)
    {
        if (Value is not null && typeof(TQ).IsAssignableFrom(typeof(GH_Plane)))
        {
            target = (TQ)(object)new GH_Plane(RhinoConvert.ToRhino(Value.Frame));
            return true;
        }
        return false;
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
        return _wires ??= BuildWires(Value);
    }

    private static Curve[] BuildWires(Tube tube)
    {
        var along = RhinoConvert.ToRhino(tube.Frame.XAxis * tube.Length);
        var wires = new List<Curve>();
        foreach (var contour in new[] { tube.Outer, tube.Inner })
        {
            var start = RhinoConvert.ToCurve(contour);
            var end = start.DuplicateCurve();
            end.Translate(along);
            wires.Add(start);
            wires.Add(end);
            for (var quarter = 0; quarter < 4; quarter++)
            {
                var p = RhinoConvert.ToRhino(contour.PointAt(quarter * Math.PI / 2));
                wires.Add(new LineCurve(p, p + along));
            }
        }
        return [.. wires];
    }

    private static string Describe(TubeContour contour) => contour switch
    {
        CircleContour c => $"circle D{2 * c.Circle.Radius:0.###}",
        EllipseContour e => $"ellipse {2 * e.Ellipse.A:0.###}×{2 * e.Ellipse.B:0.###}",
        OffsetContour o => $"offset {o.Distance:0.###} of the outer contour",
        _ => "contour",
    };
}
