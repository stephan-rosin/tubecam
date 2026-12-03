using System.Drawing;
using System.Globalization;
using Grasshopper.Kernel;
using Grasshopper.Kernel.Types;
using Rhino.Display;
using Rhino.Geometry;
using TubeCam.Core.Toolpaths;
using TubeCam.Rhino;

namespace TubeCam.Gh;

/// <summary>A <see cref="Gouge"/> in Grasshopper, previewed as a red point; casts to a point.</summary>
public sealed class GougeGoo : GH_Goo<Gouge>, IGH_PreviewData
{
    public GougeGoo()
    {
    }

    public GougeGoo(Gouge gouge)
        : base(gouge)
    {
    }

    public override bool IsValid => Value is not null;

    public override string TypeName => "Gouge";

    public override string TypeDescription => "A place where the tool enters the Part deeper than the Gouge Tolerance";

    public override IGH_Goo Duplicate() => new GougeGoo(Value);

    public override string ToString() => Value is null
        ? "Null Gouge"
        : string.Create(CultureInfo.InvariantCulture,
            $"Gouge at plane {Value.PlaneIndex}: {Value.Penetration:0.###} mm into the Part");

    public override bool CastTo<TQ>(ref TQ target)
    {
        if (Value is not null && typeof(TQ).IsAssignableFrom(typeof(GH_Point)))
        {
            target = (TQ)(object)new GH_Point(RhinoConvert.ToRhino(Value.Location));
            return true;
        }
        return false;
    }

    public BoundingBox ClippingBox => Value is null
        ? BoundingBox.Empty
        : new BoundingBox([RhinoConvert.ToRhino(Value.Location)]);

    public void DrawViewportWires(GH_PreviewWireArgs args)
    {
        if (Value is null) return;
        args.Pipeline.DrawPoint(RhinoConvert.ToRhino(Value.Location), PointStyle.RoundSimple, 5, Color.Red);
    }

    public void DrawViewportMeshes(GH_PreviewMeshArgs args)
    {
    }
}
