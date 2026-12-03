using System.Drawing;
using Grasshopper.Kernel;
using Grasshopper.Kernel.Types;
using Rhino.Geometry;
using TubeCam.Core.Toolpaths;
using TubeCam.Rhino;

namespace TubeCam.Gh;

/// <summary>
/// A <see cref="Toolpath"/> in Grasshopper, previewed as the tip path and, at every Toolpath Plane, the tool axis
/// back towards the spindle and a short red X axis showing the Roll.
/// </summary>
public sealed class ToolpathGoo : GH_Goo<Toolpath>, IGH_PreviewData
{
    private Preview? _preview;

    public ToolpathGoo()
    {
    }

    public ToolpathGoo(Toolpath toolpath)
        : base(toolpath)
    {
    }

    public override bool IsValid => Value is not null;

    public override string TypeName => "Toolpath";

    public override string TypeDescription => "An ordered sequence of Toolpath Planes";

    public override IGH_Goo Duplicate() => new ToolpathGoo(Value);

    public override string ToString() => Value is null
        ? "Null Toolpath"
        : $"Toolpath ({Value.Entries.Count} planes, D{Value.Tool.Diameter:0.###} tool, {Value.SpindleSpeed:0} rpm)";

    public BoundingBox ClippingBox => Previewed()?.Box ?? BoundingBox.Empty;

    public void DrawViewportWires(GH_PreviewWireArgs args)
    {
        if (Previewed() is not { } preview) return;
        args.Pipeline.DrawPolyline(preview.Path, args.Color, args.Thickness);
        args.Pipeline.DrawLines(preview.Axes, args.Color, 1);
        args.Pipeline.DrawLines(preview.Rolls, Color.Red, 1);
    }

    public void DrawViewportMeshes(GH_PreviewMeshArgs args)
    {
    }

    private Preview? Previewed()
    {
        if (Value is null || Value.Entries.Count == 0) return null;
        return _preview ??= new Preview(Value);
    }

    private sealed class Preview
    {
        public Preview(Toolpath toolpath)
        {
            var planes = toolpath.Entries.Select(e => RhinoConvert.ToRhino(e.Plane)).ToList();
            var axisLength = 2 * toolpath.Tool.Diameter;
            var rollLength = toolpath.Tool.Diameter;
            Path = new Polyline(planes.Select(p => p.Origin));
            Axes = planes.Select(p => new Line(p.Origin, p.Origin - p.ZAxis * axisLength)).ToArray();
            Rolls = planes.Select(p => new Line(p.Origin, p.Origin + p.XAxis * rollLength)).ToArray();
            Box = new BoundingBox(Axes.SelectMany(l => new[] { l.From, l.To }).Concat(Rolls.Select(l => l.To)));
        }

        public Polyline Path { get; }
        public Line[] Axes { get; }
        public Line[] Rolls { get; }
        public BoundingBox Box { get; }
    }
}
