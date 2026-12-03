using System.Drawing;
using Grasshopper.Kernel;
using Grasshopper.Kernel.Types;
using Rhino.Display;
using Rhino.Geometry;
using TubeCam.Core.Toolpaths;
using TubeCam.Rhino;

namespace TubeCam.Gh;

/// <summary>
/// A <see cref="Toolpath"/> in Grasshopper, previewed as the tip path and, at every Toolpath Plane, the tool axis
/// back towards the spindle and a short red X axis showing the Roll. At a plane with a Gouge the tool axis is drawn
/// thick and red, with a red point where the tool enters the Part deepest.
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
        : $"Toolpath ({Value.Entries.Count} planes, D{Value.Tool.Diameter:0.###} tool, {Value.SpindleSpeed:0} rpm" +
          (Value.Gouges.Count > 0 ? $", {Value.Gouges.Count} Gouges)" : ")");

    public BoundingBox ClippingBox => Previewed()?.Box ?? BoundingBox.Empty;

    public void DrawViewportWires(GH_PreviewWireArgs args)
    {
        if (Previewed() is not { } preview) return;
        args.Pipeline.DrawPolyline(preview.Path, args.Color, args.Thickness);
        args.Pipeline.DrawLines(preview.Axes, args.Color, 1);
        args.Pipeline.DrawLines(preview.Rolls, Color.RoyalBlue, 1);
        if (preview.GougeAxes.Length == 0) return;
        args.Pipeline.DrawLines(preview.GougeAxes, Color.Red, 3);
        args.Pipeline.DrawPoints(preview.GougePoints, PointStyle.RoundSimple, 5, Color.Red);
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
            GougeAxes = toolpath.Gouges.Select(g => Axes[g.PlaneIndex]).ToArray();
            GougePoints = toolpath.Gouges.Select(g => RhinoConvert.ToRhino(g.Location)).ToArray();
            Box = new BoundingBox(Axes.SelectMany(l => new[] { l.From, l.To }).Concat(Rolls.Select(l => l.To)).Concat(GougePoints));
        }

        public Polyline Path { get; }
        public Line[] Axes { get; }
        public Line[] Rolls { get; }
        public Line[] GougeAxes { get; }
        public Point3d[] GougePoints { get; }
        public BoundingBox Box { get; }
    }
}
