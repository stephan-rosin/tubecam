using Rhino.Geometry;
using TubeCam.Core.Diagnostics;
using TubeCam.Core.Parts;
using TubeCam.Core.Tubes;
using CorePoint = TubeCam.Core.Geometry.Point;
using TriangleMesh = TubeCam.Core.Geometry.TriangleMesh;

namespace TubeCam.Rhino;

/// <summary>The Part and, when the Brep boolean succeeded, its Rhino mesh for display.</summary>
public sealed record PartBuild(Part Part, Mesh? Mesh, bool IsComposed);

/// <summary>Builds the Part once per Cut component: the Tube minus all Cut Bodies.</summary>
public static class PartBuilder
{
    /// <summary>Largest distance (mm) between the Part mesh and the exact surfaces.</summary>
    public const double ChordTolerance = Part.ChordTolerance;

    /// <summary>
    /// The Brep boolean of the analytic Tube minus the Cut Bodies, meshed at <see cref="ChordTolerance"/>; if the
    /// boolean or the meshing fails, the Part is composed in the core with a warning.
    /// </summary>
    public static Result<PartBuild> Build(Tube tube, IReadOnlyList<Brep> cutBodies, double tolerance)
    {
        var tubeBrep = TubeBrep(tube, tolerance);
        var difference = cutBodies.Count == 0
            ? [tubeBrep]
            : Brep.CreateBooleanDifference([tubeBrep], cutBodies, tolerance);
        if (difference is { Length: 1 } && difference[0].IsSolid && ClosedMesh(difference[0]) is { } mesh)
            return Result<PartBuild>.Success(new PartBuild(Part.FromMesh(ToCore(mesh)), mesh, false));

        return Result<PartBuild>.Success(Compose(tube, cutBodies), PartErrors.Composed);
    }

    /// <summary>The fallback: the Part composed in the core from the analytic Tube and the Cut Body meshes.</summary>
    public static PartBuild Compose(Tube tube, IReadOnlyList<Brep> cutBodies)
    {
        var bodies = cutBodies.Select(b => ClosedMesh(b) ?? throw new ArgumentException("A Cut Body cannot be meshed.", nameof(cutBodies)));
        return new PartBuild(Part.Compose(tube, bodies.Select(ToCore).ToList()), null, true);
    }

    /// <summary>The Tube as a closed Brep: the end-face annulus extruded along the axis.</summary>
    public static Brep TubeBrep(Tube tube, double tolerance)
    {
        var annulus = Brep.CreatePlanarBreps([RhinoConvert.ToCurve(tube.Outer), RhinoConvert.ToCurve(tube.Inner)], tolerance)
            .Single();
        var axis = new LineCurve(RhinoConvert.ToRhino(tube.Axis.From), RhinoConvert.ToRhino(tube.Axis.To));
        var brep = annulus.Faces[0].CreateExtrusion(axis, true);
        // The extrusion faces inward when the annulus normal points against the axis; booleans need outward.
        if (brep.SolidOrientation == BrepSolidOrientation.Inward) brep.Flip();
        return brep;
    }

    public static TriangleMesh ToCore(Mesh mesh) => new(
        mesh.Vertices.Select(v => new CorePoint(v.X, v.Y, v.Z)),
        mesh.Faces.SelectMany(f => f.IsQuad
            ? new[] { (f.A, f.B, f.C), (f.A, f.C, f.D) }
            : new[] { (f.A, f.B, f.C) }));

    /// <summary>One closed mesh of the Brep within <see cref="ChordTolerance"/>, or null.</summary>
    private static Mesh? ClosedMesh(Brep brep)
    {
        var parameters = new MeshingParameters
        {
            Tolerance = ChordTolerance,
            RelativeTolerance = 0,
            JaggedSeams = false,
            ClosedObjectPostProcess = true,
            SimplePlanes = true,
        };
        var pieces = Mesh.CreateFromBrep(brep, parameters);
        if (pieces is null || pieces.Length == 0) return null;
        var mesh = new Mesh();
        mesh.Append(pieces);
        mesh.Weld(Math.PI);
        mesh.Faces.ConvertQuadsToTriangles();
        mesh.Compact();
        return mesh.IsClosed ? mesh : null;
    }
}
