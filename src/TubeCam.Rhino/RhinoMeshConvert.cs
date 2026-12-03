using Rhino.Geometry;
using CoreMesh = TubeCam.Core.Geometry.TriangleMesh;

namespace TubeCam.Rhino;

/// <summary>Converts core triangle meshes to Rhino meshes.</summary>
public static class RhinoMeshConvert
{
    /// <summary>A Rhino mesh with the same vertices and faces, in the same orientation, with vertex normals.</summary>
    public static Mesh ToRhino(CoreMesh mesh)
    {
        var result = new Mesh();
        result.Vertices.Capacity = mesh.Vertices.Count;
        result.Vertices.AddVertices(mesh.Vertices.Select(p => new Point3d(p.X, p.Y, p.Z)));
        result.Faces.Capacity = mesh.TriangleCount;
        result.Faces.AddFaces(mesh.Faces.Select(f => new MeshFace(f.A, f.B, f.C)));
        result.Normals.ComputeNormals();
        return result;
    }
}
