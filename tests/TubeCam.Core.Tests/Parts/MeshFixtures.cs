using TubeCam.Core.Geometry;

namespace TubeCam.Core.Tests.Parts;

/// <summary>Closed triangle meshes for Part tests.</summary>
public static class MeshFixtures
{
    /// <summary>An axis-aligned box, two triangles per side, normals outward.</summary>
    public static TriangleMesh Box(Point min, Point max)
    {
        var v = new List<Point>();
        for (var i = 0; i < 8; i++)
            v.Add(new Point((i & 1) == 0 ? min.X : max.X, (i & 2) == 0 ? min.Y : max.Y, (i & 4) == 0 ? min.Z : max.Z));
        (int, int, int)[] faces =
        [
            (0, 2, 3), (0, 3, 1), // z min
            (4, 5, 7), (4, 7, 6), // z max
            (0, 1, 5), (0, 5, 4), // y min
            (2, 6, 7), (2, 7, 3), // y max
            (0, 4, 6), (0, 6, 2), // x min
            (1, 3, 7), (1, 7, 5), // x max
        ];
        return new TriangleMesh(v, faces);
    }

    public static TriangleMesh Box(double x0, double x1, double y0, double y1, double z0, double z1) =>
        Box(new Point(x0, y0, z0), new Point(x1, y1, z1));

    /// <summary>
    /// A closed prism between two loops with the same number of points (no repeated end point), each a convex
    /// polygon; side quads join point k of both loops.
    /// </summary>
    public static TriangleMesh Prism(IReadOnlyList<Point> bottom, IReadOnlyList<Point> top)
    {
        var n = bottom.Count;
        var vertices = bottom.Concat(top).ToList();
        var faces = new List<(int, int, int)>();
        for (var k = 0; k < n; k++)
        {
            var next = (k + 1) % n;
            faces.Add((k, next, n + next));
            faces.Add((k, n + next, n + k));
        }
        for (var k = 1; k < n - 1; k++)
        {
            faces.Add((0, k + 1, k));
            faces.Add((n, n + k, n + k + 1));
        }
        return new TriangleMesh(vertices, faces);
    }

    /// <summary>
    /// A closed mesh through loops with the same number of points (no repeated end point), stacked from the first
    /// to the last; the first and last loop are convex caps. Side quads join point k of neighbouring loops.
    /// </summary>
    public static TriangleMesh Loft(params IReadOnlyList<Point>[] loops)
    {
        var n = loops[0].Count;
        var vertices = loops.SelectMany(l => l).ToList();
        var faces = new List<(int, int, int)>();
        for (var level = 0; level + 1 < loops.Length; level++)
        {
            var (b, t) = (level * n, (level + 1) * n);
            for (var k = 0; k < n; k++)
            {
                var next = (k + 1) % n;
                faces.Add((b + k, b + next, t + next));
                faces.Add((b + k, t + next, t + k));
            }
        }
        var top = (loops.Length - 1) * n;
        for (var k = 1; k < n - 1; k++)
        {
            faces.Add((0, k + 1, k));
            faces.Add((top, top + k, top + k + 1));
        }
        return new TriangleMesh(vertices, faces);
    }
}
