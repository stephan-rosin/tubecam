using TubeCam.Core.Geometry;

namespace TubeCam.Core.Tests.Geometry;

public class TriangleMeshTests
{
    private const double Tol = 1e-9;

    /// <summary>Closed cube [0,10]³ with outward-facing triangles, two per side.</summary>
    private static TriangleMesh Cube()
    {
        var v = new List<Point>();
        for (var i = 0; i < 8; i++) v.Add(new Point((i & 1) * 10, ((i >> 1) & 1) * 10, ((i >> 2) & 1) * 10));
        int[][] quads =
        [
            [0, 2, 3, 1], // z = 0
            [4, 5, 7, 6], // z = 10
            [0, 1, 5, 4], // y = 0
            [2, 6, 7, 3], // y = 10
            [0, 4, 6, 2], // x = 0
            [1, 3, 7, 5], // x = 10
        ];
        var faces = quads.SelectMany(q => new[] { (q[0], q[1], q[2]), (q[0], q[2], q[3]) });
        return new TriangleMesh(v, faces);
    }

    /// <summary>A wavy height field of 2·n² triangles over [0,100]².</summary>
    private static TriangleMesh Terrain(int n)
    {
        var vertices = new List<Point>();
        for (var j = 0; j <= n; j++)
            for (var i = 0; i <= n; i++)
            {
                double x = 100.0 * i / n, y = 100.0 * j / n;
                vertices.Add(new Point(x, y, 5 * Math.Sin(x / 9) * Math.Cos(y / 13)));
            }
        var faces = new List<(int, int, int)>();
        for (var j = 0; j < n; j++)
            for (var i = 0; i < n; i++)
            {
                var a = j * (n + 1) + i;
                faces.Add((a, a + 1, a + n + 2));
                faces.Add((a, a + n + 2, a + n + 1));
            }
        return new TriangleMesh(vertices, faces);
    }

    [Test]
    public void Mesh_rejects_face_indices_outside_the_vertex_list()
    {
        Assert.That(() => new TriangleMesh([Point.Origin, new Point(1, 0, 0), new Point(0, 1, 0)], [(0, 1, 3)]),
            Throws.TypeOf<ArgumentOutOfRangeException>());
    }

    [Test]
    public void Triangle_normal_follows_vertex_order_and_area()
    {
        var triangle = new Triangle(Point.Origin, new Point(4, 0, 0), new Point(0, 3, 0));

        Assert.Multiple(() =>
        {
            Assert.That(triangle.Normal.IsEqualTo(Vector.ZAxis, Tol), Is.True);
            Assert.That(triangle.Area, Is.EqualTo(6).Within(Tol));
        });
    }

    [TestCase(1, 1, 5, 1, 1, 0)]       // above the interior
    [TestCase(-2, -3, 0, 0, 0, 0)]     // beyond vertex A
    [TestCase(2, -5, 1, 2, 0, 0)]      // beyond edge AB
    [TestCase(10, 10, 0, 3.04, 0.72, 0)] // beyond edge BC
    public void Triangle_closest_point(double px, double py, double pz, double cx, double cy, double cz)
    {
        var triangle = new Triangle(Point.Origin, new Point(4, 0, 0), new Point(0, 3, 0));

        var closest = triangle.ClosestPoint(new Point(px, py, pz));

        Assert.That(closest.IsEqualTo(new Point(cx, cy, cz), Tol), Is.True, closest.ToString());
    }

    [Test]
    public void Mesh_bounding_box()
    {
        var box = Cube().BoundingBox;

        Assert.Multiple(() =>
        {
            Assert.That(box.Min, Is.EqualTo(new Point(0, 0, 0)));
            Assert.That(box.Max, Is.EqualTo(new Point(10, 10, 10)));
        });
    }

    [Test]
    public void Bounding_box_overlap_and_containment()
    {
        var box = new BoundingBox(new Point(0, 0, 0), new Point(2, 2, 2));

        Assert.Multiple(() =>
        {
            Assert.That(box.Contains(new Point(1, 2, 0)), Is.True);
            Assert.That(box.Contains(new Point(1, 2.1, 0)), Is.False);
            Assert.That(box.Intersects(new BoundingBox(new Point(2, 2, 2), new Point(3, 3, 3))), Is.True);
            Assert.That(box.Intersects(new BoundingBox(new Point(2.1, 0, 0), new Point(3, 3, 3))), Is.False);
            Assert.That(box.DistanceTo(new Point(5, 6, 1)), Is.EqualTo(5).Within(Tol));
        });
    }

    [Test]
    public void Tree_closest_point_on_a_cube()
    {
        var hit = Cube().Tree.ClosestPoint(new Point(13, 4, 6));

        Assert.Multiple(() =>
        {
            Assert.That(hit.Point.IsEqualTo(new Point(10, 4, 6), Tol), Is.True);
            Assert.That(hit.Distance, Is.EqualTo(3).Within(Tol));
            Assert.That(Cube().Triangle(hit.TriangleIndex).Normal.IsEqualTo(Vector.XAxis, Tol), Is.True);
        });
    }

    [Test]
    public void Tree_closest_point_matches_brute_force_on_a_large_mesh()
    {
        var mesh = Terrain(60);
        var random = new Random(7);

        for (var k = 0; k < 200; k++)
        {
            var query = new Point(random.NextDouble() * 140 - 20, random.NextDouble() * 140 - 20, random.NextDouble() * 40 - 20);
            var expected = Enumerable.Range(0, mesh.TriangleCount)
                .Min(i => mesh.Triangle(i).ClosestPoint(query).DistanceTo(query));

            Assert.That(mesh.Tree.ClosestPoint(query).Distance, Is.EqualTo(expected).Within(Tol), query.ToString());
        }
    }

    [Test]
    public void Tree_ray_hits_both_cube_walls_in_order()
    {
        var hits = Cube().Tree.Raycast(new Point(-5, 4, 6), Vector.XAxis);

        Assert.Multiple(() =>
        {
            Assert.That(hits.Select(h => h.Distance), Is.EqualTo(new[] { 5.0, 15.0 }).Within(Tol));
            Assert.That(hits[0].Point.IsEqualTo(new Point(0, 4, 6), Tol), Is.True);
        });
    }

    [Test]
    public void Tree_ray_pointing_away_misses()
    {
        Assert.That(Cube().Tree.Raycast(new Point(-5, 4, 6), -Vector.XAxis), Is.Empty);
    }

    [Test]
    public void Tree_box_query_returns_only_triangles_whose_bounds_overlap()
    {
        var mesh = Cube();
        var query = new BoundingBox(new Point(9.5, 1, 1), new Point(11, 9, 9));

        var found = mesh.Tree.TrianglesOverlapping(query);

        Assert.That(found.Select(i => mesh.Triangle(i).Normal).All(n => n.IsEqualTo(Vector.XAxis, Tol)), Is.True);
        Assert.That(found, Has.Count.EqualTo(2));
    }

    [Test]
    public void Tree_box_query_matches_brute_force_on_a_large_mesh()
    {
        var mesh = Terrain(40);
        var query = new BoundingBox(new Point(20, 30, -1), new Point(35, 33, 1));

        var expected = Enumerable.Range(0, mesh.TriangleCount)
            .Where(i => mesh.Triangle(i).BoundingBox.Intersects(query));

        Assert.That(mesh.Tree.TrianglesOverlapping(query), Is.EquivalentTo(expected));
    }
}
