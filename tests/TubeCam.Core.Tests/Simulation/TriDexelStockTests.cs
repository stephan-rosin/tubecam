using TubeCam.Core.Geometry;
using TubeCam.Core.Simulation;
using TubeCam.Core.Tests.Tubes;
using TubeCam.Core.Tubes;
using static TubeCam.Core.Tests.Simulation.StockFixtures;

namespace TubeCam.Core.Tests.Simulation;

public class TriDexelStockTests
{
    private const double Spacing = 0.5;

    // Tube Frame of the circular fixture: origin (100, 0, 0), X world X, Y world Z, Z world −Y. This box spans the
    // top wall around x = 100..120 and reaches 1 mm beyond the start end face.
    private static readonly BoundingBox TopWall = new(new Point(-1, 15, -8), new Point(20, 27, 8));

    private static IEnumerable<Dexel> AllDexels(TriDexelStock stock) =>
        Enum.GetValues<DexelAxis>().SelectMany(stock.Dexels);

    [Test]
    public void An_untouched_stock_holds_the_Tube_wall_along_every_dexel()
    {
        var tube = TubeFixtures.Circular();
        var stock = TriDexelStock.Create(tube, TopWall, Spacing);

        Assert.Multiple(() =>
        {
            foreach (var dexel in AllDexels(stock)) AssertMaterial(dexel, tube.IsInsideWall);
        });
    }

    [Test]
    public void An_untouched_stock_of_an_elliptical_Tube_with_an_offset_bore_holds_its_wall()
    {
        var tube = TubeFixtures.EllipticalWithOffsetBore();
        // Frame Y is the major semi-axis (40), Frame Z the minor one (25); the box spans the wall around +Z.
        var box = new BoundingBox(new Point(30, -12, 18), new Point(42, 12, 27));
        var stock = TriDexelStock.Create(tube, box, Spacing);

        Assert.Multiple(() =>
        {
            foreach (var dexel in AllDexels(stock)) AssertMaterial(dexel, tube.IsInsideWall);
        });
    }

    [Test]
    public void Dexels_run_along_the_Tube_Frame_axes_and_cover_the_domain()
    {
        var tube = TubeFixtures.Circular();
        var stock = TriDexelStock.Create(tube, TopWall, Spacing);
        var frame = tube.Frame;

        Assert.Multiple(() =>
        {
            Assert.That(stock.Dexels(DexelAxis.X).All(d => d.Direction == frame.XAxis));
            Assert.That(stock.Dexels(DexelAxis.Y).All(d => d.Direction == frame.YAxis));
            Assert.That(stock.Dexels(DexelAxis.Z).All(d => d.Direction == frame.ZAxis));
            foreach (var dexel in AllDexels(stock))
            {
                var start = frame.ToLocal(dexel.Origin);
                Assert.That(TopWall.Inflate(Spacing).Contains(start), $"{start}");
            }
            var xs = stock.Dexels(DexelAxis.X).ToList();
            Assert.That(xs.Min(d => frame.ToLocal(d.Origin).Y), Is.EqualTo(TopWall.Min.Y).Within(1e-9));
            Assert.That(xs.Max(d => frame.ToLocal(d.Origin).Y), Is.GreaterThanOrEqualTo(TopWall.Max.Y - 1e-9));
            Assert.That(xs[0].Length, Is.GreaterThanOrEqualTo(TopWall.Max.X - TopWall.Min.X - 1e-9));
        });
    }

    [Test]
    public void A_straight_stamp_removes_exactly_the_tool_cylinder_along_each_dexel()
    {
        var tube = TubeFixtures.Circular();
        var stock = TriDexelStock.Create(tube, TopWall, Spacing);
        // World: tip in the top wall at x = 110, axis straight up, so the tool pokes out of the Tube.
        var stamp = new ToolStamp(new Point(110, 0, 21.3), Vector.ZAxis, 4, 20);

        stock.Subtract(stamp);

        Assert.Multiple(() =>
        {
            foreach (var dexel in AllDexels(stock)) AssertMaterial(dexel, TubeMinus(tube, stamp));
        });
    }

    [Test]
    public void A_tilted_stamp_removes_exactly_the_tool_cylinder_along_each_dexel()
    {
        var tube = TubeFixtures.Circular();
        var stock = TriDexelStock.Create(tube, TopWall, Spacing);
        var axis = new Vector(0.3, 0.45, 1).Unitize();
        var stamp = new ToolStamp(new Point(108, 1, 20.5), axis, 3, 12);
        var second = new ToolStamp(new Point(101.5, -2, 22), new Vector(-0.5, 0.2, 1).Unitize(), 3, 12);

        stock.Subtract(stamp);
        stock.Subtract(second);

        Assert.Multiple(() =>
        {
            foreach (var dexel in AllDexels(stock)) AssertMaterial(dexel, TubeMinus(tube, stamp, second));
        });
    }

    [Test]
    public void A_checkpoint_restores_the_stock_it_was_taken_from()
    {
        var tube = TubeFixtures.Circular();
        var stock = TriDexelStock.Create(tube, TopWall, Spacing);
        var first = new ToolStamp(new Point(110, 0, 21.3), Vector.ZAxis, 4, 20);
        stock.Subtract(first);
        var checkpoint = stock.Checkpoint();

        stock.Subtract(new ToolStamp(new Point(105, 3, 21), new Vector(0.2, 0, 1).Unitize(), 4, 20));
        stock.Restore(checkpoint);

        Assert.Multiple(() =>
        {
            foreach (var dexel in AllDexels(stock)) AssertMaterial(dexel, TubeMinus(tube, first));
        });
    }

    [Test]
    public void The_mesh_of_an_untouched_stock_lies_on_the_Tube_surface_and_faces_out_of_the_material()
    {
        var tube = TubeFixtures.Circular();
        var stock = TriDexelStock.Create(tube, TopWall, Spacing);

        var mesh = stock.Mesh();

        Assert.That(mesh.TriangleCount, Is.GreaterThan(1000));
        Assert.Multiple(() =>
        {
            foreach (var v in mesh.Vertices)
                Assert.That(DistanceToWallSurface(tube, v), Is.LessThan(Spacing), $"{v}");
            for (var f = 0; f < mesh.TriangleCount; f++)
            {
                var triangle = mesh.Triangle(f);
                var center = Point.Interpolate(triangle.A, Point.Interpolate(triangle.B, triangle.C, 0.5), 2.0 / 3);
                var normal = (triangle.B - triangle.A).Cross(triangle.C - triangle.A);
                var outward = OutwardNormal(tube, center);
                Assert.That(normal.Dot(outward), Is.GreaterThan(0), $"triangle {f} at {center}");
            }
        });
    }

    [Test]
    public void The_mesh_after_a_stamp_follows_the_tool_cylinder()
    {
        var tube = TubeFixtures.Circular();
        var stock = TriDexelStock.Create(tube, TopWall, Spacing);
        var stamp = new ToolStamp(new Point(110.13, 0.21, 21.3), Vector.ZAxis, 4, 20);
        stock.Subtract(stamp);

        var mesh = stock.Mesh();

        bool OnCylinderWall(Point p, double within = Spacing / 2) =>
            Math.Abs(new Vector(p.X - 110.13, p.Y - 0.21, 0).Length - 4) < within;
        bool OnCylinderFloor(Point p, double within = Spacing / 2) => Math.Abs(p.Z - 21.3) < within;
        Assert.Multiple(() =>
        {
            Assert.That(mesh.Vertices.Count(p => OnCylinderWall(p) && p.Z > 21.5), Is.GreaterThan(50));
            Assert.That(mesh.Vertices.Count(p => OnCylinderFloor(p) && new Vector(p.X - 110.13, p.Y - 0.21, 0).Length < 3.5),
                Is.GreaterThan(50));
            Assert.That(mesh.Vertices.Where(p => StockFixtures.InCylinder(stamp, p)
                    && !OnCylinderWall(p, Spacing) && !OnCylinderFloor(p, Spacing)), Is.Empty);
        });
    }

    [Test]
    public void A_stock_cut_exactly_on_lattice_planes_meshes_without_degenerate_triangles()
    {
        var tube = TubeFixtures.Circular();
        var stock = TriDexelStock.Create(tube, TopWall, Spacing);
        var frame = tube.Frame;
        // Tool floor on the lattice plane y = 22 and flanks touching the lattice planes x = 8 and x = 12.
        for (var z = -6.0; z <= 6.0; z += 0.25)
        {
            var tip = frame.PointAt(10, 22, z);
            stock.Subtract(new ToolStamp(tip, frame.YAxis, 2, 20));
        }

        var mesh = stock.Mesh();

        var degenerate = Enumerable.Range(0, mesh.TriangleCount).Select(mesh.Triangle).Count(t =>
            Math.Min(Math.Min(t.A.DistanceTo(t.B), t.B.DistanceTo(t.C)), t.C.DistanceTo(t.A)) < 1e-6
            || (t.B - t.A).Cross(t.C - t.A).Length < 1e-9);
        Assert.That(degenerate, Is.Zero);
    }

    /// <summary>Distance to the nearest of outer surface, inner surface and start end face (fixture: circular).</summary>
    private static double DistanceToWallSurface(Tube tube, Point world)
    {
        var local = tube.Frame.ToLocal(world);
        var r = Math.Sqrt(local.Y * local.Y + local.Z * local.Z);
        var toEnd = Math.Abs(local.X) + Math.Max(0, Math.Max(r - 25, 20 - r));
        return Math.Min(Math.Min(Math.Abs(r - 25), Math.Abs(r - 20)), toEnd);
    }

    private static Vector OutwardNormal(Tube tube, Point world)
    {
        var local = tube.Frame.ToLocal(world);
        var r = Math.Sqrt(local.Y * local.Y + local.Z * local.Z);
        var radial = tube.Frame.ToWorld(new Vector(0, local.Y / r, local.Z / r));
        if (Math.Abs(local.X) < Math.Min(Math.Abs(r - 25), Math.Abs(r - 20))) return -tube.Frame.XAxis;
        return Math.Abs(r - 25) < Math.Abs(r - 20) ? radial : -radial;
    }
}
