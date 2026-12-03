using Rhino.Testing.Fixtures;
using TubeCam.Core.Simulation;
using TubeCam.Core.Strategies;
using TubeCam.Core.Toolpaths;
using static TubeCam.Rhino.Tests.TubeBreps;
using CoreMesh = TubeCam.Core.Geometry.TriangleMesh;
using CoreBox = TubeCam.Core.Geometry.BoundingBox;
using CorePoint = TubeCam.Core.Geometry.Point;

namespace TubeCam.Rhino.Tests;

[RhinoTestFixture]
public class StockSimulationTests
{
    [Test]
    public void A_triangle_mesh_converts_to_a_valid_Rhino_mesh_with_the_same_vertices_faces_and_orientation()
    {
        var core = new CoreMesh(
            [new CorePoint(0, 0, 0), new CorePoint(10, 0, 0), new CorePoint(0, 10, 0), new CorePoint(0, 0, 10)],
            [(0, 2, 1), (0, 1, 3), (0, 3, 2), (1, 2, 3)]);

        var mesh = RhinoMeshConvert.ToRhino(core);

        Assert.Multiple(() =>
        {
            Assert.That(mesh.IsValid, Is.True);
            Assert.That(mesh.Vertices, Has.Count.EqualTo(4));
            Assert.That(mesh.Faces, Has.Count.EqualTo(4));
            Assert.That(mesh.IsClosed, Is.True);
            Assert.That(mesh.Volume(), Is.EqualTo(1000.0 / 6).Within(1e-6), "outward faces give a positive volume");
            Assert.That(mesh.Normals, Has.Count.EqualTo(4));
        });
    }

    [Test]
    public void A_Swarf_Contour_on_a_detected_slot_simulates_to_a_stock_mesh_and_the_rest_of_the_Tube()
    {
        var tube = TubeDetection.Detect(CutBreps.Tube(), Tol).Value;
        var part = PartBuilder.Build(tube, [CutBreps.Slot()], Tol).Value.Part;
        var cut = CutDetection.Detect(tube, [CutBreps.Slot()], Tol).Value.Single().WithPart(part);
        var settings = new OperationSettings
        {
            Tool = Tool.Create(6, 20).Value,
            SpindleSpeed = 18000,
            FeedRate = 1200,
            RobotPosition = new CorePoint(0, 1500, 600),
        };
        var toolpath = new SwarfContour { MaxDepthStep = 2 }.Plan(cut, settings).Value;

        var simulation = StockSimulation.Create([toolpath]).Value;
        var stock = RhinoMeshConvert.ToRhino(simulation.MeshAt(1));
        var rest = RhinoMeshConvert.ToRhino(simulation.RestOfTube);

        Assert.Multiple(() =>
        {
            Assert.That(stock.IsValid, Is.True);
            Assert.That(rest.IsValid, Is.True);
            Assert.That(stock.Faces.Count, Is.GreaterThan(10_000));
            Assert.That(rest.Faces.Count, Is.GreaterThan(1000));
            // Rhino's own measure: the stock lies in the Tube's bounding box, near the slot on the +Y side.
            var box = stock.GetBoundingBox(true);
            Assert.That(box.Min.Y, Is.GreaterThan(0));
            Assert.That(box.Max.Y, Is.LessThan(25.5));
        });
    }

    [Test]
    public void A_stock_cut_exactly_on_lattice_planes_converts_to_a_valid_Rhino_mesh()
    {
        var tube = TubeDetection.Detect(CutBreps.Tube(), Tol).Value;
        var frame = tube.Frame;
        var domain = new CoreBox(new CorePoint(100, 15, -8), new CorePoint(130, 27, 8));
        var stock = TriDexelStock.Create(tube, domain, 0.25);
        // Tool floor on a lattice plane and flanks touching lattice points: crossings land on cell faces, as when a
        // box Cut Body's faces fall on the lattice in Grasshopper.
        for (var z = -6.0; z <= 6.0; z += 0.25)
            stock.Subtract(new ToolStamp(frame.PointAt(115, 22, z), frame.YAxis, 2, 20));

        var mesh = RhinoMeshConvert.ToRhino(stock.Mesh());

        Assert.That(mesh.IsValidWithLog(out var log), Is.True, log);
    }
}
