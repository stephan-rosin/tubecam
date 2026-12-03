using TubeCam.Core.Geometry;
using TubeCam.Core.Toolpaths;

namespace TubeCam.Core.Tests.Toolpaths;

public class PlaneBuilderTests
{
    private const double Tol = 1e-9;
    private static readonly Point Robot = new(0, -2000, 500);

    private static double Degrees(double radians) => radians * 180 / Math.PI;

    private static double Radians(double degrees) => degrees * Math.PI / 180;

    /// <summary>The roll change from <paramref name="before"/> to <paramref name="after"/>, about the latter's Z.</summary>
    private static double RollChange(Plane before, Plane after) =>
        before.XAxis.ProjectPerpendicularTo(after.ZAxis).AngleTo(after.XAxis);

    private static IReadOnlyList<ToolPose> Sweep(int count)
    {
        // Tool axes leaning around the top of a Tube along world X, as a Swarf Contour around a window would give.
        return Enumerable.Range(0, count).Select(i =>
        {
            var a = 2 * Math.PI * i / count;
            var tip = new Point(250 + 10 * Math.Cos(a), 10 * Math.Sin(a), 20);
            return new ToolPose(tip, new Vector(0.2 * Math.Cos(a), 0.2 * Math.Sin(a), -1).Unitize());
        }).ToList();
    }

    [Test]
    public void Origin_is_the_tip_Z_the_tool_axis_and_X_faces_the_robot()
    {
        var poses = Sweep(36);

        var planes = new PlaneBuilder(Robot, 0).Build(poses);

        Assert.Multiple(() =>
        {
            Assert.That(planes, Has.Count.EqualTo(poses.Count));
            for (var i = 0; i < poses.Count; i++)
            {
                var toRobot = (Robot - poses[i].Tip).ProjectPerpendicularTo(poses[i].Axis).Unitize();
                Assert.That(planes[i].Origin.IsEqualTo(poses[i].Tip, Tol), Is.True, $"plane {i}");
                Assert.That(planes[i].ZAxis.IsEqualTo(poses[i].Axis, Tol), Is.True, $"plane {i}");
                Assert.That(planes[i].XAxis.IsEqualTo(toRobot, 1e-9), Is.True, $"plane {i}");
            }
        });
    }

    [Test]
    public void Roll_Offset_turns_X_right_handed_about_Z()
    {
        var poses = Sweep(12);

        var planes = new PlaneBuilder(Robot, Radians(30)).Build(poses);

        Assert.Multiple(() =>
        {
            for (var i = 0; i < poses.Count; i++)
            {
                var toRobot = (Robot - poses[i].Tip).ProjectPerpendicularTo(poses[i].Axis).Unitize();
                Assert.That(Degrees(toRobot.AngleTo(planes[i].XAxis)), Is.EqualTo(30).Within(1e-9), $"plane {i}");
                Assert.That(toRobot.Cross(planes[i].XAxis).Dot(planes[i].ZAxis), Is.GreaterThan(0), $"plane {i}");
            }
        });
    }

    [Test]
    public void A_tool_axis_pointing_at_the_robot_keeps_the_previous_X()
    {
        var tip = new Point(0, 0, 0);
        var robot = new Point(0, 0, 1000);
        ToolPose[] poses =
        [
            new(tip, new Vector(0.5, 0, -1).Unitize()),
            new(tip, -Vector.ZAxis),
            new(tip, new Vector(0.01, 0.01, -1).Unitize()),
        ];

        var planes = new PlaneBuilder(robot, 0).Build(poses);

        Assert.Multiple(() =>
        {
            Assert.That(planes[0].XAxis.IsEqualTo(new Vector(1, 0, 0.5).Unitize(), 1e-9), Is.True);
            Assert.That(planes[1].XAxis.IsEqualTo(Vector.XAxis, 1e-9), Is.True);
            var kept = planes[1].XAxis.ProjectPerpendicularTo(planes[2].ZAxis).Unitize();
            Assert.That(planes[2].XAxis.IsEqualTo(kept, 1e-9), Is.True);
        });
    }

    [Test]
    public void Leading_planes_without_a_usable_robot_direction_take_the_first_usable_X()
    {
        var tip = new Point(0, 0, 0);
        var robot = new Point(0, 0, 1000);
        ToolPose[] poses = [new(tip, -Vector.ZAxis), new(tip, new Vector(0, 0.5, -1).Unitize())];

        var planes = new PlaneBuilder(robot, 0).Build(poses);

        Assert.That(planes[0].XAxis.IsEqualTo(Vector.YAxis, 1e-9), Is.True);
    }

    [Test]
    public void Roll_never_jumps_more_than_the_threshold_between_neighbours()
    {
        var poses = Enumerable.Range(0, 40)
            .Select(i => new ToolPose(new Point(i, 0, 0), -Vector.ZAxis))
            .ToList();
        var robot = new Point(0, 2000, 0);

        // The previous Toolpath left X a quarter turn away from the robot direction.
        var planes = new PlaneBuilder(robot, 0).Build(poses, previousX: Vector.XAxis);

        Assert.Multiple(() =>
        {
            Assert.That(Degrees(Vector.XAxis.AngleTo(planes[0].XAxis)), Is.LessThanOrEqualTo(Degrees(PlaneBuilder.MaxRollStep) + 1e-9));
            for (var i = 1; i < planes.Count; i++)
                Assert.That(Degrees(RollChange(planes[i - 1], planes[i])),
                    Is.LessThanOrEqualTo(Degrees(PlaneBuilder.MaxRollStep) + 1e-9), $"plane {i}");
            var target = (robot - poses[^1].Tip).ProjectPerpendicularTo(Vector.ZAxis).Unitize();
            Assert.That(planes[^1].XAxis.IsEqualTo(target, 1e-9), Is.True, "X catches up with the robot direction");
        });
    }

    [Test]
    public void Neighbouring_planes_of_a_smooth_sweep_stay_within_the_threshold()
    {
        var planes = new PlaneBuilder(Robot, Radians(-45)).Build(Sweep(360));

        Assert.That(
            Enumerable.Range(1, planes.Count - 1).Max(i => RollChange(planes[i - 1], planes[i])),
            Is.LessThanOrEqualTo(PlaneBuilder.MaxRollStep));
    }
}
