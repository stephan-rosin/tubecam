using TubeCam.Core.Diagnostics;
using TubeCam.Core.Toolpaths;

namespace TubeCam.Core.Tests.Toolpaths;

public class ToolTests
{
    [Test]
    public void Stick_out_defaults_to_the_flute_length()
    {
        var tool = Tool.Create(6, 20).Value;

        Assert.Multiple(() =>
        {
            Assert.That(tool.Diameter, Is.EqualTo(6));
            Assert.That(tool.Radius, Is.EqualTo(3));
            Assert.That(tool.FluteLength, Is.EqualTo(20));
            Assert.That(tool.StickOut, Is.EqualTo(20));
        });
    }

    [Test]
    public void A_given_stick_out_is_kept()
    {
        Assert.That(Tool.Create(6, 20, 35).Value.StickOut, Is.EqualTo(35));
    }

    [TestCase(0, 20, null, "Diameter")]
    [TestCase(-1, 20, null, "Diameter")]
    [TestCase(6, 0, null, "Flute Length")]
    [TestCase(6, 20, 0.0, "Stick-out")]
    public void Non_positive_dimensions_are_refused_naming_the_input(double diameter, double flute, double? stickOut, string input)
    {
        var result = Tool.Create(diameter, flute, stickOut);

        Assert.Multiple(() =>
        {
            Assert.That(result.HasValue, Is.False);
            Assert.That(result.Diagnostics.Single().Severity, Is.EqualTo(Severity.Error));
            Assert.That(result.Diagnostics.Single().Message, Does.Contain(input));
        });
    }
}
