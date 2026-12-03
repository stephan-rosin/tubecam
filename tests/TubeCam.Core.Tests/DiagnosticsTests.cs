using TubeCam.Core.Diagnostics;
using TubeCam.Core.Geometry;

namespace TubeCam.Core.Tests;

public class DiagnosticsTests
{
    [Test]
    public void Core_assembly_references_no_Rhino_assembly()
    {
        var references = typeof(Diagnostic).Assembly.GetReferencedAssemblies().Select(a => a.Name);

        Assert.That(references, Has.None.StartsWith("RhinoCommon")
            .And.None.StartsWith("Grasshopper")
            .And.None.StartsWith("Rhino."));
    }

    [Test]
    public void Error_and_warning_carry_severity_message_and_optional_location()
    {
        var error = Diagnostic.Error("Face 3 is doubly curved.", new Point(1, 2, 3));
        var warning = Diagnostic.Warning("Gouge at plane 12.");

        Assert.Multiple(() =>
        {
            Assert.That(error.Severity, Is.EqualTo(Severity.Error));
            Assert.That(error.Message, Is.EqualTo("Face 3 is doubly curved."));
            Assert.That(error.Location, Is.EqualTo(new Point(1, 2, 3)));
            Assert.That(warning.Severity, Is.EqualTo(Severity.Warning));
            Assert.That(warning.Location, Is.Null);
        });
    }

    [Test]
    public void Result_with_an_error_has_no_value()
    {
        var result = Result<int>.Failure(Diagnostic.Error("broken"));

        Assert.Multiple(() =>
        {
            Assert.That(result.HasErrors, Is.True);
            Assert.That(result.HasValue, Is.False);
            Assert.That(() => result.Value, Throws.InvalidOperationException);
        });
    }

    [Test]
    public void Result_with_warnings_keeps_its_value()
    {
        var result = Result<int>.Success(42, Diagnostic.Warning("close to the limit"));

        Assert.Multiple(() =>
        {
            Assert.That(result.HasErrors, Is.False);
            Assert.That(result.Value, Is.EqualTo(42));
            Assert.That(result.Diagnostics.Single().Severity, Is.EqualTo(Severity.Warning));
        });
    }

    [Test]
    public void Success_rejects_error_diagnostics()
    {
        Assert.That(() => Result<int>.Success(1, Diagnostic.Error("broken")), Throws.ArgumentException);
    }

    [TestCase("Inches")]
    [TestCase("Meters")]
    public void Document_not_in_millimetres_is_an_error_naming_the_unit(string unit)
    {
        var diagnostic = Units.NotMillimetres(unit);

        Assert.Multiple(() =>
        {
            Assert.That(diagnostic.Severity, Is.EqualTo(Severity.Error));
            Assert.That(diagnostic.Message, Does.Contain(unit).And.Contain("millimetres"));
        });
    }
}
