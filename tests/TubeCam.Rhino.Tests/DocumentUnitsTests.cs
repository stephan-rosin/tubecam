using Rhino;
using Rhino.Testing.Fixtures;
using TubeCam.Core.Diagnostics;

namespace TubeCam.Rhino.Tests;

[RhinoTestFixture]
public class DocumentUnitsTests
{
    [Test]
    public void Millimetre_document_passes()
    {
        using var doc = RhinoDoc.CreateHeadless(null);
        doc.ModelUnitSystem = UnitSystem.Millimeters;

        Assert.That(DocumentUnits.Check(doc), Is.Null);
    }

    [TestCase(UnitSystem.Inches, "Inches")]
    [TestCase(UnitSystem.Meters, "Meters")]
    public void Document_in_other_units_is_an_error_naming_the_unit(UnitSystem units, string name)
    {
        using var doc = RhinoDoc.CreateHeadless(null);
        doc.ModelUnitSystem = units;

        var diagnostic = DocumentUnits.Check(doc);

        Assert.That(diagnostic, Is.Not.Null);
        Assert.Multiple(() =>
        {
            Assert.That(diagnostic!.Severity, Is.EqualTo(Severity.Error));
            Assert.That(diagnostic.Message, Does.Contain(name));
        });
    }
}
