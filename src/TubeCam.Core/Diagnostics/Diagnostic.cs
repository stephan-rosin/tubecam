using TubeCam.Core.Geometry;

namespace TubeCam.Core.Diagnostics;

public enum Severity
{
    Warning,
    Error,
}

/// <summary>
/// A problem reported by a core module. Errors block the result; warnings accompany it.
/// The message names the reason and the place (face index, Corner, Layer, plane index).
/// </summary>
public sealed record Diagnostic(Severity Severity, string Message, Point? Location = null)
{
    public static Diagnostic Error(string message, Point? location = null) =>
        new(Severity.Error, message, location);

    public static Diagnostic Warning(string message, Point? location = null) =>
        new(Severity.Warning, message, location);
}
