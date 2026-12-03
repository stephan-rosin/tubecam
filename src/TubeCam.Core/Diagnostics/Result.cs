namespace TubeCam.Core.Diagnostics;

/// <summary>
/// The value of a core module together with its diagnostics. A result with an error has no value.
/// </summary>
public sealed class Result<T>
{
    private readonly T? _value;

    private Result(T? value, bool hasValue, IReadOnlyList<Diagnostic> diagnostics)
    {
        _value = value;
        HasValue = hasValue;
        Diagnostics = diagnostics;
    }

    public bool HasValue { get; }

    public IReadOnlyList<Diagnostic> Diagnostics { get; }

    public bool HasErrors => Diagnostics.Any(d => d.Severity == Severity.Error);

    public T Value => HasValue
        ? _value!
        : throw new InvalidOperationException("The result has no value because of errors.");

    public static Result<T> Success(T value, params Diagnostic[] warnings) =>
        Success(value, (IEnumerable<Diagnostic>)warnings);

    public static Result<T> Success(T value, IEnumerable<Diagnostic> warnings)
    {
        var list = warnings.ToArray();
        if (list.Any(d => d.Severity == Severity.Error))
            throw new ArgumentException("A successful result cannot carry errors.", nameof(warnings));
        return new Result<T>(value, true, list);
    }

    public static Result<T> Failure(params Diagnostic[] diagnostics) =>
        Failure((IEnumerable<Diagnostic>)diagnostics);

    public static Result<T> Failure(IEnumerable<Diagnostic> diagnostics)
    {
        var list = diagnostics.ToArray();
        if (!list.Any(d => d.Severity == Severity.Error))
            throw new ArgumentException("A failed result needs at least one error.", nameof(diagnostics));
        return new Result<T>(default, false, list);
    }
}
