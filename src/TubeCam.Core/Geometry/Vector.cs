namespace TubeCam.Core.Geometry;

public readonly record struct Vector(double X, double Y, double Z)
{
    public static Vector Zero => new(0, 0, 0);
    public static Vector XAxis => new(1, 0, 0);
    public static Vector YAxis => new(0, 1, 0);
    public static Vector ZAxis => new(0, 0, 1);

    public double SquaredLength => X * X + Y * Y + Z * Z;

    public double Length => Math.Sqrt(SquaredLength);

    public static Vector operator +(Vector a, Vector b) => new(a.X + b.X, a.Y + b.Y, a.Z + b.Z);
    public static Vector operator -(Vector a, Vector b) => new(a.X - b.X, a.Y - b.Y, a.Z - b.Z);
    public static Vector operator -(Vector a) => new(-a.X, -a.Y, -a.Z);
    public static Vector operator *(Vector a, double s) => new(a.X * s, a.Y * s, a.Z * s);
    public static Vector operator *(double s, Vector a) => a * s;
    public static Vector operator /(Vector a, double s) => new(a.X / s, a.Y / s, a.Z / s);

    public double Dot(Vector other) => X * other.X + Y * other.Y + Z * other.Z;

    public Vector Cross(Vector o) => new(Y * o.Z - Z * o.Y, Z * o.X - X * o.Z, X * o.Y - Y * o.X);

    public Vector Unitize()
    {
        var length = Length;
        if (length < Tolerance.Zero)
            throw new InvalidOperationException("Cannot unitize a zero-length vector.");
        return this / length;
    }

    /// <summary>Angle in radians, in [0, π].</summary>
    public double AngleTo(Vector other) =>
        // atan2 stays accurate for nearly parallel vectors where acos loses precision.
        Math.Atan2(Cross(other).Length, Dot(other));

    /// <summary>Right-handed rotation by <paramref name="angle"/> radians about <paramref name="axis"/>.</summary>
    public Vector Rotate(double angle, Vector axis)
    {
        var k = axis.Unitize();
        var cos = Math.Cos(angle);
        var sin = Math.Sin(angle);
        return this * cos + k.Cross(this) * sin + k * (k.Dot(this) * (1 - cos));
    }

    /// <summary>Some unit vector at right angles to this one.</summary>
    public Vector Perpendicular()
    {
        // Crossing with the axis of the smallest component keeps the result well conditioned.
        var (ax, ay, az) = (Math.Abs(X), Math.Abs(Y), Math.Abs(Z));
        var helper = ax <= ay && ax <= az ? XAxis : ay <= az ? YAxis : ZAxis;
        return Cross(helper).Unitize();
    }

    /// <summary>The component of this vector at right angles to <paramref name="normal"/>.</summary>
    public Vector ProjectPerpendicularTo(Vector normal)
    {
        var n = normal.Unitize();
        return this - n * Dot(n);
    }

    public bool IsEqualTo(Vector other, double tolerance) => (this - other).Length <= tolerance;
}
