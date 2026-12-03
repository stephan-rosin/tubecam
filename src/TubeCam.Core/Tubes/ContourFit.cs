using TubeCam.Core.Geometry;

namespace TubeCam.Core.Tubes;

/// <summary>Recognises Tube contours from points sampled on a planar cross-section curve.</summary>
public static class ContourFit
{
    /// <summary>
    /// The circle or ellipse through the points within <paramref name="tolerance"/>, or null when there is none.
    /// </summary>
    /// <param name="plane">The cross-section plane the points lie in.</param>
    public static TubeContour? FitCircleOrEllipse(IReadOnlyList<Point> points, Plane plane, double tolerance)
    {
        if (points.Count < 5) return null;
        var ellipse = FitConic(points, plane);
        if (ellipse is null) return null;
        var contour = TubeContour.FromEllipse(ellipse.Value, tolerance);
        return MaxDeviation(contour, points) <= tolerance ? contour : null;
    }

    /// <summary>
    /// The allowed inner contour through the points within <paramref name="tolerance"/>: a circle, an ellipse or a
    /// constant normal offset of <paramref name="outer"/>, whichever fits best; null when none fits.
    /// </summary>
    public static TubeContour? FitInner(IReadOnlyList<Point> points, TubeContour outer, double tolerance)
    {
        var candidates = new List<TubeContour>();
        if (FitCircleOrEllipse(points, outer.Plane, tolerance) is { } curve) candidates.Add(curve);
        if (outer is EllipseContour && points.Count > 0)
            candidates.Add(outer.Offset(points.Average(outer.SignedDistance)));

        return candidates
            .Select(c => (Contour: c, Deviation: MaxDeviation(c, points)))
            .Where(c => c.Deviation <= tolerance)
            .OrderBy(c => c.Deviation)
            .Select(c => c.Contour)
            .FirstOrDefault();
    }

    /// <summary>Largest in-plane distance of the points from the contour.</summary>
    public static double MaxDeviation(TubeContour contour, IEnumerable<Point> points) =>
        points.Select(p => Math.Abs(contour.SignedDistance(p))).DefaultIfEmpty(0).Max();

    // Least squares conic A x² + B xy + C y² + D x + E y + F = 0 with A + C = 1, which no ellipse violates.
    // Points exactly on an ellipse give that ellipse exactly; the deviation check rejects everything else.
    private static Ellipse? FitConic(IReadOnlyList<Point> points, Plane plane)
    {
        var local = points.Select(p => plane.ToLocal(p)).ToArray();
        var cx = local.Average(p => p.X);
        var cy = local.Average(p => p.Y);
        var scale = Math.Sqrt(local.Average(p => (p.X - cx) * (p.X - cx) + (p.Y - cy) * (p.Y - cy)));
        if (scale < Tolerance.Zero) return null;

        var normal = new double[5, 5];
        var rhs = new double[5];
        foreach (var p in local)
        {
            var x = (p.X - cx) / scale;
            var y = (p.Y - cy) / scale;
            double[] row = [x * x - y * y, x * y, x, y, 1];
            for (var i = 0; i < 5; i++)
            {
                for (var j = 0; j < 5; j++) normal[i, j] += row[i] * row[j];
                rhs[i] -= row[i] * y * y;
            }
        }
        var solution = Solve(normal, rhs);
        if (solution is null) return null;

        var (a, b, d, e, f) = (solution[0], solution[1], solution[2], solution[3], solution[4]);
        var c = 1 - a;
        var discriminant = 4 * a * c - b * b;
        if (discriminant <= 0) return null;

        var x0 = (b * e - 2 * c * d) / discriminant;
        var y0 = (b * d - 2 * a * e) / discriminant;
        var f0 = f + (d * x0 + e * y0) / 2;

        var theta = 0.5 * Math.Atan2(b, a - c);
        var (cos, sin) = (Math.Cos(theta), Math.Sin(theta));
        var lambda1 = a * cos * cos + b * cos * sin + c * sin * sin;
        var lambda2 = a * sin * sin - b * cos * sin + c * cos * cos;
        if (-f0 / lambda1 <= 0 || -f0 / lambda2 <= 0) return null;
        var r1 = Math.Sqrt(-f0 / lambda1) * scale;
        var r2 = Math.Sqrt(-f0 / lambda2) * scale;

        var u = plane.ToWorld(new Vector(cos, sin, 0));
        var v = plane.ToWorld(new Vector(-sin, cos, 0));
        var center = plane.PointAt(cx + x0 * scale, cy + y0 * scale);
        return r1 >= r2
            ? new Ellipse(new Plane(center, u, v), r1, r2)
            : new Ellipse(new Plane(center, v, -u), r2, r1);
    }

    private static double[]? Solve(double[,] m, double[] rhs)
    {
        var n = rhs.Length;
        var a = (double[,])m.Clone();
        var x = (double[])rhs.Clone();
        for (var col = 0; col < n; col++)
        {
            var pivot = col;
            for (var r = col + 1; r < n; r++)
                if (Math.Abs(a[r, col]) > Math.Abs(a[pivot, col])) pivot = r;
            if (Math.Abs(a[pivot, col]) < 1e-14) return null;
            if (pivot != col)
            {
                for (var k = 0; k < n; k++) (a[col, k], a[pivot, k]) = (a[pivot, k], a[col, k]);
                (x[col], x[pivot]) = (x[pivot], x[col]);
            }
            for (var r = col + 1; r < n; r++)
            {
                var factor = a[r, col] / a[col, col];
                for (var k = col; k < n; k++) a[r, k] -= factor * a[col, k];
                x[r] -= factor * x[col];
            }
        }
        for (var r = n - 1; r >= 0; r--)
        {
            var sum = x[r];
            for (var k = r + 1; k < n; k++) sum -= a[r, k] * x[k];
            x[r] = sum / a[r, r];
        }
        return x;
    }
}
