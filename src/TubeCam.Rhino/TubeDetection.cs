using Rhino.Geometry;
using Rhino.Geometry.Intersect;
using TubeCam.Core.Diagnostics;
using TubeCam.Core.Tubes;
using CoreLine = TubeCam.Core.Geometry.Line;
using CorePoint = TubeCam.Core.Geometry.Point;

namespace TubeCam.Rhino;

/// <summary>Recognises a Tube in a closed polysurface.</summary>
public static class TubeDetection
{
    private const int SamplesPerFaceDirection = 8;
    private const int SectionSamples = 256;

    // Normals of an exact prism are at right angles to the axis to machine precision; this leaves room for
    // fitted NURBS surfaces while still catching a bend or taper of a few hundredths of a degree.
    private const double AngleTolerance = 1e-3;

    private static readonly double[] CheckStations = [0.1, 0.9];

    /// <param name="tolerance">The document's absolute tolerance in millimetres.</param>
    /// <param name="flip">Start at the end face farther from the world origin.</param>
    public static Result<Tube> Detect(Brep? brep, double tolerance, bool flip = false)
    {
        if (brep is null || !brep.IsValid || !brep.IsSolid) return Fail(TubeErrors.NotClosedSolid);

        var (genus, shells) = Topology(brep);
        if (genus + shells - 1 > 1) return Fail(TubeErrors.MoreThanOneCavity);
        var hasBore = genus == 1 && shells == 1;

        var curved = brep.Faces.Where(f => !f.IsPlanar(tolerance)).ToList();
        if (curved.Count == 0) return Fail(hasBore ? TubeErrors.OuterContourNotCircleOrEllipse : TubeErrors.NoCavity);

        var normals = curved.SelectMany(SampleNormals).ToList();
        var axis = SmallestPrincipalDirection(normals);
        var lateralDeviation = normals.Max(n => Math.Abs(n * axis));

        var endPlanes = brep.Faces
            .Where(f => f.IsPlanar(tolerance))
            .Select(f => f.TryGetPlane(out var plane, tolerance) ? plane : Plane.Unset)
            .Where(p => p.IsValid && Math.Abs(p.Normal * axis) >= Math.Cos(AngleTolerance))
            .ToList();
        if (lateralDeviation > Math.Sin(AngleTolerance))
            return Fail(endPlanes.Count == 2 ? TubeErrors.VaryingCrossSection : TubeErrors.BentAxis);
        if (endPlanes.Count > 2) return Fail(TubeErrors.VaryingCrossSection);
        if (endPlanes.Count < 2) return Fail(TubeErrors.EndFacesNotPerpendicular);

        var s0 = (Vector3d)endPlanes[0].Origin * axis;
        var s1 = (Vector3d)endPlanes[1].Origin * axis;
        if (Math.Abs(s1 - s0) <= tolerance) return Fail(TubeErrors.EndFacesNotPerpendicular);

        var sMid = (s0 + s1) / 2;
        var middle = Section(brep, axis, sMid, tolerance);
        if (middle is null) return Fail(TubeErrors.VaryingCrossSection);

        if (!hasBore)
            return Fail(middle.Count == 1 && !IsConvex(middle[0].Points, axis, tolerance)
                ? TubeErrors.BoreBreaksThrough
                : TubeErrors.NoCavity);
        if (middle.Count != 2) return Fail(TubeErrors.VaryingCrossSection);

        var sectionPlane = TubeCam.Core.Geometry.Plane.FromNormal(middle[0].Points[0], RhinoConvert.ToCore(axis));
        var outer = ContourFit.FitCircleOrEllipse(middle[0].Points, sectionPlane, tolerance);
        if (outer is null) return Fail(TubeErrors.OuterContourNotCircleOrEllipse);
        var inner = ContourFit.FitInner(middle[1].Points, outer, tolerance);
        if (inner is null) return Fail(TubeErrors.InnerContourNotAllowed);

        foreach (var station in CheckStations)
        {
            var s = s0 + (s1 - s0) * station;
            var other = Section(brep, axis, s, tolerance);
            if (other is null || other.Count != 2) return Fail(TubeErrors.VaryingCrossSection);
            var shift = RhinoConvert.ToCore(axis * (sMid - s));
            if (ContourFit.MaxDeviation(outer, other[0].Points.Select(p => p + shift)) > tolerance
                || ContourFit.MaxDeviation(inner, other[1].Points.Select(p => p + shift)) > tolerance)
                return Fail(TubeErrors.VaryingCrossSection);
        }

        var center = RhinoConvert.ToRhino(outer.Center);
        var centerS = (Vector3d)center * axis;
        var line = new CoreLine(
            RhinoConvert.ToCore(center + axis * (s0 - centerS)),
            RhinoConvert.ToCore(center + axis * (s1 - centerS)));
        return Tube.Create(line, outer, inner, tolerance, flip);
    }

    private static Result<Tube> Fail(Diagnostic error) => Result<Tube>.Failure(error);

    /// <summary>
    /// Genus and number of shells from the Euler–Poincaré formula V − E + 2F − L = 2(S − G).
    /// A Tube has one shell of genus 1; every further through bore adds a genus, every void a shell.
    /// </summary>
    private static (int Genus, int Shells) Topology(Brep brep)
    {
        var shells = CountShells(brep);
        var loops = brep.Faces.Sum(f => f.Loops.Count);
        var euler = brep.Vertices.Count - brep.Edges.Count + 2 * brep.Faces.Count - loops;
        return (shells - euler / 2, shells);
    }

    private static int CountShells(Brep brep)
    {
        var parent = Enumerable.Range(0, brep.Faces.Count).ToArray();
        int Find(int i) => parent[i] == i ? i : parent[i] = Find(parent[i]);
        foreach (var edge in brep.Edges)
        {
            var faces = edge.AdjacentFaces();
            for (var k = 1; k < faces.Length; k++) parent[Find(faces[k])] = Find(faces[0]);
        }
        return Enumerable.Range(0, parent.Length).Select(Find).Distinct().Count();
    }

    private static IEnumerable<Vector3d> SampleNormals(BrepFace face)
    {
        var (u, v) = (face.Domain(0), face.Domain(1));
        for (var i = 0; i < SamplesPerFaceDirection; i++)
            for (var j = 0; j < SamplesPerFaceDirection; j++)
            {
                var pu = u.ParameterAt((i + 0.5) / SamplesPerFaceDirection);
                var pv = v.ParameterAt((j + 0.5) / SamplesPerFaceDirection);
                if (face.IsPointOnFace(pu, pv) == PointFaceRelation.Exterior) continue;
                var n = face.NormalAt(pu, pv);
                if (n.Unitize()) yield return n;
            }
    }

    /// <summary>The direction the normals are least aligned with: the axis of a prism-like surface.</summary>
    private static Vector3d SmallestPrincipalDirection(IReadOnlyList<Vector3d> normals)
    {
        var m = new double[3, 3];
        foreach (var n in normals)
        {
            double[] c = [n.X, n.Y, n.Z];
            for (var i = 0; i < 3; i++)
                for (var j = 0; j < 3; j++) m[i, j] += c[i] * c[j];
        }
        var (values, vectors) = Jacobi(m);
        var k = values[0] <= values[1] && values[0] <= values[2] ? 0 : values[1] <= values[2] ? 1 : 2;
        var axis = new Vector3d(vectors[0, k], vectors[1, k], vectors[2, k]);
        axis.Unitize();
        return axis;
    }

    private static (double[] Values, double[,] Vectors) Jacobi(double[,] input)
    {
        var a = (double[,])input.Clone();
        var v = new double[3, 3] { { 1, 0, 0 }, { 0, 1, 0 }, { 0, 0, 1 } };
        for (var sweep = 0; sweep < 50; sweep++)
        {
            var off = Math.Abs(a[0, 1]) + Math.Abs(a[0, 2]) + Math.Abs(a[1, 2]);
            if (off < 1e-15) break;
            foreach (var (p, q) in new[] { (0, 1), (0, 2), (1, 2) })
            {
                if (Math.Abs(a[p, q]) < 1e-300) continue;
                var theta = (a[q, q] - a[p, p]) / (2 * a[p, q]);
                var t = Math.Sign(theta == 0 ? 1 : theta) / (Math.Abs(theta) + Math.Sqrt(theta * theta + 1));
                var c = 1 / Math.Sqrt(t * t + 1);
                var s = t * c;
                for (var k = 0; k < 3; k++)
                {
                    var akp = a[k, p];
                    var akq = a[k, q];
                    a[k, p] = c * akp - s * akq;
                    a[k, q] = s * akp + c * akq;
                }
                for (var k = 0; k < 3; k++)
                {
                    var apk = a[p, k];
                    var aqk = a[q, k];
                    a[p, k] = c * apk - s * aqk;
                    a[q, k] = s * apk + c * aqk;
                }
                for (var k = 0; k < 3; k++)
                {
                    var vkp = v[k, p];
                    var vkq = v[k, q];
                    v[k, p] = c * vkp - s * vkq;
                    v[k, q] = s * vkp + c * vkq;
                }
            }
        }
        return ([a[0, 0], a[1, 1], a[2, 2]], v);
    }

    private sealed record SectionCurve(IReadOnlyList<CorePoint> Points, double Area);

    /// <summary>The closed section curves at <paramref name="s"/> along the axis, largest area first; null if any is open.</summary>
    private static List<SectionCurve>? Section(Brep brep, Vector3d axis, double s, double tolerance)
    {
        var plane = new Plane(Point3d.Origin + axis * s, axis);
        if (!Intersection.BrepPlane(brep, plane, tolerance / 10, out var curves, out _) || curves.Length == 0)
            return null;
        var joined = Curve.JoinCurves(curves, tolerance);
        if (joined.Any(c => !c.IsClosed)) return null;

        return joined
            .Select(c =>
            {
                var points = c.DivideByCount(SectionSamples, true).Select(t => RhinoConvert.ToCore(c.PointAt(t))).ToList();
                return new SectionCurve(points, Math.Abs(SignedArea(points, axis)));
            })
            .OrderByDescending(c => c.Area)
            .ToList();
    }

    private static double SignedArea(IReadOnlyList<CorePoint> points, Vector3d axis)
    {
        var normal = RhinoConvert.ToCore(axis);
        var sum = 0.0;
        for (var i = 0; i < points.Count; i++)
        {
            var a = points[i] - points[0];
            var b = points[(i + 1) % points.Count] - points[0];
            sum += a.Cross(b).Dot(normal);
        }
        return sum / 2;
    }

    private static bool IsConvex(IReadOnlyList<CorePoint> points, Vector3d axis, double tolerance)
    {
        var normal = RhinoConvert.ToCore(axis);
        var orientation = Math.Sign(SignedArea(points, axis));
        for (var i = 0; i < points.Count; i++)
        {
            var prev = points[(i + points.Count - 1) % points.Count];
            var here = points[i];
            var next = points[(i + 1) % points.Count];
            var chord = next - prev;
            if (chord.Length < tolerance) continue;
            // Height of the middle point over the chord of its neighbours, positive where the outline bulges out.
            var bulge = chord.Cross(here - prev).Dot(normal) / chord.Length * -orientation;
            if (bulge < -tolerance) return false;
        }
        return true;
    }
}
