using Rhino.Geometry;
using Rhino.Geometry.Intersect;
using TubeCam.Core.Cuts;
using TubeCam.Core.Diagnostics;
using TubeCam.Core.Tubes;
using CorePoint = TubeCam.Core.Geometry.Point;
using CorePolyline = TubeCam.Core.Geometry.Polyline;
using CoreVector = TubeCam.Core.Geometry.Vector;

namespace TubeCam.Rhino;

/// <summary>Finds the Wall Faces of Cut Bodies in a Tube and samples them for the core Cut model.</summary>
public static class CutDetection
{
    // Dense enough that the chord error on a rim of 20 mm radius stays below 0.001 mm.
    private const double SampleSpacing = 0.25;
    private const int MinSamples = 16;
    private const int InsideGrid = 40;
    private const int StraightnessSamples = 5;

    /// <summary>One Cut per Cut Body, in input order, or the errors of every invalid Cut Body.</summary>
    /// <param name="tolerance">The document's absolute tolerance in millimetres.</param>
    public static Result<IReadOnlyList<Cut>> Detect(Tube tube, IReadOnlyList<Brep?> cutBodies, double tolerance)
    {
        var wall = new WallSurfaces(tube);
        var errors = new List<Diagnostic>();
        var cuts = new List<Cut>();
        var materialPoints = new Point3d?[cutBodies.Count];

        for (var i = 0; i < cutBodies.Count; i++)
        {
            var result = DetectOne(tube, wall, cutBodies[i], tolerance, out materialPoints[i]);
            if (result.HasValue) cuts.Add(result.Value);
            errors.AddRange(result.Diagnostics.Where(d => d.Severity == Severity.Error).Select(d => CutErrors.ForCutBody(i, d)));
        }

        for (var i = 0; i < cutBodies.Count; i++)
            for (var j = i + 1; j < cutBodies.Count; j++)
            {
                if (cutBodies[i] is not { IsSolid: true } a || cutBodies[j] is not { IsSolid: true } b) continue;
                if (TouchInWall(tube, a, b, materialPoints[i], materialPoints[j], tolerance, out var where))
                    errors.Add(CutErrors.ForCutBody(i, CutErrors.TouchesOtherCutBody(j, where)));
            }

        return errors.Count > 0 ? Result<IReadOnlyList<Cut>>.Failure(errors) : Result<IReadOnlyList<Cut>>.Success(cuts);
    }

    private static Result<Cut> DetectOne(Tube tube, WallSurfaces wall, Brep? body, double tolerance, out Point3d? materialPoint)
    {
        materialPoint = null;
        if (body is null || !body.IsValid || !body.IsSolid) return Result<Cut>.Failure(CutErrors.NotClosed);

        var wallFaces = new List<BrepFace>();
        foreach (var face in body.Faces)
        {
            if (PointInMaterial(tube, face, tolerance) is not { } inside) continue;
            wallFaces.Add(face);
            materialPoint ??= inside;
        }
        if (wallFaces.Count == 0) return Result<Cut>.Failure(CutErrors.DoesNotTouchTube);

        var outerRims = wallFaces.Select(f => Rims(f, wall.Outer, tolerance)).ToList();
        var innerRims = wallFaces.Select(f => Rims(f, wall.Inner, tolerance)).ToList();
        if (outerRims.All(r => r.Length == 0) || innerRims.All(r => r.Length == 0))
            return Result<Cut>.Failure(CutErrors.BlindPocket);

        var faces = new List<WallFace>();
        for (var w = 0; w < wallFaces.Count; w++)
        {
            var face = wallFaces[w];
            var planar = face.IsPlanar(tolerance);
            int? rulingDirection = planar ? null : RulingDirection(tube, face, tolerance);
            if (!planar && rulingDirection is null) return Result<Cut>.Failure(CutErrors.DoublyCurved(w));
            if (outerRims[w].Length > 1 || innerRims[w].Length > 1) return Result<Cut>.Failure(CutErrors.MoreThanOneWallRegion);
            if (outerRims[w].Length == 0 || innerRims[w].Length == 0)
                return Result<Cut>.Failure(CutErrors.NotThroughWholeWall(w));

            var sampled = planar
                ? SamplePlanar(face, outerRims[w][0], innerRims[w][0], tolerance)
                : SampleRuled(tube, face, rulingDirection!.Value, outerRims[w][0], w, tolerance);
            if (!sampled.HasValue) return Result<Cut>.Failure(sampled.Diagnostics);
            faces.Add(sampled.Value);
        }

        return Cut.Create(tube, faces, tolerance);
    }

    /// <summary>A point of the face strictly inside the wall material, or null if the face has none.</summary>
    private static Point3d? PointInMaterial(Tube tube, BrepFace face, double tolerance)
    {
        var (u, v) = (face.Domain(0), face.Domain(1));
        for (var i = 0; i < InsideGrid; i++)
            for (var j = 0; j < InsideGrid; j++)
            {
                var pu = u.ParameterAt((i + 0.5) / InsideGrid);
                var pv = v.ParameterAt((j + 0.5) / InsideGrid);
                if (face.IsPointOnFace(pu, pv) == PointFaceRelation.Exterior) continue;
                var p = face.PointAt(pu, pv);
                if (StrictlyInWall(tube, RhinoConvert.ToCore(p), tolerance)) return p;
            }
        return null;
    }

    private static bool StrictlyInWall(Tube tube, CorePoint p, double tolerance)
    {
        var along = (p - tube.Frame.Origin).Dot(tube.Frame.XAxis);
        return along > tolerance && along < tube.Length - tolerance
            && tube.Outer.SignedDistance(p) < -tolerance
            && tube.Inner.SignedDistance(p) > tolerance;
    }

    /// <summary>The joined curves where the face meets a surface of the Tube.</summary>
    private static Curve[] Rims(BrepFace face, Surface surface, double tolerance)
    {
        using var faceBrep = face.DuplicateFace(false);
        if (!Intersection.BrepSurface(faceBrep, surface, tolerance, out var curves, out _) || curves.Length == 0)
            return [];
        return Curve.JoinCurves(curves.Where(c => c.GetLength() > tolerance), tolerance);
    }

    /// <summary>
    /// 0 if the face's isocurves at constant v are straight lines, 1 if those at constant u are, else null. A twisted
    /// bilinear face has both families straight; its Rulings are the family that runs across the wall, along the
    /// Wall Normal, rather than around the opening.
    /// </summary>
    private static int? RulingDirection(Tube tube, BrepFace face, double tolerance)
    {
        var surface = face.UnderlyingSurface();
        var best = (Direction: (int?)null, Across: double.NegativeInfinity);
        foreach (var direction in new[] { 1, 0 })
        {
            // IsoCurve(1, u) varies v at constant u, so the constants come from the u domain.
            var constants = surface.Domain(direction == 1 ? 0 : 1);
            var curves = Enumerable.Range(0, StraightnessSamples)
                .Select(k => surface.IsoCurve(direction, constants.ParameterAt((k + 0.5) / StraightnessSamples)))
                .ToList();
            if (!curves.All(c => c is not null && c.IsLinear(tolerance))) continue;
            var middle = curves[StraightnessSamples / 2];
            var along = RhinoConvert.ToCore(middle.PointAtEnd - middle.PointAtStart).Unitize();
            var across = Math.Abs(along.Dot(tube.WallNormal(RhinoConvert.ToCore(middle.PointAtNormalizedLength(0.5)))));
            if (across > best.Across) best = (direction, across);
        }
        return best.Direction;
    }

    private static Result<WallFace> SamplePlanar(BrepFace face, Curve outerRim, Curve innerRim, double tolerance)
    {
        var outer = Sample(outerRim);
        var inner = Sample(innerRim);
        var planar = WallFace.Planar(outer, inner);
        var (o, i) = (planar.Outer.Points, planar.Inner.Points);
        return Result<WallFace>.Success(WallFace.Planar(
            planar.Outer,
            planar.Inner,
            LateralEdgeIsStraight(face, o[0], i[0], tolerance),
            LateralEdgeIsStraight(face, o[^1], i[^1], tolerance)));
    }

    /// <summary>Synchronised Rulings: through each outer rim sample along the face's straight isocurve to the inner surface.</summary>
    private static Result<WallFace> SampleRuled(Tube tube, BrepFace face, int direction, Curve outerRim, int index, double tolerance)
    {
        var surface = face.UnderlyingSurface();
        using var faceBrep = face.DuplicateFace(false);
        var outer = Sample(outerRim).Points;
        var inner = new List<CorePoint>(outer.Count);
        foreach (var o in outer)
        {
            var p = RhinoConvert.ToRhino(o);
            if (!surface.ClosestPoint(p, out var u, out var v)) return Result<WallFace>.Failure(CutErrors.RulingsDoNotCrossWall(index));
            var iso = surface.IsoCurve(direction, direction == 1 ? u : v);
            var d = RhinoConvert.ToCore(iso.PointAtEnd - iso.PointAtStart);
            var inward = -tube.WallNormal(o);
            if (d.Dot(inward) < 0) d = -d;
            var inPlane = d.ProjectPerpendicularTo(tube.Frame.XAxis).Length / d.Length;
            var distance = inPlane > 1e-3 ? tube.Inner.DistanceAlongRay(o, d) : null;
            if (distance is null) return Result<WallFace>.Failure(CutErrors.RulingsDoNotCrossWall(index));
            var end = o + d.Unitize() * (distance.Value / inPlane);
            if (faceBrep.ClosestPoint(RhinoConvert.ToRhino(end)).DistanceTo(RhinoConvert.ToRhino(end)) > 10 * tolerance)
                return Result<WallFace>.Failure(CutErrors.NotThroughWholeWall(index));
            inner.Add(end);
        }
        return Result<WallFace>.Success(WallFace.Ruled(new CorePolyline(outer), new CorePolyline(inner)));
    }

    private static CorePolyline Sample(Curve curve)
    {
        var count = Math.Max(MinSamples, (int)Math.Ceiling(curve.GetLength() / SampleSpacing));
        var points = curve.DivideByCount(count, true).Select(t => RhinoConvert.ToCore(curve.PointAt(t))).ToList();
        // DivideByCount leaves out the end of a closed curve; repeating the start keeps the boundary closed.
        points.Add(curve.IsClosed ? points[0] : RhinoConvert.ToCore(curve.PointAtEnd));
        if (!curve.IsClosed && points[^1].IsEqualTo(points[^2], 1e-12)) points.RemoveAt(points.Count - 1);
        return new CorePolyline(points);
    }

    /// <summary>Whether an edge of the face runs straight from the outer to the inner rim point.</summary>
    private static bool LateralEdgeIsStraight(BrepFace face, CorePoint outer, CorePoint inner, double tolerance)
    {
        var (o, i) = (RhinoConvert.ToRhino(outer), RhinoConvert.ToRhino(inner));
        var chord = new Line(o, i);
        foreach (var edgeIndex in face.AdjacentEdges())
        {
            var edge = face.Brep.Edges[edgeIndex];
            if (!edge.ClosestPoint(o, out var to) || edge.PointAt(to).DistanceTo(o) > 10 * tolerance) continue;
            if (!edge.ClosestPoint(i, out var ti) || edge.PointAt(ti).DistanceTo(i) > 10 * tolerance) continue;
            var straight = Enumerable.Range(1, 9)
                .Select(k => edge.PointAt(to + (ti - to) * k / 10))
                .All(p => chord.DistanceTo(p, true) <= tolerance);
            if (straight) return true;
        }
        return false;
    }

    private static bool TouchInWall(Tube tube, Brep a, Brep b, Point3d? inA, Point3d? inB, double tolerance, out CorePoint? where)
    {
        where = null;
        if (Intersection.BrepBrep(a, b, tolerance, out var curves, out var points))
        {
            var candidates = curves
                .SelectMany(c => c.DivideByCount(32, true).Select(c.PointAt))
                .Concat(points)
                .Select(RhinoConvert.ToCore);
            foreach (var p in candidates)
            {
                if (!InWallInclusive(tube, p, tolerance)) continue;
                where = p;
                return true;
            }
        }
        if (inA is { } pa && b.IsPointInside(pa, tolerance, false)) where = RhinoConvert.ToCore(pa);
        else if (inB is { } pb && a.IsPointInside(pb, tolerance, false)) where = RhinoConvert.ToCore(pb);
        return where is not null;
    }

    private static bool InWallInclusive(Tube tube, CorePoint p, double tolerance)
    {
        var along = (p - tube.Frame.Origin).Dot(tube.Frame.XAxis);
        return along >= -tolerance && along <= tube.Length + tolerance
            && tube.Outer.SignedDistance(p) <= tolerance
            && tube.Inner.SignedDistance(p) >= -tolerance;
    }

    /// <summary>The Tube's outer and inner surfaces between its end faces.</summary>
    private sealed class WallSurfaces(Tube tube)
    {
        public Surface Outer { get; } = Extrude(tube, tube.Outer);
        public Surface Inner { get; } = Extrude(tube, tube.Inner);

        private static Surface Extrude(Tube tube, TubeContour contour) =>
            Surface.CreateExtrusion(RhinoConvert.ToCurve(contour), RhinoConvert.ToRhino(tube.Frame.XAxis * tube.Length));
    }
}
