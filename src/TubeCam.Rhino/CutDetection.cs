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
    private const int EdgeSamples = 16;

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

        var modelling = Cut.ModellingTolerance(tolerance);
        var wallFaces = new List<BrepFace>();
        foreach (var face in body.Faces)
        {
            if (LiesOn(tube.Outer, face, modelling) || LiesOn(tube.Inner, face, modelling)) continue;
            if (PointInMaterial(tube, face, tolerance) is not { } inside) continue;
            wallFaces.Add(face);
            materialPoint ??= inside;
        }
        if (wallFaces.Count == 0) return Result<Cut>.Failure(CutErrors.DoesNotTouchTube);

        var outerRims = wallFaces.Select(f => Rims(f, tube.Outer, wall.Outer, tolerance)).ToList();
        var innerRims = wallFaces.Select(f => Rims(f, tube.Inner, wall.Inner, tolerance)).ToList();
        if (outerRims.All(r => r.Length == 0) || innerRims.All(r => r.Length == 0))
            return Result<Cut>.Failure(CutErrors.BlindPocket);

        var kinks = Kinks(tube, wallFaces, tolerance);
        var faces = new List<WallFace>();
        for (var w = 0; w < wallFaces.Count; w++)
        {
            var face = wallFaces[w];
            var planar = face.IsPlanar(tolerance);
            int? rulingDirection = planar ? null : RulingDirection(tube, face, tolerance);
            if (!planar && rulingDirection is null) return Result<Cut>.Failure(CutErrors.DoublyCurved(w));
            if (outerRims[w].Length > 1 || innerRims[w].Length > 1) return Result<Cut>.Failure(CutErrors.MoreThanOneWallRegion);

            var top = outerRims[w].Length == 1 ? outerRims[w][0] : Join(kinks.Where(k => k.Lower == w), tolerance);
            var bottom = innerRims[w].Length == 1 ? innerRims[w][0] : Join(kinks.Where(k => k.Upper == w), tolerance);
            if (top is null) return Result<Cut>.Failure(CutErrors.NoBoundary(w, outer: true));
            if (bottom is null) return Result<Cut>.Failure(CutErrors.NoBoundary(w, outer: false));

            var sampled = planar
                ? SamplePlanar(face, top, bottom, tolerance)
                : SampleRuled(tube, face, rulingDirection!.Value, top, innerRims[w].Length == 1 ? null : bottom, w, tolerance);
            if (!sampled.HasValue) return Result<Cut>.Failure(sampled.Diagnostics);
            faces.Add(sampled.Value);
        }

        return Cut.Create(tube, faces, tolerance);
    }

    /// <summary>
    /// Edges shared by two Wall Faces that lie inside the wall without reaching either Tube surface: Wall Kinks
    /// between stacked faces. An edge running from a surface or from outside into the wall is a Corner between
    /// side-by-side faces instead. The upper face is the
    /// one whose area centroid lies nearer the outer surface.
    /// </summary>
    private static List<(int Upper, int Lower, Curve Edge)> Kinks(Tube tube, List<BrepFace> wallFaces, double tolerance)
    {
        var index = wallFaces.Select((f, i) => (f.FaceIndex, i)).ToDictionary(p => p.FaceIndex, p => p.i);
        var depth = wallFaces.Select(f => tube.Outer.SignedDistance(RhinoConvert.ToCore(AreaMassProperties.Compute(f).Centroid))).ToList();
        var brep = wallFaces[0].Brep;
        var kinks = new List<(int, int, Curve)>();
        foreach (var edge in brep.Edges)
        {
            var adjacent = edge.AdjacentFaces().Where(index.ContainsKey).Select(f => index[f]).Distinct().ToList();
            if (adjacent.Count != 2) continue;
            if (OnTubeSurface(tube, edge.PointAtStart, tolerance) || OnTubeSurface(tube, edge.PointAtEnd, tolerance)) continue;
            var inside = edge.DivideByCount(16, true).Select(t => RhinoConvert.ToCore(edge.PointAt(t)));
            if (!inside.All(p => InWallInclusive(tube, p, 10 * tolerance))) continue;
            var (a, b) = (adjacent[0], adjacent[1]);
            kinks.Add(depth[a] >= depth[b] ? (a, b, edge.DuplicateCurve()) : (b, a, edge.DuplicateCurve()));
        }
        return kinks;
    }

    private static bool OnTubeSurface(Tube tube, Point3d point, double tolerance)
    {
        var p = RhinoConvert.ToCore(point);
        return OnContour(tube.Outer, p, tolerance) || OnContour(tube.Inner, p, tolerance);
    }

    private static bool OnContour(TubeContour contour, CorePoint p, double tolerance) =>
        Math.Abs(contour.SignedDistance(p)) <= Cut.ModellingTolerance(tolerance);

    /// <summary>The Wall Kink edges joined into one boundary curve, or null if there are none or they do not join into one.</summary>
    private static Curve? Join(IEnumerable<(int Upper, int Lower, Curve Edge)> kinks, double tolerance)
    {
        var edges = kinks.Select(k => k.Edge).ToList();
        if (edges.Count == 0) return null;
        var joined = Curve.JoinCurves(edges, 10 * tolerance);
        return joined.Length == 1 ? joined[0] : null;
    }

    /// <summary>A point of the face strictly inside the wall material, or null if the face has none.</summary>
    private static Point3d? PointInMaterial(Tube tube, BrepFace face, double tolerance)
    {
        foreach (var p in PointsOn(face))
            if (StrictlyInWall(tube, RhinoConvert.ToCore(p), tolerance)) return p;
        return null;
    }

    /// <summary>Whether the whole face lies on the contour's surface within the modelling tolerance.</summary>
    private static bool LiesOn(TubeContour contour, BrepFace face, double modelling) =>
        PointsOn(face).All(p => Math.Abs(contour.SignedDistance(RhinoConvert.ToCore(p))) <= modelling)
        && face.AdjacentEdges().All(e => EdgeLiesOn(contour, face.Brep.Edges[e], modelling));

    private static bool EdgeLiesOn(TubeContour contour, Curve edge, double modelling) =>
        edge.DivideByCount(EdgeSamples, true).Select(edge.PointAt).Append(edge.PointAtEnd)
            .All(p => Math.Abs(contour.SignedDistance(RhinoConvert.ToCore(p))) <= modelling);

    /// <summary>A grid of points of the face, in rows across its trims.</summary>
    private static IEnumerable<Point3d> PointsOn(BrepFace face)
    {
        // The surface of a trimmed face can be far larger than the face, so the grid spans the trims only.
        var trims = face.OuterLoop.To2dCurve().GetBoundingBox(true);
        var (u, v) = (new Interval(trims.Min.X, trims.Max.X), new Interval(trims.Min.Y, trims.Max.Y));
        for (var i = 0; i < InsideGrid; i++)
            for (var j = 0; j < InsideGrid; j++)
            {
                var pu = u.ParameterAt((i + 0.5) / InsideGrid);
                var pv = v.ParameterAt((j + 0.5) / InsideGrid);
                if (face.IsPointOnFace(pu, pv) == PointFaceRelation.Exterior) continue;
                yield return face.PointAt(pu, pv);
            }
    }

    private static bool StrictlyInWall(Tube tube, CorePoint p, double tolerance)
    {
        var along = (p - tube.Frame.Origin).Dot(tube.Frame.XAxis);
        return along > tolerance && along < tube.Length - tolerance
            && tube.Outer.SignedDistance(p) < -tolerance
            && tube.Inner.SignedDistance(p) > tolerance;
    }

    /// <summary>
    /// The joined curves where the face meets a surface of the Tube: its edges that lie on the surface within the
    /// modelling tolerance, where it ends on a face modelled onto the surface, otherwise its intersection with it.
    /// </summary>
    private static Curve[] Rims(BrepFace face, TubeContour contour, Surface surface, double tolerance)
    {
        var modelling = Cut.ModellingTolerance(tolerance);
        var onSurface = face.AdjacentEdges()
            .Select(e => face.Brep.Edges[e])
            .Where(e => EdgeLiesOn(contour, e, modelling))
            .Select(e => e.DuplicateCurve())
            .ToList();
        if (onSurface.Count > 0) return Curve.JoinCurves(onSurface, modelling);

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

    /// <summary>
    /// Synchronised Rulings: through each sample of the boundary nearer the outer surface along the face's straight
    /// isocurve to the inner surface, or to the Wall Kink <paramref name="kink"/> below the face.
    /// </summary>
    private static Result<WallFace> SampleRuled(Tube tube, BrepFace face, int direction, Curve top, Curve? kink, int index, double tolerance)
    {
        var surface = face.UnderlyingSurface();
        using var faceBrep = face.DuplicateFace(false);
        var outer = Sample(top).Points;
        var inner = new List<CorePoint>(outer.Count);
        foreach (var o in outer)
        {
            var p = RhinoConvert.ToRhino(o);
            if (!surface.ClosestPoint(p, out var u, out var v)) return Result<WallFace>.Failure(CutErrors.RulingsDoNotCrossWall(index));
            var iso = surface.IsoCurve(direction, direction == 1 ? u : v);
            var d = RhinoConvert.ToCore(iso.PointAtEnd - iso.PointAtStart);
            var inward = -tube.WallNormal(o);
            if (d.Dot(inward) < 0) d = -d;
            var end = kink is null ? ToInnerSurface(tube, o, d) : ToKink(kink, o, d, tolerance);
            if (end is null) return Result<WallFace>.Failure(CutErrors.RulingsDoNotCrossWall(index));
            if (faceBrep.ClosestPoint(RhinoConvert.ToRhino(end.Value)).DistanceTo(RhinoConvert.ToRhino(end.Value)) > 10 * tolerance)
                return Result<WallFace>.Failure(CutErrors.RulingsLeaveFace(index));
            inner.Add(end.Value);
        }
        return Result<WallFace>.Success(WallFace.Ruled(new CorePolyline(outer), new CorePolyline(inner)));
    }

    private static CorePoint? ToInnerSurface(Tube tube, CorePoint origin, CoreVector direction)
    {
        var inPlane = direction.ProjectPerpendicularTo(tube.Frame.XAxis).Length / direction.Length;
        var distance = inPlane > 1e-3 ? tube.Inner.DistanceAlongRay(origin, direction) : null;
        return distance is null ? null : origin + direction.Unitize() * (distance.Value / inPlane);
    }

    /// <summary>Where the line from <paramref name="origin"/> along <paramref name="direction"/> meets the Wall Kink, or null.</summary>
    private static CorePoint? ToKink(Curve kink, CorePoint origin, CoreVector direction, double tolerance)
    {
        var from = RhinoConvert.ToRhino(origin);
        var line = new LineCurve(from, from + RhinoConvert.ToRhino(direction.Unitize()) * 1000);
        if (!kink.ClosestPoints(line, out var onKink, out var onLine)) return null;
        return onKink.DistanceTo(onLine) <= 10 * tolerance && onLine.DistanceTo(from) > tolerance ? RhinoConvert.ToCore(onKink) : null;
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
