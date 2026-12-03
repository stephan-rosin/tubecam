using TubeCam.Core.Cuts;
using TubeCam.Core.Diagnostics;
using TubeCam.Core.Geometry;
using TubeCam.Core.Parts;
using TubeCam.Core.Toolpaths;

namespace TubeCam.Core.Linking;

/// <param name="Toolpath">All Toolpaths and the Links between them, with the Gouges of both.</param>
/// <param name="LinkGouges">The Gouges of the Links and of the axial moves joining extended, by joined plane index.</param>
public sealed record JoinedToolpath(Toolpath Toolpath, IReadOnlyList<Gouge> LinkGouges);

/// <summary>
/// Joins Toolpaths in machining order into one, with a Link on the Retract Surface between each two. Links use the
/// larger Retract Distance (a Toolpath ending below it extends its axial move), the smaller Gouge Tolerance, the
/// smaller Rapid Feed Rate and the finer point density of all Toolpaths.
/// </summary>
public static class ToolpathJoining
{
    private const double InsideTolerance = 1e-6;

    public static Result<JoinedToolpath> Join(IReadOnlyList<Toolpath> toolpaths)
    {
        var errors = Validate(toolpaths);
        if (errors.Count > 0) return Result<JoinedToolpath>.Failure(errors);

        var settings = Resolve(toolpaths);
        var cuts = toolpaths.SelectMany(t => t.Cuts).Distinct().ToList();
        var parts = cuts.Select(c => c.Part!).Distinct().ToList();
        var surface = new RetractSurface(cuts[0].Tube, settings.Linking.RetractDistance);

        var entries = new List<ToolpathEntry>();
        var gouges = new List<Gouge>();
        var linkGouges = new List<Gouge>();
        var diagnostics = new List<Diagnostic>();
        for (var i = 0; i < toolpaths.Count; i++)
        {
            var own = toolpaths[i].Entries.ToList();
            if (i > 0)
            {
                own[0] = Extended(own[0], surface) with
                {
                    FeedRate = own[0].Motion == MotionType.Rapid ? settings.Linking.RapidFeedRate : own[0].FeedRate,
                };
            }
            if (i < toolpaths.Count - 1) own[^1] = Extended(own[^1], surface);

            if (i > 0)
            {
                var spanStart = Math.Max(0, entries.Count - 2);
                var leaving = entries.Count - 1;
                entries.AddRange(Link(surface, settings, toolpaths[i].Settings.PlaneBuilder, entries[^1].Plane, own[0].Plane));
                var span = entries.Skip(spanStart).Concat(own.Take(2)).Select(e => e.Plane).ToList();
                linkGouges.AddRange(parts
                    .SelectMany(part => GougeCheck.Find(span, part, settings.Tool, settings.GougeTolerance))
                    .Where(g => g.PlaneIndex > 0)
                    .Select(g => g with { PlaneIndex = g.PlaneIndex + spanStart })
                    .Where(g => g.PlaneIndex >= leaving));
            }

            gouges.AddRange(toolpaths[i].Gouges.Select(g => g with { PlaneIndex = g.PlaneIndex + entries.Count }));
            if (toolpaths[i].Gouges.Count > 0) diagnostics.Add(JoinErrors.ToolpathHasGouges(i, toolpaths[i].Gouges.Count));
            entries.AddRange(own);
        }

        var link = Deepest(linkGouges);
        if (link.Count > 0) diagnostics.Add(ToolpathErrors.Gouges(link));
        var joined = new Toolpath(entries, settings, cuts, Deepest(gouges.Concat(link)));
        return Result<JoinedToolpath>.Success(new JoinedToolpath(joined, link), diagnostics);
    }

    private static List<Diagnostic> Validate(IReadOnlyList<Toolpath> toolpaths)
    {
        if (toolpaths.Count == 0) return [JoinErrors.NoToolpaths];
        var errors = new List<Diagnostic>();
        var first = toolpaths[0];
        var tube = toolpaths.SelectMany(t => t.Cuts).FirstOrDefault()?.Tube;
        for (var i = 0; i < toolpaths.Count; i++)
        {
            var toolpath = toolpaths[i];
            if (toolpath.Entries.Count == 0) errors.Add(JoinErrors.Empty(i));
            if (toolpath.Cuts.Count == 0) errors.Add(JoinErrors.NoCuts(i));
            else if (toolpath.Cuts.Any(c => !c.Tube.IsSameAs(tube!))) errors.Add(JoinErrors.DifferentTube(i));
            if (toolpath.Cuts.Any(c => c.Part is null)) errors.Add(ToolpathErrors.NoPart);
            if (i == 0) continue;
            if (toolpath.Tool != first.Tool) errors.Add(JoinErrors.DifferentTool(i));
            if (toolpath.SpindleSpeed != first.SpindleSpeed)
                errors.Add(JoinErrors.DifferentSpindleSpeed(i, toolpath.SpindleSpeed, first.SpindleSpeed));
        }
        return errors.Distinct().ToList();
    }

    /// <summary>
    /// The first Toolpath's settings with the Link values that are safe for every Toolpath; the joined Toolpath keeps
    /// them, so joining it again resolves against them.
    /// </summary>
    private static OperationSettings Resolve(IReadOnlyList<Toolpath> toolpaths)
    {
        var all = toolpaths.Select(t => t.Settings).ToList();
        var first = all[0];
        var density = PointDensity.Create(
            all.Min(s => s.Density.ChordTolerance),
            all.Min(s => s.Density.MaxAngleStep),
            all.Min(s => s.Density.MinPointSpacing)).Value;
        return first with
        {
            GougeTolerance = all.Min(s => s.GougeTolerance),
            Density = density,
            Linking = first.Linking with
            {
                RetractDistance = all.Max(s => s.Linking.RetractDistance),
                RapidFeedRate = all.Min(s => s.Linking.RapidFeedRate),
            },
        };
    }

    /// <summary>The entry moved out along its tool axis onto <paramref name="surface"/> when it lies inside it.</summary>
    private static ToolpathEntry Extended(ToolpathEntry entry, RetractSurface surface)
    {
        var plane = entry.Plane;
        var along = surface.Along(plane.Origin);
        var inside = surface.Contour.SignedDistance(plane.Origin) < -InsideTolerance
            && along > surface.Start + InsideTolerance && along < surface.End - InsideTolerance;
        if (!inside) return entry;
        var origin = surface.Exit(plane.Origin, -plane.ZAxis);
        return entry with { Plane = new Plane(origin, plane.XAxis, plane.YAxis) };
    }

    /// <summary>The Link's planes strictly between <paramref name="from"/> and <paramref name="to"/>, all rapid.</summary>
    private static IEnumerable<ToolpathEntry> Link(
        RetractSurface surface, OperationSettings settings, PlaneBuilder builder, Plane from, Plane to)
    {
        var dense = SurfaceLink.Poses(surface, new ToolPose(from.Origin, from.ZAxis), new ToolPose(to.Origin, to.ZAxis));
        var kept = settings.Density.ThinIndices(dense);
        var interior = kept.Skip(1).Take(kept.Count - 2).Select(k => dense[k]).ToList();
        return builder.Build(interior, from.XAxis)
            .Select(p => new ToolpathEntry(p, MotionType.Rapid, settings.Linking.RapidFeedRate));
    }

    /// <summary>One Gouge per plane, the deepest, in plane order.</summary>
    private static List<Gouge> Deepest(IEnumerable<Gouge> gouges) =>
        gouges.GroupBy(g => g.PlaneIndex).Select(g => g.MaxBy(x => x.Penetration)!).OrderBy(g => g.PlaneIndex).ToList();
}
