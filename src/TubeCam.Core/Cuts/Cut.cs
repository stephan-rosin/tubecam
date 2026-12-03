using TubeCam.Core.Diagnostics;
using TubeCam.Core.Geometry;
using TubeCam.Core.Parts;
using TubeCam.Core.Tubes;

namespace TubeCam.Core.Cuts;

/// <summary>An edge between two Wall Faces stacked through the wall, the upper one nearer the outer surface.</summary>
public sealed record WallKink(int UpperFace, int LowerFace);

/// <summary>
/// A single connected opening through the Tube wall, described by its Wall Faces. The index of a Wall Face is its
/// position in the list the Cut was created from.
/// </summary>
public sealed class Cut
{
    // Rhino's default angle tolerance; normals closer than this across a Corner count as tangent-continuous.
    private const double CornerAngleTolerance = Math.PI / 180;

    private readonly CutTopology _topology;
    private readonly Lazy<CutChain?> _allFaces;

    private Cut(Tube tube, IReadOnlyList<WallFace> wallFaces, CutTopology topology, Part? part = null)
    {
        Tube = tube;
        WallFaces = wallFaces;
        _topology = topology;
        _allFaces = new Lazy<CutChain?>(() => topology.Chain(Enumerable.Range(0, wallFaces.Count).ToList(), CornerAngleTolerance));
        Part = part;
    }

    public Tube Tube { get; }

    /// <summary>
    /// The Tube minus all Cut Bodies, shared by every Cut of one Cut component; null until the Part is built.
    /// Operations check their Toolpaths for Gouges against it.
    /// </summary>
    public Part? Part { get; }

    /// <summary>This Cut with the Part it belongs to.</summary>
    public Cut WithPart(Part part) => new(Tube, WallFaces, _topology, part);

    public IReadOnlyList<WallFace> WallFaces { get; }

    /// <summary>The Wall Kinks between stacked Wall Faces, ordered by upper and then lower face index.</summary>
    public IReadOnlyList<WallKink> WallKinks => _topology.WallKinks;

    /// <summary>Whether the Rulings of the Wall Face, extended beyond its outer boundary, leave the Tube without entering the Part.</summary>
    public bool IsOuterClear(int wallFace) => _topology.Faces[wallFace].OuterClear;

    /// <summary>Whether the Rulings of the Wall Face, extended beyond its inner boundary, leave the wall without entering the Part.</summary>
    public bool IsInnerClear(int wallFace) => _topology.Faces[wallFace].InnerClear;

    /// <summary>The chain of all Wall Faces; an error if Wall Faces are stacked, since then a selection decides.</summary>
    public Result<CutChain> Chain()
    {
        if (WallKinks.Count > 0) return Result<CutChain>.Failure(CutErrors.SelectionRequired);
        return _allFaces.Value is { } chain
            ? Result<CutChain>.Success(chain)
            : Result<CutChain>.Failure(CutErrors.NotAChain(Enumerable.Range(0, WallFaces.Count).ToList()));
    }

    /// <summary>
    /// The chain of the selected Wall Faces, which must be side-by-side neighbours forming one open or closed chain
    /// and all be Outer Clear. In any order; the chain runs with the Part on the left.
    /// </summary>
    public Result<CutChain> Chain(IReadOnlyList<int> wallFaces)
    {
        var errors = wallFaces.Where(i => i < 0 || i >= WallFaces.Count).Distinct()
            .Select(i => CutErrors.UnknownWallFace(i, WallFaces.Count)).ToList();
        if (errors.Count > 0) return Result<CutChain>.Failure(errors);
        if (wallFaces.Count == 0) return Chain();

        errors.AddRange(wallFaces.Distinct().Where(i => !IsOuterClear(i)).Select(i => CutErrors.NotOuterClear(i, WallFaceCenter(i))));
        var chain = _topology.Chain(wallFaces, CornerAngleTolerance);
        if (chain is null) errors.Insert(0, CutErrors.NotAChain(wallFaces));
        return errors.Count > 0 ? Result<CutChain>.Failure(errors) : Result<CutChain>.Success(chain!);
    }

    /// <summary>The middle of the Wall Face's middle Ruling, where its index is shown.</summary>
    public Point WallFaceCenter(int index)
    {
        var face = _topology.Faces[index];
        var (k, f) = face.Locate((face.End - face.Start) / 2);
        return face.RulingAt(k, f).PointAt(0.5);
    }

    /// <summary>
    /// How far a modelled boundary or Cut Body face may lie off the Tube's outer or inner surface and still lie on it,
    /// and how far apart sampled boundaries of neighbouring Wall Faces may lie and still coincide: 10 × the document
    /// tolerance, 0.01 mm at 0.001 mm. A Cut Body that cannot stick out of the Tube ends on faces modelled onto its
    /// surfaces a few micrometres off; those faces are not Wall Faces.
    /// </summary>
    /// <param name="tolerance">The document's absolute tolerance in millimetres.</param>
    public static double ModellingTolerance(double tolerance) => 10 * tolerance;

    /// <param name="wallFaces">The Wall Faces in any order and direction.</param>
    /// <param name="tolerance">The document's absolute tolerance in millimetres.</param>
    public static Result<Cut> Create(Tube tube, IReadOnlyList<WallFace> wallFaces, double tolerance)
    {
        if (wallFaces.Count == 0) return Result<Cut>.Failure(CutErrors.DoesNotTouchTube);

        var topology = CutTopology.Analyse(tube, wallFaces, ModellingTolerance(tolerance));
        return topology.HasValue
            ? Result<Cut>.Success(new Cut(tube, wallFaces, topology.Value))
            : Result<Cut>.Failure(topology.Diagnostics);
    }
}
