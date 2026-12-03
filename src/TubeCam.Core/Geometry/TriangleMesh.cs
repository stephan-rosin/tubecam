namespace TubeCam.Core.Geometry;

/// <summary>An immutable triangle mesh with a lazily built <see cref="BoundingVolumeTree"/>.</summary>
public sealed class TriangleMesh
{
    private readonly Point[] _vertices;
    private readonly (int A, int B, int C)[] _faces;
    private readonly Lazy<BoundingVolumeTree> _tree;

    public TriangleMesh(IEnumerable<Point> vertices, IEnumerable<(int A, int B, int C)> faces)
    {
        _vertices = vertices.ToArray();
        _faces = faces.ToArray();
        foreach (var (a, b, c) in _faces)
        {
            if (a < 0 || b < 0 || c < 0 || a >= _vertices.Length || b >= _vertices.Length || c >= _vertices.Length)
                throw new ArgumentOutOfRangeException(nameof(faces), $"Face ({a}, {b}, {c}) refers to a missing vertex.");
        }
        BoundingBox = BoundingBox.FromPoints(_vertices);
        _tree = new Lazy<BoundingVolumeTree>(() => new BoundingVolumeTree(this));
    }

    public IReadOnlyList<Point> Vertices => _vertices;

    public IReadOnlyList<(int A, int B, int C)> Faces => _faces;

    public int TriangleCount => _faces.Length;

    public BoundingBox BoundingBox { get; }

    public BoundingVolumeTree Tree => _tree.Value;

    public Triangle Triangle(int index)
    {
        var (a, b, c) = _faces[index];
        return new Triangle(_vertices[a], _vertices[b], _vertices[c]);
    }
}
