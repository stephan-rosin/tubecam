namespace TubeCam.Core.Geometry;

public readonly record struct MeshPoint(Point Point, int TriangleIndex, double Distance);

/// <summary>An axis-aligned bounding-box hierarchy over the triangles of a <see cref="TriangleMesh"/>.</summary>
public sealed class BoundingVolumeTree
{
    private const int LeafSize = 4;

    private readonly TriangleMesh _mesh;
    private readonly int[] _order;
    private readonly List<Node> _nodes = [];

    private readonly record struct Node(BoundingBox Box, int Left, int Right, int Start, int Count)
    {
        public bool IsLeaf => Count > 0;
    }

    internal BoundingVolumeTree(TriangleMesh mesh)
    {
        _mesh = mesh;
        _order = Enumerable.Range(0, mesh.TriangleCount).ToArray();
        if (mesh.TriangleCount == 0) return;
        var boxes = Enumerable.Range(0, mesh.TriangleCount).Select(i => mesh.Triangle(i).BoundingBox).ToArray();
        var centers = boxes.Select(b => b.Center).ToArray();
        Build(boxes, centers, 0, _order.Length);
    }

    private int Build(BoundingBox[] boxes, Point[] centers, int start, int count)
    {
        var box = BoundingBox.Empty;
        var centerBox = BoundingBox.Empty;
        for (var i = start; i < start + count; i++)
        {
            box = box.Union(boxes[_order[i]]);
            centerBox = centerBox.Union(centers[_order[i]]);
        }

        var index = _nodes.Count;
        _nodes.Add(default);
        if (count <= LeafSize)
        {
            _nodes[index] = new Node(box, -1, -1, start, count);
            return index;
        }

        var d = centerBox.Diagonal;
        Func<Point, double> key = d.X >= d.Y && d.X >= d.Z ? p => p.X : d.Y >= d.Z ? p => p.Y : p => p.Z;
        Array.Sort(_order, start, count, Comparer<int>.Create((a, b) => key(centers[a]).CompareTo(key(centers[b]))));

        var half = count / 2;
        var left = Build(boxes, centers, start, half);
        var right = Build(boxes, centers, start + half, count - half);
        _nodes[index] = new Node(box, left, right, 0, 0);
        return index;
    }

    /// <summary>The closest point on the mesh; throws for a mesh without triangles.</summary>
    public MeshPoint ClosestPoint(Point query)
    {
        if (_nodes.Count == 0) throw new InvalidOperationException("The mesh has no triangles.");
        var best = new MeshPoint(default, -1, double.PositiveInfinity);
        var stack = new Stack<int>();
        stack.Push(0);
        while (stack.Count > 0)
        {
            var node = _nodes[stack.Pop()];
            if (node.Box.DistanceTo(query) >= best.Distance) continue;
            if (node.IsLeaf)
            {
                for (var i = node.Start; i < node.Start + node.Count; i++)
                {
                    var triangle = _order[i];
                    var p = _mesh.Triangle(triangle).ClosestPoint(query);
                    var distance = p.DistanceTo(query);
                    if (distance < best.Distance) best = new MeshPoint(p, triangle, distance);
                }
                continue;
            }
            // Visit the nearer child first so the far one is more often pruned.
            var nearLeft = _nodes[node.Left].Box.DistanceTo(query) <= _nodes[node.Right].Box.DistanceTo(query);
            stack.Push(nearLeft ? node.Right : node.Left);
            stack.Push(nearLeft ? node.Left : node.Right);
        }
        return best;
    }

    /// <summary>
    /// All hits of the ray from <paramref name="origin"/> along <paramref name="direction"/>, sorted by distance
    /// in millimetres from the origin.
    /// </summary>
    public IReadOnlyList<MeshPoint> Raycast(Point origin, Vector direction)
    {
        var u = direction.Unitize();
        var hits = new List<MeshPoint>();
        Visit(box => box.IntersectsRay(origin, u), triangle =>
        {
            if (_mesh.Triangle(triangle).IntersectRay(origin, u) is { } t)
                hits.Add(new MeshPoint(origin + u * t, triangle, t));
        });
        hits.Sort((a, b) => a.Distance.CompareTo(b.Distance));

        // A ray through a shared edge or vertex hits each adjacent triangle; count that crossing once.
        var distinct = new List<MeshPoint>();
        foreach (var hit in hits)
        {
            if (distinct.Count == 0 || hit.Distance - distinct[^1].Distance > 1e-9) distinct.Add(hit);
        }
        return distinct;
    }

    /// <summary>Indices of the triangles whose bounding boxes overlap <paramref name="box"/>.</summary>
    public IReadOnlyList<int> TrianglesOverlapping(BoundingBox box)
    {
        var found = new List<int>();
        Visit(b => b.Intersects(box), triangle =>
        {
            if (_mesh.Triangle(triangle).BoundingBox.Intersects(box)) found.Add(triangle);
        });
        return found;
    }

    private void Visit(Func<BoundingBox, bool> enter, Action<int> onTriangle)
    {
        if (_nodes.Count == 0) return;
        var stack = new Stack<int>();
        stack.Push(0);
        while (stack.Count > 0)
        {
            var node = _nodes[stack.Pop()];
            if (!enter(node.Box)) continue;
            if (node.IsLeaf)
            {
                for (var i = node.Start; i < node.Start + node.Count; i++) onTriangle(_order[i]);
                continue;
            }
            stack.Push(node.Left);
            stack.Push(node.Right);
        }
    }
}
