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
        Build(boxes, centers, new double[_order.Length], 0, _order.Length);
    }

    private int Build(BoundingBox[] boxes, Point[] centers, double[] keys, int start, int count)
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
        var axis = d.X >= d.Y && d.X >= d.Z ? 0 : d.Y >= d.Z ? 1 : 2;
        for (var i = start; i < start + count; i++)
        {
            var c = centers[_order[i]];
            keys[i] = axis == 0 ? c.X : axis == 1 ? c.Y : c.Z;
        }

        // Splitting at the middle of the centres is linear per level; equal centres fall back to sorting by halves.
        var middle = axis == 0 ? centerBox.Center.X : axis == 1 ? centerBox.Center.Y : centerBox.Center.Z;
        var half = Partition(keys, start, count, middle) - start;
        if (half == 0 || half == count)
        {
            Array.Sort(keys, _order, start, count);
            half = count / 2;
        }

        var left = Build(boxes, centers, keys, start, half);
        var right = Build(boxes, centers, keys, start + half, count - half);
        _nodes[index] = new Node(box, left, right, 0, 0);
        return index;
    }

    /// <summary>Moves the entries with keys below <paramref name="pivot"/> to the front; returns the first index after them.</summary>
    private int Partition(double[] keys, int start, int count, double pivot)
    {
        var (i, j) = (start, start + count - 1);
        while (i <= j)
        {
            if (keys[i] < pivot)
            {
                i++;
                continue;
            }
            (keys[i], keys[j]) = (keys[j], keys[i]);
            (_order[i], _order[j]) = (_order[j], _order[i]);
            j--;
        }
        return i;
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

    /// <summary>
    /// The triangle with the largest value of a function, found best first: subtrees and triangles are visited in
    /// order of an upper bound, so most of the tree is never opened. Values not above <paramref name="floor"/> are
    /// ignored; null when no triangle exceeds it.
    /// </summary>
    /// <param name="boxBound">An upper bound of the value over every triangle within the box.</param>
    /// <param name="exact">The value of a triangle and the point where it is reached, or null if not above the floor.</param>
    public (int Triangle, double Value, Point Location)? Maximum(
        Func<BoundingBox, double> boxBound, Func<int, (double Value, Point Location)?> exact, double floor)
    {
        if (_nodes.Count == 0) return null;
        // Entries: a node (Kind 0), a triangle with its box bound (1), or a triangle with its exact value (2).
        var queue = new PriorityQueue<(int Kind, int Index, Point Location), double>();
        void Push(int kind, int index, Point location, double bound)
        {
            if (bound > floor) queue.Enqueue((kind, index, location), -bound);
        }

        Push(0, 0, default, boxBound(_nodes[0].Box));
        while (queue.TryDequeue(out var entry, out var priority))
        {
            switch (entry.Kind)
            {
                case 2:
                    return (entry.Index, -priority, entry.Location);
                case 1:
                    if (exact(entry.Index) is { } found) Push(2, entry.Index, found.Location, found.Value);
                    break;
                default:
                    var node = _nodes[entry.Index];
                    if (node.IsLeaf)
                    {
                        for (var i = node.Start; i < node.Start + node.Count; i++)
                            Push(1, _order[i], default, boxBound(_mesh.Triangle(_order[i]).BoundingBox));
                    }
                    else
                    {
                        Push(0, node.Left, default, boxBound(_nodes[node.Left].Box));
                        Push(0, node.Right, default, boxBound(_nodes[node.Right].Box));
                    }
                    break;
            }
        }
        return null;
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
