using TubeCam.Core.Cuts;
using TubeCam.Core.Geometry;
using TubeCam.Core.Parts;
using TubeCam.Core.Tests.Parts;
using TubeCam.Core.Tests.Tubes;
using TubeCam.Core.Tubes;

namespace TubeCam.Core.Tests.Cuts;

/// <summary>
/// Wall Faces of synthetic Cuts in the top wall (z &gt; 0) of <see cref="TubeFixtures.Circular"/>: axis along world X
/// from x = 100 to x = 400, outer radius 25, inner radius 20. Rims are computed exactly and sampled densely.
/// </summary>
public static class CutFixtures
{
    public const double OuterRadius = 25;
    public const double InnerRadius = 20;
    public const double StartFaceX = 100;

    public static Tube Tube => TubeFixtures.Circular();

    /// <summary>A side plane of a Cut Body: a point on it and its normal pointing away from the opening, into the Part.</summary>
    public readonly record struct Side(Point Origin, Vector Normal);

    public static Side SideAt(double x, double y, Vector normal) => new(new Point(x, y, 0), normal.Unitize());

    /// <summary>A vertical cylindrical hole: one closed ruled Wall Face.</summary>
    public static WallFace CylinderHole(double x, double radius, int samples = 256)
    {
        Point At(double rimRadius, double phi)
        {
            var y = radius * Math.Sin(phi);
            return new Point(x + radius * Math.Cos(phi), y, Height(rimRadius, y));
        }

        var outer = Enumerable.Range(0, samples).Select(i => At(OuterRadius, 2 * Math.PI * i / samples)).ToList();
        var inner = Enumerable.Range(0, samples).Select(i => At(InnerRadius, 2 * Math.PI * i / samples)).ToList();
        outer.Add(outer[0]);
        inner.Add(inner[0]);
        return WallFace.Ruled(new Polyline(outer), new Polyline(inner));
    }

    /// <summary>
    /// A vertical half cylinder around (x, 0) from angle <paramref name="from"/> to <paramref name="to"/>, as one
    /// open ruled Wall Face (the round ends of a slot).
    /// </summary>
    public static WallFace HalfCylinder(double x, double radius, double from, double to, int samples = 128)
    {
        Point At(double rimRadius, double phi)
        {
            var y = radius * Math.Sin(phi);
            return new Point(x + radius * Math.Cos(phi), y, Height(rimRadius, y));
        }

        var phis = Enumerable.Range(0, samples + 1).Select(i => from + (to - from) * i / samples).ToList();
        return WallFace.Ruled(
            new Polyline(phis.Select(p => At(OuterRadius, p))),
            new Polyline(phis.Select(p => At(InnerRadius, p))));
    }

    /// <summary>
    /// The planar Wall Faces of a convex window bounded by <paramref name="sides"/> in order around the opening.
    /// With <paramref name="notch"/> the opening is open at the start end face (x = 100) between the last and
    /// the first side instead of closed.
    /// </summary>
    public static WallFace[] PlanarWindow(IReadOnlyList<Side> sides, bool notch = false)
    {
        var endFace = new Side(new Point(StartFaceX, 0, 0), -Vector.XAxis);
        var faces = new WallFace[sides.Count];
        for (var i = 0; i < sides.Count; i++)
        {
            var before = i > 0 ? sides[i - 1] : notch ? endFace : sides[^1];
            var after = i < sides.Count - 1 ? sides[i + 1] : notch ? endFace : sides[0];
            faces[i] = PlanarFace(sides[i], before, after);
        }
        return faces;
    }

    /// <summary>A box window x 200..240, y −10..10: sides x = 200, y = 10, x = 240, y = −10.</summary>
    public static WallFace[] BoxWindow() => PlanarWindow(
    [
        SideAt(200, 0, -Vector.XAxis),
        SideAt(0, 10, Vector.YAxis),
        SideAt(240, 0, Vector.XAxis),
        SideAt(0, -10, -Vector.YAxis),
    ]);

    /// <summary>A notch from the start end face: sides y = 5, x = 150, y = −5.</summary>
    public static WallFace[] BoxNotch() => PlanarWindow(
    [
        SideAt(0, 5, Vector.YAxis),
        SideAt(150, 0, Vector.XAxis),
        SideAt(0, -5, -Vector.YAxis),
    ], notch: true);

    /// <summary>
    /// A slot of width 2 × <paramref name="halfWidth"/> (12 by default) from x = 230 to 270 with round ends: two
    /// planes and two half cylinders.
    /// </summary>
    public static WallFace[] Slot(int arcSamples = 128, double halfWidth = 6)
    {
        var sides = PlanarWindow(
        [
            SideAt(0, halfWidth, Vector.YAxis),
            SideAt(270, 0, Vector.XAxis),
            SideAt(0, -halfWidth, -Vector.YAxis),
            SideAt(230, 0, -Vector.XAxis),
        ]);
        return
        [
            sides[0],
            HalfCylinder(270, halfWidth, Math.PI / 2, -Math.PI / 2, arcSamples),
            sides[2],
            HalfCylinder(230, halfWidth, -Math.PI / 2, -3 * Math.PI / 2, arcSamples),
        ];
    }

    /// <summary>
    /// An L-shaped window: the box x 200..240, y −10..10 without the quarter x 220..240, y 0..10, whose Part corner
    /// at (220, 0) projects into the opening (an outer Corner between the faces y = 0 and x = 220).
    /// </summary>
    public static Side[] LWindowSides() =>
    [
        SideAt(0, -10, -Vector.YAxis),
        SideAt(240, 0, Vector.XAxis),
        SideAt(0, 0, Vector.YAxis),
        SideAt(220, 0, Vector.XAxis),
        SideAt(0, 10, Vector.YAxis),
        SideAt(200, 0, -Vector.XAxis),
    ];

    /// <summary>The Cut Body of the L-shaped window; its caps fan out from the corner (220, 0), which sees all of it.</summary>
    public static TriangleMesh LWindowBody()
    {
        var sides = LWindowSides();
        List<Point> LoopAt(double z)
        {
            var loop = sides.Select((side, i) => CornerAt(side, sides[(i + 1) % sides.Length], z)).ToList();
            return loop.Skip(2).Concat(loop.Take(2)).ToList();
        }
        return MeshFixtures.Prism(LoopAt(10), LoopAt(30));
    }

    /// <summary>
    /// A window x 200..240, y −10..10 whose four Corners are rounded with <paramref name="cornerRadius"/>: four
    /// planar faces and four quarter cylinders between tangent Corners.
    /// </summary>
    public static WallFace[] RoundedWindow(double cornerRadius, int arcSamples = 64)
    {
        var r = cornerRadius;
        WallFace Straight(Point a, Point b)
        {
            var samples = Enumerable.Range(0, 201).Select(i => Point.Interpolate(a, b, i / 200.0)).ToList();
            return WallFace.Planar(
                new Polyline(samples.Select(p => p with { Z = Height(OuterRadius, p.Y) })),
                new Polyline(samples.Select(p => p with { Z = Height(InnerRadius, p.Y) })));
        }

        return
        [
            Straight(new Point(200 + r, -10, 0), new Point(240 - r, -10, 0)),
            CylinderArc(240 - r, -10 + r, r, -Math.PI / 2, 0, arcSamples),
            Straight(new Point(240, -10 + r, 0), new Point(240, 10 - r, 0)),
            CylinderArc(240 - r, 10 - r, r, 0, Math.PI / 2, arcSamples),
            Straight(new Point(240 - r, 10, 0), new Point(200 + r, 10, 0)),
            CylinderArc(200 + r, 10 - r, r, Math.PI / 2, Math.PI, arcSamples),
            Straight(new Point(200, 10 - r, 0), new Point(200, -10 + r, 0)),
            CylinderArc(200 + r, -10 + r, r, Math.PI, 1.5 * Math.PI, arcSamples),
        ];
    }

    /// <summary>The Cut Body of <see cref="RoundedWindow"/>.</summary>
    public static TriangleMesh RoundedWindowBody(double cornerRadius, int arcSamples = 64)
    {
        var r = cornerRadius;
        var loop = new List<(double X, double Y)>();
        foreach (var (cx, cy, from) in new[] { (240 - r, -10 + r, -Math.PI / 2), (240 - r, 10 - r, 0.0), (200 + r, 10 - r, Math.PI / 2), (200 + r, -10 + r, Math.PI) })
            for (var i = 0; i <= arcSamples; i++)
            {
                var phi = from + Math.PI / 2 * i / arcSamples;
                loop.Add((cx + r * Math.Cos(phi), cy + r * Math.Sin(phi)));
            }
        return MeshFixtures.Prism(
            loop.Select(p => new Point(p.X, p.Y, 10)).ToList(),
            loop.Select(p => new Point(p.X, p.Y, 30)).ToList());
    }

    /// <summary>A vertical cylinder piece around (cx, cy) from angle <paramref name="from"/> to <paramref name="to"/>, one open ruled Wall Face.</summary>
    public static WallFace CylinderArc(double cx, double cy, double radius, double from, double to, int samples = 64)
    {
        Point At(double rimRadius, double phi)
        {
            var y = cy + radius * Math.Sin(phi);
            return new Point(cx + radius * Math.Cos(phi), y, Height(rimRadius, y));
        }

        var phis = Enumerable.Range(0, samples + 1).Select(i => from + (to - from) * i / samples).ToList();
        return WallFace.Ruled(
            new Polyline(phis.Select(p => At(OuterRadius, p))),
            new Polyline(phis.Select(p => At(InnerRadius, p))));
    }

    /// <summary>
    /// A window x 200..240, y −10..~10 whose side near y = 10 is a twisted ruled face: its Ruling at x = 200 + 40u
    /// runs from (y = 10 − w(u), z = 10) to (y = 10 + w(u), z = 30) with w(u) = <paramref name="twist"/> (1 − 2u), so
    /// it leans towards −y at x = 200, stands upright at x = 220 and leans towards +y at x = 240. Faces: 0 x = 200,
    /// 1 the twisted face, 2 x = 240, 3 y = −10.
    /// </summary>
    public static WallFace[] TwistedWindow(double twist, int samples = 400)
    {
        var bottom = Side(-10, -Vector.YAxis);
        var startEdge = TwistedEdge(twist, 0);
        var endEdge = TwistedEdge(twist, 1);
        var twisted = Enumerable.Range(0, samples + 1).Select(i => TwistedRuling(twist, (double)i / samples)).ToList();
        return
        [
            PlanarFace(SideAt(200, 0, -Vector.XAxis), bottom, startEdge),
            WallFace.Ruled(
                new Polyline(twisted.Select(r => OntoCylinder(r.From, r.Direction, OuterRadius))),
                new Polyline(twisted.Select(r => OntoCylinder(r.From, r.Direction, InnerRadius)))),
            PlanarFace(SideAt(240, 0, Vector.XAxis), endEdge, bottom),
            PlanarFace(bottom, SideAt(240, 0, Vector.XAxis), SideAt(200, 0, -Vector.XAxis)),
        ];

        static Side Side(double y, Vector normal) => SideAt(0, y, normal);
    }

    /// <summary>The Cut Body of <see cref="TwistedWindow"/>, between z = 10 and z = 30.</summary>
    public static TriangleMesh TwistedWindowBody(double twist, int samples = 400)
    {
        var rulings = Enumerable.Range(0, samples + 1).Select(i => TwistedRuling(twist, (double)i / samples)).ToList();
        var bottom = new List<Point> { new(200, -10, 10) };
        bottom.AddRange(rulings.Select(r => r.From));
        bottom.Add(new Point(240, -10, 10));
        var top = new List<Point> { new(200, -10, 30) };
        top.AddRange(rulings.Select(r => r.To));
        top.Add(new Point(240, -10, 30));
        return MeshFixtures.Prism(bottom, top);
    }

    /// <summary>The Ruling line of the twisted face at u in [0, 1], from z = 10 to z = 30.</summary>
    public static Line TwistedRuling(double twist, double u)
    {
        var lean = twist * (1 - 2 * u);
        return new Line(new Point(200 + 40 * u, 10 - lean, 10), new Point(200 + 40 * u, 10 + lean, 30));
    }

    /// <summary>A plane through the twisted face's end Ruling, so a planar neighbour's lateral edge is that Ruling.</summary>
    private static Side TwistedEdge(double twist, double u)
    {
        var ruling = TwistedRuling(twist, u);
        var normal = ruling.Direction.Cross(Vector.XAxis);
        return new Side(ruling.From, normal.Y > 0 ? normal.Unitize() : -normal.Unitize());
    }

    /// <summary>The Cut Body of <see cref="BoxWindow"/>, from inside the bore to above the Tube.</summary>
    public static TriangleMesh BoxWindowBody() => MeshFixtures.Box(200, 240, -10, 10, 10, 30);

    /// <summary>The Cut Body of <see cref="Slot"/>: a stadium prism, its arcs sampled on the exact circles.</summary>
    public static TriangleMesh SlotBody(int arcSamples = 128, double halfWidth = 6)
    {
        var loop = new List<(double X, double Y)>();
        for (var i = 0; i <= arcSamples; i++)
        {
            var phi = Math.PI / 2 - Math.PI * i / arcSamples;
            loop.Add((270 + halfWidth * Math.Cos(phi), halfWidth * Math.Sin(phi)));
        }
        for (var i = 0; i <= arcSamples; i++)
        {
            var phi = -Math.PI / 2 - Math.PI * i / arcSamples;
            loop.Add((230 + halfWidth * Math.Cos(phi), halfWidth * Math.Sin(phi)));
        }
        return MeshFixtures.Prism(
            loop.Select(p => new Point(p.X, p.Y, 10)).ToList(),
            loop.Select(p => new Point(p.X, p.Y, 30)).ToList());
    }

    /// <summary>The Cut Body of a closed <see cref="PlanarWindow"/>: the prism bounded by its side planes.</summary>
    public static TriangleMesh WindowBody(IReadOnlyList<Side> sides)
    {
        List<Point> LoopAt(double z) => sides.Select((side, i) => CornerAt(side, sides[(i + 1) % sides.Count], z)).ToList();
        return MeshFixtures.Prism(LoopAt(10), LoopAt(30));
    }

    /// <summary>The Part of the fixture Tube minus <paramref name="bodies"/>, composed in the core.</summary>
    public static Part PartOf(params TriangleMesh[] bodies) => Part.Compose(Tube, bodies);

    /// <summary>Where the edge of two side planes passes the height <paramref name="z"/>.</summary>
    private static Point CornerAt(Side p, Side q, double z)
    {
        // n·(x, y) = n·origin − n.z·z for both planes.
        var (a1, b1, c1) = (p.Normal.X, p.Normal.Y, p.Normal.Dot(p.Origin - Point.Origin) - p.Normal.Z * z);
        var (a2, b2, c2) = (q.Normal.X, q.Normal.Y, q.Normal.Dot(q.Origin - Point.Origin) - q.Normal.Z * z);
        var det = a1 * b2 - a2 * b1;
        return new Point((c1 * b2 - c2 * b1) / det, (a1 * c2 - a2 * c1) / det, z);
    }

    /// <summary>
    /// A round hole around the vertical line through (x, 0) with two Wall Faces stacked through the wall, meeting at a
    /// Wall Kink on the circle of radius <paramref name="kinkRadius"/> at height <paramref name="kinkHeight"/>: face 0
    /// from the Outer Rim down to the Wall Kink, face 1 from there to the Inner Rim. Each face is a cone whose Rulings
    /// lie in the planes through the hole's axis. An overhang angle tilts a face's normal into the Part from the
    /// horizontal towards +Z: positive leans the face over the opening, negative opens it outward like a chamfer.
    /// </summary>
    public static WallFace[] StackedHole(
        double x, double kinkRadius, double kinkHeight, double upperOverhang, double lowerOverhang, int samples = 256)
    {
        var kink = new List<Point>();
        var outer = new List<Point>();
        var inner = new List<Point>();
        for (var i = 0; i < samples; i++)
        {
            var phi = 2 * Math.PI * i / samples;
            var radial = new Vector(Math.Cos(phi), Math.Sin(phi), 0);
            var k = new Point(x + kinkRadius * radial.X, kinkRadius * radial.Y, kinkHeight);
            var up = -radial * Math.Sin(upperOverhang) + Vector.ZAxis * Math.Cos(upperOverhang);
            var down = radial * Math.Sin(lowerOverhang) - Vector.ZAxis * Math.Cos(lowerOverhang);
            kink.Add(k);
            outer.Add(OntoCylinder(k, up, OuterRadius));
            inner.Add(OntoCylinder(k, down, InnerRadius));
        }
        kink.Add(kink[0]);
        outer.Add(outer[0]);
        inner.Add(inner[0]);
        return
        [
            WallFace.Ruled(new Polyline(outer), new Polyline(kink)),
            WallFace.Ruled(new Polyline(kink), new Polyline(inner)),
        ];
    }

    /// <summary>A side of a <see cref="StackedWindow"/>: one plane through the whole wall, or two stacked at a Wall Kink.</summary>
    public readonly record struct StackedSide(Side Upper, Side? Lower);

    /// <summary>
    /// A side of a stacked window over the vertical plane through (x, y) with horizontal normal
    /// <paramref name="normal"/>, with a Wall Kink at height <paramref name="kinkHeight"/>. The overhang angles tilt
    /// each face's normal from the horizontal towards +Z: positive leans the face over the opening, negative opens it
    /// outward like a chamfer.
    /// </summary>
    public static StackedSide SteppedSide(double x, double y, Vector normal, double kinkHeight, double upperOverhang, double lowerOverhang)
    {
        var origin = new Point(x, y, kinkHeight);
        Side Tilted(double overhang) => new(origin, (normal.Unitize() * Math.Cos(overhang) + Vector.ZAxis * Math.Sin(overhang)).Unitize());
        return new StackedSide(Tilted(upperOverhang), Tilted(lowerOverhang));
    }

    public static StackedSide FullSide(double x, double y, Vector normal) => new(SideAt(x, y, normal), null);

    /// <summary>
    /// The planar Wall Faces of a convex window whose sides may be stepped at a Wall Kink at
    /// <paramref name="kinkHeight"/>. In side order, a full side gives one face, a stepped side its upper face and
    /// then its lower face.
    /// </summary>
    public static WallFace[] StackedWindow(IReadOnlyList<StackedSide> sides, double kinkHeight)
    {
        var faces = new List<WallFace>();
        for (var i = 0; i < sides.Count; i++)
        {
            var (side, before, after) = (sides[i], sides[(i + sides.Count - 1) % sides.Count], sides[(i + 1) % sides.Count]);
            Side Lower(StackedSide s) => s.Lower ?? s.Upper;
            var outer = Rim(side.Upper, before.Upper, after.Upper, OuterRadius, 200);
            if (side.Lower is not { } lower)
            {
                var inner = Rim(side.Upper, Lower(before), Lower(after), InnerRadius, 170);
                faces.Add(WallFace.Planar(outer, inner, before.Lower is null, after.Lower is null));
                continue;
            }
            var from = CornerAt(before.Upper, side.Upper, kinkHeight);
            var to = CornerAt(side.Upper, after.Upper, kinkHeight);
            var kink = new Polyline(Enumerable.Range(0, 101).Select(k => Point.Interpolate(from, to, k / 100.0)));
            faces.Add(WallFace.Planar(outer, kink));
            faces.Add(WallFace.Planar(kink, Rim(lower, Lower(before), Lower(after), InnerRadius, 170)));
        }
        return faces.ToArray();
    }

    /// <summary>
    /// The box window x 200..240, y −6..6 with every side stepped at height 22: faces 2i (upper) and 2i + 1 (lower)
    /// on the sides x = 200, y = 6, x = 240, y = −6.
    /// </summary>
    public static WallFace[] StackedBox(double upperOverhang, double lowerOverhang, double kinkHeight = 22) => StackedWindow(
    [
        SteppedSide(200, 0, -Vector.XAxis, kinkHeight, upperOverhang, lowerOverhang),
        SteppedSide(0, 6, Vector.YAxis, kinkHeight, upperOverhang, lowerOverhang),
        SteppedSide(240, 0, Vector.XAxis, kinkHeight, upperOverhang, lowerOverhang),
        SteppedSide(0, -6, -Vector.YAxis, kinkHeight, upperOverhang, lowerOverhang),
    ], kinkHeight);

    public static WallFace Reversed(WallFace face) => face.IsPlanar
        ? WallFace.Planar(Reverse(face.Outer), Reverse(face.Inner))
        : WallFace.Ruled(Reverse(face.Outer), Reverse(face.Inner));

    /// <summary>Wall Normal on the outer surface of the fixture Tube.</summary>
    public static Vector WallNormalAt(Point p) => new Vector(0, p.Y, p.Z).Unitize();

    public static double Height(double rimRadius, double y) => Math.Sqrt(rimRadius * rimRadius - y * y);

    private static Polyline Reverse(Polyline p) => new(p.Points.Reverse());

    private static WallFace PlanarFace(Side side, Side before, Side after)
    {
        var outer = Rim(side, before, after, OuterRadius, 200);
        // A different count on the inner rim: planar faces need no synchronised samples.
        var inner = Rim(side, before, after, InnerRadius, 170);
        return WallFace.Planar(outer, inner);
    }

    private static Polyline Rim(Side side, Side before, Side after, double rimRadius, int samples)
    {
        var a = EdgeOnCylinder(side, before, rimRadius);
        var b = EdgeOnCylinder(side, after, rimRadius);
        var across = side.Normal.Cross(b - a).Unitize();
        var points = new List<Point>();
        for (var i = 0; i <= samples; i++)
        {
            var q = Point.Interpolate(a, b, (double)i / samples);
            var outward = across.Dot(new Vector(0, q.Y, q.Z)) >= 0 ? across : -across;
            points.Add(i == 0 ? a : i == samples ? b : OntoCylinder(q, outward, rimRadius));
        }
        return new Polyline(points);
    }

    /// <summary>Where the edge line shared by two side planes meets the cylinder of the given radius, on top.</summary>
    private static Point EdgeOnCylinder(Side p, Side q, double rimRadius)
    {
        var direction = p.Normal.Cross(q.Normal);
        var (n1, n2) = (p.Normal, q.Normal);
        var (d1, d2) = (n1.Dot(p.Origin - Point.Origin), n2.Dot(q.Origin - Point.Origin));
        var (n11, n22, n12) = (n1.Dot(n1), n2.Dot(n2), n1.Dot(n2));
        var det = n11 * n22 - n12 * n12;
        var onBoth = Point.Origin + n1 * ((d1 * n22 - d2 * n12) / det) + n2 * ((d2 * n11 - d1 * n12) / det);
        var up = direction.Z >= 0 ? direction : -direction;
        return OntoCylinder(onBoth, up, rimRadius);
    }

    /// <summary>The root of |(y, z)| = radius on the line through <paramref name="q"/> nearest along <paramref name="u"/>.</summary>
    private static Point OntoCylinder(Point q, Vector u, double rimRadius)
    {
        var a = u.Y * u.Y + u.Z * u.Z;
        var b = 2 * (q.Y * u.Y + q.Z * u.Z);
        var c = q.Y * q.Y + q.Z * q.Z - rimRadius * rimRadius;
        var root = Math.Sqrt(b * b - 4 * a * c);
        var t1 = (-b + root) / (2 * a);
        var t2 = (-b - root) / (2 * a);
        // On top of the Tube: the root with the larger z.
        var p1 = q + u * t1;
        var p2 = q + u * t2;
        return p1.Z >= p2.Z ? p1 : p2;
    }
}
