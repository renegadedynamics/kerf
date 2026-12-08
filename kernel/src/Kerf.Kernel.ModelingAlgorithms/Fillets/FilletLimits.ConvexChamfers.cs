// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Engine.Foundation;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;
using EngineCommon = Kerf.Engine.Booleans.Api.Common;

namespace Kerf.Fillets;

/// <summary>
/// Chamfers of one length on a convex polyhedron at their limit, where they meet (unit 18C): a box's every edge, its top loop, two or
/// three edges at a corner, a prism's loop. There faces close to a point or a line, the chamfers' own faces among them, which ChFi3d
/// and Kerf's other constructions can't end. On a convex solid every chamfer is a plane, and the chamfered solid is the solid on the
/// material side of all of them: each edge's plane through its contact lines, the length in from the edge on each face, and at a corner
/// whose three edges are all chamfered and square to each other, the plane through the three points where the contacts meet on its faces,
/// as ChFi3d makes that corner below the limit (other corners of three it fills otherwise, and aren't built). One Boolean takes what's common to the solid and the polytope of those planes. It's proved by the volume
/// and area of the polytope of the solid's planes and theirs, worked out by clipping polygons in plain arithmetic, apart from the Boolean.
/// </summary>
internal static partial class FilletLimits
{
    // The most faces times vertices the convexity test takes: past it, a polyhedron isn't one this is for
    private const long LargestConvexityTest = 1_000_000;

    /// <summary>The chamfer of one length on both faces of edges that meet, on a convex polyhedron, by its planes; null where it isn't
    /// that, or isn't proved. Only asked at a limit, where ChFi3d can't end the faces that close up.</summary>
    public static EngineOutcome? ConvexChamfer(Shape shape, EdgeChamfer[] specs, ChamferOptions options)
    {
        if (options.Mode != ChamferMode.ByDistances || specs.Any(s => s.Angle?.Radians is not null || (s.SecondDistance is { } d2 && d2 != s.Distance) || s.Distance != specs[0].Distance))
        {
            return null;
        }
        return Safely(() => ConvexChamfer(shape, [.. specs.Select(static s => s.Edge)], specs[0].Distance, meeting: true));
    }

    /// <summary>The volume of the chamfer of one length on these edges of a convex polyhedron, from its planes alone (the polytope this
    /// construction is proved by), or null where it isn't that: unit 18D holds ChFi3d's answer against it at a corner of two angles.</summary>
    internal static double? ConvexChamferVolume(Shape shape, Edge[] chamfered, double length)
    {
        try
        {
            return Cuts(shape, chamfered, length, meeting: true)?.Expected.Volume;
        }
        catch (Exception e) when (Refusal.IsFailure(e) || Kerf.Engine.Meshing.Tools.ModelAlgo.IsCaughtFailure(e))
        {
            return null;
        }
    }

    // The solid's planes and the chamfers' and corners', with the polytope they bound: null where the shape isn't a convex polyhedron
    // this is for
    private static (List<HalfSpace> Planes, List<(HalfSpace Plane, Shape Source)> Cuts, Point3D Low, Point3D High, double Tolerance, (double Volume, double Area) Expected)?
        Cuts(Shape shape, Edge[] chamfered, double length, bool meeting)
    {
        if (shape.AllSolids().Length != 1 || shape.Type is not (ShapeKind.Solid or ShapeKind.Compound) || shape.AllShells().Length != 1)
        {
            return null;
        }
        var neighbours = new Neighbours(shape);
        Edge[] edges = [.. chamfered.DistinctBy(static e => e.AsShape(), ShapeHasher.Instance)];
        var edgeSet = new HashSet<Shape>(edges.Select(static e => e.AsShape()), ShapeHasher.Instance);
        if (meeting && !edges.Any(e => e.AllVertices().Any(v => neighbours.Edges(v).Count(x => edgeSet.Contains(x)) >= 2)))
        {
            return null;
        }

        // Convex: every face planar, every vertex behind every face's plane; then the solid is the polytope of its faces' planes
        Face[] faces = [.. shape.AllFaces()];
        Vertex[] vertices = [.. shape.AllVertices()];
        if ((long)faces.Length * vertices.Length > LargestConvexityTest)
        {
            return null;
        }
        double tolerance = Tolerance;
        foreach (Vertex vertex in vertices)
        {
            tolerance = Math.Max(tolerance, Tool.Tolerance(vertex));
        }
        foreach (Face face in faces)
        {
            tolerance = Math.Max(tolerance, Tool.Tolerance(face));
        }
        var planes = new List<HalfSpace>(faces.Length + edges.Length);
        foreach (Face face in faces)
        {
            Cancellation.ThrowIfRequested();
            if (neighbours.Normal(face) is not { } normal || face.AllWires().Length != 1)
            {
                return null;
            }
            Point3D on = Tool.Pnt(face.AllVertices()[0]);
            var plane = new HalfSpace(new Vector3D(normal), on);
            if (vertices.Any(v => plane.Height(Tool.Pnt(v)) > tolerance))
            {
                return null;
            }
            planes.Add(plane);
        }

        // Each edge's plane, facing away from the material
        var cuts = new List<(HalfSpace Plane, Shape Source)>();
        foreach (Edge edge in edges)
        {
            if (Read(neighbours, edge) is not { } corner || !corner.IsConvex)
            {
                return null;
            }
            Point3D p1 = corner.Start.Translated(new Vector3D(corner.One.Inward) * length);
            Point3D p2 = corner.Start.Translated(new Vector3D(corner.Two.Inward) * length);
            Vector3D normal = new Vector3D(corner.Along).Cross(new Vector3D(p1, p2));
            if (normal.Magnitude <= 1e-12)
            {
                return null;
            }
            normal *= 1 / normal.Magnitude;
            if (normal.Dot(new Vector3D(p1, corner.Start)) < 0)
            {
                normal *= -1;
            }
            cuts.Add((new HalfSpace(normal, p1), edge));
        }

        // Where chamfered edges meet: three edges at the vertex, and a plane across the corner where all three are chamfered
        var corners = new HashSet<Shape>(ShapeHasher.Instance);
        foreach (Edge edge in edges)
        {
            foreach (Vertex vertex in edge.AllVertices())
            {
                IReadOnlyList<Edge> atVertex = neighbours.Edges(vertex);
                int chamferedThere = atVertex.Count(e => edgeSet.Contains(e));
                if (chamferedThere < 2 || !corners.Add(vertex))
                {
                    continue;
                }
                if (atVertex.Count != 3 || neighbours.Faces(vertex).Count != 3)
                {
                    return null;
                }
                if (chamferedThere == 3)
                {
                    if (CornerPlane(neighbours, vertex, length) is not { } across)
                    {
                        return null;
                    }
                    cuts.Add((across, vertex));
                }
            }
        }

        // The polytope those planes bound, in plain arithmetic: what the Boolean has to match
        Point3D[] points = [.. vertices.Select(static v => Tool.Pnt(v))];
        Point3D low = new(points.Min(static p => p.X), points.Min(static p => p.Y), points.Min(static p => p.Z));
        Point3D high = new(points.Max(static p => p.X), points.Max(static p => p.Y), points.Max(static p => p.Z));
        if (Polytope.Of([.. planes, .. cuts.Select(static c => c.Plane)], low, high) is not { } expected)
        {
            return null;
        }

        return (planes, cuts, low, high, tolerance, expected);
    }

    /// <summary>The same construction at any length, for the tests to hold against ChFi3d below the limit, and in ChFi3d's place where its
    /// corner of two angles is wrong (unit 18D). <paramref name="meeting"/>
    /// asks that some of the edges meet, as the operation does.</summary>
    internal static EngineOutcome? ConvexChamfer(Shape shape, Edge[] chamfered, double length, bool meeting)
    {
        if (Cuts(shape, chamfered, length, meeting) is not { } found)
        {
            return null;
        }
        (List<HalfSpace> planes, List<(HalfSpace Plane, Shape Source)> cuts, Point3D low, Point3D high, double tolerance, (double Volume, double Area) expected) = found;
        _ = planes;
        double size = low.DistanceTo(high);

        // What the chamfers keep, as a solid: the polytope of their planes alone, in a box well clear of the shape. One Boolean takes
        // what's common to it and the shape, so the shape's own faces are cut by the Boolean, not rebuilt
        double clear = 0.1 * size + 1;
        Point3D wideLow = low.Translated(new Vector3D(-clear, -clear, -clear)), wideHigh = high.Translated(new Vector3D(clear, clear, clear));
        if (Polytope.Solid([.. cuts.Select(static c => c.Plane)], wideLow, wideHigh) is not { } keep)
        {
            return null;
        }
        Shape? result = Boolean(new EngineCommon(), shape, [keep], out History? made);
        if (result is null || result.Value.AllSolids().Length != 1)
        {
            return null;
        }
        Shape solid = result.Value.AllSolids()[0];

        // Against the polytope, to one part in a million of its own size, with what the tolerance moves a face by over its area
        double volume = Integral.Volume(solid), area = Integral.Area(solid);
        if (Math.Abs(volume - expected.Volume) > 1e-6 * expected.Volume + tolerance * expected.Area
            || Math.Abs(area - expected.Area) > 1e-6 * expected.Area + 10 * tolerance * Math.Sqrt(expected.Area)
            || Validity.Problem(solid, "The chamfer") is not null)
        {
            return null;
        }

        // Each chamfer's faces, and each corner's, where they're left: at the limit some close up, as a box's every edge does at half
        // its side, which leaves the corners' planes alone
        History history = made ?? new History();
        Face[] built = [.. solid.AllFaces()];
        foreach ((HalfSpace plane, Shape source) in cuts)
        {
            foreach (Face face in built.Where(f => plane.Holds(f, tolerance)))
            {
                history.AddGenerated(source, face);
            }
            if (source.Type == ShapeKind.Edge)
            {
                history.Remove(source);
            }
        }
        Shape answer = solid;
        return new EngineOutcome(true, () => answer, history, Valid: true);
    }

    // The plane across a corner of three chamfered edges, square to each other: through the point on each face where its two edges'
    // contacts meet, the length in from each, facing the vertex. ChFi3d ends each chamfer there with its section square to its edge,
    // the length from the vertex, and fills between those ends: at a square corner the ends meet in pairs at those three points, and
    // the fill is this plane. At any other corner they don't, and ChFi3d's own rule is followed where it gives a plane (unit 19E)
    private static HalfSpace? CornerPlane(Neighbours neighbours, Vertex vertex, double length)
    {
        Point3D at = Tool.Pnt(vertex);
        var meets = new List<Point3D>(3);
        var sides = new List<(Edge One, Edge Two, Vector3D U1, Vector3D U2)>(3);
        bool square = true;
        foreach (Face face in neighbours.Faces(vertex))
        {
            Edge[] two = [.. neighbours.Edges(face).Where(e => e.AllVertices().Any(v => v.IsSame(vertex)))];
            if (two.Length != 2)
            {
                return null;
            }
            Vector3D u1 = Away(two[0], vertex, at), u2 = Away(two[1], vertex, at);
            square &= Math.Abs(u1.Dot(u2)) <= 1e-9;
            sides.Add((two[0], two[1], u1, u2));
            meets.Add(at.Translated((u1 + u2) * length));
        }
        if (!square)
        {
            return PivotCornerPlane(sides, at, length);
        }
        Vector3D normal = new Vector3D(meets[0], meets[1]).Cross(new Vector3D(meets[0], meets[2]));
        if (normal.Magnitude <= 1e-12)
        {
            return null;
        }
        normal *= 1 / normal.Magnitude;
        if (normal.Dot(new Vector3D(meets[0], at)) < 0)
        {
            normal *= -1;
        }
        return new HalfSpace(normal, meets[0]);
    }

    // A corner of three convex chamfers that isn't square, as ChFi3d makes it (ChFi3d_ChBuilder::PerformThreeCorner): its pivot is the
    // chamfer the other two meet further from the vertex than they meet each other, which is the edge across from the face of the
    // widest angle at the vertex. The other two end at their sections through where they meet the pivot (P1, P2 on the pivot's two faces), and
    // the corner fills between those sections' ends: P1, P2 and their other ends Q1, Q2 on the widest face. Where Q1 and Q2 are close
    // (under 0.3 of the larger of Q2P1 and Q1P2) the fill is the triangle P1, P2 and the point on that face where the two contacts
    // meet; otherwise the four points, a plane where they're coplanar by ChFi3d's own test and a surface it fills where they aren't,
    // which isn't built here (an acute triangular prism's corner). Where two faces tie for the widest angle ChFi3d takes the first in
    // its own order, so the fill is built only if each would give the same plane (a tapered box's top corner, whose fill is the
    // triangle of the three points where the contacts meet either way). The fill's edges lie on the pivot's plane, the two others' and
    // the widest face, so on a convex solid the half-space is the fill exactly
    private static HalfSpace? PivotCornerPlane(List<(Edge One, Edge Two, Vector3D U1, Vector3D U2)> sides, in Point3D at, double length)
    {
        double[] angles = [.. sides.Select(static s => Math.Acos(Math.Clamp(s.U1.Dot(s.U2), -1, 1)))];
        double cotWidest = 1 / Math.Tan(angles.Max() / 2);
        HalfSpace? found = null;
        for (int widest = 0; widest < 3; widest++)
        {
            // Each face that could be ChFi3d's widest: the sections' meetings along each edge, a length times cot(angle / 2) from the
            // vertex, within well over ChFi3d's tolerance on them, 1e-5, of the widest's
            if ((1 / Math.Tan(angles[widest] / 2) - cotWidest) * length > 1e-4)
            {
                continue;
            }
            if (PivotCornerPlane(sides, angles, widest, at, length) is not { } plane)
            {
                return null;
            }
            if (found is { } other && (other.Normal.Dot(plane.Normal) < 1 - 1e-12 || Math.Abs(other.Height(plane.On)) > Tolerance))
            {
                return null;
            }
            found ??= plane;
        }
        return found;
    }

    // The fill with the pivot across from this face
    private static HalfSpace? PivotCornerPlane(List<(Edge One, Edge Two, Vector3D U1, Vector3D U2)> sides, double[] angles, int widest, in Point3D at, double length)
    {
        (Edge deb, Edge fin, Vector3D uDeb, Vector3D uFin) = sides[widest];
        double alongDeb = 0, alongFin = 0;
        Point3D p1 = default, p2 = default;
        bool foundDeb = false, foundFin = false;
        for (int i = 0; i < 3; i++)
        {
            if (i == widest)
            {
                continue;
            }
            (Edge one, Edge two, Vector3D u1, Vector3D u2) = sides[i];
            double sin = Math.Sin(angles[i]);
            if (sin <= 1e-9)
            {
                return null;
            }
            Point3D meet = at.Translated((u1 + u2) * (length / sin));
            double along = length / Math.Tan(angles[i] / 2);
            if (one.IsSame(deb) || two.IsSame(deb))
            {
                (p1, alongDeb, foundDeb) = (meet, along, true);
            }
            else if (one.IsSame(fin) || two.IsSame(fin))
            {
                (p2, alongFin, foundFin) = (meet, along, true);
            }
        }
        if (!foundDeb || !foundFin)
        {
            return null;
        }

        // Each one's contact on the widest face, the length in from it, at its section through P1 or P2
        static Vector3D InFace(in Vector3D u, in Vector3D other)
        {
            Vector3D n = other - u * u.Dot(other);
            return n * (1 / n.Magnitude);
        }
        Point3D q1 = at.Translated(uDeb * alongDeb + InFace(uDeb, uFin) * length);
        Point3D q2 = at.Translated(uFin * alongFin + InFace(uFin, uDeb) * length);
        double sinWidest = Math.Sin(angles[widest]);
        if (sinWidest <= 1e-9)
        {
            return null;
        }
        Point3D meets = at.Translated((uDeb + uFin) * (length / sinWidest));
        Point3D a, b, c;
        if (q1.DistanceTo(q2) < 0.3 * Math.Max(q2.DistanceTo(p1), q1.DistanceTo(p2)))
        {
            (a, b, c) = (meets, p2, p1);
        }
        else if (Kerf.Engine.Fillets.ChBuilder_C3.CoPlanar(q1, p2, p1, q2))
        {
            (a, b, c) = (q1, p2, p1);
        }
        else
        {
            return null;
        }
        Vector3D normal = new Vector3D(a, b).Cross(new Vector3D(a, c));
        if (normal.Magnitude <= 1e-12)
        {
            return null;
        }
        normal *= 1 / normal.Magnitude;
        if (normal.Dot(new Vector3D(a, at)) < 0)
        {
            normal *= -1;
        }
        return new HalfSpace(normal, a);
    }

    // The unit direction along a straight edge away from one of its ends
    private static Vector3D Away(Edge edge, Vertex from, in Point3D at)
    {
        Vertex other = edge.AllVertices().First(v => !v.IsSame(from));
        Vector3D u = new(at, Tool.Pnt(other));
        return u * (1 / u.Magnitude);
    }

    /// <summary>The side of a plane behind its unit normal.</summary>
    private readonly record struct HalfSpace(Vector3D Normal, Point3D On)
    {
        /// <summary>How far in front of the plane a point is.</summary>
        public double Height(in Point3D point) => Normal.Dot(new Vector3D(On, point));

        /// <summary>A planar face in this plane, facing its way.</summary>
        public bool Holds(Face face, double tolerance)
        {
            Vertex[] corners = [.. face.AllVertices()];
            if (corners.Length < 3)
            {
                return false;
            }
            foreach (Vertex corner in corners)
            {
                if (Math.Abs(Height(Tool.Pnt(corner))) > tolerance)
                {
                    return false;
                }
            }
            var surface = new Kerf.Engine.Topology.Adaptors.FaceSurfaceAdaptor(face);
            return surface.GetType() == SurfaceKind.Plane && new Vector3D(OutwardNormal(face, surface.Plane())).Dot(Normal) > 1 - 1e-9;
        }
    }

    /// <summary>The polytope some half-spaces bound, by clipping a box larger than it by each in turn: each face a polygon, each cut
    /// closed by the polygon of the points on its plane. In plain arithmetic, about the box's middle so that the figures are small.</summary>
    private static class Polytope
    {
        /// <summary>Its volume and area.</summary>
        public static (double Volume, double Area)? Of(IReadOnlyList<HalfSpace> planes, in Point3D low, in Point3D high)
        {
            if (Clip(planes, low, high) is not { } polygons)
            {
                return null;
            }
            double volume = 0, area = 0;
            foreach ((_, List<Vector3D> polygon) in polygons)
            {
                area += Area(polygon);
                for (int i = 1; i + 1 < polygon.Count; i++)
                {
                    volume += polygon[0].Dot(polygon[i].Cross(polygon[i + 1])) / 6;
                }
            }
            return volume > 0 ? (volume, area) : null;
        }

        /// <summary>It as a solid of planar faces, its corners merged where they're within a millionth of the tolerance of each other,
        /// and faces that close to a line or a point left out; where that leaves edges shorter than the tolerance, which can't be made,
        /// merged within the tolerance. A limit given to nine places (decision 2523's band) can stop short of where two chamfers' contacts
        /// meet by less than a nanometre, as on a pentagonal prism's side face at half its width (unit 19E).</summary>
        public static Shape? Solid(IReadOnlyList<HalfSpace> planes, in Point3D low, in Point3D high) =>
            Solid(planes, low, high, 1e-6 * Tolerance) ?? Solid(planes, low, high, Tolerance);

        private static Shape? Solid(IReadOnlyList<HalfSpace> planes, in Point3D low, in Point3D high, double merge)
        {
            if (Clip(planes, low, high) is not { } polygons)
            {
                return null;
            }
            Point3D middle = Middle(low, high);
            var points = new List<Vector3D>();
            var faces = new List<(Plane3D Plane, int[] Corners)>();
            foreach ((Vector3D normal, List<Vector3D> polygon) in polygons)
            {
                var corners = new List<int>(polygon.Count);
                foreach (Vector3D p in polygon)
                {
                    int index = points.FindIndex(q => (q - p).Magnitude <= merge);
                    if (index < 0)
                    {
                        index = points.Count;
                        points.Add(p);
                    }
                    if (corners.Count == 0 || corners[^1] != index)
                    {
                        corners.Add(index);
                    }
                }
                if (corners.Count > 1 && corners[0] == corners[^1])
                {
                    corners.RemoveAt(corners.Count - 1);
                }
                if (corners.Count < 3 || Area([.. corners.Select(i => points[i])]) <= Tolerance * Tolerance)
                {
                    continue;
                }
                faces.Add((new Plane3D(middle.Translated(points[corners[0]]), new Direction3D(normal)), [.. corners]));
            }
            Point3D[] corners3D = [.. points.Select(p => middle.Translated(p))];
            Result<Shell> shell = Shell.FromPolygons(corners3D, faces);
            if (shell.IsFailure)
            {
                return null;
            }
            Result<Solid> solid = Kerf.Topology.Solid.FromShells([shell.Value]);
            return solid.IsSuccess ? solid.Value : null;
        }

        private static double Area(List<Vector3D> polygon)
        {
            double area = 0;
            for (int i = 1; i + 1 < polygon.Count; i++)
            {
                area += (polygon[i] - polygon[0]).Cross(polygon[i + 1] - polygon[0]).Magnitude / 2;
            }
            return area;
        }

        private static Point3D Middle(in Point3D low, in Point3D high) => new((low.X + high.X) / 2, (low.Y + high.Y) / 2, (low.Z + high.Z) / 2);

        // Each face with its outward normal
        private static List<(Vector3D Normal, List<Vector3D> Polygon)>? Clip(IReadOnlyList<HalfSpace> planes, in Point3D low, in Point3D high)
        {
            double size = Math.Max(low.DistanceTo(high), 1e-9);
            double eps = 1e-12 * size;
            Point3D middle = Middle(low, high);
            double hx = (high.X - low.X) / 2, hy = (high.Y - low.Y) / 2, hz = (high.Z - low.Z) / 2;
            var polygons = new List<(Vector3D Normal, List<Vector3D> Polygon)>();
            Vector3D[] box = [new(-hx, -hy, -hz), new(hx, -hy, -hz), new(hx, hy, -hz), new(-hx, hy, -hz), new(-hx, -hy, hz), new(hx, -hy, hz), new(hx, hy, hz), new(-hx, hy, hz)];
            (int[] Corners, Vector3D Normal)[] sides =
            [
                ([0, 3, 2, 1], new(0, 0, -1)), ([4, 5, 6, 7], new(0, 0, 1)), ([0, 1, 5, 4], new(0, -1, 0)),
                ([1, 2, 6, 5], new(1, 0, 0)), ([2, 3, 7, 6], new(0, 1, 0)), ([3, 0, 4, 7], new(-1, 0, 0)),
            ];
            foreach ((int[] corners, Vector3D normal) in sides)
            {
                polygons.Add((normal, [.. corners.Select(i => box[i])]));
            }
            foreach (HalfSpace plane in planes)
            {
                Cancellation.ThrowIfRequested();
                Vector3D n = plane.Normal;
                double c = n.Dot(new Vector3D(middle, plane.On));
                var next = new List<(Vector3D Normal, List<Vector3D> Polygon)>(polygons.Count + 1);
                var cap = new List<Vector3D>();
                bool closed = false;
                foreach ((Vector3D normal, List<Vector3D> polygon) in polygons)
                {
                    // A face already in the plane: kept as it is, and the cut needs no face of its own if it faces the same way
                    if (polygon.All(p => Math.Abs(n.Dot(p) - c) <= eps))
                    {
                        next.Add((normal, polygon));
                        closed |= normal.Dot(n) > 0;
                        continue;
                    }
                    var kept = new List<Vector3D>(polygon.Count + 1);
                    for (int i = 0; i < polygon.Count; i++)
                    {
                        Vector3D p = polygon[i], q = polygon[(i + 1) % polygon.Count];
                        double dp = n.Dot(p) - c, dq = n.Dot(q) - c;
                        if (dp <= eps)
                        {
                            kept.Add(p);
                            if (dp >= -eps)
                            {
                                cap.Add(p);
                            }
                        }
                        if ((dp < -eps && dq > eps) || (dp > eps && dq < -eps))
                        {
                            Vector3D x = p + (q - p) * (dp / (dp - dq));
                            kept.Add(x);
                            cap.Add(x);
                        }
                    }
                    if (kept.Count >= 3)
                    {
                        next.Add((normal, kept));
                    }
                }
                if (!closed && Closed(cap, n, eps) is { } lid)
                {
                    next.Add((n, lid));
                }
                polygons = next;
                if (polygons.Count < 4)
                {
                    return null;
                }
            }
            return polygons;
        }

        // The points on a cut's plane as a polygon facing along its normal, or null if they don't make one
        private static List<Vector3D>? Closed(List<Vector3D> points, in Vector3D normal, double eps)
        {
            var unique = new List<Vector3D>(points.Count);
            foreach (Vector3D p in points)
            {
                if (!unique.Any(q => (q - p).Magnitude <= 10 * eps))
                {
                    unique.Add(p);
                }
            }
            if (unique.Count < 3)
            {
                return null;
            }
            Vector3D centre = new(unique.Average(static p => p.X), unique.Average(static p => p.Y), unique.Average(static p => p.Z));
            Vector3D seed = Math.Abs(normal.X) < 0.6 ? new Vector3D(1, 0, 0) : new Vector3D(0, 1, 0);
            Vector3D u = normal.Cross(seed);
            u *= 1 / u.Magnitude;
            Vector3D v = normal.Cross(u);
            return [.. unique.OrderBy(p => Math.Atan2((p - centre).Dot(v), (p - centre).Dot(u)))];
        }
    }
}
