// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Fillets;

/// <summary>
/// The limit a face that's a convex polygon of straight edges sets, where it isn't a strip with a far side parallel to the edge (unit
/// 18D): a prism's top, a triangle's or a hexagon's. Each selected edge on it steps its contact line in, by its contact for each unit of
/// size, and what's left of the face is the polygon less the strip from each such edge to its contact line. Past the size where nothing
/// is left, a contact line lies off the face wherever the others allow it, so no tangent fillet fits; at it, the face goes to a point or
/// a line. One edge alone: the face's furthest vertex from it. A whole loop of a polygon with a circle inside it touching every side, at
/// one angle: that circle's radius. A strip with a far side is <see cref="Width"/>'s, as it was.
/// </summary>
internal static partial class FilletLimits
{
    /// <summary>What a polygon allows: the size at which nothing of it is left, how closely the shape knows that, in length on the face,
    /// and the fastest and slowest of the contacts on it for each unit of size.</summary>
    private readonly record struct PolygonFit(double Limit, double Tolerance, double Fastest, double Slowest, IReadOnlyList<Edge> Edges);

    /// <summary>How one size stands against the convex polygons beside these edges that an inset (unit 18C) says nothing of: null where
    /// none gives a limit.</summary>
    private static Fit? Polygons(Neighbours neighbours, Dictionary<Shape, Corner> corners, double size, Func<Corner, double> contactPerSize, HashSet<Shape> judged)
    {
        var byFace = new Dictionary<Shape, List<(Corner Corner, Side Side)>>(ShapeHasher.Instance);
        foreach ((Corner corner, Side side) in Sides(corners.Values))
        {
            // Every selected edge on a face that isn't four-sided, with a width or not: what's left of a polygon is a question of all
            // its strips together, of which a width between two parallel edges is one. One rule: where the inset gave the face's limit,
            // that's it; this is for the convex faces it says nothing of
            if ((side.Width is null || neighbours.Edges(side.Face).Count != 4) && corner.IsConvex && !judged.Contains(side.Face) && neighbours.Normal(side.Face) is not null)
            {
                if (!byFace.TryGetValue(side.Face, out List<(Corner, Side)>? list))
                {
                    byFace[side.Face] = list = [];
                }
                list.Add((corner, side));
            }
        }
        if (byFace.Count == 0)
        {
            return null;
        }
        double? largest = null;
        double band = 0;
        bool atLimit = false;
        var over = new List<Edge>();
        var at = new List<Edge>();
        foreach (List<(Corner Corner, Side Side)> sides in byFace.Values)
        {
            Cancellation.ThrowIfRequested();
            Face face = sides[0].Side.Face;

            if (Polygon(neighbours, face, sides, contactPerSize) is not { } polygon)
            {
                continue;
            }
            if (polygon.Limit < (largest ?? double.MaxValue))
            {
                largest = polygon.Limit;
                band = polygon.Tolerance / polygon.Fastest;
            }
            if ((size - polygon.Limit) * polygon.Slowest > polygon.Tolerance)
            {
                over.AddRange(polygon.Edges.Where(e => !over.Any(o => o.IsSame(e))));
            }
            if (Math.Abs(size - polygon.Limit) * polygon.Fastest <= polygon.Tolerance)
            {
                atLimit = true;
                at.AddRange(polygon.Edges.Where(e => !at.Any(a => a.IsSame(e))));
            }
        }
        if (largest is not { } limit)
        {
            return null;
        }
        double rounded = Math.Round(limit, 9);
        return new Fit(rounded > 0 ? rounded : limit, over.Count > 0, atLimit && over.Count == 0, over, band, At: at);
    }

    private static PolygonFit? Polygon(Neighbours neighbours, Face face, List<(Corner Corner, Side Side)> selected, Func<Corner, double> contactPerSize)
    {
        Direction3D normal = neighbours.Normal(face)!.Value;
        IReadOnlyCollection<Edge> edges = neighbours.Edges(face);
        if (face.AllWires().Length != 1 || edges.Count < 3 || edges.Any(e => Tool.Degenerated(e) || new EdgeCurveAdaptor(e).GetType() != CurveKind.Line))
        {
            return null;
        }
        Vertex[] vertices = [.. face.AllVertices()];
        if (vertices.Length != edges.Count)
        {
            return null;
        }

        // In the face's plane, round the centre: a convex polygon is its vertices in order of angle
        Point3D origin = Tool.Pnt(vertices[0]);
        Vector3D u = new Vector3D(origin, Tool.Pnt(vertices[1]));
        Vector3D x = u - new Vector3D(normal) * u.Dot(new Vector3D(normal));
        if (x.Magnitude <= Tolerance)
        {
            return null;
        }
        x *= 1 / x.Magnitude;
        Vector3D y = new Vector3D(normal).Crossed(x);
        (double X, double Y) Flat(in Point3D p) => (new Vector3D(origin, p).Dot(x), new Vector3D(origin, p).Dot(y));
        (double X, double Y)[] flat = [.. vertices.Select(v => Flat(Tool.Pnt(v)))];
        double cx = flat.Average(static p => p.X), cy = flat.Average(static p => p.Y);
        int[] order = [.. Enumerable.Range(0, flat.Length).OrderBy(i => Math.Atan2(flat[i].Y - cy, flat[i].X - cx))];
        int[] place = new int[order.Length];
        for (int i = 0; i < order.Length; i++)
        {
            place[order[i]] = i;
        }

        // Each edge joins two vertices next to each other in that order, and every turn is the same way: it's the face's own outline
        double tolerance = Math.Max(Tolerance, Tool.Tolerance(face));
        foreach (Edge edge in edges)
        {
            Vertex[] ends = [.. edge.AllVertices()];
            int a = Array.FindIndex(vertices, v => v.IsSame(ends[0])), b = ends.Length == 2 ? Array.FindIndex(vertices, v => v.IsSame(ends[1])) : -1;
            if (a < 0 || b < 0 || !Next(place[a], place[b], order.Length))
            {
                return null;
            }
            tolerance = Math.Max(tolerance, Tool.Tolerance(edge));
            foreach (Vertex vertex in ends)
            {
                tolerance = Math.Max(tolerance, Tool.Tolerance(vertex));
            }
        }
        (double X, double Y)[] outline = [.. order.Select(i => flat[i])];
        int n = outline.Length;
        for (int i = 0; i < n; i++)
        {
            (double X, double Y) p = outline[i], q = outline[(i + 1) % n], r = outline[(i + 2) % n];
            double turn = (q.X - p.X) * (r.Y - q.Y) - (q.Y - p.Y) * (r.X - q.X);
            if (turn < -tolerance * Math.Max(Math.Sqrt((q.X - p.X) * (q.X - p.X) + (q.Y - p.Y) * (q.Y - p.Y)), 1))
            {
                return null;
            }
        }

        // Past each edge that isn't selected, the next face turns away, by more than ChFi3d calls tangent, as for a strip's far side:
        // where it doesn't, the fillet carries on over it, a ball touching that face instead (decision 1899)
        foreach (Edge edge in edges)
        {
            if (selected.Any(s => s.Corner.Edge.IsSame(edge)))
            {
                continue;
            }
            Face[] beyond = [.. neighbours.Faces(edge).Where(f => !f.IsSame(face))];
            if (beyond.Length != 1 || neighbours.Normal(beyond[0]) is not { } next || next.Dot(normal) >= 1 - 1e-9)
            {
                return null;
            }
            bool wellApart = next.Dot(normal) < WellApart && Tool.Continuity(edge, face, beyond[0]) == Continuity.C0;
            if (!wellApart && Kerf.Engine.Fillets.ChFi3d.IsTangentFaces(edge, face, beyond[0]))
            {
                return null;
            }
        }

        // Each selected edge's strip, as a half-plane its contact line bounds: inward from the edge, by its contact for each unit of size
        var strips = new List<(double Nx, double Ny, double D, double Contact)>();
        foreach ((Corner corner, Side side) in selected)
        {
            (double X, double Y) start = Flat(corner.Start);
            double nx = new Vector3D(side.Inward).Dot(x), ny = new Vector3D(side.Inward).Dot(y);
            strips.Add((nx, ny, nx * start.X + ny * start.Y, contactPerSize(corner)));
        }
        if (strips.Any(static s => !(s.Contact > 0)))
        {
            return null;
        }

        // The size where nothing is left: what's left only shrinks as the size grows, so halving the interval finds it, to the last bit
        double high = strips.Min(s => outline.Max(p => s.Nx * p.X + s.Ny * p.Y - s.D) / s.Contact), low = 0;
        if (!(high > 0))
        {
            return null;
        }
        var buffers = new[] { new (double X, double Y)[n + strips.Count + 1], new (double X, double Y)[n + strips.Count + 1] };
        for (int i = 0; i < 200 && high - low > 2e-16 * high; i++)
        {
            double middle = (low + high) / 2;
            if (Left(outline, strips, middle, buffers))
            {
                low = middle;
            }
            else
            {
                high = middle;
            }
        }
        double fastest = strips.Max(static s => s.Contact), slowest = strips.Min(static s => s.Contact);

        // A shape whose tolerance is as large as what's there to use up has no limit it knows of, as for a strip
        if ((low + high) / 2 * fastest <= tolerance)
        {
            return null;
        }
        return new PolygonFit((low + high) / 2, tolerance, fastest, slowest, Distinct(selected.Select(static s => s.Corner.Edge)));
    }

    private static bool Next(int a, int b, int n) => (a + 1) % n == b || (b + 1) % n == a;

    // Whether anything of the polygon is left with every strip of this size taken off it, clipped back and forth between two buffers
    private static bool Left((double X, double Y)[] outline, List<(double Nx, double Ny, double D, double Contact)> strips, double size, (double X, double Y)[][] buffers)
    {
        Array.Copy(outline, buffers[0], outline.Length);
        int count = outline.Length, from = 0;
        foreach ((double nx, double ny, double d, double contact) in strips)
        {
            (double X, double Y)[] source = buffers[from], kept = buffers[1 - from];
            double limit = d + size * contact;
            int left = 0;
            if (kept.Length < 2 * count)
            {
                kept = buffers[1 - from] = new (double X, double Y)[2 * count];
            }
            for (int i = 0; i < count; i++)
            {
                (double X, double Y) p = source[i], q = source[(i + 1) % count];
                double sp = nx * p.X + ny * p.Y - limit, sq = nx * q.X + ny * q.Y - limit;
                if (sp >= 0)
                {
                    kept[left++] = p;
                }
                if ((sp >= 0) != (sq >= 0))
                {
                    double t = sp / (sp - sq);
                    kept[left++] = (p.X + t * (q.X - p.X), p.Y + t * (q.Y - p.Y));
                }
            }
            if (left == 0)
            {
                return false;
            }
            (count, from) = (left, 1 - from);
        }
        return true;
    }

    // What of a convex polygon lies where nx x + ny y >= d (Sutherland and Hodgman)
    private static List<(double X, double Y)> Clip(List<(double X, double Y)> polygon, double nx, double ny, double d)
    {
        var kept = new List<(double X, double Y)>(polygon.Count + 1);
        for (int i = 0; i < polygon.Count; i++)
        {
            (double X, double Y) p = polygon[i], q = polygon[(i + 1) % polygon.Count];
            double sp = nx * p.X + ny * p.Y - d, sq = nx * q.X + ny * q.Y - d;
            if (sp >= 0)
            {
                kept.Add(p);
            }
            if ((sp >= 0) != (sq >= 0))
            {
                double t = sp / (sp - sq);
                kept.Add((p.X + t * (q.X - p.X), p.Y + t * (q.Y - p.Y)));
            }
        }
        return kept;
    }

    private static List<Edge> Distinct(IEnumerable<Edge> edges)
    {
        var distinct = new List<Edge>();
        foreach (Edge edge in edges)
        {
            if (!distinct.Any(e => e.IsSame(edge)))
            {
                distinct.Add(edge);
            }
        }
        return distinct;
    }
}
