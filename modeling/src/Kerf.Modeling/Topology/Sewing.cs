using System.Globalization;
using Kerf.Construction;
using Kerf.Healing;
using Kerf.Measurement;

namespace Kerf.Modeling;

/// <summary>
/// What <see cref="Operations.Enclose(IEnumerable{IShape}, EncloseOptions?)"/>, <see cref="Operations.Sew"/> and
/// <see cref="Operations.Openings"/> share: faces sewn within a tolerance, every gap the sewing closed past the faces' own
/// tolerances measured, and the free edges grouped into openings (decisions 94501 to 94505).
/// </summary>
internal static class Sewing
{
    /// <summary>
    /// The faces sewn: the sewn shape, the kernel's history, each edge's faces (a seam's face twice), and the free edges (on
    /// one face only, degenerate edges left out), in the sewn shape's order.
    /// </summary>
    internal sealed record Sewn(Shape Shape, ShapeHistory History, Dictionary<Shape, List<Face>> FacesOf, List<Shape> Free);

    /// <summary>
    /// <paramref name="faces"/> sewn within <paramref name="tolerance"/> (the kernel's <c>HealingOperations.Sew</c>), the
    /// gaps closed past the faces' own tolerances raised as one warning (<see cref="ModelingDiagnostics.EncloseToleranceRaised"/>).
    /// </summary>
    internal static Sewn Sew(List<Face> faces, double tolerance, bool checkResult, string what)
    {
        var sewing = Failures.Get(HealingOperations.Sew(faces.Select(f => (Shape)f), new SewOptions { Tolerance = tolerance, CheckResult = checkResult }), () => what);
        var sewn = sewing.Shape;
        var facesOf = new Dictionary<Shape, List<Face>>(ShapeComparer.Same);
        var order = new List<Shape>();
        foreach (var face in sewn.SubShapes<Face>())
            foreach (var edge in face.SubShapes<Edge>())
            {
                if (edge.IsDegenerate)
                    continue;
                if (!facesOf.TryGetValue(edge, out var list))
                {
                    facesOf[edge] = list = [];
                    order.Add(edge);
                }
                list.Add(face);
            }
        var result = new Sewn(sewn, sewing.History, facesOf, [.. order.Where(e => facesOf[e].Count == 1)]);
        if (GapsClosed(faces, result, tolerance) is { } warning)
            WarningLog.Raise(warning);
        return result;
    }

    /// <summary>
    /// The indexes of the faces given that the sewing left out of what it made: a face given twice, or lying on another
    /// (decision 94501). The kernel's sewing drops such a face without a word.
    /// </summary>
    internal static List<int> Dropped(Sewn sewn, List<Face> given)
    {
        var present = new HashSet<Shape>(sewn.Shape.SubShapes<Face>().Select(f => (Shape)f), ShapeComparer.Same);
        // A face whose every image in the result is already an earlier face's was merged into it: a copy
        var claimed = new HashSet<Shape>(ShapeComparer.Same);
        var dropped = new List<int>();
        for (int i = 0; i < given.Count; i++)
        {
            var images = sewn.History.Modified(given[i]);
            var kept = (images.Count > 0 ? images : new[] { (Shape)given[i] }).Where(present.Contains).ToList();
            if (kept.Count == 0 || kept.All(claimed.Contains))
                dropped.Add(i);
            else
                claimed.UnionWith(kept);
        }
        return dropped;
    }

    // ---- Gaps closed ----

    /// <summary>
    /// The edges the sewing made of two or more given edges further apart than their own tolerances allow (decision 94502):
    /// one warning, the sewn edges its shapes, with the largest gap, where, and the tolerance it was over; or null.
    /// </summary>
    /// <remarks>
    /// Two edges each within its tolerance of the same curve may be the sum of their tolerances apart, so that sum (of the
    /// two largest, where more were sewn into one) is what the faces allow. Every sewn edge whose sources might be further
    /// apart than that is measured: the sewn edge's own tolerance and its vertices' bound the gap from above (the sewing
    /// raises them to cover what it closed), so where they are within what the faces allow, nothing can be past it.
    /// Elsewhere each source is measured from 17 points along the sewn edge, ends included.
    /// </remarks>
    private static Diagnostic? GapsClosed(List<Face> faces, Sewn sewn, double tolerance)
    {
        var sources = new Dictionary<Shape, List<Edge>>(ShapeComparer.Same);
        var seen = new HashSet<Shape>(ShapeComparer.Same);
        foreach (var face in faces)
            foreach (var edge in face.SubShapes<Edge>())
            {
                if (edge.IsDegenerate || !seen.Add(edge))
                    continue;
                var images = sewn.History.Modified(edge);
                IEnumerable<Shape> into = images.Count > 0 ? images : sewn.FacesOf.ContainsKey(edge) ? new[] { (Shape)edge } : [];
                foreach (var image in into)
                {
                    if (!sewn.FacesOf.ContainsKey(image))
                        continue;
                    if (!sources.TryGetValue(image, out var list))
                        sources[image] = list = [];
                    if (!list.Any(e => e.IsSame(edge)))
                        list.Add(edge);
                }
            }
        var over = new List<Shape>();
        double largest = 0, allowedThere = 0;
        Point3D at = default;
        foreach (var (image, list) in sources)
        {
            if (list.Count < 2)
                continue;
            var sewnEdge = (Edge)image;
            var tolerances = list.Select(e => e.Tolerance).OrderDescending().ToList();
            double allowed = tolerances[0] + tolerances[1];
            double bound = Math.Max(sewnEdge.Tolerance, sewnEdge.SubShapes<Vertex>().Select(v => v.Tolerance).DefaultIfEmpty(0).Max());
            if (bound <= allowed)
                continue;
            var (gap, where) = Gap(sewnEdge, list);
            if (gap <= allowed)
                continue;
            over.Add(image);
            if (gap > largest)
                (largest, at, allowedThere) = (gap, where, allowed);
        }
        if (over.Count == 0)
            return null;
        return Diagnostic.Warning(ModelingDiagnostics.EncloseToleranceRaised, string.Create(CultureInfo.InvariantCulture,
                $"The sewing closed gaps past the faces' own tolerances: {over.Count} edge{(over.Count == 1 ? " was" : "s were")} sewn across a gap of up to {largest:G3} mm (at {Formatting.Point(at)}), where the edges' own tolerances allow {allowedThere:G3}. The sewn edges carry tolerances that cover it, and so does everything made from them. Within the sewing tolerance of {tolerance:G3} mm; give a smaller one to leave such gaps open."))
            .WithValue("gap", largest).WithValue("tolerance", allowedThere).WithValue("count", over.Count)
            .WithValue("x", at.X).WithValue("y", at.Y).WithValue("z", at.Z).WithShapes(over);
    }

    // The largest distance from the sewn edge's points to any of the edges sewn into it, and where
    private static (double Gap, Point3D At) Gap(Edge sewnEdge, List<Edge> sources)
    {
        double largest = 0;
        Point3D at = default;
        foreach (var p in Samples(sewnEdge, 17))
            foreach (var source in sources)
            {
                double d = DistanceTo(source, p);
                if (d > largest)
                    (largest, at) = (d, p);
            }
        return (largest, at);
    }

    // ---- Openings ----

    /// <summary>
    /// The free edges of <paramref name="sewn"/> grouped into openings, each in order round it, with its largest gap to the
    /// free edges of the other openings (decision 94503). Each edge is the given edge it was sewn from where the sewing
    /// kept it whole (a free edge is never merged with another, but may be rebuilt), so a pick on the faces given finds it.
    /// </summary>
    internal static List<Opening> Openings(Sewn sewn, List<Face> given)
    {
        var chains = Chains(sewn.Free, sewn.FacesOf);
        // Each sewn edge's sources among the given edges
        var from = new Dictionary<Shape, List<Edge>>(ShapeComparer.Same);
        var seen = new HashSet<Shape>(ShapeComparer.Same);
        foreach (var face in given)
            foreach (var edge in face.SubShapes<Edge>())
            {
                if (edge.IsDegenerate || !seen.Add(edge))
                    continue;
                var images = sewn.History.Modified(edge);
                foreach (var image in images.Count > 0 ? images : new[] { (Shape)edge })
                {
                    if (!from.TryGetValue(image, out var list))
                        from[image] = list = [];
                    list.Add(edge);
                }
            }
        Edge Given(Shape sewnEdge) =>
            from.TryGetValue(sewnEdge, out var sources) && sources.Count == 1 && sewn.History.Modified(sources[0]).Count <= 1 ? sources[0] : (Edge)sewnEdge;
        var openings = new List<Opening>(chains.Count);
        for (int i = 0; i < chains.Count; i++)
        {
            var (edges, closed) = chains[i];
            Wire? loop = null;
            if (closed && Wire.FromEdges(edges.Select(Given)).TryGetValue(out var wire))
                loop = wire;
            var others = chains.Where((_, j) => j != i).SelectMany(c => c.Edges).Select(e => (Edge)e).ToList();
            double? gap = null;
            Point3D? gapAt = null;
            if (others.Count > 0)
            {
                var boxes = others.Select(e => e.Bounds().TryGetValue(out var b) ? b : (BoundingBox?)null).ToList();
                double largest = -1;
                Point3D where = default;
                foreach (var edge in edges)
                    foreach (var p in Samples((Edge)edge, 9))
                    {
                        // The nearest other free edge: the boxes first, nearest first, until no box is nearer than found
                        double nearest = double.PositiveInfinity;
                        foreach (var k in Enumerable.Range(0, others.Count).OrderBy(k => BoxDistance(boxes[k], p)))
                        {
                            if (BoxDistance(boxes[k], p) >= nearest)
                                break;
                            nearest = Math.Min(nearest, DistanceTo(others[k], p));
                        }
                        if (nearest > largest)
                            (largest, where) = (nearest, p);
                    }
                gap = largest;
                gapAt = where;
            }
            openings.Add(new Opening([.. edges.Select(Given)], loop, gap, gapAt));
        }
        return openings;
    }

    /// <summary>
    /// The free edges walked into chains, each in order: from an edge on to the one free edge at its end not yet taken;
    /// where more than one is there (two openings touching at a vertex), the one reached by turning about the vertex across
    /// the faces from the edge's own face. A chain that comes back to its start is closed; one that stops is open, walked
    /// back from its start too.
    /// </summary>
    internal static List<(List<Shape> Edges, bool Closed)> Chains(IReadOnlyList<Shape> free, Dictionary<Shape, List<Face>> facesOf)
    {
        var at = new Dictionary<Shape, List<Shape>>(ShapeComparer.Same);
        foreach (var edge in free)
            foreach (var v in Ends(edge))
            {
                if (!at.TryGetValue(v, out var list))
                    at[v] = list = [];
                if (!list.Any(e => e.IsSame(edge)))
                    list.Add(edge);
            }
        var used = new HashSet<Shape>(ShapeComparer.Same);
        var chains = new List<(List<Shape>, bool)>();
        foreach (var start in free)
        {
            if (!used.Add(start))
                continue;
            var (first, last) = EndVertices(start);
            if (first.IsSame(last))
            {
                chains.Add(([start], true));
                continue;
            }
            var chain = new List<Shape> { start };
            bool branched = false;
            bool closed = Walk(start, last, first, chain, used, at, facesOf, append: true, ref branched);
            if (!closed)
                Walk(start, first, last, chain, used, at, facesOf, append: false, ref branched);
            chains.Add((chain, closed && !branched));
        }
        return chains;
    }

    // Walks on from edge across vertex v until back at stop (closed: true) or no free edge goes on
    private static bool Walk(Shape edge, Shape v, Shape stop, List<Shape> chain, HashSet<Shape> used, Dictionary<Shape, List<Shape>> at,
                             Dictionary<Shape, List<Face>> facesOf, bool append, ref bool branched)
    {
        var current = edge;
        while (true)
        {
            if (v.IsSame(stop))
                return true;
            var candidates = at[v].Where(e => !used.Contains(e)).ToList();
            if (candidates.Count == 0)
                return false;
            Shape next;
            if (candidates.Count == 1)
                next = candidates[0];
            else if (Turned(current, v, facesOf, candidates) is { } turned)
                next = turned;
            else
            {
                // The faces don't say which way: taken in the order found, and the chain no one loop
                next = candidates[0];
                branched = true;
            }
            used.Add(next);
            if (append)
                chain.Add(next);
            else
                chain.Insert(0, next);
            var (a, b) = EndVertices(next);
            v = a.IsSame(v) ? b : a;
            current = next;
        }
    }

    // The free edge reached from edge by turning about v across the faces, from the edge's own face, or null where the faces
    // there don't make a fan (a seam, a face meeting v twice)
    private static Shape? Turned(Shape edge, Shape v, Dictionary<Shape, List<Face>> facesOf, List<Shape> candidates)
    {
        var e = edge;
        var face = facesOf[edge][0];
        for (int i = 0; i < 64; i++)
        {
            var others = face.SubShapes<Edge>().Where(x => !x.IsDegenerate && !x.IsSame(e) && Ends(x).Any(w => w.IsSame(v)))
                             .Select(x => (Shape)x).Distinct(ShapeComparer.Same).ToList();
            if (others.Count != 1)
                return null;
            var next = others[0];
            if (candidates.Any(c => c.IsSame(next)))
                return next;
            if (!facesOf.TryGetValue(next, out var faces))
                return null;
            var across = faces.Where(f => !f.IsSame(face)).ToList();
            if (across.Count != 1)
                return null;
            (e, face) = (next, across[0]);
        }
        return null;
    }

    private static IEnumerable<Shape> Ends(Shape edge) => edge.SubShapes<Vertex>().Select(v => (Shape)v);

    private static (Shape First, Shape Last) EndVertices(Shape edge)
    {
        var vertices = edge.SubShapes<Vertex>().ToList();
        return vertices.Count == 1 ? (vertices[0], vertices[0]) : (vertices[0], vertices[^1]);
    }

    // ---- Measuring ----

    /// <summary>Points along an edge at even steps of its curve's parameter, ends included.</summary>
    internal static IEnumerable<Point3D> Samples(Edge edge, int count)
    {
        if (!edge.TryGetCurve(out var curve, out var range) || curve is null)
            yield break;
        for (int i = 0; i < count; i++)
            yield return curve.Evaluate(range.Minimum + (range.Maximum - range.Minimum) * i / (count - 1));
    }

    internal static double DistanceTo(Edge edge, Point3D p) =>
        MeasureOperations.Distance(edge, ShapeFactory.VertexAt(p)).TryGetValue(out var d) ? d.Value : double.PositiveInfinity;

    private static double BoxDistance(BoundingBox? box, Point3D p)
    {
        if (box is not { } b)
            return 0;
        double dx = Math.Max(0, Math.Max(b.Minimum.X - p.X, p.X - b.Maximum.X));
        double dy = Math.Max(0, Math.Max(b.Minimum.Y - p.Y, p.Y - b.Maximum.Y));
        double dz = Math.Max(0, Math.Max(b.Minimum.Z - p.Z, p.Z - b.Maximum.Z));
        return Math.Sqrt(dx * dx + dy * dy + dz * dz);
    }
}

/// <summary>Runs of edges followed from one picked edge (decision 94505).</summary>
internal static class Chains
{
    /// <summary>
    /// The edges of <paramref name="shape"/> that carry on from <paramref name="picked"/> smoothly, in order: at each end the
    /// one edge there (other than those taken) whose tangent leaving the vertex is within <paramref name="tolerance"/>
    /// radians of the last edge's tangent arriving at it. It stops where no edge does or more than one does, or where it
    /// comes back to its start.
    /// </summary>
    internal static List<Edge> Tangent(Shape shape, Edge picked, double tolerance)
    {
        var at = new Dictionary<Shape, List<Edge>>(ShapeComparer.Same);
        foreach (var edge in shape.SubShapes<Edge>())
        {
            if (edge.IsDegenerate)
                continue;
            foreach (var v in edge.SubShapes<Vertex>())
            {
                if (!at.TryGetValue(v, out var list))
                    at[v] = list = [];
                if (!list.Any(e => e.IsSame(edge)))
                    list.Add(edge);
            }
        }
        // The picked edge as the shape holds it
        var start = at.Values.SelectMany(l => l).FirstOrDefault(e => e.IsSame(picked));
        if (start.IsDefault)
            return [picked];   // degenerate: a chain of itself
        var chain = new List<Edge> { start };
        var vertices = start.SubShapes<Vertex>().ToList();
        if (vertices.Count < 2)
            return chain;   // closed on itself
        var used = new HashSet<Shape>(ShapeComparer.Same) { start };
        var first = vertices[0];
        var last = vertices[^1];
        if (!On(start, last, first, chain, used, at, tolerance, append: true))
            On(start, first, last, chain, used, at, tolerance, append: false);
        return chain;
    }

    // Goes on from edge across v until back at stop (true) or no single smooth edge goes on
    private static bool On(Edge edge, Vertex v, Vertex stop, List<Edge> chain, HashSet<Shape> used, Dictionary<Shape, List<Edge>> at,
                           double tolerance, bool append)
    {
        var current = edge;
        while (true)
        {
            if (v.IsSame(stop))
                return true;
            if (Leaving(current, v) is not { } arriving)
                return false;
            arriving = -arriving;
            Edge? next = null;
            int smooth = 0;
            foreach (var candidate in at[v])
            {
                if (candidate.IsSame(current) || Leaving(candidate, v) is not { } leaving)
                    continue;
                if (arriving.AngleTo(leaving).Radians <= tolerance)
                {
                    smooth++;
                    next = candidate;
                }
            }
            if (smooth != 1 || next is not { } found || used.Contains(found))
                return false;
            used.Add(found);
            if (append)
                chain.Add(found);
            else
                chain.Insert(0, found);
            var ends = found.SubShapes<Vertex>().ToList();
            if (ends.Count < 2)
                return false;
            v = ends[0].IsSame(v) ? ends[^1] : ends[0];
            current = found;
        }
    }

    // The unit tangent of edge leaving vertex v, or null where it has none there
    private static Vector3D? Leaving(Edge edge, Vertex v)
    {
        if (!edge.TryGetCurve(out var curve, out var range) || curve is null)
            return null;
        var p = v.Point;
        double t0 = range.Minimum, t1 = range.Maximum;
        bool atStart = curve.Evaluate(t0).DistanceTo(p) <= curve.Evaluate(t1).DistanceTo(p);
        var d = curve.Derivative(atStart ? t0 : t1, 1);
        if (d.Magnitude < 1e-12)
            return null;
        return (atStart ? d : -d) / d.Magnitude;
    }
}
