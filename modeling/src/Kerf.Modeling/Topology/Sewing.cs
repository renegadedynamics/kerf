using System.Globalization;
using Kerf.Construction;
using Kerf.Healing;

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
    /// gaps closed past the faces' own tolerances raised as one warning (<see cref="ModelingDiagnostics.SewToleranceRaised"/>),
    /// and a sewn edge lying further from its own faces than its tolerance says given a tolerance that covers it (the kernel's
    /// <c>HealingOperations.RaiseTolerances</c>, decision 96001), the history running from the faces given to what is returned.
    /// </summary>
    internal static Sewn Sew(List<Face> faces, double tolerance, bool checkResult, string what)
    {
        var sewing = Failures.Get(HealingOperations.Sew(faces.Select(f => (Shape)f), new SewOptions { Tolerance = tolerance, CheckResult = checkResult }), () => what);
        var result = Indexed(sewing.Shape, sewing.History);
        var (warning, raises) = GapsClosed(faces, result, tolerance);
        if (raises.Count > 0)
        {
            // Raised in a new shape sharing what didn't change (the sewn shape is the kernel's, but frozen as any); its history
            // after the sewing's, so a face or edge given still finds what it became
            var raised = Failures.Get(HealingOperations.RaiseTolerances(result.Shape, raises.Select(r => ((Shape)r.Edge, r.Tolerance))), () => what);
            var report = raised.Shape.Validate();
            if (!report.IsValid)
                throw Failures.Failed([Diagnostic.Error(ModelingDiagnostics.SewInconsistent, string.Create(CultureInfo.InvariantCulture,
                        $"The sewn shape, with {raises.Count} edge tolerance{(raises.Count == 1 ? "" : "s")} raised to cover how far the edges lie from their faces, isn't valid; the kernel's check follows."))
                    .WithShapes([raised.Shape]), report.ToDiagnostic("The sewn shape")]);
            result = Indexed(raised.Shape, result.History.Then(raised.History));
            warning = warning!.WithShapes([.. warning!.Shapes.Select(e => raised.History.Modified(e) is [var now] ? now : e)]);
        }
        if (warning is not null)
            WarningLog.Raise(warning);
        return result;
    }

    // The sewn shape with each edge's faces (a seam's face twice) and its free edges (on one face, degenerate edges left out)
    private static Sewn Indexed(Shape sewn, ShapeHistory history)
    {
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
        return new Sewn(sewn, history, facesOf, [.. order.Where(e => facesOf[e].Count == 1)]);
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
    /// The edges the sewing made of two or more given edges further apart than their own tolerances allow (decisions 94502,
    /// 94507): one warning, the sewn edges its shapes, with the largest gap, where, and the tolerance it was over; or null.
    /// With it, the raises: each such edge lying further from its own faces than its tolerance says (decision 94509's
    /// measure), with the tolerance that states it (decision 96002).
    /// </summary>
    /// <remarks>
    /// Two edges each within its tolerance of the same curve may be the sum of their tolerances apart, so that sum (of the
    /// two largest, where more were sewn into one) is what the faces allow. Every sewn edge made of two or more given edges
    /// is measured, each source from every other and the sewn edge from each source (<see cref="SewingGaps.Largest"/>):
    /// the sewn edge's tolerance is no bound, as the sewing may leave a feature of one source (a bump between the sewn
    /// edge's points) further off than it.
    /// </remarks>
    private static (Diagnostic? Warning, List<(Edge Edge, double Tolerance)> Raises) GapsClosed(List<Face> faces, Sewn sewn, double tolerance)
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
        var gaps = new Dictionary<Shape, double>(ShapeComparer.Same);
        double largest = 0, allowedThere = 0;
        bool capped = false;
        Point3D at = default;
        foreach (var (image, list) in sources)
        {
            if (list.Count < 2)
                continue;
            var sewnEdge = (Edge)image;
            var tolerances = list.Select(e => e.Tolerance).OrderDescending().ToList();
            double allowed = tolerances[0] + tolerances[1];
            var (gap, where, cut) = Gap(sewnEdge, list);
            capped |= cut;
            if (gap <= allowed)
                continue;
            over.Add(image);
            gaps[image] = gap;
            if (gap > largest)
                (largest, at, allowedThere) = (gap, where, allowed);
        }
        var raises = new List<(Edge Edge, double Tolerance)>();
        if (over.Count == 0)
            return (null, raises);
        // Where a sewn edge's tolerance is less than the gap it closed, the result itself is checked (decision 94509): its
        // edge against its own faces. Within its tolerance (or near a vertex, the vertex's), the solid is consistent and the
        // gap is how far the sewing moved the shape from the faces given, within the tolerance asked. Past it, the edge's
        // tolerance is raised to state how far it lies (decision 96002): 1.1 times its largest distance from its faces, at
        // most the tolerance asked; refused only where that distance is past the tolerance asked, or not known in full
        double farthest = 0;
        foreach (var e in over.Where(e => ((Edge)e).Tolerance < gaps[e]))
        {
            var edge = (Edge)e;
            var own = sewn.FacesOf[e];
            // How far past what it may be each point is: the edge's tolerance, or near a vertex (within its tolerance) the
            // vertex's, as the kernel's validity check reads them; the faces measured as their surfaces where planar
            var vertices = edge.SubShapes<Vertex>().Select(v => (v.Point, v.Tolerance)).ToList();
            var surfaces = own.Select(SurfaceDistance).ToList();   // the kernel's face distance would read 0 on the face's own edge
            double Allowed(Point3D p) => vertices.Where(v => v.Point.DistanceTo(p) <= v.Tolerance).Select(v => v.Tolerance).Append(edge.Tolerance).Max();
            var (past, where, cut) = SewingGaps.Largest(edge, p => surfaces.Max(d => d(p)) - Allowed(p));
            capped |= cut;
            if (!(past > 0))
                continue;
            // Off its faces past its tolerance: how far it lies anywhere along it, ends included, is what it must state
            var (distance, at2, cut2) = SewingGaps.Largest(edge, p => surfaces.Max(d => d(p)));
            if (cut2 || !(distance <= tolerance))
            {
                double off = cut2 ? Math.Max(distance, past + Allowed(where)) : distance;
                var point = cut2 ? where : at2;
                throw Failures.Failed([Diagnostic.Error(ModelingDiagnostics.SewInconsistent, string.Create(CultureInfo.InvariantCulture,
                        $"The sewing made an edge {(cut2 ? "at least " : "")}{off:G3} mm from its own faces (at {Formatting.Point(point)}), past the {edge.Tolerance:G3} it states, {(cut2 ? "and it has too many spans to measure in full, so no tolerance known to cover it can be given" : $"and past the sewing tolerance of {tolerance:G3} mm asked, so its tolerance isn't raised to cover it")}: the result would understate its tolerance, so it isn't returned. It closed a gap of {gaps[e]:G3} there; give a smaller sewing tolerance to leave it open, or make the faces meet."))
                    .WithValue("distance", off).WithValue("tolerance", edge.Tolerance).WithValue("gap", gaps[e]).WithValue("capped", cut2 ? 1 : 0)
                    .WithValue("x", point.X).WithValue("y", point.Y).WithValue("z", point.Z).WithShapes([e, .. own.Select(f => (Shape)f)])]);
            }
            raises.Add((edge, Math.Min(Margin * distance, tolerance)));
            farthest = Math.Max(farthest, distance);
        }
        string raisedText = raises.Count == 0 ? "" : string.Create(CultureInfo.InvariantCulture,
            $" {raises.Count} of them lay further from their own faces than the tolerance the sewing gave them, up to {farthest:G3} mm: their tolerances were raised to state it (to {raises.Max(r => r.Tolerance):G3} mm at most, {Margin} times the distance within the tolerance asked). A raised tolerance is a wider fuzz: Booleans and checks treat anything within it of those edges as touching them.");
        return (Diagnostic.Warning(ModelingDiagnostics.SewToleranceRaised, string.Create(CultureInfo.InvariantCulture,
                $"The sewing closed gaps past the faces' own tolerances: {over.Count} edge{(over.Count == 1 ? " was" : "s were")} sewn across a gap of {(capped ? "at least" : "up to")} {largest:G3} mm (at {Formatting.Point(at)}), where the edges' own tolerances allow {allowedThere:G3}, so the result departs from the faces given by {(capped ? "at least" : "up to")} that, within the sewing tolerance of {tolerance:G3} mm asked.{raisedText} {(capped ? "An edge had too many spans to sample each fully, so the figure is a least value, and the sewn edges were measured against their faces only at the points sampled." : "Each sewn edge lies within its own tolerance of its faces (checked).")} Give a smaller sewing tolerance to leave such gaps open."))
            .WithValue("gap", largest).WithValue("tolerance", allowedThere).WithValue("count", over.Count).WithValue("capped", capped ? 1 : 0)
            .WithValue("raised", raises.Count).WithValue("distance", farthest).WithValue("raised-tolerance", raises.Count == 0 ? 0 : raises.Max(r => r.Tolerance))
            .WithValue("x", at.X).WithValue("y", at.Y).WithValue("z", at.Z).WithShapes(over), raises);
    }

    // The margin a raised tolerance carries over the distance measured (decision 93202's, ACT's): the measure samples and
    // refines, so it can fall a little short of the true largest distance
    private const double Margin = 1.1;

    // The distance from a point to a face's surface (untrimmed): to its plane in closed form, else the surface's nearest
    // point by projection. Not the kernel's distance to the face: that counts the face's own boundary edges, so an edge's
    // points would always be at 0 from it (review 2); infinite where the projection finds nothing, which refuses
    internal static Func<Point3D, double> SurfaceDistance(Face face)
    {
        if (face.TryGetPlane(out var plane))
        {
            var o = plane.Origin;
            var n = plane.Axis.Direction;
            return p => Math.Abs((p - o).Dot(new Vector3D(n.X, n.Y, n.Z)));
        }
        if (face.TryGetSurface(out var surface))
            return p => surface.TryProjectNearest(p, out var nearest) ? nearest.Distance : double.PositiveInfinity;
        return _ => double.PositiveInfinity;
    }

    // The largest distance between the edges sewn into one, each from every other, and from the sewn edge to each, and where
    private static (double Gap, Point3D At, bool Capped) Gap(Edge sewnEdge, List<Edge> sources)
    {
        double largest = 0;
        bool capped = false;
        Point3D at = default;
        var all = sources.Any(s => s.IsSame(sewnEdge)) ? sources : [sewnEdge, .. sources];
        foreach (var from in all)
            foreach (var to in all)
            {
                if (from.IsSame(to))
                    continue;
                var (gap, where, cut) = Directed(from, to);
                capped |= cut;
                if (gap > largest)
                    (largest, at) = (gap, where);
            }
        return (largest, at, capped);
    }

    // The farthest a point of one edge is from another: for two lines, at an end of the first (the distance from a point
    // moving along a line to a segment is convex); otherwise measured
    private static (double, Point3D, bool) Directed(Edge from, Edge to)
    {
        if (from.GeometryKind == GeometryKind.Line && to.GeometryKind == GeometryKind.Line)
        {
            Point3D a = from.StartPoint(), b = from.EndPoint();
            double da = SewingGaps.DistanceTo(to, a), db = SewingGaps.DistanceTo(to, b);
            return da >= db ? (da, a, false) : (db, b, false);
        }
        var target = new SewingGaps.EdgeDistance(to);
        return SewingGaps.Largest(from, target.To);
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
        var position = new Dictionary<Shape, int>(ShapeComparer.Same);
        for (int k = 0; k < sewn.Free.Count; k++)
            position[sewn.Free[k]] = k;
        var index = new SewingGaps.EdgeIndex([.. sewn.Free.Select(e => (Edge)e)]);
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
            // The nearest other free edge: another opening's, or where there is none, this one's own others (a slit's far
            // side); each point's distance to it, its largest over the opening's edges measured (decision 94507)
            var mine = new HashSet<int>(edges.Select(e => position[e]));
            bool alone = chains.Count == 1;
            double? gap = null;
            Point3D? gapAt = null;
            if (!(alone && edges.Count == 1))
            {
                double largest = 0;
                Point3D where = default;
                foreach (var edge in edges)
                {
                    int self = position[edge];
                    var (g, p, _) = SewingGaps.Largest((Edge)edge, q => index.Nearest(q, k => k == self || (!alone && mine.Contains(k))));
                    if (g > largest || where == default)
                        (largest, where) = (g, p);
                }
                if (double.IsFinite(largest))
                    (gap, gapAt) = (largest, where);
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
