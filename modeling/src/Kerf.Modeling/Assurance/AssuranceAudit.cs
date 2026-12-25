using System.Collections.Immutable;
using System.Globalization;
using Kerf.Measurement;

namespace Kerf.Modeling;

/// <summary>
/// <see cref="ModelShape.Verify"/>: the independent audit of an object's assurance (decision 3430). Every face figure a
/// step stated is measured again, by other code than the step's, on every knot span with every peak refined; every edge of
/// the shape gets its distance from its faces proved (decision 3434) or, where the proof doesn't settle it, measured
/// (decision 3633). Then each step's class is worked out again: a step whose claims are its edges' (a Boolean, an import)
/// takes the edges' class; a step with face figures takes them as measured again; any figure found understated is loud and
/// makes its step Unverified.
/// </summary>
internal static class AssuranceAudit
{
    // A figure stated as measured may be passed by the audit's own measure by its sampling's difference: a millionth of
    // itself, and an absolute hair (the kernel's resolution at the part's scale). Past that it is understated
    private const double Relative = 1e-6;

    internal static Result<ShapeAssurance> Verify(ModelShape model) => Failures.Try(() => Audit(model));

    private static ShapeAssurance Audit(ModelShape model)
    {
        var shape = model.Shape;
        var stated = model.Assurance;
        var faces = shape.IsEmpty ? [] : shape.SubShapes<Face>().ToList();
        double scale = Scale(shape);
        // The numeric floor (TOL's 50 ε of the largest coordinate): the rounding a point evaluated far from the origin carries
        double floor = ToleranceRule.NumericFactor * Extent(shape);

        // The edges first: the class of every step whose claims they are
        var audit = AuditEdges(shape, faces, floor);
        var edges = audit.Figures;
        // Every understated edge in one warning, the worst (by how far past its tolerance) named in its values: an imported
        // model can hold hundreds (round 2: tr9_r1001-ec.stp, 470 of 2660)
        var lying = audit.Lying;
        if (lying.Count > 0)
        {
            var worst = lying.MaxBy(e => e.Distance.Value / Math.Max(e.Tolerance, double.Epsilon))!;
            bool proved = worst.Distance.Basis == FigureBasis.AtLeast;
            string how = proved ? " (proved: a point of it is at least that far)" : " (measured)";
            string message = string.Create(CultureInfo.InvariantCulture,
                $"{lying.Count} edge(s) lie further from a face than their tolerances claim ({lying.Count(e => e.Distance.Basis == FigureBasis.AtLeast)} proved, the rest measured on every knot span); the worst lies {worst.Distance.Value:G6} mm off, past its tolerance of {worst.Tolerance:G6} mm{how}: the tolerances understate them.");
            WarningLog.Raise(Diagnostic.Warning(ModelingDiagnostics.AssuranceUnderstated, message)
                .WithValue("stated", worst.Tolerance).WithValue("found", worst.Distance.Value).WithValue("proved", proved ? 1 : 0)
                .WithValue("count", lying.Count).WithShapes([.. lying.Select(e => (Shape)e.Edge)]));
        }
        // Edges the audit couldn't prove are said, never passed over: a near-tangent section whose tolerance is its measured
        // largest to the last digits, a surface the proof doesn't model, a proof out of its budget (decision 3432)
        // (a refutation by less than the margin among them: the tolerance holds as measured, not proved)
        int unproved = edges.Count(e => e.Distance.Basis != FigureBasis.Proved && !Beyond(e, floor));
        if (unproved > 0)
            WarningLog.Raise(Diagnostic.Warning(ModelingDiagnostics.AssuranceDowngraded,
                    string.Create(CultureInfo.InvariantCulture,
                        $"{unproved} edge(s) of {edges.Length} couldn't be proved within their tolerances and were measured instead ({Reasons(edges, floor)}): they read Measured, not Proved")
                    + (audit.BudgetSpent > 0 ? string.Create(CultureInfo.InvariantCulture, $"; {audit.BudgetSpent} spent the proof's budget of {EdgeFigures.DefaultBudget} pieces a curve on a face.") : "."))
                .WithValue("edges", unproved).WithValue("budget", audit.BudgetSpent));

        // The vertices: each end of every edge's 3D curve and of its curves on its faces (a seam's two), and the interior of a
        // degenerated edge, against its vertex (rounds 3 and 4)
        var vertexAudit = AuditVertices(shape, floor);
        var gaps = vertexAudit.Beyond;
        if (gaps.Count > 0)
        {
            var worst = gaps.MaxBy(g => g.Found - g.Tolerance);
            WarningLog.Raise(Diagnostic.Warning(ModelingDiagnostics.AssuranceUnderstated,
                    string.Create(CultureInfo.InvariantCulture,
                        $"{gaps.Count} point(s) of edges lie further from their vertex than its tolerance claims, past the rounding margin; the worst {worst.Found:G6} mm from a vertex of tolerance {worst.Tolerance:G6} mm (evaluated there): the tolerances understate them."))
                .WithValue("stated", worst.Tolerance).WithValue("found", worst.Found).WithValue("proved", 0).WithValue("count", gaps.Count)
                .WithShapes([.. gaps.Select(g => (Shape)g.Vertex).Distinct(ShapeComparer.Same)]));
        }

        // A shape the kernel's check finds invalid is never more than Unverified, whatever its figures (round 3)
        bool invalid = !shape.IsEmpty && !model.IsValid;
        if (invalid)
            WarningLog.Raise(Diagnostic.Warning(ModelingDiagnostics.AssuranceInvalid,
                "The shape isn't valid by the kernel's check: its assurance is Unverified whatever its figures say."));

        var settle = new Settling(audit, gaps.Count > 0, invalid, vertexAudit.Cap);
        // Then every step, once, each with its faces measured again
        var done = new Dictionary<ShapeAssurance, ShapeAssurance>(ReferenceEqualityComparer.Instance);
        return Step(stated, faces, settle, scale, Extent(shape), done, edges);
    }

    // What the edge and vertex audit and the validity check settle: the edges' class (null where they settle nothing: none
    // audited, or some skipped), and whether the shape itself is refuted
    private sealed record Settling(EdgeAudit Edges, bool VerticesUnderstated, bool Invalid, (AssuranceClass Class, string Why)? VertexCap)
    {
        internal AssuranceClass? EdgeClass => Edges.Audited == 0 || Edges.Skipped > 0 ? null : Edges.Class;

        internal string? Unsettled => Edges.Audited == 0 ? "no edge on a face with a surface to audit"
            : Edges.Skipped > 0 ? string.Create(CultureInfo.InvariantCulture, $"{Edges.Skipped} edge(s) not audited ({Edges.SkippedWhy})")
            : null;

        internal bool Refuted => Edges.Lying.Count > 0 || VerticesUnderstated || Invalid;
    }

    // A step's assurance as audited, its inputs' before it (iteratively: histories may be thousands of steps deep)
    private static ShapeAssurance Step(ShapeAssurance root, List<Face> present, Settling settle, double scale, double extent,
                                       Dictionary<ShapeAssurance, ShapeAssurance> done, ImmutableArray<EdgeFigure> edges)
    {
        var stack = new Stack<(ShapeAssurance Step, bool Expanded)>();
        stack.Push((root, false));
        while (stack.Count > 0)
        {
            var (step, expanded) = stack.Pop();
            if (done.ContainsKey(step))
                continue;
            if (!expanded)
            {
                stack.Push((step, true));
                foreach (var input in step.Inputs)
                    if (!done.ContainsKey(input))
                        stack.Push((input, false));
                continue;
            }
            Cancellation.ThrowIfRequested();
            done[step] = Audited(step, present, settle, scale, extent, done, ReferenceEquals(step, root), ReferenceEquals(step, root) ? edges : []);
        }
        return Explained(done[root]);
    }

    // Where the class is held down by something the shape was made from, which: the shape's own reason says nothing of it, so an
    // extrusion "exact by representation" read Unverified with no word of why (decision 84503). The first input as weak, and
    // its own as weak, down to the step whose own class it is
    private static ShapeAssurance Explained(ShapeAssurance top)
    {
        if (top.Class == top.StepClass)
            return top;
        var weakest = top;
        while (weakest.StepClass != top.Class)
            weakest = weakest.Inputs.First(i => i.Class == top.Class);
        string from = ReferenceEquals(weakest.Reason, ShapeAssurance.Unstated.Reason)
            ? "a shape no step stated how it was made (a kernel shape carries no class: give the object it is from)"
            : weakest.Reason;
        return top.Verified(top.StepClass, top.Faces, top.Edges, top.Inputs, $"{top.Reason}; no surer than what it was made from: {from}");
    }

    // One step: its faces measured again, its class from them, its floor, and (for a step whose claims are its edges') the
    // edges' class; an object no step stated anything for stays Unverified, as does a step that states no figures
    private static ShapeAssurance Audited(ShapeAssurance step, List<Face> present, Settling settle, double scale, double extent,
                                          Dictionary<ShapeAssurance, ShapeAssurance> done, bool isTop, ImmutableArray<EdgeFigure> edges)
    {
        var inputs = ImmutableArray.CreateRange(step.Inputs, i => done[i]);
        if (ReferenceEquals(step, ShapeAssurance.Unstated))
            return step.Verified(AssuranceClass.Unverified, [], edges, inputs, step.Reason);   // the reason as it is, for Explained
        var faces = ImmutableArray.CreateBuilder<FaceFigure>();
        // A step whose claims are its edges' takes their class where they settle it; else it keeps its floor, and says why
        var settled = settle.EdgeClass;
        var stepClass = step.SettledByEdges && settled is { } c0 ? c0 : step.Floor;
        bool understated = false;
        foreach (var figure in step.Faces)
        {
            var again = figure;
            if (present.Any(f => Partner(f, figure.Face)) && Measure(figure) is { } raw)
            {
                // Compared as found (the stated figure already holds its own allowance); stated, if it replaces the figure, through
                // the shared allowance (decision 3515), of the shape's largest coordinate (its extent, not its size)
                var found = raw.Capped ? new Figure(raw.Value, FigureBasis.AtLeast) : Figure.Measured(raw.Value, extent);
                double allowed = figure.Deviation.Value * (1 + Relative) + 1e-9 * scale;
                if (figure.Deviation.Basis is FigureBasis.Exact or FigureBasis.Proved or FigureBasis.Measured && raw.Value > allowed)
                {
                    understated = true;
                    Understated(figure.Deviation.Value, raw.Value, proved: false, figure.Face,
                                $"A face lies {Formatting.Number(raw.Value)} mm from its {figure.Against.ToString().ToLowerInvariant()}, where "
                                + $"{Formatting.Number(figure.Deviation.Value)} mm ({figure.Deviation.Basis}) was stated: the figure understates it.");
                    again = figure with { Deviation = found };
                }
                else if (figure.Deviation.Basis is FigureBasis.AtLeast or FigureBasis.Estimate && !raw.Capped)
                    // A coarser figure measured densely now: the largest of the two, Measured, raised by its rounding
                    again = figure with { Deviation = Figure.Measured(Math.Max(raw.Value, figure.Deviation.Value), extent) };
            }
            faces.Add(again);
            stepClass = ShapeAssurance.Weaker(stepClass, ShapeAssurance.ClassOf(again.Deviation.Basis));
        }
        // The shape refuted (an edge or a vertex understated, the shape invalid) makes its own step Unverified, whatever stated it
        if (isTop && settle.Refuted)
            understated = true;
        if (understated)
            stepClass = AssuranceClass.Unverified;
        // The shape's own step is never surer than its edges audited where they are only measured: an exact or proved claim
        // whose edges couldn't be proved reads Measured (round 2)
        if (isTop && settle.Edges.Audited > 0 && settle.Edges.Class >= AssuranceClass.Measured)
            stepClass = ShapeAssurance.Weaker(stepClass, settle.Edges.Class);
        // Vertices only within rounding of their tolerances, or a degenerated edge sampled on a surface that isn't elementary:
        // measured, not proved (round 4)
        if (isTop && settle.VertexCap is { } cap && cap.Class > stepClass && stepClass != AssuranceClass.Unverified)
            stepClass = cap.Class;
        // A step stating no figures (no floor of its own and no faces) stays Unverified: an audit of edges doesn't show how
        // true its faces are to what they stand for
        if (step.StepClass == AssuranceClass.Unverified && !step.SettledByEdges && step.Faces.IsEmpty)
            stepClass = AssuranceClass.Unverified;
        string reason = understated ? (isTop && settle.Invalid ? "the shape is invalid by the kernel's check" : "a figure about it was found understated by Verify")
            : isTop && settle.VertexCap is { } vcap && stepClass == vcap.Class && step.StepClass < vcap.Class ? $"{step.Reason}; Verify: {vcap.Why}"
            : step.SettledByEdges && settle.Unsettled is { } why ? $"{step.Reason}; Verify settled nothing better: {why}"
            : step.SettledByEdges ? $"{step.Reason}; Verify: every edge on a face {EdgeWords(settled!.Value)}"
            : step.Reason;
        return step.Verified(stepClass, faces.ToImmutable(), edges, inputs, reason);
    }

    // The reasons edges weren't proved, each with how many
    private static string Reasons(ImmutableArray<EdgeFigure> edges, double scale) => string.Join("; ", edges
        .Where(e => e.Distance.Basis != FigureBasis.Proved && !Beyond(e, scale))
        .GroupBy(e => e.Distance.Basis == FigureBasis.AtLeast ? "proved past its tolerance by under the rounding margin (a millionth of it and 50 ε of the largest coordinate)" : e.Reason ?? "unproved")
        .Select(g => string.Create(CultureInfo.InvariantCulture, $"{g.Count()}: {g.Key}")));

    private static string EdgeWords(AssuranceClass edgeClass) => edgeClass switch
    {
        AssuranceClass.Exact or AssuranceClass.Proved => "proved within its tolerance",
        AssuranceClass.Measured => "proved or densely measured within its tolerance",
        _ => "audited, and some edge's tolerance unproved past a measure or understated",
    };

    // Every edge of the shape, once, with the faces it bounds: its figure, the weakest class of those audited, the edges
    // beyond their tolerance past the margin, and how many were skipped (no face, no 3D curve, no surface) and spent the
    // budget. A degenerated edge (a pole, an apex) has no 3D curve: its claim is its vertex's, audited there
    private sealed record EdgeAudit(ImmutableArray<EdgeFigure> Figures, AssuranceClass Class, int Audited, int Skipped, string SkippedWhy,
                                    int BudgetSpent, List<EdgeFigure> Lying);

    private static EdgeAudit AuditEdges(Shape shape, List<Face> faces, double floor)
    {
        var byEdge = new Dictionary<Shape, List<Face>>(ShapeComparer.Same);
        var order = new List<Edge>();
        foreach (var face in faces)
            foreach (var edge in face.SubShapes<Edge>())
            {
                if (!byEdge.TryGetValue(edge, out var list))
                {
                    byEdge[edge] = list = [];
                    order.Add(edge);
                }
                if (!list.Any(f => f.IsSame(face)))
                    list.Add(face);
            }
        var skipped = new List<string>();
        // Edges on no face (a wire, a curve Boolean's pieces): nothing a face claims of them to audit
        if (!shape.IsEmpty)
            foreach (var edge in shape.SubShapes<Edge>())
                if (!byEdge.ContainsKey(edge) && !edge.IsDegenerate)
                {
                    byEdge[edge] = [];
                    skipped.Add("on no face");
                }
        var figures = ImmutableArray.CreateBuilder<EdgeFigure>();
        var lying = new List<EdgeFigure>();
        var weakest = AssuranceClass.Proved;
        int spent = 0;
        // Every edge's figure worked out side by side (lane HMV: each edge's proof is independent of the others', and a large
        // import's audit is mostly its proofs), each in its place, then read in the edges' order as before: the same
        // figures, warnings and class on any number of threads
        var audited = order.Where(e => !e.IsDegenerate).ToList();
        var made = EdgeFigures.Of(audited, [.. audited.Select(e => (IReadOnlyList<Face>)byEdge[e])]);
        for (int i = 0; i < audited.Count; i++)
        {
            Cancellation.ThrowIfRequested();
            // An expected failure on one edge (a fit met on the way that couldn't be kept) doesn't fail the whole audit: the
            // edge isn't audited, counted as skipped with the failure's words, so nothing it settles reads better (round 4)
            var result = made[i];
            if (!result.TryGetValue(out var figure))
            {
                skipped.Add("its figure failed: " + (result.Error?.Message ?? "unknown"));
                continue;
            }
            if (!figure.Distance.IsStated)
            {
                skipped.Add(figure.Reason ?? "nothing to audit");
                continue;
            }
            figures.Add(figure);
            AssuranceClass c;
            if (Beyond(figure, floor))
            {
                lying.Add(figure);
                c = AssuranceClass.Unverified;
            }
            else if (figure.IsUnderstated)
                // Past its tolerance by under the rounding margin: the tolerance holds as measured, not proved
                c = AssuranceClass.Measured;
            else
                c = ShapeAssurance.ClassOf(figure.Distance.Basis);
            weakest = ShapeAssurance.Weaker(weakest, c);
            if (figure.Distance.Basis == FigureBasis.Measured && figure.Reason?.StartsWith("budget", StringComparison.Ordinal) == true)
                spent++;
        }
        string why = string.Join("; ", skipped.GroupBy(r => r).Select(g => string.Create(CultureInfo.InvariantCulture, $"{g.Count()}: {g.Key}")));
        return new EdgeAudit(figures.ToImmutable(), weakest, figures.Count, skipped.Count, why, spent, lying);
    }

    // Past its tolerance by more than rounding (round 4): a millionth of it and the numeric floor, 50 ε of the largest
    // coordinate. A figure compared with its own tolerance (and a proved refutation) gets only that: 1e-9 of the part, the
    // margin two different measures of a face figure are allowed, was 10⁴ times the kernel's confusion on a 1 km part and
    // hid a 29% proved excess on a 57 mm one (the re-review's R2)
    internal static bool Beyond(EdgeFigure figure, double floor) =>
        figure.IsUnderstated && figure.Distance.Value > figure.Tolerance * (1 + Relative) + floor;

    // Each end of every edge's 3D curve and of its curves on its faces (a seam's two), evaluated there, and a degenerated
    // edge's curve on its face sampled along it, against the nearer of the edge's vertices (rounds 3 and 4). Past the
    // vertex's tolerance by more than rounding (a millionth of it and the numeric floor): understated. Past it by less: the
    // tolerance holds as measured. A point evaluated directly is exact up to rounding (decision 3483), so ends within
    // their tolerances add nothing to the class; a degenerated edge sampled on a surface that isn't elementary (whose
    // collapse isn't an identity of its parametrization) is measured
    private sealed record VertexAudit(List<(Vertex Vertex, double Found, double Tolerance)> Beyond, (AssuranceClass Class, string Why)? Cap);

    private static VertexAudit AuditVertices(Shape shape, double floor)
    {
        var beyond = new List<(Vertex, double, double)>();
        int withinRounding = 0, sampled = 0;
        if (shape.IsEmpty)
            return new VertexAudit(beyond, null);
        var facesOf = new Dictionary<Shape, List<Face>>(ShapeComparer.Same);
        foreach (var face in shape.SubShapes<Face>())
            foreach (var e in face.SubShapes<Edge>())
                if (facesOf.TryGetValue(e, out var list)) { if (!list.Any(f => f.IsSame(face))) list.Add(face); }
                else facesOf[e] = [face];
        var seen = new HashSet<Shape>(ShapeComparer.Same);
        foreach (var edge in shape.SubShapes<Edge>())
        {
            Cancellation.ThrowIfRequested();
            if (!seen.Add(edge))
                continue;
            var vertices = edge.SubShapes<Vertex>().ToList();
            if (vertices.Count == 0)
                continue;
            var points = new List<Point3D>();
            if (!edge.IsDegenerate && edge.TryGetCurve(out var curve, out var range) && curve is not null)
            {
                points.Add(curve.Evaluate(range.Minimum));
                points.Add(curve.Evaluate(range.Maximum));
            }
            foreach (var face in facesOf.GetValueOrDefault(edge) ?? [])
            {
                if (!face.ToSurface().TryGetValue(out var surface))
                    continue;
                // Both curves of a seam: the edge either way round on its face
                foreach (var side in new[] { edge, (Edge)edge.Reversed() })
                {
                    if (!side.CurveOnFace(face).TryGetValue(out var onFace) || onFace is not { } on)
                        continue;
                    var (c2, r2) = on;
                    int n = edge.IsDegenerate ? 64 : 1;
                    for (int k = 0; k <= n; k++)
                    {
                        var uv = c2.Evaluate(r2.Minimum + (r2.Maximum - r2.Minimum) * k / n);
                        points.Add(surface.Evaluate(uv.X, uv.Y));
                    }
                }
                if (edge.IsDegenerate && !(face.TryGetSurface(out var kernel) && kernel is ElementarySurface))
                    sampled++;
            }
            foreach (var point in points)
            {
                var (vertex, found) = vertices.Select(v => (v, d: point.DistanceTo(v.Point))).MinBy(x => x.d - x.v.Tolerance);
                if (found > vertex.Tolerance * (1 + Relative) + floor)
                    beyond.Add((vertex, found, vertex.Tolerance));
                else if (found > vertex.Tolerance)
                    withinRounding++;
            }
        }
        (AssuranceClass, string)? cap = withinRounding > 0 || sampled > 0
            ? (AssuranceClass.Measured, string.Create(CultureInfo.InvariantCulture,
                $"{withinRounding} edge point(s) past their vertex's tolerance by under the rounding margin, {sampled} degenerated edge(s) sampled on a surface that isn't elementary: measured, not proved"))
            : null;
        return new VertexAudit(beyond, cap);
    }

    // The face's figure measured again, independently of the step that stated it: its boundary's pairs both ways, or each
    // curve's distance from the face's surface, on every knot span with every peak refined (SewingGaps); null where the step
    // kept nothing to measure against
    private static (double Value, bool Capped)? Measure(FaceFigure figure)
    {
        (double Value, bool Capped)? largest = null;
        if (!figure.Pairs.IsDefaultOrEmpty)
            foreach (var (given, own) in figure.Pairs)
            {
                Cancellation.ThrowIfRequested();
                largest = Larger(largest, Between(given, own));
                largest = Larger(largest, Between(own, given));
            }
        if (!figure.Curves.IsDefaultOrEmpty)
        {
            var distance = Sewing.SurfaceDistance(figure.Face);
            foreach (var curve in figure.Curves)
            {
                Cancellation.ThrowIfRequested();
                var (value, _, capped) = SewingGaps.Largest(curve, distance);
                largest = Larger(largest, (value, capped));
            }
        }
        return largest;
    }

    // The largest distance from the points of one edge to another, every knot span sampled and every peak refined
    private static (double Value, bool Capped) Between(Edge from, Edge to)
    {
        var target = new SewingGaps.EdgeDistance(to);
        var (value, _, capped) = SewingGaps.Largest(from, target.To);
        return (value, capped);
    }

    // The larger, capped where either is (as Figure.Max keeps the weaker basis)
    private static (double Value, bool Capped) Larger((double Value, bool Capped)? a, (double Value, bool Capped) b) =>
        a is { } x ? (Math.Max(x.Value, b.Value), x.Capped || b.Capped) : b;

    private static bool Partner(Face a, Face b) => a.Located(Placement.Identity).IsSame(b.Located(Placement.Identity));

    // The largest coordinate the shape reaches, for the numeric floor
    private static double Extent(Shape shape)
    {
        if (shape.IsEmpty || !MeasureOperations.Bounds(shape, false).TryGetValue(out var box) || box.IsEmpty || box.IsInfinite)
            return 1;
        return new[] { box.Minimum.X, box.Minimum.Y, box.Minimum.Z, box.Maximum.X, box.Maximum.Y, box.Maximum.Z }.Max(Math.Abs);
    }

    // The part's size, for an absolute hair under which a measure's difference is rounding
    private static double Scale(Shape shape)
    {
        if (shape.IsEmpty || !MeasureOperations.Bounds(shape, false).TryGetValue(out var box) || box.IsEmpty || box.IsInfinite)
            return 1;
        return Math.Max(1, box.Diagonal);
    }

    private static void Understated(double stated, double found, bool proved, Shape shape, string message) =>
        WarningLog.Raise(Diagnostic.Warning(ModelingDiagnostics.AssuranceUnderstated, message)
            .WithValue("stated", stated).WithValue("found", found).WithValue("proved", proved ? 1 : 0)
            .WithShapes([shape]));
}
