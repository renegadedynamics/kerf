using System.Collections.Immutable;
using System.Globalization;
using Kerf.Measurement;

namespace Kerf.Modeling;

/// <summary>
/// <see cref="ModelShape.Verify"/>: the independent audit of an object's assurance (decision 98601). Every face figure a
/// step stated is measured again, by other code than the step's, on every knot span with every peak refined; every edge of
/// the shape gets its distance from its faces proved (decision 98301) or, where the proof doesn't settle it, measured
/// (decision 97001). Then each step's class is worked out again: a step whose claims are its edges' (a Boolean, an import)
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

        // The edges first: the class of every step whose claims they are
        var (edges, edgeClass, budgetSpent) = AuditEdges(shape, faces);
        // Every understated edge in one warning, the worst (by how far past its tolerance) named in its values: an imported
        // model can hold hundreds (round 2: tr9_r1001-ec.stp, 470 of 2660)
        var lying = edges.Where(e => e.IsUnderstated).ToList();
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
        // largest to the last digits, a surface the proof doesn't model, a proof out of its budget (decision 98603)
        int unproved = edges.Count(e => e.Distance.Basis is FigureBasis.Measured or FigureBasis.Estimate);
        if (unproved > 0)
            WarningLog.Raise(Diagnostic.Warning(ModelingDiagnostics.AssuranceDowngraded,
                    string.Create(CultureInfo.InvariantCulture,
                        $"{unproved} edge(s) of {edges.Length} couldn't be proved within their tolerances and were measured instead ({Reasons(edges)}): they read Measured, not Proved")
                    + (budgetSpent > 0 ? string.Create(CultureInfo.InvariantCulture, $"; {budgetSpent} spent the proof's budget of {EdgeFigures.DefaultBudget} pieces a curve on a face.") : "."))
                .WithValue("edges", unproved).WithValue("budget", budgetSpent));

        // Then every step, once, each with its faces measured again
        var done = new Dictionary<ShapeAssurance, ShapeAssurance>(ReferenceEqualityComparer.Instance);
        var top = Step(stated, faces, edgeClass, scale, done, edges, isTop: true);
        return top;
    }

    // A step's assurance as audited, its inputs' before it (iteratively: histories may be thousands of steps deep)
    private static ShapeAssurance Step(ShapeAssurance root, List<Face> present, AssuranceClass edgeClass, double scale,
                                       Dictionary<ShapeAssurance, ShapeAssurance> done, ImmutableArray<EdgeFigure> edges, bool isTop)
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
            done[step] = Audited(step, present, edgeClass, scale, done, ReferenceEquals(step, root) && isTop ? edges : []);
        }
        return done[root];
    }

    // One step: its faces measured again, its class from them, its floor, and (for a step whose claims are its edges') the
    // edges' class; an object no step stated anything for stays Unverified, as does a step that states no figures
    private static ShapeAssurance Audited(ShapeAssurance step, List<Face> present, AssuranceClass edgeClass, double scale,
                                          Dictionary<ShapeAssurance, ShapeAssurance> done, ImmutableArray<EdgeFigure> edges)
    {
        var inputs = ImmutableArray.CreateRange(step.Inputs, i => done[i]);
        if (ReferenceEquals(step, ShapeAssurance.Unstated))
            return step.Verified(AssuranceClass.Unverified, [], edges, inputs, step.Reason);
        var faces = ImmutableArray.CreateBuilder<FaceFigure>();
        var stepClass = step.SettledByEdges ? edgeClass : step.Floor;
        bool understated = false;
        foreach (var figure in step.Faces)
        {
            var again = figure;
            if (present.Any(f => Partner(f, figure.Face)) && Measure(figure, scale) is { } found)
            {
                double allowed = figure.Deviation.Value * (1 + Relative) + 1e-9 * scale;
                if (figure.Deviation.Basis is FigureBasis.Exact or FigureBasis.Proved or FigureBasis.Measured && found.Value > allowed)
                {
                    understated = true;
                    Understated(figure.Deviation.Value, found.Value, proved: false, figure.Face,
                                $"A face lies {Formatting.Number(found.Value)} mm from its {figure.Against.ToString().ToLowerInvariant()}, where "
                                + $"{Formatting.Number(figure.Deviation.Value)} mm ({figure.Deviation.Basis}) was stated: the figure understates it.");
                    again = figure with { Deviation = found };
                }
                else if (figure.Deviation.Basis is FigureBasis.AtLeast or FigureBasis.Estimate && found.Basis == FigureBasis.Measured)
                    // A coarser figure measured densely now: the largest of the two, Measured
                    again = figure with { Deviation = new Figure(Math.Max(found.Value, figure.Deviation.Value), FigureBasis.Measured) };
            }
            faces.Add(again);
            stepClass = ShapeAssurance.Weaker(stepClass, ShapeAssurance.ClassOf(again.Deviation.Basis));
        }
        // An edge of the shape whose tolerance understates its distance makes the shape's own step Unverified, whatever stated it
        if (!edges.IsDefaultOrEmpty && edges.Any(e => e.IsUnderstated))
            understated = true;
        if (understated)
            stepClass = AssuranceClass.Unverified;
        // The shape's own step is never surer than its edges audited where they are only measured: an exact or proved claim
        // whose edges couldn't be proved reads Measured (round 2)
        if (!edges.IsDefaultOrEmpty && edgeClass >= AssuranceClass.Measured)
            stepClass = ShapeAssurance.Weaker(stepClass, edgeClass);
        // A step stating no figures (no floor of its own and no faces) stays Unverified: an audit of edges doesn't show how
        // true its faces are to what they stand for
        if (step.StepClass == AssuranceClass.Unverified && !step.SettledByEdges && step.Faces.IsEmpty)
            stepClass = AssuranceClass.Unverified;
        string reason = understated ? "a figure it stated was found understated by Verify"
            : step.SettledByEdges ? $"{step.Reason}; Verify: every edge {EdgeWords(edgeClass)}"
            : step.Reason;
        return step.Verified(stepClass, faces.ToImmutable(), edges, inputs, reason);
    }

    // The reasons edges weren't proved, each with how many
    private static string Reasons(ImmutableArray<EdgeFigure> edges) => string.Join("; ", edges
        .Where(e => e.Distance.Basis is FigureBasis.Measured or FigureBasis.Estimate)
        .GroupBy(e => e.Reason ?? "unproved")
        .Select(g => string.Create(CultureInfo.InvariantCulture, $"{g.Count()}: {g.Key}")));

    private static string EdgeWords(AssuranceClass edgeClass) => edgeClass switch
    {
        AssuranceClass.Exact or AssuranceClass.Proved => "proved within its tolerance",
        AssuranceClass.Measured => "proved or densely measured within its tolerance",
        _ => "audited, and some edge's tolerance unproved past a measure or understated",
    };

    // Every edge of the shape, once, with the faces it bounds: its figure, the weakest class of them, and how many spent the
    // proof's budget
    private static (ImmutableArray<EdgeFigure> Edges, AssuranceClass Class, int BudgetSpent) AuditEdges(Shape shape, List<Face> faces)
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
        var figures = ImmutableArray.CreateBuilder<EdgeFigure>();
        var weakest = AssuranceClass.Exact;
        int spent = 0;
        foreach (var edge in order)
        {
            Cancellation.ThrowIfRequested();
            if (EdgeFigures.Of(edge, byEdge[edge]) is not { } figure)
                continue;
            figures.Add(figure);
            var c = figure.IsUnderstated ? AssuranceClass.Unverified : ShapeAssurance.ClassOf(figure.Distance.Basis);
            weakest = ShapeAssurance.Weaker(weakest, c);
            if (figure.Distance.Basis == FigureBasis.Measured && figure.Reason?.StartsWith("budget", StringComparison.Ordinal) == true)
                spent++;
        }
        return (figures.ToImmutable(), weakest == AssuranceClass.Exact ? AssuranceClass.Proved : weakest, spent);
    }

    // The face's figure measured again, independently of the step that stated it: its boundary's pairs both ways, or each
    // curve's distance from the face's surface, on every knot span with every peak refined (SewingGaps); null where the step
    // kept nothing to measure against
    private static Figure? Measure(FaceFigure figure, double scale)
    {
        Figure? largest = null;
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
                largest = Larger(largest, new Figure(value, capped ? FigureBasis.AtLeast : FigureBasis.Measured));
            }
        }
        return largest;
    }

    // The largest distance from the points of one edge to another, every knot span sampled and every peak refined
    private static Figure Between(Edge from, Edge to)
    {
        var target = new SewingGaps.EdgeDistance(to);
        var (value, _, capped) = SewingGaps.Largest(from, target.To);
        return new Figure(value, capped ? FigureBasis.AtLeast : FigureBasis.Measured);
    }

    private static Figure Larger(Figure? a, Figure b) => a is { } x ? x.Max(b) : b;

    private static bool Partner(Face a, Face b) => a.Located(Placement.Identity).IsSame(b.Located(Placement.Identity));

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
