using System.Collections.Immutable;
using System.Globalization;
using Kerf.Sketching.Numerics;
using Kerf.Sketching.Solving;

namespace Kerf.Sketching.Diagnostics;

/// <summary>How much a solve diagnoses (sketching/docs/diagnostics.md gives what each part costs).</summary>
internal enum DiagnosticsDepth : byte
{
    /// <summary>Everything: the degrees of freedom and free coordinates, redundancy and flips on a success, the smallest conflicting set on a failure.</summary>
    Full,

    /// <summary>As <see cref="Full"/> but for the search for a conflict on a failure (for drag frames; unit 17E: the rest is cheap).</summary>
    Light,

    /// <summary>Nothing beyond 17A's checks: the degrees of freedom are -1.</summary>
    None,
}

/// <summary>What the diagnostics found: the error that fails the solve (if any), the warnings, and the freedom left.</summary>
internal sealed record Diagnosis(Diagnostic? Error, ImmutableArray<Diagnostic> Warnings, int DegreesOfFreedom, ImmutableArray<SketchFreeEntity> FreeEntities);

/// <summary>
/// The diagnostics of a solve (unit 17B; sketching/docs/diagnostics.md): the degrees of freedom and what is free, from the
/// rank of the Jacobian at the solution; redundant constraints, by building a basis of its rows in id order; the
/// smallest conflicting set, by a search over subsets re-solved from the drawing, certified by the Jacobian's structure;
/// flips, by the signs of the drawing's configuration. Deterministic under decision 2482: only + − × ÷ and √ on the
/// numbers, every sum in a fixed order, every list in the order of ids (ordinal), ties broken by id.
/// </summary>
internal static class SketchDiagnostics
{
    /// <summary>The 17A issue's codes after which the search for a conflict runs.</summary>
    /// <summary>How many more rounds of the damped phase the second certificate may take to reach a stationary point.</summary>
    private const int MoreRounds = 5;

    private static bool Searches(Diagnostic issue) => issue.Code == SketchingDiagnostics.NotConverged || issue.Code == SketchingDiagnostics.Degenerate;

    public static Diagnosis Analyse(SketchSystem system, SketchSolver.Outcome outcome, ConstrainedSketch solved, Diagnostic? issue, DiagnosticsDepth depth,
                                    double otherAnswerWithin = 0)
    {
        if (depth == DiagnosticsDepth.None)
            return new Diagnosis(issue, [], -1, []);
        var context = new Context(system);
        var freedom = Freedom(context, outcome.X);
        if (issue is not null)
        {
            if (depth != DiagnosticsDepth.Full || !Searches(issue))
                return new Diagnosis(issue, [], freedom.DegreesOfFreedom, freedom.Free);
            var (conflict, suspected) = Conflict(context, issue, outcome.Residuals);
            return new Diagnosis(conflict ?? issue, suspected is null ? [] : [suspected], freedom.DegreesOfFreedom, freedom.Free);
        }

        var warnings = ImmutableArray.CreateBuilder<Diagnostic>();
        var touching = Touching(context, solved);
        var paired = new HashSet<string>(touching.SelectMany(t => t.Ids.Take(2)), StringComparer.Ordinal);   // membership only
        warnings.AddRange(freedom.Warnings.Where(w => w.Code != SketchingDiagnostics.Ambiguous || !w.Ids.Any(paired.Contains)));
        warnings.AddRange(touching);
        var flipped = Flips(system.Sketch, solved);
        if (flipped is not null)
            warnings.Add(flipped);
        // Another answer within the distance asked (Swarf's request 24), only where asked
        if (otherAnswerWithin > 0 && OtherAnswers.Check(context, outcome.X, otherAnswerWithin, warnings) is { } near)
            warnings.Add(near);
        return new Diagnosis(null, warnings.ToImmutable(), freedom.DegreesOfFreedom, freedom.Free);
    }

    // ---- The system's view, shared by the parts ----

    internal sealed class Context
    {
        public Context(SketchSystem system)
        {
            System = system;
            int n = system.VariableCount;
            Labels = new string[n];
            EntityOf = new int[n];
            double minX = double.PositiveInfinity, maxX = double.NegativeInfinity, minY = double.PositiveInfinity, maxY = double.NegativeInfinity;
            double radius = 0;
            for (int e = 0; e < system.Entities.Length; e++)
            {
                var entity = system.Entities[e];
                int o = system.Offset(entity.Id);
                var names = entity.PointNames;
                for (int p = 0; p < names.Length; p++)
                {
                    string point = names[p].Length == 0 ? entity.Id : entity.Id + "." + names[p];
                    Labels[o + 2 * p] = point + ".x";
                    Labels[o + 2 * p + 1] = point + ".y";
                    EntityOf[o + 2 * p] = e;
                    EntityOf[o + 2 * p + 1] = e;
                    double x = system.Start[o + 2 * p], y = system.Start[o + 2 * p + 1];
                    minX = Math.Min(minX, x);
                    maxX = Math.Max(maxX, x);
                    minY = Math.Min(minY, y);
                    maxY = Math.Max(maxY, y);
                }

                if (entity.ScalarCount > 0)
                {
                    int r = o + 2 * names.Length;
                    Labels[r] = entity.Id + (entity is IEllipse ? ".minor" : ".radius");
                    EntityOf[r] = e;
                    radius = Math.Max(radius, system.Start[r]);
                }
            }

            // A point's parameter on a spline belongs to no entity: the point itself moves if it does (unit 19D2)
            for (int k = 0; k < system.Parameters.Length; k++)
            {
                Labels[system.FirstParameter + k] = system.Parameters[k] + ".t";
                EntityOf[system.FirstParameter + k] = -1;
            }

            // The sketch's extent, as drawn: the larger side of its points' bounding box, or its largest circle, at least 1 mm
            double size = 1;
            if (maxX >= minX)
                size = Math.Max(size, Math.Max(maxX - minX, maxY - minY));
            Size = Math.Max(size, 2 * radius);
            RankTolerance = ConstrainedSketch.Tolerance / Size;

            var isArc = new bool[system.Owners.Length];
            var constraints = new List<int>();
            for (int k = 0; k < system.Owners.Length; k++)
            {
                if (system.Sketch.TryGetEntity(system.Owners[k], out _))
                    isArc[k] = true;
                else
                    constraints.Add(k);
            }

            IsArcOwner = isArc;
            Constraints = [.. constraints];

            // The rows in the order a basis takes them: arcs' own equations first (they belong to the entities, and are
            // never named), then the constraints' rows in the order of their ids
            var order = new List<int>();
            for (int i = 0; i < system.Rows.Length; i++)
            {
                if (isArc[system.Rows[i].Owner])
                    order.Add(i);
            }

            for (int i = 0; i < system.Rows.Length; i++)
            {
                if (!isArc[system.Rows[i].Owner])
                    order.Add(i);
            }

            RowOrder = [.. order];

            // Each row's variables, ascending, and where its derivatives are in a sparse Jacobian
            var rowVariables = new int[system.Rows.Length][];
            var rowStart = new int[system.Rows.Length + 1];
            for (int i = 0; i < system.Rows.Length; i++)
            {
                rowVariables[i] = Equations.Variables(system.Rows[i]);
                rowStart[i + 1] = rowStart[i] + rowVariables[i].Length;
            }

            RowVariables = rowVariables;
            RowStart = rowStart;

            // The pattern, with the orders that keep a basis of the rows sparse, worked out from it alone and kept with the
            // sketch's structure (units 17E and 17F)
            _pattern = system.Sketch.Structure.For(system.Rows, n, dragged: false);
        }

        private readonly Numerics.KktPattern _pattern;

        public SketchSystem System { get; }

        /// <summary>Each variable's name, <c>"bottom.start.x"</c>, <c>"rim.radius"</c>.</summary>
        public string[] Labels { get; }

        /// <summary>Each variable's entity, as an index into the system's entities (id order).</summary>
        public int[] EntityOf { get; }

        /// <summary>The sketch's extent as drawn, in millimetres, at least 1.</summary>
        public double Size { get; }

        /// <summary>
        /// The rank tolerance: a row of the Jacobian whose distance from the span of others, relative to its norm, is no
        /// more than this counts as dependent on them, as does a coordinate the null space moves by no more than this.
        /// <see cref="ConstrainedSketch.Tolerance"/> over the sketch's extent: an independent part that small can change
        /// a residual by no more than the tolerance across the whole sketch.
        /// </summary>
        public double RankTolerance { get; }

        /// <summary>Whether each owner is an arc (its own equation) rather than a constraint.</summary>
        public bool[] IsArcOwner { get; }

        /// <summary>The owners that are constraints, in the order of their ids.</summary>
        public int[] Constraints { get; }

        /// <summary>The rows, arcs' first, then constraints' in id order.</summary>
        public int[] RowOrder { get; }

        /// <summary>Each row's variables, ascending.</summary>
        public int[][] RowVariables { get; }

        /// <summary>The rows in an order that keeps a basis sparse (<see cref="RowOrdering"/>): for a basis whose span alone matters.</summary>
        public int[] SpreadOrder => _pattern.BasisOrder;

        /// <summary>The rows as chains of differences where they share a first term, and their order (<see cref="SpreadRows"/>).</summary>
        public SpreadRows Spread => _pattern.Spread(System.Rows);

        /// <summary>Row i's derivatives in a sparse Jacobian are at [RowStart[i], RowStart[i + 1]), by its variables.</summary>
        public int[] RowStart { get; }

        /// <summary>
        /// The sets of constraints solved from the drawing, by their owners in ascending order, and whether each failed and
        /// where it ended (lookup only, never iterated).
        /// </summary>
        public Dictionary<string, (bool Failed, double[] X)> Verdicts { get; } = new(StringComparer.Ordinal);

        /// <summary>The residuals and the sparse Jacobian (by rows, over each row's variables) at <paramref name="x"/>.</summary>
        public (double[] R, double[] J) Evaluate(double[] x)
        {
            int m = System.Rows.Length;
            var r = new double[m];
            var j = new double[RowStart[m]];
            var g = new double[System.VariableCount];
            for (int i = 0; i < m; i++)
            {
                r[i] = Equations.Evaluate(System.Rows[i], x, g);
                var vars = RowVariables[i];
                for (int k = 0; k < vars.Length; k++)
                {
                    j[RowStart[i] + k] = g[vars[k]];
                    g[vars[k]] = 0;
                }
            }

            return (r, j);
        }

        /// <summary>Row i's derivatives in a sparse Jacobian from <see cref="Evaluate"/>.</summary>
        public ReadOnlySpan<double> Row(double[] j, int i) => j.AsSpan(RowStart[i], RowStart[i + 1] - RowStart[i]);
    }

    // ---- Degrees of freedom, free coordinates, redundancy ----

    private sealed record FreedomResult(int DegreesOfFreedom, ImmutableArray<SketchFreeEntity> Free, ImmutableArray<Diagnostic> Warnings);

    /// <summary>
    /// The most rows within <see cref="NearBound"/> of dependent that the second-order test looks at (each takes a basis
    /// of the others); past it they are judged to first order, as before 17F.
    /// </summary>
    private const int MostNear = 16;

    /// <summary>The largest relative distance from the span at which a row is looked at to second order, however small the sketch's features.</summary>
    private const double NearCap = 0.01;

    private static FreedomResult Freedom(Context context, double[] x)
    {
        var system = context.System;
        int n = system.VariableCount;
        int m = system.Rows.Length;
        var (_, jacobian) = context.Evaluate(x);
        double near = NearBound(context, x);
        if (WhollyIndependent(context, jacobian, near) is { } independent)
            return independent;
        var norms = new double[m];
        for (int i = 0; i < m; i++)
            norms[i] = Norm(context.Row(jacobian, i));

        // 1. The span, from the rows in an order that keeps the basis sparse (unit 17E): the rank, and the rows refused, if
        //    any. The span and its complement are the same in any order.
        var spread = new RowBasis(n, context.RankTolerance);
        var acceptedRow = new List<int>();
        var refusedSpread = new List<int>();
        var nearRows = new List<int>();
        foreach (int i in context.SpreadOrder)
        {
            if (spread.Offer(context.RowVariables[i], context.Row(jacobian, i)))
            {
                acceptedRow.Add(i);
                if (spread.LastDistance <= near)
                    nearRows.Add(i);
            }
            else
            {
                refusedSpread.Add(i);
            }
        }

        // 2. Rows dependent at the solution, or within the tolerance of it, whose dependence is a singular configuration
        //    rather than structure: curves that only just touch (unit 17F; SecondOrder). They aren't redundant, and the
        //    freedom is counted to second order where they touch.
        var singular = Singular(context, x, jacobian, norms, spread, acceptedRow, refusedSpread, nearRows);
        var excluded = new bool[m];
        foreach (var s in singular)
        {
            foreach (int i in s.Group)
                excluded[i] = true;
        }

        // 3. Which rows are refused, and which named, depends on the order: 17B's rule takes them in id order. Only the
        //    rows in some dependency can be refused or named: each refused row and the accepted rows it is a combination
        //    of (a row in no dependency is accepted in any order). So the basis in id order is built over those alone.
        var involved = new bool[m];
        int expected = 0;
        foreach (int i in refusedSpread)
        {
            if (excluded[i])
                continue;
            expected++;
            involved[i] = true;
            if (norms[i] == 0)
                continue;
            double[] a = spread.Combination(context.RowVariables[i], context.Row(jacobian, i));
            for (int k = 0; k < a.Length; k++)
            {
                if (Math.Abs(a[k]) * norms[acceptedRow[k]] > InvolvedFraction * context.RankTolerance * norms[i] && !excluded[acceptedRow[k]])
                    involved[acceptedRow[k]] = true;
            }
        }

        var (basis, acceptedOwner, acceptedNorm, dependent) = InIdOrder(context, jacobian, norms, involved);
        bool whole = false;
        if (dependent.Count != expected)
        {
            // The two orders disagree at the margin of the tolerance: 17B's basis of every row (but the singular ones'),
            // in id order, decides
            bool[]? rest = singular.Count > 0 ? [.. excluded.Select(e => !e)] : null;
            (basis, acceptedOwner, acceptedNorm, dependent) = InIdOrder(context, jacobian, norms, rest);
            whole = true;
        }

        int dof = n - (m - dependent.Count);
        double[]? complement = null;
        var warnings = new List<Diagnostic>();
        if (singular.Count > 0)
        {
            // Counted where the refused singular rows touch, to second order (the accepted ones count already); to first
            // order if one bends both ways
            dof = n - spread.Rank;
            complement = spread.ComplementNorms();
            bool counted = true;
            var touching = singular.FindAll(s => s.Refused);
            if (touching.Count > 0)
            {
                var problem = new SecondOrder.Problem(context, x, jacobian, norms);
                if (SecondOrder.Count(problem, spread, acceptedRow, touching) is { } c)
                    (dof, complement) = c;
                else
                    counted = false;
            }

            warnings = SingularWarnings(context, singular, counted);
        }

        var free = dof > 0 ? FreeEntities(context, complement ?? (whole ? basis : spread).ComplementNorms()) : [];

        // Redundancy: each constraint with a refused row, in id order (the rows were offered in that order), with the
        // owners its refused rows are combinations of
        var redundant = ImmutableArray.CreateBuilder<Diagnostic>();
        int d = 0;
        while (d < dependent.Count)
        {
            int owner = system.Rows[dependent[d]].Owner;
            var from = new SortedSet<int>();
            int refused = 0;
            for (; d < dependent.Count && system.Rows[dependent[d]].Owner == owner; d++)
            {
                refused++;
                var g = context.Row(jacobian, dependent[d]);
                double norm = norms[dependent[d]];
                if (norm == 0)
                    continue;
                double[] a = basis.Combination(context.RowVariables[dependent[d]], g);
                for (int k = 0; k < a.Length; k++)
                {
                    if (Math.Abs(a[k]) * acceptedNorm[k] > context.RankTolerance * norm)
                        from.Add(acceptedOwner[k]);
                }
            }

            if (context.IsArcOwner[owner])
                continue;   // only if an arc has collapsed, which fails the solve anyway
            int rows = 0;
            foreach (var row in system.Rows)
            {
                if (row.Owner == owner)
                    rows++;
            }

            from.Remove(owner);
            string id = system.Owners[owner];
            string[] sources = [.. from.Select(k => system.Owners[k]).Order(StringComparer.Ordinal)];
            string how = refused == rows ? "is redundant" : $"is partly redundant ({refused} of its {rows} equations)";
            string message = sources.Length == 0
                ? $"'{id}' {how}: it holds whatever the other constraints do here."
                : $"'{id}' {how}: it follows from {Names(sources)}. The sketch is solved; remove '{id}' or make it a driven dimension.";
            redundant.Add(Issue.Warning(SketchingDiagnostics.Redundant, message, [id, .. sources])
                              .WithValue(SketchValues.Equations, rows).WithValue(SketchValues.RedundantEquations, refused));
        }

        redundant.AddRange(warnings);
        return new FreedomResult(dof, free, redundant.ToImmutable());
    }

    /// <summary>
    /// How near a row may come to being dependent, relative to its norm, and still be looked at to second order: a double
    /// root met within the tolerance leaves a row's direction within about √(8·tolerance/ρ) of dependent, ρ the smallest
    /// radius of curvature among the rows (a length they divide by or measure: a distance, a line's length, a chord); twice
    /// that, for margin, and no more than <see cref="NearCap"/>. 0 if no row curves.
    /// </summary>
    private static double NearBound(Context context, double[] x)
    {
        double rho = ShortestLength(context, x);
        return double.IsPositiveInfinity(rho) ? 0 : Math.Min(NearCap, Math.Sqrt(32 * ConstrainedSketch.Tolerance / rho));
    }

    /// <summary>
    /// The shortest length the rows measure or divide by at <paramref name="x"/> (more than the tolerance), the scale over
    /// which their curvature may change; infinity if none.
    /// </summary>
    internal static double ShortestLength(Context context, double[] x)
    {
        double rho = double.PositiveInfinity;
        foreach (var row in context.System.Rows)
        {
            Shortest(row.T1, x, ref rho);
            Shortest(row.T2, x, ref rho);
            Shortest(row.T3, x, ref rho);
        }

        return rho;

        static void Shortest(in Term t, double[] x, ref double rho)
        {
            switch (t.Kind)
            {
                case TermKind.Distance:
                    Length(x, t.I0, t.I1, ref rho);
                    break;
                case TermKind.PointLine:
                    Length(x, t.I2, t.I3, ref rho);
                    break;
                case TermKind.Angle:
                    Length(x, t.I0, t.I1, ref rho);
                    Length(x, t.I2, t.I3, ref rho);
                    break;
                case TermKind.Bisector:
                    Length(x, t.I1, t.I2, ref rho);
                    break;
                case TermKind.Unit:
                    Length(x, t.I0, t.I1, ref rho);
                    break;
                case TermKind.EllipseOn:
                    Ellipse(x, t.I1, t.I2, ref rho);
                    break;
                case TermKind.EllipseLine:
                    Length(x, t.I0, t.I1, ref rho);
                    Ellipse(x, t.I2, t.I3, ref rho);
                    break;
                case TermKind.EllipseNormal:
                    Ellipse(x, t.I1, Equations.Minor(t.I1, t.D0), ref rho);
                    Length(x, t.I2, t.I3, ref rho);
                    break;
                case TermKind.EllipseCross:
                    Ellipse(x, t.I1, Equations.Minor(t.I1, t.D0), ref rho);
                    if (t.D1 >= 0)
                        Ellipse(x, t.I3, Equations.Minor(t.I3, t.D1), ref rho);
                    else
                        Length(x, t.I3, t.I2, ref rho);
                    break;
                case TermKind.EllipseBisector:
                    Length(x, t.I1, t.I2, ref rho);
                    Ellipse(x, t.I3, Equations.Minor(t.I3, t.D0), ref rho);
                    break;
            }
        }

        // An ellipse's least radius of curvature, b²/a at the ends of its major axis (a²/b at its minor's, if b > a)
        static void Ellipse(double[] x, int c, int b, ref double rho)
        {
            double mx = x[c + 2] - x[c], my = x[c + 3] - x[c + 1];
            double major = Math.Sqrt(mx * mx + my * my), minor = Math.Abs(x[b]);
            double small = Math.Min(major, minor), large = Math.Max(major, minor);
            double least = large == 0 ? 0 : small * small / large;
            if (least > ConstrainedSketch.Tolerance && least < rho)
                rho = least;
        }

        static void Length(double[] x, int p, int q, ref double rho)
        {
            double dx = x[q] - x[p], dy = x[q + 1] - x[p + 1];
            double length = Math.Sqrt(dx * dx + dy * dy);
            if (length > ConstrainedSketch.Tolerance && length < rho)
                rho = length;
        }
    }

    // The rows refused, and the accepted ones within 'near' of dependent, that are singular: refused rows on the null
    // space of the whole basis, near ones on that of the others (a basis of each without it), in the basis's order
    private static List<SingularRow> Singular(Context context, double[] x, double[] jacobian, double[] norms, RowBasis spread,
                                              List<int> acceptedRow, List<int> refusedSpread, List<int> nearRows)
    {
        var found = new List<SingularRow>();
        if (refusedSpread.Count == 0 && nearRows.Count == 0)
            return found;
        var problem = new SecondOrder.Problem(context, x, jacobian, norms);
        foreach (int i in refusedSpread)
        {
            if (norms[i] > 0 && SecondOrder.Test(problem, i, refused: true, spread, acceptedRow) is { } s)
                found.Add(s);
        }

        if (nearRows.Count > MostNear)
            return found;
        foreach (int i in nearRows)
        {
            var (rest, restRows) = Without(context, jacobian, i);
            if (SecondOrder.Test(problem, i, refused: false, rest, restRows) is { } s)
                found.Add(s);
        }

        return found;
    }

    // A basis of the rows in the spread order but the one left out (and those the order refuses), and its rows as accepted
    private static (RowBasis Basis, List<int> Rows) Without(Context context, double[] jacobian, int left)
    {
        var basis = new RowBasis(context.System.VariableCount, context.RankTolerance);
        var rows = new List<int>();
        foreach (int i in context.SpreadOrder)
        {
            if (i != left && basis.Offer(context.RowVariables[i], context.Row(jacobian, i)))
                rows.Add(i);
        }

        return (basis, rows);
    }

    // One warning for each set of constraints the singular rows concern, in the order found
    private static List<Diagnostic> SingularWarnings(Context context, List<SingularRow> singular, bool counted)
    {
        var system = context.System;
        var warnings = new List<Diagnostic>();
        var said = new HashSet<string>(StringComparer.Ordinal);   // membership only
        foreach (var s in singular)
        {
            string[] ids = [.. s.Group.Select(i => system.Rows[i].Owner).Where(k => !context.IsArcOwner[k]).Distinct()
                                .Select(k => system.Owners[k]).Order(StringComparer.Ordinal)];
            if (ids.Length == 0 || !said.Add(string.Join(",", ids)))
                continue;
            string message = counted
                ? $"The constraints {Names(ids)} only just hold together here: they meet as curves that touch, at a single point, where a change "
                  + "smaller than the tolerance could give two such points or none. None of them is redundant, and the degrees of freedom are counted "
                  + $"for them touching; the positions where they touch are only within about {Mm(s.Precision)}."
                : $"The constraints {Names(ids)} only just hold together here: their equations depend on one another at this point though not near "
                  + "it, so the degrees of freedom and redundancy can't be judged here for certain.";
            var warning = Issue.Warning(SketchingDiagnostics.Ambiguous, message, ids);
            warnings.Add(counted ? Issue.With(warning, SketchValues.Within, s.Precision) : warning);
        }

        return warnings;
    }

    // The entities, in id order, with a coordinate the complement moves by more than the rank tolerance, and those coordinates
    private static ImmutableArray<SketchFreeEntity> FreeEntities(Context context, double[] complement)
    {
        var system = context.System;
        int n = system.VariableCount;
        var free = ImmutableArray.CreateBuilder<SketchFreeEntity>();
        var moving = new List<string>();
        int current = -1;
        for (int j = 0; j <= n; j++)
        {
            if (j == n || context.EntityOf[j] != current)
            {
                if (moving.Count > 0)
                    free.Add(new SketchFreeEntity(system.Entities[current].Id, [.. moving]));
                moving.Clear();
                if (j == n)
                    break;
                current = context.EntityOf[j];
            }

            if (current < 0)
                continue;   // a parameter on a spline, of no entity

            if (complement[j] > context.RankTolerance)
                moving.Add(context.Labels[j]);
        }

        return free.ToImmutable();
    }

    /// <summary>
    /// The freedom when no row depends on the others, found from the rows as chains of differences where groups share a
    /// first term (unit 17F; <see cref="SpreadRows"/>): they span what the rows span, and keep the basis sparse where a
    /// group (every side equal to the first) spreads it over the whole group. Null if there are no such groups, or a
    /// difference is refused or comes within <paramref name="near"/> of it, so that the rows themselves must be taken to
    /// find which depend on which.
    /// </summary>
    private static FreedomResult? WhollyIndependent(Context context, double[] jacobian, double near)
    {
        var spread = context.Spread;
        if (!spread.Any)
            return null;
        var system = context.System;
        int n = system.VariableCount;
        var basis = new RowBasis(n, context.RankTolerance);
        var values = new double[48];
        foreach (int i in spread.Order)
        {
            var vars = spread.Variables[i];
            int before = spread.Previous[i];
            if (before < 0)
            {
                if (!basis.Offer(vars, context.Row(jacobian, i)) || basis.LastDistance <= near)
                    return null;
                continue;
            }

            // The row less the one before it, by the difference's variables: each a derivative of one, the other's, or both's
            ReadOnlySpan<int> mine = context.RowVariables[i], theirs = context.RowVariables[before];
            ReadOnlySpan<double> a = context.Row(jacobian, i), b = context.Row(jacobian, before);
            for (int k = 0; k < vars.Length; k++)
            {
                int p = mine.IndexOf(vars[k]), q = theirs.IndexOf(vars[k]);
                values[k] = p < 0 ? -b[q] : q < 0 ? a[p] : a[p] - b[q];
            }

            if (!basis.Offer(vars, values.AsSpan(0, vars.Length)) || basis.LastDistance <= near)
                return null;
        }

        int dof = n - basis.Rank;
        return new FreedomResult(dof, dof > 0 ? FreeEntities(context, basis.ComplementNorms()) : [], []);
    }

    /// <summary>A coefficient this small, relative to the rank tolerance, puts a row in no dependency: rounding, not structure.</summary>
    private const double InvolvedFraction = 1e-3;

    // A basis of the rows in id order (arcs' own first), over the rows marked (all if null): the basis, the owners and
    // norms of the rows accepted, and the rows refused, in the order offered
    private static (RowBasis Basis, List<int> AcceptedOwner, List<double> AcceptedNorm, List<int> Dependent) InIdOrder(
        Context context, double[] jacobian, double[] norms, bool[]? only)
    {
        var basis = new RowBasis(context.System.VariableCount, context.RankTolerance);
        var acceptedOwner = new List<int>();
        var acceptedNorm = new List<double>();
        var dependent = new List<int>();
        foreach (int i in context.RowOrder)
        {
            if (only is not null && !only[i])
                continue;
            if (basis.Offer(context.RowVariables[i], context.Row(jacobian, i)))
            {
                acceptedOwner.Add(context.System.Rows[i].Owner);
                acceptedNorm.Add(norms[i]);
            }
            else
                dependent.Add(i);
        }

        return (basis, acceptedOwner, acceptedNorm, dependent);
    }

    private static double Norm(ReadOnlySpan<double> g)
    {
        double s = 0;
        for (int i = 0; i < g.Length; i++)
            s += g[i] * g[i];
        return Math.Sqrt(s);
    }

    // ---- Conflicts ----

    /// <summary>
    /// The smallest set of constraints that can't all hold, as an error replacing 17A's not-converged or degenerate one, or
    /// null if none is certified (sketching/docs/diagnostics.md, "Conflicting constraints"); and, where none is but the
    /// solve didn't converge, the fewest constraints the search found the solver can't meet together, as a warning of its
    /// own beside 17A's error, which names those still unmet (Swarf's request 28).
    /// </summary>
    private static (Diagnostic? Conflict, Diagnostic? Suspected) Conflict(Context context, Diagnostic issue, double[] residuals)
    {
        var all = context.Constraints;
        if (all.Length == 0)
            return (null, null);

        // The search runs over a few constraints where it can, not all (unit 17F): those the failed solve left unsatisfied,
        // with the constraints next to them by the variables they share, ring by ring, until they fail on their own. A
        // conflict is among the constraints the least squares spread their error over, or next to them, and the set
        // QuickXplain finds within a failing set that holds the one it would find within all of them is that one; within
        // the few, each subset solved is small, where within all it is most of the sketch. A small subset solved from the
        // drawing can fail where the solve would have met it among more constraints, so the set found among the few must
        // be certified; if it isn't, or no few fail, the search runs over every constraint, as before.
        if (Candidates(context, residuals) is { } candidates && QuickXplain(context, [], candidates) is { Count: > 0 } few
            && Certified(context, few) is { } conflict)
            return (conflict, null);
        var set = QuickXplain(context, [], all);
        if (set.Count == 0)
            return (null, null);
        if (Certified(context, set) is { } certified)
            return (certified, null);

        // Not certified: 17A's failure stands, and the smallest set the solver can't meet together is named apart from the
        // constraints still unmet, which the error names
        if (issue.Code != SketchingDiagnostics.NotConverged)
            return (null, null);
        set.Sort();
        string[] ids = [.. set.Select(k => context.System.Owners[k])];
        string message = ids.Length == 1
            ? $"'{ids[0]}' is a constraint the solver can't meet even on its own, but it isn't certain that it can't hold: it may have a "
              + "solution the solver didn't reach from the drawing."
            : $"{Names(ids)} are the fewest constraints the solver can't meet together, but no conflict among them is certain: they may "
              + "have a solution it didn't reach from the drawing.";
        return (null, Issue.Warning(SketchingDiagnostics.SuspectedConflict, message, ids));
    }

    /// <summary>The conflict a set found by the search is, if one of the two certificates holds; else null.</summary>
    private static Diagnostic? Certified(Context context, List<int> set)
    {
        set.Sort();
        var system = context.System;
        string[] ids = [.. set.Select(k => system.Owners[k])];
        string[] projected = Projected(context, set);

        // First: a member that, where the others hold, can't come nearer to holding (its rows depend on theirs)
        foreach (int c in set)
        {
            var others = set.Where(k => k != c).ToList();
            if (Stationary(context, c, others, out double residual))
            {
                string cid = system.Owners[c];
                string[] rest = [.. others.Select(k => system.Owners[k])];
                // A constraint alone has no others to hold first: it is said on its own (Swarf's request 18, where the list
                // of the others was empty, "Where  hold")
                string message = projected.Length == 0 && rest.Length == 0
                    ? $"The constraint '{cid}' can't hold: it is {Mm(residual)} from holding and can't be brought nearer; remove or change it."
                    : projected.Length == 0
                    ? $"The constraints {Names(ids)} conflict: they can't all hold. Where {Names(rest)} {(rest.Length == 1 ? "holds" : "hold")}, "
                      + $"'{cid}' is {Mm(residual)} from holding and can't be brought nearer without breaking {(rest.Length == 1 ? "it" : "them")}; "
                      + "remove or change one of them."
                    : $"{WithProjected(ids, projected)}: they can't all hold. Where "
                      + (rest.Length == 0 ? "" : $"{Names(rest)} {(rest.Length == 1 ? "holds" : "hold")} and ")
                      + $"the projected geometry stays, '{cid}' is {Mm(residual)} from holding and can't be brought nearer; "
                      + (ids.Length == 1 ? $"remove or change '{cid}'." : "remove or change one of the constraints.");
                return Issue.With(Issue.Error(SketchingDiagnostics.Conflicting, message, [cid, .. rest, .. projected]), SketchValues.Residual, residual);
            }
        }

        // Then: the set's own least-squares end is a minimum of its residuals, not a saddle the solve stopped on
        if (set.Count > 1 && Minimum(context, set, out var furthest, out double far))
        {
            string[] ordered = [system.Owners[furthest], .. ids.Where(id => id != system.Owners[furthest]), .. projected];
            string message = (projected.Length == 0 ? $"The constraints {Names(ids)} conflict" : WithProjected(ids, projected))
                             + ": they can't all hold near the drawing. The nearest they come leaves "
                             + $"'{system.Owners[furthest]}' {Mm(far)} from holding; remove or change one of them.";
            return Issue.With(Issue.Error(SketchingDiagnostics.Conflicting, message, ordered), SketchValues.Residual, far);
        }

        return null;
    }

    // "The constraints … conflict with the projected geometry …, which doesn't move"
    private static string WithProjected(string[] ids, string[] projected) =>
        $"{(ids.Length == 1 ? "The constraint" : "The constraints")} {Names(ids)} {(ids.Length == 1 ? "conflicts" : "conflict")} "
        + $"with the projected geometry {Names(projected)}, which doesn't move";

    /// <summary>
    /// The reference geometry the rows of the constraints <paramref name="set"/> read, by id (ordinal): projected, and held
    /// by rows of its own that no search removes, so named with a conflict as a fix would be (decision 2600).
    /// </summary>
    private static string[] Projected(Context context, List<int> set)
    {
        var system = context.System;
        var inSet = new bool[system.Owners.Length];
        foreach (int k in set)
            inSet[k] = true;
        var read = new bool[system.Entities.Length];
        for (int i = 0; i < system.Rows.Length; i++)
        {
            if (!inSet[system.Rows[i].Owner])
                continue;
            foreach (int v in context.RowVariables[i])
                read[context.EntityOf[v]] = true;
        }

        return [.. Enumerable.Range(0, read.Length).Where(e => read[e] && system.Entities[e].IsReference).Select(e => system.Entities[e].Id)];
    }

    /// <summary>The most rings of neighbours the candidates for the search grow by before it runs over every constraint.</summary>
    private const int MostRings = 3;

    /// <summary>
    /// The constraints the search runs over, in id order, a set that fails on its own: those with a row the failed solve
    /// left more than the tolerance from holding, with up to <see cref="MostRings"/> rings of the constraints reading a
    /// variable theirs read, until they fail; or null, for every constraint, if none is unsatisfied, or they don't fail
    /// before they are all of them or the rings run out.
    /// </summary>
    private static int[]? Candidates(Context context, double[] residuals)
    {
        var system = context.System;
        var all = context.Constraints;
        var chosen = new bool[system.Owners.Length];
        for (int i = 0; i < residuals.Length; i++)
        {
            if (!(Math.Abs(residuals[i]) <= ConstrainedSketch.Tolerance) && !context.IsArcOwner[system.Rows[i].Owner])
                chosen[system.Rows[i].Owner] = true;
        }

        var read = new bool[system.VariableCount];
        for (int ring = 0; ; ring++)
        {
            List<int> candidates = [.. all.Where(k => chosen[k])];
            if (candidates.Count == 0 || candidates.Count == all.Length)
                return null;
            if (Fails(context, candidates, null, out _))
                return [.. candidates];
            if (ring == MostRings)
                return null;

            // The next ring: every constraint with a row reading a variable a chosen one's rows read
            for (int i = 0; i < system.Rows.Length; i++)
            {
                if (chosen[system.Rows[i].Owner])
                {
                    foreach (int v in context.RowVariables[i])
                        read[v] = true;
                }
            }

            for (int i = 0; i < system.Rows.Length; i++)
            {
                int owner = system.Rows[i].Owner;
                if (chosen[owner] || context.IsArcOwner[owner])
                    continue;
                foreach (int v in context.RowVariables[i])
                {
                    if (read[v])
                    {
                        chosen[owner] = true;
                        break;
                    }
                }
            }
        }
    }

    /// <summary>
    /// Junker's QuickXplain (2004): a minimal subset of <paramref name="candidates"/> that, with <paramref name="background"/>,
    /// fails to solve, given that all of them together fail. Candidates are split in their order (ids'), so the set is
    /// deterministic; it takes about 2k·log₂(n/k) + 2k solves for a set of k among n.
    /// </summary>
    private static List<int> QuickXplain(Context context, List<int> background, int[] candidates) =>
        Explain(context, background, hasDelta: false, [.. candidates]);

    private static List<int> Explain(Context context, List<int> background, bool hasDelta, List<int> candidates)
    {
        if (hasDelta && Fails(context, background, null, out _))
            return [];
        if (candidates.Count == 1)
            return [.. candidates];
        int half = candidates.Count / 2;
        var first = candidates.GetRange(0, half);
        var second = candidates.GetRange(half, candidates.Count - half);
        var d2 = Explain(context, [.. background, .. first], first.Count > 0, second);
        var d1 = Explain(context, [.. background, .. d2], d2.Count > 0, first);
        return [.. d1, .. d2];
    }

    /// <summary>
    /// Whether the sketch with only the constraints <paramref name="owners"/> (and the arcs' own equations) fails to solve
    /// from <paramref name="start"/> (the drawing if null): its equations not converged, or its geometry collapsed. The
    /// checks after the equations (an angle's sense, within ends) are not judged: a conflict is of equations.
    /// <paramref name="x"/> is where it ended.
    /// </summary>
    private static bool Fails(Context context, List<int> owners, double[]? start, out double[] x)
    {
        // A set solved from the drawing gives the same answer each time it is asked (unit 17F: the search and the
        // certificates ask some twice)
        string? key = null;
        if (start is null)
        {
            key = string.Join(",", owners.Order());
            if (context.Verdicts.TryGetValue(key, out var known))
            {
                x = (double[])known.X.Clone();
                return known.Failed;
            }
        }

        // Each subset solved is a step of the search, which can be long on a large sketch: it obeys the cancellation
        Cancellation.Current.ThrowIfCancellationRequested();
        var subsystem = Subsystem(context, owners);
        var outcome = SketchSolver.Run(subsystem, start ?? subsystem.Start);
        x = outcome.X;
        // A line shrunk too short to hold its angle doesn't make a subset fail: a subset with fewer constraints than the
        // sketch is often met nearest the drawing by shrinking a line it would turn among them all, and counting that a
        // failure sent the search to sets that can hold (the review of 7236255dd, poly766). The solve's own verdict counts it
        bool failed = !(MaxAbs(outcome.Residuals) <= ConstrainedSketch.Tolerance) || Collapsed(subsystem, outcome.X);
        if (key is not null)
            context.Verdicts.Add(key, (failed, (double[])x.Clone()));
        return failed;
    }

    // The sketch's system with only the constraints 'owners' (and every entity, so the variables are the same)
    private static SketchSystem Subsystem(Context context, List<int> owners)
    {
        var system = context.System;
        var keep = new HashSet<string>(owners.Select(k => system.Owners[k]), StringComparer.Ordinal);   // membership only
        return new SketchSystem(system.Sketch.Keeping(c => c.IsDriven || keep.Contains(c.Id)), system);
    }

    private static double MaxAbs(double[] r)
    {
        double max = 0;
        foreach (double v in r)
        {
            if (!(Math.Abs(v) <= max))
                max = Math.Abs(v);
        }

        return max;
    }

    private static bool Collapsed(SketchSystem system, double[] x)
    {
        foreach (var offset in system.OffsetRadii)
        {
            if (!(offset.Left(x) > ConstrainedSketch.Tolerance))
                return true;
        }

        foreach (var e in system.Entities)
        {
            int o = system.Offset(e.Id);
            int count = e.CoordinateCount;
            if (SketchSolver.IsDegenerate(e.With(x.AsSpan(o, count)), out _))
                return true;
        }

        return false;
    }

    /// <summary>
    /// The first certificate of conflict: where <paramref name="others"/> hold (their solution nearest the drawing, and a
    /// second found by moving along their free directions), a row of <paramref name="member"/> is unsatisfied and
    /// depends on their rows, so no motion keeping them brings it nearer to holding. <paramref name="residual"/> is that
    /// row's residual at the first point.
    /// </summary>
    private static bool Stationary(Context context, int member, List<int> others, out double residual)
    {
        residual = 0;
        if (Fails(context, others, null, out var x1) || !DependentAndUnsatisfied(context, member, others, x1, out residual, out var basis))
            return false;
        int n = context.System.VariableCount;
        if (basis.Rank == n)
            return true;   // the others leave nothing free: the member's residual is what it is

        // A generic direction among the free ones: fixed weights of alternating sign, never all alike (summed without
        // making the free directions, which for a large sketch are hundreds of vectors as long as it; unit 17F)
        var z = basis.Combine(a =>
        {
            double phase = (a + 1) * 0.6180339887498949;
            return (1 + (phase - Math.Floor(phase))) * (a % 2 == 0 ? 1 : -1);
        });

        double peak = 0;
        for (int j = 0; j < n; j++)
            peak = Math.Max(peak, Math.Abs(z[j]));
        if (peak == 0)
            return false;
        double step = 1e-3 * context.Size / peak;
        var start = new double[n];
        for (int j = 0; j < n; j++)
            start[j] = x1[j] + step * z[j];
        return !Fails(context, others, start, out var x2) && DependentAndUnsatisfied(context, member, others, x2, out _, out _);
    }

    private static bool DependentAndUnsatisfied(Context context, int member, List<int> others, double[] x, out double residual, out RowBasis basis)
    {
        var system = context.System;
        int n = system.VariableCount;
        var (r, j) = context.Evaluate(x);
        var inOthers = new bool[system.Owners.Length];
        foreach (int k in others)
            inOthers[k] = true;
        basis = new RowBasis(n, context.RankTolerance);
        foreach (int i in context.SpreadOrder)   // only the span matters here
        {
            int owner = system.Rows[i].Owner;
            if (context.IsArcOwner[owner] || inOthers[owner])
                basis.Offer(context.RowVariables[i], context.Row(j, i));
        }

        residual = 0;
        bool found = false;
        for (int i = 0; i < system.Rows.Length; i++)
        {
            if (system.Rows[i].Owner != member || !(Math.Abs(r[i]) > ConstrainedSketch.Tolerance))
                continue;
            var (g, scale) = DirectionGradient(system.Rows[i], x, r[i], context.RowVariables[i], context.Row(j, i));
            double norm = Norm(g);

            // Dependent, or with no first-order part at all: a gradient that moves the row by no more than the tolerance
            // across the sketch is none (unit 17F: a row at its extremum, as perpendicular is where parallel holds, has a
            // gradient of rounding, whose direction is noise)
            if (!(norm * scale > context.RankTolerance) || !(basis.Distance(context.RowVariables[i], g) > context.RankTolerance * norm))
            {
                if (!found || Math.Abs(r[i]) > residual)
                    residual = Math.Abs(r[i]);
                found = true;
            }
        }

        return found;
    }

    /// <summary>
    /// A row's gradient, judged for what its equation says rather than how its residual is scaled: a row that is one
    /// Angle term, |u|·sin(φ − θ) (parallel, perpendicular, an angle, a sweep, tangency at end points), is divided by |u|,
    /// leaving sin(φ − θ), a function of the directions alone, so that shrinking u towards nothing doesn't count as
    /// bringing it nearer to holding. Its gradient is (∇row − (row/|u|)·∇|u|)/|u|. Other rows are lengths already. The
    /// scale is what turns the gradient back into the row's own units: |u|, or 1.
    /// </summary>
    private static (double[] Gradient, double Scale) DirectionGradient(in Row row, double[] x, double residual, int[] variables, ReadOnlySpan<double> gradient)
    {
        var g = gradient.ToArray();
        if (row.T1.Kind != TermKind.Angle || row.T2.Kind != TermKind.None || row.Constant != 0)
            return (g, 1);
        int a = row.T1.I0, b = row.T1.I1;
        double ux = x[b] - x[a], uy = x[b + 1] - x[a + 1];
        double length = Math.Sqrt(ux * ux + uy * uy);
        if (length == 0)
            return (g, 1);
        double f = residual / length;
        int ka = Array.IndexOf(variables, a), kb = Array.IndexOf(variables, b);   // the row reads both points
        g[kb] -= f * ux / length;
        g[kb + 1] -= f * uy / length;
        g[ka] += f * ux / length;
        g[ka + 1] += f * uy / length;
        for (int c = 0; c < g.Length; c++)
            g[c] /= length;
        return (g, length);
    }

    /// <summary>
    /// The second certificate: the set's own solve from the drawing stalls (no step lowers its residuals), uncollapsed and
    /// near the drawing (nothing moved further than the sketch's extent), at a stationary point of its sum of squared
    /// residuals that is a minimum, not a saddle: the Hessian, reduced to the directions the Jacobian leaves free, has no
    /// negative eigenvalue. <paramref name="furthest"/> is the owner furthest from holding there.
    /// </summary>
    private static bool Minimum(Context context, List<int> set, out int furthest, out double far)
    {
        furthest = set[0];
        far = 0;
        var system = context.System;
        int n = system.VariableCount;
        // Collapsed as the set's own system judges it: an offset past its centre is the set's only where the set holds the offset
        var subsystem = Subsystem(context, set);
        if (!Fails(context, set, null, out var x) || Collapsed(subsystem, x))
            return false;

        // The solve stops after its 100 steps however slowly it is still going: go on down to where no step lowers the
        // residuals (a few more rounds at most), so that the point judged is one the damped phase stalls at
        int m = subsystem.Rows.Length;
        var sr = new double[m];
        var sj = new double[m * n];
        SketchSolver.Evaluate(subsystem, x, sr, sj);
        bool stalled = false;
        for (int round = 0; round < MoreRounds && !stalled; round++)
            stalled = SketchSolver.Damped(subsystem, ref x, ref sr, ref sj) < SketchSolver.MaxSteps;
        if (!stalled || Collapsed(subsystem, x))
            return false;   // still going down after all the rounds, or collapsed

        // Near the drawing: nothing moved further than the sketch's extent. A stall far away is the residuals levelling off
        // towards infinity (an arc's centre run off until it is nearly a line), not a minimum among shapes like the one drawn
        for (int c = 0; c < n; c++)
        {
            if (!(Math.Abs(x[c] - system.Start[c]) <= context.Size))
                return false;
        }
        var rows = new List<int>();
        var inSet = new bool[system.Owners.Length];
        foreach (int k in set)
            inSet[k] = true;
        foreach (int i in context.RowOrder)
        {
            if (context.IsArcOwner[system.Rows[i].Owner] || inSet[system.Rows[i].Owner])
                rows.Add(i);
        }

        var (r, j) = context.Evaluate(x);
        double rNorm2 = 0, jNorm2 = 0;
        foreach (int i in rows)
        {
            rNorm2 += r[i] * r[i];
            foreach (double d in context.Row(j, i))
                jNorm2 += d * d;
            double a = Math.Abs(r[i]);
            int owner = system.Rows[i].Owner;
            if (!context.IsArcOwner[owner] && (a > far || (a == far && string.CompareOrdinal(system.Owners[owner], system.Owners[furthest]) < 0)))
            {
                far = a;
                furthest = owner;
            }
        }

        // Stationary: the gradient Jᵀr small beside |J|·|r|
        double[] gradient = Gradient(context, rows, x);
        if (!(Norm(gradient) <= 1e-8 * Math.Sqrt(jNorm2 * rNorm2)))
            return false;

        var basis = new RowBasis(n, context.RankTolerance);
        foreach (int i in context.SpreadOrder)   // only the span matters here
        {
            if (context.IsArcOwner[system.Rows[i].Owner] || inSet[system.Rows[i].Owner])
                basis.Offer(context.RowVariables[i], context.Row(j, i));
        }

        // The free directions at the variables the set's rows read: at any other, the free direction is the variable's
        // own, the gradient doesn't change along it and its row and column of the reduced Hessian are zeros, which leave
        // the smallest eigenvalue's sign and the scale as they are (unit 17F: a large sketch has hundreds of them)
        var read = new bool[n];
        foreach (int i in rows)
        {
            foreach (int v in context.RowVariables[i])
                read[v] = true;
        }

        var z = basis.Complement(read);
        int f = z.Length;
        if (f == 0)
            return true;

        // The reduced Hessian Zᵀ·H·Z, H·z by central differences of the gradient along z
        double h = 1e-6 * context.Size;
        var hz = new double[f][];
        var plus = new double[n];
        var minus = new double[n];
        for (int a = 0; a < f; a++)
        {
            for (int c = 0; c < n; c++)
            {
                plus[c] = x[c] + h * z[a][c];
                minus[c] = x[c] - h * z[a][c];
            }

            double[] gp = Gradient(context, rows, plus), gm = Gradient(context, rows, minus);
            hz[a] = new double[n];
            for (int c = 0; c < n; c++)
                hz[a][c] = (gp[c] - gm[c]) / (2 * h);
        }

        var reduced = new double[f, f];
        double scale = 0;
        for (int a = 0; a < f; a++)
        {
            for (int b = 0; b < f; b++)
            {
                double s = 0;
                for (int c = 0; c < n; c++)
                    s += z[b][c] * hz[a][c];
                reduced[a, b] = s;
            }
        }

        for (int a = 0; a < f; a++)
        {
            for (int b = a + 1; b < f; b++)
            {
                double s = 0.5 * reduced[a, b] + 0.5 * reduced[b, a];
                reduced[a, b] = s;
                reduced[b, a] = s;
            }

            scale = Math.Max(scale, Math.Abs(reduced[a, a]));
        }

        // The Hessian of ½|r|² is JᵀJ + Σ rᵢ∇²rᵢ; a curvature this small beside |r|²/size² counts as none
        double threshold = 1e-6 * Math.Max(scale, rNorm2 / (context.Size * context.Size));
        return SmallestEigenvalue(reduced) >= -threshold;
    }

    // Jᵀr over the given rows at x
    private static double[] Gradient(Context context, List<int> rows, double[] x)
    {
        int n = context.System.VariableCount;
        var g = new double[n];
        var gradient = new double[n];
        foreach (int i in rows)
        {
            // Only these rows, each as Evaluate gives it
            double r = Equations.Evaluate(context.System.Rows[i], x, gradient);
            var vars = context.RowVariables[i];
            for (int c = 0; c < vars.Length; c++)
            {
                g[vars[c]] += gradient[vars[c]] * r;
                gradient[vars[c]] = 0;
            }
        }

        return g;
    }

    /// <summary>The smallest eigenvalue of a symmetric matrix, by cyclic Jacobi rotations (Golub and Van Loan, 8.5), in a fixed order.</summary>
    internal static double SmallestEigenvalue(double[,] a)
    {
        int n = a.GetLength(0);
        a = (double[,])a.Clone();
        for (int sweep = 0; sweep < 50; sweep++)
        {
            double off = 0, all = 0;
            for (int p = 0; p < n; p++)
            {
                for (int q = 0; q < n; q++)
                {
                    all += a[p, q] * a[p, q];
                    if (p != q)
                        off += a[p, q] * a[p, q];
                }
            }

            if (!(off > 1e-30 * all))
                break;
            for (int p = 0; p < n - 1; p++)
            {
                for (int q = p + 1; q < n; q++)
                {
                    double apq = a[p, q];
                    if (apq == 0)
                        continue;
                    double theta = (a[q, q] - a[p, p]) / (2 * apq);
                    double t = (theta >= 0 ? 1 : -1) / (Math.Abs(theta) + Math.Sqrt(theta * theta + 1));
                    double c = 1 / Math.Sqrt(t * t + 1), s = t * c;
                    for (int k = 0; k < n; k++)
                    {
                        double akp = a[k, p], akq = a[k, q];
                        a[k, p] = c * akp - s * akq;
                        a[k, q] = s * akp + c * akq;
                    }

                    for (int k = 0; k < n; k++)
                    {
                        double apk = a[p, k], aqk = a[q, k];
                        a[p, k] = c * apk - s * aqk;
                        a[q, k] = s * apk + c * aqk;
                    }
                }
            }
        }

        double min = double.PositiveInfinity;
        for (int p = 0; p < n; p++)
            min = Math.Min(min, a[p, p]);
        return min;
    }

    // ---- Tangencies touching at one point ----

    /// <summary>
    /// Two tangencies between curves, written as distances, touching a curve they share at the same point (unit 17E;
    /// sketching/docs/diagnostics.md, "Ambiguous"): one warning for each pair, in the rows' order. Each distance has a
    /// double root where its curves touch; two meeting at one point make their rows dependent there although each is
    /// needed elsewhere, so the rank, judged to first order, can't be trusted, and the equations met within the tolerance
    /// leave the touching points up to about √(2·tolerance·size) from where they should be. That, twice over, is how near
    /// the two points must be.
    /// </summary>
    private static List<Diagnostic> Touching(Context context, ConstrainedSketch solved)
    {
        var found = new List<Diagnostic>();
        var tangents = context.System.CurveTangents;
        if (tangents.Length < 2)
            return found;
        var at = new Point2D?[tangents.Length];
        for (int t = 0; t < tangents.Length; t++)
            at[t] = TouchPoint(solved, tangents[t]);
        double near = 2 * Math.Sqrt(2 * ConstrainedSketch.Tolerance * context.Size);
        for (int a = 0; a < tangents.Length; a++)
        {
            for (int b = a + 1; b < tangents.Length; b++)
            {
                var (ta, tb) = (tangents[a], tangents[b]);
                string? common = ta.First == tb.First || ta.First == tb.Second ? ta.First
                               : ta.Second == tb.First || ta.Second == tb.Second ? ta.Second : null;
                if (common is null || at[a] is not { } pa || at[b] is not { } pb || !(SketchEntity.Distance(pa, pb) <= near))
                    continue;
                string ida = context.System.Owners[ta.Owner], idb = context.System.Owners[tb.Owner];
                string[] curves = [.. new[] { ta.First, ta.Second, tb.First, tb.Second }.Distinct().Order(StringComparer.Ordinal)];
                string message = $"'{ida}' and '{idb}' touch '{common}' at the same point ({Mm(SketchEntity.Distance(pa, pb))} apart), though no point is held "
                                 + "there: the degrees of freedom and redundancy can't be judged there for certain, and the curves' positions there are only "
                                 + $"within about {Mm(near / 2)}. If they are meant to touch at one point, add a point there on each curve (On), and the "
                                 + "tangencies are written at it.";
                var warning = Issue.Warning(SketchingDiagnostics.Ambiguous, message, [ida, idb, .. curves]);
                found.Add(Issue.With(Issue.With(warning, SketchValues.Within, near / 2), SketchValues.Apart, SketchEntity.Distance(pa, pb)));
            }
        }

        return found;
    }

    // Where a tangency written as a distance touches: the foot of the centre on the line, or the point on the line of
    // centres at the first's radius (outside), or at the larger's radius from its centre towards the smaller's (inside);
    // null if the centres meet
    private static Point2D? TouchPoint(ConstrainedSketch sketch, CurveTangent tangent)
    {
        var first = sketch.Entity(tangent.First);
        var second = sketch.Entity(tangent.Second);
        if (first is SketchLine tangentLine && second is IEllipse ellipse)
            return EllipseGeometry.LineTouch(ellipse, tangentLine.Start, tangentLine.End);
        if (first is SketchLine line)
        {
            var (c, _) = Round(second);
            double dx = line.End.X - line.Start.X, dy = line.End.Y - line.Start.Y;
            double d2 = dx * dx + dy * dy;
            if (d2 == 0)
                return null;
            double t = ((c.X - line.Start.X) * dx + (c.Y - line.Start.Y) * dy) / d2;
            return new Point2D(line.Start.X + t * dx, line.Start.Y + t * dy);
        }

        var (c1, r1) = Round(first);
        var (c2, r2) = Round(second);
        if (!tangent.Outside && r2 > r1)
            (c1, r1, c2) = (c2, r2, c1);
        double ux = c2.X - c1.X, uy = c2.Y - c1.Y;
        double u = Math.Sqrt(ux * ux + uy * uy);
        return u == 0 ? null : new Point2D(c1.X + r1 * ux / u, c1.Y + r1 * uy / u);
    }

    private static (Point2D Center, double Radius) Round(SketchEntity entity) => entity switch
    {
        SketchCircle circle => (circle.Center, circle.Radius),
        SketchArc arc => (arc.Center, arc.Radius),
        _ => throw new InvalidOperationException("A tangency's second curve is a circle or an arc."),
    };

    // ---- Flips ----

    /// <summary>
    /// The configuration signs of the drawing that the solution changed, as one warning, or null (sketching/docs/diagnostics.md,
    /// "Flips"). Each sign is compared only where it is clear, a length of more than the tolerance, both drawn and solved.
    /// </summary>
    private static Diagnostic? Flips(ConstrainedSketch drawn, ConstrainedSketch solved)
    {
        var what = new List<string>();
        var entities = new List<string>();
        var constraints = new List<string>();

        void Flip(string text, string? constraint, params string[] ids)
        {
            what.Add(text);
            foreach (string id in ids)
            {
                if (!entities.Contains(id))
                    entities.Add(id);
            }

            if (constraint is not null && !constraints.Contains(constraint))
                constraints.Add(constraint);
        }

        // Arcs: which side of the chord the centre is on, less or more than a half turn
        foreach (var entity in drawn.Entities.OrderBy(e => e.Id, StringComparer.Ordinal))
        {
            if (entity is SketchEllipseArc beforeArc)
            {
                var afterArc = (SketchEllipseArc)solved.Entity(entity.Id);
                if (Differ(Bulge(beforeArc.Center, beforeArc.Start, beforeArc.End), Bulge(afterArc.Center, afterArc.Start, afterArc.End)))
                    Flip($"'{entity.Id}' bulges the other way (more or less than half its ellipse, the reverse of the drawing)", null, entity.Id);
            }

            if (entity is IEllipse beforeEllipse)
            {
                // An ellipse whose minor radius has become the larger: the same ellipse, its axes' roles swapped (unit 19D1)
                var afterEllipse = (IEllipse)solved.Entity(entity.Id);
                double b = SketchEntity.Distance(beforeEllipse.Center, beforeEllipse.MajorAxisEnd) - beforeEllipse.MinorRadius;
                double a = SketchEntity.Distance(afterEllipse.Center, afterEllipse.MajorAxisEnd) - afterEllipse.MinorRadius;
                if (Differ(b, a))
                    Flip($"'{entity.Id}' has its minor radius {(a < 0 ? "the larger, drawn the smaller" : "the smaller, drawn the larger")}: its major axis is now its minor", null, entity.Id);
            }

            if (entity is not SketchArc before)
                continue;
            var after = (SketchArc)solved.Entity(entity.Id);
            if (Differ(Bulge(before), Bulge(after)))
                Flip($"'{entity.Id}' bulges the other way (it sweeps {Deg(Sweep(after))}, drawn {Deg(Sweep(before))})", null, entity.Id);
        }

        foreach (var k in drawn.Constraints.OrderBy(c => c.Id, StringComparer.Ordinal))
        {
            if (k.IsDriven)
                continue;
            var refs = k.References;
            switch (k.Kind)
            {
                case SketchConstraintKind.Coincident:
                {
                    // A corner of two lines: the turn from one line's far end, through the joint, to the other's far end
                    if (Corner(drawn, refs[0], refs[1], out double b) && Corner(solved, refs[0], refs[1], out double a) && Differ(b, a))
                        Flip($"the corner where '{k.Id}' joins '{EntityId(refs[0])}' and '{EntityId(refs[1])}' turns the other way", k.Id, EntityId(refs[0]), EntityId(refs[1]));
                    break;
                }

                case SketchConstraintKind.Horizontal or SketchConstraintKind.Vertical when refs.Length == 1:
                {
                    int axis = k.Kind == SketchConstraintKind.Horizontal ? 0 : 1;
                    var l0 = SketchEntity.Axis(drawn.Entity(refs[0]));
                    var l1 = SketchEntity.Axis(solved.Entity(refs[0]));
                    double b = axis == 0 ? l0.End.X - l0.Start.X : l0.End.Y - l0.Start.Y;
                    double a = axis == 0 ? l1.End.X - l1.Start.X : l1.End.Y - l1.Start.Y;
                    if (Differ(b, a))
                        Flip($"'{refs[0]}' runs the other way ('{k.Id}')", k.Id, refs[0]);
                    break;
                }

                case SketchConstraintKind.Parallel or SketchConstraintKind.Collinear:
                {
                    if (Differ(PairSign(drawn, refs, dot: true), PairSign(solved, refs, dot: true)))
                        Flip($"'{refs[0]}' and '{refs[1]}' point {(PairSign(solved, refs, dot: true) < 0 ? "opposite ways, drawn the same way" : "the same way, drawn opposite ways")} ('{k.Id}')",
                             k.Id, refs[0], refs[1]);
                    break;
                }

                case SketchConstraintKind.Perpendicular:
                {
                    if (Differ(PairSign(drawn, refs, dot: false), PairSign(solved, refs, dot: false)))
                        Flip($"'{refs[1]}' turns the other way from '{refs[0]}' ('{k.Id}')", k.Id, refs[0], refs[1]);
                    break;
                }

                case SketchConstraintKind.Tangent when refs[0].Contains('.'):
                {
                    if (Differ(TangentSign(drawn, refs[0], refs[1]), TangentSign(solved, refs[0], refs[1])))
                        Flip($"'{k.Id}' joins '{EntityId(refs[0])}' and '{EntityId(refs[1])}' on the other side (a cusp where the drawing was smooth, or the reverse)",
                             k.Id, EntityId(refs[0]), EntityId(refs[1]));
                    break;
                }

                case SketchConstraintKind.Symmetric when !refs[2].Contains('.') && drawn.Entity(refs[2]) is SketchLine or IEllipse:
                {
                    if (Differ(SideOf(drawn, refs[0], refs[2]), SideOf(solved, refs[0], refs[2])))
                        Flip($"'{k.Id}' has '{refs[0]}' and '{refs[1]}' swapped across '{refs[2]}'", k.Id, EntityId(refs[0]), EntityId(refs[1]), refs[2]);
                    break;
                }
            }
        }

        if (what.Count == 0)
            return null;
        string message = "The solution differs from the drawing: " + string.Join("; ", what) + ". Check it is the shape meant, or redraw it nearer.";
        return Issue.Warning(SketchingDiagnostics.Flipped, message, [.. entities, .. constraints]);
    }

    // Both clearly signed (beyond the tolerance), and of opposite signs
    private static bool Differ(double before, double after) =>
        Math.Abs(before) > ConstrainedSketch.Tolerance && Math.Abs(after) > ConstrainedSketch.Tolerance && (before > 0) != (after > 0);

    private static string EntityId(string reference)
    {
        int dot = reference.IndexOf('.');
        return dot < 0 ? reference : reference[..dot];
    }

    // cross(S − c, E − c)/|E − c|: positive for less than a half turn
    private static double Bulge(SketchArc arc) => Bulge(arc.Center, arc.Start, arc.End);

    private static double Bulge(Point2D center, Point2D start, Point2D end)
    {
        double ux = start.X - center.X, uy = start.Y - center.Y;
        double vx = end.X - center.X, vy = end.Y - center.Y;
        double length = Math.Sqrt(vx * vx + vy * vy);
        return length == 0 ? 0 : (ux * vy - uy * vx) / length;
    }

    private static double Sweep(SketchArc arc)
    {
        double ux = arc.Start.X - arc.Center.X, uy = arc.Start.Y - arc.Center.Y;
        double vx = arc.End.X - arc.Center.X, vy = arc.End.Y - arc.Center.Y;
        double angle = KerfAngles.Atan2Degrees(ux * vy - uy * vx, ux * vx + uy * vy);
        return angle < 0 ? angle + 360 : angle;
    }

    // The turn at a joint of two lines' ends: cross(far₁ − joint₁, far₂ − joint₂)/max length; false if either isn't a line's end
    private static bool Corner(ConstrainedSketch sketch, string p, string q, out double turn)
    {
        turn = 0;
        var (e1, i1) = sketch.ResolvePoint(p, nameof(p));
        var (e2, i2) = sketch.ResolvePoint(q, nameof(q));
        if (e1 is not SketchLine l1 || e2 is not SketchLine l2 || e1.Id == e2.Id)
            return false;
        Point2D j1 = l1.PointAt(i1), f1 = l1.PointAt(1 - i1), j2 = l2.PointAt(i2), f2 = l2.PointAt(1 - i2);
        double ux = f1.X - j1.X, uy = f1.Y - j1.Y, vx = f2.X - j2.X, vy = f2.Y - j2.Y;
        double length = Math.Max(Math.Sqrt(ux * ux + uy * uy), Math.Sqrt(vx * vx + vy * vy));
        if (length == 0)
            return false;
        turn = (ux * vy - uy * vx) / length;
        return true;
    }

    // dot(d₁, d₂)/|d₂| or cross(d₁, d₂)/|d₂| of two lines
    private static double PairSign(ConstrainedSketch sketch, ImmutableArray<string> refs, bool dot)
    {
        var l1 = SketchEntity.Axis(sketch.Entity(refs[0]));
        var l2 = SketchEntity.Axis(sketch.Entity(refs[1]));
        double ux = l1.End.X - l1.Start.X, uy = l1.End.Y - l1.Start.Y, vx = l2.End.X - l2.Start.X, vy = l2.End.Y - l2.Start.Y;
        double length = Math.Sqrt(vx * vx + vy * vy);
        if (length == 0)
            return 0;
        return (dot ? ux * vx + uy * vy : ux * vy - uy * vx) / length;
    }

    // At end points: a line and an arc, cross(P − c, d)/|d|; two arcs, dot(P₁ − c₁, P₂ − c₂)/|P₂ − c₂|; an elliptical
    // arc's normal at its end in place of P − c; a spline's end leg l (in the curve's direction) and a line, dot(d, l)/|l|,
    // an arc or elliptical arc, cross(P − c, l)/|l| (its normal for P − c), or another's end leg v, dot(v, l)/|l|
    private static double TangentSign(ConstrainedSketch sketch, string first, string second)
    {
        var (ea, ia) = sketch.ResolvePoint(first, nameof(first));
        var (eb, ib) = sketch.ResolvePoint(second, nameof(second));
        if (ea is SketchSpline || eb is SketchSpline)
        {
            var (spline, index, other, otherIndex) = ea is SketchSpline ? ((SketchSpline)ea, ia, eb, ib) : ((SketchSpline)eb, ib, ea, ia);
            var (lx, ly) = EndLeg(spline, index);
            double leg = Math.Sqrt(lx * lx + ly * ly);
            if (leg == 0)
                return 0;
            switch (other)
            {
                case SketchLine line:
                    return ((line.End.X - line.Start.X) * lx + (line.End.Y - line.Start.Y) * ly) / leg;
                case SketchSpline otherSpline:
                {
                    var (vx, vy) = EndLeg(otherSpline, otherIndex);
                    return (vx * lx + vy * ly) / leg;
                }

                default:
                {
                    var (nx, ny) = Outward(other, otherIndex);
                    return (nx * ly - ny * lx) / leg;
                }
            }
        }

        if (ea is SketchLine || eb is SketchLine)
        {
            var (line, arc, index) = ea is SketchLine ? ((SketchLine)ea, eb, ib) : ((SketchLine)eb, ea, ia);
            var (nx, ny) = Outward(arc, index);
            double dx = line.End.X - line.Start.X, dy = line.End.Y - line.Start.Y;
            double length = Math.Sqrt(dx * dx + dy * dy);
            return length == 0 ? 0 : (nx * dy - ny * dx) / length;
        }

        var (ux, uy) = Outward(ea, ia);
        var (wx, wy) = Outward(eb, ib);
        double w = Math.Sqrt(wx * wx + wy * wy);
        return w == 0 ? 0 : (ux * wx + uy * wy) / w;

        static (double X, double Y) Outward(SketchEntity curve, int index)
        {
            Point2D p = curve.PointAt(index), c = curve.PointAt(0);
            return curve is IEllipse ellipse ? EllipseGeometry.Normal(ellipse, p) : (p.X - c.X, p.Y - c.Y);
        }
    }

    // A spline's end leg at its first or last control point, in the curve's direction
    private static (double X, double Y) EndLeg(SketchSpline spline, int index)
    {
        var points = spline.ControlPoints;
        var (from, to) = index == 0 ? (points[0], points[1]) : (points[index - 1], points[index]);
        return (to.X - from.X, to.Y - from.Y);
    }

    // A point's signed distance from a line, left positive
    private static double SideOf(ConstrainedSketch sketch, string point, string line)
    {
        var p = sketch.Position(point);
        var l = SketchEntity.Axis(sketch.Entity(line));
        double dx = l.End.X - l.Start.X, dy = l.End.Y - l.Start.Y;
        double length = Math.Sqrt(dx * dx + dy * dy);
        return length == 0 ? 0 : (dx * (p.Y - l.Start.Y) - dy * (p.X - l.Start.X)) / length;
    }

    // ---- Words ----

    /// <summary>Ids in quotes, joined as a list is said: 'a', 'b' and 'c'.</summary>
    internal static string Names(IReadOnlyList<string> ids) => ids.Count switch
    {
        0 => "",
        1 => $"'{ids[0]}'",
        _ => string.Join(", ", ids.Take(ids.Count - 1).Select(id => $"'{id}'")) + $" and '{ids[^1]}'",
    };

    private static string Mm(double value) => value.ToString("G4", CultureInfo.InvariantCulture) + " mm";

    private static string Deg(double value) => value.ToString("G4", CultureInfo.InvariantCulture) + "°";
}
