using System.Globalization;
using Kerf.Sketching.Solving;

namespace Kerf.Sketching.Diagnostics;

/// <summary>
/// Whether another answer of a solved sketch may lie within a stated distance d (Swarf's request 24;
/// sketching/docs/diagnostics.md, "Another answer near"). Two answers are two solutions of the equations; their distance
/// is that between their vectors of coordinates, the solver's own measure of "nearest". Silence is given only where it is
/// proved:
/// <list type="bullet">
/// <item>J is the Jacobian of the rows accepted (a redundant row adds no answer), with every variable a row holds alone (a
/// fix, a dimensioned radius) a constant. L bounds how fast J changes anywhere within d of the solution: each row's
/// Hessian bounded over that whole ball from its own kind of term (<see cref="RowBound"/>), and
/// L = √(max over variables of Σ Bᵢ² over the rows reading it), so ‖J(y) − J(x)‖ ≤ L·|y − x| there.</item>
/// <item>The answer is met only within the tolerance: the exact one lies within δ₀ of it (<see cref="Threshold"/>). With no
/// freedoms, if every singular value of J is more than L·(d/2 + δ₀), the mean of J along the way from the exact answer to
/// any point within d stays invertible, and no other answer lies within d. With freedoms, if every one is more than
/// L·(3d/2 + δ₀), no other sheet of answers comes within d: every answer within d is on the exact answer's own sheet.</item>
/// <item>That every singular value is more than s is a count, never an estimate (an estimate errs towards "far"): the
/// LDLᵀ of J·Jᵀ − (s² + its rounding)·I has no pivot that isn't positive, and its growth is small enough for its signs
/// to be read (<see cref="GramFactor"/>).</item>
/// </list>
/// Anything else is said: a term whose curvature it can't bound over the ball (a point on a spline, an ellipse's rows, a
/// length the ball could bring to zero) can't be judged; otherwise another answer isn't ruled out, with where the second
/// root along the weakest direction lies (2σ/|q| away, found by solving from there where there are no freedoms) as a guide.
/// </summary>
internal static class OtherAnswers
{
    private const int Iterations = 8;
    private const double Involved = 0.1;   // a row or coordinate within a tenth of the largest is named

    public static Diagnostic? Check(SketchDiagnostics.Context context, double[] x, double within, IReadOnlyList<Diagnostic> said)
    {
        var system = context.System;
        int n = system.VariableCount;
        var (_, jacobian) = context.Evaluate(x);   // at the answer met, for which rows are accepted; then at x' below

        // The rows accepted, as the degrees of freedom take them
        var basis = new RowBasis(n, context.RankTolerance);
        var accepted = new List<int>();
        foreach (int i in context.SpreadOrder)
        {
            if (basis.Offer(context.RowVariables[i], context.Row(jacobian, i)))
                accepted.Add(i);
        }

        accepted.Sort();

        // A variable a row holds alone (a fix, a radius dimensioned) is a constant: every answer keeps it, so it and its row
        // are taken out, and the other rows read the rest
        var pinned = new bool[n];
        var kept = new List<int>();
        var pins = new List<int>();
        foreach (int i in accepted)
        {
            var row = system.Rows[i];
            if (row.T2.Kind == TermKind.None && row.T1.Kind == TermKind.Linear && row.T1.I1 < 0 && row.T1.I2 < 0 && !pinned[row.T1.I0])
            {
                pinned[row.T1.I0] = true;
                pins.Add(i);
            }
            else
            {
                kept.Add(i);
            }
        }

        int a = kept.Count;
        int free = 0;
        for (int j = 0; j < n; j++)
        {
            if (!pinned[j])
                free++;
        }

        bool freedoms = free > a;
        // The answer is met only within the tolerance. The exact one has the variables held exactly where their rows hold
        // them: x' is the answer met with those set so, and everything from here is worked out at x' (J, the residual, the
        // bounds over the ball), so that by Kantorovich's theorem from x' the exact answer is within ε of it
        var snapped = (double[])x.Clone();
        foreach (int i in pins)
            snapped[system.Rows[i].T1.I0] = -system.Rows[i].Constant / system.Rows[i].T1.D0;
        x = snapped;
        jacobian = context.Evaluate(x).J;
        double residual = 0;
        foreach (int i in kept)
        {
            double r = Equations.Evaluate(system.Rows[i], x, []);
            residual += r * r;
        }

        var variables = new int[a][];
        var values = new double[a][];
        for (int k = 0; k < a; k++)
        {
            int i = kept[k];
            var all = context.RowVariables[i];
            double[] row = context.Row(jacobian, i).ToArray();
            int[] keep = [.. Enumerable.Range(0, all.Length).Where(t => !pinned[all[t]])];
            variables[k] = [.. keep.Select(t => all[t])];
            values[k] = [.. keep.Select(t => row[t])];
        }

        // How fast J can change within a radius of x: every row's Hessian bounded over that ball
        string? why = null;
        string owner = "";
        double Lipschitz(double radius)
        {
            var bound = new double[n];
            for (int k = 0; k < a; k++)
            {
                int i = kept[k];
                double b = RowBound(system.Rows[i], x, pinned, radius, out string? reason);
                if (reason is not null)
                {
                    why ??= reason;
                    owner = system.Owners[system.Rows[i].Owner];
                    return double.NaN;
                }

                foreach (int v in variables[k])
                    bound[v] += b * b;
            }

            double most = 0;
            foreach (double b in bound)
                most = Math.Max(most, b);
            return Math.Sqrt(most);
        }

        double s = Threshold(Lipschitz, within, Math.Sqrt(residual), freedoms);
        if (why is not null)
            return CantJudge(within, [owner], why);

        // Every singular value more than s, by a count: none within d
        if (!double.IsNaN(s) && GramFactor.Factor(n, variables, values, s * s, true, out _) is not null)
            return null;

        // Not ruled out: the weakest combination of the rows, by inverse iteration on J·Jᵀ from fixed weights, and the
        // second root along its direction, as a guide to where another answer may be
        var gram = GramFactor.Factor(n, variables, values, 0, true, out int failedAt);
        if (gram is null)
            return Near(within, failedAt >= 0 ? [system.Owners[system.Rows[kept[failedAt]].Owner]] : [], [], null, false);
        var weights = new double[a];
        for (int k = 0; k < a; k++)
        {
            double f = (k + 1) * 0.6180339887498949;
            weights[k] = (1 + (f - Math.Floor(f))) * (k % 2 == 0 ? 1 : -1);
        }

        Normalise(weights);
        for (int it = 0; it < Iterations; it++)
        {
            weights = gram.Solve(weights);
            Normalise(weights);
        }

        var direction = new double[n];
        for (int k = 0; k < a; k++)
        {
            for (int t = 0; t < variables[k].Length; t++)
                direction[variables[k][t]] += weights[k] * values[k][t];
        }

        double sigma = Math.Sqrt(Dot(direction, direction));
        if (sigma > 0)
        {
            for (int j = 0; j < n; j++)
                direction[j] /= sigma;
        }

        string[] rows = Named(context, kept, weights);
        string[] entities = Moved(context, direction);
        if (rows.Length > 0 && said.Any(w => w.Code == SketchingDiagnostics.Ambiguous && rows.All(w.Ids.Contains)))
            return null;   // 17F's warning already names every one of them as only just holding together: the same near
                           // dependency, warned loudly. Containment, not equality: 17F names the whole group it tested
                           // (with its fixes), of which the weakest combination's rows are part

        // Along the direction the combination is σ·t + ½q·t², q = Σ aₖ·wᵀHₖw
        double curvature = 0;
        for (int k = 0; k < a; k++)
        {
            var sink = new Sink(variables[k]);
            Equations.AddHessian(system.Rows[kept[k]], 1, x, ref sink);
            double sum = 0;
            for (int p = 0; p < variables[k].Length; p++)
            {
                for (int q = 0; q < variables[k].Length; q++)
                    sum += direction[variables[k][p]] * sink.H[p, q] * direction[variables[k][q]];
            }

            curvature += weights[k] * sum;
        }

        if (!(Math.Abs(curvature) * within > 1e-6 * sigma))
            return Near(within, rows, entities, null, false);
        double estimate = 2 * sigma / Math.Abs(curvature);
        if (freedoms)
            return Near(within, rows, entities, estimate, false);

        // With no freedoms the other answer is a point: solved for from where the estimate puts it
        double step = -2 * sigma / curvature;
        var start = new double[n];
        for (int j = 0; j < n; j++)
            start[j] = x[j] + step * direction[j];
        var outcome = SketchSolver.Run(system, start);
        double found = 0;
        for (int j = 0; j < n; j++)
        {
            double d = outcome.X[j] - x[j];
            found += d * d;
        }

        found = Math.Sqrt(found);
        bool reached = MaxAbs(outcome.Residuals) <= ConstrainedSketch.Tolerance && found > 10 * ConstrainedSketch.Tolerance;
        return Near(within, rows, entities, reached ? found : estimate, reached);
    }

    /// <summary>
    /// The least singular value of J that proves no other answer within <paramref name="within"/> (d) of the exact answer;
    /// NaN where nothing can be proved. Everything is about x', the answer met with its held variables exact:
    /// <paramref name="lipschitz"/> gives L over the ball of a radius about x', and the exact answer lies within δ₀ = ε of
    /// x', ε = 2|r(x')|/s₀ by Kantorovich's theorem from x' (with freedoms, its form for a Jacobian of full row rank),
    /// valid as h = L·|r(x')|/s₀² ≤ ½, s₀ = c·L(d)·d being at most the final s, which is the least singular value at x'.
    /// <list type="bullet">
    /// <item>No freedoms, c = ½: any other answer y within d of the exact answer x* has r(y) − r(x*) = J̄·(y − x*), J̄
    /// the mean of J along the segment, every point of which is within δ₀ + t·d of x', so ‖J̄ − J(x')‖ ≤ L·(δ₀ + d/2):
    /// σ > L·(d/2 + δ₀) makes J̄ invertible, and y = x*.</item>
    /// <item>Freedoms, c = 3/2: take y the point of another sheet of answers nearest x*, within d. Then δ = x* − y is
    /// normal to that sheet at y, in the rows of J(y); r(x*) − r(y) = J(y)·δ + R with |R| ≤ ½L|δ|², and
    /// |J(y)·δ| ≥ (σ − L·|y − x'|)·|δ| ≥ (σ − L·(d + δ₀))·|δ| (Weyl). σ > L·(3d/2 + δ₀) makes that more than |R|: no other
    /// sheet within d.</item>
    /// </list>
    /// L is over the ball of radius d + δ₀, which holds every point used.
    /// </summary>
    internal static double Threshold(Func<double, double> lipschitz, double within, double residual, bool freedoms)
    {
        double c = freedoms ? 1.5 : 0.5;
        double near = lipschitz(within);
        if (double.IsNaN(near))
            return double.NaN;
        double first = c * near * within;
        if (first == 0)
            return 0;   // linear over the ball: J is J(x) everywhere, and one singular value over 0 proves it
        double epsilon = 2 * residual / first;
        double reach = epsilon;
        double far = lipschitz(within + reach);
        if (double.IsNaN(far) || !(far * residual <= 0.5 * first * first))
            return double.NaN;
        return far * (c * within + reach);
    }

    /// <summary>
    /// A bound on the spectral norm of a row's Hessian, over the variables not held, anywhere within
    /// <paramref name="within"/> of <paramref name="x"/>: each term's, by its kind, added. Each term is a function of
    /// one or two derived vectors, u and v, combinations of points; moving the variables by δ moves each by at most
    /// ‖C‖·|δ|, ‖C‖ the root of the larger axis's sum of its squared coefficients over the variables not held, so within d
    /// |v| ≥ |v₀| − ‖C_v‖·d and |u| ≤ |u₀| + ‖C_u‖·d. Where a term's curvature can't be bounded so, <paramref name="why"/>
    /// says why.
    /// </summary>
    internal static double RowBound(in Row row, double[] x, bool[] pinned, double within, out string? why)
    {
        why = null;
        double sum = 0;
        foreach (var t in (ReadOnlySpan<Term>)[row.T1, row.T2, row.T3])
        {
            if (t.Kind is TermKind.None or TermKind.Linear)
                continue;
            sum += TermBound(t, x, pinned, within, out why);
            if (why is not null)
                return double.NaN;
        }

        return sum;
    }

    private static double TermBound(in Term t, double[] x, bool[] pinned, double within, out string? why)
    {
        why = null;
        switch (t.Kind)
        {
            case TermKind.Distance:
            {
                // c·|v|: its Hessian in v is c·(I − v̂v̂ᵀ)/|v|, of norm |c|/|v|
                var v = new Combination(pinned, (t.I1, 1), (t.I0, -1));
                if (v.Norm == 0)
                    return 0;
                double low = Least(v, x, within, ref why);
                return why is not null ? double.NaN : Math.Abs(t.D0) * v.Norm * v.Norm / low;
            }

            case TermKind.Unit:
            {
                // c·dot(w, v)/|v|, |w| = 1: its Hessian in v is at most 4|c|/|v|² (diagnostics.md)
                var v = new Combination(pinned, (t.I1, 1), (t.I0, -1));
                if (v.Norm == 0)
                    return 0;
                double low = Least(v, x, within, ref why);
                return why is not null ? double.NaN : 4 * Math.Abs(t.D0) * v.Norm * v.Norm / (low * low);
            }

            case TermKind.PointLine:
            {
                // s·cross(v, u)/|v|, u = X − A (X a point or the middle of two), v = B − A: uᵀMv/|v| with ‖M‖ = 1
                var u = t.I1 >= 0
                    ? new Combination(pinned, (t.I0, 0.5), (t.I1, 0.5), (t.I2, -1))
                    : new Combination(pinned, (t.I0, 1), (t.I2, -1));
                var v = new Combination(pinned, (t.I3, 1), (t.I2, -1));
                return Bilinear(u, v, 1, x, within, out why);
            }

            case TermKind.Angle:
            {
                var u = new Combination(pinned, (t.I1, 1), (t.I0, -1));
                var v = new Combination(pinned, (t.I3, 1), (t.I2, -1));
                return Bilinear(u, v, Math.Sqrt(t.D0 * t.D0 + t.D1 * t.D1), x, within, out why);
            }

            case TermKind.Bisector:
            {
                var u = new Combination(pinned, (t.I0, 1), (t.I1, -0.5), (t.I2, -0.5));
                var v = new Combination(pinned, (t.I1, 1), (t.I2, -1));
                return Bilinear(u, v, 1, x, within, out why);
            }

            default:
            {
                // A spline's point and an ellipse's terms: no bound over the ball is worked out for them, so unless every
                // variable they read is held, nothing can be ruled out
                Span<int> vars = stackalloc int[Width(t)];
                int count = 0;
                Equations.Collect(t, vars, ref count);
                foreach (int j in vars[..count])
                {
                    if (!pinned[j])
                    {
                        why = t.Kind == TermKind.SplinePoint
                            ? "a point is held on a spline, whose curvature within the distance the check can't bound"
                            : "an ellipse's equations' curvature within the distance the check can't bound";
                        return double.NaN;
                    }
                }

                return 0;
            }
        }
    }

    private static int Width(in Term t) => t.Kind == TermKind.SplinePoint ? 2 * t.I1 + 2 : 2 * Numerics.Jet.Capacity;

    // f = uᵀMv/|v|: h_uv = M/|v| − (Mv)vᵀ/|v|³, of norm at most 2‖M‖/|v|; h_vv of norm at most 4‖M‖·|u|/|v|²; h_uu = 0.
    // Over the variables: 2·‖C_u‖·‖C_v‖·‖h_uv‖ + ‖C_v‖²·‖h_vv‖
    private static double Bilinear(Combination u, Combination v, double m, double[] x, double within, out string? why)
    {
        why = null;
        if (v.Norm == 0)
            return 0;   // v doesn't move: f is linear in u
        double low = Least(v, x, within, ref why);
        if (why is not null)
            return double.NaN;
        double high = u.Length(x) + u.Norm * within;
        return 2 * u.Norm * v.Norm * (2 * m / low) + v.Norm * v.Norm * (4 * m * high / (low * low));
    }

    // The least |v| within d: |v₀| − ‖C_v‖·d, which must be more than zero
    private static double Least(Combination v, double[] x, double within, ref string? why)
    {
        double low = v.Length(x) - v.Norm * within;
        if (!(low > 0))
            why = $"a length the equations divide by, {Mm(v.Length(x))}, could reach zero within the distance";
        return low;
    }

    // Σ cₖ·Pₖ over points (each by its x index), the coefficients of a point named twice added; its norm as a map from
    // the variables not held
    private sealed class Combination
    {
        private readonly List<(int Point, double C)> _terms = [];

        public Combination(bool[] pinned, params (int Point, double C)[] terms)
        {
            foreach (var (point, c) in terms)
            {
                int at = _terms.FindIndex(e => e.Point == point);
                if (at >= 0)
                    _terms[at] = (point, _terms[at].C + c);
                else
                    _terms.Add((point, c));
            }

            double sx = 0, sy = 0;
            foreach (var (point, c) in _terms)
            {
                if (!pinned[point])
                    sx += c * c;
                if (!pinned[point + 1])
                    sy += c * c;
            }

            Norm = Math.Sqrt(Math.Max(sx, sy));
        }

        public double Norm { get; }

        public double Length(double[] x)
        {
            double vx = 0, vy = 0;
            foreach (var (point, c) in _terms)
            {
                vx += c * x[point];
                vy += c * x[point + 1];
            }

            return Math.Sqrt(vx * vx + vy * vy);
        }
    }

    private readonly struct Sink(int[] variables) : IHessianSink
    {
        public double[,] H { get; } = new double[variables.Length, variables.Length];

        public void Add(int a, int b, double value)
        {
            // Variables held aren't in the list: their part is left out, as they don't move
            int p = Array.IndexOf(variables, a), q = Array.IndexOf(variables, b);
            if (p < 0 || q < 0)
                return;
            H[p, q] += value;
            if (p != q)
                H[q, p] += value;
        }
    }

    // The constraints (or entities, for their own equations) whose rows weigh within a tenth of the most, by id
    private static string[] Named(SketchDiagnostics.Context context, List<int> rows, double[] weights)
    {
        double most = 0;
        foreach (double w in weights)
            most = Math.Max(most, Math.Abs(w));
        var ids = new SortedSet<string>(StringComparer.Ordinal);
        for (int k = 0; k < weights.Length; k++)
        {
            if (Math.Abs(weights[k]) >= Involved * most)
                ids.Add(context.System.Owners[context.System.Rows[rows[k]].Owner]);
        }

        return [.. ids];
    }

    // The entities the weak direction moves, within a tenth of the most, by id
    private static string[] Moved(SketchDiagnostics.Context context, double[] direction)
    {
        double most = 0;
        foreach (double w in direction)
            most = Math.Max(most, Math.Abs(w));
        var ids = new SortedSet<string>(StringComparer.Ordinal);
        for (int j = 0; j < direction.Length; j++)
        {
            if (most > 0 && Math.Abs(direction[j]) >= Involved * most && context.EntityOf[j] >= 0)
                ids.Add(context.System.Entities[context.EntityOf[j]].Id);
        }

        return [.. ids];
    }

    private static Diagnostic Near(double within, string[] rows, string[] entities, double? apart, bool found)
    {
        string named = rows.Length == 0 ? "its equations" : SketchDiagnostics.Names(rows);
        string dependent = rows.Length == 1 ? $"{named} is nearly dependent on the others" : $"{named} are nearly dependent";
        string tell = rows.Length == 1 ? $"{named} only just tells" : $"{named} only just tell";
        string message = apart is not { } d
            ? $"The solve can't rule out another answer of the sketch within {Mm(within)} of this one: {dependent} here, so a "
              + "small change of a value could move it far or give another. Dimension the geometry more directly."
            : d <= within
                ? $"Another answer of the sketch lies {(found ? "" : "about ")}{Mm(d)} from this one{(found ? " (found by solving from there)" : "")}, "
                  + $"within the {Mm(within)} asked: {tell} them apart, so a small change could give the other. Move them further "
                  + "apart, or dimension the position directly."
                : $"The solve can't rule out another answer of the sketch within {Mm(within)} of this one: {dependent} here. "
                  + (found
                      ? $"It found one other answer, {Mm(d)} away, by solving from where its estimate put one; there may be others it didn't find."
                      : $"Its estimate along their weakest direction puts one {Mm(d)} away; there may be others.");
        var issue = Issue.Warning(SketchingDiagnostics.OtherAnswerNear, message, [.. rows, .. entities.Where(e => !rows.Contains(e))]);
        issue = Issue.With(issue, SketchValues.Within, within);
        if (apart is { } value)
        {
            issue = Issue.With(issue, SketchValues.Apart, value);
            issue = Issue.With(issue, SketchValues.Found, found ? 1 : 0);
        }

        return issue;
    }

    private static Diagnostic CantJudge(double within, string[] ids, string why)
    {
        string message = $"Whether another answer of the sketch lies within {Mm(within)} of this one can't be judged: {why}.";
        return Issue.With(Issue.Warning(SketchingDiagnostics.OtherAnswerNear, message, ids), SketchValues.Within, within);
    }

    private static void Normalise(double[] v)
    {
        double norm = Math.Sqrt(Dot(v, v));
        if (norm > 0)
        {
            for (int i = 0; i < v.Length; i++)
                v[i] /= norm;
        }
    }

    private static double Dot(double[] a, double[] b)
    {
        double sum = 0;
        for (int i = 0; i < a.Length; i++)
            sum += a[i] * b[i];
        return sum;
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

    private static string Mm(double value) => value.ToString("G4", CultureInfo.InvariantCulture) + " mm";
}
