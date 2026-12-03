using System.Globalization;
using Kerf.Sketching.Solving;

namespace Kerf.Sketching.Diagnostics;

/// <summary>
/// Whether another answer of a solved sketch may lie within a stated distance (Swarf's request 24;
/// sketching/docs/diagnostics.md, "Another answer near"). Two answers are two solutions of the equations; their distance
/// is that between their vectors of coordinates (a point's parameter on a spline taken in millimetres by the spline's
/// speed there), the solver's own measure of "nearest". Judged to second order, with the curvature at the solution:
/// <list type="bullet">
/// <item>J the Jacobian of the rows accepted (a redundant row adds no answer; a variable a row holds alone is a constant),
/// and L a bound on how fast J changes, √(max over variables of Σ‖Hᵢ‖²_F over the rows reading it): with no singular value
/// under s = L·d/2 (√2·L·d with freedoms), none lies within d.</item>
/// <item>The singular values under s are counted, never estimated (an estimate is an upper bound, which errs towards
/// "far"), by the negative pivots of an LDLᵀ of J·Jᵀ − s²I (<see cref="GramFactor"/>). Where there are a few, their
/// directions are found and the equations' curvature along them, G, weighed: none lies within d while the least singular
/// value, bounded from below, is more than ½·G·d plus the strong directions' third-order feedback.</item>
/// <item>Where d is more than a quarter of the shortest length the rows measure or divide by, the curvature at the solution
/// says too little of the curvature within d, and it can't be judged: said so.</item>
/// </list>
/// Where it isn't ruled out, the second root along the weakest direction is 2σ/|q| away; with one weak direction and no
/// freedoms, it solves from there to find that answer.
/// </summary>
internal static class OtherAnswers
{
    private const int Iterations = 6;
    private const int MostWeak = 64;   // the most singular values under the threshold looked at; more, and nothing is ruled out
    private const double Involved = 0.1;   // a row or coordinate within a tenth of the largest is named

    public static Diagnostic? Check(SketchDiagnostics.Context context, double[] x, double within, IReadOnlyList<Diagnostic> said)
    {
        var system = context.System;
        int n = system.VariableCount;
        int m = system.Rows.Length;
        var (_, jacobian) = context.Evaluate(x);

        // A point's parameter on a spline, in millimetres: scaled by the spline's speed there, read from the On's two rows
        var scale = new double[n];
        Array.Fill(scale, 1.0);
        for (int j = system.FirstParameter; j < n; j++)
        {
            double speed2 = 0;
            for (int i = 0; i < m; i++)
            {
                int at = Array.IndexOf(context.RowVariables[i], j);
                if (at >= 0)
                {
                    double g = context.Row(jacobian, i)[at];
                    speed2 += g * g;
                }
            }

            if (!(speed2 > ConstrainedSketch.Tolerance * ConstrainedSketch.Tolerance))
                return CantJudge(within, [system.Parameters[j - system.FirstParameter]], "a point is held on a spline where the spline doesn't move along its parameter");
            scale[j] = 1 / Math.Sqrt(speed2);
        }

        // The rows accepted, as the degrees of freedom take them, scaled
        var basis = new RowBasis(n, context.RankTolerance);
        var accepted = new List<int>();
        foreach (int i in context.SpreadOrder)
        {
            if (basis.Offer(context.RowVariables[i], context.Row(jacobian, i)))
                accepted.Add(i);
        }

        accepted.Sort();
        bool free = n > accepted.Count;

        // A variable a row holds alone (a fix, a radius dimensioned) is a constant: every answer keeps it, so it and its row
        // are taken out, and the other rows read the rest. Left in, fixed geometry adds its own curvature to L and its rows'
        // weight to the weakest combination, and the test is looser than it need be
        var pinned = new bool[n];
        var kept = new List<int>();
        foreach (int i in accepted)
        {
            var row = system.Rows[i];
            if (row.T2.Kind == TermKind.None && row.T1.Kind == TermKind.Linear && row.T1.I1 < 0 && row.T1.I2 < 0 && !pinned[row.T1.I0])
                pinned[row.T1.I0] = true;
            else
                kept.Add(i);
        }

        int a = kept.Count;
        accepted = kept;
        var variables = new int[a][];
        var values = new double[a][];
        var hessians = new double[a][,];
        var bound = new double[n];
        for (int k = 0; k < a; k++)
        {
            int i = accepted[k];
            var all = context.RowVariables[i];
            double[] row = context.Row(jacobian, i).ToArray();
            var h = Hessian(system.Rows[i], all, scale, x);
            int[] keep = [.. Enumerable.Range(0, all.Length).Where(t => !pinned[all[t]])];
            variables[k] = [.. keep.Select(t => all[t])];
            values[k] = [.. keep.Select(t => row[t] * scale[all[t]])];
            var reduced = new double[keep.Length, keep.Length];
            double frobenius = 0;
            for (int p = 0; p < keep.Length; p++)
            {
                for (int q = 0; q < keep.Length; q++)
                {
                    reduced[p, q] = h[keep[p], keep[q]];
                    frobenius += reduced[p, q] * reduced[p, q];
                }
            }

            hessians[k] = reduced;
            foreach (int v in variables[k])
                bound[v] += frobenius;
        }

        double most = 0;
        foreach (double b in bound)
            most = Math.Max(most, b);
        double lipschitz = Math.Sqrt(most);
        if (lipschitz == 0)
            return null;   // the equations are linear: their answer is the only one

        double shortest = SketchDiagnostics.ShortestLength(context, x);
        if (within > shortest / 4)
            return CantJudge(within, [], $"the sketch has lengths as short as {Mm(shortest)}, under four times the distance, over which its equations' curvature can change too much to judge it");

        double s = (free ? Math.Sqrt(2) : 0.5) * lipschitz * within;
        // How many singular values are under s, by the count of negative pivots of J·Jᵀ − s²I: none, and no other answer is
        // within the distance; null where a pivot's sign can't be read, and nothing is then ruled out
        var shifted = GramFactor.Factor(n, variables, values, s * s, false, out _);
        if (shifted is { Negatives: 0 })
            return null;
        int count = shifted?.Negatives ?? 0;

        // Some singular values are at most s. The weakest few, and what they would need to bring another answer near: the
        // equations' curvature along their own directions, where a long flexible chain or profile has almost none
        var gram = GramFactor.Factor(n, variables, values, 0, true, out int failedAt);
        if (gram is null)
            return Near(within, [system.Owners[system.Rows[accepted[failedAt]].Owner]], [], null, false);
        var weak = new Weak(n, variables, values, hessians);
        var (ritz, vectors) = weak.Lowest(gram, Math.Min(Math.Clamp(count, 1, MostWeak) + 2, a));
        var first = vectors[0];
        var direction = weak.Direction(first, out double sigma);
        string[] rows = Named(context, accepted, first);
        string[] entities = Moved(context, direction);
        if (rows.Length > 0 && said.Any(w => w.Code == SketchCodes.Ambiguous && rows.All(w.Ids.Contains)))
            return null;   // 17F's warning already names them: the tolerance's case of the same thing

        // Those under s are the weak ones, every other more than τ (at least s). Too many, or a count that can't be read,
        // and nothing is ruled out
        if (count == 0 || count > MostWeak)
            return Near(within, rows, entities, null, false);
        double tau = s;
        if (count < ritz.Length && 0.5 * Math.Sqrt(ritz[count]) > s && GramFactor.Factor(n, variables, values, 0.25 * ritz[count], false, out _)?.Negatives == count)
            tau = 0.5 * Math.Sqrt(ritz[count]);

        // The least singular value from below: a factor of J·Jᵀ − (f·σ̂)²I exists
        double low = 0;
        foreach (double f in (ReadOnlySpan<double>)[0.9, 0.5, 0.25])
        {
            if (GramFactor.Factor(n, variables, values, f * f * ritz[0], true, out _) is not null)
            {
                low = f * Math.Sqrt(ritz[0]);
                break;
            }
        }

        // Along the weak directions W the equations are J·δ + ½H[δ, δ]: |J·δ| ≥ low·|δ|, the curvature at most G·|δ|² (G the
        // size of H over W), and the strong part's answer to it, at most G·|δ|²/(2τ), feeds back at most L·G·|δ|³/(2τ). No
        // other answer within d while low > ½·G·d + L·G·d²/(2τ), as for the whole: doubled and more with freedoms
        double bend = weak.Curvature(vectors[..count]);
        double margin = (free ? 2 * Math.Sqrt(2) : 1) * (0.5 * bend * within + lipschitz * bend * within * within / (2 * tau));
        if (low > margin)
            return null;

        // The other answer along the weakest direction, where it is the only weak one: σ·t + ½q·t², its root 2σ/|q| away
        double curvature = weak.Along(first, direction);
        if (count > 1 || !(Math.Abs(curvature) * within > 1e-6 * sigma))
            return Near(within, rows, entities, null, false);
        double estimate = 2 * sigma / Math.Abs(curvature);
        if (free)
            return Near(within, rows, entities, estimate, false);

        // With no freedoms the other answer is a point: solved for from where the estimate puts it
        double step = -2 * sigma / curvature;
        var start = new double[n];
        for (int j = 0; j < n; j++)
            start[j] = x[j] + step * direction[j] * scale[j];
        var outcome = SketchSolver.Run(system, start);
        double found = 0;
        for (int j = 0; j < n; j++)
        {
            double d = (outcome.X[j] - x[j]) / scale[j];
            found += d * d;
        }

        found = Math.Sqrt(found);
        bool reached = MaxAbs(outcome.Residuals) <= ConstrainedSketch.Tolerance && found > 10 * ConstrainedSketch.Tolerance;
        return Near(within, rows, entities, reached ? found : estimate, reached);
    }

    /// <summary>The accepted rows, scaled, and what is worked out over them: products with J and Jᵀ, curvature along directions, the weakest combinations.</summary>
    private sealed class Weak(int n, int[][] variables, double[][] values, double[][,] hessians)
    {
        // Jᵀ·v, over the variables
        public double[] Transposed(double[] v)
        {
            var u = new double[n];
            for (int k = 0; k < variables.Length; k++)
            {
                for (int t = 0; t < variables[k].Length; t++)
                    u[variables[k][t]] += v[k] * values[k][t];
            }

            return u;
        }

        // J·Jᵀ·v
        public double[] Gram(double[] v)
        {
            var u = Transposed(v);
            var r = new double[variables.Length];
            for (int k = 0; k < variables.Length; k++)
            {
                double sum = 0;
                for (int t = 0; t < variables[k].Length; t++)
                    sum += values[k][t] * u[variables[k][t]];
                r[k] = sum;
            }

            return r;
        }

        // w = Jᵀ·a/|Jᵀ·a|, and σ = |Jᵀ·a|
        public double[] Direction(double[] a, out double sigma)
        {
            var w = Transposed(a);
            sigma = Math.Sqrt(Dot(w, w));
            if (sigma > 0)
            {
                for (int j = 0; j < n; j++)
                    w[j] /= sigma;
            }

            return w;
        }

        // Row k's uᵀ·Hₖ·v
        private double Form(int k, double[] u, double[] v)
        {
            var h = hessians[k];
            var vars = variables[k];
            double sum = 0;
            for (int p = 0; p < vars.Length; p++)
            {
                for (int q = 0; q < vars.Length; q++)
                    sum += u[vars[p]] * h[p, q] * v[vars[q]];
            }

            return sum;
        }

        // q = Σ aₖ·wᵀHₖw
        public double Along(double[] a, double[] w)
        {
            double q = 0;
            for (int k = 0; k < variables.Length; k++)
                q += a[k] * Form(k, w, w);
            return q;
        }

        // The size of the curvature over the directions of the given combinations: √(Σ over rows and pairs (wᵢᵀHₖwⱼ)²),
        // each row's Hessian taken over the directions restricted to its own few variables
        public double Curvature(double[][] combinations)
        {
            var w = combinations.Select(a => Direction(a, out _)).ToArray();
            int j = w.Length;
            double sum = 0;
            for (int k = 0; k < variables.Length; k++)
            {
                var h = hessians[k];
                var vars = variables[k];
                int r = vars.Length;
                var hw = new double[r, j];   // Hₖ·W over the row's variables
                for (int p = 0; p < r; p++)
                {
                    for (int i = 0; i < j; i++)
                    {
                        double acc = 0;
                        for (int q = 0; q < r; q++)
                            acc += h[p, q] * w[i][vars[q]];
                        hw[p, i] = acc;
                    }
                }

                for (int i = 0; i < j; i++)
                {
                    for (int l = 0; l < j; l++)
                    {
                        double f = 0;
                        for (int p = 0; p < r; p++)
                            f += w[i][vars[p]] * hw[p, l];
                        sum += f * f;
                    }
                }
            }

            return Math.Sqrt(sum);
        }

        // The lowest eigenvalues of J·Jᵀ and their vectors, ascending: inverse iteration on a block of fixed starts,
        // orthonormal each time, then Rayleigh–Ritz
        public (double[] Values, double[][] Vectors) Lowest(GramFactor gram, int size)
        {
            int m = variables.Length;
            var block = new double[size][];
            for (int i = 0; i < size; i++)
            {
                block[i] = new double[m];
                for (int k = 0; k < m; k++)
                {
                    double f = (k + 1) * (i + 1) * 0.6180339887498949;
                    block[i][k] = (1 + (f - Math.Floor(f))) * ((k + i) % 2 == 0 ? 1 : -1);
                }
            }

            Orthonormalise(block);
            for (int it = 0; it < Iterations; it++)
            {
                for (int i = 0; i < size; i++)
                    block[i] = gram.Solve(block[i]);
                Orthonormalise(block);
            }

            var b = new double[size, size];
            var images = block.Select(Gram).ToArray();
            for (int i = 0; i < size; i++)
            {
                for (int j = 0; j < size; j++)
                    b[i, j] = 0.5 * (Dot(block[i], images[j]) + Dot(block[j], images[i]));
            }

            var (eigenvalues, eigenvectors) = Eigen(b);
            var vectors = new double[size][];
            for (int i = 0; i < size; i++)
            {
                vectors[i] = new double[m];
                for (int l = 0; l < size; l++)
                {
                    for (int k = 0; k < m; k++)
                        vectors[i][k] += eigenvectors[l, i] * block[l][k];
                }

                Normalise(vectors[i]);
            }

            return (eigenvalues, vectors);
        }
    }

    // Modified Gram–Schmidt, in order
    private static void Orthonormalise(double[][] block)
    {
        for (int i = 0; i < block.Length; i++)
        {
            for (int j = 0; j < i; j++)
            {
                double d = Dot(block[i], block[j]);
                for (int k = 0; k < block[i].Length; k++)
                    block[i][k] -= d * block[j][k];
            }

            Normalise(block[i]);
        }
    }

    // A small symmetric matrix's eigenvalues, ascending, and vectors (columns), by cyclic Jacobi rotations in a fixed order
    private static (double[] Values, double[,] Vectors) Eigen(double[,] matrix)
    {
        int size = matrix.GetLength(0);
        var a = (double[,])matrix.Clone();
        var v = new double[size, size];
        for (int i = 0; i < size; i++)
            v[i, i] = 1;
        for (int sweep = 0; sweep < 50; sweep++)
        {
            // Until what is off the diagonal is rounding beside what is on it
            double off = 0, on = 0;
            for (int p = 0; p < size; p++)
            {
                on += a[p, p] * a[p, p];
                for (int q = p + 1; q < size; q++)
                    off += a[p, q] * a[p, q];
            }

            if (!(off > 1e-30 * on))
                break;
            for (int p = 0; p < size; p++)
            {
                for (int q = p + 1; q < size; q++)
                {
                    if (a[p, q] == 0)
                        continue;
                    double theta = (a[q, q] - a[p, p]) / (2 * a[p, q]);
                    double t = (theta >= 0 ? 1 : -1) / (Math.Abs(theta) + Math.Sqrt(theta * theta + 1));
                    double c = 1 / Math.Sqrt(t * t + 1), sn = t * c;
                    for (int k = 0; k < size; k++)
                    {
                        double akp = a[k, p], akq = a[k, q];
                        a[k, p] = c * akp - sn * akq;
                        a[k, q] = sn * akp + c * akq;
                    }

                    for (int k = 0; k < size; k++)
                    {
                        double apk = a[p, k], aqk = a[q, k];
                        a[p, k] = c * apk - sn * aqk;
                        a[q, k] = sn * apk + c * aqk;
                    }

                    for (int k = 0; k < size; k++)
                    {
                        double vkp = v[k, p], vkq = v[k, q];
                        v[k, p] = c * vkp - sn * vkq;
                        v[k, q] = sn * vkp + c * vkq;
                    }
                }
            }
        }

        int[] order = [.. Enumerable.Range(0, size).OrderBy(i => a[i, i]).ThenBy(i => i)];
        var values = order.Select(i => a[i, i]).ToArray();
        var vectors = new double[size, size];
        for (int j = 0; j < size; j++)
        {
            for (int k = 0; k < size; k++)
                vectors[k, j] = v[k, order[j]];
        }

        return (values, vectors);
    }

    // The rows' Hessian at x over their own variables (ascending), scaled
    private static double[,] Hessian(in Row row, int[] variables, double[] scale, double[] x)
    {
        var sink = new Sink(variables);
        Equations.AddHessian(row, 1, x, ref sink);
        var h = sink.H;
        for (int p = 0; p < variables.Length; p++)
        {
            for (int q = 0; q < variables.Length; q++)
                h[p, q] *= scale[variables[p]] * scale[variables[q]];
        }

        return h;
    }

    private readonly struct Sink(int[] variables) : IHessianSink
    {
        public double[,] H { get; } = new double[variables.Length, variables.Length];

        public void Add(int a, int b, double value)
        {
            int p = Array.IndexOf(variables, a), q = Array.IndexOf(variables, b);
            H[p, q] += value;
            if (p != q)
                H[q, p] += value;
        }
    }

    // The constraints (or entities, for their own equations) whose rows weigh within a tenth of the most, by id
    private static string[] Named(SketchDiagnostics.Context context, List<int> accepted, double[] weights)
    {
        double most = 0;
        foreach (double w in weights)
            most = Math.Max(most, Math.Abs(w));
        var ids = new SortedSet<string>(StringComparer.Ordinal);
        for (int k = 0; k < weights.Length; k++)
        {
            if (Math.Abs(weights[k]) >= Involved * most)
                ids.Add(context.System.Owners[context.System.Rows[accepted[k]].Owner]);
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
        string message = apart is not { } d
            ? $"The solve can't rule out another answer of the sketch within {Mm(within)} of this one: {named} are nearly dependent here, so a "
              + "small change of a value could move it far or give another. Dimension the geometry more directly."
            : d <= within
                ? $"Another answer of the sketch lies {(found ? "" : "about ")}{Mm(d)} from this one{(found ? " (found by solving from there)" : "")}, "
                  + $"within the {Mm(within)} asked: {named} only just tell them apart, so a small change could give the other. Move them further "
                  + "apart, or dimension the position directly."
                : $"The solve can't rule out another answer of the sketch within {Mm(within)} of this one: the nearest it {(found ? "found" : "estimates")} "
                  + $"is {Mm(d)} away, and {named} only just tell them apart.";
        var issue = Issue.Warning(SketchCodes.OtherAnswerNear, message, [.. rows, .. entities.Where(e => !rows.Contains(e))]);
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
        return Issue.With(Issue.Warning(SketchCodes.OtherAnswerNear, message, ids), SketchValues.Within, within);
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
