using Kerf.Sketching.Solving;

namespace Kerf.Sketching.Diagnostics;

/// <summary>
/// A row dependent on others at the solution, or within the tolerance of it, whose dependence is not structure but a
/// singular configuration: curves that only just touch (unit 17F; sketching/docs/diagnostics.md, "Singular
/// configurations"). <see cref="Row"/> is the row, <see cref="Group"/> it and the rows it is a combination of,
/// <see cref="Refused"/> whether the first basis refused it, <see cref="Precision"/> how far along the touching the
/// positions may stand with every residual within the tolerance.
/// </summary>
internal sealed record SingularRow(int Row, bool Refused, int[] Group, double Precision);

/// <summary>
/// The second-order test of rows that depend on others to first order (unit 17F). Rank, judged to first order at the
/// solution, can't tell a constraint that follows from others (its row a combination of theirs near the solution as at
/// it) from one that only just holds where they do (a point on two curves that touch: at the touching point the rows are
/// dependent, a hair either way they aren't, and the position is isolated, not free). The difference is in the second
/// derivatives: moving along a direction the other rows leave free, a redundant row's combination φ = rᵢ − Σ aₖrₖ stays
/// zero to second order, while a touching one's changes by ½·zᵀ(∇²rᵢ − Σ aₖ∇²rₖ)z, the Hessian of the Lagrangian
/// reduced to the free directions. Only + − × ÷ and √, every sum in a fixed order (decision 2482).
/// </summary>
/// <remarks>
/// The free directions are those of the null space the Hessian sees: the projections onto it of the unit vectors of the
/// variables the rows concerned read (L), made orthonormal through the eigenvectors of their Gram matrix, so the work is
/// in |L| dimensions however large the sketch.
/// </remarks>
internal static class SecondOrder
{
    /// <summary>Eigenvalues of the Gram matrix of the projections below this are directions the null space doesn't have.</summary>
    private const double GramFloor = 1e-10;

    /// <summary>A coefficient this small, relative to the rank tolerance, puts a row in no dependency (as for redundancy).</summary>
    private const double InvolvedFraction = 1e-3;

    /// <summary>
    /// Whether <paramref name="row"/>, given the rows <paramref name="basis"/> holds (<paramref name="basisRows"/>, in the
    /// order accepted), is singular: its combination's curvature along the directions they leave free is more than the
    /// tolerance across the sketch, and either it is dependent on them (the rows refused) or the configuration where it
    /// would be is within the tolerance (a residual change of no more than the tolerance away).
    /// </summary>
    public static SingularRow? Test(Problem problem, int row, bool refused, RowBasis basis, List<int> basisRows)
    {
        var (group, coefficients) = Group(problem, row, basis, basisRows);
        var frame = Frame.Of(problem, basis, group);
        if (frame.Dimension == 0)
            return null;
        var q = frame.Reduce(Hessian(problem, frame, group, coefficients));
        var g = frame.Gradient(problem, row);
        double norm = problem.Norms[row];
        double significant = Significant(problem, norm);
        if (!refused)
        {
            // Accepted, within the near bound of dependent: its independence lies along w, the unit direction of its part
            // outside the others' span. Moving along w by t changes its combination by |g|·t + ½·q·t², q = wᵀQw: it would
            // be dependent at t = −|g|/q, a change of |g|²/(2|q|) away. Only w is judged: the combination's coefficients on
            // rows not truly in the dependency are of the size of |g|, and their curvature along other directions is not
            // the touching's
            double length = 0;
            foreach (double v in g)
                length += v * v;
            length = Math.Sqrt(length);
            if (length == 0)
                return null;
            double along = 0;
            for (int a = 0; a < g.Length; a++)
            {
                double s = 0;
                for (int b = 0; b < g.Length; b++)
                    s += q[a, b] * g[b];
                along += g[a] * s;
            }

            along /= length * length;
            if (!(Math.Abs(along) > significant) || length * length / (2 * Math.Abs(along)) > ConstrainedSketch.Tolerance * norm)
                return null;
            return new SingularRow(row, refused, group, Math.Sqrt(2 * ConstrainedSketch.Tolerance / Math.Abs(along)));
        }

        var (values, vectors) = SymmetricEigen(q);
        double change = 0, precision = 0;
        bool curved = false;
        for (int j = 0; j < values.Length; j++)
        {
            double gamma = 0;
            for (int k = 0; k < values.Length; k++)
                gamma += vectors[k, j] * g[k];
            if (!(Math.Abs(values[j]) > significant))
            {
                if (Math.Abs(gamma) > problem.RankTolerance * norm)
                    return null;   // a first-order part along a flat direction: it is never dependent nearby
                continue;
            }

            curved = true;
            change += gamma * gamma / (2 * Math.Abs(values[j]));
            precision = Math.Max(precision, Math.Sqrt(2 * ConstrainedSketch.Tolerance / Math.Abs(values[j])));
        }

        if (!curved || change > ConstrainedSketch.Tolerance * norm)
            return null;
        return new SingularRow(row, refused, group, precision);
    }

    /// <summary>
    /// The degrees of freedom and each variable's part in the free directions where the refused rows
    /// <paramref name="singular"/> touch: the null space of the rows accepted (<paramref name="basis"/>), less the
    /// directions the touching rows' reduced Hessians bend along, which keep them to second order. Null if a reduced
    /// Hessian bends both ways (a crossing of two branches, not a single touching point), where the count is left to first
    /// order. (A row accepted though within the tolerance of touching is counted by its first-order part already, along
    /// the one direction it bends: it needs nothing here.)
    /// </summary>
    public static (int DegreesOfFreedom, double[] Complement)? Count(Problem problem, RowBasis basis, List<int> basisRows, List<SingularRow> singular)
    {
        int n = problem.Context.System.VariableCount;
        var union = new SortedSet<int>();
        var groups = new List<(int[] Group, double[] Coefficients)>();
        foreach (var s in singular)
        {
            var grouped = Group(problem, s.Row, basis, basisRows);
            groups.Add(grouped);
            foreach (int i in grouped.Group)
                union.Add(i);
        }

        var frame = Frame.Of(problem, basis, [.. union]);
        int r = frame.Dimension;
        var sum = new double[r, r];
        double significant = 0;
        for (int t = 0; t < singular.Count; t++)
        {
            var q = frame.Reduce(Hessian(problem, frame, groups[t].Group, groups[t].Coefficients));
            var (values, _) = SymmetricEigen(q);
            double threshold = Significant(problem, problem.Norms[singular[t].Row]);
            significant = Math.Max(significant, threshold);
            int positive = 0, negative = 0;
            foreach (double v in values)
            {
                if (v > threshold)
                    positive++;
                else if (v < -threshold)
                    negative++;
            }

            if (positive > 0 && negative > 0)
                return null;
            double sign = negative > 0 ? -1 : 1;
            for (int a = 0; a < r; a++)
            {
                for (int b = 0; b < r; b++)
                    sum[a, b] += sign * q[a, b];
            }
        }

        var (mValues, mVectors) = SymmetricEigen(sum);
        var complement = basis.ComplementNorms();
        var squares = new double[n];
        for (int j = 0; j < n; j++)
            squares[j] = complement[j] * complement[j];
        var bends = new List<double[]>();
        for (int c = 0; c < mValues.Length; c++)
        {
            if (!(mValues[c] > significant))
                continue;
            var z = frame.Direction(mVectors, c);
            bends.Add(z);
            for (int j = 0; j < n; j++)
                squares[j] -= z[j] * z[j];
        }

        for (int j = 0; j < n; j++)
        {
            // Where the difference of squares has cancelled all but rounding, the coordinate's part is found again as a
            // vector: its projection onto the null space less its parts along the directions bent, whose norm keeps the
            // digits the squares lost
            if (complement[j] > 0 && squares[j] < 1e-8 * complement[j] * complement[j])
            {
                var e = basis.ProjectOntoComplement(j);
                foreach (var z in bends)
                {
                    double along = z[j];
                    for (int k = 0; k < n; k++)
                        e[k] -= along * z[k];
                }

                double s = 0;
                for (int k = 0; k < n; k++)
                    s += e[k] * e[k];
                complement[j] = Math.Sqrt(s);
            }
            else
            {
                complement[j] = Math.Sqrt(Math.Max(0, squares[j]));
            }
        }

        return (n - basis.Rank - bends.Count, complement);
    }

    // A curvature, in 1/mm, that across the whole sketch changes a row of this norm by no more than the tolerance counts as none
    private static double Significant(Problem problem, double norm) =>
        2 * ConstrainedSketch.Tolerance * norm / (problem.Context.Size * problem.Context.Size);

    // The row and the rows of the basis in its combination, ascending, and the coefficient of each in φ = row − Σ aₖ·rowₖ:
    // 1 for the row. A row is in it when its coefficient times its norm is above rounding, and, for a row the basis
    // didn't refuse, above ten times the row's relative distance from the span: the least squares fit the part outside the
    // span with small coefficients on rows not in the dependency it nearly is
    private static (int[] Group, double[] Coefficients) Group(Problem problem, int row, RowBasis basis, List<int> basisRows)
    {
        var context = problem.Context;
        double norm = problem.Norms[row];
        var vars = context.RowVariables[row];
        var values = context.Row(problem.Jacobian, row);
        var a = basis.Combination(vars, values);
        double floor = Math.Max(InvolvedFraction * context.RankTolerance, 10 * basis.Distance(vars, values) / norm) * norm;
        var members = new SortedDictionary<int, double> { [row] = 1 };
        for (int k = 0; k < a.Length; k++)
        {
            if (Math.Abs(a[k]) * problem.Norms[basisRows[k]] > floor)
                members[basisRows[k]] = -a[k];
        }

        return ([.. members.Keys], [.. members.Values]);
    }

    // The Hessian of φ = Σ cₖ·rowₖ over the frame's variables, the rows in ascending order
    private static double[,] Hessian(Problem problem, Frame frame, int[] group, double[] coefficients)
    {
        var sink = new LocalSink(frame.Variables, problem.Context.System.VariableCount);
        for (int t = 0; t < group.Length; t++)
            Equations.AddHessian(problem.Context.System.Rows[group[t]], coefficients[t], problem.X, ref sink);
        return sink.H;
    }

    /// <summary>What the tests share: the system's view, the solution, its sparse Jacobian and each row's norm.</summary>
    internal sealed record Problem(SketchDiagnostics.Context Context, double[] X, double[] Jacobian, double[] Norms)
    {
        public double RankTolerance => Context.RankTolerance;
    }

    /// <summary>
    /// The free directions the rows concerned see: for the variables they read, ascending, the projections Wᵤ of the unit
    /// vectors onto the null space, and the eigenvectors U and values μ of their Gram matrix P (P_uv = Wᵤ·e_v), so that
    /// bₖ = Σᵤ Uᵤₖ·Wᵤ/√μₖ, for μₖ above <see cref="GramFloor"/>, are orthonormal and span them; at the variables, bₖ is
    /// √μₖ·Uₖ.
    /// </summary>
    private sealed class Frame
    {
        private readonly double[][] _w;
        private readonly double[,] _u;
        private readonly double[] _mu;
        private readonly int[] _kept;

        private Frame(int[] variables, double[][] w, double[,] u, double[] mu, int[] kept)
        {
            Variables = variables;
            _w = w;
            _u = u;
            _mu = mu;
            _kept = kept;
        }

        public int[] Variables { get; }

        public int Dimension => _kept.Length;

        public static Frame Of(Problem problem, RowBasis basis, int[] rows)
        {
            var set = new SortedSet<int>();
            foreach (int i in rows)
            {
                foreach (int v in problem.Context.RowVariables[i])
                    set.Add(v);
            }

            int[] variables = [.. set];
            int l = variables.Length;
            var w = new double[l][];
            for (int a = 0; a < l; a++)
                w[a] = basis.ProjectOntoComplement(variables[a]);
            var p = new double[l, l];
            for (int a = 0; a < l; a++)
            {
                for (int b = 0; b < l; b++)
                    p[a, b] = 0.5 * w[a][variables[b]] + 0.5 * w[b][variables[a]];
            }

            var (mu, u) = SymmetricEigen(p);
            var kept = new List<int>();
            for (int k = 0; k < l; k++)
            {
                if (mu[k] > GramFloor)
                    kept.Add(k);
            }

            return new Frame(variables, w, u, mu, [.. kept]);
        }

        // Bᵀ·H·B for a Hessian H over the variables: √μₖ·√μₗ·Uₖᵀ·H·Uₗ
        public double[,] Reduce(double[,] h)
        {
            int l = Variables.Length, r = _kept.Length;
            var q = new double[r, r];
            for (int a = 0; a < r; a++)
            {
                for (int b = 0; b < r; b++)
                {
                    double s = 0;
                    for (int i = 0; i < l; i++)
                    {
                        double row = 0;
                        for (int j = 0; j < l; j++)
                            row += h[i, j] * _u[j, _kept[b]];
                        s += _u[i, _kept[a]] * row;
                    }

                    q[a, b] = Math.Sqrt(_mu[_kept[a]]) * Math.Sqrt(_mu[_kept[b]]) * s;
                }
            }

            return q;
        }

        // Bᵀ·∇row: √μₖ·Uₖᵀ·∇row, the row's derivatives at the variables
        public double[] Gradient(Problem problem, int row)
        {
            var context = problem.Context;
            var vars = context.RowVariables[row];
            var values = context.Row(problem.Jacobian, row);
            var g = new double[_kept.Length];
            for (int a = 0; a < _kept.Length; a++)
            {
                double s = 0;
                for (int t = 0; t < vars.Length; t++)
                    s += _u[Array.IndexOf(Variables, vars[t]), _kept[a]] * values[t];
                g[a] = Math.Sqrt(_mu[_kept[a]]) * s;
            }

            return g;
        }

        // The direction Σₖ cₖ·bₖ in the variables, for column c of an eigenvector matrix in the frame's coordinates
        public double[] Direction(double[,] vectors, int c)
        {
            int n = _w[0].Length, l = Variables.Length;
            var z = new double[n];
            for (int i = 0; i < l; i++)
            {
                double weight = 0;
                for (int a = 0; a < _kept.Length; a++)
                    weight += vectors[a, c] * _u[i, _kept[a]] / Math.Sqrt(_mu[_kept[a]]);
                for (int j = 0; j < n; j++)
                    z[j] += weight * _w[i][j];
            }

            return z;
        }
    }

    // Collects a Hessian's upper triangle over a few variables into a dense symmetric matrix
    private struct LocalSink : IHessianSink
    {
        private readonly int[] _index;

        public LocalSink(int[] variables, int n)
        {
            _index = new int[n];
            Array.Fill(_index, -1);
            for (int a = 0; a < variables.Length; a++)
                _index[variables[a]] = a;
            H = new double[variables.Length, variables.Length];
        }

        public double[,] H { get; }

        public readonly void Add(int a, int b, double value)
        {
            int i = _index[a], j = _index[b];
            H[i, j] += value;
            if (i != j)
                H[j, i] += value;
        }
    }

    /// <summary>
    /// The eigenvalues and eigenvectors (columns) of a symmetric matrix, by cyclic Jacobi rotations in a fixed order
    /// (Golub and Van Loan, 8.5), in the order of the diagonal they end on.
    /// </summary>
    internal static (double[] Values, double[,] Vectors) SymmetricEigen(double[,] matrix)
    {
        int n = matrix.GetLength(0);
        var a = (double[,])matrix.Clone();
        var v = new double[n, n];
        for (int i = 0; i < n; i++)
            v[i, i] = 1;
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

                    for (int k = 0; k < n; k++)
                    {
                        double vkp = v[k, p], vkq = v[k, q];
                        v[k, p] = c * vkp - s * vkq;
                        v[k, q] = s * vkp + c * vkq;
                    }
                }
            }
        }

        var values = new double[n];
        for (int i = 0; i < n; i++)
            values[i] = a[i, i];
        return (values, v);
    }
}
