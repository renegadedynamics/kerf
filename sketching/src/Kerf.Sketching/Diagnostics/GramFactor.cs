namespace Kerf.Sketching.Diagnostics;

/// <summary>
/// The LDLᵀ factor of J·Jᵀ − shift·I for the rows of a Jacobian (Swarf's request 24), sparse, in the rows' minimum-degree
/// order (<see cref="RowOrdering"/>, the order that keeps it sparse), with no pivoting. By Sylvester's law of inertia its
/// negative pivots count the eigenvalues under the shift, the singular values of J under √shift: so the check for another
/// answer near says "none within" from a count, never from an estimate of the least singular value (which errs towards
/// "far"). Left-looking over a pattern worked out first by the elimination tree, each sum in a fixed order (decision
/// 2482): the columns before it, in order.
/// <para>Without pivoting, an indefinite matrix's factor can grow, and with it the rounding that decides a pivot's sign.
/// So the growth is tracked, max over k of |Dₖ|·(1 + Σᵢ Lᵢₖ²) (the diagonal of |L|·|D|·|L|ᵀ), and a factor whose growth
/// passes <see cref="MostGrowth"/> times the largest diagonal of J·Jᵀ, "scale", is no factor: nothing is read from it.
/// The computed factor is exact for J·Jᵀ + ΔA with |ΔA| ≤ γ₃ₘ·(|A| + |L|·|D|·|L|ᵀ) elementwise (Higham, <i>Accuracy and
/// Stability of Numerical Algorithms</i>, 2nd ed., theorem 9.3, as for LU). The allowance rests on the factor being
/// definite, every pivot positive, as every count that gives silence asks (<c>definite</c>): then |L|·D·|L|ᵀ's elements
/// are at most √(aᵢᵢ·aⱼⱼ) of the factored matrix by Cauchy–Schwarz, at most the scale, so ‖ΔA‖₂ ≤ m·3m·u·2·scale, within the
/// 4m²·u·(1 + most)·scale the shift is raised by before the count: a count of none is none for the exact matrix too. For
/// an indefinite factor the elements are bounded only by the growth, and ‖ΔA‖₂ by about m times that; its signs are
/// read only for a count that rules nothing out. Pivoting (Bunch–Kaufman) would bound the growth but break the sparse
/// pattern and the fixed order; tracking it keeps both and rules nothing out where it fails.</para>
/// </summary>
internal sealed class GramFactor
{
    private readonly int[] _order;          // the rows in elimination order
    private readonly int[][] _columnRows;   // the factor's column k, by position, below the diagonal, ascending
    private readonly double[][] _columnValues;
    private readonly double[] _pivots;      // D

    private GramFactor(int[] order, int[][] columnRows, double[][] columnValues, double[] pivots, int negatives)
    {
        _order = order;
        _columnRows = columnRows;
        _columnValues = columnValues;
        _pivots = pivots;
        Negatives = negatives;
    }

    /// <summary>The most growth, relative to the largest diagonal of J·Jᵀ, from which a factor's signs are read.</summary>
    internal const double MostGrowth = 100;

    private const double Unit = 1.1102230246251565e-16;   // the unit roundoff, 2⁻⁵³

    /// <summary>How many pivots are negative: how many singular values are under √shift.</summary>
    public int Negatives { get; }

    /// <summary>
    /// The factor of J·Jᵀ − <paramref name="shift"/>·I for the rows given by their variables (ascending) and values, over
    /// <paramref name="n"/> variables, the shift raised by the factor's rounding; null where a pivot is too near zero for its
    /// sign to be read or, with <paramref name="definite"/>, isn't positive (some singular value is at most √shift), the
    /// row in <paramref name="failedAt"/>; or where the factor grew too much to read (<paramref name="failedAt"/> -1).
    /// </summary>
    public static GramFactor? Factor(int n, int[][] variables, double[][] values, double shift, bool definite, out int failedAt)
    {
        int m = variables.Length;
        var order = RowOrdering.MinimumDegree(n, variables);
        var position = new int[m];
        for (int k = 0; k < m; k++)
            position[order[k]] = k;

        // The rows' graph by position: rows reading a variable in common, each neighbour once
        var byVariable = new List<int>[n];
        for (int i = 0; i < m; i++)
        {
            foreach (int v in variables[i])
                (byVariable[v] ??= []).Add(i);
        }

        var seen = new int[m];
        Array.Fill(seen, -1);
        var neighbours = new int[m][];
        for (int i = 0; i < m; i++)
        {
            int pi = position[i];
            var list = new List<int>();
            foreach (int v in variables[i])
            {
                foreach (int j in byVariable[v])
                {
                    int pj = position[j];
                    if (pj > pi && seen[pj] != pi)
                    {
                        seen[pj] = pi;
                        list.Add(pj);
                    }
                }
            }

            neighbours[pi] = [.. list];
        }

        // The pattern, by the elimination tree: column k's rows are its later neighbours and its children's rows after k
        var columnRows = new int[m][];
        var children = new List<int>[m];
        Array.Fill(seen, -1);
        for (int k = 0; k < m; k++)
        {
            var rows = new List<int>();
            foreach (int r in neighbours[k])
            {
                if (seen[r] != k)
                {
                    seen[r] = k;
                    rows.Add(r);
                }
            }

            foreach (int c in children[k] ?? [])
            {
                foreach (int r in columnRows[c])
                {
                    if (r > k && seen[r] != k)
                    {
                        seen[r] = k;
                        rows.Add(r);
                    }
                }
            }

            rows.Sort();
            columnRows[k] = [.. rows];
            if (rows.Count > 0)
                (children[rows[0]] ??= []).Add(k);
        }

        // Which earlier columns reach each row, in order: the columns to subtract from it
        var reaching = new List<int>[m];
        for (int k = 0; k < m; k++)
        {
            foreach (int r in columnRows[k])
                (reaching[r] ??= []).Add(k);
        }

        double scale = 0;
        for (int i = 0; i < m; i++)
            scale = Math.Max(scale, Dot(variables[i], values[i], variables[i], values[i]));
        shift += 4.0 * m * m * Unit * (1 + MostGrowth) * scale;

        // Left-looking LDLᵀ: x = A[:, k] less L[k, j]·D[j]·L[:, j] over the columns j reaching k, then D[k] = x[k]
        var columnValues = new double[m][];
        var pivots = new double[m];
        var work = new double[m];
        var at = new int[m];   // where column j's list has got to: its row k is found from there
        int negatives = 0;
        for (int k = 0; k < m; k++)
        {
            int i = order[k];
            work[k] = Dot(variables[i], values[i], variables[i], values[i]) - shift;
            foreach (int r in columnRows[k])
            {
                int row = order[r];
                work[r] = Dot(variables[i], values[i], variables[row], values[row]);
            }

            foreach (int j in reaching[k] ?? [])
            {
                var rows = columnRows[j];
                var l = columnValues[j];
                int p = at[j];
                while (rows[p] != k)
                    p++;
                double ldj = l[p] * pivots[j];
                work[k] -= ldj * l[p];
                for (int a = p + 1; a < rows.Length; a++)
                    work[rows[a]] -= ldj * l[a];
                at[j] = p + 1;
            }

            double pivot = work[k];
            if (!(Math.Abs(pivot) > 1e-13 * scale) || definite && pivot < 0)
            {
                failedAt = i;
                return null;
            }

            if (pivot < 0)
                negatives++;
            pivots[k] = pivot;
            var column = new double[columnRows[k].Length];
            for (int a = 0; a < column.Length; a++)
            {
                int r = columnRows[k][a];
                column[a] = work[r] / pivot;
                work[r] = 0;
            }

            work[k] = 0;
            columnValues[k] = column;
        }

        // The growth: past the most, the signs can't be read
        for (int k = 0; k < m; k++)
        {
            double sum = 1;
            foreach (double l in columnValues[k])
                sum += l * l;
            if (!(Math.Abs(pivots[k]) * sum <= MostGrowth * scale))
            {
                failedAt = -1;
                return null;
            }
        }

        failedAt = -1;
        return new GramFactor(order, columnRows, columnValues, pivots, negatives);
    }

    /// <summary>Solves (J·Jᵀ − shift·I)·y = <paramref name="b"/>, by row.</summary>
    public double[] Solve(double[] b)
    {
        int m = _order.Length;
        var y = new double[m];
        for (int k = 0; k < m; k++)
            y[k] = b[_order[k]];

        // L·z = y, then D, then Lᵀ·u = z: the columns in order and back
        for (int k = 0; k < m; k++)
        {
            var rows = _columnRows[k];
            var l = _columnValues[k];
            for (int a = 0; a < rows.Length; a++)
                y[rows[a]] -= l[a] * y[k];
        }

        for (int k = 0; k < m; k++)
            y[k] /= _pivots[k];

        for (int k = m - 1; k >= 0; k--)
        {
            var rows = _columnRows[k];
            var l = _columnValues[k];
            double sum = y[k];
            for (int a = 0; a < rows.Length; a++)
                sum -= l[a] * y[rows[a]];
            y[k] = sum;
        }

        var u = new double[m];
        for (int k = 0; k < m; k++)
            u[_order[k]] = y[k];
        return u;
    }

    // The dot of two sparse rows, each by its ascending variables, in the order of the first's
    private static double Dot(int[] av, double[] a, int[] bv, double[] b)
    {
        double sum = 0;
        int j = 0;
        for (int i = 0; i < av.Length; i++)
        {
            while (j < bv.Length && bv[j] < av[i])
                j++;
            if (j < bv.Length && bv[j] == av[i])
                sum += a[i] * b[j];
        }

        return sum;
    }
}
