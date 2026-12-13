namespace Kerf.Modeling;

/// <summary>
/// The sparse Cholesky factor L Lᵀ of a symmetric positive definite matrix, up-looking (after CSparse's <c>cs_chol</c>,
/// T. Davis), in the order the caller gives: one thread, no pivoting, so the same bits on every run and thread. Used by
/// Patch's variational fill (decision 90001), whose matrices are a B-spline surface's poles coupled within a square of the
/// degree's width, ordered by nested dissection of that grid.
/// </summary>
internal sealed class SparseCholesky
{
    // Column j of L: rows _rows[_starts[j].._starts[j + 1]), its diagonal first
    private readonly int[] _starts;
    private readonly int[] _rows;
    private readonly double[] _values;

    private SparseCholesky(int[] starts, int[] rows, double[] values) => (_starts, _rows, _values) = (starts, rows, values);

    /// <summary>The number of nonzero entries in the factor.</summary>
    public int Entries => _starts[^1];

    /// <summary>
    /// The factor of the matrix whose upper triangle (rows at most the column) is given column by column: column j's rows
    /// <paramref name="rows"/>[<paramref name="starts"/>[j] .. <paramref name="starts"/>[j + 1]) and their values. Entries
    /// below the diagonal are ignored; a row given twice in a column is summed. Null where a pivot isn't positive (the
    /// matrix isn't positive definite in working precision). Checks <paramref name="cancel"/> as it goes.
    /// </summary>
    public static SparseCholesky? Factor(int n, int[] starts, int[] rows, double[] values, CancellationToken cancel)
    {
        // The elimination tree
        var parent = new int[n];
        var ancestor = new int[n];
        for (int k = 0; k < n; k++)
        {
            parent[k] = -1;
            ancestor[k] = -1;
            for (int p = starts[k]; p < starts[k + 1]; p++)
            {
                for (int i = rows[p], next; i != -1 && i < k; i = next)
                {
                    next = ancestor[i];
                    ancestor[i] = k;
                    if (next == -1)
                        parent[i] = k;
                }
            }
        }
        // Each column's count, from each row's pattern (the tree's reach of the column's entries above the diagonal)
        var flag = new int[n];
        var stack = new int[n];
        var counts = new int[n];
        Array.Fill(flag, -1);
        for (int k = 0; k < n; k++)
        {
            int top = Reach(k, starts, rows, parent, flag, stack, n);
            for (int q = top; q < n; q++)
                counts[stack[q]]++;
            counts[k]++;
            if ((k & 1023) == 0)
                cancel.ThrowIfCancellationRequested();
        }
        var lp = new int[n + 1];
        for (int k = 0; k < n; k++)
            lp[k + 1] = checked(lp[k] + counts[k]);
        var li = new int[lp[n]];
        var lx = new double[lp[n]];
        var next2 = new int[n];
        Array.Copy(lp, next2, n);
        var x = new double[n];
        Array.Fill(flag, -1);
        for (int k = 0; k < n; k++)
        {
            int top = Reach(k, starts, rows, parent, flag, stack, n);
            x[k] = 0;
            for (int p = starts[k]; p < starts[k + 1]; p++)
                if (rows[p] <= k)
                    x[rows[p]] += values[p];
            double d = x[k];
            x[k] = 0;
            for (; top < n; top++)
            {
                int i = stack[top];
                double lki = x[i] / lx[lp[i]];
                x[i] = 0;
                for (int p = lp[i] + 1; p < next2[i]; p++)
                    x[li[p]] -= lx[p] * lki;
                d -= lki * lki;
                int at = next2[i]++;
                li[at] = k;
                lx[at] = lki;
            }
            if (!(d > 0) || !double.IsFinite(d))
                return null;
            int diagonal = next2[k]++;
            li[diagonal] = k;
            lx[diagonal] = Math.Sqrt(d);
            if ((k & 255) == 0)
                cancel.ThrowIfCancellationRequested();
        }
        return new SparseCholesky(lp, li, lx);
    }

    // The rows of L's row k (the columns i < k with L[k, i] nonzero), in an order that respects the tree: returned as
    // stack[top .. n)
    private static int Reach(int k, int[] starts, int[] rows, int[] parent, int[] flag, int[] stack, int n)
    {
        int top = n;
        flag[k] = k;
        for (int p = starts[k]; p < starts[k + 1]; p++)
        {
            int i = rows[p];
            if (i > k)
                continue;
            int length = 0;
            for (; flag[i] != k; i = parent[i])
            {
                stack[length++] = i;
                flag[i] = k;
            }
            while (length > 0)
                stack[--top] = stack[--length];
        }
        return top;
    }

    /// <summary>Solves L Lᵀ x = b in place.</summary>
    public void Solve(double[] x)
    {
        int n = _starts.Length - 1;
        for (int j = 0; j < n; j++)
        {
            double xj = x[j] /= _values[_starts[j]];
            for (int p = _starts[j] + 1; p < _starts[j + 1]; p++)
                x[_rows[p]] -= _values[p] * xj;
        }
        for (int j = n - 1; j >= 0; j--)
        {
            double sum = x[j];
            for (int p = _starts[j] + 1; p < _starts[j + 1]; p++)
                sum -= _values[p] * x[_rows[p]];
            x[j] = sum / _values[_starts[j]];
        }
    }
}
