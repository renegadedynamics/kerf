namespace Kerf.Sketching.Numerics;

/// <summary>
/// A dense QR factorisation with column pivoting, A·P = Q·R, by Householder reflections (Golub and Van Loan, Matrix
/// Computations, section 5.4.1): the solver's linear algebra, written here so that every operation and its order is
/// Kerf's (decision 31003). The column of largest remaining norm is taken next, the first in index order on a tie, and
/// the norms are summed afresh at each step rather than downdated, so the pivots don't depend on rounding carried from
/// earlier steps. The diagonal of R then falls in magnitude, which is what a rank decision reads (17B).
/// </summary>
/// <remarks>
/// The matrix is held by columns, <c>a[column * rows + row]</c>, and is overwritten: R above the diagonal, the
/// Householder vectors on and below it (their first elements in <see cref="_vectorHeads"/>).
/// </remarks>
internal sealed class DenseQr
{
    private readonly double[] _a;
    private readonly double[] _diagonal;      // R's diagonal
    private readonly double[] _vectorHeads;   // each reflection vector's first element
    private readonly double[] _vectorNorms2;  // each reflection vector's squared norm (0: no reflection)
    private readonly int[] _permutation;      // column k of A·P is column _permutation[k] of A

    /// <summary>Factors <paramref name="a"/> (<paramref name="rows"/> × <paramref name="columns"/>, by columns), in place.</summary>
    public DenseQr(double[] a, int rows, int columns)
    {
        _a = a;
        Rows = rows;
        Columns = columns;
        int steps = Math.Min(rows, columns);
        _diagonal = new double[columns];
        _vectorHeads = new double[columns];
        _vectorNorms2 = new double[columns];
        _permutation = new int[columns];
        for (int j = 0; j < columns; j++)
            _permutation[j] = j;
        Steps = steps;

        for (int k = 0; k < steps; k++)
        {
            // The pivot: the remaining column of largest norm over rows k.., the first on a tie
            int best = k;
            double bestNorm2 = -1;
            for (int j = k; j < columns; j++)
            {
                double s = SumOfSquares(j, k);
                if (s > bestNorm2)
                {
                    best = j;
                    bestNorm2 = s;
                }
            }

            if (best != k)
                SwapColumns(k, best);

            int ck = k * rows;
            double norm = Math.Sqrt(bestNorm2);
            if (norm == 0)
            {
                // What's left is zero: R's remaining diagonal is zero and nothing more is reflected
                for (int j = k; j < columns; j++)
                    _diagonal[j] = 0;
                Steps = k;
                break;
            }

            // The reflection taking column k to (alpha, 0, …, 0), alpha of the sign that avoids cancellation
            double head = _a[ck + k];
            double alpha = head >= 0 ? -norm : norm;
            double v0 = head - alpha;
            double vNorm2 = v0 * v0;
            for (int i = k + 1; i < rows; i++)
                vNorm2 += _a[ck + i] * _a[ck + i];
            _vectorHeads[k] = v0;
            _vectorNorms2[k] = vNorm2;
            _diagonal[k] = alpha;

            for (int j = k + 1; j < columns; j++)
                Reflect(k, _a, j * rows);
        }
    }

    /// <summary>The rows of the matrix factored.</summary>
    public int Rows { get; }

    /// <summary>The columns of the matrix factored.</summary>
    public int Columns { get; }

    /// <summary>How many reflections were made: min(rows, columns), or fewer if the rest of the matrix was zero.</summary>
    public int Steps { get; }

    /// <summary>R's diagonal element <paramref name="k"/> (column <paramref name="k"/> of A·P), falling in magnitude with k.</summary>
    public double Diagonal(int k) => _diagonal[k];

    /// <summary>The column of A that is column <paramref name="k"/> of A·P.</summary>
    public int Permutation(int k) => _permutation[k];

    /// <summary>R's element (<paramref name="row"/>, <paramref name="column"/>), for <paramref name="row"/> &lt;= <paramref name="column"/>.</summary>
    public double R(int row, int column) => row == column ? _diagonal[row] : _a[column * Rows + row];

    /// <summary>Overwrites <paramref name="b"/> (one value for each row) with Qᵀ·b.</summary>
    public void ApplyQTransposed(double[] b)
    {
        for (int k = 0; k < Steps; k++)
            Reflect(k, b, 0);
    }

    /// <summary>Overwrites <paramref name="v"/> (one value for each row) with Q·v.</summary>
    public void ApplyQ(double[] v)
    {
        for (int k = Steps - 1; k >= 0; k--)
            Reflect(k, v, 0);
    }

    /// <summary>
    /// The numerical rank: how many of R's diagonal elements exceed <paramref name="relativeTolerance"/> times the first
    /// in magnitude (they fall in magnitude, so they are the leading ones).
    /// </summary>
    public int Rank(double relativeTolerance)
    {
        if (Steps == 0)
            return 0;
        double threshold = relativeTolerance * Math.Abs(_diagonal[0]);
        int k = 0;
        while (k < Steps && Math.Abs(_diagonal[k]) > threshold)
            k++;
        return k;
    }

    /// <summary>
    /// For this factorisation of Aᵀ (so A·w = c has a row for each column factored): the minimum-norm w with the leading
    /// <paramref name="rank"/> rows in pivot order met exactly, the rest, dependent on them, left to follow. With Aᵀ·P = Q·R,
    /// the rows of A in pivot order are Rᵀ·Qᵀ, so w = Q₁·y with R₁₁ᵀ·y = (Pᵀc) taken to <paramref name="rank"/>.
    /// </summary>
    public double[] MinimumNormTransposedSolve(double[] c, int rank)
    {
        var w = new double[Rows];
        for (int k = 0; k < rank; k++)
        {
            double sum = c[_permutation[k]];
            for (int i = 0; i < k; i++)
                sum -= _a[k * Rows + i] * w[i];
            w[k] = sum / _diagonal[k];
        }

        ApplyQ(w);
        return w;
    }

    /// <summary>
    /// The least-squares solution x of A·x ≈ b, for a matrix of full column rank (every diagonal element of R non-zero):
    /// Qᵀb, then R's triangle solved upwards, then unpermuted. <paramref name="b"/> is overwritten.
    /// </summary>
    public double[] SolveLeastSquares(double[] b)
    {
        ApplyQTransposed(b);
        int n = Columns;
        var z = new double[n];
        for (int k = n - 1; k >= 0; k--)
        {
            double sum = b[k];
            for (int j = k + 1; j < n; j++)
                sum -= _a[j * Rows + k] * z[j];
            z[k] = sum / _diagonal[k];
        }

        var x = new double[n];
        for (int k = 0; k < n; k++)
            x[_permutation[k]] = z[k];
        return x;
    }

    // Reflection k applied to the column of 'target' starting at 'offset': y -= v·(2·vᵀy/vᵀv)
    private void Reflect(int k, double[] target, int offset)
    {
        double vNorm2 = _vectorNorms2[k];
        if (vNorm2 == 0)
            return;
        int ck = k * Rows;
        double dot = _vectorHeads[k] * target[offset + k];
        for (int i = k + 1; i < Rows; i++)
            dot += _a[ck + i] * target[offset + i];
        double f = (dot + dot) / vNorm2;
        target[offset + k] -= f * _vectorHeads[k];
        for (int i = k + 1; i < Rows; i++)
            target[offset + i] -= f * _a[ck + i];
    }

    private double SumOfSquares(int column, int fromRow)
    {
        int c = column * Rows;
        double s = 0;
        for (int i = fromRow; i < Rows; i++)
            s += _a[c + i] * _a[c + i];
        return s;
    }

    private void SwapColumns(int j1, int j2)
    {
        int c1 = j1 * Rows, c2 = j2 * Rows;
        for (int i = 0; i < Rows; i++)
            (_a[c1 + i], _a[c2 + i]) = (_a[c2 + i], _a[c1 + i]);
        (_permutation[j1], _permutation[j2]) = (_permutation[j2], _permutation[j1]);
    }
}
