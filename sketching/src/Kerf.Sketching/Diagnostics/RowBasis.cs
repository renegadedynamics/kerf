namespace Kerf.Sketching.Diagnostics;

/// <summary>
/// An orthonormal basis of the span of rows offered one at a time, in the caller's order (sketching/docs/diagnostics.md):
/// a Householder QR of the rows as columns, without pivoting, in which a row that lies within the span of those accepted
/// before it, to a relative tolerance, is refused instead of reflected. So the rows accepted are the first independent
/// ones in the order given, and those refused are each a combination of rows accepted before them: the order decides
/// which of a dependent set is named (decision 31003: only + − × ÷ and √, every sum in a fixed order).
/// </summary>
/// <remarks>
/// After k rows are accepted, Qᵀ = Hₖ⋯H₁; for any vector g, the first k elements of Qᵀg are its coordinates in the
/// basis and the rest its part orthogonal to the span. The orthogonal complement of the span, the null space when the
/// rows are a Jacobian's, is spanned by Q's columns k to n − 1.
/// </remarks>
internal sealed class RowBasis
{
    private readonly int _n;
    private readonly double _tolerance;
    private readonly List<double[]> _vectors = [];   // each reflection's vector, zero above its step
    private readonly List<double> _norms2 = [];      // its squared norm (0: no reflection needed)
    private readonly List<double[]> _r = [];         // each accepted row's coordinates: column k of R, k + 1 elements

    /// <summary>A basis of rows of <paramref name="n"/> elements, refusing rows whose distance from the span, relative to their norm, is no more than <paramref name="relativeTolerance"/>.</summary>
    public RowBasis(int n, double relativeTolerance)
    {
        _n = n;
        _tolerance = relativeTolerance;
    }

    /// <summary>How many rows have been accepted: the rank of those offered.</summary>
    public int Rank => _vectors.Count;

    /// <summary>
    /// Offers a row: accepts it (and returns true) if its distance from the span of those accepted, relative to its own
    /// norm, is more than the tolerance; else refuses it. A row of zeros is refused. <paramref name="relativeDistance"/>
    /// is that distance (0 for a row of zeros).
    /// </summary>
    public bool Offer(ReadOnlySpan<double> row, out double relativeDistance)
    {
        var y = Coordinates(row);
        int k = Rank;
        double norm2 = 0;
        for (int i = 0; i < _n; i++)
            norm2 += row[i] * row[i];
        double rest2 = 0;
        for (int i = k; i < _n; i++)
            rest2 += y[i] * y[i];
        if (norm2 == 0)
        {
            relativeDistance = 0;
            return false;
        }

        relativeDistance = Math.Sqrt(rest2 / norm2);
        if (!(relativeDistance > _tolerance) || k == _n)
            return false;

        // The reflection taking y[k..] to (alpha, 0, …), alpha of the sign that avoids cancellation
        double norm = Math.Sqrt(rest2);
        double alpha = y[k] >= 0 ? -norm : norm;
        var v = new double[_n];
        v[k] = y[k] - alpha;
        double vNorm2 = v[k] * v[k];
        for (int i = k + 1; i < _n; i++)
        {
            v[i] = y[i];
            vNorm2 += v[i] * v[i];
        }

        var column = new double[k + 1];
        for (int i = 0; i < k; i++)
            column[i] = y[i];
        column[k] = alpha;
        _vectors.Add(v);
        _norms2.Add(vNorm2);
        _r.Add(column);
        return true;
    }

    /// <summary>Qᵀ·<paramref name="g"/>: the coordinates in the basis, then the part orthogonal to the span.</summary>
    public double[] Coordinates(ReadOnlySpan<double> g)
    {
        var y = g.ToArray();
        for (int k = 0; k < _vectors.Count; k++)
            Reflect(k, y);
        return y;
    }

    /// <summary>
    /// The coefficients a, one for each accepted row in the order accepted, of the combination Σ aₖ·rowₖ nearest
    /// <paramref name="g"/>: R·a = (Qᵀg)[0..k), solved upwards.
    /// </summary>
    public double[] Combination(ReadOnlySpan<double> g)
    {
        var y = Coordinates(g);
        int k = Rank;
        var a = new double[k];
        for (int i = k - 1; i >= 0; i--)
        {
            double sum = y[i];
            for (int j = i + 1; j < k; j++)
                sum -= _r[j][i] * a[j];
            a[i] = sum / _r[i][i];
        }

        return a;
    }

    /// <summary>The norm of unit vector <paramref name="j"/>'s part orthogonal to the span: how far moving within the complement can move coordinate j.</summary>
    public double ComplementNorm(int j)
    {
        var e = new double[_n];
        e[j] = 1;
        var y = Coordinates(e);
        double s = 0;
        for (int i = Rank; i < _n; i++)
            s += y[i] * y[i];
        return Math.Sqrt(s);
    }

    /// <summary>An orthonormal basis of the span's orthogonal complement: Q's columns k to n − 1, in that order.</summary>
    public double[][] Complement()
    {
        int k = Rank;
        var basis = new double[_n - k][];
        for (int c = k; c < _n; c++)
        {
            var e = new double[_n];
            e[c] = 1;
            for (int s = k - 1; s >= 0; s--)
                Reflect(s, e);
            basis[c - k] = e;
        }

        return basis;
    }

    // Reflection k applied to y: y -= v·(2·vᵀy/vᵀv)
    private void Reflect(int k, double[] y)
    {
        double vNorm2 = _norms2[k];
        if (vNorm2 == 0)
            return;
        var v = _vectors[k];
        double dot = 0;
        for (int i = k; i < _n; i++)
            dot += v[i] * y[i];
        double f = (dot + dot) / vNorm2;
        for (int i = k; i < _n; i++)
            y[i] -= f * v[i];
    }
}
