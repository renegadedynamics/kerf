namespace Kerf.Sketching.Diagnostics;

/// <summary>
/// An orthonormal basis of the span of rows offered one at a time, in the caller's order (sketching/docs/diagnostics.md):
/// a Householder QR of the rows as columns, without pivoting the rows, in which a row that lies within the span of those
/// accepted before it, to a relative tolerance, is refused instead of reflected. So the rows accepted are the first
/// independent ones in the order given, and those refused are each a combination of rows accepted before them: the order
/// decides which of a dependent set is named (decision 2482: only + − × ÷ and √, every sum in a fixed order).
/// </summary>
/// <remarks>
/// <para>
/// Sparse (unit 17E): each reflection is held over the variables it touches, and maps the accepted row's part outside
/// the span so far onto one variable of its own, its pivot, the lowest-numbered variable in that part not already a
/// pivot. Which variable a reflection maps to doesn't change any distance from a span, only the coordinates the basis
/// is written in, so the rows accepted and refused, the combinations and the complement are those of the dense QR
/// (17B's, which mapped the k-th row to variable k), up to rounding. A row is reflected only by the reflections that
/// reach it: those whose variables meet the row's, then those meeting the variables those added, in the order the
/// reflections were made; the others would add zero. So offering a row costs the reflections it reaches, not all of
/// them over every variable, and a sketch's rows, which each read a few variables, stay cheap.
/// </para>
/// <para>
/// After k rows are accepted, Qᵀ = Hₖ⋯H₁; for any vector g, Qᵀg holds its coordinates in the basis at the pivots and
/// its part orthogonal to the span at the other variables. The orthogonal complement of the span, the null space when
/// the rows are a Jacobian's, is spanned by Q's columns at the variables that are not pivots.
/// </para>
/// </remarks>
internal sealed class RowBasis
{
    private readonly int _n;
    private readonly double _tolerance;
    private readonly List<int[]> _vectorIndex = [];      // each reflection's variables, ascending
    private readonly List<double[]> _vectorValue = [];   // and its vector there
    private readonly List<double> _norms2 = [];          // its squared norm
    private readonly List<int> _pivots = [];             // the variable each accepted row's reflection maps it to
    private readonly List<int[]> _rIndex = [];           // each accepted row's coordinates: column k of R, by accepted row, ascending
    private readonly List<double[]> _rValue = [];
    private readonly List<int>[] _touching;              // for each variable, the reflections whose vectors touch it, ascending
    private readonly int[] _pivotOf;                     // each variable's accepted row, or -1 if it isn't a pivot

    // The working vector: dense values with the variables it holds listed, and stamps marking them
    private readonly double[] _y;
    private readonly int[] _held;
    private int _heldCount;
    private readonly int[] _heldStamp;
    private int[] _queued = [];            // by reflection, the stamp of the last projection that queued it
    private int _stamp;
    private int _low, _high;   // the lowest and highest reflections queued in this projection

    /// <summary>A basis of rows of <paramref name="n"/> elements, refusing rows whose distance from the span, relative to their norm, is no more than <paramref name="relativeTolerance"/>.</summary>
    public RowBasis(int n, double relativeTolerance)
    {
        _n = n;
        _tolerance = relativeTolerance;
        _touching = new List<int>[n];
        _pivotOf = new int[n];
        Array.Fill(_pivotOf, -1);
        _y = new double[n];
        _held = new int[n];
        _heldStamp = new int[n];
    }

    /// <summary>How many rows have been accepted: the rank of those offered.</summary>
    public int Rank => _pivots.Count;

    /// <summary>
    /// The last row offered's distance from the span of those accepted before it, relative to its own norm (0 for a row of
    /// zeros): how near it came to being refused (unit 17F).
    /// </summary>
    public double LastDistance { get; private set; }

    /// <summary>
    /// Offers a row, given by its variables (ascending) and their values: accepts it (and returns true) if its distance
    /// from the span of those accepted, relative to its own norm, is more than the tolerance; else refuses it. A row of
    /// zeros is refused.
    /// </summary>
    public bool Offer(ReadOnlySpan<int> variables, ReadOnlySpan<double> values)
    {
        double norm2 = 0;
        for (int i = 0; i < values.Length; i++)
            norm2 += values[i] * values[i];
        LastDistance = 0;
        if (norm2 == 0)
            return false;
        Project(variables, values, reverse: false);
        double rest2 = RestSquared();
        double relativeDistance = Math.Sqrt(rest2 / norm2);
        LastDistance = relativeDistance;
        if (!(relativeDistance > _tolerance) || Rank == _n)
        {
            Clear();
            return false;
        }

        // The reflection taking the part outside the span to (alpha at the pivot, 0 elsewhere), alpha of the sign that
        // avoids cancellation; the pivot the lowest-numbered variable of that part
        int pivot = -1;
        int count = 0;
        for (int h = 0; h < _heldCount; h++)
        {
            int v = _held[h];
            if (_pivotOf[v] < 0 && pivot < 0)
                pivot = v;
            if (_pivotOf[v] < 0 && (_y[v] != 0 || v == pivot))
                count++;
        }

        double norm = Math.Sqrt(rest2);
        double alpha = _y[pivot] >= 0 ? -norm : norm;
        var index = new int[count];
        var value = new double[count];
        double vNorm2 = 0;
        int c = 0;
        int rCount = 0;
        for (int h = 0; h < _heldCount; h++)
        {
            int v = _held[h];
            if (_pivotOf[v] >= 0)
            {
                rCount++;
                continue;
            }

            if (_y[v] == 0 && v != pivot)
                continue;   // nothing there: the vector stays as sparse as it can
            double e = v == pivot ? _y[v] - alpha : _y[v];
            index[c] = v;
            value[c++] = e;
            vNorm2 += e * e;
        }

        // R's column: the coordinates at the pivots so far, by accepted row, then alpha at its own
        int k = Rank;
        var rIndex = new int[rCount + 1];
        var rValue = new double[rCount + 1];
        int rc = 0;
        for (int h = 0; h < _heldCount; h++)
        {
            int v = _held[h];
            if (_pivotOf[v] >= 0)
            {
                rIndex[rc] = _pivotOf[v];
                rValue[rc++] = _y[v];
            }
        }

        Array.Sort(rIndex, rValue, 0, rCount);
        rIndex[rCount] = k;
        rValue[rCount] = alpha;
        Clear();

        _vectorIndex.Add(index);
        _vectorValue.Add(value);
        _norms2.Add(vNorm2);
        _pivots.Add(pivot);
        _pivotOf[pivot] = k;
        _rIndex.Add(rIndex);
        _rValue.Add(rValue);
        foreach (int v in index)
            (_touching[v] ??= []).Add(k);
        return true;
    }

    /// <summary>
    /// The norm of <paramref name="values"/>' part orthogonal to the span (its variables ascending): its distance from
    /// the span.
    /// </summary>
    public double Distance(ReadOnlySpan<int> variables, ReadOnlySpan<double> values)
    {
        Project(variables, values, reverse: false);
        double rest = Math.Sqrt(RestSquared());
        Clear();
        return rest;
    }

    /// <summary>
    /// The coefficients a, one for each accepted row in the order accepted, of the combination Σ aₖ·rowₖ nearest the
    /// vector (its variables ascending): R·a = (Qᵀg) at the pivots, solved upwards.
    /// </summary>
    public double[] Combination(ReadOnlySpan<int> variables, ReadOnlySpan<double> values)
    {
        Project(variables, values, reverse: false);
        int k = Rank;
        var a = new double[k];
        for (int h = 0; h < _heldCount; h++)
        {
            int v = _held[h];
            if (_pivotOf[v] >= 0)
                a[_pivotOf[v]] = _y[v];
        }

        Clear();

        // Back substitution by columns: a_j from its diagonal, then its part taken from the coordinates above it
        for (int j = k - 1; j >= 0; j--)
        {
            var rIndex = _rIndex[j];
            var rValue = _rValue[j];
            int last = rIndex.Length - 1;
            a[j] /= rValue[last];
            for (int t = last - 1; t >= 0; t--)
                a[rIndex[t]] -= rValue[t] * a[j];
        }

        return a;
    }

    /// <summary>
    /// For each variable, the norm of its unit vector's part orthogonal to the span: how far moving within the complement
    /// can move it. From the complement's orthonormal basis (<see cref="Complement()"/>), each variable's squared elements
    /// summed over its vectors in order.
    /// </summary>
    public double[] ComplementNorms()
    {
        var sum = new double[_n];
        for (int u = 0; u < _n; u++)
        {
            if (_pivotOf[u] >= 0)
                continue;
            ReadOnlySpan<int> one = [u];
            ReadOnlySpan<double> unit = [1.0];
            Project(one, unit, reverse: true);
            for (int h = 0; h < _heldCount; h++)
            {
                int v = _held[h];
                sum[v] += _y[v] * _y[v];
            }

            Clear();
        }

        for (int v = 0; v < _n; v++)
            sum[v] = Math.Sqrt(sum[v]);
        return sum;
    }

    /// <summary>An orthonormal basis of the span's orthogonal complement: Q's columns at the variables that aren't pivots, in their order.</summary>
    public double[][] Complement() => Complement(null);

    /// <summary>
    /// The vectors of <see cref="Complement()"/> at the variables <paramref name="only"/> marks (all if null), in their
    /// order. The vector at a variable no reflection touches is that variable's unit vector.
    /// </summary>
    public double[][] Complement(bool[]? only)
    {
        int count = 0;
        for (int u = 0; u < _n; u++)
        {
            if (_pivotOf[u] < 0 && (only is null || only[u]))
                count++;
        }

        var basis = new double[count][];
        int c = 0;
        for (int u = 0; u < _n; u++)
        {
            if (_pivotOf[u] >= 0 || (only is not null && !only[u]))
                continue;
            ReadOnlySpan<int> one = [u];
            ReadOnlySpan<double> unit = [1.0];
            Project(one, unit, reverse: true);
            var e = new double[_n];
            for (int h = 0; h < _heldCount; h++)
                e[_held[h]] = _y[_held[h]];
            Clear();
            basis[c++] = e;
        }

        return basis;
    }

    /// <summary>
    /// Σₐ weight(a)·(the a-th vector of <see cref="Complement()"/>), each sum over the vectors in order: what summing the
    /// dense vectors gives, bit for bit, without making them (unit 17F). A vector at a variable no reflection touches is
    /// its unit vector, and a dense vector's other elements are zeros, whose products add nothing.
    /// </summary>
    public double[] Combine(Func<int, double> weight)
    {
        var z = new double[_n];
        int a = 0;
        for (int u = 0; u < _n; u++)
        {
            if (_pivotOf[u] >= 0)
                continue;
            double w = weight(a++);
            if (_touching[u] is null)
            {
                z[u] += w * 1.0;
                continue;
            }

            ReadOnlySpan<int> one = [u];
            ReadOnlySpan<double> unit = [1.0];
            Project(one, unit, reverse: true);
            for (int h = 0; h < _heldCount; h++)
                z[_held[h]] += w * _y[_held[h]];
            Clear();
        }

        return z;
    }

    /// <summary>
    /// The unit vector of variable <paramref name="u"/> projected onto the span's orthogonal complement, as a dense vector:
    /// Q·(Qᵀeᵤ at the variables that aren't pivots) (unit 17F).
    /// </summary>
    public double[] ProjectOntoComplement(int u)
    {
        ReadOnlySpan<int> one = [u];
        ReadOnlySpan<double> unit = [1.0];
        Project(one, unit, reverse: false);
        var outside = new List<int>();
        var values = new List<double>();
        for (int h = 0; h < _heldCount; h++)
        {
            int v = _held[h];
            if (_pivotOf[v] < 0 && _y[v] != 0)
            {
                outside.Add(v);
                values.Add(_y[v]);
            }
        }

        Clear();
        var e = new double[_n];
        if (outside.Count == 0)
            return e;
        Project(outside.ToArray(), values.ToArray(), reverse: true);
        for (int h = 0; h < _heldCount; h++)
            e[_held[h]] = _y[_held[h]];
        Clear();
        return e;
    }

    // ---- The working vector ----

    // Loads the vector and applies the reflections that reach it: Qᵀg in order (k ascending), or Q·g (k descending)
    private void Project(ReadOnlySpan<int> variables, ReadOnlySpan<double> values, bool reverse)
    {
        _stamp++;
        if (_queued.Length < _norms2.Count)
            Array.Resize(ref _queued, Math.Max(_norms2.Count, 2 * _queued.Length));
        _low = int.MaxValue;
        _high = -1;
        for (int i = 0; i < variables.Length; i++)
            Hold(variables[i], values[i], reverse, after: reverse ? int.MaxValue : -1);

        // The reflections queued, in order: a scan of the stamps between the lowest and highest queued, which grows as
        // reflections reach further (only ever beyond the one being applied)
        for (int k = reverse ? _high : _low; reverse ? k >= _low : k <= _high; k += reverse ? -1 : 1)
        {
            if (_queued[k] != _stamp)
                continue;
            var index = _vectorIndex[k];
            var value = _vectorValue[k];
            double dot = 0;
            for (int t = 0; t < index.Length; t++)
                dot += value[t] * _y[index[t]];
            if (dot == 0)
                continue;
            double f = (dot + dot) / _norms2[k];
            for (int t = 0; t < index.Length; t++)
            {
                int v = index[t];
                if (_heldStamp[v] != _stamp)
                    Hold(v, 0, reverse, after: k);
                _y[v] -= f * value[t];
            }
        }

        // The variables held, ascending, so every sum over them is in a fixed order
        Array.Sort(_held, 0, _heldCount);
    }

    // Puts variable v in the working vector with value y, queueing the reflections touching it that come after 'after'
    // (before it, when reflecting in reverse)
    private void Hold(int v, double y, bool reverse, int after)
    {
        if (_heldStamp[v] == _stamp)
        {
            _y[v] += y;
            return;
        }

        _heldStamp[v] = _stamp;
        _held[_heldCount++] = v;
        _y[v] = y;
        var touching = _touching[v];
        if (touching is null)
            return;
        foreach (int k in touching)
        {
            if (reverse ? k >= after : k <= after)
                continue;
            if (_queued[k] == _stamp)
                continue;
            _queued[k] = _stamp;
            if (k < _low)
                _low = k;
            if (k > _high)
                _high = k;
        }
    }

    // Σ y² over the variables held that aren't pivots, ascending
    private double RestSquared()
    {
        double s = 0;
        for (int h = 0; h < _heldCount; h++)
        {
            int v = _held[h];
            if (_pivotOf[v] < 0)
                s += _y[v] * _y[v];
        }

        return s;
    }

    private void Clear()
    {
        for (int h = 0; h < _heldCount; h++)
            _y[_held[h]] = 0;
        _heldCount = 0;
    }
}
