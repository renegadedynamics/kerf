namespace Kerf.Sketching.Numerics;

/// <summary>
/// The structure of a sketch's augmented systems, K = [H Jᵀ; J −G], and the pattern of their sparse LDLᵀ factor (unit 17C;
/// sketching/docs/solver.md): one node for each variable (0..n−1) and one for each row (n..n+m−1); a row joined to the
/// variables it reads, and those variables joined to one another (H, the Hessian of the Lagrangian, couples them). It is
/// worked out from the pattern alone, never the values, so it depends only on which rows read which variables, and a
/// solve that reuses it does exactly the arithmetic of one that works it out afresh (decision 2482).
/// </summary>
/// <remarks>
/// The elimination order is minimum degree, by eliminating nodes on the graph one at a time, the node of least degree
/// next, the lowest-numbered on a tie, so the order is fixed by the pattern. Eliminating a node joins its neighbours, which
/// gives the factor's columns directly: column k's rows are the neighbours node k has when it is eliminated. Any order
/// factors a quasi-definite K (H and G positive definite) without pivoting (Vanderbei, 1995), which is what the damped
/// phase's systems are, and what the other phases' are made when they aren't (sketching/docs/dragging.md).
/// </remarks>
internal sealed class KktPattern
{
    /// <summary>Works out the pattern for <paramref name="n"/> variables and rows reading <paramref name="rowVariables"/> (each sorted, distinct).</summary>
    public KktPattern(int n, int[][] rowVariables)
    {
        VariableCount = n;
        RowCount = rowVariables.Length;
        int size = n + rowVariables.Length;
        Size = size;
        RowVariables = rowVariables;

        // The graph: each node's neighbours, in the order first met
        var adjacency = new List<int>[size];
        for (int v = 0; v < size; v++)
            adjacency[v] = [];
        var mark = new int[size];
        int stamp = 0;
        for (int i = 0; i < rowVariables.Length; i++)
        {
            var vars = rowVariables[i];
            for (int a = 0; a < vars.Length; a++)
            {
                adjacency[n + i].Add(vars[a]);
                adjacency[vars[a]].Add(n + i);
            }
        }

        for (int v = 0; v < n; v++)
        {
            // A variable's neighbours among the variables: those its rows read
            stamp++;
            mark[v] = stamp;
            var list = adjacency[v];
            int rows = list.Count;
            for (int t = 0; t < rows; t++)
            {
                foreach (int w in rowVariables[list[t] - n])
                {
                    if (mark[w] != stamp)
                    {
                        mark[w] = stamp;
                        list.Add(w);
                    }
                }
            }
        }

        // Minimum degree, ties to the lowest node: a binary heap of (degree, node), stale entries skipped
        var order = new int[size];
        var position = new int[size];
        var columns = new int[size][];
        var heap = new MinHeap(2 * size);
        for (int v = 0; v < size; v++)
            heap.Push(Key(adjacency[v].Count, v, size));
        var eliminated = new bool[size];
        for (int k = 0; k < size; k++)
        {
            int v;
            while (true)
            {
                long first = heap.Pop();
                v = (int)(first % size);
                if (!eliminated[v] && first / size == adjacency[v].Count)
                    break;
            }

            order[k] = v;
            position[v] = k;
            eliminated[v] = true;
            var neighbours = adjacency[v];
            columns[v] = [.. neighbours];
            foreach (int u in neighbours)
            {
                // u loses v and gains v's other neighbours
                var list = adjacency[u];
                stamp++;
                foreach (int w in list)
                    mark[w] = stamp;
                int at = list.IndexOf(v);
                list[at] = list[^1];
                list.RemoveAt(list.Count - 1);
                foreach (int w in neighbours)
                {
                    if (w != u && mark[w] != stamp)
                        list.Add(w);
                }

                heap.Push(Key(list.Count, u, size));
            }

            adjacency[v] = [];
        }

        Order = order;
        Position = position;

        // The factor's columns by position, their rows by position ascending
        ColumnStart = new int[size + 1];
        for (int k = 0; k < size; k++)
            ColumnStart[k + 1] = ColumnStart[k] + columns[order[k]].Length;
        ColumnRows = new int[ColumnStart[size]];
        for (int k = 0; k < size; k++)
        {
            var rows = columns[order[k]];
            int s = ColumnStart[k];
            for (int t = 0; t < rows.Length; t++)
                ColumnRows[s + t] = position[rows[t]];
            Array.Sort(ColumnRows, s, rows.Length);
        }

        // For the left-looking factorisation: for each column j, the earlier columns k with a row j, k ascending, and the slot
        var counts = new int[size + 1];
        for (int s = 0; s < ColumnRows.Length; s++)
            counts[ColumnRows[s] + 1]++;
        for (int j = 0; j < size; j++)
            counts[j + 1] += counts[j];
        RowStart = (int[])counts.Clone();
        RowColumns = new int[ColumnRows.Length];
        RowSlots = new int[ColumnRows.Length];
        var fill = (int[])counts.Clone();
        for (int k = 0; k < size; k++)
        {
            for (int s = ColumnStart[k]; s < ColumnStart[k + 1]; s++)
            {
                int j = ColumnRows[s];
                RowColumns[fill[j]] = k;
                RowSlots[fill[j]] = s;
                fill[j]++;
            }
        }

        // Where each row's derivatives go, and each pair of a row's variables (H)
        JacobianSlots = new int[rowVariables.Length][];
        HessianSlots = new int[rowVariables.Length][];
        for (int i = 0; i < rowVariables.Length; i++)
        {
            var vars = rowVariables[i];
            var js = new int[vars.Length];
            for (int a = 0; a < vars.Length; a++)
                js[a] = Slot(n + i, vars[a]);
            JacobianSlots[i] = js;
            var hs = new int[vars.Length * (vars.Length - 1) / 2];
            int t = 0;
            for (int a = 0; a < vars.Length; a++)
            {
                for (int b = a + 1; b < vars.Length; b++)
                    hs[t++] = Slot(vars[a], vars[b]);
            }

            HessianSlots[i] = hs;
        }
    }

    private int[]? _basisOrder;
    private Diagnostics.SpreadRows? _spread;

    public int VariableCount { get; }

    public int RowCount { get; }

    /// <summary>
    /// The rows in the order 17E's diagnostics build a basis of them in (<see cref="Diagnostics.RowOrdering"/>), worked out
    /// from the pattern on first use and kept; threads racing to work it out store equal orders.
    /// </summary>
    public int[] BasisOrder
    {
        get
        {
            var order = Volatile.Read(ref _basisOrder);
            if (order is null)
            {
                order = Diagnostics.RowOrdering.MinimumDegree(VariableCount, RowVariables);
                Volatile.Write(ref _basisOrder, order);
            }

            return order;
        }
    }

    /// <summary>
    /// The rows as the diagnostics' first basis takes them, groups sharing a first term as chains of differences, and the
    /// order it takes them in (<see cref="Diagnostics.SpreadRows"/>; unit 17F), worked out on first use and kept while the
    /// rows still group as they did; threads racing to work it out store equal chains.
    /// </summary>
    public Diagnostics.SpreadRows Spread(Solving.Row[] rows)
    {
        var kept = Volatile.Read(ref _spread);
        var spread = Diagnostics.SpreadRows.For(rows, VariableCount, kept);
        if (!ReferenceEquals(spread, kept))
            Volatile.Write(ref _spread, spread);
        return spread;
    }

    /// <summary>n + m.</summary>
    public int Size { get; }

    /// <summary>The variables each row reads, sorted.</summary>
    public int[][] RowVariables { get; }

    /// <summary>The node eliminated k-th.</summary>
    public int[] Order { get; }

    /// <summary>Where each node is eliminated.</summary>
    public int[] Position { get; }

    /// <summary>The factor's column k (by position) has its rows at <see cref="ColumnRows"/>[ColumnStart[k]..ColumnStart[k + 1]].</summary>
    public int[] ColumnStart { get; }

    public int[] ColumnRows { get; }

    public int[] RowStart { get; }

    public int[] RowColumns { get; }

    public int[] RowSlots { get; }

    /// <summary>For row i, the slot of its derivative by each of its variables (in <see cref="RowVariables"/>' order).</summary>
    public int[][] JacobianSlots { get; }

    /// <summary>For row i, the slot of each pair (a, b), a &lt; b, of its variables, pairs in order.</summary>
    public int[][] HessianSlots { get; }

    /// <summary>How many numbers the factor's strict lower triangle holds.</summary>
    public int FactorCount => ColumnRows.Length;

    /// <summary>The slot of the off-diagonal element between nodes <paramref name="a"/> and <paramref name="b"/>.</summary>
    public int Slot(int a, int b)
    {
        int p = Position[a], q = Position[b];
        int column = p < q ? p : q, row = p < q ? q : p;
        int slot = Array.BinarySearch(ColumnRows, ColumnStart[column], ColumnStart[column + 1] - ColumnStart[column], row);
        if (slot < 0)
            throw new InvalidOperationException("Not in the pattern.");
        return slot;
    }

    /// <summary>Whether two sets of rows read the same variables, so one pattern serves both.</summary>
    public bool Matches(int n, int[][] rowVariables)
    {
        if (n != VariableCount || rowVariables.Length != RowVariables.Length)
            return false;
        for (int i = 0; i < rowVariables.Length; i++)
        {
            if (!rowVariables[i].AsSpan().SequenceEqual(RowVariables[i]))
                return false;
        }

        return true;
    }

    private static long Key(int degree, int node, int size) => (long)degree * size + node;

    // A binary heap of distinct keys, the least on top
    private sealed class MinHeap(int capacity)
    {
        private long[] _keys = new long[capacity];
        private int _count;

        public void Push(long key)
        {
            if (_count == _keys.Length)
                Array.Resize(ref _keys, 2 * _keys.Length);
            int i = _count++;
            while (i > 0)
            {
                int parent = (i - 1) / 2;
                if (_keys[parent] <= key)
                    break;
                _keys[i] = _keys[parent];
                i = parent;
            }

            _keys[i] = key;
        }

        public long Pop()
        {
            long top = _keys[0];
            long last = _keys[--_count];
            int i = 0;
            while (true)
            {
                int child = 2 * i + 1;
                if (child >= _count)
                    break;
                if (child + 1 < _count && _keys[child + 1] < _keys[child])
                    child++;
                if (_keys[child] >= last)
                    break;
                _keys[i] = _keys[child];
                i = child;
            }

            _keys[i] = last;
            return top;
        }
    }
}

/// <summary>
/// The numbers of an LDLᵀ factorisation in a <see cref="KktPattern"/>, left-looking, column by column in elimination order,
/// every update in a fixed order (decision 2482). No pivoting: the caller makes the matrix quasi-definite, or checks the
/// inertia (<see cref="PositivePivots"/>) and makes it so.
/// </summary>
internal sealed class SparseLdl
{
    private readonly KktPattern _pattern;
    private readonly double[] _work;

    public SparseLdl(KktPattern pattern)
    {
        _pattern = pattern;
        Diagonal = new double[pattern.Size];
        Values = new double[pattern.FactorCount];
        _work = new double[pattern.Size];
    }

    public KktPattern Pattern => _pattern;

    /// <summary>Before <see cref="Factor"/>: K's diagonal, by node. After: D, by position.</summary>
    public double[] Diagonal { get; }

    /// <summary>Before <see cref="Factor"/>: K's off-diagonal elements in their slots. After: L's.</summary>
    public double[] Values { get; }

    /// <summary>How many of D's elements are positive, after <see cref="Factor"/>.</summary>
    public int PositivePivots { get; private set; }

    /// <summary>Clears the matrix, to assemble another.</summary>
    public void Clear()
    {
        Array.Clear(Diagonal);
        Array.Clear(Values);
    }

    /// <summary>Factors the assembled matrix in place; false if a pivot is zero or not finite.</summary>
    public bool Factor()
    {
        var p = _pattern;
        int size = p.Size;
        var cs = p.ColumnStart;
        var rows = p.ColumnRows;
        var values = Values;
        var w = _work;

        // The diagonal by position
        var d = new double[size];
        for (int k = 0; k < size; k++)
            d[k] = Diagonal[p.Order[k]];

        int positive = 0;
        for (int j = 0; j < size; j++)
        {
            int start = cs[j], end = cs[j + 1];
            for (int s = start; s < end; s++)
                w[rows[s]] = values[s];
            double dj = d[j];
            for (int e = p.RowStart[j]; e < p.RowStart[j + 1]; e++)
            {
                int k = p.RowColumns[e], sk = p.RowSlots[e];
                double ljk = values[sk];
                double t = ljk * Diagonal[k];
                dj -= ljk * t;
                int kEnd = cs[k + 1];
                for (int s = sk + 1; s < kEnd; s++)
                    w[rows[s]] -= values[s] * t;
            }

            if (!(dj != 0 && double.IsFinite(dj)))
            {
                for (int s = start; s < end; s++)
                    w[rows[s]] = 0;
                return false;
            }

            Diagonal[j] = dj;   // by position from here on (positions before j are done, j's node value was read into d)
            if (dj > 0)
                positive++;
            for (int s = start; s < end; s++)
            {
                values[s] = w[rows[s]] / dj;
                w[rows[s]] = 0;
            }
        }

        PositivePivots = positive;
        return true;
    }

    /// <summary>Solves K·z = b after <see cref="Factor"/>: <paramref name="b"/> by node in, z by node out.</summary>
    public void Solve(double[] b)
    {
        var p = _pattern;
        int size = p.Size;
        var cs = p.ColumnStart;
        var rows = p.ColumnRows;
        var values = Values;
        var z = _work;
        for (int k = 0; k < size; k++)
            z[k] = b[p.Order[k]];
        for (int j = 0; j < size; j++)
        {
            double zj = z[j];
            if (zj != 0)
            {
                for (int s = cs[j]; s < cs[j + 1]; s++)
                    z[rows[s]] -= values[s] * zj;
            }
        }

        for (int j = 0; j < size; j++)
            z[j] /= Diagonal[j];
        for (int j = size - 1; j >= 0; j--)
        {
            double zj = z[j];
            for (int s = cs[j]; s < cs[j + 1]; s++)
                zj -= values[s] * z[rows[s]];
            z[j] = zj;
        }

        for (int k = 0; k < size; k++)
        {
            b[p.Order[k]] = z[k];
            z[k] = 0;
        }
    }
}
