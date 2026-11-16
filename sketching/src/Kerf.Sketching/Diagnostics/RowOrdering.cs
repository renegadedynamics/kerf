namespace Kerf.Sketching.Diagnostics;

/// <summary>
/// An order of a Jacobian's rows in which a <see cref="RowBasis"/> stays sparse (unit 17E): minimum degree on the graph
/// of the rows, two rows neighbours when they read a variable in common, ties to the lowest row. It is the order that
/// keeps the Cholesky factor of J·Jᵀ sparse, which is the R of the basis. Worked out from which rows read which
/// variables alone, so it is deterministic and is kept with the sketch's structure.
/// </summary>
/// <remarks>
/// The graph is held as cliques ("elements", as approximate minimum degree holds them): at first one for each variable,
/// the rows reading it; eliminating a row merges the elements it is in into one, without it. A live element holds only
/// rows not yet eliminated (eliminating any of its rows merges it away), so its size is its count. A row's degree is the
/// number of other rows in its elements, counted exactly: after a merge, every row of the new element is recounted as
/// the new element's size less one, plus the rows of its other elements not in the new one.
/// </remarks>
internal static class RowOrdering
{
    public static int[] MinimumDegree(int n, int[][] rowVariables)
    {
        int m = rowVariables.Length;
        var members = new List<int[]>();       // each element's rows
        var alive = new List<bool>();
        var rowElements = new List<int>[m];
        for (int i = 0; i < m; i++)
            rowElements[i] = [];

        // The variables' elements: the rows reading each, in row order
        var counts = new int[n];
        foreach (var vars in rowVariables)
        {
            foreach (int v in vars)
                counts[v]++;
        }

        var byVariable = new int[n];
        for (int v = 0; v < n; v++)
        {
            byVariable[v] = counts[v] == 0 ? -1 : members.Count;
            if (counts[v] > 0)
            {
                members.Add(new int[counts[v]]);
                alive.Add(true);
            }
        }

        Array.Clear(counts);
        for (int i = 0; i < m; i++)
        {
            foreach (int v in rowVariables[i])
            {
                int e = byVariable[v];
                members[e][counts[v]++] = i;
                rowElements[i].Add(e);
            }
        }

        var mark = new int[m];
        var inMerged = new int[m];
        int stamp = 0, mergedStamp = 0;
        var eliminated = new bool[m];
        var degree = new int[m];
        var heap = new KeyHeap(2 * m + 1);
        for (int i = 0; i < m; i++)
        {
            degree[i] = Degree(i, -1);
            heap.Push(Key(degree[i], i));
        }

        var order = new int[m];
        var merged = new List<int>();
        for (int k = 0; k < m; k++)
        {
            int r;
            while (true)
            {
                long key = heap.Pop();
                r = (int)(key % m);
                if (!eliminated[r] && key == Key(degree[r], r))
                    break;
            }

            order[k] = r;
            eliminated[r] = true;

            // Merge r's elements into one, without r
            stamp++;
            mark[r] = stamp;
            merged.Clear();
            foreach (int e in rowElements[r])
            {
                if (!alive[e])
                    continue;
                alive[e] = false;
                foreach (int u in members[e])
                {
                    if (mark[u] != stamp)
                    {
                        mark[u] = stamp;
                        merged.Add(u);
                    }
                }
            }

            if (merged.Count == 0)
                continue;
            int element = members.Count;
            members.Add([.. merged]);
            alive.Add(true);
            mergedStamp++;
            foreach (int u in merged)
            {
                inMerged[u] = mergedStamp;
                var list = rowElements[u];
                int kept = 0;
                for (int t = 0; t < list.Count; t++)
                {
                    if (alive[list[t]])
                        list[kept++] = list[t];
                }

                list.RemoveRange(kept, list.Count - kept);
                list.Add(element);
            }

            foreach (int u in merged)
            {
                degree[u] = Degree(u, element);
                heap.Push(Key(degree[u], u));
            }
        }

        return order;

        // The rows sharing an element with 'row', but 'row'; 'common', if not -1, an element of it whose rows are all
        // marked in inMerged, counted by its size
        int Degree(int row, int common)
        {
            stamp++;
            mark[row] = stamp;
            int d = common < 0 ? 0 : members[common].Length - 1;
            foreach (int e in rowElements[row])
            {
                if (e == common || !alive[e])
                    continue;
                foreach (int u in members[e])
                {
                    if (mark[u] != stamp && (common < 0 || inMerged[u] != mergedStamp))
                    {
                        mark[u] = stamp;
                        d++;
                    }
                }
            }

            return d;
        }

        long Key(int d, int row) => (long)d * m + row;
    }

    // A binary heap of distinct keys, the least on top
    private sealed class KeyHeap(int capacity)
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
