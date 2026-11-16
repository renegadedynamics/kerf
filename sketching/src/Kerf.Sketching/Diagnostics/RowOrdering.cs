namespace Kerf.Sketching.Diagnostics;

/// <summary>
/// An order of a Jacobian's rows in which a <see cref="RowBasis"/> stays sparse (unit 17E): minimum degree on the graph
/// of the rows, two rows neighbours when they read a variable in common, ties to the lowest row. It is the order that
/// keeps the Cholesky factor of J·Jᵀ sparse, which is the R of the basis. Worked out from which rows read which
/// variables alone, so it is deterministic and may be kept with the sketch's structure.
/// </summary>
/// <remarks>
/// The graph is held as cliques ("elements", as approximate minimum degree holds them): at first one for each variable,
/// the rows reading it; eliminating a row merges the elements it is in into one, without it. A row's degree is the
/// number of other rows in its elements, counted exactly.
/// </remarks>
internal static class RowOrdering
{
    public static int[] MinimumDegree(int n, int[][] rowVariables)
    {
        int m = rowVariables.Length;
        var members = new List<List<int>>();          // each element's rows (live ones), in the order added
        var alive = new List<bool>();
        var rowElements = new List<int>[m];
        for (int i = 0; i < m; i++)
            rowElements[i] = [];
        var byVariable = new int[n];
        Array.Fill(byVariable, -1);
        for (int i = 0; i < m; i++)
        {
            foreach (int v in rowVariables[i])
            {
                if (byVariable[v] < 0)
                {
                    byVariable[v] = members.Count;
                    members.Add([]);
                    alive.Add(true);
                }

                members[byVariable[v]].Add(i);
                rowElements[i].Add(byVariable[v]);
            }
        }

        var mark = new int[m];
        int stamp = 0;
        var eliminated = new bool[m];
        var degree = new int[m];
        var heap = new PriorityQueue<int, long>();
        for (int i = 0; i < m; i++)
        {
            degree[i] = Degree(i);
            heap.Enqueue(i, Key(degree[i], i));
        }

        var order = new int[m];
        for (int k = 0; k < m; k++)
        {
            int r;
            while (true)
            {
                heap.TryDequeue(out r, out long key);
                if (!eliminated[r] && key == Key(degree[r], r))
                    break;
            }

            order[k] = r;
            eliminated[r] = true;

            // Merge r's elements into one, without r
            stamp++;
            mark[r] = stamp;
            var merged = new List<int>();
            foreach (int e in rowElements[r])
            {
                if (!alive[e])
                    continue;
                alive[e] = false;
                foreach (int u in members[e])
                {
                    if (mark[u] != stamp && !eliminated[u])
                    {
                        mark[u] = stamp;
                        merged.Add(u);
                    }
                }
            }

            int element = members.Count;
            members.Add(merged);
            alive.Add(true);
            foreach (int u in merged)
            {
                var list = rowElements[u];
                list.RemoveAll(e => !alive[e]);
                list.Add(element);
            }

            foreach (int u in merged)
            {
                degree[u] = Degree(u);
                heap.Enqueue(u, Key(degree[u], u));
            }
        }

        return order;

        int Degree(int row)
        {
            stamp++;
            mark[row] = stamp;
            int d = 0;
            foreach (int e in rowElements[row])
            {
                if (!alive[e])
                    continue;
                foreach (int u in members[e])
                {
                    if (mark[u] != stamp && !eliminated[u])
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
}
