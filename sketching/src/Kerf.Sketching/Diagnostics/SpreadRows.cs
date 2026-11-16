using Kerf.Sketching.Solving;

namespace Kerf.Sketching.Diagnostics;

/// <summary>
/// The rows as the diagnostics' first basis takes them (unit 17F; sketching/docs/diagnostics.md): rows that share their
/// first term, a distance or a single variable, as "every side equal to the first" and "every radius equal to the
/// first's" do, are taken as a chain, each but the first less the one before it in its group. The chain spans what the
/// rows span (each row is the first plus the differences up to it), so the rank and the null space are the rows' own; but
/// the shared term, which every row of the group reads and which spread every reflection of the group over the whole
/// group, cancels exactly in each difference (the same term at the same point gives the same derivatives, bit for bit),
/// so each difference reads only its own row's and the one before's other variables. Worked out from the rows alone,
/// never from values; the order of the rows a basis takes them in, minimum degree on their graph, is kept with the
/// sketch's structure as 17E's is, and used only while the rows still group and read as they did.
/// </summary>
internal sealed class SpreadRows
{
    private SpreadRows(int[] previous, int[][] variables, int[] order, bool any)
    {
        Previous = previous;
        Variables = variables;
        Order = order;
        Any = any;
    }

    /// <summary>For each row, the row before it in its group, or -1 for the first of a group and a row in none.</summary>
    public int[] Previous { get; }

    /// <summary>The variables each row's form in the chain reads, ascending.</summary>
    public int[][] Variables { get; }

    /// <summary>The rows in minimum-degree order of their forms in the chain (<see cref="RowOrdering"/>).</summary>
    public int[] Order { get; }

    /// <summary>Whether any row is taken as a difference.</summary>
    public bool Any { get; }

    /// <summary>The chain for <paramref name="rows"/>, or <paramref name="kept"/> if it is still theirs.</summary>
    public static SpreadRows For(Row[] rows, int n, SpreadRows? kept)
    {
        var previous = Groups(rows);
        if (kept is not null && kept.Fits(rows, previous))
            return kept;
        var variables = new int[rows.Length][];
        bool any = false;
        Span<int> buffer = stackalloc int[48];
        for (int i = 0; i < rows.Length; i++)
        {
            variables[i] = previous[i] < 0 ? Equations.Variables(rows[i]) : Difference(rows[i], rows[previous[i]], buffer).ToArray();
            any |= previous[i] >= 0;
        }

        return new SpreadRows(previous, variables, any ? RowOrdering.MinimumDegree(n, variables) : [], any);
    }

    // Whether the rows group as this chain's did and each difference reads what it did
    private bool Fits(Row[] rows, int[] previous)
    {
        if (!previous.AsSpan().SequenceEqual(Previous))
            return false;
        Span<int> buffer = stackalloc int[48];
        for (int i = 0; i < rows.Length; i++)
        {
            if (previous[i] >= 0 && !Difference(rows[i], rows[previous[i]], buffer).SequenceEqual(Variables[i]))
                return false;
        }

        return true;
    }

    // Each row's previous member of its group, the rows in order: a group is the rows whose first term is the same
    // distance, or the same single variable
    private static int[] Groups(Row[] rows)
    {
        var previous = new int[rows.Length];
        var last = new Dictionary<Term, int>();   // lookup only, never iterated
        for (int i = 0; i < rows.Length; i++)
        {
            previous[i] = -1;
            var t = rows[i].T1;
            bool shared = t.Kind == TermKind.Distance || (t.Kind == TermKind.Linear && t.I1 < 0 && t.I2 < 0);
            if (!shared)
                continue;
            if (last.TryGetValue(t, out int before))
                previous[i] = before;
            last[t] = i;
        }

        return previous;
    }

    // The variables row − before reads, ascending, in buffer: both rows' variables less those the shared first term alone
    // reads in either, where the two derivatives are the same and cancel
    private static Span<int> Difference(in Row row, in Row before, Span<int> buffer)
    {
        Span<int> shared = stackalloc int[12];
        Span<int> rest = stackalloc int[32];
        int sharedCount = 0, restCount = 0, count = 0;
        Equations.Collect(row.T1, shared, ref sharedCount);
        Equations.Collect(row.T2, rest, ref restCount);
        Equations.Collect(row.T3, rest, ref restCount);
        Equations.Collect(before.T2, rest, ref restCount);
        Equations.Collect(before.T3, rest, ref restCount);
        shared = shared[..sharedCount];
        rest = rest[..restCount];
        Span<int> all = stackalloc int[48];
        int allCount = 0;
        Equations.Collect(row.T1, all, ref allCount);
        Equations.Collect(row.T2, all, ref allCount);
        Equations.Collect(row.T3, all, ref allCount);
        Equations.Collect(before.T1, all, ref allCount);
        Equations.Collect(before.T2, all, ref allCount);
        Equations.Collect(before.T3, all, ref allCount);
        foreach (int v in all[..allCount])
        {
            if ((shared.Contains(v) && !rest.Contains(v)) || buffer[..count].Contains(v))
                continue;
            buffer[count++] = v;
        }

        var span = buffer[..count];
        span.Sort();
        return span;
    }
}
