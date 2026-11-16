using Kerf.Sketching.Numerics;

namespace Kerf.Sketching.Solving;

/// <summary>
/// Rows over n variables with their Jacobian held sparse, row by row over the variables each reads, and the pattern of
/// the augmented systems the solve factors (<see cref="KktPattern"/>; unit 17C). The pattern depends only on which rows
/// read which variables, so it may come from an earlier solve of the same structure (<see cref="SolveStructure"/>): the
/// arithmetic is the same either way.
/// </summary>
internal sealed class SparseProblem
{
    private readonly double[] _gradient;   // a dense row, zero between uses

    public SparseProblem(Row[] rows, int n, KktPattern pattern)
    {
        Rows = rows;
        VariableCount = n;
        Pattern = pattern;
        var start = new int[rows.Length + 1];
        for (int i = 0; i < rows.Length; i++)
            start[i + 1] = start[i] + pattern.RowVariables[i].Length;
        JacobianStart = start;
        _gradient = new double[n];
    }

    /// <summary>The variables each row reads, for <see cref="KktPattern"/>.</summary>
    public static int[][] RowVariables(Row[] rows)
    {
        var vars = new int[rows.Length][];
        for (int i = 0; i < rows.Length; i++)
            vars[i] = Equations.Variables(rows[i]);
        return vars;
    }

    public Row[] Rows { get; }

    public int VariableCount { get; }

    public int RowCount => Rows.Length;

    public KktPattern Pattern { get; }

    /// <summary>Row i's derivatives are at [JacobianStart[i], JacobianStart[i + 1]), by its variables in order.</summary>
    public int[] JacobianStart { get; }

    public int JacobianCount => JacobianStart[^1];

    /// <summary>The residuals at <paramref name="x"/> and, if <paramref name="jacobian"/> isn't null, the Jacobian.</summary>
    public void Evaluate(double[] x, double[] r, double[]? jacobian)
    {
        var rows = Rows;
        var g = _gradient;
        for (int i = 0; i < rows.Length; i++)
        {
            if (jacobian is null)
            {
                r[i] = Equations.Evaluate(rows[i], x, []);
                continue;
            }

            r[i] = Equations.Evaluate(rows[i], x, g);
            var vars = Pattern.RowVariables[i];
            int s = JacobianStart[i];
            for (int k = 0; k < vars.Length; k++)
            {
                jacobian[s + k] = g[vars[k]];
                g[vars[k]] = 0;
            }
        }
    }

    /// <summary>The dense Jacobian (by rows) from the sparse one.</summary>
    public void Densify(double[] jacobian, double[] dense)
    {
        int n = VariableCount;
        Array.Clear(dense);
        for (int i = 0; i < Rows.Length; i++)
        {
            var vars = Pattern.RowVariables[i];
            int s = JacobianStart[i];
            for (int k = 0; k < vars.Length; k++)
                dense[i * n + vars[k]] = jacobian[s + k];
        }
    }

    /// <summary>
    /// Assembles K = [H Jᵀ; J −g·I] into <paramref name="ldl"/>: H's diagonal <paramref name="hDiagonal"/> (by variable),
    /// plus, if <paramref name="multipliers"/> isn't null, Σ λᵢ·∇²rᵢ at <paramref name="x"/>, rows in order.
    /// </summary>
    public void Assemble(SparseLdl ldl, double[] jacobian, double[] hDiagonal, double g, double[]? multipliers, double[] x)
    {
        ldl.Clear();
        var p = Pattern;
        int n = VariableCount;
        var diagonal = ldl.Diagonal;
        var values = ldl.Values;
        for (int j = 0; j < n; j++)
            diagonal[j] = hDiagonal[j];
        for (int i = 0; i < Rows.Length; i++)
        {
            diagonal[n + i] = -g;
            var slots = p.JacobianSlots[i];
            int s = JacobianStart[i];
            for (int k = 0; k < slots.Length; k++)
                values[slots[k]] = jacobian[s + k];
        }

        if (multipliers is null)
            return;
        for (int i = 0; i < Rows.Length; i++)
        {
            if (multipliers[i] == 0)
                continue;
            var sink = new HessianSink(p.RowVariables[i], p.HessianSlots[i], diagonal, values);
            Equations.AddHessian(Rows[i], multipliers[i], x, ref sink);
        }
    }

    /// <summary>J·δ + r, each row's sum over its variables in order, then r.</summary>
    public void LinearResiduals(double[] jacobian, double[] r, double[] delta, double[] into)
    {
        for (int i = 0; i < Rows.Length; i++)
        {
            double ri = r[i];
            var vars = Pattern.RowVariables[i];
            int s = JacobianStart[i];
            for (int k = 0; k < vars.Length; k++)
                ri += jacobian[s + k] * delta[vars[k]];
            into[i] = ri;
        }
    }

    /// <summary>Jᵀ·y into <paramref name="into"/> (zeroed first), rows in order.</summary>
    public void TransposeTimes(double[] jacobian, double[] y, double[] into)
    {
        Array.Clear(into);
        for (int i = 0; i < Rows.Length; i++)
        {
            double yi = y[i];
            var vars = Pattern.RowVariables[i];
            int s = JacobianStart[i];
            for (int k = 0; k < vars.Length; k++)
                into[vars[k]] += jacobian[s + k] * yi;
        }
    }

    private readonly struct HessianSink(int[] vars, int[] slots, double[] diagonal, double[] values) : IHessianSink
    {
        public void Add(int a, int b, double value)
        {
            if (a == b)
            {
                diagonal[a] += value;
                return;
            }

            int ka = Array.IndexOf(vars, a), kb = Array.IndexOf(vars, b);
            int len = vars.Length;
            values[slots[ka * len - ka * (ka + 1) / 2 + (kb - ka - 1)]] += value;
        }
    }
}

/// <summary>
/// What a solve works out from a sketch's structure alone and may hand to the next solve of a sketch with the same
/// structure (unit 17C): the pattern of its systems, by the variables each row reads. A solve checks the rows read the
/// same variables before using it, and works it out afresh if not, so it never changes a result, only its cost.
/// </summary>
internal sealed class SolveStructure
{
    private KktPattern? _constraints;
    private KktPattern? _dragged;

    /// <summary>The pattern kept for a solve's constraints, or for a drag's (the constraints and the rows holding the dragged points).</summary>
    public KktPattern? Kept(bool dragged) => dragged ? Volatile.Read(ref _dragged) : Volatile.Read(ref _constraints);

    /// <summary>The pattern for <paramref name="rows"/>: the one kept, if they read the same variables, else a new one, kept.</summary>
    public KktPattern For(Row[] rows, int n, bool dragged)
    {
        var vars = SparseProblem.RowVariables(rows);
        var kept = dragged ? Volatile.Read(ref _dragged) : Volatile.Read(ref _constraints);
        if (kept is not null && kept.Matches(n, vars))
            return kept;
        var pattern = new KktPattern(n, vars);
        if (dragged)
            Volatile.Write(ref _dragged, pattern);
        else
            Volatile.Write(ref _constraints, pattern);
        return pattern;
    }
}
