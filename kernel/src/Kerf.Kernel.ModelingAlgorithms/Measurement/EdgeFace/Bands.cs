// Kerf: the sets of curve parameters within a distance of a surface, an edge or a vertex, certified by subdivision
// (decisions 89602, 89603).
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf.Engine.Intersection.EdgeFace;

/// <summary>The work one intersection may do, counted over everything it does (decision 89605).</summary>
internal sealed class Work(int limit)
{
    internal int Used { get; private set; }

    internal int Limit { get; } = limit;

    /// <summary>Counts one step; past the limit, throws <see cref="WorkExhausted"/> naming where.</summary>
    internal void Spend(double where)
    {
        if (++Used > Limit)
        {
            throw new WorkExhausted(where);
        }
    }
}

/// <summary>The work limit was reached at the piece parameter <see cref="Where"/>.</summary>
internal sealed class WorkExhausted(double where) : Exception("The intersection's work limit was reached.")
{
    internal double Where { get; } = where;
}

/// <summary>What a band's test says of a piece of curve: certainly beyond the lower level, certainly within the upper, or
/// not known yet.</summary>
internal enum Verdict
{
    Out,
    In,
    Split,
}

/// <summary>
/// A soft test of a distance band on a curve piece: <see cref="Verdict.Out"/> only where every point is beyond the lower
/// level, <see cref="Verdict.In"/> only where every point is within the upper, so between the two levels either may be
/// said and every leaf ends (decision 89603).
/// </summary>
internal abstract class BandTest<TState>
{
    internal abstract TState Root(Piece piece);

    internal abstract Verdict Decide(TState state, int depth);

    internal abstract (TState Left, TState Right) Split(TState state);
}

/// <summary>Sorted, disjoint closed intervals of the piece parameter g = piece index + s.</summary>
internal sealed class Intervals
{
    private readonly List<(double A, double B)> _list = [];

    internal IReadOnlyList<(double A, double B)> List => _list;

    internal int Count => _list.Count;

    /// <summary>Adds an interval that starts at or after every one before it, joining it to the last where they touch.</summary>
    internal void Append(double a, double b)
    {
        if (_list.Count > 0 && a <= _list[^1].B)
        {
            _list[^1] = (_list[^1].A, Math.Max(_list[^1].B, b));
        }
        else
        {
            _list.Add((a, b));
        }
    }

    internal bool Contains(double g)
    {
        foreach (var (a, b) in _list)
        {
            if (g >= a && g <= b)
            {
                return true;
            }
        }

        return false;
    }

    internal static Intervals Union(IEnumerable<Intervals> sets)
    {
        var all = sets.SelectMany(s => s._list).OrderBy(x => x.A).ToList();
        var result = new Intervals();
        foreach (var (a, b) in all)
        {
            result.Append(a, b);
        }

        return result;
    }

    /// <summary>This less <paramref name="other"/>: the pieces of each interval outside every interval of the other.</summary>
    internal Intervals Minus(Intervals other)
    {
        var result = new Intervals();
        foreach (var (a0, b0) in _list)
        {
            double a = a0;
            foreach (var (c, d) in other._list)
            {
                if (d < a || c > b0)
                {
                    continue;
                }

                if (c > a)
                {
                    result.Append(a, c);
                }

                a = Math.Max(a, d);
            }

            if (a < b0)
            {
                result.Append(a, b0);
            }
        }

        return result;
    }
}

/// <summary>Runs a band test over every piece, in order.</summary>
internal static class BandDriver
{
    /// <summary>The deepest halving: a piece 2^-60 of a span long. Reaching it fails as unsettled, as the work limit does.</summary>
    internal const int MaxDepth = 60;

    internal static Intervals Run<TState>(BandTest<TState> test, IReadOnlyList<Piece> pieces, Work work)
    {
        var result = new Intervals();
        var stack = new Stack<(double S0, double S1, int Depth, TState State)>();
        for (int i = 0; i < pieces.Count; i++)
        {
            stack.Push((0, 1, 0, test.Root(pieces[i])));
            while (stack.Count > 0)
            {
                var (s0, s1, depth, state) = stack.Pop();
                work.Spend(i + s0);
                switch (test.Decide(state, depth))
                {
                    case Verdict.Out:
                        continue;
                    case Verdict.In:
                        result.Append(i + s0, i + s1);
                        continue;
                }

                if (depth >= MaxDepth)
                {
                    throw new WorkExhausted(i + s0);
                }

                var (left, right) = test.Split(state);
                double middle = (s0 + s1) / 2;
                stack.Push((middle, s1, depth + 1, right));
                stack.Push((s0, middle, depth + 1, left));
            }
        }

        return result;
    }
}

/// <summary>
/// A three-valued formula over sign conditions "p ≥ 0" on polynomials: +1 certainly true over the whole piece, −1 certainly
/// false, 0 not known.
/// </summary>
internal abstract record Formula
{
    internal abstract int Value(Bernstein[] atoms, int depth);

    internal sealed record Atom(int Index) : Formula
    {
        internal override int Value(Bernstein[] atoms, int depth) => atoms[Index].Sign(depth);
    }

    internal sealed record All(Formula[] Terms) : Formula
    {
        internal override int Value(Bernstein[] atoms, int depth)
        {
            int result = 1;
            foreach (Formula t in Terms)
            {
                int v = t.Value(atoms, depth);
                if (v < 0)
                {
                    return -1;
                }

                if (v == 0)
                {
                    result = 0;
                }
            }

            return result;
        }
    }

    internal sealed record Any(Formula[] Terms) : Formula
    {
        internal override int Value(Bernstein[] atoms, int depth)
        {
            int result = -1;
            foreach (Formula t in Terms)
            {
                int v = t.Value(atoms, depth);
                if (v > 0)
                {
                    return 1;
                }

                if (v == 0)
                {
                    result = 0;
                }
            }

            return result;
        }
    }
}

/// <summary>
/// A band given by sign conditions on polynomials of the piece's homogeneous coordinates: an elementary surface, a line
/// segment's or a circular arc's tube, a vertex's ball. The polynomials are made again from each halved piece's own poles,
/// not halved themselves: a tube a millionth across, met by a piece whose poles lie millimetres off, can only be told
/// from small coordinates (decision 89602).
/// </summary>
internal abstract class PolynomialBand : BandTest<Piece>
{
    protected PolynomialBand(double lower, double upper)
    {
        Lower = lower;
        Upper = upper;
    }

    /// <summary>The level below which no point is missed.</summary>
    internal double Lower { get; }

    /// <summary>The level no included point exceeds.</summary>
    internal double Upper { get; }

    /// <summary>The atoms of one piece, for both levels, and the two formulas over them (the same for every piece).</summary>
    protected abstract (Bernstein[] Atoms, Formula Lower, Formula Upper) Build(Piece piece);

    /// <summary>The exact distance of a point from the band's object.</summary>
    internal abstract double Distance(Vec p);

    internal override Piece Root(Piece piece) => piece;

    internal override Verdict Decide(Piece piece, int depth)
    {
        var (atoms, lower, upper) = Build(piece);
        if (lower.Value(atoms, depth) < 0)
        {
            return Verdict.Out;
        }

        return upper.Value(atoms, depth) > 0 ? Verdict.In : Verdict.Split;
    }

    internal override (Piece Left, Piece Right) Split(Piece piece) => (piece.Restricted(0, 0.5), piece.Restricted(0.5, 1));

    // Helpers for the polynomials

    protected static Bernstein Square(Bernstein p) => Bernstein.Multiply(p, p);

    protected static Bernstein Times(Bernstein p, Bernstein q) => Bernstein.Multiply(p, q);

    /// <summary>a·p + b·q, raising the lower degree to the higher first.</summary>
    protected static Bernstein Lin(double a, Bernstein p, double b, Bernstein q)
    {
        int n = Math.Max(p.Degree, q.Degree);
        return Bernstein.Combine(a, p.Elevated(n), b, q.Elevated(n));
    }
}
