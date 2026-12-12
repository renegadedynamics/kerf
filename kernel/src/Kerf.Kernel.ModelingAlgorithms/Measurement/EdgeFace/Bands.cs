// Kerf: the sets of curve parameters within a distance of a surface, an edge or a vertex, certified by subdivision
// (decisions 89602, 89603, 89605).
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf.Engine.Intersection.EdgeFace;

/// <summary>The work one intersection may do, counted over everything it does (decision 89605).</summary>
internal sealed class Work(long limit, int maxDepth)
{
    private int _glances;

    internal long Used { get; private set; }

    internal long Limit { get; } = limit;

    /// <summary>The piece parameter of the node at work, for steps counted inside a test.</summary>
    internal double At { get; set; }

    /// <summary>The deepest halving allowed: reaching it fails as unsettled, naming the depth (review 1's S2).</summary>
    internal int MaxDepth { get; } = maxDepth;

    /// <summary>Counts <paramref name="units"/> steps; past the limit, throws <see cref="WorkExhausted"/> naming where.</summary>
    internal void Spend(double where, int units = 1)
    {
        Used += units;
        if (Used > Limit)
        {
            throw new WorkExhausted(where, depth: false);
        }
    }

    /// <summary>Counts a step much cheaper than a halving (a box compared): one unit for every 64.</summary>
    internal void Glance(double where)
    {
        if (++_glances >= 64)
        {
            _glances = 0;
            Spend(where);
        }
    }

    /// <summary>Fails as unsettled where a halving would pass <see cref="MaxDepth"/>.</summary>
    internal void CheckDepth(int depth, double where)
    {
        if (depth >= MaxDepth)
        {
            throw new WorkExhausted(where, depth: true);
        }
    }
}

/// <summary>The work limit (or, with <see cref="Depth"/>, the depth limit) was reached at the piece parameter
/// <see cref="Where"/>.</summary>
internal sealed class WorkExhausted(double where, bool depth) : Exception("The intersection's work limit was reached.")
{
    internal double Where { get; } = where;

    internal bool Depth { get; } = depth;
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
/// A test's answer for a node: <see cref="Verdict.Out"/>, <see cref="Verdict.In"/>, or <see cref="Verdict.Split"/>, then
/// with the parts of the node's range (its own parameter, [0, 1]) already known to be in, and the windows still open, where
/// the test clipped them (null: halve).
/// </summary>
internal readonly record struct Decision(Verdict Verdict, List<(double A, double B)>? In = null, List<(double A, double B)>? Windows = null)
{
    internal static Decision Out { get; } = new(Verdict.Out);

    internal static Decision Inside { get; } = new(Verdict.In);

    internal static Decision Halve { get; } = new(Verdict.Split);
}

/// <summary>
/// A soft test of a distance band on a curve piece: <see cref="Verdict.Out"/> only where every point is beyond the lower
/// level, <see cref="Verdict.In"/> only where every point is within the upper, so between the two levels either may be
/// said and every leaf ends (decision 89603).
/// </summary>
internal abstract class BandTest<TState>
{
    internal abstract TState Root(Piece piece);

    internal abstract Piece PieceOf(TState state);

    internal abstract Decision Decide(TState state, int depth);

    /// <summary>The node on [a, b] of its own range.</summary>
    internal abstract TState Restrict(TState state, double a, double b);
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

    // The index of the last interval starting at or before g, or −1 (binary search: review 1's M5)
    private int LastStartingBy(double g)
    {
        int lo = 0, hi = _list.Count - 1, found = -1;
        while (lo <= hi)
        {
            int mid = (lo + hi) >> 1;
            if (_list[mid].A <= g)
            {
                found = mid;
                lo = mid + 1;
            }
            else
            {
                hi = mid - 1;
            }
        }

        return found;
    }

    internal bool Contains(double g)
    {
        int i = LastStartingBy(g);
        return i >= 0 && g <= _list[i].B;
    }

    /// <summary>Whether some interval meets [a, b].</summary>
    internal bool Overlaps(double a, double b)
    {
        int i = LastStartingBy(b);
        return i >= 0 && _list[i].B >= a;
    }

    /// <summary>The intervals in any order (each a &lt;= b), sorted and joined.</summary>
    internal static Intervals Of(List<(double A, double B)> parts)
    {
        parts.Sort(static (x, y) => x.A.CompareTo(y.A));
        var result = new Intervals();
        foreach (var (a, b) in parts)
        {
            result.Append(a, b);
        }

        return result;
    }

    internal static Intervals Union(IEnumerable<Intervals> sets) => Of(sets.SelectMany(s => s._list).ToList());

    /// <summary>This less <paramref name="other"/>: the pieces of each interval outside every interval of the other (one
    /// pass over both).</summary>
    internal Intervals Minus(Intervals other)
    {
        var result = new Intervals();
        int j = 0;
        foreach (var (a0, b0) in _list)
        {
            double a = a0;
            while (j < other._list.Count && other._list[j].B < a)
            {
                j++;
            }

            for (int k = j; k < other._list.Count && other._list[k].A <= b0; k++)
            {
                var (c, d) = other._list[k];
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

    /// <summary>The parts common to both.</summary>
    internal Intervals Intersect(Intervals other)
    {
        var result = new Intervals();
        int i = 0, j = 0;
        while (i < _list.Count && j < other._list.Count)
        {
            double a = Math.Max(_list[i].A, other._list[j].A), b = Math.Min(_list[i].B, other._list[j].B);
            if (a <= b)
            {
                result.Append(a, b);
            }

            if (_list[i].B < other._list[j].B)
            {
                i++;
            }
            else
            {
                j++;
            }
        }

        return result;
    }
}

/// <summary>Runs a band test over every piece.</summary>
internal static class BandDriver
{
    /// <summary>
    /// The set where the test holds, over every piece; nodes whose box lies outside <paramref name="reach"/> (a box outside
    /// which the test can hold nowhere, when given) are out at the cost of a glance (review 1's cost item 1).
    /// </summary>
    internal static Intervals Run<TState>(BandTest<TState> test, IReadOnlyList<Piece> pieces, Work work, (Vec Min, Vec Max)? reach = null)
    {
        var found = new List<(double A, double B)>();
        var stack = new Stack<(double S0, double S1, int Depth, TState State)>();
        for (int i = 0; i < pieces.Count; i++)
        {
            if (reach is { } box && Apart(pieces[i], box))
            {
                work.Glance(i);
                continue;
            }

            stack.Push((0, 1, 0, test.Root(pieces[i])));
            while (stack.Count > 0)
            {
                var (s0, s1, depth, state) = stack.Pop();
                if (depth > 0 && reach is { } r && Apart(test.PieceOf(state), r))
                {
                    work.Glance(i + s0);
                    continue;
                }

                work.Spend(i + s0);
                work.At = i + s0;
                Decision decision = test.Decide(state, depth);
                switch (decision.Verdict)
                {
                    case Verdict.Out:
                        continue;
                    case Verdict.In:
                        found.Add((i + s0, i + s1));
                        continue;
                }

                work.CheckDepth(depth, i + s0);
                double span = s1 - s0;
                if (decision.Windows is { } windows && windows.Sum(w => w.B - w.A) <= 0.5)
                {
                    // The same sums as the windows' own ends below, so a part and the window beside it meet exactly
                    foreach (var (a, b) in decision.In!)
                    {
                        found.Add((i + (s0 + (a * span)), i + (s0 + (b * span))));
                    }

                    // A window is a node of its own, at most half the size: one level deeper
                    for (int k = windows.Count - 1; k >= 0; k--)
                    {
                        var (a, b) = windows[k];
                        stack.Push((s0 + (a * span), s0 + (b * span), depth + 1, test.Restrict(state, a, b)));
                    }

                    continue;
                }

                double middle = (s0 + s1) / 2;
                stack.Push((middle, s1, depth + 1, test.Restrict(state, 0.5, 1)));
                stack.Push((s0, middle, depth + 1, test.Restrict(state, 0, 0.5)));
            }
        }

        return Intervals.Of(found);
    }

    // Whether the piece's pole box (which holds it) lies wholly outside the box
    internal static bool Apart(Piece piece, (Vec Min, Vec Max) box)
    {
        var (min, max) = piece.Box();
        return max.X < box.Min.X || min.X > box.Max.X || max.Y < box.Min.Y || min.Y > box.Max.Y || max.Z < box.Min.Z || min.Z > box.Max.Z;
    }

    /// <summary>The depth limit for pieces of the given size at the given tolerance: a level a halving or clip (each at
    /// least halves), down to a thousandth of the tolerance and some to spare; never below 80 (review 1's S2: scaled with
    /// the coordinates' size over the tolerance). A guard only: the rounding of a piece doesn't grow with its depth.</summary>
    internal static int MaxDepthFor(double scale, double tolerance)
    {
        double levels = Math.Log2(Math.Max(1, scale / (1e-3 * tolerance)));
        return (int)Math.Clamp(Math.Ceiling(levels) + 24, 80, 300);
    }
}

/// <summary>Small sorted lists of disjoint sub-ranges of [0, 1], for clipping.</summary>
internal static class Ranges
{
    internal static List<(double A, double B)> Whole() => [(0, 1)];

    internal static List<(double A, double B)> Of((double Lo, double Hi) range) => range.Lo <= range.Hi ? [range] : [];

    internal static List<(double A, double B)> Intersect(List<(double A, double B)> x, List<(double A, double B)> y)
    {
        var result = new List<(double A, double B)>();
        int i = 0, j = 0;
        while (i < x.Count && j < y.Count)
        {
            double a = Math.Max(x[i].A, y[j].A), b = Math.Min(x[i].B, y[j].B);
            if (a <= b)
            {
                result.Add((a, b));
            }

            if (x[i].B < y[j].B)
            {
                i++;
            }
            else
            {
                j++;
            }
        }

        return result;
    }

    internal static List<(double A, double B)> Union(List<(double A, double B)> x, List<(double A, double B)> y)
    {
        var all = new List<(double A, double B)>(x.Count + y.Count);
        all.AddRange(x);
        all.AddRange(y);
        all.Sort(static (p, q) => p.A.CompareTo(q.A));
        var result = new List<(double A, double B)>();
        foreach (var (a, b) in all)
        {
            if (result.Count > 0 && a <= result[^1].B)
            {
                result[^1] = (result[^1].A, Math.Max(result[^1].B, b));
            }
            else
            {
                result.Add((a, b));
            }
        }

        return result;
    }

    /// <summary>x less y.</summary>
    internal static List<(double A, double B)> Minus(List<(double A, double B)> x, List<(double A, double B)> y)
    {
        var result = new List<(double A, double B)>();
        foreach (var (a0, b0) in x)
        {
            double a = a0;
            foreach (var (c, d) in y)
            {
                if (d < a || c > b0)
                {
                    continue;
                }

                if (c > a)
                {
                    result.Add((a, c));
                }

                a = Math.Max(a, d);
            }

            if (a < b0)
            {
                result.Add((a, b0));
            }
        }

        return result;
    }
}

/// <summary>
/// A three-valued formula over sign conditions "p ≥ 0" on a node's polynomials, which are made only when a formula asks
/// for them (review 1's cost item 3): +1 certainly true over the whole piece, −1 certainly false, 0 not known. Each also
/// gives the ranges of the piece where it may be true, and where it may be false, for clipping.
/// </summary>
internal abstract record Formula
{
    internal abstract int Value(Node node);

    internal abstract List<(double A, double B)> MayBeTrue(Node node);

    internal abstract List<(double A, double B)> MayBeFalse(Node node);

    internal static Formula True { get; } = new All([]);

    internal sealed record Atom(int Index) : Formula
    {
        internal override int Value(Node node) => node.Atom(Index).Sign();

        internal override List<(double A, double B)> MayBeTrue(Node node) => Ranges.Of(node.Atom(Index).MayReach(1));

        internal override List<(double A, double B)> MayBeFalse(Node node) => Ranges.Of(node.Atom(Index).MayReach(-1));
    }

    internal sealed record All(Formula[] Terms) : Formula
    {
        internal override int Value(Node node)
        {
            int result = 1;
            foreach (Formula t in Terms)
            {
                int v = t.Value(node);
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

        internal override List<(double A, double B)> MayBeTrue(Node node)
        {
            List<(double A, double B)> result = Ranges.Whole();
            foreach (Formula t in Terms)
            {
                result = Ranges.Intersect(result, t.MayBeTrue(node));
                if (result.Count == 0)
                {
                    break;
                }
            }

            return result;
        }

        internal override List<(double A, double B)> MayBeFalse(Node node)
        {
            var result = new List<(double A, double B)>();
            foreach (Formula t in Terms)
            {
                result = Ranges.Union(result, t.MayBeFalse(node));
            }

            return result;
        }
    }

    internal sealed record Any(Formula[] Terms) : Formula
    {
        internal override int Value(Node node)
        {
            int result = -1;
            foreach (Formula t in Terms)
            {
                int v = t.Value(node);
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

        internal override List<(double A, double B)> MayBeTrue(Node node)
        {
            var result = new List<(double A, double B)>();
            foreach (Formula t in Terms)
            {
                result = Ranges.Union(result, t.MayBeTrue(node));
            }

            return result;
        }

        internal override List<(double A, double B)> MayBeFalse(Node node)
        {
            List<(double A, double B)> result = Ranges.Whole();
            foreach (Formula t in Terms)
            {
                result = Ranges.Intersect(result, t.MayBeFalse(node));
                if (result.Count == 0)
                {
                    break;
                }
            }

            return result;
        }
    }
}

/// <summary>A piece under a polynomial band's test: its levels (the band's, moved by the piece's blur) and the polynomials
/// made for it so far.</summary>
internal sealed class Node
{
    private readonly PolynomialBand _band;
    private readonly Bernstein?[] _atoms;

    internal Node(PolynomialBand band, Piece piece, double lower, double upper)
    {
        _band = band;
        Piece = piece;
        Lower = lower;
        Upper = upper;
        _atoms = new Bernstein?[band.AtomCount];
    }

    internal Piece Piece { get; }

    /// <summary>The level beyond which the node may be said to be out.</summary>
    internal double Lower { get; }

    /// <summary>The level within which it may be said to be in.</summary>
    internal double Upper { get; }

    /// <summary>The band's own working polynomials, made once for the node.</summary>
    internal object? Parts { get; set; }

    internal Bernstein Atom(int index) => _atoms[index] ??= _band.MakeAtom(index, this);
}

/// <summary>
/// A band given by sign conditions on polynomials of the piece's homogeneous coordinates: an elementary surface, a line
/// segment's or a circular arc's tube, a vertex's ball. The polynomials are made again from each piece's own poles, not
/// halved themselves: a tube a millionth across, met by a piece whose poles lie millimetres off, can only be told from small
/// coordinates (decision 89602). A node that can't be decided is clipped to the windows where its formulas may still
/// change (Bézier clipping on the formulas' polynomials), or halved where that gains little.
/// </summary>
internal abstract class PolynomialBand : BandTest<Node>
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

    /// <summary>How many polynomials the formulas name.</summary>
    internal abstract int AtomCount { get; }

    /// <summary>"Beyond the lower level is possible": its −1 is out.</summary>
    protected abstract Formula LowerFormula { get; }

    /// <summary>"Within the upper level": its +1 is in.</summary>
    protected abstract Formula UpperFormula { get; }

    /// <summary>The polynomial numbered <paramref name="index"/> for the node, at its levels.</summary>
    internal abstract Bernstein MakeAtom(int index, Node node);

    /// <summary>The exact distance of a point from the band's object.</summary>
    internal abstract double Distance(Vec p);

    internal override Node Root(Piece piece) => new(this, piece, Lower + piece.Blur, Upper - piece.Blur);

    internal override Piece PieceOf(Node state) => state.Piece;

    internal override Node Restrict(Node state, double a, double b) => new(this, state.Piece.Restricted(a, b), state.Lower, state.Upper);

    internal override Decision Decide(Node node, int depth)
    {
        if (LowerFormula.Value(node) < 0)
        {
            return Decision.Out;
        }

        if (UpperFormula.Value(node) > 0)
        {
            return Decision.Inside;
        }

        // Out outside where the lower formula may hold; in outside where the upper may fail
        var mayHold = LowerFormula.MayBeTrue(node);
        var mayFail = UpperFormula.MayBeFalse(node);
        var windows = Ranges.Intersect(mayHold, mayFail);
        return new Decision(Verdict.Split, Ranges.Minus(mayHold, mayFail), windows);
    }

    // Helpers for the polynomials

    protected static Bernstein Square(Bernstein p) => Bernstein.Multiply(p, p);

    protected static Bernstein Times(Bernstein p, Bernstein q) => Bernstein.Multiply(p, q);

    protected static Bernstein Yes { get; } = Bernstein.Constant(1, 0);

    protected static Bernstein No { get; } = Bernstein.Constant(-1, 0);

    /// <summary>a·p + b·q, raising the lower degree to the higher first.</summary>
    protected static Bernstein Lin(double a, Bernstein p, double b, Bernstein q)
    {
        int n = Math.Max(p.Degree, q.Degree);
        return Bernstein.Combine(a, p.Elevated(n), b, q.Elevated(n));
    }
}
