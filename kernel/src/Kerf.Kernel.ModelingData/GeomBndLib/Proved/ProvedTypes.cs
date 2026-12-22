// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf.Engine.Geometry.Bounds.Computation;

/// <summary>What a region of parameters says of a rectangle of them (K-40b, docs/optimal-box-design.md).</summary>
internal enum RegionAnswer
{
    /// <summary>The whole rectangle is proved inside the region.</summary>
    In,

    /// <summary>The whole rectangle is proved outside the region.</summary>
    Out,

    /// <summary>Not proved either way: the rectangle is kept, never dropped.</summary>
    Undecided,
}

/// <summary>
/// A region of a surface's parameters, as the proved bounds ask it: of a rectangle [u0, u1] × [v0, v1] (a segment or a
/// point where a side is of no width), whether it lies wholly in, wholly out, or neither. An answer of in or out must be
/// proved; anything else is undecided, which only costs refinement. A face's trim is one (K-40b's PR 2).
/// </summary>
/// <remarks>
/// Its boundary is part of it, explicitly: a coordinate's extreme over the region may lie on its boundary, where no
/// derivative vanishes, so the search may drop a piece for its derivatives only where every point of the boundary lies in an
/// item it bounds. The whole range asked for says so by <see cref="IsWhole"/> (the search bounds the range's sides itself);
/// any other region by giving its <see cref="Boundary"/>, which asserts that coverage. A region with neither has pieces
/// across its boundary refined by their hulls alone, never dropped for their derivatives.
/// </remarks>
internal interface IUvRegion
{
    /// <summary>In, out or undecided for the rectangle.</summary>
    RegionAnswer Classify(double u0, double u1, double v0, double v1);

    /// <summary>Whether the region is the whole range asked for, whose sides the search bounds itself.</summary>
    bool IsWhole => false;

    /// <summary>The region's boundary as items the search bounds (a face's edges), or null where it isn't given.</summary>
    RegionBoundary? Boundary => null;
}

/// <summary>
/// A region's boundary, as items for the search (curves on the surface, a face's edges) and their ends as evaluated points.
/// Making one asserts that every point of the region's boundary lies in one of the items: the search then drops pieces for
/// their derivatives. An empty list asserts nothing, and is refused.
/// </summary>
internal sealed class RegionBoundary
{
    /// <exception cref="KernelArgumentException">No items.</exception>
    public RegionBoundary(IReadOnlyList<SearchItem> items, IReadOnlyList<double[]> points)
    {
        if (items is null || items.Count == 0)
        {
            throw Kerf.Engine.Foundation.KernelFaults.Marked(new KernelArgumentException("A region's boundary needs the items that cover it.", nameof(items)));
        }
        Items = items;
        Points = points ?? [];
    }

    /// <summary>The items covering the boundary.</summary>
    public IReadOnlyList<SearchItem> Items { get; }

    /// <summary>Their ends, each its coordinates, then its u and v.</summary>
    public IReadOnlyList<double[]> Points { get; }
}

/// <summary>The whole of the parameters asked for: every rectangle is in.</summary>
internal sealed class WholeRegion : IUvRegion
{
    /// <summary>The one instance.</summary>
    public static readonly WholeRegion Instance = new();

    private WholeRegion()
    {
    }

    /// <inheritdoc/>
    public RegionAnswer Classify(double u0, double u1, double v0, double v1) => RegionAnswer.In;

    /// <inheritdoc/>
    public bool IsWhole => true;
}

/// <summary>
/// How far the proved bounds may go: the most pieces made for one search, the narrowest a piece may be halved to (in units
/// in the last place of its parameters' size), and the gap ε within which a side counts as tight.
/// </summary>
/// <param name="MaxPieces">The most pieces one search makes, over all its sides.</param>
/// <param name="FloorUlps">A piece narrower than this many units in the last place of its parameters isn't halved that way.</param>
/// <param name="Epsilon">A side is tight when its upper bound is within this of a real point.</param>
/// <param name="Drops">False turns every drop off (for its derivatives, the region's out, an offset's): refinement by the
/// hulls alone. For tests, whose drops-off inner bounds a drops-on box must hold, so a dropped sliver would show.</param>
internal sealed record ProvedBudget(int MaxPieces = 4096, double FloorUlps = 64, double Epsilon = 1e-7, bool Drops = true)
{
    /// <summary>The design note's figures: 4,096 pieces, a floor of 64 ulp, ε = Confusion.</summary>
    public static readonly ProvedBudget Default = new();
}

/// <summary>
/// A proved box, side by side: <see cref="Outer"/> encloses what was bounded (up to the rounding allowance it is grown by),
/// <see cref="Inner"/> is reached by points of it, and a side is <see cref="Tight"/> when the two are within ε. Sides are
/// ordered as a Box gives them: the minima of each coordinate, then the maxima.
/// </summary>
internal sealed class ProvedBox
{
    internal ProvedBox(int dimension, double[] outer, double[] inner, bool[] tight, int pieces, bool exhausted, double allowance,
                       long peakBytes)
    {
        PeakBytes = peakBytes;
        Dimension = dimension;
        Outer = outer;
        Inner = inner;
        Tight = tight;
        Pieces = pieces;
        Exhausted = exhausted;
        Allowance = allowance;
    }

    /// <summary>2 or 3.</summary>
    public int Dimension { get; }

    /// <summary>The enclosing bounds: minima, then maxima, grown by <see cref="Allowance"/>.</summary>
    public double[] Outer { get; }

    /// <summary>Bounds reached by evaluated points: minima, then maxima. Infinite on a side where none was proved in the region.</summary>
    public double[] Inner { get; }

    /// <summary>The parameters (u, v; v is 0 on a curve) of the point reaching each side's <see cref="Inner"/>, NaN where none or not known.</summary>
    public double[][] InnerAt { get; init; } = [];

    /// <summary>Whether each side's outer bound, before the allowance, is within ε of its inner one.</summary>
    public bool[] Tight { get; }

    /// <summary>How many pieces the search made.</summary>
    public int Pieces { get; }

    /// <summary>The most bytes the search's pieces held at once in their coefficient arrays (an account, not the collector's).</summary>
    public long PeakBytes { get; }

    /// <summary>Whether some side ended with the budget run out (and so isn't tight).</summary>
    public bool Exhausted { get; }

    /// <summary>The rounding allowance each side of <see cref="Outer"/> was grown by.</summary>
    public double Allowance { get; }

    /// <summary>Whether every side is tight.</summary>
    public bool IsTight => Array.TrueForAll(Tight, t => t);

    /// <summary>The gap between outer and inner on a side (positive or zero).</summary>
    public double Gap(int side) => side < Dimension ? Inner[side] - Outer[side] : Outer[side] - Inner[side];
}
