// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf.Engine.Geometry.Bounds;

/// <summary>The sides of a box to open (<see cref="Box.Open"/>, <see cref="Box2d.Open"/>); a 2D box reads x and y alone.</summary>
[Flags]
internal enum BoxSides
{
    None = 0,
    XMin = 1,
    XMax = 2,
    YMin = 4,
    YMax = 8,
    ZMin = 16,
    ZMax = 32,
    /// <summary>Every side: the whole space (the whole plane, for a 2D box).</summary>
    Whole = XMin | XMax | YMin | YMax | ZMin | ZMax,
}

/// <summary>
/// Why a box is opened, which <see cref="Box.Open"/> and <see cref="Box2d.Open"/> take, the one way a box is opened (decision
/// 12701). A box that is the whole space, or open on a side, was silent where it fell back from a finite bound it couldn't
/// prove (twice: decisions 12501 and 12701), so each opening says which it is, and a fallback is reported as it is made:
/// <c>measurement.box-fallback</c> to every scope open (<see cref="BoxFallbacks"/>). A source test holds every opening to
/// this path, and the files that may open a box for any reason but a fallback to a list.
/// </summary>
internal readonly struct BoxOpening
{
    private BoxOpening(Kind kind, string? why)
    {
        Of = kind;
        Why = why;
    }

    /// <summary>What kind of opening this is.</summary>
    public Kind Of { get; }

    /// <summary>For a fallback, why the bound couldn't be had, in a few words; null otherwise.</summary>
    public string? Why { get; }

    /// <summary>
    /// What is bounded reaches infinity that way (a line, a plane, a parabola, a range of a surface that is infinite): the
    /// box is exact, not coarser than asked, and isn't reported.
    /// </summary>
    public static BoxOpening Unbounded { get; } = new(Kind.Unbounded, null);

    /// <summary>
    /// A box standing for a region that is everything, not a shape's box: the booleans' box of a hole or an inverted solid,
    /// and a box an intersection line doesn't keep. Not reported, as it bounds no shape.
    /// </summary>
    public static BoxOpening Everything { get; } = new(Kind.Everything, null);

    /// <summary>
    /// A finite thing whose finite bound couldn't be had (a continuation past a zero of its weight, a range not proved, a
    /// surface that can't be evaluated): the box is coarser than asked, and is reported as <c>measurement.box-fallback</c>.
    /// </summary>
    public static BoxOpening Fallback(string why) => new(Kind.Fallback, why);

    /// <summary>
    /// A face whose box couldn't be had at all (its surface can't be evaluated where its box reads it): its box is the whole
    /// space, and its shape's box leaves it out rather than be the whole space, so may not hold it; reported so, as
    /// <c>measurement.box-fallback</c>.
    /// </summary>
    public static BoxOpening LeftOut(string why) => new(Kind.LeftOut, why);

    /// <summary>Reports a fallback to the scopes open; nothing for the others.</summary>
    internal void Report()
    {
        if (Of is Kind.Fallback or Kind.LeftOut)
        {
            BoxFallbacks.Report(Why ?? "", leftOut: Of == Kind.LeftOut);
        }
    }

    /// <summary>The kinds of opening.</summary>
    public enum Kind
    {
        Unbounded,
        Everything,
        Fallback,
        LeftOut,
    }
}
