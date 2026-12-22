// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Collections.Immutable;
using System.Globalization;
using Kerf.Engine.Construction.Laws;
using Kerf.Engine;

namespace Kerf.Fillets;

/// <summary>What a <see cref="RadiusLaw"/> is.</summary>
public enum RadiusLawKind
{
    /// <summary>The radius is a spline of the position along the chain (<see cref="RadiusLaw.Linear"/>,
    /// <see cref="RadiusLaw.Spline"/>).</summary>
    Spline,

    /// <summary>One radius, made smaller only where the round wouldn't fit on its faces (<see cref="RadiusLaw.TaperToFit"/>).</summary>
    TaperToFit,

    /// <summary>The round is one width across, from contact to contact (<see cref="RadiusLaw.ChordWidth"/>).</summary>
    ChordWidth,
}

/// <summary>
/// How a fillet's radius runs along a chain of edges (<see cref="EdgeFillet.Along"/>): a spline of the position along the
/// chain, one radius tapered where it wouldn't fit, or the radius that keeps the round one width across.
/// </summary>
/// <remarks>
/// <para>The position runs from 0 to 1 by length along the whole tangent chain the edge belongs to, in the direction of
/// the edge given: 0 is the chain's end behind the edge's start, 1 the end ahead of its end. On a closed chain 0 and 1
/// are both the start of the edge given. The round is the surface a ball of that radius sweeps as it rolls along the
/// chain touching both faces, which between two planes and under <see cref="Linear"/> is a cone.</para>
/// <para>A radius may be zero at either end of the chain, where the round closes to the corner, and nowhere between.</para>
/// </remarks>
public sealed class RadiusLaw : IEquatable<RadiusLaw>
{
    /// <summary>The greatest degree a spline law takes.</summary>
    public const int MaximumDegree = 9;

    /// <summary>The most control radii a spline law takes.</summary>
    public const int MaximumRadii = 1000;

    private RadiusLaw(RadiusLawKind kind, int degree, ImmutableArray<double> knots, ImmutableArray<double> radii, double size)
    {
        Kind = kind;
        Degree = degree;
        Knots = knots;
        Radii = radii;
        Size = size;
    }

    /// <summary>What the law is.</summary>
    public RadiusLawKind Kind { get; }

    /// <summary>A spline law's degree; 0 for the others.</summary>
    public int Degree { get; }

    /// <summary>A spline law's knots, each as often as its multiplicity, from 0 to 1; empty for the others.</summary>
    public ImmutableArray<double> Knots { get; }

    /// <summary>A spline law's control radii; empty for the others.</summary>
    public ImmutableArray<double> Radii { get; }

    /// <summary>The law's size: the radius asked of <see cref="TaperToFit"/>, the width of <see cref="ChordWidth"/>, and
    /// a spline's greatest control radius, which no radius of it is above.</summary>
    public double Size { get; }

    /// <summary>The radius running straight from <paramref name="start"/> at position 0 to <paramref name="end"/> at 1.
    /// Either may be zero, where the round closes to the corner; not both.</summary>
    /// <exception cref="ArgumentOutOfRangeException">A radius that is negative or not finite, or both zero.</exception>
    public static RadiusLaw Linear(double start, double end) => Spline(1, [0, 0, 1, 1], [start, end]);

    /// <summary>The radius running from <paramref name="start"/> at position 0 to <paramref name="end"/> at 1 in an S-shaped
    /// curve, level at both ends and steepest in the middle (the cubic start + (end − start)·(3t² − 2t³)). Either may be zero; not both.</summary>
    /// <exception cref="ArgumentOutOfRangeException">A radius that is negative or not finite, or both zero.</exception>
    public static RadiusLaw Smooth(double start, double end) => Spline(3, [0, 0, 0, 0, 1, 1, 1, 1], [start, start, end, end]);

    /// <summary>
    /// The radius as a clamped B-spline of the position: <paramref name="degree"/> from 1 to <see cref="MaximumDegree"/>,
    /// <paramref name="knots"/> each as often as its multiplicity (the first and last <paramref name="degree"/> + 1 times,
    /// at 0 and 1, none between more than <paramref name="degree"/> times), and as many <paramref name="radii"/> as the
    /// knots less <paramref name="degree"/> + 1. The radius at 0 is the first of them and at 1 the last.
    /// </summary>
    /// <exception cref="ArgumentException">Knots that aren't a clamped vector from 0 to 1 for the radii, or a radius of zero
    /// anywhere but an end of the law (a control radius of zero that makes the law zero between its ends).</exception>
    /// <exception cref="ArgumentOutOfRangeException">A degree out of range, or a radius that is negative or not finite.</exception>
    public static RadiusLaw Spline(int degree, IEnumerable<double> knots, IEnumerable<double> radii)
    {
        KernelArgumentNullException.ThrowIfNull(knots);
        KernelArgumentNullException.ThrowIfNull(radii);
        if (degree < 1 || degree > MaximumDegree)
        {
            throw new KernelArgumentOutOfRangeException(nameof(degree), degree, $"A radius law's degree is from 1 to {MaximumDegree}.");
        }
        ImmutableArray<double> k = [.. knots], r = [.. radii];
        int n = r.Length;
        if (n < degree + 1 || n > MaximumRadii)
        {
            throw new KernelArgumentException($"A radius law of degree {degree} takes from {degree + 1} to {MaximumRadii} radii; there are {n}.", nameof(radii));
        }
        if (k.Length != n + degree + 1)
        {
            throw new KernelArgumentException($"A radius law of degree {degree} with {n} radii takes {n + degree + 1} knots; there are {k.Length}.", nameof(knots));
        }
        for (int i = 0; i < n; i++)
        {
            if (!double.IsFinite(r[i]) || r[i] < 0)
            {
                throw new KernelArgumentOutOfRangeException(nameof(radii), r[i], "A radius law's radii are finite and not negative.");
            }
        }
        for (int i = 0; i < k.Length; i++)
        {
            bool low = i <= degree, high = i >= n;
            if (!double.IsFinite(k[i]) || (low && k[i] != 0) || (high && k[i] != 1) || (i > 0 && k[i] < k[i - 1]))
            {
                throw new KernelArgumentException($"A radius law's knots rise from 0, {degree + 1} times, to 1, {degree + 1} times; knot {i} is {k[i].ToString("R", CultureInfo.InvariantCulture)}.", nameof(knots));
            }
            if (!low && !high && (k[i] <= 0 || k[i] >= 1))
            {
                throw new KernelArgumentException($"A radius law's knots between its ends are between 0 and 1; knot {i} is {k[i].ToString("R", CultureInfo.InvariantCulture)}.", nameof(knots));
            }
            if (!low && !high && i + degree < k.Length && k[i + degree] == k[i])
            {
                throw new KernelArgumentException($"A radius law's knot between its ends is repeated at most {degree} times, so the radius has no jump; {k[i].ToString("R", CultureInfo.InvariantCulture)} is repeated more.", nameof(knots));
            }
        }
        var law = new RadiusLaw(RadiusLawKind.Spline, degree, k, r, r.Max());
        if (law.Size <= 0)
        {
            throw new KernelArgumentOutOfRangeException(nameof(radii), 0.0, "A radius law's radii aren't all zero.");
        }
        if (law.ZeroInside() is { } at)
        {
            throw new KernelArgumentException($"A radius law is zero only at an end, where the round closes to the corner; this one is zero at position {at.ToString("G6", CultureInfo.InvariantCulture)}.", nameof(radii));
        }
        return law;
    }

    /// <summary>
    /// One radius, made smaller only where the round wouldn't fit on the faces beside its edges. Where
    /// <paramref name="radius"/> fits all along, the fillet is that of the radius alone; where it doesn't, the radius
    /// is made smaller, the result's warning <c>fillet.tapered-to-fit</c> saying where and to what.
    /// </summary>
    /// <remarks>The tapered radius is nowhere more than the room and nowhere less than nine tenths of the least room; it is
    /// not nine tenths of the room at each place. It is a cubic of eight even spans (more where eight don't keep it within
    /// the room) whose control radii are the lesser of <paramref name="radius"/> and nine tenths of the room at their
    /// places: smaller over more of the chain than where the radius doesn't fit, as far as a quarter of the chain either
    /// side, or further beside a feature narrower than a span.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">A radius that isn't positive and finite.</exception>
    public static RadiusLaw TaperToFit(double radius)
    {
        Positive(radius, nameof(radius));
        return new RadiusLaw(RadiusLawKind.TaperToFit, 0, [], [], radius);
    }

    /// <summary>
    /// The round sized by its width: <paramref name="width"/> across from one contact with a face to the other, all
    /// along. Between faces at one angle that is one radius (between faces at a right angle, the width over √2);
    /// where the angle changes along the edges the radius follows it.
    /// </summary>
    /// <exception cref="ArgumentOutOfRangeException">A width that isn't positive and finite.</exception>
    public static RadiusLaw ChordWidth(double width)
    {
        Positive(width, nameof(width));
        return new RadiusLaw(RadiusLawKind.ChordWidth, 0, [], [], width);
    }

    /// <summary>The same law read from the other end: its radius at a position is this one's at 1 less the position.</summary>
    public RadiusLaw Reversed()
    {
        if (Kind != RadiusLawKind.Spline)
        {
            return this;
        }
        return new RadiusLaw(Kind, Degree, [.. Knots.Reverse().Select(static u => 1 - u)], [.. Radii.Reverse()], Size);
    }

    /// <summary>The law with every radius of it, or its width, multiplied by <paramref name="by"/>.</summary>
    internal RadiusLaw Scaled(double by) => Kind switch
    {
        RadiusLawKind.ChordWidth => ChordWidth(Size * by),
        RadiusLawKind.TaperToFit => TaperToFit(Size * by),
        _ => Spline(Degree, Knots, Radii.Select(r => r * by)),
    };

    /// <summary>A spline law's radius at <paramref name="position"/>, from 0 to 1; null for a law that takes its radius
    /// from the part (<see cref="TaperToFit"/>, <see cref="ChordWidth"/>).</summary>
    /// <exception cref="ArgumentOutOfRangeException">A position outside 0 to 1.</exception>
    public double? RadiusAt(double position)
    {
        if (!(position >= 0 && position <= 1))
        {
            throw new KernelArgumentOutOfRangeException(nameof(position), position, "A position along a radius law is from 0 to 1.");
        }
        return Kind == RadiusLawKind.Spline ? Value(position) : null;
    }

    /// <inheritdoc/>
    public bool Equals(RadiusLaw? other) =>
        other is not null && Kind == other.Kind && Degree == other.Degree && Size.Equals(other.Size)
        && Knots.AsSpan().SequenceEqual(other.Knots.AsSpan()) && Radii.AsSpan().SequenceEqual(other.Radii.AsSpan());

    /// <inheritdoc/>
    public override bool Equals(object? obj) => Equals(obj as RadiusLaw);

    /// <inheritdoc/>
    public override int GetHashCode()
    {
        var hash = new HashCode();
        hash.Add(Kind);
        hash.Add(Degree);
        hash.Add(Size);
        foreach (double u in Knots)
        {
            hash.Add(u);
        }
        foreach (double r in Radii)
        {
            hash.Add(r);
        }
        return hash.ToHashCode();
    }

    /// <summary>The law in words, with its radii.</summary>
    public override string ToString() => Kind switch
    {
        RadiusLawKind.TaperToFit => $"TaperToFit({Text(Size)})",
        RadiusLawKind.ChordWidth => $"ChordWidth({Text(Size)})",
        _ when Degree == 1 && Radii.Length == 2 => $"Linear({Text(Radii[0])}, {Text(Radii[1])})",
        _ => $"Spline(degree {Degree}, radii {string.Join(", ", Radii.Select(Text))})",
    };

    internal static string Text(double value) => value.ToString("G6", CultureInfo.InvariantCulture);

    /// <summary>True where the spline is one radius all along.</summary>
    internal bool IsConstant => Kind == RadiusLawKind.Spline && Radii.All(r => r == Radii[0]);

    /// <summary>The radius at the law's start and end.</summary>
    internal (double Start, double End) Ends => (Radii[0], Radii[^1]);

    /// <summary>The spline's value at t in [0, 1] (de Boor).</summary>
    internal double Value(double t)
    {
        int p = Degree, n = Radii.Length;
        int span = p;
        while (span < n - 1 && t >= Knots[span + 1])
        {
            span++;
        }
        Span<double> d = stackalloc double[p + 1];
        for (int j = 0; j <= p; j++)
        {
            d[j] = Radii[span - p + j];
        }
        for (int r = 1; r <= p; r++)
        {
            for (int j = p; j >= r; j--)
            {
                int i = span - p + j;
                double lower = Knots[i], upper = Knots[i + p - r + 1];
                double alpha = upper > lower ? (t - lower) / (upper - lower) : 0;
                d[j] = (1 - alpha) * d[j - 1] + alpha * d[j];
            }
        }
        return d[p];
    }

    /// <summary>The spline's derivative, itself a spline's data (degree one less; a degree of 0 is steps).</summary>
    internal (int Degree, double[] Knots, double[] Values) Derivative()
    {
        int p = Degree, n = Radii.Length;
        double[] values = new double[n - 1];
        for (int i = 0; i < n - 1; i++)
        {
            double span = Knots[i + p + 1] - Knots[i + 1];
            values[i] = span > 0 ? p * (Radii[i + 1] - Radii[i]) / span : 0;
        }
        return (p - 1, [.. Knots.Skip(1).Take(Knots.Length - 2)], values);
    }

    /// <summary>The distinct knots, 0 and 1 among them.</summary>
    internal double[] Breaks() => [.. Knots.Distinct()];

    /// <summary>The law as the engine's, over 0 to 1.</summary>
    internal LawsFunction Function()
    {
        double[] breaks = Breaks();
        NCollection_Array1<double> poles = new(1, Radii.Length);
        for (int i = 0; i < Radii.Length; i++)
        {
            poles.SetValue(i + 1, Radii[i]);
        }
        NCollection_Array1<double> knots = new(1, breaks.Length);
        NCollection_Array1<int> multiplicities = new(1, breaks.Length);
        for (int i = 0; i < breaks.Length; i++)
        {
            knots.SetValue(i + 1, breaks[i]);
            multiplicities.SetValue(i + 1, Knots.Count(u => u == breaks[i]));
        }
        return new BSpFunc(new BSpline(poles, knots, multiplicities, Degree), 0, 1);
    }

    // The position between the ends where the spline is zero, if any: a span whose control radii are all zero, or a knot
    // repeated so often that the radius there is a single control radius of zero
    private double? ZeroInside()
    {
        int p = Degree, n = Radii.Length;
        for (int span = p; span < n; span++)
        {
            if (Knots[span] < Knots[span + 1])
            {
                bool all = true;
                for (int j = span - p; j <= span; j++)
                {
                    all &= Radii[j] == 0;
                }
                if (all)
                {
                    return (Knots[span] + Knots[span + 1]) / 2;
                }
            }
        }
        for (int s = p + 1; s < n; )
        {
            int m = 1;
            while (s + m < n && Knots[s + m] == Knots[s])
            {
                m++;
            }
            // At a knot of multiplicity m the radii s + m - 1 - p to s - 1 have a share
            bool all = true;
            for (int j = s + m - 1 - p; j <= s - 1; j++)
            {
                all &= Radii[j] == 0;
            }
            if (all && s + m - 1 - p <= s - 1)
            {
                return Knots[s];
            }
            s += m;
        }
        return null;
    }

    private static void Positive(double value, string name)
    {
        if (!double.IsFinite(value) || value <= 0)
        {
            throw new KernelArgumentOutOfRangeException(name, value, "A fillet's size is positive and finite.");
        }
    }
}
