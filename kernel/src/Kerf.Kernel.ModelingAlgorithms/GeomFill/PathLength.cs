// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry.Adaptors;
using Kerf.Geometry;

namespace Kerf.Engine.Construction.Surfaces;

/// <summary>
/// Kerf: the length along a curve from its start, with its first two derivatives and its inverse, for a sweep that runs
/// through its sections by length rather than by the path's parameter (decision 2917).
/// </summary>
/// <remarks>
/// The curve's range is cut at its C2 breaks and each piece into eight, and each piece's length taken by 10-point
/// Gauss-Legendre quadrature of the speed |C′|; a piece whose two halves, so taken, don't agree with it to about 1e-13 is
/// halved, and so on, so a speed crowded near one parameter (a rational with a large weight) is followed, while a piece of
/// an ordinary curve is taken at once. A piece that hasn't agreed after <see cref="MaxDepth"/> halvings, or more than
/// <see cref="MaxPieces"/> pieces, is refused, never used unconverged. A length within a piece is the length to the piece's
/// start and the same quadrature over the rest, which is as good there as over the piece. Immutable once made; it reads
/// the curve, whose evaluation must be safe to share as the sweep's is.
/// </remarks>
internal sealed class PathLength
{
    // 10-point Gauss-Legendre on [-1, 1]: the positive nodes and their weights
    private static readonly double[] Nodes =
        [0.1488743389816312, 0.4333953941292472, 0.6794095682990244, 0.8650633666889845, 0.9739065285171717];

    private static readonly double[] Weights =
        [0.2955242247147529, 0.2692667193099963, 0.2190863625159820, 0.1494513491505806, 0.0666713443086881];

    private const int PiecesPerSpan = 8;

    /// <summary>The most times a piece is halved.</summary>
    internal const int MaxDepth = 40;

    /// <summary>The most pieces the curve is cut into.</summary>
    internal const int MaxPieces = 100_000;

    // The agreement asked between a piece and its halves, relative to the piece, and to the whole length beneath that
    private const double Agreement = 1e-13;

    private readonly CurveAdaptorBase _curve;
    private readonly double[] _breaks;
    private readonly double[] _lengths;
    private readonly bool _measured;

    /// <summary>The length along <paramref name="curve"/> from <paramref name="first"/>, up to <paramref name="last"/>.</summary>
    public PathLength(CurveAdaptorBase curve, double first, double last)
    {
        _curve = curve;
        // Kerf (decision 92101, fix-up 2): a curve with a knot span a few ulps wide is measured by the curve measures, span by
        // span with each narrow span from its start; halving at the parameter there rounds onto a few parameters
        if (global::Kerf.Engine.Measurement.NarrowSpan.AnyIn(curve))
        {
            _measured = true;
            _breaks = [first, last];
            _lengths = [0, global::Kerf.Topology.CurveMeasures.Measure(curve, first, last)];
            return;
        }

        var spans = new List<double> { first };
        int count = curve.NbIntervals(Continuity.C2);
        var bounds = new NCollection_Array1<double>(1, count + 1);
        curve.Intervals(bounds, Continuity.C2);
        for (int i = 1; i <= count + 1; i++)
        {
            if (bounds[i] > spans[^1] && bounds[i] < last)
            {
                spans.Add(bounds[i]);
            }
        }
        spans.Add(last);
        var coarse = new List<double>();
        for (int i = 0; i + 1 < spans.Count; i++)
        {
            for (int k = 0; k < PiecesPerSpan; k++)
            {
                coarse.Add(spans[i] + (spans[i + 1] - spans[i]) * k / PiecesPerSpan);
            }
        }
        coarse.Add(last);
        var wholes = new double[coarse.Count];
        double estimate = 0;
        for (int i = 1; i < coarse.Count; i++)
        {
            wholes[i] = Integral(coarse[i - 1], coarse[i]);
            estimate += wholes[i];
        }
        var breaks = new List<double> { first };
        var lengths = new List<double> { 0 };
        for (int i = 1; i < coarse.Count; i++)
        {
            Refine(coarse[i - 1], coarse[i], wholes[i], 0, Agreement * estimate * 1e-2, breaks, lengths);
        }
        _breaks = [.. breaks];
        _lengths = [.. lengths];
    }

    // The piece [a, b], whose quadrature is whole, as one piece where its halves agree with it, otherwise halved
    private void Refine(double a, double b, double whole, int depth, double floor, List<double> breaks, List<double> lengths)
    {
        double middle = (a + b) / 2;
        double left = Integral(a, middle), right = Integral(middle, b);
        double halves = left + right;
        if (Math.Abs(halves - whole) <= Agreement * Math.Abs(halves) + floor)
        {
            breaks.Add(b);
            lengths.Add(lengths[^1] + halves);
            return;
        }
        if (depth >= MaxDepth || breaks.Count >= MaxPieces || !(middle > a && middle < b))
        {
            throw new ConstructionErrorException(
                "The path's length couldn't be measured to 1e-13: its speed varies too sharply along it to follow.");
        }
        Refine(a, middle, left, depth + 1, floor, breaks, lengths);
        Refine(middle, b, right, depth + 1, floor, breaks, lengths);
    }

    /// <summary>The curve's parameter at the start.</summary>
    public double First => _breaks[0];

    /// <summary>The curve's parameter at the end.</summary>
    public double Last => _breaks[^1];

    /// <summary>The whole length.</summary>
    public double Total => _lengths[^1];

    /// <summary>The length from the start to <paramref name="t"/>, clamped to the range.</summary>
    public double At(double t)
    {
        if (t <= First)
        {
            return 0;
        }
        if (t >= Last)
        {
            return Total;
        }
        if (_measured)
        {
            return global::Kerf.Topology.CurveMeasures.Measure(_curve, First, t);
        }

        int i = Piece(t);
        return _lengths[i] + Integral(_breaks[i], t);
    }

    /// <summary>The speed |C′| at <paramref name="t"/>, the length's first derivative, and its second, d|C′|/dt.</summary>
    public (double Speed, double Acceleration) Rates(double t)
    {
        var d = _curve.EvalD2(t);
        double speed = d.D1.Magnitude;
        return (speed, speed > 0 ? d.D1.Dot(d.D2) / speed : 0);
    }

    /// <summary>The parameter at which the length from the start is <paramref name="length"/>, clamped to the range.</summary>
    public double Inverse(double length)
    {
        if (length <= 0)
        {
            return First;
        }
        if (length >= Total)
        {
            return Last;
        }
        if (_measured)
        {
            return Math.Clamp(global::Kerf.Topology.CurveMeasures.ParameterAtLength(_curve, length, First), First, Last);
        }
        int lo = 0, hi = _lengths.Length - 1;
        while (hi - lo > 1)
        {
            int mid = (lo + hi) / 2;
            if (_lengths[mid] <= length)
            {
                lo = mid;
            }
            else
            {
                hi = mid;
            }
        }
        // Newton on the length within the piece, kept inside it: the length rises with the parameter
        double start = _breaks[lo], a = start, b = _breaks[hi];
        double t = a + (b - a) * (length - _lengths[lo]) / Math.Max(_lengths[hi] - _lengths[lo], double.Epsilon);
        for (int iteration = 0; iteration < 30; iteration++)
        {
            double error = _lengths[lo] + Integral(start, t) - length;
            if (error > 0)
            {
                b = t;
            }
            else
            {
                a = t;
            }
            double speed = _curve.EvalD1(t).D1.Magnitude;
            double next = speed > 0 ? t - error / speed : (a + b) / 2;
            if (!(next > a && next < b))
            {
                next = (a + b) / 2;
            }
            if (Math.Abs(next - t) <= 1e-15 * Math.Max(1, Math.Abs(t)))
            {
                return next;
            }
            t = next;
        }
        return t;
    }

    private int Piece(double t)
    {
        int lo = 0, hi = _breaks.Length - 1;
        while (hi - lo > 1)
        {
            int mid = (lo + hi) / 2;
            if (_breaks[mid] <= t)
            {
                lo = mid;
            }
            else
            {
                hi = mid;
            }
        }
        return lo;
    }

    private double Integral(double a, double b)
    {
        double half = (b - a) / 2, middle = (a + b) / 2, sum = 0;
        for (int k = 0; k < Nodes.Length; k++)
        {
            sum += Weights[k] * (_curve.EvalD1(middle - half * Nodes[k]).D1.Magnitude + _curve.EvalD1(middle + half * Nodes[k]).D1.Magnitude);
        }
        return sum * half;
    }
}
