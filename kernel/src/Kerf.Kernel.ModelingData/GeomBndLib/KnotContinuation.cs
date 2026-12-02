// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Geometry;

namespace Kerf.Engine.Geometry.Bounds.Computation;

/// <summary>
/// A spline continued past its knots, for the boxes (decision 12501): a non-periodic direction's range that reaches past the
/// knots is taken as it is, and the part past them is the end span's polynomial continued, which is what evaluating the
/// spline there gives. Its Bézier poles over [range end, knot] are the span's blossom at those arguments, combinations of
/// the span's own poles; the hull of them holds the continuation wherever its weights are positive.
/// </summary>
/// <remarks>
/// A face's range comes from its pcurves, which in files often reach past the surface's knots by a rounding or by 1e-8.
/// Clamping the range drops part of what the face draws; sampling it misses what bulges between samples; refusing past a
/// tolerance makes a face's box depend on which side of it the file's rounding fell. The continuation is exact, so one rule
/// serves every overhang.
/// </remarks>
internal static class KnotContinuation
{
    /// <summary>
    /// One end's continuation: the span <see cref="Span"/> (an index into the flat knots, its poles from Span − degree) and
    /// the part [<see cref="A"/>, <see cref="B"/>] past the knots it is continued over.
    /// </summary>
    internal readonly record struct Overhang(int Span, double A, double B);

    /// <summary>
    /// The parts of [<paramref name="from"/>, <paramref name="to"/>] past the knots of a non-periodic direction (flat knots
    /// <paramref name="flat"/>, <paramref name="poleCount"/> poles): below the first knot and above the last, none for a
    /// range inside them. The part inside the knots is [max(from, first), min(to, last)], empty where the range lies wholly
    /// past one end.
    /// </summary>
    public static List<Overhang> Of(int degree, IReadOnlyList<double> flat, int poleCount, double from, double to)
    {
        var parts = new List<Overhang>(2);
        double first = flat[degree], last = flat[poleCount];
        if (from < first)
        {
            int k = degree;
            while (k < poleCount - 1 && !(flat[k + 1] > flat[k]))
            {
                k++;
            }
            parts.Add(new Overhang(k, from, Math.Min(to, first)));
        }
        if (to > last)
        {
            int k = poleCount - 1;
            while (k > degree && !(flat[k + 1] > flat[k]))
            {
                k--;
            }
            parts.Add(new Overhang(k, Math.Max(from, last), to));
        }
        return parts;
    }

    /// <summary>
    /// The Bézier poles of a span's polynomial over [a, b], as weights of the span's own poles: row i (i from 0 to the
    /// degree) holds the weights of poles Span − degree to Span, so Bézier pole i is Σ_r M[i, r]·P_(Span − degree + r) on
    /// homogeneous poles. Linear, as the blossom is.
    /// </summary>
    public static double[,] Weights(int degree, IReadOnlyList<double> flat, Overhang part)
    {
        int p = degree, k = part.Span;
        var m = new double[p + 1, p + 1];
        var d = new double[p + 1, p + 1];
        for (int i = 0; i <= p; i++)
        {
            // Pole i over [a, b] is the blossom at (a, …, a, b, …, b), p − i of a: de Boor's recursion with those arguments,
            // on unit poles, so its result is the weights
            Array.Clear(d);
            for (int r = 0; r <= p; r++)
            {
                d[r, r] = 1;
            }
            for (int level = 1; level <= p; level++)
            {
                double t = level <= p - i ? part.A : part.B;
                for (int j = k; j >= k - p + level; j--)
                {
                    double uj = flat[j], ue = flat[j + p + 1 - level];
                    double alpha = (t - uj) / (ue - uj), beta = (ue - t) / (ue - uj);
                    int row = j - (k - p);
                    for (int c = 0; c <= p; c++)
                    {
                        d[row, c] = beta * d[row - 1, c] + alpha * d[row, c];
                    }
                }
            }
            for (int c = 0; c <= p; c++)
            {
                m[i, c] = d[p, c];
            }
        }
        return m;
    }

    /// <summary>
    /// Whether the surface, past its parameter bounds in a non-periodic direction, is a spline continued, which the boxes
    /// bound (decision 12501): a B-spline or Bézier surface, an offset or trimmed part of one, or a surface of revolution or
    /// extrusion of a B-spline or Bézier curve (whose bounds in that curve's direction are the curve's).
    /// </summary>
    public static bool Continues(Surface? surface)
    {
        while (true)
        {
            if (surface is TrimmedSurface trimmed)
            {
                surface = trimmed.BasisSurface;
            }
            else if (surface is OffsetSurface offset)
            {
                surface = offset.BasisSurface;
            }
            else
            {
                break;
            }
        }
        return surface is BSplineSurface or BezierSurface
               || (surface is RevolutionSurface or ExtrusionSurface && ((SweptSurface)surface).BasisCurve is BSplineCurve3D or BezierCurve3D);
    }

    /// <summary>
    /// How many units in the last place of the range's size an overhang may be and still be the parameter's own rounding
    /// (decision 12503). A BREP or STEP file writes a range's ends with 15 to 17 significant digits: at 17 a written knot
    /// reads back to the bit, at 15 it is within half a unit of its fifteenth digit, 5e-15 of its size, which is at most 45
    /// units in the last place (one is at least 1.1e-16 of the size). 64 is the power of two above that.
    /// </summary>
    public const int RoundingUlps = 64;

    /// <summary>
    /// Whether a loose box may take an overhang past a knot as on the knot, bit for bit as OCCT does (decision 12503): only
    /// where both are proved. (a) The overhang is within the parameter's own rounding, <see cref="RoundingUlps"/> units in
    /// the last place of the larger of the knot and the range's far end: a range written to a file and read back, not a
    /// face that reaches past its knots. (b) The sliver can't reach outside what the box's growth already covers: every
    /// pole of its continuation (whose hull holds it) lies within half the growth of the box of the part inside the knots,
    /// unenlarged. (b) is the derivative bound times the overhang, read from the sliver's poles directly: their distance
    /// from the end's poles is at most the overhang times the end span's speed bound, rational weights included. Where
    /// either fails the box takes the continuation, so a box is never short: past the growth by a sliver of rounding, as
    /// OCCT's is, only where the growth is proved to hold it.
    /// </summary>
    /// <param name="knot">The knot the range passes.</param>
    /// <param name="far">The range's other end, for the size its rounding is relative to.</param>
    /// <param name="overhang">How far past the knot the range reaches (positive).</param>
    /// <param name="inside">The box of the part inside the knots, before it is grown.</param>
    /// <param name="sliver">The continuation's poles over the overhang.</param>
    /// <param name="growth">What the box is grown by afterwards (a shape's tolerance, at least Confusion; 0 proves nothing).</param>
    public static bool OnTheKnot(double knot, double far, double overhang, in Box inside, IEnumerable<Point3D> sliver, double growth)
    {
        if (!WithinRounding(knot, far, overhang) || !(growth > 0) || inside.IsVoid || inside.IsWhole)
        {
            return false;
        }
        inside.Get(out double x0, out double y0, out double z0, out double x1, out double y1, out double z1);
        double half = growth / 2;
        foreach (Point3D p in sliver)
        {
            if (!(p.X >= x0 - half && p.X <= x1 + half && p.Y >= y0 - half && p.Y <= y1 + half && p.Z >= z0 - half && p.Z <= z1 + half))
            {
                return false;
            }
        }
        return true;
    }

    /// <summary>As the 3D <c>OnTheKnot</c>, in 2D.</summary>
    public static bool OnTheKnot(double knot, double far, double overhang, in Box2d inside, IEnumerable<Point2D> sliver, double growth)
    {
        if (!WithinRounding(knot, far, overhang) || !(growth > 0) || inside.IsVoid || inside.IsWhole)
        {
            return false;
        }
        inside.Get(out double x0, out double y0, out double x1, out double y1);
        double half = growth / 2;
        foreach (Point2D p in sliver)
        {
            if (!(p.X >= x0 - half && p.X <= x1 + half && p.Y >= y0 - half && p.Y <= y1 + half))
            {
                return false;
            }
        }
        return true;
    }

    /// <summary>
    /// A 2D curve's range with each end that passes a non-periodic B-spline's or Bézier's knots by no more than condition
    /// (a)'s rounding moved onto the knot; the range as it is otherwise (decision 12503).
    /// </summary>
    public static (double T1, double T2) RoundedOntoKnots(Curve2D curve, double t1, double t2)
    {
        while (curve is TrimmedCurve2D trimmed)
        {
            curve = trimmed.BasisCurve;
        }
        if (curve is not (BSplineCurve2D or BezierCurve2D) || curve.IsPeriodic)
        {
            return (t1, t2);
        }
        double first = curve.FirstParameter, last = curve.LastParameter;
        return (t1 < first && WithinRounding(first, t2, first - t1) ? first : t1, t2 > last && WithinRounding(last, t1, t2 - last) ? last : t2);
    }

    /// <summary>
    /// Whether a 2D curve's loose box grown by nothing (a pcurve's, as UVBounds reads them) may take an overhang past a knot
    /// as on the knot, as OCCT does (decision 12504): (a), the overhang within the rounding of the curve's parameter, and
    /// (b) in UV, every pole of the sliver's continuation within <see cref="RoundingUlps"/> units in the last place of the
    /// box's own size (the largest of its coordinates' magnitudes) of the box of the part inside the knots. (a) alone isn't
    /// enough: it bounds the overhang in the curve's parameter, and a curve whose parameter is large beside its UV extent
    /// (a span of 1e-3 at t = 1e6) moves far in UV over a few units in the last place of t. The allowance in UV is the
    /// coordinates' own rounding, as (a)'s is the parameter's: a pcurve read from a file has its poles written to 15 to 17
    /// digits, at most 45 units in the last place of their size. A box so taken is short of the sliver by no more than that
    /// rounding, which every reader of a face's UV range or a pcurve's loose box, the proofs that trust its proved flag
    /// among them (PairNearest's trims' 1e-9·(1 + |UV|), SectionDeviation.IsNatural's 1e-9·max(1, extent)), widens it by
    /// more, as each did with OCCT's clamped boxes. IsNatural's margin is the one that can be the smaller: where the UV's
    /// magnitude is far beyond its extent (1e6 against 1), 64 units in the last place are 7.5e-9 and its 1e-9 about 8, so
    /// it already stands at the coordinates' rounding there, and the box short by rounding is short by what it can't tell.
    /// The readers that need it held to the bit read <see cref="ContinuedBox"/>.
    /// </summary>
    public static bool OnTheKnotUngrown(double knot, double far, double overhang, in Box2d inside, IEnumerable<Point2D> sliver)
    {
        if (!WithinRounding(knot, far, overhang) || inside.IsVoid || inside.IsWhole)
        {
            return false;
        }
        inside.Get(out double x0, out double y0, out double x1, out double y1);
        double size = Math.Max(Math.Max(Math.Abs(x0), Math.Abs(x1)), Math.Max(Math.Abs(y0), Math.Abs(y1)));
        double allowance = RoundingUlps * (Math.BitIncrement(size) - size);
        foreach (Point2D p in sliver)
        {
            if (!(p.X >= x0 - allowance && p.X <= x1 + allowance && p.Y >= y0 - allowance && p.Y <= y1 + allowance))
            {
                return false;
            }
        }
        return true;
    }

    /// <summary>
    /// A 2D curve's loose box over [<paramref name="t1"/>, <paramref name="t2"/>] that holds it past its knots by any
    /// overhang, rounding included (never taken as on the knot), for a reader that needs exact containment; the whole plane
    /// where a continued weight isn't positive.
    /// </summary>
    public static Box2d ContinuedBox(Curve2D curve, double t1, double t2)
    {
        Curve2D basis = curve;
        while (basis is TrimmedCurve2D trimmed)
        {
            basis = trimmed.BasisCurve;
        }
        Box2d box = new();
        if (basis is not (BSplineCurve2D or BezierCurve2D) || basis.IsPeriodic || (t1 >= basis.FirstParameter && t2 <= basis.LastParameter))
        {
            Add2dCurve.Add(curve, t1, t2, 0.0, ref box);
            return box;
        }
        double first = basis.FirstParameter, last = basis.LastParameter;
        if (t2 > first && t1 < last)
        {
            Add2dCurve.Add(curve, Math.Max(t1, first), Math.Min(t2, last), 0.0, ref box);
        }
        var ends = basis is BSplineCurve2D s
            ? CurvePoles(s.Degree, s.KnotSequence, s.PoleCount, i => (s.Pole(i + 1), s.IsRational ? s.Weight(i + 1) : 1), t1, t2)
            : CurvePoles(((BezierCurve2D)basis).Degree, BezierKnots(((BezierCurve2D)basis).Degree), ((BezierCurve2D)basis).Degree + 1,
                         i => (((BezierCurve2D)basis).Pole(i + 1), ((BezierCurve2D)basis).IsRational ? ((BezierCurve2D)basis).Weight(i + 1) : 1), t1, t2);
        if (ends is null)
        {
            box.SetWhole();
            return box;
        }
        foreach (var (_, poles) in ends)
        {
            poles.ForEach(p => box.Add(p));
        }
        return box;
    }

    // Condition (a) of OnTheKnot: the overhang within RoundingUlps units in the last place of the range's size
    private static bool WithinRounding(double knot, double far, double overhang)
    {
        double size = Math.Max(Math.Abs(knot), Math.Abs(far));
        return overhang > 0 && double.IsFinite(size) && overhang <= RoundingUlps * (Math.BitIncrement(size) - size);
    }

    /// <summary>The flat knots of a Bézier of <paramref name="degree"/>: one span, [0, 1].</summary>
    public static double[] BezierKnots(int degree)
    {
        var flat = new double[2 * (degree + 1)];
        for (int i = degree + 1; i < flat.Length; i++)
        {
            flat[i] = 1;
        }
        return flat;
    }

    /// <summary>
    /// The poles of each end's continuation of a non-periodic curve past its knots over [<paramref name="from"/>,
    /// <paramref name="to"/>], with the end's overhang; null where a continued weight isn't positive, whose hull proves
    /// nothing. <paramref name="pole"/> gives pole i (from 0) and its weight.
    /// </summary>
    public static List<(Overhang Part, List<Point3D> Poles)>? CurvePoles(int degree, IReadOnlyList<double> flat, int poleCount,
                                                                        Func<int, (Point3D P, double W)> pole, double from, double to)
    {
        var ends = new List<(Overhang, List<Point3D>)>();
        foreach (Overhang part in Of(degree, flat, poleCount, from, to))
        {
            double[,] m = Weights(degree, flat, part);
            var poles = new List<Point3D>(degree + 1);
            for (int i = 0; i <= degree; i++)
            {
                double x = 0, y = 0, z = 0, w = 0;
                for (int r = 0; r <= degree; r++)
                {
                    (Point3D p, double pw) = pole(part.Span - degree + r);
                    double c = m[i, r] * pw;
                    (x, y, z, w) = (x + c * p.X, y + c * p.Y, z + c * p.Z, w + c);
                }
                if (!(w > 0) || !double.IsFinite(x + y + z + w))
                {
                    return null;
                }
                poles.Add(new Point3D(x / w, y / w, z / w));
            }
            ends.Add((part, poles));
        }
        return ends;
    }

    /// <summary>As the 3D <c>CurvePoles</c>, in 2D.</summary>
    public static List<(Overhang Part, List<Point2D> Poles)>? CurvePoles(int degree, IReadOnlyList<double> flat, int poleCount,
                                                                        Func<int, (Point2D P, double W)> pole, double from, double to)
    {
        var ends = new List<(Overhang, List<Point2D>)>();
        foreach (Overhang part in Of(degree, flat, poleCount, from, to))
        {
            double[,] m = Weights(degree, flat, part);
            var poles = new List<Point2D>(degree + 1);
            for (int i = 0; i <= degree; i++)
            {
                double x = 0, y = 0, w = 0;
                for (int r = 0; r <= degree; r++)
                {
                    (Point2D p, double pw) = pole(part.Span - degree + r);
                    double c = m[i, r] * pw;
                    (x, y, w) = (x + c * p.X, y + c * p.Y, w + c);
                }
                if (!(w > 0) || !double.IsFinite(x + y + w))
                {
                    return null;
                }
                poles.Add(new Point2D(x / w, y / w));
            }
            ends.Add((part, poles));
        }
        return ends;
    }
}
