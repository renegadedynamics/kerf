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
    /// Adds to <paramref name="box"/> the continuation of a non-periodic curve past its knots over
    /// [<paramref name="from"/>, <paramref name="to"/>]: false (the box untouched) where a continued weight isn't positive,
    /// whose hull proves nothing. <paramref name="pole"/> gives pole i (from 0) and its weight.
    /// </summary>
    public static bool AddCurve(ref Box box, int degree, IReadOnlyList<double> flat, int poleCount, Func<int, (Point3D P, double W)> pole,
                                double from, double to)
    {
        foreach (Overhang part in Of(degree, flat, poleCount, from, to))
        {
            double[,] m = Weights(degree, flat, part);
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
                    return false;
                }
                box.Add(new Point3D(x / w, y / w, z / w));
            }
        }
        return true;
    }

    /// <summary>As the 3D AddCurve, in 2D.</summary>
    public static bool AddCurve(ref Box2d box, int degree, IReadOnlyList<double> flat, int poleCount, Func<int, (Point2D P, double W)> pole,
                                double from, double to)
    {
        foreach (Overhang part in Of(degree, flat, poleCount, from, to))
        {
            double[,] m = Weights(degree, flat, part);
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
                    return false;
                }
                box.Add(new Point2D(x / w, y / w));
            }
        }
        return true;
    }
}
