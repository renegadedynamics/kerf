// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry.Adaptors;
using Kerf.Engine.Numerics;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Geometry;

namespace Kerf.Engine.Measurement;

/// <summary>
/// A B-spline's knot span too few units in the last place (ulps) wide to integrate over at the curve's own parameter, and the
/// curve on it evaluated from the span's start knot (decision 92101).
/// </summary>
/// <remarks>
/// <para>A span 1e-14 wide about 1 holds about a hundred representable parameters, so the Gauss points of a length integral
/// round onto a few of them, and the speed they sample isn't the speed at the points the rule needs: a wave of degree 9 on
/// knots 1-(1-k)⁸ measured 27.049 where it is 26.724. Here the parameter is never formed: the point is t = u[k] + δ with δ the
/// offset from the span's start, every t - u[i] of de Boor's algorithm is taken as (u[k] - u[i]) + δ, and every knot
/// difference is taken between knots directly, which is exact for knots within a factor of two of each other (Sterbenz), as
/// crowded knots are. So the span's polynomial is evaluated at the full precision of the offset, however narrow the span.</para>
/// <para>Only a span narrower than <see cref="NarrowUlps"/> ulps of its knots is evaluated so; every other span is integrated
/// as before, to the bit. A narrow span of a curve this can't evaluate locally (a periodic B-spline, an offset of one) is
/// refused with <c>measurement.accuracy-unconfirmed</c>, naming the curve and the span.</para>
/// </remarks>
internal sealed class NarrowSpan
{
    /// <summary>A knot span narrower than this many ulps of its knots is evaluated from its start: 1e7 ulps keeps a length's
    /// Gauss points 1e-7 of the span from where the rule puts them, and wider spans are measured right to 1e-9 by the
    /// parameter (decision 3151's table: 8e3 ulps was 1e-9 off at degree 3, 8e5 right).</summary>
    internal const double NarrowUlps = 1e7;

    private readonly int _p;
    private readonly double[] _h;       // the span's p + 1 poles, homogeneous: w x, w y, w z, w
    private readonly double[] _q;       // the derivative's p poles, homogeneous
    private readonly double[] _numP;    // de Boor's u[k] - u[i] for the point, by step and pole
    private readonly double[] _denP;    // and its knot differences
    private readonly double[] _numQ;    // the same for the derivative
    private readonly double[] _denQ;
    private readonly double _start;     // the piece's start, from the span's start knot
    private readonly double _scale;     // the curve's parameter per the caller's
    private readonly Transform3D _trsf;
    private readonly bool _transformed;

    /// <summary>The piece's width in the caller's parameter.</summary>
    public double Width { get; }

    private NarrowSpan(BSplineCurve3D curve, int span, double start, double width, double scale, in Transform3D trsf)
    {
        int p = curve.Degree;
        _p = p;
        _start = start;
        _scale = scale;
        Width = width;
        _trsf = trsf;
        _transformed = trsf.Form != TransformForm.Identity;
        NCollection_Array1<double> flat = curve.InternalKnotSequence();
        NCollection_Array1<Point3D> poles = curve.InternalPoles();
        NCollection_Array1<double> weights = curve.InternalWeightsArray();
        bool rational = curve.IsRational;
        int fl = flat.Lower(), pl = poles.Lower(), wl = weights.Lower();
        double U(int m) => flat[fl + m];
        double uk = U(span);

        _h = new double[4 * (p + 1)];
        for (int j = 0; j <= p; j++)
        {
            int i = span - p + j;
            double w = rational ? weights[wl + i] : 1;
            Point3D pt = poles[pl + i];
            _h[4 * j] = w * pt.X;
            _h[(4 * j) + 1] = w * pt.Y;
            _h[(4 * j) + 2] = w * pt.Z;
            _h[(4 * j) + 3] = w;
        }

        // The derivative's poles p (H[i+1] - H[i]) / (u[i+p+1] - u[i+1]), on the knot vector without its first knot
        _q = new double[4 * p];
        for (int j = 0; j < p; j++)
        {
            int i = span - p + j;
            double d = U(i + p + 1) - U(i + 1);
            for (int c = 0; c < 4; c++)
            {
                _q[(4 * j) + c] = p * (_h[(4 * (j + 1)) + c] - _h[(4 * j) + c]) / d;
            }
        }

        // Step r, pole j (r <= j <= p): alpha = (delta + (u[k] - u[i])) / (u[i+p+1-r] - u[i]), i = k - p + j; for the derivative,
        // degree p - 1 on the knots shifted by one: (delta + (u[k] - u[i+1])) / (u[i+p+1-r] - u[i+1]), i = k - p + j, r <= j <= p - 1
        _numP = new double[(p + 1) * (p + 1)];
        _denP = new double[(p + 1) * (p + 1)];
        for (int r = 1; r <= p; r++)
        {
            for (int j = r; j <= p; j++)
            {
                int i = span - p + j;
                _numP[(r * (p + 1)) + j] = uk - U(i);
                _denP[(r * (p + 1)) + j] = U(i + p + 1 - r) - U(i);
            }
        }

        _numQ = new double[p * p];
        _denQ = new double[p * p];
        for (int r = 1; r < p; r++)
        {
            for (int j = r; j < p; j++)
            {
                int i = span - p + j;
                _numQ[(r * p) + j] = uk - U(i + 1);
                _denQ[(r * p) + j] = U(i + p + 1 - r) - U(i + 1);
            }
        }
    }

    /// <summary>One unit in the last place of the larger magnitude of two parameters.</summary>
    private static double Ulp(double a, double b)
    {
        double m = Math.Max(Math.Abs(a), Math.Abs(b));
        return Math.BitIncrement(m) - m;
    }

    /// <summary>Whether [<paramref name="lo"/>, <paramref name="hi"/>] is narrower than <see cref="NarrowUlps"/> ulps of its
    /// ends: one comparison, so that the integrations ask it of every piece.</summary>
    public static bool IsNarrow(double lo, double hi) => hi > lo && hi - lo < NarrowUlps * Ulp(lo, hi);

    /// <summary>
    /// The piece [<paramref name="a"/>, <paramref name="b"/>] of <paramref name="curve"/> evaluated from its knot span's start,
    /// where the piece lies within one knot span of a B-spline narrower than <see cref="NarrowUlps"/> ulps; null where the
    /// piece isn't narrow or its span isn't, so it is integrated as before.
    /// </summary>
    /// <exception cref="UnconfirmedMeasureException">The piece is in such a span of a curve that can't be evaluated from the
    /// span's start (a periodic B-spline, an offset of a B-spline).</exception>
    public static NarrowSpan? Of(CurveAdaptorBase curve, double a, double b)
    {
        if (!IsNarrow(a, b))
        {
            return null;
        }

        switch (curve)
        {
            case WireCurveAdaptor wire:
                return wire.NarrowSpanOf(a, b);
            case TransformedCurve t when t.Is3DCurve():
                return Of(t.Curve(), a, b, 1, t.Trsf());
            case CurveAdaptor c:
                return Of(c, a, b, 1, new Transform3D());
            default:
                return null;
        }
    }

    /// <summary>As <see cref="Of(CurveAdaptorBase, double, double)"/>, for the 3D curve of an adaptor read through
    /// <paramref name="trsf"/>, the curve's parameter [<paramref name="a"/>, <paramref name="b"/>] being the caller's from its
    /// start scaled by <paramref name="scale"/> (a wire's reparametrization; negative where it runs backwards).</summary>
    internal static NarrowSpan? Of(CurveAdaptor curve, double a, double b, double scale, in Transform3D trsf)
    {
        switch (curve.GetType())
        {
            case CurveKind.BSplineCurve:
            {
                BSplineCurve3D spline = curve.BSpline();
                if (Span(spline, a, b) is not { } span)
                {
                    return null;
                }

                if (spline.IsPeriodic)
                {
                    throw Refused(spline, span, "it is periodic, and a periodic curve's narrow spans aren't evaluated from their start");
                }

                double from = scale >= 0 ? a : b;
                double uk = spline.InternalKnotSequence()[spline.InternalKnotSequence().Lower() + span];
                return new NarrowSpan(spline, span, from - uk, (b - a) / Math.Abs(scale), scale, trsf);
            }

            case CurveKind.OffsetCurve:
            {
                Curve3D basis = curve.OffsetCurve().BasisCurve;
                while (basis is TrimmedCurve3D trimmed)
                {
                    basis = trimmed.BasisCurve;
                }

                if (basis is BSplineCurve3D spline && Span(spline, a, b) is { } span)
                {
                    throw Refused(spline, span, "the edge's curve is an offset of it, which isn't evaluated from the span's start");
                }

                return null;
            }

            default:
                return null;
        }
    }

    // The knot span (0-based, in the knot sequence) that [a, b] lies within, where that span is narrow; null otherwise
    private static int? Span(BSplineCurve3D spline, double a, double b)
    {
        NCollection_Array1<double> flat = spline.InternalKnotSequence();
        int p = spline.Degree, fl = flat.Lower();
        int lo = p, hi = flat.Length() - p - 2;
        if (spline.IsPeriodic)
        {
            lo = 0;
            hi = flat.Length() - 2;
        }

        double mid = a + (0.5 * (b - a));
        if (hi < lo || mid < flat[fl + lo] || mid > flat[fl + hi + 1])
        {
            return null;
        }

        // The last span starting at or before the middle
        while (lo < hi)
        {
            int m = (lo + hi + 1) / 2;
            if (flat[fl + m] <= mid)
            {
                lo = m;
            }
            else
            {
                hi = m - 1;
            }
        }

        double u0 = flat[fl + lo], u1 = flat[fl + lo + 1];
        if (!IsNarrow(u0, u1))
        {
            return null;
        }

        // A piece that reaches past its span by more than a few ulps isn't the span's (the callers break at every knot)
        double slack = 4 * Ulp(u0, u1);
        return a >= u0 - slack && b <= u1 + slack ? lo : null;
    }

    private static UnconfirmedMeasureException Refused(BSplineCurve3D spline, int span, string why)
    {
        NCollection_Array1<double> flat = spline.InternalKnotSequence();
        double u0 = flat[flat.Lower() + span], u1 = flat[flat.Lower() + span + 1];
        return new UnconfirmedMeasureException(Diagnostic.Error(new DiagnosticCode("measurement.accuracy-unconfirmed"),
            string.Create(System.Globalization.CultureInfo.InvariantCulture,
                $"The length along a B-spline curve (degree {spline.Degree}, {spline.ControlPointCount} poles) can't be measured: its knot span [{u0:R}, {u1:R}] is only {(u1 - u0) / Ulp(u0, u1):G3} units in the last place of its knots wide, too few parameters to integrate over, and {why}."))
            .WithValue("first", u0).WithValue("last", u1));
    }

    /// <summary>The point and its derivative by the caller's parameter, <paramref name="offset"/> from the piece's start in the
    /// caller's parameter (0 to <see cref="Width"/>).</summary>
    public void D1(double offset, out Point3D point, out Vector3D derivative)
    {
        int p = _p;
        double delta = _start + (offset * _scale);
        Span<double> d = stackalloc double[4 * (p + 1)];
        _h.AsSpan().CopyTo(d);
        for (int r = 1; r <= p; r++)
        {
            for (int j = p; j >= r; j--)
            {
                double alpha = (delta + _numP[(r * (p + 1)) + j]) / _denP[(r * (p + 1)) + j];
                for (int c = 0; c < 4; c++)
                {
                    d[(4 * j) + c] = ((1 - alpha) * d[(4 * (j - 1)) + c]) + (alpha * d[(4 * j) + c]);
                }
            }
        }

        Span<double> e = stackalloc double[4 * p];
        _q.AsSpan().CopyTo(e);
        for (int r = 1; r < p; r++)
        {
            for (int j = p - 1; j >= r; j--)
            {
                double alpha = (delta + _numQ[(r * p) + j]) / _denQ[(r * p) + j];
                for (int c = 0; c < 4; c++)
                {
                    e[(4 * j) + c] = ((1 - alpha) * e[(4 * (j - 1)) + c]) + (alpha * e[(4 * j) + c]);
                }
            }
        }

        int at = 4 * p, dt = 4 * (p - 1);
        double w = d[at + 3];
        double x = d[at] / w, y = d[at + 1] / w, z = d[at + 2] / w;
        double dw = e[dt + 3];
        point = new Point3D(x, y, z);
        derivative = new Vector3D((e[dt] - (dw * x)) / w * _scale, (e[dt + 1] - (dw * y)) / w * _scale, (e[dt + 2] - (dw * z)) / w * _scale);
        if (_transformed)
        {
            point = point.Transformed(_trsf);
            derivative = derivative.Transformed(_trsf);
        }
    }

    /// <summary>The length of the piece: Gauss's rule of <paramref name="order"/> points over equal parts, halved until two
    /// agree to one part in 1e13 (the span is one polynomial, so a few parts settle it).</summary>
    public double Length(int order = 10)
    {
        order = Math.Clamp(order, 2, NumericTables.GaussPointsMax());
        var gaussP = new math_Vector(1, order);
        var gaussW = new math_Vector(1, order);
        NumericTables.GaussPoints(order, gaussP);
        NumericTables.GaussWeights(order, gaussW);
        double length = Over(1, order, gaussP, gaussW);
        for (int parts = 2; parts <= 1 << 12; parts *= 2)
        {
            double finer = Over(parts, order, gaussP, gaussW);
            if (Math.Abs(finer - length) <= 1e-13 * Math.Abs(finer))
            {
                return finer;
            }

            length = finer;
        }

        return length;
    }

    /// <summary>The piece's length by Gauss's rule over <paramref name="parts"/> equal parts.</summary>
    public double Over(int parts, int order, math_Vector gaussP, math_Vector gaussW)
    {
        double part = Width / parts, half = 0.5 * part, sum = 0;
        for (int j = 0; j < parts; j++)
        {
            double mid = (j + 0.5) * part;
            for (int i = 1; i <= order; i++)
            {
                D1(mid + (half * gaussP[i]), out _, out Vector3D v);
                sum += v.Magnitude * gaussW[i];
            }
        }

        return sum * half;
    }
}
