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
/// as before, to the bit. A periodic B-spline's narrow span is evaluated on its non-periodic twin (the same curve on the same
/// knots), and an offset of a B-spline from the spline's point and first two derivatives there (fix-up 1: refusing them was a
/// false refusal). Only an offset whose direction is undefined in such a span is refused, with
/// <c>measurement.accuracy-unconfirmed</c>, naming the curve and the span.</para>
/// </remarks>
internal sealed class NarrowSpan
{
    /// <summary>A knot span narrower than this many ulps of its knots is evaluated from its start: 1e7 ulps keeps a length's
    /// Gauss points 1e-7 of the span from where the rule puts them, and wider spans are measured right to 1e-9 by the
    /// parameter (decision 3151's table: 8e3 ulps was 1e-9 off at degree 3, 8e5 right).</summary>
    internal const double NarrowUlps = 1e7;

    /// <summary>The code of the failure where a span's length can't be confirmed: <c>measurement.accuracy-unconfirmed</c>,
    /// public as the kernel's <c>MeasurementDiagnostics.AccuracyUnconfirmed</c>, which sits above this layer.</summary>
    private static DiagnosticCode AccuracyUnconfirmed { get; } = new("measurement.accuracy-unconfirmed");

    private readonly int _p;
    // By derivative s (0, 1 and, for an offset, 2): the span's p + 1 - s homogeneous poles (w x, w y, w z, w), and de Boor's
    // u[k] - u[i + s] and knot differences by step r and pole j, the derivative's spline having degree p - s on the knots
    // without their first s
    private readonly double[][] _poles;
    private readonly double[][] _num;
    private readonly double[][] _den;
    private readonly double _start;     // the piece's start, from the span's start knot
    private readonly double _scale;     // the curve's parameter per the caller's
    private readonly Transform3D _trsf;
    private readonly bool _transformed;
    private readonly OffsetCurve3D? _offset;  // the curve is this offset of the spline (decision 92101, fix-up 1)
    private readonly BSplineCurve3D _spline;
    private readonly int _span;

    /// <summary>The piece's width in the caller's parameter.</summary>
    public double Width { get; }

    private NarrowSpan(BSplineCurve3D curve, int span, double start, double width, double scale, in Transform3D trsf, OffsetCurve3D? offset)
    {
        int p = curve.Degree;
        _p = p;
        _start = start;
        _scale = scale;
        Width = width;
        _trsf = trsf;
        _transformed = trsf.Form != TransformForm.Identity;
        _offset = offset;
        _spline = curve;
        _span = span;
        NCollection_Array1<double> flat = curve.InternalKnotSequence();
        NCollection_Array1<Point3D> poles = curve.InternalPoles();
        NCollection_Array1<double> weights = curve.InternalWeightsArray();
        bool rational = curve.IsRational;
        int fl = flat.Lower(), pl = poles.Lower(), wl = weights.Lower();
        double U(int m) => flat[fl + m];
        double uk = U(span);

        int levels = Math.Min(p, offset is null ? 1 : 2) + 1;
        _poles = new double[levels][];
        _num = new double[levels][];
        _den = new double[levels][];
        var h = new double[4 * (p + 1)];
        for (int j = 0; j <= p; j++)
        {
            int i = span - p + j;
            double w = rational ? weights[wl + i] : 1;
            Point3D pt = poles[pl + i];
            h[4 * j] = w * pt.X;
            h[(4 * j) + 1] = w * pt.Y;
            h[(4 * j) + 2] = w * pt.Z;
            h[(4 * j) + 3] = w;
        }

        _poles[0] = h;
        for (int s = 0; s < levels; s++)
        {
            int q = p - s;   // the degree of the s-th derivative
            if (s > 0)
            {
                // The derivative's poles q' (H[i+1] - H[i]) / (u[i+p+1] - u[i+s]), of the previous level, degree q' = q + 1
                double[] prev = _poles[s - 1];
                var next = new double[4 * (q + 1)];
                for (int j = 0; j <= q; j++)
                {
                    int i = span - p + j;
                    double d = U(i + p + 1) - U(i + s);
                    for (int c = 0; c < 4; c++)
                    {
                        next[(4 * j) + c] = (q + 1) * (prev[(4 * (j + 1)) + c] - prev[(4 * j) + c]) / d;
                    }
                }

                _poles[s] = next;
            }

            // Step r, pole j (r <= j <= q): alpha = (delta + (u[k] - u[i+s])) / (u[i+p+1-r] - u[i+s]), i = k - p + j
            var num = new double[(q + 1) * (q + 1)];
            var den = new double[(q + 1) * (q + 1)];
            for (int r = 1; r <= q; r++)
            {
                for (int j = r; j <= q; j++)
                {
                    int i = span - p + j;
                    num[(r * (q + 1)) + j] = uk - U(i + s);
                    den[(r * (q + 1)) + j] = U(i + p + 1 - r) - U(i + s);
                }
            }

            _num[s] = num;
            _den[s] = den;
        }
    }

    // The s-th derivative of the homogeneous curve at delta from the span's start knot, by de Boor's algorithm
    private void Homogeneous(int s, double delta, Span<double> result)
    {
        int q = _p - s;
        if (s >= _poles.Length)
        {
            result.Clear();
            return;
        }

        double[] num = _num[s], den = _den[s];
        Span<double> d = stackalloc double[4 * (q + 1)];
        _poles[s].AsSpan().CopyTo(d);
        for (int r = 1; r <= q; r++)
        {
            for (int j = q; j >= r; j--)
            {
                double alpha = (delta + num[(r * (q + 1)) + j]) / den[(r * (q + 1)) + j];
                for (int c = 0; c < 4; c++)
                {
                    d[(4 * j) + c] = ((1 - alpha) * d[(4 * (j - 1)) + c]) + (alpha * d[(4 * j) + c]);
                }
            }
        }

        d.Slice(4 * q, 4).CopyTo(result);
    }

    /// <summary>The point and its derivative by the caller's parameter, <paramref name="offset"/> from the piece's start in the
    /// caller's parameter (0 to <see cref="Width"/>).</summary>
    /// <exception cref="UnconfirmedMeasureException">The curve is an offset whose direction is undefined there (the spline's
    /// tangent along the offset's direction, or zero).</exception>
    public void D1(double offset, out Point3D point, out Vector3D derivative)
    {
        double delta = _start + (offset * _scale);
        Span<double> a = stackalloc double[4];
        Span<double> b = stackalloc double[4];
        Homogeneous(0, delta, a);
        Homogeneous(1, delta, b);
        double w = a[3], dw = b[3];
        double x = a[0] / w, y = a[1] / w, z = a[2] / w;
        double dx = (b[0] - (dw * x)) / w, dy = (b[1] - (dw * y)) / w, dz = (b[2] - (dw * z)) / w;
        point = new Point3D(x, y, z);
        var d1 = new Vector3D(dx, dy, dz);
        if (_offset is not null)
        {
            // The offset's point and derivative from the spline's (OCCT's Geom_OffsetCurve::D1): the second derivative by the
            // quotient rule, C'' = (A'' - 2 w' C' - w'' C) / w
            Span<double> e = stackalloc double[4];
            Homogeneous(2, delta, e);
            double ddw = e[3];
            var d2 = new Vector3D((e[0] - (2 * dw * dx) - (ddw * x)) / w, (e[1] - (2 * dw * dy) - (ddw * y)) / w,
                                  (e[2] - (2 * dw * dz) - (ddw * z)) / w);
            if (!OffsetCurveUtils3D.CalculateD1(ref point, ref d1, d2, _offset.Direction.XYZ(), _offset.Offset))
            {
                throw Refused(_spline, _span, "the edge's curve is an offset of it whose direction is undefined in the span");
            }
        }

        derivative = d1 * _scale;
        if (_transformed)
        {
            point = point.Transformed(_trsf);
            derivative = derivative.Transformed(_trsf);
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
    /// Refuses the length of an edge's curve on a surface alone (an edge with no 3D curve, or such an edge of a wire) where its
    /// 2D B-spline has a knot span within the edge's range narrower than <see cref="NarrowUlps"/> ulps holding more than 1e-9 of
    /// curve (fix-up 1, review 1's coverage): such a span isn't evaluated from its start, and the adaptor's intervals don't even
    /// break at it (a line on a plane, 13 long, measured 8). A narrow span holding less is measured as before, its error far
    /// below 1e-9. Spans of the surface aren't looked at.
    /// </summary>
    /// <exception cref="UnconfirmedMeasureException">The span is refused, saying which and why.</exception>
    internal static void RefuseOnSurfaceAlone(CurveAdaptorBase curve)
    {
        switch (curve)
        {
            case EdgeCurveAdaptor e when !e.Is3DCurve():
                RefuseOnSurfaceAlone(e);
                break;
            case WireCurveAdaptor w:
                w.ForEachOnSurfaceAlone(RefuseOnSurfaceAlone);
                break;
        }
    }

    private static void RefuseOnSurfaceAlone(EdgeCurveAdaptor edge)
    {
        Kerf.Engine.Topology.Brep.Tool.CurveOnSurface(edge.Edge(), out Curve2D? pcurve, out _, out _, out double first, out double last);
        while (pcurve is TrimmedCurve2D trimmed)
        {
            pcurve = trimmed.BasisCurve;
        }

        if (pcurve is not BSplineCurve2D spline)
        {
            return;
        }

        NCollection_Array1<double> flat = spline.InternalKnotSequence();
        for (int i = flat.Lower() + 1; i <= flat.Upper(); i++)
        {
            double a = flat[i - 1], b = flat[i];
            if (!IsNarrow(a, b) || b <= first || a >= last)
            {
                continue;
            }

            a = Math.Max(a, first);
            b = Math.Min(b, last);
            // The polyline through five points of the span: no longer than the span's arc
            double run = 0;
            Point3D previous = edge.Value(a);
            for (int k = 1; k <= 4; k++)
            {
                Point3D next = edge.Value(k == 4 ? b : a + ((b - a) * k / 4));
                run += (next - previous).Magnitude;
                previous = next;
            }

            if (run > 1e-9)
            {
                throw new UnconfirmedMeasureException(Diagnostic.Error(AccuracyUnconfirmed,
                    string.Create(System.Globalization.CultureInfo.InvariantCulture,
                        $"The length along an edge's curve on a surface (the edge has no 3D curve) can't be measured: its 2D B-spline's knot span [{a:R}, {b:R}] is only {(b - a) / Ulp(a, b):G3} units in the last place wide and holds {run:G3} of curve, too few parameters to integrate over, and a curve on a surface isn't evaluated from the span's start. Give the edge its 3D curve."))
                    .WithValue("first", a).WithValue("last", b));
            }
        }
    }

    /// <summary>Whether the curve is a B-spline, or an offset of one, with a knot span narrower than <see cref="NarrowUlps"/>
    /// ulps: one pass over its knots, without allocating; for a wire, whether any of its edges' curves is (review 2: a rail
    /// sweep's guide is a wire, whose kind is OtherCurve).</summary>
    public static bool AnyIn(CurveAdaptorBase curve)
    {
        if (curve is WireCurveAdaptor wire)
        {
            return wire.AnyEdge(static e => AnyIn(e));
        }

        // A curve on a surface alone has no 3D spline (its narrow 2D spans are RefuseOnSurfaceAlone's)
        if (curve is TransformedCurve { IsCurveOnSurface: true })
        {
            return false;
        }

        Curve3D? c = curve.GetType() switch
        {
            CurveKind.BSplineCurve => curve.BSpline(),
            CurveKind.OffsetCurve => curve.OffsetCurve().BasisCurve,
            _ => null,
        };
        while (c is TrimmedCurve3D trimmed)
        {
            c = trimmed.BasisCurve;
        }

        if (c is not BSplineCurve3D spline)
        {
            return false;
        }

        NCollection_Array1<double> flat = spline.InternalKnotSequence();
        for (int i = flat.Lower() + 1; i <= flat.Upper(); i++)
        {
            if (IsNarrow(flat[i - 1], flat[i]))
            {
                return true;
            }
        }

        return false;
    }

    /// <summary>
    /// The piece [<paramref name="a"/>, <paramref name="b"/>] of <paramref name="curve"/> evaluated from its knot span's start,
    /// where the piece lies within one knot span of a B-spline narrower than <see cref="NarrowUlps"/> ulps; null where the
    /// piece isn't narrow or its span isn't, so it is integrated as before.
    /// </summary>
    /// <remarks>A periodic B-spline's span is evaluated on its non-periodic twin, an offset of a B-spline from the spline's
    /// derivatives (fix-up 1); <see cref="D1"/> refuses an offset whose direction is undefined in the span.</remarks>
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
                return OfSpline(curve.BSpline(), a, b, scale, trsf, null);

            case CurveKind.OffsetCurve:
            {
                OffsetCurve3D offset = curve.OffsetCurve();
                Curve3D basis = offset.BasisCurve;
                while (basis is TrimmedCurve3D trimmed)
                {
                    basis = trimmed.BasisCurve;
                }

                return basis is BSplineCurve3D spline ? OfSpline(spline, a, b, scale, trsf, offset) : null;
            }

            default:
                return null;
        }
    }

    // A narrow span of a spline, or of an offset of it, evaluated from its start; a periodic spline's on its non-periodic twin
    // (the same curve on the same knots over its period, OCCT's SetNotPeriodic), the piece taken into the period first
    private static NarrowSpan? OfSpline(BSplineCurve3D spline, double a, double b, double scale, in Transform3D trsf, OffsetCurve3D? offset)
    {
        double width = (b - a) / Math.Abs(scale);
        BSplineCurve3D periodic = spline;
        if (spline.IsPeriodic)
        {
            // Into the period first (review 2), so that a narrow span a period or more away is found
            double first = spline.FirstParameter, period = spline.LastParameter - first;
            double turns = Math.Floor((a + (0.5 * (b - a)) - first) / period);
            if (turns != 0)
            {
                a -= turns * period;
                b -= turns * period;
            }
        }

        if (Span(spline, a, b) is not { } span)
        {
            return null;
        }

        if (spline.IsPeriodic)
        {
            spline = spline.WithNonPeriodic();
            if (Span(spline, a, b) is not { } open)
            {
                throw Refused(periodic, span, "it is periodic, and the span wasn't found on its non-periodic twin to be evaluated from its start");
            }

            span = open;
        }

        double from = scale >= 0 ? a : b;
        double uk = spline.InternalKnotSequence()[spline.InternalKnotSequence().Lower() + span];
        return new NarrowSpan(spline, span, from - uk, width, scale, trsf, offset);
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
        return new UnconfirmedMeasureException(Diagnostic.Error(AccuracyUnconfirmed,
            string.Create(System.Globalization.CultureInfo.InvariantCulture,
                $"The length along a B-spline curve (degree {spline.Degree}, {spline.ControlPointCount} poles) can't be measured: its knot span [{u0:R}, {u1:R}] is only {(u1 - u0) / Ulp(u0, u1):G3} units in the last place of its knots wide, too few parameters to integrate over, and {why}."))
            .WithValue("first", u0).WithValue("last", u1));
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
