// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Numerics;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingData.Tests;

/// <summary>
/// A real number in fixed point at 2⁻²⁵⁶ (decision 98301's independent measure): sums exact, products and quotients
/// truncated at 2⁻²⁵⁶, so exact far beyond doubles at the sizes the tests use.
/// </summary>
internal readonly record struct Fx(BigInteger N)
{
    public const int Bits = 256;

    public static Fx Of(double x)
    {
        if (x == 0)
        {
            return new Fx(BigInteger.Zero);
        }

        long bits = BitConverter.DoubleToInt64Bits(x);
        bool negative = bits < 0;
        int exponent = (int)((bits >> 52) & 0x7FF);
        long mantissa = bits & 0xFFFFFFFFFFFFFL;
        if (exponent == 0)
        {
            exponent = 1;
        }
        else
        {
            mantissa |= 1L << 52;
        }

        int shift = exponent - 1075 + Bits;
        BigInteger n = shift >= 0 ? new BigInteger(mantissa) << shift : new BigInteger(mantissa) >> -shift;
        return new Fx(negative ? -n : n);
    }

    public static Fx Of(int x) => new(new BigInteger(x) << Bits);

    public static Fx operator +(Fx a, Fx b) => new(a.N + b.N);
    public static Fx operator -(Fx a, Fx b) => new(a.N - b.N);
    public static Fx operator -(Fx a) => new(-a.N);
    public static Fx operator *(Fx a, Fx b) => new((a.N * b.N) >> Bits);
    public static Fx operator /(Fx a, Fx b) => new((a.N << Bits) / b.N);
    public static Fx operator /(Fx a, int b) => new(a.N / b);

    public double ToDouble() => (double)(N >> (Bits - 120)) * Math.Pow(2, -120);

    /// <summary>The largest whole number at most a / b.</summary>
    public static BigInteger Floor(Fx a, Fx b)
    {
        BigInteger q = BigInteger.DivRem(a.N, b.N, out BigInteger r);
        return r.Sign != 0 && (r.Sign < 0) != (b.N.Sign < 0) ? q - 1 : q;
    }

    public static Fx Whole(BigInteger m) => new(m << Bits);

    /// <summary>√x by Newton's method in big integers.</summary>
    public static Fx Sqrt(Fx x)
    {
        if (x.N.Sign <= 0)
        {
            return new Fx(BigInteger.Zero);
        }

        BigInteger target = x.N << Bits;   // √(n·2^b·2^b) = √n·2^b
        BigInteger guess = BigInteger.One << (int)((target.GetBitLength() + 1) / 2);
        while (true)
        {
            BigInteger next = (guess + (target / guess)) >> 1;
            if (next >= guess)
            {
                return new Fx(guess);
            }

            guess = next;
        }
    }

    public static (Fx Cos, Fx Sin) CosSin(Fx x)
    {
        Fx cos = Of(1), sin = x, term = x;
        Fx x2 = x * x;
        Fx even = Of(1);
        for (int k = 1; k < 400; k++)
        {
            even = -(even * x2) / ((2 * k - 1) * (2 * k));
            term = -(term * x2) / ((2 * k) * (2 * k + 1));
            cos += even;
            sin += term;
            if (even.N.IsZero && term.N.IsZero)
            {
                break;
            }
        }

        return (cos, sin);
    }

    public static (Fx Cosh, Fx Sinh) CoshSinh(Fx x)
    {
        Fx cosh = Of(1), sinh = x, term = x;
        Fx x2 = x * x;
        Fx even = Of(1);
        for (int k = 1; k < 400; k++)
        {
            even = (even * x2) / ((2 * k - 1) * (2 * k));
            term = (term * x2) / ((2 * k) * (2 * k + 1));
            cosh += even;
            sinh += term;
            if (even.N.IsZero && term.N.IsZero)
            {
                break;
            }
        }

        return (cosh, sinh);
    }
}

/// <summary>
/// Curves' and surfaces' points (and first derivatives) evaluated exactly in <see cref="Fx"/>, by methods other than the
/// proof's: B-splines by their basis functions (the NURBS book's BasisFuns and DersBasisFuns) summed over the poles, a
/// periodic one's parameter brought into its period exactly and its poles read cyclically; a surface of revolution by
/// Rodrigues' formula with the unit axis; the conics, elementary surfaces, extrusions and offsets by their definitions.
/// </summary>
internal static class ExactGeometry
{
    public static Fx[] Xyz(Direction3D d) => [Fx.Of(d.X), Fx.Of(d.Y), Fx.Of(d.Z)];

    public static Fx[] Xyz(Point3D p) => [Fx.Of(p.X), Fx.Of(p.Y), Fx.Of(p.Z)];

    // ------------------------------------------------------------------------------------------------------------------
    // B-splines

    // The span and the p + 1 basis functions' values and first derivatives at t (flat knots; the span the largest j in
    // [p, count − 1] with knots[j] ≤ t)
    private static (int Span, Fx[] N, Fx[] D) Basis(double[] knots, int p, int count, Fx t)
    {
        int j = p;
        while (j + 1 < count && Fx.Of(knots[j + 1]).N <= t.N)
        {
            j++;
        }

        // ndu as in the NURBS book's A2.3, first derivatives only
        var ndu = new Fx[p + 1, p + 1];
        var left = new Fx[p + 1];
        var right = new Fx[p + 1];
        ndu[0, 0] = Fx.Of(1);
        for (int k = 1; k <= p; k++)
        {
            left[k] = t - Fx.Of(knots[j + 1 - k]);
            right[k] = Fx.Of(knots[j + k]) - t;
            Fx saved = Fx.Of(0);
            for (int r = 0; r < k; r++)
            {
                ndu[k, r] = right[r + 1] + left[k - r];
                Fx temp = ndu[r, k - 1] / ndu[k, r];
                ndu[r, k] = saved + (right[r + 1] * temp);
                saved = left[k - r] * temp;
            }

            ndu[k, k] = saved;
        }

        var n = new Fx[p + 1];
        var d = new Fx[p + 1];
        for (int r = 0; r <= p; r++)
        {
            n[r] = ndu[r, p];
        }

        // N'_{j−p+r} = p·(N_{r−1,p−1}/(k_{j+r} − k_{j+r−p}) − N_{r,p−1}/(k_{j+r+1} − k_{j+r+1−p}))
        for (int r = 0; r <= p; r++)
        {
            Fx sum = Fx.Of(0);
            if (r >= 1)
            {
                sum += ndu[r - 1, p - 1] / ndu[p, r - 1];
            }

            if (r <= p - 1)
            {
                sum -= ndu[r, p - 1] / ndu[p, r];
            }

            d[r] = new Fx(sum.N * p);
        }

        return (j, n, d);
    }

    // t brought into [first, last) of a periodic curve's period (exactly)
    private static Fx Period(double[] knots, int p, int count, Fx t)
    {
        Fx first = Fx.Of(knots[p]), period = Fx.Of(knots[count]) - first;
        return t - Fx.Whole(Fx.Floor(t - first, period)) * period;
    }

    /// <summary>A B-spline's point and first derivative: (point, derivative), each of the poles' dimension.</summary>
    public static (Fx[] P, Fx[] D) Spline(double[] knots, int p, bool periodic, IReadOnlyList<Fx[]> poles, IReadOnlyList<double>? weights, Fx t)
    {
        int count = knots.Length - p - 1;
        if (periodic)
        {
            t = Period(knots, p, count, t);
        }

        (int j, Fx[] n, Fx[] dn) = Basis(knots, p, count, t);
        int dim = poles[0].Length;
        var a = new Fx[dim];
        var da = new Fx[dim];
        Fx w = Fx.Of(0), dw = Fx.Of(0);
        for (int c = 0; c < dim; c++)
        {
            a[c] = da[c] = Fx.Of(0);
        }

        for (int r = 0; r <= p; r++)
        {
            int i = (j - p + r) % poles.Count;
            Fx wi = Fx.Of(weights?[i] ?? 1);
            for (int c = 0; c < dim; c++)
            {
                a[c] += n[r] * wi * poles[i][c];
                da[c] += dn[r] * wi * poles[i][c];
            }

            w += n[r] * wi;
            dw += dn[r] * wi;
        }

        var point = new Fx[dim];
        var derivative = new Fx[dim];
        for (int c = 0; c < dim; c++)
        {
            point[c] = a[c] / w;
            derivative[c] = (da[c] - (point[c] * dw)) / w;
        }

        return (point, derivative);
    }

    // ------------------------------------------------------------------------------------------------------------------
    // Curves

    public static (Fx[] P, Fx[] D) Curve(Curve3D curve, Fx t)
    {
        while (curve is TrimmedCurve3D trimmed)
        {
            curve = trimmed.BasisCurve;
        }

        switch (curve)
        {
            case LineCurve3D line:
                {
                    Fx[] o = Xyz(line.Axis.Origin), d = Xyz(line.Axis.Direction);
                    return ([o[0] + t * d[0], o[1] + t * d[1], o[2] + t * d[2]], d);
                }

            case CircleCurve3D circle:
                return Conic(Xyz(circle.Frame.Origin), Xyz(circle.Frame.XDirection), Xyz(circle.Frame.YDirection), circle.Radius, circle.Radius, t, false);
            case EllipseCurve3D ellipse:
                return Conic(Xyz(ellipse.Frame.Origin), Xyz(ellipse.Frame.XDirection), Xyz(ellipse.Frame.YDirection), ellipse.MajorRadius, ellipse.MinorRadius, t, false);
            case HyperbolaCurve3D hyperbola:
                return Conic(Xyz(hyperbola.Frame.Origin), Xyz(hyperbola.Frame.XDirection), Xyz(hyperbola.Frame.YDirection), hyperbola.MajorRadius, hyperbola.MinorRadius, t, true);
            case ParabolaCurve3D parabola:
                return Parabola(Xyz(parabola.Frame.Origin), Xyz(parabola.Frame.XDirection), Xyz(parabola.Frame.YDirection), parabola.FocalLength, t);
            case BSplineCurve3D spline:
                return Spline([.. spline.KnotSequence], spline.Degree, spline.IsPeriodic, [.. spline.InternalPoles().Select(Xyz)],
                              spline.IsRational ? spline.Weights : null, t);
            case BezierCurve3D bezier:
                return Spline(Kerf.Engine.Approximation.CurveOnSurfaceProof.CurveModel.BezierKnots(bezier.Degree), bezier.Degree, false,
                              [.. bezier.InternalPoles().Select(Xyz)], bezier.IsRational ? bezier.Weights : null, t);
            case OffsetCurve3D offset:
                {
                    (Fx[] p, Fx[] d) = Curve(offset.BasisCurve, t);
                    Fx[] v = Xyz(offset.Direction);
                    Fx[] n = [d[1] * v[2] - d[2] * v[1], d[2] * v[0] - d[0] * v[2], d[0] * v[1] - d[1] * v[0]];
                    Fx length = Fx.Sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
                    Fx offsetValue = Fx.Of(offset.Offset);
                    return ([p[0] + offsetValue * n[0] / length, p[1] + offsetValue * n[1] / length, p[2] + offsetValue * n[2] / length], []);
                }

            default:
                throw new NotSupportedException(curve.GetType().Name);
        }
    }

    public static (Fx[] P, Fx[] D) Curve(Curve2D curve, Fx t)
    {
        while (curve is TrimmedCurve2D trimmed)
        {
            curve = trimmed.BasisCurve;
        }

        switch (curve)
        {
            case LineCurve2D line:
                {
                    Fx[] o = [Fx.Of(line.Axis.Origin.X), Fx.Of(line.Axis.Origin.Y)], d = [Fx.Of(line.Axis.Direction.X), Fx.Of(line.Axis.Direction.Y)];
                    return ([o[0] + t * d[0], o[1] + t * d[1]], d);
                }

            case CircleCurve2D circle:
                return Conic(Xy(circle.Frame.Origin), Xy(circle.Frame.XDirection), Xy(circle.Frame.YDirection), circle.Radius, circle.Radius, t, false);
            case EllipseCurve2D ellipse:
                return Conic(Xy(ellipse.Frame.Origin), Xy(ellipse.Frame.XDirection), Xy(ellipse.Frame.YDirection), ellipse.MajorRadius, ellipse.MinorRadius, t, false);
            case ParabolaCurve2D parabola:
                return Parabola(Xy(parabola.Frame.Origin), Xy(parabola.Frame.XDirection), Xy(parabola.Frame.YDirection), parabola.FocalLength, t);
            case BSplineCurve2D spline:
                return Spline([.. spline.KnotSequence], spline.Degree, spline.IsPeriodic, [.. spline.InternalPoles().Select(p => new[] { Fx.Of(p.X), Fx.Of(p.Y) })],
                              spline.IsRational ? spline.Weights : null, t);
            case OffsetCurve2D offset:
                {
                    (Fx[] p, Fx[] d) = Curve(offset.BasisCurve, t);
                    Fx length = Fx.Sqrt(d[0] * d[0] + d[1] * d[1]);
                    Fx offsetValue = Fx.Of(offset.Offset);
                    return ([p[0] + offsetValue * d[1] / length, p[1] - offsetValue * d[0] / length], []);
                }

            default:
                throw new NotSupportedException(curve.GetType().Name);
        }
    }

    private static Fx[] Xy(Point2D p) => [Fx.Of(p.X), Fx.Of(p.Y)];

    private static Fx[] Xy(Direction2D d) => [Fx.Of(d.X), Fx.Of(d.Y)];

    private static (Fx[] P, Fx[] D) Conic(Fx[] o, Fx[] x, Fx[] y, double a, double b, Fx t, bool hyperbolic)
    {
        (Fx c, Fx s) = hyperbolic ? Fx.CoshSinh(t) : Fx.CosSin(t);
        Fx fa = Fx.Of(a), fb = Fx.Of(b);
        var p = new Fx[o.Length];
        var d = new Fx[o.Length];
        for (int k = 0; k < o.Length; k++)
        {
            p[k] = o[k] + fa * c * x[k] + fb * s * y[k];
            d[k] = (hyperbolic ? fa * s * x[k] : -(fa * s * x[k])) + fb * c * y[k];
        }

        return (p, d);
    }

    private static (Fx[] P, Fx[] D) Parabola(Fx[] o, Fx[] x, Fx[] y, double focal, Fx t)
    {
        var p = new Fx[o.Length];
        var d = new Fx[o.Length];
        Fx f4 = Fx.Of(4 * focal);
        for (int k = 0; k < o.Length; k++)
        {
            p[k] = o[k] + (t * t / f4) * x[k] + t * y[k];
            d[k] = (new Fx(t.N * 2) / f4) * x[k] + y[k];
        }

        return (p, d);
    }

    // ------------------------------------------------------------------------------------------------------------------
    // Surfaces: the point, ∂/∂u, ∂/∂v

    public static Fx[] Surface(Surface surface, Fx u, Fx v) => SurfaceWithDerivatives(surface, u, v).P;

    public static (Fx[] P, Fx[] Du, Fx[] Dv) SurfaceWithDerivatives(Surface surface, Fx u, Fx v)
    {
        while (surface is TrimmedSurface trimmed)
        {
            surface = trimmed.BasisSurface;
        }

        switch (surface)
        {
            case BSplineSurface spline:
                return SplineSurface(spline, u, v);
            case ExtrusionSurface extrusion:
                {
                    (Fx[] c, Fx[] dc) = Curve(extrusion.BasisCurve, u);
                    Fx[] d = Xyz(extrusion.Direction);
                    return ([c[0] + v * d[0], c[1] + v * d[1], c[2] + v * d[2]], dc, d);
                }

            case RevolutionSurface revolution:
                {
                    (Fx[] c, Fx[] dc) = Curve(revolution.BasisCurve, v);
                    Fx[] o = Xyz(revolution.Axis.Origin), a = Xyz(revolution.Axis.Direction);
                    Fx length = Fx.Sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
                    a = [a[0] / length, a[1] / length, a[2] / length];
                    (Fx cos, Fx sin) = Fx.CosSin(u);
                    Fx[] q = [c[0] - o[0], c[1] - o[1], c[2] - o[2]];
                    // Rodrigues: q·cos + (a × q)·sin + a·(a·q)·(1 − cos)
                    Fx[] Turn(Fx[] w, Fx cs, Fx sn, Fx vers) => Rodrigues(a, w, cs, sn, vers);
                    Fx[] turned = Turn(q, cos, sin, Fx.Of(1) - cos);
                    Fx[] du = Turn(q, -sin, cos, sin);   // d/du of cos, sin, 1 − cos
                    Fx[] dv = Turn(dc, cos, sin, Fx.Of(1) - cos);
                    return ([o[0] + turned[0], o[1] + turned[1], o[2] + turned[2]], du, dv);
                }

            case OffsetSurface offset:
                {
                    (Fx[] p, Fx[] du, Fx[] dv) = SurfaceWithDerivatives(offset.BasisSurface, u, v);
                    Fx[] n = [du[1] * dv[2] - du[2] * dv[1], du[2] * dv[0] - du[0] * dv[2], du[0] * dv[1] - du[1] * dv[0]];
                    Fx length = Fx.Sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
                    Fx d = Fx.Of(offset.Offset);
                    return ([p[0] + d * n[0] / length, p[1] + d * n[1] / length, p[2] + d * n[2] / length], [], []);
                }

            default:
                return Elementary((ElementarySurface)surface, u, v);
        }
    }

    private static Fx[] Rodrigues(Fx[] a, Fx[] w, Fx cos, Fx sin, Fx versine)
    {
        Fx[] cross = [a[1] * w[2] - a[2] * w[1], a[2] * w[0] - a[0] * w[2], a[0] * w[1] - a[1] * w[0]];
        Fx dot = a[0] * w[0] + a[1] * w[1] + a[2] * w[2];
        return [w[0] * cos + cross[0] * sin + a[0] * dot * versine, w[1] * cos + cross[1] * sin + a[1] * dot * versine,
                w[2] * cos + cross[2] * sin + a[2] * dot * versine];
    }

    private static (Fx[] P, Fx[] Du, Fx[] Dv) Elementary(ElementarySurface surface, Fx u, Fx v)
    {
        CoordinateSystem cs = surface.CoordinateSystem;
        Fx[] o = Xyz(cs.Origin), x = Xyz(cs.XDirection), y = Xyz(cs.YDirection), z = Xyz(cs.ZDirection);
        Fx zero = Fx.Of(0), one = Fx.Of(1);
        Fx a1, a2, a3, a1u, a2u, a1v, a2v, a3v;
        if (surface is PlaneSurface)
        {
            (a1, a2, a3, a1u, a2u, a1v, a2v, a3v) = (u, v, zero, one, zero, zero, one, zero);
        }
        else
        {
            (Fx cu, Fx su) = Fx.CosSin(u);
            Fx radius, radiusV;
            switch (surface)
            {
                case CylindricalSurface c:
                    (radius, radiusV, a3, a3v) = (Fx.Of(c.Radius), zero, v, one);
                    break;
                case ConicalSurface k:
                    {
                        Fx sa = Fx.Of(Math.Sin(k.SemiAngle.Radians)), ca = Fx.Of(Math.Cos(k.SemiAngle.Radians));
                        (radius, radiusV, a3, a3v) = (Fx.Of(k.ReferenceRadius) + v * sa, sa, v * ca, ca);
                        break;
                    }

                case SphericalSurface s:
                    {
                        (Fx cv, Fx sv) = Fx.CosSin(v);
                        Fx r = Fx.Of(s.Radius);
                        (radius, radiusV, a3, a3v) = (r * cv, -(r * sv), r * sv, r * cv);
                        break;
                    }

                default:
                    {
                        var t = (ToroidalSurface)surface;
                        (Fx cv, Fx sv) = Fx.CosSin(v);
                        Fx r = Fx.Of(t.MinorRadius);
                        (radius, radiusV, a3, a3v) = (Fx.Of(t.MajorRadius) + r * cv, -(r * sv), r * sv, r * cv);
                        break;
                    }
            }

            (a1, a2) = (radius * cu, radius * su);
            (a1u, a2u) = (-(radius * su), radius * cu);
            (a1v, a2v) = (radiusV * cu, radiusV * su);
        }

        Fx[] Combine(Fx b1, Fx b2, Fx b3) => [b1 * x[0] + b2 * y[0] + b3 * z[0], b1 * x[1] + b2 * y[1] + b3 * z[1], b1 * x[2] + b2 * y[2] + b3 * z[2]];
        Fx[] p = Combine(a1, a2, a3);
        return ([o[0] + p[0], o[1] + p[1], o[2] + p[2]], Combine(a1u, a2u, zero), Combine(a1v, a2v, a3v));
    }

    private static (Fx[] P, Fx[] Du, Fx[] Dv) SplineSurface(BSplineSurface s, Fx u, Fx v)
    {
        NCollection_Array2<Point3D> poles = s.InternalPoles();
        int nu = poles.ColLength(), nv = poles.RowLength();
        bool rational = s.IsURational || s.IsVRational;
        NCollection_Array2<double> weights = s.InternalWeightsArray();
        double[] uk = [.. s.UKnotSequence], vk = [.. s.VKnotSequence];
        int cu = uk.Length - s.UDegree - 1, cv = vk.Length - s.VDegree - 1;
        if (s.IsUPeriodic)
        {
            u = Period(uk, s.UDegree, cu, u);
        }

        if (s.IsVPeriodic)
        {
            v = Period(vk, s.VDegree, cv, v);
        }

        (int ju, Fx[] nu0, Fx[] du0) = Basis(uk, s.UDegree, cu, u);
        (int jv, Fx[] nv0, Fx[] dv0) = Basis(vk, s.VDegree, cv, v);
        var a = new Fx[4];
        var au = new Fx[4];
        var av = new Fx[4];
        for (int c = 0; c < 4; c++)
        {
            a[c] = au[c] = av[c] = Fx.Of(0);
        }

        for (int r = 0; r <= s.UDegree; r++)
        {
            int i = (ju - s.UDegree + r) % nu;
            for (int q = 0; q <= s.VDegree; q++)
            {
                int j = (jv - s.VDegree + q) % nv;
                Point3D p = poles.Value(poles.LowerRow() + i, poles.LowerCol() + j);
                Fx w = Fx.Of(rational ? weights.Value(weights.LowerRow() + i, weights.LowerCol() + j) : 1);
                Fx[] h = [Fx.Of(p.X) * w, Fx.Of(p.Y) * w, Fx.Of(p.Z) * w, w];
                for (int c = 0; c < 4; c++)
                {
                    a[c] += nu0[r] * nv0[q] * h[c];
                    au[c] += du0[r] * nv0[q] * h[c];
                    av[c] += nu0[r] * dv0[q] * h[c];
                }
            }
        }

        var point = new Fx[3];
        var pu = new Fx[3];
        var pv = new Fx[3];
        for (int c = 0; c < 3; c++)
        {
            point[c] = a[c] / a[3];
            pu[c] = (au[c] - point[c] * au[3]) / a[3];
            pv[c] = (av[c] - point[c] * av[3]) / a[3];
        }

        return (point, pu, pv);
    }
}
