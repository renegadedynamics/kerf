// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry.Adaptors;
using Kerf.Geometry;

namespace Kerf.Engine.Geometry.Conversion;

/// <summary>
/// The linear equation an analytic curve satisfies in its parameter, C'' = −K (C − O) + Constant (decision 2797): a line
/// and a parabola with K = 0, a circle and an ellipse with K = 1, a hyperbola with K = −1. A fit P then differs from it
/// by e with e'' = L(P) − K e, L(P) = P'' + K (P − O) − Constant a polynomial in the fit's own parameter, bounded by its
/// Bernstein coefficients, with nothing of the curve's to subdivide.
/// </summary>
internal sealed record CurveEquation(double K, double[] Origin, double[] Constant);

/// <summary>
/// The linear equation an elementary surface satisfies along one of its parameters, S'' = −K Π(S − O) + Constant, Π the
/// projection square to <see cref="Axis"/> where there is one (along a cylinder's, cone's, sphere's or torus's u) and the
/// identity otherwise (a sphere's v); along a torus's v, S_vv = −(S − O − R e(u)), the tube's centre circle
/// <see cref="Tube"/> (R, X, Y), e(u) = cos u X + sin u Y.
/// </summary>
internal sealed record SurfaceEquation(double K, Point3D Origin, Vector3D? Axis, Vector3D Constant, (double R, Vector3D X, Vector3D Y)? Tube);

/// <summary>A Bézier piece of a curve: its Bernstein form, homogeneous (each coefficient its weighted point, then its weight), over [A, B].</summary>
internal readonly record struct CurvePiece(double A, double B, BernsteinPatch Patch);

/// <summary>A Bézier patch of a surface, homogeneous, over [U0, U1] × [V0, V1].</summary>
internal readonly record struct SurfacePiece(double U0, double U1, double V0, double V1, BernsteinPatch Patch);

/// <summary>
/// The Bézier pieces of B-splines, by blossoming (decision 2797): the Bernstein coefficients of the span [a, b] of a
/// B-spline of degree p are its blossom at (a, …, a, b, …, b), each worked by de Boor's recursion with those arguments,
/// so every distinct knot is a break, whatever the curve's continuity there.
/// </summary>
internal static class BezierPieces
{
    /// <summary>The pieces of a B-spline of <paramref name="degree"/> with the full knot sequence <paramref name="flat"/> and
    /// homogeneous poles <paramref name="poles"/> (each <paramref name="stride"/> numbers).</summary>
    public static List<CurvePiece> Curve(int degree, IReadOnlyList<double> flat, double[] poles, int stride)
    {
        int p = degree, n = poles.Length / stride;
        if (flat.Count != n + p + 1)
        {
            throw Kerf.Engine.Foundation.KernelFaults.Marked(new KernelArgumentException("The knots don't match the poles.", nameof(flat)));
        }

        var pieces = new List<CurvePiece>();
        var args = new double[p];
        var local = new double[(p + 1) * stride];
        for (int k = p; k < n; k++)
        {
            double a = flat[k], b = flat[k + 1];
            if (!(b > a))
            {
                continue;
            }

            Array.Copy(poles, (k - p) * stride, local, 0, (p + 1) * stride);
            var c = new double[(p + 1) * stride];
            for (int j = 0; j <= p; j++)
            {
                for (int r = 0; r < p; r++)
                {
                    args[r] = r < p - j ? a : b;
                }
                Blossom(local, flat, k, p, args, stride, c.AsSpan(j * stride, stride));
            }
            pieces.Add(new CurvePiece(a, b, new BernsteinPatch(p, 0, stride, c)));
        }
        return pieces;
    }

    /// <summary>The patches of a B-spline surface: poles row by row in u, each row its v poles, homogeneous.</summary>
    public static List<SurfacePiece> Surface(int pu, IReadOnlyList<double> flatU, int pv, IReadOnlyList<double> flatV,
                                             double[] poles, int nu, int nv, int stride)
    {
        if (flatU.Count != nu + pu + 1 || flatV.Count != nv + pv + 1 || poles.Length != nu * nv * stride)
        {
            throw Kerf.Engine.Foundation.KernelFaults.Marked(new KernelArgumentException("The knots don't match the poles.", nameof(poles)));
        }

        var pieces = new List<SurfacePiece>();
        var argsU = new double[pu];
        var argsV = new double[pv];
        var localU = new double[(pu + 1) * stride];
        var localV = new double[(pv + 1) * stride];
        for (int ku = pu; ku < nu; ku++)
        {
            double u0 = flatU[ku], u1 = flatU[ku + 1];
            if (!(u1 > u0))
            {
                continue;
            }

            for (int kv = pv; kv < nv; kv++)
            {
                double v0 = flatV[kv], v1 = flatV[kv + 1];
                if (!(v1 > v0))
                {
                    continue;
                }

                // Each column's u coefficients, then each of those rows' v coefficients
                var mid = new double[(pu + 1) * (pv + 1) * stride];
                for (int jj = 0; jj <= pv; jj++)
                {
                    for (int r = 0; r <= pu; r++)
                    {
                        Array.Copy(poles, ((ku - pu + r) * nv + (kv - pv + jj)) * stride, localU, r * stride, stride);
                    }
                    for (int a = 0; a <= pu; a++)
                    {
                        for (int r = 0; r < pu; r++)
                        {
                            argsU[r] = r < pu - a ? u0 : u1;
                        }
                        Blossom(localU, flatU, ku, pu, argsU, stride, mid.AsSpan((a * (pv + 1) + jj) * stride, stride));
                    }
                }

                var c = new double[mid.Length];
                for (int a = 0; a <= pu; a++)
                {
                    Array.Copy(mid, a * (pv + 1) * stride, localV, 0, (pv + 1) * stride);
                    for (int b = 0; b <= pv; b++)
                    {
                        for (int r = 0; r < pv; r++)
                        {
                            argsV[r] = r < pv - b ? v0 : v1;
                        }
                        Blossom(localV, flatV, kv, pv, argsV, stride, c.AsSpan((a * (pv + 1) + b) * stride, stride));
                    }
                }
                pieces.Add(new SurfacePiece(u0, u1, v0, v1, new BernsteinPatch(pu, pv, stride, c)));
            }
        }
        return pieces;
    }

    // de Boor's recursion with arguments of its own at each level: the blossom of span k at args, from that span's p + 1
    // poles (local, row r the pole k - p + r)
    private static void Blossom(double[] local, IReadOnlyList<double> u, int k, int p, double[] args, int stride, Span<double> into)
    {
        var d = (double[])local.Clone();
        for (int r = 1; r <= p; r++)
        {
            double t = args[r - 1];
            for (int i = k; i >= k - p + r; i--)
            {
                double ui = u[i], uj = u[i + p + 1 - r];
                double alpha = (t - ui) / (uj - ui);
                int row = (i - (k - p)) * stride;
                for (int m = 0; m < stride; m++)
                {
                    d[row + m] = (1 - alpha) * d[row - stride + m] + alpha * d[row + m];
                }
            }
        }
        d.AsSpan(p * stride, stride).CopyTo(into);
    }

    /// <summary>The pieces of a 3D B-spline, homogeneous (stride 4), or null where it is evaluated by another form.</summary>
    public static List<CurvePiece>? Of(BSplineCurve3D curve)
    {
        if (curve.HasEvalRepresentation)
        {
            return null;
        }

        BSplineCurve3D c = curve;
        if (c.IsPeriodic)
        {
            c = (BSplineCurve3D)curve.Copy();
            c.SetNotPeriodic();
        }

        int n = c.ControlPointCount;
        var poles = new double[n * 4];
        for (int i = 0; i < n; i++)
        {
            Point3D p = c.Pole(i + 1);
            double w = c.IsRational ? c.Weight(i + 1) : 1;
            (poles[4 * i], poles[4 * i + 1], poles[4 * i + 2], poles[4 * i + 3]) = (w * p.X, w * p.Y, w * p.Z, w);
        }
        return Curve(c.Degree, c.KnotSequence, poles, 4);
    }

    /// <summary>The pieces of a 2D B-spline, homogeneous (stride 3), or null where it is evaluated by another form.</summary>
    public static List<CurvePiece>? Of(BSplineCurve2D curve)
    {
        if (curve.HasEvalRepresentation)
        {
            return null;
        }

        BSplineCurve2D c = curve;
        if (c.IsPeriodic)
        {
            c = (BSplineCurve2D)curve.Copy();
            c.SetNotPeriodic();
        }

        int n = c.ControlPointCount;
        var poles = new double[n * 3];
        for (int i = 0; i < n; i++)
        {
            Point2D p = c.Pole(i + 1);
            double w = c.IsRational ? c.Weight(i + 1) : 1;
            (poles[3 * i], poles[3 * i + 1], poles[3 * i + 2]) = (w * p.X, w * p.Y, w);
        }
        return Curve(c.Degree, c.KnotSequence, poles, 3);
    }

    /// <summary>The one piece of a 3D Bézier curve, over [0, 1].</summary>
    public static List<CurvePiece>? Of(BezierCurve3D curve)
    {
        if (curve.HasEvalRepresentation)
        {
            return null;
        }

        int n = curve.ControlPointCount;
        var c = new double[n * 4];
        for (int i = 0; i < n; i++)
        {
            Point3D p = curve.Pole(i + 1);
            double w = curve.IsRational ? curve.Weight(i + 1) : 1;
            (c[4 * i], c[4 * i + 1], c[4 * i + 2], c[4 * i + 3]) = (w * p.X, w * p.Y, w * p.Z, w);
        }
        return [new CurvePiece(0, 1, new BernsteinPatch(n - 1, 0, 4, c))];
    }

    /// <summary>The one piece of a 2D Bézier curve, over [0, 1].</summary>
    public static List<CurvePiece>? Of(BezierCurve2D curve)
    {
        if (curve.HasEvalRepresentation)
        {
            return null;
        }

        int n = curve.ControlPointCount;
        var c = new double[n * 3];
        for (int i = 0; i < n; i++)
        {
            Point2D p = curve.Pole(i + 1);
            double w = curve.IsRational ? curve.Weight(i + 1) : 1;
            (c[3 * i], c[3 * i + 1], c[3 * i + 2]) = (w * p.X, w * p.Y, w);
        }
        return [new CurvePiece(0, 1, new BernsteinPatch(n - 1, 0, 3, c))];
    }

    /// <summary>The patches of a B-spline surface, homogeneous (stride 4), or null where it is evaluated by another form.</summary>
    public static List<SurfacePiece>? Of(BSplineSurface surface)
    {
        if (surface.HasEvalRepresentation)
        {
            return null;
        }

        BSplineSurface s = surface;
        if (s.IsUPeriodic)
        {
            s = s.WithUNonPeriodic();
        }
        if (s.IsVPeriodic)
        {
            s = s.WithVNonPeriodic();
        }

        int nu = s.UControlPointCount, nv = s.VControlPointCount;
        bool rational = s.IsURational || s.IsVRational;
        var poles = new double[nu * nv * 4];
        for (int i = 0; i < nu; i++)
        {
            for (int j = 0; j < nv; j++)
            {
                Point3D p = s.Pole(i + 1, j + 1);
                double w = rational ? s.Weight(i + 1, j + 1) : 1;
                int at = (i * nv + j) * 4;
                (poles[at], poles[at + 1], poles[at + 2], poles[at + 3]) = (w * p.X, w * p.Y, w * p.Z, w);
            }
        }
        return Surface(s.UDegree, s.UKnotSequence, s.VDegree, s.VKnotSequence, poles, nu, nv, 4);
    }

    /// <summary>The one patch of a Bézier surface, over the unit square.</summary>
    public static List<SurfacePiece>? Of(BezierSurface surface)
    {
        if (surface.HasEvalRepresentation)
        {
            return null;
        }

        int nu = surface.UControlPointCount, nv = surface.VControlPointCount;
        var c = new double[nu * nv * 4];
        for (int i = 0; i < nu; i++)
        {
            for (int j = 0; j < nv; j++)
            {
                Point3D p = surface.Pole(i + 1, j + 1);
                double w = surface.Weight(i + 1, j + 1);
                int at = (i * nv + j) * 4;
                (c[at], c[at + 1], c[at + 2], c[at + 3]) = (w * p.X, w * p.Y, w * p.Z, w);
            }
        }
        return [new SurfacePiece(0, 1, 0, 1, new BernsteinPatch(nu - 1, nv - 1, 4, c))];
    }

    /// <summary>Whether every weight of the pieces is exactly 1.</summary>
    public static bool ArePolynomial(IEnumerable<BernsteinPatch> patches)
    {
        foreach (var p in patches)
        {
            int w = p.Stride - 1;
            for (int c = w; c < p.C.Length; c += p.Stride)
            {
                if (p.C[c] != 1)
                {
                    return false;
                }
            }
        }
        return true;
    }

    /// <summary>The largest size of any coordinate of the pieces' points: the scale their rounding is measured against.</summary>
    public static double Scale(IEnumerable<BernsteinPatch> patches)
    {
        double s = 0;
        foreach (var p in patches)
        {
            int dim = p.Stride - 1;
            for (int c = 0; c < p.C.Length; c += p.Stride)
            {
                double w = p.C[c + dim];
                for (int m = 0; m < dim; m++)
                {
                    s = Math.Max(s, Math.Abs(p.C[c + m] / w));
                }
            }
        }
        return s;
    }
}

/// <summary>
/// Proved bounds on a patch's derivatives (decision 2797), from its Bernstein form: a polynomial's derivative is one of
/// degree one lower whose coefficients bound it, and a rational one's follow from its numerator's and weight's by the
/// quotient rule (N = wC, so C' = (N' − C w') / w and so on), with C's own size bounded about a point of it. Over part of a
/// piece, the derivatives are taken of the whole piece and then cut to the part: cut first, a short part's coefficients
/// differ by less than their rounding, and their differences say nothing (a cubic's second derivative came out 0, its
/// third 4e10, over an interval 2e-9 long). Each piece's derivatives are worked once and kept with it.
/// </summary>
internal static class PatchBounds
{
    // A piece's numerator (its weighted points) and weight, and their derivatives: for a curve, up to the third; for a
    // surface, u, v, uu, uv and vv. The weight's are null for a polynomial piece
    private sealed class Derivatives
    {
        public Derivatives(BernsteinPatch patch)
        {
            int dim = patch.Stride - 1;
            Polynomial = BezierPieces.ArePolynomial([patch]);
            var n = patch.Part(0, dim);
            var w = patch.Part(dim, 1);
            if (patch.Nv == 0)
            {
                N = [n, .. Successive(n)];
                W = [w, .. Successive(w)];
            }
            else
            {
                N = Partials(n);
                W = Partials(w);
            }
        }

        public bool Polynomial { get; }

        public BernsteinPatch[] N { get; }

        // The patch and its partial derivatives: u, v, uu, uv, vv, uuu, uuv, uvv and vvv
        private static BernsteinPatch[] Partials(BernsteinPatch p)
        {
            BernsteinPatch u = p.DerivativeU(), v = p.DerivativeV(), uu = u.DerivativeU(), uv = u.DerivativeV(), vv = v.DerivativeV();
            return [p, u, v, uu, uv, vv, uu.DerivativeU(), uu.DerivativeV(), uv.DerivativeV(), vv.DerivativeV()];
        }

        // The first four derivatives in u
        private static BernsteinPatch[] Successive(BernsteinPatch p)
        {
            var d = new BernsteinPatch[4];
            for (int k = 0; k < 4; k++)
            {
                p = d[k] = p.DerivativeU();
            }
            return d;
        }

        public BernsteinPatch[] W { get; }
    }

    private static readonly System.Runtime.CompilerServices.ConditionalWeakTable<BernsteinPatch, Derivatives> Cache = new();

    /// <summary>
    /// A polynomial curve piece's derivative of <paramref name="order"/> (up to 4) at <paramref name="s"/> of its unit
    /// interval, the piece written over an interval <paramref name="length"/> long, into <paramref name="into"/>; false for
    /// a rational piece.
    /// </summary>
    public static bool Derivative(BernsteinPatch piece, int order, double s, double length, Span<double> into)
    {
        Derivatives d = Cache.GetValue(piece, p => new Derivatives(p));
        if (!d.Polynomial || order > 4)
        {
            return false;
        }

        BernsteinPatch n = d.N[order];
        Span<double> at = stackalloc double[n.Stride];
        n.Evaluate(s, 0, at);
        double scale = Math.Pow(length, -order);
        for (int m = 0; m < n.Stride; m++)
        {
            into[m] = at[m] * scale;
        }
        return true;
    }

    // The size bound of derivative k of the numerator about the point o (N − w o), and of the weight's, over the part
    private static (double N, double W) Sizes(Derivatives d, int k, Func<BernsteinPatch, BernsteinPatch> cut, ReadOnlySpan<double> o)
    {
        BernsteinPatch n = cut(d.N[k]);
        if (d.Polynomial)
        {
            return (n.MaxNorm(n.Stride), 0);
        }

        BernsteinPatch w = cut(d.W[k]);
        int dim = n.Stride;
        double largest = 0;
        for (int c = 0; c < w.C.Length; c++)
        {
            double sq = 0;
            for (int m = 0; m < dim; m++)
            {
                double x = n.C[c * dim + m] - w.C[c] * o[m];
                sq += x * x;
            }
            largest = Math.Max(largest, sq);
        }
        return (Math.Sqrt(largest), w.MaxAbs(0));
    }

    /// <summary>
    /// A bound on L(P) = P'' + K (P − O) − Constant over the part [<paramref name="s0"/>, <paramref name="s1"/>] of a
    /// polynomial curve piece written over an interval <paramref name="length"/> long; null for a rational piece.
    /// </summary>
    public static double? Equation(BernsteinPatch piece, double s0, double s1, double length, CurveEquation equation)
    {
        Derivatives d = Cache.GetValue(piece, p => new Derivatives(p));
        if (!d.Polynomial)
        {
            return null;
        }

        BernsteinPatch p0 = d.N[0].RestrictU(s0, s1), p2 = d.N[2].RestrictU(s0, s1).ElevatedU(2);
        int dim = p0.Stride, cells = p0.C.Length / dim;
        double scale = 1 / (length * length), largest = 0;
        for (int c = 0; c < cells; c++)
        {
            double sq = 0;
            for (int m = 0; m < dim; m++)
            {
                double l = p2.C[c * dim + m] * scale + equation.K * (p0.C[c * dim + m] - equation.Origin[m]) - equation.Constant[m];
                sq += l * l;
            }
            largest = Math.Max(largest, sq);
        }
        return Math.Sqrt(largest);
    }

    /// <summary>
    /// A bound on L(P) = P_uu + K Π(P − O) − Constant (or the same along v) over the part [u0, u1] by [v0, v1] of a
    /// polynomial surface patch written over a box <paramref name="hu"/> by <paramref name="hv"/>; along a torus's v,
    /// P_vv + P − O − R e(u), bounded at the part's middle u and by the u derivative's bound and R across it. Null for a
    /// rational patch.
    /// </summary>
    public static double? Equation(BernsteinPatch patch, double u0, double u1, double v0, double v1, double hu, double hv,
                                   bool inU, SurfaceEquation equation, double uMiddle)
    {
        Derivatives d = Cache.GetValue(patch, p => new Derivatives(p));
        if (!d.Polynomial)
        {
            return null;
        }

        BernsteinPatch Cut(BernsteinPatch p) => p.RestrictU(u0, u1).RestrictV(v0, v1);
        BernsteinPatch p0 = Cut(d.N[0]);
        BernsteinPatch second = inU ? Cut(d.N[3]).ElevatedU(2) : Cut(d.N[5]).ElevatedV(2);
        double scale = inU ? 1 / (hu * hu) : 1 / (hv * hv);
        int cells = p0.C.Length / 3;
        var l = new double[p0.C.Length];
        Vector3D? axis = equation.Axis;
        for (int c = 0; c < cells; c++)
        {
            var q = new Vector3D(p0.C[3 * c] - equation.Origin.X, p0.C[3 * c + 1] - equation.Origin.Y, p0.C[3 * c + 2] - equation.Origin.Z);
            if (axis is { } a)
            {
                q -= a * q.Dot(a);
            }
            l[3 * c] = second.C[3 * c] * scale + equation.K * q.X - equation.Constant.X;
            l[3 * c + 1] = second.C[3 * c + 1] * scale + equation.K * q.Y - equation.Constant.Y;
            l[3 * c + 2] = second.C[3 * c + 2] * scale + equation.K * q.Z - equation.Constant.Z;
        }
        var lp = new BernsteinPatch(p0.Nu, p0.Nv, 3, l);
        if (equation.Tube is not { } tube)
        {
            return lp.MaxNorm(3);
        }

        // f(u, v) = A − R e(u), by Taylor in u about the part's middle uc, in the part's own unit s (u = uc + w (s − 1/2),
        // w its width): each derivative there a polynomial in v less a constant, R w^k e^(k)(uc), up to the patch's degree
        // in u, past which A's vanish, so that the remainder is e's alone, R w^K / (2^K K!). The true f and its
        // derivatives are near nought where the fit follows the torus, which only a bound that subtracts e's own
        // derivatives sees (a bound of A_uu's and R's sum took 5,271 halvings at 1e-6; to the fourth, 1,023; this, 27)
        double w = (u1 - u0) * hu;
        Vector3D e = tube.X * Math.Cos(uMiddle) + tube.Y * Math.Sin(uMiddle), de = tube.Y * Math.Cos(uMiddle) - tube.X * Math.Sin(uMiddle);
        Vector3D[] derivatives = [e, de, -e, -de];
        double total = 0, factor = 1, power = 1;
        BernsteinPatch dk = lp;
        for (int k = 0; k <= lp.Nu; k++)
        {
            total += Furthest(dk.RestrictU(0.5, 0.5), derivatives[k % 4] * (tube.R * power)) * factor;
            dk = dk.DerivativeU();
            power *= w;
            factor /= 2 * (k + 1);
        }
        // past the patch's degree in u its derivatives vanish: what's left is e's own, R w^K / (2^K K!)
        return total + tube.R * power * factor;
    }

    // The largest distance of a patch's coefficients from a point
    private static double Furthest(BernsteinPatch patch, Vector3D point)
    {
        double far = 0;
        for (int c = 0; c < patch.C.Length; c += 3)
        {
            far = Math.Max(far, new Vector3D(patch.C[c] - point.X, patch.C[c + 1] - point.Y, patch.C[c + 2] - point.Z).Magnitude);
        }
        return far;
    }

    /// <summary>
    /// Bounds on the sizes of C's first four derivatives (into <paramref name="sup"/>[1..4]) of a homogeneous curve
    /// piece, written over an interval <paramref name="length"/> long, over the part [<paramref name="s0"/>,
    /// <paramref name="s1"/>] of its unit interval.
    /// </summary>
    public static void Curve(BernsteinPatch piece, double s0, double s1, double length, Span<double> sup)
    {
        Derivatives d = Cache.GetValue(piece, p => new Derivatives(p));
        BernsteinPatch Cut(BernsteinPatch p) => p.RestrictU(s0, s1);
        int dim = piece.Stride - 1;
        Span<double> at = stackalloc double[piece.Stride];
        piece.Evaluate(s0, 0, at);
        Span<double> o = stackalloc double[dim];
        for (int m = 0; m < dim; m++)
        {
            o[m] = at[m] / at[dim];
        }

        double c1, c2, c3, c4;
        if (d.Polynomial)
        {
            (c1, c2, c3, c4) = (Sizes(d, 1, Cut, o).N, Sizes(d, 2, Cut, o).N, Sizes(d, 3, Cut, o).N, Sizes(d, 4, Cut, o).N);
        }
        else
        {
            double wmin = Cut(d.W[0]).Min(0);
            if (!(wmin > 0))
            {
                sup[1..5].Fill(double.PositiveInfinity);
                return;
            }

            var (n0, _) = Sizes(d, 0, Cut, o);
            var (n1, m1) = Sizes(d, 1, Cut, o);
            var (n2, m2) = Sizes(d, 2, Cut, o);
            var (n3, m3) = Sizes(d, 3, Cut, o);
            var (n4, m4) = Sizes(d, 4, Cut, o);
            double c0 = n0 / wmin;
            c1 = (n1 + c0 * m1) / wmin;
            c2 = (n2 + 2 * c1 * m1 + c0 * m2) / wmin;
            c3 = (n3 + 3 * c2 * m1 + 3 * c1 * m2 + c0 * m3) / wmin;
            c4 = (n4 + 4 * c3 * m1 + 6 * c2 * m2 + 4 * c1 * m3 + c0 * m4) / wmin;
        }
        sup[1] = c1 / length;
        sup[2] = c2 / (length * length);
        sup[3] = c3 / (length * length * length);
        sup[4] = c4 / (length * length * length * length);
    }

    /// <summary>
    /// Bounds on the sizes of Su, Sv, Suu, Suv, Svv and, for a polynomial patch, Suuu, Suuv, Suvv and Svvv (into
    /// <paramref name="sup"/>[0..8], the third infinite for a rational patch) of a homogeneous surface patch,
    /// written over a box <paramref name="hu"/> by <paramref name="hv"/>, over the part [u0, u1] by [v0, v1] of its unit
    /// square.
    /// </summary>
    public static void Surface(BernsteinPatch patch, double u0, double u1, double v0, double v1, double hu, double hv, Span<double> sup,
                               bool second = true)
    {
        Derivatives d = Cache.GetValue(patch, p => new Derivatives(p));
        BernsteinPatch Cut(BernsteinPatch p) => p.RestrictU(u0, u1).RestrictV(v0, v1);
        int dim = patch.Stride - 1;
        Span<double> at = stackalloc double[patch.Stride];
        patch.Evaluate(u0, v0, at);
        Span<double> o = stackalloc double[dim];
        for (int m = 0; m < dim; m++)
        {
            o[m] = at[m] / at[dim];
        }

        double su, sv, suu, suv, svv;
        if (d.Polynomial)
        {
            // only the third where that's all that's asked: each is a patch cut to the part
            (su, sv, suu, suv, svv) = second
                ? (Sizes(d, 1, Cut, o).N, Sizes(d, 2, Cut, o).N, Sizes(d, 3, Cut, o).N, Sizes(d, 4, Cut, o).N, Sizes(d, 5, Cut, o).N)
                : (double.PositiveInfinity, double.PositiveInfinity, double.PositiveInfinity, double.PositiveInfinity, double.PositiveInfinity);
            sup[5] = Sizes(d, 6, Cut, o).N / (hu * hu * hu);
            sup[6] = Sizes(d, 7, Cut, o).N / (hu * hu * hv);
            sup[7] = Sizes(d, 8, Cut, o).N / (hu * hv * hv);
            sup[8] = Sizes(d, 9, Cut, o).N / (hv * hv * hv);
        }
        else
        {
            double wmin = Cut(d.W[0]).Min(0);
            sup[5..9].Fill(double.PositiveInfinity);
            if (!(wmin > 0))
            {
                sup[..5].Fill(double.PositiveInfinity);
                return;
            }

            var (n0, _) = Sizes(d, 0, Cut, o);
            var (nu, mu) = Sizes(d, 1, Cut, o);
            var (nv, mv) = Sizes(d, 2, Cut, o);
            var (nuu, muu) = Sizes(d, 3, Cut, o);
            var (nuv, muv) = Sizes(d, 4, Cut, o);
            var (nvv, mvv) = Sizes(d, 5, Cut, o);
            double s0 = n0 / wmin;
            su = (nu + s0 * mu) / wmin;
            sv = (nv + s0 * mv) / wmin;
            suu = (nuu + 2 * su * mu + s0 * muu) / wmin;
            svv = (nvv + 2 * sv * mv + s0 * mvv) / wmin;
            suv = (nuv + su * mv + sv * mu + s0 * muv) / wmin;
        }
        sup[0] = su / hu;
        sup[1] = sv / hv;
        sup[2] = suu / (hu * hu);
        sup[3] = suv / (hu * hv);
        sup[4] = svv / (hv * hv);
    }
}

/// <summary>
/// A curve whose distance from a fit is to be proved (decision 2797): its value, and where it has one its exact
/// Bernstein form, or else proved bounds on its derivatives over an interval; infinite bounds where it has none.
/// </summary>
internal abstract class CurveSource
{
    protected CurveSource(int dim) => Dim = dim;

    /// <summary>2 or 3.</summary>
    public int Dim { get; }

    /// <summary>The curve in Bézier pieces, homogeneous, where its form is one; null otherwise.</summary>
    public List<CurvePiece>? Exact { get; protected init; }

    /// <summary>
    /// Twice the largest difference found between <see cref="Exact"/> and the adaptor's own points where they were
    /// compared: the adaptor's rounding, which a bound proved of the pieces is widened by.
    /// </summary>
    public double Mismatch { get; private set; }

    /// <summary>Its point at <paramref name="t"/>, into <paramref name="into"/>.</summary>
    public abstract void Value(double t, Span<double> into);

    /// <summary>Its derivative of <paramref name="order"/> at <paramref name="t"/>, into <paramref name="into"/>.</summary>
    public abstract void Derivative(double t, int order, Span<double> into);

    /// <summary>Bounds on the sizes of its first four derivatives over [<paramref name="t0"/>, <paramref name="t1"/>], into sup[1..4]; infinite where unknown.</summary>
    public virtual void Bound(double t0, double t1, Span<double> sup)
    {
        if (Exact is { } pieces && pieces[0].A <= t0 && t1 <= pieces[^1].B)
        {
            sup[1..5].Clear();
            Span<double> one = stackalloc double[5];
            for (int i = First(pieces, t0); i < pieces.Count && pieces[i].A <= t1; i++)
            {
                CurvePiece piece = pieces[i];
                double a = Math.Max(piece.A, t0), b = Math.Min(piece.B, t1);
                if (!(b > a) && !(piece.A <= t0 && t1 <= piece.B))
                {
                    continue;
                }

                double h = piece.B - piece.A;
                PatchBounds.Curve(piece.Patch, Math.Clamp((a - piece.A) / h, 0, 1), Math.Clamp((b - piece.A) / h, 0, 1), h, one);
                for (int k = 1; k <= 4; k++)
                {
                    sup[k] = Math.Max(sup[k], one[k]);
                }
            }
            return;
        }

        sup[1..5].Fill(double.PositiveInfinity);
    }

    // The first of the sorted pieces that reaches t
    private static int First(List<CurvePiece> pieces, double t)
    {
        int lo = 0, hi = pieces.Count - 1;
        while (lo < hi)
        {
            int m = (lo + hi) / 2;
            if (pieces[m].B < t)
            {
                lo = m + 1;
            }
            else
            {
                hi = m;
            }
        }
        return lo;
    }

    /// <summary>The parameters where its bounds' pieces change, within [<paramref name="a"/>, <paramref name="b"/>].</summary>
    public virtual IEnumerable<double> Breaks(double a, double b) =>
        Exact is { } pieces ? pieces.SelectMany(p => new[] { p.A, p.B }).Where(t => t > a && t < b) : [];

    /// <summary>
    /// A box holding the curve over [<paramref name="t0"/>, <paramref name="t1"/>], into lo and hi; false where none is known.
    /// </summary>
    public virtual bool Box(double t0, double t1, Span<double> lo, Span<double> hi)
    {
        // Past the pieces the curve is its end piece carried on, which their poles don't hold (decision 2683): none known,
        // as Bound says, where clamping to the pieces left that part out
        if (Exact is not { } pieces || !(pieces[0].A <= t0 && t1 <= pieces[^1].B))
        {
            return false;
        }

        lo.Fill(double.PositiveInfinity);
        hi.Fill(double.NegativeInfinity);
        foreach (var piece in pieces)
        {
            double a = Math.Max(piece.A, t0), b = Math.Min(piece.B, t1);
            if (!(b >= a))
            {
                continue;
            }

            var part = Restrict(piece, a, b);
            for (int c = 0; c < part.C.Length; c += part.Stride)
            {
                double w = part.C[c + Dim];
                if (!(w > 0))
                {
                    return false;
                }
                for (int m = 0; m < Dim; m++)
                {
                    lo[m] = Math.Min(lo[m], part.C[c + m] / w);
                    hi[m] = Math.Max(hi[m], part.C[c + m] / w);
                }
            }
        }
        return true;
    }

    /// <summary>
    /// The furthest the curve gets from the line through <paramref name="origin"/> along the unit <paramref name="axis"/>
    /// over [<paramref name="t0"/>, <paramref name="t1"/>]; infinite where unknown.
    /// </summary>
    public virtual double FurthestFromAxis(double t0, double t1, Point3D origin, Vector3D axis)
    {
        if (Exact is not { } pieces || Dim != 3 || !(pieces[0].A <= t0 && t1 <= pieces[^1].B))
        {
            // Past the pieces, unknown, as in Box (decision 2683)
            return double.PositiveInfinity;
        }

        double far = 0;
        foreach (var piece in pieces)
        {
            double a = Math.Max(piece.A, t0), b = Math.Min(piece.B, t1);
            if (!(b >= a))
            {
                continue;
            }

            var part = Restrict(piece, a, b);
            for (int c = 0; c < part.C.Length; c += 4)
            {
                double w = part.C[c + 3];
                if (!(w > 0))
                {
                    return double.PositiveInfinity;
                }
                var d = new Vector3D(part.C[c] / w - origin.X, part.C[c + 1] / w - origin.Y, part.C[c + 2] / w - origin.Z);
                far = Math.Max(far, d.Cross(axis).Magnitude);
            }
        }
        return far;
    }

    /// <summary>A piece written over [<paramref name="a"/>, <paramref name="b"/>] within its own interval.</summary>
    public static BernsteinPatch Restrict(CurvePiece piece, double a, double b)
    {
        double h = piece.B - piece.A;
        return piece.Patch.RestrictU(Math.Clamp((a - piece.A) / h, 0, 1), Math.Clamp((b - piece.A) / h, 0, 1));
    }

    /// <summary>The source for a 3D curve adaptor.</summary>
    public static CurveSource Of(CurveAdaptorBase curve) => Of(new View3(curve));

    /// <summary>The source for a 2D curve adaptor.</summary>
    public static CurveSource Of(Curve2DAdaptorBase curve) => Of(new View2(curve));

    private static CurveSource Of(View view)
    {
        try
        {
            if (view.OnSurface() is { } onSurface)
            {
                return onSurface;
            }

            CurveKind kind = view.Kind();
            CurveSource source = kind switch
            {
                CurveKind.BSplineCurve or CurveKind.BezierCurve => view.Pieces() is { } pieces ? new Pieced(view, Covering(pieces, view)) : new Unbounded(view),
                CurveKind.Line or CurveKind.Circle or CurveKind.Ellipse or CurveKind.Parabola or CurveKind.Hyperbola => new Analytic(view, kind),
                CurveKind.OffsetCurve => view.Offset() ?? (CurveSource)new Unbounded(view),
                _ => new Unbounded(view),
            };
            if (!source.Confirmed(view))
            {
                return new Unbounded(view);
            }
            if (source is Analytic && double.IsFinite(view.First()) && double.IsFinite(view.Last()))
            {
                source.Equation = Equate(view, kind);
            }
            return source;
        }
        catch (Exception e) when (Refusal.IsFailure(e))
        {
            // a form or derivative the adaptor can't give: nothing confirmed, so nothing claimed
            return new Unbounded(view);
        }
    }

    // A periodic curve's pieces repeated a period on either side as far as its adaptor's range reaches past them (an edge
    // trimmed across the seam of a periodic B-spline), each a copy moved by the period
    private static List<CurvePiece> Covering(List<CurvePiece> pieces, View view)
    {
        double first = view.First(), last = view.Last();
        if (pieces.Count == 0 || (pieces[0].A <= first && last <= pieces[^1].B) || view.Period() is not { } period || !(period > 0))
        {
            return pieces;
        }

        double a = pieces[0].A, b = pieces[^1].B;
        int before = (int)Math.Ceiling((a - first) / period), after = (int)Math.Ceiling((last - b) / period);
        if (before + after > 64)
        {
            return pieces;
        }

        var covering = new List<CurvePiece>();
        for (int k = -Math.Max(before, 0); k <= Math.Max(after, 0); k++)
        {
            covering.AddRange(pieces.Select(p => new CurvePiece(p.A + k * period, p.B + k * period, p.Patch)));
        }
        return covering;
    }

    // Whether what this source says of the curve holds where it can be checked: its pieces give the adaptor's points, and
    // its bounds hold at a few parameters (the forms' conventions taken from the adaptor, not assumed)
    private bool Confirmed(View view)
    {
        double a = view.First(), b = view.Last();
        if (!double.IsFinite(a) || !double.IsFinite(b))
        {
            return false;
        }

        Span<double> p = stackalloc double[Dim];
        Span<double> q = stackalloc double[Dim + 1];
        Span<double> sup = stackalloc double[5];
        foreach (double s in (ReadOnlySpan<double>)[0.0, 0.31, 0.5, 0.77, 1.0])
        {
            double t = a + (b - a) * s;
            view.Value(t, p);
            double scale = 1;
            for (int m = 0; m < Dim; m++)
            {
                scale = Math.Max(scale, Math.Abs(p[m]));
            }

            if (Exact is { } pieces)
            {
                var piece = pieces.FirstOrDefault(x => x.A <= t && t <= x.B);
                if (piece.Patch is null)
                {
                    return false;
                }

                piece.Patch.Evaluate((t - piece.A) / (piece.B - piece.A), 0, q);
                double sq = 0;
                for (int m = 0; m < Dim; m++)
                {
                    double d = q[m] / q[Dim] - p[m];
                    sq += d * d;
                }
                // the adaptor's own evaluation (a cached power basis) loses digits at a high degree that de Casteljau
                // keeps: up to 1e-8 of a curve's size at degree 25. A wrong form (another parametrization, a placement
                // not applied) is far off; what's found is added to every bound proved of it
                double off = Math.Sqrt(sq);
                if (!(off <= 1e-7 * scale))
                {
                    return false;
                }
                Mismatch = Math.Max(Mismatch, 2 * off);
            }
            else
            {
                // either side of t, unclamped: at a knot, or an end that is one, the adaptor's derivative is one side's,
                // which a bound over the other side alone needn't hold (an offset's second derivative jumps where its
                // basis's third does)
                double h = Math.Max(1e-9 * (1 + Math.Abs(t)), 1e-9 * (b - a));
                Bound(t - h, t + h, sup);
                for (int k = 1; k <= 2; k++)
                {
                    if (double.IsPositiveInfinity(sup[k]))
                    {
                        continue;
                    }

                    double length = view.DerivativeLength(t, k);
                    if (!(length <= sup[k] * (1 + 1e-6) + 1e-9 * scale))
                    {
                        return false;
                    }
                }
            }
        }
        return true;
    }

    // What is read of the curve through either adaptor
    private abstract class View
    {
        public abstract int Dim { get; }
        public abstract CurveKind Kind();
        public abstract double First();
        public abstract double Last();
        public abstract void Value(double t, Span<double> into);
        public abstract void Derivative(double t, int order, Span<double> into);
        public double DerivativeLength(double t, int order)
        {
            Span<double> d = stackalloc double[Dim];
            Derivative(t, order, d);
            double sq = 0;
            foreach (double x in d)
            {
                sq += x * x;
            }
            return Math.Sqrt(sq);
        }
        public abstract List<CurvePiece>? Pieces();
        public abstract double? Period();
        public abstract (double Radius, double Major, double Focal, double Minor) Conic(CurveKind kind);
        public abstract CurveSource? Offset();
        public abstract CurveSource? OnSurface();
        public abstract double[] Center(CurveKind kind);
    }

    private sealed class View3(CurveAdaptorBase c) : View
    {
        public override int Dim => 3;
        public override CurveKind Kind() => c.GetType();
        public override double First() => c.FirstParameter();
        public override double Last() => c.LastParameter();
        public override void Value(double t, Span<double> into)
        {
            Point3D p = c.Value(t);
            (into[0], into[1], into[2]) = (p.X, p.Y, p.Z);
        }
        public override void Derivative(double t, int order, Span<double> into)
        {
            Vector3D d = c.DN(t, order);
            (into[0], into[1], into[2]) = (d.X, d.Y, d.Z);
        }
        public override List<CurvePiece>? Pieces() =>
            c.GetType() == CurveKind.BSplineCurve ? BezierPieces.Of(c.BSpline()) : BezierPieces.Of(c.Bezier());
        public override double? Period() => c.IsPeriodic ? c.Period() : null;
        public override (double, double, double, double) Conic(CurveKind kind) => kind switch
        {
            CurveKind.Circle => (c.Circle().Radius, 0, 0, 0),
            CurveKind.Ellipse => (0, c.Ellipse().MajorRadius, 0, c.Ellipse().MinorRadius),
            CurveKind.Parabola => (0, 0, c.Parabola().FocalLength, 0),
            CurveKind.Hyperbola => (0, c.Hyperbola().MajorRadius, 0, c.Hyperbola().MinorRadius),
            _ => (0, 0, 0, 0),
        };
        public override double[] Center(CurveKind kind) => kind switch
        {
            CurveKind.Circle => [c.Circle().Origin.X, c.Circle().Origin.Y, c.Circle().Origin.Z],
            _ => [],
        };
        public override CurveSource? Offset()
        {
            OffsetCurve3D offset = c.OffsetCurve();
            if (offset.HasEvalRepresentation)
            {
                return null;
            }
            var basis = new CurveAdaptor(offset.BasisCurve, c.FirstParameter(), c.LastParameter());
            Direction3D d = offset.Direction;
            return new OffsetSource(this, CurveSource.Of(basis), t => { Vector3D v = basis.DN(t, 1); return [v.X, v.Y, v.Z]; },
                                    offset.Offset, [d.X, d.Y, d.Z]);
        }
        public override CurveSource? OnSurface() =>
            c is CurveOnSurface cos && cos.GetCurve() is { } p && cos.GetSurface() is { } s
                ? new OnSurfaceSource(this, CurveSource.Of(p), SurfaceSource.Of(s))
                : null;
    }

    private sealed class View2(Curve2DAdaptorBase c) : View
    {
        public override int Dim => 2;
        public override CurveKind Kind() => c.GetType();
        public override double First() => c.FirstParameter();
        public override double Last() => c.LastParameter();
        public override void Value(double t, Span<double> into)
        {
            Point2D p = c.Value(t);
            (into[0], into[1]) = (p.X, p.Y);
        }
        public override void Derivative(double t, int order, Span<double> into)
        {
            Vector2D d = c.DN(t, order);
            (into[0], into[1]) = (d.X, d.Y);
        }
        public override List<CurvePiece>? Pieces() =>
            c.GetType() == CurveKind.BSplineCurve ? BezierPieces.Of(c.BSpline()) : BezierPieces.Of(c.Bezier());
        public override double? Period() => c.IsPeriodic ? c.Period() : null;
        public override (double, double, double, double) Conic(CurveKind kind) => kind switch
        {
            CurveKind.Circle => (c.Circle().Radius, 0, 0, 0),
            CurveKind.Ellipse => (0, c.Ellipse().MajorRadius, 0, c.Ellipse().MinorRadius),
            CurveKind.Parabola => (0, 0, c.Parabola().FocalLength, 0),
            CurveKind.Hyperbola => (0, c.Hyperbola().MajorRadius, 0, c.Hyperbola().MinorRadius),
            _ => (0, 0, 0, 0),
        };
        public override double[] Center(CurveKind kind) => kind switch
        {
            CurveKind.Circle => [c.Circle().Origin.X, c.Circle().Origin.Y],
            _ => [],
        };
        public override CurveSource? Offset()
        {
            Curve2D? curve = (c as CurveAdaptor2D)?.Curve();
            while (curve is TrimmedCurve2D trimmed)
            {
                curve = trimmed.BasisCurve;
            }
            if (curve is not OffsetCurve2D offset || offset.HasEvalRepresentation)
            {
                return null;
            }
            var basis = new CurveAdaptor2D(offset.BasisCurve, c.FirstParameter(), c.LastParameter());
            return new OffsetSource(this, CurveSource.Of(basis), t => { Vector2D v = basis.DN(t, 1); return [v.X, v.Y]; },
                                    offset.Offset, null);
        }
        public override CurveSource? OnSurface() => null;
    }

    // The B-spline and Bézier curves: exact pieces
    private sealed class Pieced : CurveSource
    {
        private readonly View _view;

        public Pieced(View view, List<CurvePiece> pieces) : base(view.Dim)
        {
            _view = view;
            Exact = pieces;
        }

        public override void Value(double t, Span<double> into) => _view.Value(t, into);
        public override void Derivative(double t, int order, Span<double> into) => _view.Derivative(t, order, into);
    }

    // The conics and the line, in their adaptors' parametrizations (OCCT's): the line at unit speed, the circle and
    // ellipse by angle, the parabola P = O + t²/(4f) X + t Y, the hyperbola P = O + a cosh t X + b sinh t Y
    private sealed class Analytic(View view, CurveKind kind) : CurveSource(view.Dim)
    {
        private readonly (double Radius, double Major, double Focal, double Minor) _conic = view.Conic(kind);

        public override void Value(double t, Span<double> into) => view.Value(t, into);
        public override void Derivative(double t, int order, Span<double> into) => view.Derivative(t, order, into);

        public override void Bound(double t0, double t1, Span<double> sup)
        {
            double m = Math.Max(Math.Abs(t0), Math.Abs(t1));
            var (r, a, f, b) = _conic;
            switch (kind)
            {
                case CurveKind.Line:
                    (sup[1], sup[2], sup[3], sup[4]) = (1, 0, 0, 0);
                    break;
                case CurveKind.Circle:
                    (sup[1], sup[2], sup[3], sup[4]) = (r, r, r, r);
                    break;
                case CurveKind.Ellipse:
                    (sup[1], sup[2], sup[3], sup[4]) = (a, a, a, a);
                    break;
                case CurveKind.Parabola:
                    (sup[1], sup[2], sup[3], sup[4]) = (Math.Sqrt(m * m / (4 * f * f) + 1), 1 / (2 * f), 0, 0);
                    break;
                case CurveKind.Hyperbola:
                    double ch = Math.Cosh(m), sh = Math.Sinh(m);
                    (sup[1], sup[2], sup[3], sup[4]) = (a * sh + b * ch, a * ch + b * sh, a * sh + b * ch, a * ch + b * sh);
                    break;
                default:
                    sup[1..5].Fill(double.PositiveInfinity);
                    break;
            }
        }

        public override bool Box(double t0, double t1, Span<double> lo, Span<double> hi)
        {
            Span<double> p = stackalloc double[Dim];
            Span<double> q = stackalloc double[Dim];
            switch (kind)
            {
                case CurveKind.Line:
                    view.Value(t0, p);
                    view.Value(t1, q);
                    for (int m = 0; m < Dim; m++)
                    {
                        (lo[m], hi[m]) = (Math.Min(p[m], q[m]), Math.Max(p[m], q[m]));
                    }
                    return true;
                case CurveKind.Circle:
                    double[] c = view.Center(kind);
                    for (int m = 0; m < Dim; m++)
                    {
                        (lo[m], hi[m]) = (c[m] - _conic.Radius, c[m] + _conic.Radius);
                    }
                    return true;
                default:
                    return false;
            }
        }

        public override double FurthestFromAxis(double t0, double t1, Point3D origin, Vector3D axis)
        {
            if (Dim != 3)
            {
                return double.PositiveInfinity;
            }

            Span<double> p = stackalloc double[3];
            switch (kind)
            {
                case CurveKind.Line:
                    // the distance from a line is convex along another, so largest at an end
                    double far = 0;
                    foreach (double t in (ReadOnlySpan<double>)[t0, t1])
                    {
                        view.Value(t, p);
                        far = Math.Max(far, new Vector3D(p[0] - origin.X, p[1] - origin.Y, p[2] - origin.Z).Cross(axis).Magnitude);
                    }
                    return far;
                case CurveKind.Circle:
                    double[] c = view.Center(kind);
                    return new Vector3D(c[0] - origin.X, c[1] - origin.Y, c[2] - origin.Z).Cross(axis).Magnitude + _conic.Radius;
                default:
                    return double.PositiveInfinity;
            }
        }
    }

    // An offset curve: P = C + d u, u = g / |g| with g = C' × V (3D) or C' turned a quarter (2D), so the sizes of g's
    // derivatives are bounded by those of C's next ones; over an interval where |g| ≥ m > 0 (from its middle less half
    // the interval's |g'|), u's derivatives follow from r u = g, r = |g|, differentiated: r u' = g' − r' u,
    // r u'' = g'' − r'' u − 2 r' u', r u''' = g''' − r''' u − 3 r'' u' − 3 r' u'', with |r'| ≤ |g'|,
    // |r''| ≤ |u'| |g'| + |g''| and |r'''| ≤ |u''| |g'| + 2 |u'| |g''| + |g'''|
    private sealed class OffsetSource : CurveSource
    {
        private readonly View _view;
        private readonly CurveSource _basis;
        private readonly Func<double, double[]> _basisD1;
        private readonly double _offset;
        private readonly double[]? _direction;

        public OffsetSource(View view, CurveSource basis, Func<double, double[]> basisD1, double offset, double[]? direction)
            : base(view.Dim)
        {
            (_view, _basis, _basisD1, _offset, _direction) = (view, basis, basisD1, offset, direction);
        }

        public override void Value(double t, Span<double> into) => _view.Value(t, into);
        public override void Derivative(double t, int order, Span<double> into) => _view.Derivative(t, order, into);
        public override IEnumerable<double> Breaks(double a, double b) => _basis.Breaks(a, b);

        public override void Bound(double t0, double t1, Span<double> sup)
        {
            Span<double> basis = stackalloc double[5];
            _basis.Bound(t0, t1, basis);
            double[] d1 = _basisD1(0.5 * (t0 + t1));
            double g = _direction is { } v
                ? new Vector3D(d1[0], d1[1], d1[2]).Cross(new Vector3D(v[0], v[1], v[2])).Magnitude
                : Math.Sqrt(d1[0] * d1[0] + d1[1] * d1[1]);
            double m = g - 0.5 * (t1 - t0) * basis[2];
            if (!(m > 0) || double.IsPositiveInfinity(basis[2]) || double.IsPositiveInfinity(basis[3]))
            {
                sup[1..5].Fill(double.PositiveInfinity);
                return;
            }

            double d = Math.Abs(_offset), g1 = basis[2], g2 = basis[3], g3 = basis[4];
            double u1 = g1 / m;
            double u2 = (g2 + (u1 * g1 + g2) + 2 * g1 * u1) / m;
            double u3 = (g3 + (u2 * g1 + 2 * u1 * g2 + g3) + 3 * (u1 * g1 + g2) * u1 + 3 * g1 * u2) / m;
            sup[1] = basis[1] + d * u1;
            sup[2] = basis[2] + d * Math.Min(u2, g2 / m + 3 * g1 * g1 / (m * m));
            sup[3] = double.IsPositiveInfinity(g3) ? double.PositiveInfinity : basis[3] + d * u3;
            sup[4] = double.PositiveInfinity;
        }
    }

    // A curve on a surface, C = S(p(t)): |C'| ≤ (|Su| + |Sv|) |p'| and
    // |C''| ≤ (|Suu| + 2|Suv| + |Svv|) |p'|² + (|Su| + |Sv|) |p''|, the surface's bounds over a box holding p
    private sealed class OnSurfaceSource(View view, CurveSource pcurve, SurfaceSource surface) : CurveSource(3)
    {
        public override void Value(double t, Span<double> into) => view.Value(t, into);
        public override void Derivative(double t, int order, Span<double> into) => view.Derivative(t, order, into);
        public override IEnumerable<double> Breaks(double a, double b) => pcurve.Breaks(a, b);

        public override void Bound(double t0, double t1, Span<double> sup)
        {
            Span<double> p = stackalloc double[5];
            Span<double> lo = stackalloc double[2];
            Span<double> hi = stackalloc double[2];
            Span<double> s = stackalloc double[SurfaceSource.Bounds];
            pcurve.Bound(t0, t1, p);
            if (!pcurve.Box(t0, t1, lo, hi))
            {
                sup[1..5].Fill(double.PositiveInfinity);
                return;
            }

            surface.Bound(lo[0], hi[0], lo[1], hi[1], s);
            sup[1] = (s[0] + s[1]) * p[1];
            sup[2] = (s[2] + 2 * s[3] + s[4]) * p[1] * p[1] + (s[0] + s[1]) * p[2];
            sup[3] = sup[4] = double.PositiveInfinity;
            for (int k = 1; k <= 2; k++)
            {
                if (double.IsNaN(sup[k]))
                {
                    sup[k] = double.PositiveInfinity;
                }
            }
        }
    }

    /// <summary>Whether anything is known of its derivatives: without, no fit of it can be proved.</summary>
    public virtual bool HasBounds => true;

    /// <summary>The linear equation it satisfies in its parameter, where it is a line or a conic and that was confirmed.</summary>
    public CurveEquation? Equation { get; private set; }

    /// <summary>
    /// A bound over [<paramref name="a"/>, <paramref name="b"/>] on L(P) of <paramref name="equation"/> for this source
    /// taken as the fit P: its one polynomial piece there; null where the interval isn't within one, or it is rational.
    /// </summary>
    public double? EquationBound(double a, double b, CurveEquation equation)
    {
        if (Exact is not { } pieces)
        {
            return null;
        }

        CurvePiece piece = pieces[Math.Min(First(pieces, 0.5 * (a + b)), pieces.Count - 1)];
        if (!(piece.A <= a && b <= piece.B))
        {
            return null;
        }

        double h = piece.B - piece.A;
        return PatchBounds.Equation(piece.Patch, (a - piece.A) / h, (b - piece.A) / h, h, equation);
    }

    // The equation a line or conic satisfies, from its adaptor: O and the constant from its point and second derivative
    // at one parameter, checked at three more (to a part in 10^9 of its size); null where it doesn't hold
    private static CurveEquation? Equate(View view, CurveKind kind)
    {
        double k = kind switch { CurveKind.Circle or CurveKind.Ellipse => 1, CurveKind.Hyperbola => -1, _ => 0 };
        double a = view.First(), b = view.Last();
        int dim = view.Dim;
        var p = new double[dim];
        var d2 = new double[dim];
        double t0 = a + 0.41 * (b - a);
        view.Value(t0, p);
        view.Derivative(t0, 2, d2);
        double[] origin = new double[dim], constant = new double[dim];
        for (int m = 0; m < dim; m++)
        {
            if (k == 0)
            {
                constant[m] = kind == CurveKind.Parabola ? d2[m] : 0;
            }
            else
            {
                origin[m] = p[m] + d2[m] / k;
            }
        }

        var equation = new CurveEquation(k, origin, constant);
        foreach (double s in (ReadOnlySpan<double>)[0.13, 0.62, 0.88])
        {
            double t = a + s * (b - a), sq = 0, size = 1;
            view.Value(t, p);
            view.Derivative(t, 2, d2);
            for (int m = 0; m < dim; m++)
            {
                double r = d2[m] + k * (p[m] - origin[m]) - constant[m];
                sq += r * r;
                size = Math.Max(size, Math.Max(Math.Abs(p[m]), Math.Abs(d2[m])));
            }
            if (!(Math.Sqrt(sq) <= 1e-9 * size))
            {
                return null;
            }
        }
        return equation;
    }

    /// <summary>A source made of known pieces (a fit's), its points and derivatives given by <paramref name="value"/> (of order 0 a point).</summary>
    public static CurveSource FromPieces(List<CurvePiece> pieces, int dim, Action<double, int, double[]> value) => new Known(pieces, dim, value);

    private sealed class Known : CurveSource
    {
        private readonly Action<double, int, double[]> _value;
        private readonly double[] _point;

        public Known(List<CurvePiece> pieces, int dim, Action<double, int, double[]> value) : base(dim)
        {
            Exact = pieces;
            _value = value;
            _point = new double[dim];
        }

        public override void Value(double t, Span<double> into) => Derivative(t, 0, into);

        public override void Derivative(double t, int order, Span<double> into)
        {
            // a polynomial piece's own derivatives, without the B-spline's evaluation of every basis function
            if (order > 0)
            {
                CurvePiece piece = Exact![Math.Min(First(Exact, t), Exact.Count - 1)];
                if (piece.A <= t && t <= piece.B
                    && PatchBounds.Derivative(piece.Patch, order, (t - piece.A) / (piece.B - piece.A), piece.B - piece.A, into))
                {
                    return;
                }
            }

            _value(t, order, _point);
            _point.CopyTo(into);
        }
    }

    // A curve with nothing known of its derivatives: its fits can't be proved
    private sealed class Unbounded(View view) : CurveSource(view.Dim)
    {
        public override bool HasBounds => false;
        public override void Value(double t, Span<double> into) => view.Value(t, into);
        public override void Derivative(double t, int order, Span<double> into) => view.Derivative(t, order, into);
    }
}

/// <summary>
/// A surface whose distance from a fit is to be proved (decision 2797): its value, its exact Bernstein form where it
/// has one, and proved bounds on its first, second and third partial derivatives over a box; infinite where it has none.
/// </summary>
internal abstract class SurfaceSource
{
    /// <summary>How many bounds <see cref="Bound"/> gives: Su, Sv, Suu, Suv, Svv, Suuu, Suuv, Suvv and Svvv.</summary>
    public const int Bounds = 9;

    private PatchGrid? _grid;

    /// <summary>The surface in Bézier patches, homogeneous, where its form is one; null otherwise.</summary>
    public List<SurfacePiece>? Exact { get; protected init; }

    /// <summary>Twice the largest difference found between <see cref="Exact"/> and the adaptor's points, as a curve's.</summary>
    public double Mismatch { get; private set; }

    /// <summary>The adaptor its points and derivatives are read from.</summary>
    protected abstract SurfaceAdaptorBase Adaptor { get; }

    /// <summary>Its point at (u, v).</summary>
    public Point3D Value(double u, double v) => Adaptor.Value(u, v);

    /// <summary>Its second derivatives along u and along v at (u, v); false where its adaptor can't give them.</summary>
    public bool SecondsAt(double u, double v, out Vector3D uu, out Vector3D vv)
    {
        try
        {
            Adaptor.D2(u, v, out _, out _, out _, out uu, out vv, out _);
            return true;
        }
        catch (Exception e) when (Refusal.IsFailure(e))
        {
            (uu, vv) = (default, default);
            return false;
        }
    }

    /// <summary>
    /// Bounds on the sizes of Su, Sv, Suu, Suv, Svv, Suuu, Suuv, Suvv and Svvv over [u0, u1] by [v0, v1], into
    /// sup[0..8]; infinite where unknown, and the first five, of a source of patches, where <paramref name="second"/> is
    /// false and only the third are asked for.
    /// </summary>
    public virtual void Bound(double u0, double u1, double v0, double v1, Span<double> sup, bool second = true)
    {
        if (Exact is not { } pieces)
        {
            sup[..Bounds].Fill(double.PositiveInfinity);
            return;
        }

        _grid ??= new PatchGrid(pieces);
        if (!_grid.Covering(u0, u1, v0, v1, out int i0, out int i1, out int j0, out int j1))
        {
            sup[..Bounds].Fill(double.PositiveInfinity);
            return;
        }

        sup[..Bounds].Clear();
        Span<double> one = stackalloc double[Bounds];
        for (int i = i0; i <= i1; i++)
        {
            for (int j = j0; j <= j1; j++)
            {
                if (_grid.Cell(i, j) is not { } piece)
                {
                    sup[..Bounds].Fill(double.PositiveInfinity);
                    return;
                }

                double a = Math.Max(piece.U0, u0), b = Math.Min(piece.U1, u1), c = Math.Max(piece.V0, v0), d = Math.Min(piece.V1, v1);
                double hu = piece.U1 - piece.U0, hv = piece.V1 - piece.V0;
                PatchBounds.Surface(piece.Patch, Math.Clamp((a - piece.U0) / hu, 0, 1), Math.Clamp((b - piece.U0) / hu, 0, 1),
                                    Math.Clamp((c - piece.V0) / hv, 0, 1), Math.Clamp((d - piece.V0) / hv, 0, 1), hu, hv, one, second);
                for (int k = 0; k < Bounds; k++)
                {
                    sup[k] = Math.Max(sup[k], one[k]);
                }
            }
        }
    }

    // The patches by the box they hold, as a grid of their starts
    private sealed class PatchGrid
    {
        private readonly double[] _u;
        private readonly double[] _v;
        private readonly double _uEnd, _vEnd;
        private readonly SurfacePiece?[,] _cells;

        public PatchGrid(List<SurfacePiece> pieces)
        {
            _u = [.. pieces.Select(p => p.U0).Distinct().Order()];
            _v = [.. pieces.Select(p => p.V0).Distinct().Order()];
            _uEnd = pieces.Max(p => p.U1);
            _vEnd = pieces.Max(p => p.V1);
            _cells = new SurfacePiece?[_u.Length, _v.Length];
            foreach (var p in pieces)
            {
                _cells[Array.BinarySearch(_u, p.U0), Array.BinarySearch(_v, p.V0)] = p;
            }
        }

        public SurfacePiece? Cell(int i, int j) => _cells[i, j];

        // The cells the box reaches, false where it reaches past them
        public bool Covering(double u0, double u1, double v0, double v1, out int i0, out int i1, out int j0, out int j1)
        {
            (i0, i1, j0, j1) = (Index(_u, u0), Index(_u, u1), Index(_v, v0), Index(_v, v1));
            if (i1 > i0 && _u[i1] >= u1)
            {
                i1--;
            }
            if (j1 > j0 && _v[j1] >= v1)
            {
                j1--;
            }
            return i0 >= 0 && j0 >= 0 && u1 <= _uEnd && v1 <= _vEnd;
        }

        private static int Index(double[] starts, double t)
        {
            int k = Array.BinarySearch(starts, t);
            return k >= 0 ? k : ~k - 1;
        }
    }

    /// <summary>Where its bounds' pieces change in u, within [a, b].</summary>
    public virtual IEnumerable<double> UBreaks(double a, double b) =>
        Exact is { } pieces ? pieces.SelectMany(p => new[] { p.U0, p.U1 }).Where(t => t > a && t < b) : [];

    /// <summary>Where its bounds' pieces change in v, within [a, b].</summary>
    public virtual IEnumerable<double> VBreaks(double a, double b) =>
        Exact is { } pieces ? pieces.SelectMany(p => new[] { p.V0, p.V1 }).Where(t => t > a && t < b) : [];

    /// <summary>A patch written over [a, b] × [c, d] within its own box.</summary>
    public static BernsteinPatch Restrict(SurfacePiece piece, double a, double b, double c, double d)
    {
        double hu = piece.U1 - piece.U0, hv = piece.V1 - piece.V0;
        return piece.Patch.RestrictU(Math.Clamp((a - piece.U0) / hu, 0, 1), Math.Clamp((b - piece.U0) / hu, 0, 1))
                          .RestrictV(Math.Clamp((c - piece.V0) / hv, 0, 1), Math.Clamp((d - piece.V0) / hv, 0, 1));
    }

    /// <summary>The source for a surface adaptor.</summary>
    public static SurfaceSource Of(SurfaceAdaptorBase surface)
    {
        try
        {
            SurfaceKind kind = surface.GetType();
            SurfaceSource source = kind switch
            {
                SurfaceKind.BSplineSurface => BezierPieces.Of(surface.BSpline()) is { } p ? new Pieced(surface, p) : new Unbounded(surface),
                SurfaceKind.BezierSurface => BezierPieces.Of(surface.Bezier()) is { } p ? new Pieced(surface, p) : new Unbounded(surface),
                SurfaceKind.Plane or SurfaceKind.Cylinder or SurfaceKind.Cone or SurfaceKind.Sphere or SurfaceKind.Torus => new Analytic(surface, kind),
                SurfaceKind.SurfaceOfExtrusion => new Extrusion(surface),
                SurfaceKind.SurfaceOfRevolution => new Revolution(surface),
                _ => new Unbounded(surface),
            };
            if (!source.Confirmed(surface))
            {
                return new Unbounded(surface);
            }
            if (source is Analytic)
            {
                source.Equations = Equate(surface, kind);
            }
            return source;
        }
        catch (Exception e) when (Refusal.IsFailure(e))
        {
            return new Unbounded(surface);
        }
    }

    // Whether what it says holds where it can be checked: its patches give the adaptor's points, its bounds the
    // adaptor's derivatives, at a few parameters
    private bool Confirmed(SurfaceAdaptorBase surface)
    {
        double u0 = surface.FirstUParameter(), u1 = surface.LastUParameter(), v0 = surface.FirstVParameter(), v1 = surface.LastVParameter();
        if (!double.IsFinite(u0) || !double.IsFinite(u1) || !double.IsFinite(v0) || !double.IsFinite(v1))
        {
            // an infinite plane or cylinder is measured over the fit's box, its bounds not depending on it
            if (Exact is not null)
            {
                return false;
            }
            (u0, u1) = double.IsFinite(u0) && double.IsFinite(u1) ? (u0, u1) : (-1, 1);
            (v0, v1) = double.IsFinite(v0) && double.IsFinite(v1) ? (v0, v1) : (-1, 1);
        }

        Span<double> q = stackalloc double[4];
        Span<double> sup = stackalloc double[Bounds];
        foreach (var (s, t) in (ReadOnlySpan<(double, double)>)[(0.0, 0.0), (0.31, 0.62), (0.5, 0.5), (0.77, 0.13), (1.0, 1.0)])
        {
            double u = u0 + (u1 - u0) * s, v = v0 + (v1 - v0) * t;
            Point3D p = surface.Value(u, v);
            double scale = Math.Max(1, Math.Max(Math.Abs(p.X), Math.Max(Math.Abs(p.Y), Math.Abs(p.Z))));
            if (Exact is { } pieces)
            {
                var piece = pieces.FirstOrDefault(x => x.U0 <= u && u <= x.U1 && x.V0 <= v && v <= x.V1);
                if (piece.Patch is null)
                {
                    return false;
                }

                piece.Patch.Evaluate((u - piece.U0) / (piece.U1 - piece.U0), (v - piece.V0) / (piece.V1 - piece.V0), q);
                var e = new Vector3D(q[0] / q[3] - p.X, q[1] / q[3] - p.Y, q[2] / q[3] - p.Z);
                if (!(e.Magnitude <= 1e-7 * scale))
                {
                    return false;
                }
                Mismatch = Math.Max(Mismatch, 2 * e.Magnitude);
            }
            else
            {
                double hu = 1e-9 * Math.Max(1, u1 - u0), hv = 1e-9 * Math.Max(1, v1 - v0);
                Bound(u - hu, u + hu, v - hv, v + hv, sup);
                surface.D2(u, v, out _, out Vector3D du, out Vector3D dv, out Vector3D duu, out Vector3D dvv, out Vector3D duv);
                ReadOnlySpan<double> actual = [du.Magnitude, dv.Magnitude, duu.Magnitude, duv.Magnitude, dvv.Magnitude];
                for (int k = 0; k < 5; k++)
                {
                    if (!double.IsPositiveInfinity(sup[k]) && !(actual[k] <= sup[k] * (1 + 1e-6) + 1e-9 * scale))
                    {
                        return false;
                    }
                }
            }
        }
        return true;
    }

    /// <summary>Whether anything is known of its derivatives: without, no fit of it can be proved.</summary>
    public virtual bool HasBounds => true;

    /// <summary>The linear equations it satisfies along u and along v, where it is an elementary surface and they were confirmed.</summary>
    public (SurfaceEquation U, SurfaceEquation V)? Equations { get; private set; }

    /// <summary>
    /// A bound over the box on L(P) of <paramref name="equation"/> along u (<paramref name="inU"/>) or v for this source
    /// taken as the fit P: its one polynomial patch there; null where the box isn't within one, or it is rational.
    /// </summary>
    public double? EquationBound(double u0, double u1, double v0, double v1, SurfaceEquation equation, bool inU)
    {
        if (Exact is not { } pieces)
        {
            return null;
        }

        _grid ??= new PatchGrid(pieces);
        if (!_grid.Covering(u0, u1, v0, v1, out int i0, out int i1, out int j0, out int j1) || i0 != i1 || j0 != j1
            || _grid.Cell(i0, j0) is not { } piece)
        {
            return null;
        }

        double hu = piece.U1 - piece.U0, hv = piece.V1 - piece.V0;
        return PatchBounds.Equation(piece.Patch, (u0 - piece.U0) / hu, (u1 - piece.U0) / hu, (v0 - piece.V0) / hv, (v1 - piece.V0) / hv,
                                    hu, hv, inU, equation, 0.5 * (u0 + u1));
    }

    // The equations of an elementary surface in OCCT's parametrization, checked against its adaptor's second derivatives
    // at three points (to a part in 10^9 of its size); null where they don't hold
    private static (SurfaceEquation U, SurfaceEquation V)? Equate(SurfaceAdaptorBase surface, SurfaceKind kind)
    {
        var none = new Vector3D(0, 0, 0);
        (SurfaceEquation U, SurfaceEquation V) equations;
        switch (kind)
        {
            case SurfaceKind.Plane:
                equations = (new(0, Point3D.Origin, null, none, null), new(0, Point3D.Origin, null, none, null));
                break;
            case SurfaceKind.Cylinder:
                equations = Round(surface.Cylinder().CoordinateSystem, sphere: false);
                break;
            case SurfaceKind.Cone:
                equations = Round(surface.Cone().CoordinateSystem, sphere: false);
                break;
            case SurfaceKind.Sphere:
                equations = Round(surface.Sphere().CoordinateSystem, sphere: true);
                break;
            case SurfaceKind.Torus:
                Torus3D torus = surface.Torus();
                CoordinateSystem frame = torus.CoordinateSystem;
                Vector3D x = Unit(frame.XDirection), y = Unit(frame.YDirection);
                equations = (new(1, frame.Origin, Unit(frame.ZDirection), none, null), new(1, frame.Origin, null, none, (torus.MajorRadius, x, y)));
                break;
            default:
                return null;
        }

        double u0 = surface.FirstUParameter(), u1 = surface.LastUParameter(), v0 = surface.FirstVParameter(), v1 = surface.LastVParameter();
        (u0, u1) = double.IsFinite(u0) && double.IsFinite(u1) ? (u0, u1) : (-1, 1);
        (v0, v1) = double.IsFinite(v0) && double.IsFinite(v1) ? (v0, v1) : (-1, 1);
        foreach (var (s, t) in (ReadOnlySpan<(double, double)>)[(0.13, 0.71), (0.62, 0.29), (0.88, 0.54)])
        {
            double u = u0 + (u1 - u0) * s, v = v0 + (v1 - v0) * t;
            surface.D2(u, v, out Point3D p, out _, out _, out Vector3D duu, out Vector3D dvv, out _);
            double size = Math.Max(1, Math.Max(new Vector3D(p.X, p.Y, p.Z).Magnitude, Math.Max(duu.Magnitude, dvv.Magnitude)));
            if (!(Residual(equations.U, p, duu, u).Magnitude <= 1e-9 * size) || !(Residual(equations.V, p, dvv, u).Magnitude <= 1e-9 * size))
            {
                return null;
            }
        }
        return equations;

        static Vector3D Unit(Direction3D d) => new(d.X, d.Y, d.Z);

        // Round its axis: u's equation the projection square to the axis; v's none (a cylinder's or cone's straight
        // lines) or, on a sphere, the identity
        static (SurfaceEquation, SurfaceEquation) Round(CoordinateSystem frame, bool sphere) =>
            (new(1, frame.Origin, Unit(frame.ZDirection), new Vector3D(0, 0, 0), null),
             sphere ? new(1, frame.Origin, null, new Vector3D(0, 0, 0), null) : new(0, Point3D.Origin, null, new Vector3D(0, 0, 0), null));

        static Vector3D Residual(SurfaceEquation e, Point3D p, Vector3D second, double u)
        {
            var q = new Vector3D(p.X - e.Origin.X, p.Y - e.Origin.Y, p.Z - e.Origin.Z);
            if (e.Axis is { } a)
            {
                q -= a * q.Dot(a);
            }
            Vector3D r = second + q * e.K - e.Constant;
            return e.Tube is { } tube ? r - (tube.X * Math.Cos(u) + tube.Y * Math.Sin(u)) * tube.R : r;
        }
    }

    /// <summary>A source made of a fit's own patches.</summary>
    public static SurfaceSource FromPieces(List<SurfacePiece> pieces, BSplineSurface fit) => new Pieced(new SurfaceAdaptor(fit), pieces);

    private sealed class Pieced : SurfaceSource
    {
        public Pieced(SurfaceAdaptorBase surface, List<SurfacePiece> pieces)
        {
            Adaptor = surface;
            Exact = pieces;
        }

        protected override SurfaceAdaptorBase Adaptor { get; }
    }

    // The elementary surfaces in OCCT's parametrizations, u the angle round the axis where there is one: the cylinder
    // O + R(cos u X + sin u Y) + v Z; the cone with radius R + v sin a at height v cos a; the sphere
    // O + R cos v (cos u X + sin u Y) + R sin v Z; the torus with radius R + r cos v at height r sin v. Each derivative is
    // a radius times a unit vector, or a sum of such, bounded by its radius
    private sealed class Analytic(SurfaceAdaptorBase surface, SurfaceKind kind) : SurfaceSource
    {
        protected override SurfaceAdaptorBase Adaptor => surface;

        public override void Bound(double u0, double u1, double v0, double v1, Span<double> sup, bool second = true)
        {
            switch (kind)
            {
                case SurfaceKind.Plane:
                    sup[..Bounds].Clear();
                    (sup[0], sup[1]) = (1, 1);
                    break;
                case SurfaceKind.Cylinder:
                    double r = surface.Cylinder().Radius;
                    sup[..Bounds].Clear();
                    (sup[0], sup[1], sup[2], sup[5]) = (r, 1, r, r);
                    break;
                case SurfaceKind.Cone:
                    Cone3D cone = surface.Cone();
                    double sin = Math.Abs(Math.Sin(cone.SemiAngle.Radians));
                    double rho = Math.Max(Math.Abs(cone.ReferenceRadius + v0 * Math.Sin(cone.SemiAngle.Radians)), Math.Abs(cone.ReferenceRadius + v1 * Math.Sin(cone.SemiAngle.Radians)));
                    sup[..Bounds].Clear();
                    (sup[0], sup[1], sup[2], sup[3], sup[5], sup[6]) = (rho, 1, rho, sin, rho, sin);
                    break;
                case SurfaceKind.Sphere:
                    sup[..Bounds].Fill(surface.Sphere().Radius);
                    break;
                case SurfaceKind.Torus:
                    Torus3D torus = surface.Torus();
                    double big = Math.Abs(torus.MajorRadius) + torus.MinorRadius, small = torus.MinorRadius;
                    (sup[0], sup[1], sup[2], sup[3], sup[4]) = (big, small, big, small, small);
                    (sup[5], sup[6], sup[7], sup[8]) = (big, small, small, small);
                    break;
                default:
                    sup[..Bounds].Fill(double.PositiveInfinity);
                    break;
            }
        }
    }

    // S = C(u) + v D: Su = C', Sv = D, Suu = C'', Suuu = C''', the rest 0
    private sealed class Extrusion(SurfaceAdaptorBase surface) : SurfaceSource
    {
        private readonly CurveSource _basis = CurveSource.Of(surface.BasisCurve());

        protected override SurfaceAdaptorBase Adaptor => surface;

        public override IEnumerable<double> UBreaks(double a, double b) => _basis.Breaks(a, b);

        public override void Bound(double u0, double u1, double v0, double v1, Span<double> sup, bool second = true)
        {
            Span<double> c = stackalloc double[5];
            _basis.Bound(u0, u1, c);
            sup[..Bounds].Clear();
            (sup[0], sup[1], sup[2], sup[5]) = (c[1], 1, c[2], c[3]);
        }
    }

    // S = O + rotation by u of C(v) − O about the axis: the u derivatives the distance from the axis, those once in v
    // |C'|, twice |C''|, three times |C'''|
    private sealed class Revolution(SurfaceAdaptorBase surface) : SurfaceSource
    {
        private readonly CurveSource _basis = CurveSource.Of(surface.BasisCurve());
        private readonly Axis3D _axis = surface.AxeOfRevolution();

        protected override SurfaceAdaptorBase Adaptor => surface;

        public override IEnumerable<double> VBreaks(double a, double b) => _basis.Breaks(a, b);

        public override void Bound(double u0, double u1, double v0, double v1, Span<double> sup, bool second = true)
        {
            Span<double> c = stackalloc double[5];
            _basis.Bound(v0, v1, c);
            Direction3D d = _axis.Direction;
            double rho = _basis.FurthestFromAxis(v0, v1, _axis.Origin, new Vector3D(d.X, d.Y, d.Z));
            (sup[0], sup[1], sup[2], sup[3], sup[4]) = (rho, c[1], rho, c[1], c[2]);
            (sup[5], sup[6], sup[7], sup[8]) = (rho, c[1], c[2], c[3]);
        }
    }

    private sealed class Unbounded(SurfaceAdaptorBase surface) : SurfaceSource
    {
        protected override SurfaceAdaptorBase Adaptor => surface;

        public override bool HasBounds => false;
    }
}
