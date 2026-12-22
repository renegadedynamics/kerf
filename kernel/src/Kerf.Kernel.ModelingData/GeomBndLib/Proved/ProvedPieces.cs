// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Geometry.Conversion;
using Kerf.Geometry;

namespace Kerf.Engine.Geometry.Bounds.Computation;

/// <summary>
/// A Bézier piece of a B-spline or Bézier curve or surface for the proved bounds, homogeneous, over [U0, U1] × [V0, V1]
/// (V0 = V1 = 0 on a curve), with its <see cref="Companion"/>: for each number of each coefficient, the sum of the sizes of
/// the terms it was worked from, so that its rounding is within γ_k times it (K-40b, the review of 9552b7e62).
/// </summary>
internal readonly record struct ProvedPiece(double U0, double U1, double V0, double V1, BernsteinPatch Patch, BernsteinPatch Companion);

/// <summary>
/// The Bézier pieces of B-splines and Béziers by blossoming, as <see cref="BezierPieces"/> works them (every distinct knot a
/// break), each with its companion of sizes carried through the same steps: a blossom's level takes β·d + α·d', with
/// α = (t − u_i)/(u_j − u_i) and β = (u_j − t)/(u_j − u_i) each worked directly (so each is within three roundings of
/// itself, near-coincident knots or not), and its companion takes |β|·e + |α|·e', which on uneven knots, where α leaves
/// [0, 1], grows past the poles' sizes as the rounding can. Null where the geometry is evaluated by another form.
/// BezierPieces itself takes 1 − α, which differs from β by rounding only; the proved bounds use these pieces alone.
/// Given a range, a non-periodic direction's first and last pieces are continued over the part of it past the knots
/// (decision 2683): blossomed with the range's end in place of the end knot, so the pieces cover the range, as evaluating
/// the geometry there continues the end span's polynomial; the arguments past the knots leave α outside [0, 1], which the
/// companion carries.
/// </summary>
internal static class ProvedPieces
{
    /// <summary>The patches of a B-spline surface, stride 4.</summary>
    public static List<ProvedPiece>? Of(BSplineSurface surface) =>
        Of(surface, double.PositiveInfinity, double.NegativeInfinity, double.PositiveInfinity, double.NegativeInfinity);

    /// <summary>
    /// The patches of a B-spline surface, stride 4, a non-periodic direction's end pieces continued over the part of
    /// [u1, u2] × [v1, v2] past its knots.
    /// </summary>
    public static List<ProvedPiece>? Of(BSplineSurface surface, double u1, double u2, double v1, double v2)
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
        return Surface(s.UDegree, s.UKnotSequence, s.VDegree, s.VKnotSequence, poles, nu, nv, 4,
                       surface.IsUPeriodic ? NoReach : (u1, u2), surface.IsVPeriodic ? NoReach : (v1, v2));
    }

    // No continuation: the end knots stand
    private static readonly (double From, double To) NoReach = (double.PositiveInfinity, double.NegativeInfinity);

    /// <summary>The one patch of a Bézier surface, over the unit square.</summary>
    public static List<ProvedPiece>? Of(BezierSurface surface) => Of(surface, 0, 1, 0, 1);

    /// <summary>
    /// The one patch of a Bézier surface, over the unit square, or continued over the part of [u1, u2] × [v1, v2] past it
    /// (its one span blossomed, as a B-spline's).
    /// </summary>
    public static List<ProvedPiece>? Of(BezierSurface surface, double u1, double u2, double v1, double v2)
    {
        if (BezierPieces.Of(surface) is not { } pieces)
        {
            return null;
        }
        if (u1 >= 0 && u2 <= 1 && v1 >= 0 && v2 <= 1)
        {
            return [.. pieces.Select(p => new ProvedPiece(p.U0, p.U1, p.V0, p.V1, p.Patch, PatchPiece.Abs(p.Patch)))];
        }
        BernsteinPatch patch = pieces[0].Patch;
        return Surface(patch.Nu, KnotContinuation.BezierKnots(patch.Nu), patch.Nv, KnotContinuation.BezierKnots(patch.Nv),
                       (double[])patch.C.Clone(), patch.Nu + 1, patch.Nv + 1, patch.Stride, (u1, u2), (v1, v2));
    }

    /// <summary>The pieces of a 3D B-spline curve, stride 4.</summary>
    public static List<ProvedPiece>? Of(BSplineCurve3D curve) => Of(curve, double.PositiveInfinity, double.NegativeInfinity);

    /// <summary>The pieces of a 3D B-spline curve, stride 4, a non-periodic curve's end pieces continued over [t1, t2].</summary>
    public static List<ProvedPiece>? Of(BSplineCurve3D curve, double t1, double t2)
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
        return Curve(c.Degree, c.KnotSequence, poles, 4, curve.IsPeriodic ? NoReach : (t1, t2));
    }

    /// <summary>The pieces of a 2D B-spline curve, stride 3.</summary>
    public static List<ProvedPiece>? Of(BSplineCurve2D curve) => Of(curve, double.PositiveInfinity, double.NegativeInfinity);

    /// <summary>The pieces of a 2D B-spline curve, stride 3, a non-periodic curve's end pieces continued over [t1, t2].</summary>
    public static List<ProvedPiece>? Of(BSplineCurve2D curve, double t1, double t2)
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
        return Curve(c.Degree, c.KnotSequence, poles, 3, curve.IsPeriodic ? NoReach : (t1, t2));
    }

    /// <summary>The one piece of a 3D Bézier curve.</summary>
    public static List<ProvedPiece>? Of(BezierCurve3D curve) => Exact(BezierPieces.Of(curve), 0, 1);

    /// <summary>The one piece of a 3D Bézier curve, continued over the part of [t1, t2] past [0, 1].</summary>
    public static List<ProvedPiece>? Of(BezierCurve3D curve, double t1, double t2) => Exact(BezierPieces.Of(curve), t1, t2);

    /// <summary>The one piece of a 2D Bézier curve.</summary>
    public static List<ProvedPiece>? Of(BezierCurve2D curve) => Exact(BezierPieces.Of(curve), 0, 1);

    /// <summary>The one piece of a 2D Bézier curve, continued over the part of [t1, t2] past [0, 1].</summary>
    public static List<ProvedPiece>? Of(BezierCurve2D curve, double t1, double t2) => Exact(BezierPieces.Of(curve), t1, t2);

    // A Bézier's poles are its coefficients: the companion is their sizes. Past [0, 1], its one span blossomed as a B-spline's
    private static List<ProvedPiece>? Exact(List<CurvePiece>? pieces, double t1, double t2)
    {
        if (pieces is null)
        {
            return null;
        }
        if (t1 >= 0 && t2 <= 1)
        {
            return [.. pieces.Select(p => new ProvedPiece(p.A, p.B, 0, 0, p.Patch, PatchPiece.Abs(p.Patch)))];
        }
        BernsteinPatch patch = pieces[0].Patch;
        return Curve(patch.Nu, KnotContinuation.BezierKnots(patch.Nu), (double[])patch.C.Clone(), patch.Stride, (t1, t2));
    }

    // The first and last spans of a direction with these flat knots and n poles that aren't empty
    private static (int First, int Last) Ends(IReadOnlyList<double> flat, int p, int n)
    {
        int first = p, last = n - 1;
        while (first < n - 1 && !(flat[first + 1] > flat[first]))
        {
            first++;
        }
        while (last > p && !(flat[last + 1] > flat[last]))
        {
            last--;
        }
        return (first, last);
    }

    private static List<ProvedPiece> Curve(int p, IReadOnlyList<double> flat, double[] poles, int stride, (double From, double To) reach)
    {
        int n = poles.Length / stride;
        var (kFirst, kLast) = Ends(flat, p, n);
        var sizes = poles.Select(Math.Abs).ToArray();
        var pieces = new List<ProvedPiece>();
        var args = new double[p];
        var local = new double[(p + 1) * stride];
        var localSizes = new double[(p + 1) * stride];
        for (int k = p; k < n; k++)
        {
            double a = flat[k], b = flat[k + 1];
            if (!(b > a))
            {
                continue;
            }
            // The end pieces continued over the range past the knots
            (a, b) = (k == kFirst ? Math.Min(a, reach.From) : a, k == kLast ? Math.Max(b, reach.To) : b);
            Array.Copy(poles, (k - p) * stride, local, 0, (p + 1) * stride);
            Array.Copy(sizes, (k - p) * stride, localSizes, 0, (p + 1) * stride);
            var c = new double[(p + 1) * stride];
            var e = new double[(p + 1) * stride];
            for (int i = 0; i <= p; i++)
            {
                for (int r = 0; r < p; r++)
                {
                    args[r] = r < p - i ? a : b;
                }
                Blossom(local, localSizes, flat, k, p, args, stride, c.AsSpan(i * stride, stride), e.AsSpan(i * stride, stride));
            }
            pieces.Add(new ProvedPiece(a, b, 0, 0, new BernsteinPatch(p, 0, stride, c), new BernsteinPatch(p, 0, stride, e)));
        }
        return pieces;
    }

    private static List<ProvedPiece> Surface(int pu, IReadOnlyList<double> flatU, int pv, IReadOnlyList<double> flatV,
                                            double[] poles, int nu, int nv, int stride, (double From, double To) reachU,
                                            (double From, double To) reachV)
    {
        var (kuFirst, kuLast) = Ends(flatU, pu, nu);
        var (kvFirst, kvLast) = Ends(flatV, pv, nv);
        var sizes = poles.Select(Math.Abs).ToArray();
        var pieces = new List<ProvedPiece>();
        var argsU = new double[pu];
        var argsV = new double[pv];
        var localU = new double[(pu + 1) * stride];
        var localUSizes = new double[(pu + 1) * stride];
        var localV = new double[(pv + 1) * stride];
        var localVSizes = new double[(pv + 1) * stride];
        for (int ku = pu; ku < nu; ku++)
        {
            double u0 = flatU[ku], u1 = flatU[ku + 1];
            if (!(u1 > u0))
            {
                continue;
            }
            // The end pieces continued over the range past the knots
            (u0, u1) = (ku == kuFirst ? Math.Min(u0, reachU.From) : u0, ku == kuLast ? Math.Max(u1, reachU.To) : u1);
            for (int kv = pv; kv < nv; kv++)
            {
                double v0 = flatV[kv], v1 = flatV[kv + 1];
                if (!(v1 > v0))
                {
                    continue;
                }
                (v0, v1) = (kv == kvFirst ? Math.Min(v0, reachV.From) : v0, kv == kvLast ? Math.Max(v1, reachV.To) : v1);
                // Each column's u coefficients, then each of those rows' v coefficients, the sizes alongside
                var mid = new double[(pu + 1) * (pv + 1) * stride];
                var midSizes = new double[mid.Length];
                for (int jj = 0; jj <= pv; jj++)
                {
                    for (int r = 0; r <= pu; r++)
                    {
                        int from = ((ku - pu + r) * nv + (kv - pv + jj)) * stride;
                        Array.Copy(poles, from, localU, r * stride, stride);
                        Array.Copy(sizes, from, localUSizes, r * stride, stride);
                    }
                    for (int a = 0; a <= pu; a++)
                    {
                        for (int r = 0; r < pu; r++)
                        {
                            argsU[r] = r < pu - a ? u0 : u1;
                        }
                        int to = (a * (pv + 1) + jj) * stride;
                        Blossom(localU, localUSizes, flatU, ku, pu, argsU, stride, mid.AsSpan(to, stride), midSizes.AsSpan(to, stride));
                    }
                }
                var c = new double[mid.Length];
                var e = new double[mid.Length];
                for (int a = 0; a <= pu; a++)
                {
                    Array.Copy(mid, a * (pv + 1) * stride, localV, 0, (pv + 1) * stride);
                    Array.Copy(midSizes, a * (pv + 1) * stride, localVSizes, 0, (pv + 1) * stride);
                    for (int b = 0; b <= pv; b++)
                    {
                        for (int r = 0; r < pv; r++)
                        {
                            argsV[r] = r < pv - b ? v0 : v1;
                        }
                        int to = (a * (pv + 1) + b) * stride;
                        Blossom(localV, localVSizes, flatV, kv, pv, argsV, stride, c.AsSpan(to, stride), e.AsSpan(to, stride));
                    }
                }
                pieces.Add(new ProvedPiece(u0, u1, v0, v1, new BernsteinPatch(pu, pv, stride, c), new BernsteinPatch(pu, pv, stride, e)));
            }
        }
        return pieces;
    }

    // de Boor's recursion with arguments of its own at each level (BezierPieces' Blossom), the sizes alongside
    private static void Blossom(double[] local, double[] localSizes, IReadOnlyList<double> u, int k, int p, double[] args, int stride,
                                Span<double> into, Span<double> intoSizes)
    {
        var d = (double[])local.Clone();
        var e = (double[])localSizes.Clone();
        for (int r = 1; r <= p; r++)
        {
            double t = args[r - 1];
            for (int i = k; i >= k - p + r; i--)
            {
                double ui = u[i], uj = u[i + p + 1 - r];
                // Both weights worked directly, each to a few roundings of itself: 1 − α by subtraction would carry α's
                // rounding as an absolute error, a large relative one where α is near 1 (near-coincident knots)
                double alpha = (t - ui) / (uj - ui), beta = (uj - t) / (uj - ui);
                double a = Math.Abs(beta), b = Math.Abs(alpha);
                int row = (i - (k - p)) * stride;
                for (int m = 0; m < stride; m++)
                {
                    d[row + m] = beta * d[row - stride + m] + alpha * d[row + m];
                    e[row + m] = a * e[row - stride + m] + b * e[row + m];
                }
            }
        }
        d.AsSpan(p * stride, stride).CopyTo(into);
        e.AsSpan(p * stride, stride).CopyTo(intoSizes);
    }
}
