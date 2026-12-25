using System.Numerics;
using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Measurement;
using static Kerf.Modeling.Operations;
using static Kerf.Modeling.Tests.LoftEndsTests;
namespace Kerf.Modeling.Tests;
using Kerf.Modeling;

/// <summary>
/// Curvature ends with an explicit small weight (a short end tangent), the cases lane FD's probe flagged (decision 3222):
/// where proved, the loft's curvature on its end edge, evaluated exactly from its stored surface against the face's closed
/// form, is within the proved bound, and the bound within the tolerance; and the independent measure, its feet on the edge,
/// is within the bound and its rounding allowance.
/// </summary>
public class LoftEndsWeightTests
{
    static Point3D P(double x, double y, double z) => new(x, y, z);

    internal readonly struct Q
    {
        public readonly BigInteger N, D;
        public Q(BigInteger n, BigInteger d) { if (d.Sign < 0) { n = -n; d = -d; } var g = BigInteger.GreatestCommonDivisor(n, d); if (g > 1) { n /= g; d /= g; } N = n; D = d.IsZero ? 1 : d; }
        public static Q Of(double x)
        {
            if (x == 0) return new(0, 1);
            long bits = BitConverter.DoubleToInt64Bits(x);
            bool neg = bits < 0; int exp = (int)((bits >> 52) & 0x7FF); long man = bits & 0xFFFFFFFFFFFFFL;
            if (exp == 0) exp++; else man |= 1L << 52;
            exp -= 1075;
            BigInteger n = man; BigInteger d = 1;
            if (exp > 0) n <<= exp; else d <<= -exp;
            return new(neg ? -n : n, d);
        }
        public static Q operator +(Q a, Q b) => new(a.N * b.D + b.N * a.D, a.D * b.D);
        public static Q operator -(Q a, Q b) => new(a.N * b.D - b.N * a.D, a.D * b.D);
        public static Q operator -(Q a) => new(-a.N, a.D);
        public static Q operator *(Q a, Q b) => new(a.N * b.N, a.D * b.D);
        public static Q operator /(Q a, Q b) => new(a.N * b.D, a.D * b.N);
        public static implicit operator Q(int i) => new(i, 1);
        public double ToDouble()
        {
            if (N.IsZero) return 0;
            // scale so the quotient has ~80 bits
            var shift = (int)(N.GetBitLength() - D.GetBitLength()) - 80;
            var q = shift >= 0 ? BigInteger.Divide(N, D << shift) : BigInteger.Divide(N << -shift, D);
            return (double)q * Math.Pow(2, shift);
        }
    }

    // NURBS Book A2.3: the nonzero basis functions' derivatives to order n at u, exact
    static Q[,] Ders(Q[] U, int p, int span, Q u, int n)
    {
        var ndu = new Q[p + 1, p + 1]; var left = new Q[p + 1]; var right = new Q[p + 1];
        ndu[0, 0] = 1;
        for (int j = 1; j <= p; j++)
        {
            left[j] = u - U[span + 1 - j]; right[j] = U[span + j] - u; Q saved = 0;
            for (int r = 0; r < j; r++)
            {
                ndu[j, r] = right[r + 1] + left[j - r];
                var temp = ndu[r, j - 1] / ndu[j, r];
                ndu[r, j] = saved + right[r + 1] * temp;
                saved = left[j - r] * temp;
            }
            ndu[j, j] = saved;
        }
        var ders = new Q[n + 1, p + 1];
        for (int j = 0; j <= p; j++) ders[0, j] = ndu[j, p];
        for (int k = 1; k <= n; k++) for (int j = 0; j <= p; j++) ders[k, j] = 0;
        var a = new Q[2, p + 1];
        for (int r = 0; r <= p; r++)
        {
            int s1 = 0, s2 = 1; a[0, 0] = 1;
            for (int k = 1; k <= n; k++)
            {
                Q d = 0; int rk = r - k, pk = p - k;
                if (r >= k) { a[s2, 0] = a[s1, 0] / ndu[pk + 1, rk]; d = a[s2, 0] * ndu[rk, pk]; }
                int j1 = rk >= -1 ? 1 : -rk, j2 = r - 1 <= pk ? k - 1 : p - r;
                for (int j = j1; j <= j2; j++) { a[s2, j] = (a[s1, j] - a[s1, j - 1]) / ndu[pk + 1, rk + j]; d += a[s2, j] * ndu[rk + j, pk]; }
                if (r <= pk) { a[s2, k] = -a[s1, k - 1] / ndu[pk + 1, r]; d += a[s2, k] * ndu[r, pk]; }
                ders[k, r] = d; (s1, s2) = (s2, s1);
            }
        }
        int f = p;
        for (int k = 1; k <= n; k++) { for (int j = 0; j <= p; j++) ders[k, j] *= f; f *= p - k; }
        return ders;
    }

    static int SpanOf(double[] U, int p, int count, double u)
    {
        if (u >= U[count]) return count - 1;
        for (int i = p; i < count; i++) if (u >= U[i] && u < U[i + 1]) return i;
        return p;
    }

    /// <summary>
    /// The surface's twist II(t, x) and across II(x, x) at (u, v), t along u and x = n × t, exact: its stored poles, weights and
    /// knots as rationals (each double exactly), the de Boor derivatives and the rational quotient rule in rationals, only the
    /// last division rounded. With the point and t, x (rounded).
    /// </summary>
    internal static (double Twist, double Across, Point3D At, Vector3D T, Vector3D X) Forms(BSplineSurface s, double u, double v)
    {
        var (pu, pv) = (s.UDegree, s.VDegree);
        var Ud = s.UKnotSequence.ToArray(); var Vd = s.VKnotSequence.ToArray();
        var (nu, nv) = (s.ControlPoints.RowCount, s.ControlPoints.ColumnCount);
        var U = Ud.Select(Q.Of).ToArray(); var V = Vd.Select(Q.Of).ToArray();
        int su = SpanOf(Ud, pu, nu, u), sv = SpanOf(Vd, pv, nv, v);
        var du = Ders(U, pu, su, Q.Of(u), 2); var dv = Ders(V, pv, sv, Q.Of(v), 2);
        var A = new Q[3, 3][]; // [k, l] = (x, y, z, w) homogeneous
        for (int k = 0; k <= 2; k++) for (int l = 0; l + k <= 2; l++)
            {
                Q x = 0, y = 0, z = 0, w = 0;
                for (int i = 0; i <= pu; i++) for (int j = 0; j <= pv; j++)
                    {
                        var c = du[k, i] * dv[l, j];
                        if (c.N.IsZero) continue;
                        var pt = s.ControlPoints[su - pu + i, sv - pv + j]; var wt = Q.Of(s.Weights[su - pu + i, sv - pv + j]);
                        x += c * Q.Of(pt.X) * wt; y += c * Q.Of(pt.Y) * wt; z += c * Q.Of(pt.Z) * wt; w += c * wt;
                    }
                A[k, l] = [x, y, z, w];
            }
        var iw = 1 / A[0, 0][3];
        Q[] S(int k, int l) => A[k, l];
        Q[] Sub(Q[] a, Q[] b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
        Q[] Mul(Q c, Q[] a) => [c * a[0], c * a[1], c * a[2]];
        Q Dot(Q[] a, Q[] b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
        Q[] Cross(Q[] a, Q[] b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
        var s0 = Mul(iw, S(0, 0));
        var Su = Mul(iw, Sub(S(1, 0), Mul(S(1, 0)[3], s0)));
        var Sv = Mul(iw, Sub(S(0, 1), Mul(S(0, 1)[3], s0)));
        var Suu = Mul(iw, Sub(Sub(S(2, 0), Mul(2 * S(1, 0)[3], Su)), Mul(S(2, 0)[3], s0)));
        var Suv = Mul(iw, Sub(Sub(Sub(S(1, 1), Mul(S(1, 0)[3], Sv)), Mul(S(0, 1)[3], Su)), Mul(S(1, 1)[3], s0)));
        var Svv = Mul(iw, Sub(Sub(S(0, 2), Mul(2 * S(0, 1)[3], Sv)), Mul(S(0, 2)[3], s0)));
        var N = Cross(Su, Sv);
        var (e, f, d) = (Dot(Su, Su), Dot(Su, Sv), Dot(N, N));
        var (sa, sb, sc) = (Dot(Suu, N), Dot(Suv, N), Dot(Svv, N));
        var twistNum = sb - f * sa / e; // over |N|^2
        var acrossNum = f * f * sa / e - 2 * f * sb + e * sc; // over |N|^3
        var dd = d.ToDouble();
        var twist = twistNum.ToDouble() / dd;
        var across = acrossNum.ToDouble() / (dd * Math.Sqrt(dd));
        Vector3D VecOf(Q[] a) => new(a[0].ToDouble(), a[1].ToDouble(), a[2].ToDouble());
        var tv = VecOf(Su).Normalized(); var xv = VecOf(N).Normalized().Cross(tv);
        return (twist, across, new Point3D(s0[0].ToDouble(), s0[1].ToDouble(), s0[2].ToDouble()), tv, xv);
    }

    /// <summary>
    /// The largest of the proof's measure on the loft's end edge (the faces' boundary iso where <paramref name="onEnd"/> holds
    /// its first point), exact, against <paramref name="face"/>'s form at the point (the form against either normal, the less).
    /// </summary>
    static double OnEnd(Shape loft, Func<Point3D, bool> onEnd, Func<Point3D, Vector3D, Vector3D, double> face, double size)
    {
        double worst = 0;
        var measured = 0;
        foreach (var f in loft.Faces())
        {
            if (!f.TryGetSurface(out var sf) || sf is not BSplineSurface b)
                continue;
            var (u0, u1) = (b.UKnotSequence.First(), b.UKnotSequence.Last());
            var vEnd = onEnd(b.Derivatives(u0, b.VKnotSequence.First(), 0).Point) ? b.VKnotSequence.First() : b.VKnotSequence.Last();
            for (int i = 0; i <= 50; i++)
            {
                var (twist, across, at, t, x) = Forms(b, u0 + (u1 - u0) * i / 50, vEnd);
                Assert.True(onEnd(at), $"{at} is not on the end");
                var (ftt, ftx, fxx) = (face(at, t, t), face(at, t, x), face(at, x, x));
                var principal = Math.Abs(ftt + fxx) / 2 + Math.Sqrt((ftt - fxx) * (ftt - fxx) / 4 + ftx * ftx);
                double M(double sign) { var (dxx, dtx) = (across - sign * fxx, twist - sign * ftx); return Math.Abs(dxx) / 2 + Math.Sqrt(dxx * dxx / 4 + dtx * dtx); }
                worst = Math.Max(worst, Math.Min(M(1), M(-1)) / Math.Max(principal, 1 / size));
                measured++;
            }
        }
        Assert.True(measured > 0, "no end measured");
        return worst;
    }

    static void Within(LoftReport.EndReport start, double exact)
    {
        Assert.True(start.Proved, "not proved");
        var bound = start.CurvatureFromRequestedBound!.Value.Value;
        Assert.InRange(bound, 0, 1e-6);
        Assert.True(exact <= bound, $"the exact value on the edge {exact:G3} is past the bound {bound:G3}");
    }

    [Theory]
    [InlineData(1e-3, 0.0, 0.01)]
    [InlineData(1e-3, 0.0, 0.02)]
    [InlineData(1e-3, 0.0, 0.05)]
    [InlineData(1.0, 0.0, 0.01)]
    [InlineData(1.0, 1e5, 0.01)]
    [InlineData(1.0, 1e5, 0.02)]
    [InlineData(1.0, 1e5, 0.05)]
    public void A_sphere_with_a_short_end_tangent_is_within_its_bound_on_its_edge(double s, double offset, double w)
    {
        Point3D Qp(double x, double y, double z) => P(offset + s * x, s * y, s * z);
        var place = Placement.FromFrame(Frame3D.At(Qp(0, 0, 0), new Vector3D(1, 0, 0), Up));
        var top = (Shape)ShapeFactory.Polygon([Qp(4, 4, 20), Qp(-4, 4, 20), Qp(-4, -4, 20), Qp(4, -4, 20)], closed: true).Value;
        var (faces, section) = LoftEndsProofTests.Cut(new Sphere(10 * s, placement: place), Qp(0, 0, 6), Up);
        var size = LoftEndsProofTests.SizeOf(section);
        var made = Loft([section, top], new ModelLoftOptions { Start = new SectionCondition.Curvature(faces, w) });
        Assert.True(made.IsSuccess, made.Error?.Message);
        // A sphere's form is −(a_T·b_T)/R on tangent vectors: for the loft's unit t and x (tangent to it, G1), −(a·b)/R
        Within(made.Value.Report.Start!, OnEnd(made.Value.Part, q => Math.Abs(q.Z - 6 * s) < 1e-9 * s, (_, a, b) => -a.Dot(b) / (10 * s), size));
        LoftEndsProofTests.Proved(made.Value, faces, section, size, exact: offset != 0 ? null : LoftEndsProofTests.ClosedForm.Sphere(Qp(0, 0, 0), 10 * s));
    }

    [Theory]
    [InlineData(0.4, 0.01)]
    [InlineData(0.9, 0.01)]
    [InlineData(0.9, 0.02)]
    public void A_patch_far_out_with_a_short_end_tangent_is_within_its_bound_on_its_edge(double lift, double w)
    {
        const double scale = 1e-3, offset = 1e4;
        Point3D Qp(double x, double y, double z) => new(offset + scale * x, scale * y, scale * z);
        var face = LoftEndsProofTests.Bunched(1, 0.37, 0, scale: scale, offset: offset);
        var z = lift * 1e-6 * Math.Max(1, 5 * scale);
        Wire L(Point3D a, Point3D b) => ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Line(a, b).Value]).Value;
        var section = L(P(offset, 0, z), P(offset + 10 * scale, 0, z));
        var exact = LoftEndsProofTests.ClosedForm.Parabolic(Qp(0, 0, 0), scale);
        // The parabola's form at the point's foot on it (Newton onto F = 0), against its gradient's normal
        double Form(Point3D at, Vector3D a, Vector3D b)
        {
            var y = new Vector3D(at.X - exact.Centre.X, at.Y - exact.Centre.Y, at.Z - exact.Centre.Z);
            for (int k = 0; k < 3; k++)
            {
                var g = exact.Gradient(y);
                y -= g * (exact.F(y) / g.Dot(g));
            }
            var grad = exact.Gradient(y);
            var n = grad.Normalized();
            Vector3D T(Vector3D v) => v - n * v.Dot(n);
            return -exact.Hessian(y, T(a), T(b)) / grad.Magnitude;
        }
        foreach (var rule in new[] { LoftInterpolation.Smooth, LoftInterpolation.NoOvershoot })
        {
            var made = SurfaceLoft([section, L(Qp(0, -8, 64 / 25.0), Qp(10, -8, 64 / 25.0))],
                new ModelLoftOptions { Interpolation = rule, Start = new SectionCondition.Curvature([face], w) });
            Assert.True(made.IsSuccess, made.Error?.Message);
            Within(made.Value.Report.Start!, OnEnd(made.Value.Surface, q => Math.Abs(q.Y) < 1e-3 * scale, Form, 5 * scale));
            LoftEndsProofTests.Proved(made.Value.Surface, made.Value.Report, [face], section, 5 * scale, exact: exact);
        }
    }

    [Theory]
    [InlineData(1e-3, 0.01)]
    [InlineData(1e-3, 0.02)]
    [InlineData(1.0, 0.01)]
    public void A_canopy_with_a_short_end_tangent_is_within_its_bound_on_its_edge(double s, double w)
    {
        var X = new Vector3D(1, 0, 0);
        var Y = new Vector3D(0, 1, 0);
        var cylinder = new Cylinder(40 * s, 20 * s, placement: Placement.FromFrame(Frame3D.At(P(0, 0, -40 * s), X, Y))).Shape;
        var deck = cylinder.Faces().Where(f => f.ToSurface().Value.TryGetCylinder(out _)).ToList();
        Wire Arc(double y, double zc)
        {
            var side = zc + Math.Sqrt(1600 - 36) * s - 40 * s;
            return ShapeFactory.FromEdgesInAnyOrder([new ThreePointArc(P(-6 * s, y, side), P(0, y, zc), P(6 * s, y, side)).Edges().First()]).Value;
        }
        var section = Arc(-10 * s, 0);
        var made = SurfaceLoft([section, Arc(0, 6 * s)], new ModelLoftOptions { Start = new SectionCondition.Curvature(deck, w) });
        Assert.True(made.IsSuccess, made.Error?.Message);
        var size = LoftEndsProofTests.SizeOf(section);
        // The deck about the y axis through (0, 0, −40s), radius 40s: −(a·c)(b·c)/R, c its circumferential unit
        double Form(Point3D at, Vector3D a, Vector3D b)
        {
            var r = new Vector3D(at.X, 0, at.Z + 40 * s).Normalized();
            var c = Y.Cross(r);
            return -a.Dot(c) * b.Dot(c) / (40 * s);
        }
        Within(made.Value.Report.Start!, OnEnd(made.Value.Surface, q => Math.Abs(q.Y + 10 * s) < 1e-9 * s, Form, size));
        LoftEndsProofTests.Proved(made.Value.Surface, made.Value.Report, deck, section, size);
    }
}
