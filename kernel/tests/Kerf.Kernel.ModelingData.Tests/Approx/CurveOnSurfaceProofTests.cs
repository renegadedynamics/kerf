// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Numerics;
using Kerf.Engine.Approximation;
using Kerf.Engine.Numerics;
using Kerf.Geometry;
using Kerf.Topology;
using Xunit.Abstractions;

namespace Kerf.Kernel.ModelingData.Tests;

/// <summary>
/// Decision 98301: the proved bound on |C(t) − S(c(t))| checked against an independent measure evaluated in fixed point
/// at 2⁻²⁵⁶ (de Boor's scheme and the surfaces' formulas in big integers, cosine and sine by their series), so exact far
/// beyond doubles: the largest distance found (every knot span of both curves, 64 points a span, every local peak
/// refined) is never above a proved bound (soundness), a target a thousandth below it is never proved, and a target a
/// thousandth above it is proved (no false refusals). On planes, cylinders, cones, spheres, tori and B-spline surfaces
/// (rational, many spans), rational curves with weights 1e-3 to 1e3, far from the origin, at scales 1e-3 and 1e3, and
/// placed.
/// </summary>
public class CurveOnSurfaceProofTests(ITestOutputHelper output)
{
    // ------------------------------------------------------------------------------------------------------------------
    // The independent measure: fixed point at 2^-256

    private readonly record struct Fx(BigInteger N)
    {
        private const int Bits = 256;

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

        public static Fx operator +(Fx a, Fx b) => new(a.N + b.N);
        public static Fx operator -(Fx a, Fx b) => new(a.N - b.N);
        public static Fx operator *(Fx a, Fx b) => new((a.N * b.N) >> Bits);
        public static Fx operator /(Fx a, Fx b) => new((a.N << Bits) / b.N);
        public static Fx operator /(Fx a, int b) => new(a.N / b);

        public double ToDouble() => (double)(N >> (Bits - 120)) * Math.Pow(2, -120);

        public static (Fx Cos, Fx Sin) CosSin(Fx x)
        {
            Fx cos = Of(1), sin = x, term = x;
            Fx x2 = x * x;
            Fx even = Of(1);
            for (int k = 1; k < 200; k++)
            {
                even = Of(-1) * even * x2 / ((2 * k - 1) * (2 * k));
                term = Of(-1) * term * x2 / ((2 * k) * (2 * k + 1));
                cos += even;
                sin += term;
                if (BigInteger.Abs(even.N).IsZero && BigInteger.Abs(term.N).IsZero)
                {
                    break;
                }
            }

            return (cos, sin);
        }
    }

    private static Fx[] DeBoor(double[] knots, Fx[][] poles, int degree, double t, int dimension)
    {
        int n = poles.Length;
        int j = degree;
        while (j + 1 < n && knots[j + 1] <= t)
        {
            j++;
        }

        var d = new Fx[degree + 1][];
        for (int i = 0; i <= degree; i++)
        {
            d[i] = (Fx[])poles[j - degree + i].Clone();
        }

        Fx ft = Fx.Of(t);
        for (int r = 1; r <= degree; r++)
        {
            for (int i = degree; i >= r; i--)
            {
                Fx left = Fx.Of(knots[j - degree + i]);
                Fx alpha = (ft - left) / (Fx.Of(knots[j + 1 + i - r]) - left);
                for (int c = 0; c < dimension; c++)
                {
                    d[i][c] = d[i - 1][c] + alpha * (d[i][c] - d[i - 1][c]);
                }
            }
        }

        return d[degree];
    }

    private static Fx[][] Homogeneous(IReadOnlyList<double[]> poles, IReadOnlyList<double>? weights)
    {
        var result = new Fx[poles.Count][];
        for (int i = 0; i < poles.Count; i++)
        {
            int dim = poles[i].Length;
            result[i] = new Fx[dim + 1];
            Fx w = Fx.Of(weights?[i] ?? 1);
            for (int c = 0; c < dim; c++)
            {
                result[i][c] = Fx.Of(poles[i][c]) * w;
            }

            result[i][dim] = w;
        }

        return result;
    }

    private static Fx[] Dehomogenized(Fx[] h)
    {
        int dim = h.Length - 1;
        var p = new Fx[dim];
        for (int c = 0; c < dim; c++)
        {
            p[c] = h[c] / h[dim];
        }

        return p;
    }

    private static Fx[] CurveAt(BSplineCurve3D curve, double t)
    {
        double[][] poles = [.. curve.InternalPoles().Select(p => new[] { p.X, p.Y, p.Z })];
        return Dehomogenized(DeBoor([.. curve.KnotSequence], Homogeneous(poles, curve.IsRational ? curve.Weights : null), curve.Degree, t, 4));
    }

    private static Fx[] CurveAt(BSplineCurve2D curve, double t)
    {
        double[][] poles = [.. curve.InternalPoles().Select(p => new[] { p.X, p.Y })];
        return Dehomogenized(DeBoor([.. curve.KnotSequence], Homogeneous(poles, curve.IsRational ? curve.Weights : null), curve.Degree, t, 3));
    }

    private static Fx[] Frame(Direction3D d) => [Fx.Of(d.X), Fx.Of(d.Y), Fx.Of(d.Z)];

    private static Fx[] SurfaceAt(Surface surface, Fx u, Fx v)
    {
        if (surface is BSplineSurface spline)
        {
            return SplineSurfaceAt(spline, u, v);
        }

        var cs = ((ElementarySurface)surface).CoordinateSystem;
        Fx[] o = [Fx.Of(cs.Origin.X), Fx.Of(cs.Origin.Y), Fx.Of(cs.Origin.Z)];
        Fx[] x = Frame(cs.XDirection), y = Frame(cs.YDirection), z = Frame(cs.ZDirection);
        Fx a1, a2, a3;
        switch (surface)
        {
            case PlaneSurface:
                (a1, a2, a3) = (u, v, Fx.Of(0));
                break;
            default:
                {
                    (Fx cu, Fx su) = Fx.CosSin(u);
                    Fx radius;
                    switch (surface)
                    {
                        case CylindricalSurface c:
                            radius = Fx.Of(c.Radius);
                            a3 = v;
                            break;
                        case ConicalSurface k:
                            radius = Fx.Of(k.ReferenceRadius) + v * Fx.Of(Math.Sin(k.SemiAngle.Radians));
                            a3 = v * Fx.Of(Math.Cos(k.SemiAngle.Radians));
                            break;
                        case SphericalSurface s:
                            {
                                (Fx cv, Fx sv) = Fx.CosSin(v);
                                radius = Fx.Of(s.Radius) * cv;
                                a3 = Fx.Of(s.Radius) * sv;
                                break;
                            }

                        default:
                            {
                                var t = (ToroidalSurface)surface;
                                (Fx cv, Fx sv) = Fx.CosSin(v);
                                radius = Fx.Of(t.MajorRadius) + Fx.Of(t.MinorRadius) * cv;
                                a3 = Fx.Of(t.MinorRadius) * sv;
                                break;
                            }
                    }

                    a1 = radius * cu;
                    a2 = radius * su;
                    break;
                }
        }

        var p = new Fx[3];
        for (int k = 0; k < 3; k++)
        {
            p[k] = o[k] + a1 * x[k] + a2 * y[k] + a3 * z[k];
        }

        return p;
    }

    // De Boor in u at a rational u: the rows' points by de Boor in v, then in u (as the surface's definition)
    private static Fx[] SplineSurfaceAt(BSplineSurface s, Fx u, Fx v)
    {
        NCollection_Array2<Point3D> poles = s.InternalPoles();
        int nu = poles.ColLength(), nv = poles.RowLength();
        bool rational = s.IsURational || s.IsVRational;
        NCollection_Array2<double> weights = s.InternalWeightsArray();
        double[] uk = [.. s.UKnotSequence], vk = [.. s.VKnotSequence];
        var rows = new Fx[nu][];
        for (int i = 0; i < nu; i++)
        {
            var row = new Fx[nv][];
            for (int j = 0; j < nv; j++)
            {
                Point3D p = poles.Value(poles.LowerRow() + i, poles.LowerCol() + j);
                Fx w = Fx.Of(rational ? weights.Value(weights.LowerRow() + i, weights.LowerCol() + j) : 1);
                row[j] = [Fx.Of(p.X) * w, Fx.Of(p.Y) * w, Fx.Of(p.Z) * w, w];
            }

            rows[i] = DeBoorFx(vk, row, s.VDegree, v, 4);
        }

        return Dehomogenized(DeBoorFx(uk, rows, s.UDegree, u, 4));
    }

    private static Fx[] DeBoorFx(double[] knots, Fx[][] poles, int degree, Fx t, int dimension)
    {
        int n = poles.Length;
        int j = degree;
        while (j + 1 < n && Fx.Of(knots[j + 1]).N <= t.N)
        {
            j++;
        }

        var d = new Fx[degree + 1][];
        for (int i = 0; i <= degree; i++)
        {
            d[i] = (Fx[])poles[j - degree + i].Clone();
        }

        for (int r = 1; r <= degree; r++)
        {
            for (int i = degree; i >= r; i--)
            {
                Fx left = Fx.Of(knots[j - degree + i]);
                Fx alpha = (t - left) / (Fx.Of(knots[j + 1 + i - r]) - left);
                for (int c = 0; c < dimension; c++)
                {
                    d[i][c] = d[i - 1][c] + alpha * (d[i][c] - d[i - 1][c]);
                }
            }
        }

        return d[degree];
    }

    // |C(t) − S(c(t))| in fixed point, the surface placed by the transform (if any)
    private static double ExactDistance(BSplineCurve3D curve, BSplineCurve2D onSurface, Surface surface, double t,
                                        Transform3D? placed = null)
    {
        Fx[] c = CurveAt(curve, t);
        Fx[] uv = CurveAt(onSurface, t);
        Fx[] s = SurfaceAt(surface, uv[0], uv[1]);
        if (placed is { } tr)
        {
            var moved = new Fx[3];
            for (int i = 0; i < 3; i++)
            {
                moved[i] = Fx.Of(tr._loc.Coord(i + 1));
                for (int j = 0; j < 3; j++)
                {
                    moved[i] += Fx.Of(tr._matrix.Value(i + 1, j + 1) * tr.ScaleFactor) * s[j];
                }
            }

            s = moved;
        }

        Fx sum = Fx.Of(0);
        for (int k = 0; k < 3; k++)
        {
            Fx d = c[k] - s[k];
            sum += d * d;
        }

        return Math.Sqrt(sum.ToDouble());
    }

    // The largest distance found: every knot of both curves, 64 points a span, every local peak refined by golden
    // section in doubles, each peak then evaluated in fixed point
    private static (double Largest, double At) Measure(BSplineCurve3D curve, BSplineCurve2D onSurface, Surface surface,
                                                       Transform3D? placed = null)
    {
        double first = curve.FirstParameter, last = curve.LastParameter;
        var breaks = new SortedSet<double> { first, last };
        foreach (double k in curve.Knots.Concat(onSurface.Knots))
        {
            if (k > first && k < last)
            {
                breaks.Add(k);
            }
        }

        double[] b = [.. breaks];
        var ts = new List<double>();
        for (int s = 0; s + 1 < b.Length; s++)
        {
            for (int i = 0; i < 64; i++)
            {
                ts.Add(b[s] + ((b[s + 1] - b[s]) * i / 64));
            }
        }

        ts.Add(last);
        double F(double t)
        {
            Point2D uv = onSurface.Value(t);
            Point3D q = surface.Value(uv.X, uv.Y);
            if (placed is { } tr)
            {
                q = q.Transformed(tr);
            }

            return curve.Value(t).DistanceTo(q);
        }

        double[] ds = [.. ts.Select(F)];
        double best = 0, at = first;
        for (int i = 0; i < ds.Length; i++)
        {
            if ((i > 0 && ds[i - 1] > ds[i]) || (i + 1 < ds.Length && ds[i + 1] > ds[i]))
            {
                continue;
            }

            double lo = ts[Math.Max(i - 1, 0)], hi = ts[Math.Min(i + 1, ts.Count - 1)];
            for (int step = 0; step < 60; step++)
            {
                double m1 = lo + ((hi - lo) * 0.382), m2 = lo + ((hi - lo) * 0.618);
                if (F(m1) > F(m2))
                {
                    hi = m2;
                }
                else
                {
                    lo = m1;
                }
            }

            foreach (double t in new[] { ts[i], 0.5 * (lo + hi) })
            {
                double exact = ExactDistance(curve, onSurface, surface, t, placed);
                if (exact > best)
                {
                    best = exact;
                    at = t;
                }
            }
        }

        return (best, at);
    }

    // ------------------------------------------------------------------------------------------------------------------
    // The cases

    private static readonly double[] s_noWeights = [];

    // A clamped B-spline 2D curve through a box of (u, v), many spans, and a 3D curve near S of it: the same knots, poles
    // S of the 2D poles, moved by up to `noise`, weighted (1e-3..1e3) where asked
    private static (BSplineCurve3D Curve, BSplineCurve2D OnSurface) Near(Surface surface, Random random, double u0, double u1,
                                                                          double v0, double v1, int spans, int degree,
                                                                          double noise, bool weighted)
    {
        int count = spans + degree;
        var knots = new double[spans + 1];
        var mults = new int[spans + 1];
        for (int i = 0; i <= spans; i++)
        {
            knots[i] = i == 0 || i == spans ? i : i + (random.NextDouble() - 0.5) * 0.6;
            mults[i] = i == 0 || i == spans ? degree + 1 : 1;
        }

        var uv = new Point2D[count];
        var poles = new Point3D[count];
        var weights = weighted ? new double[count] : s_noWeights;
        for (int i = 0; i < count; i++)
        {
            double s = (double)i / (count - 1);
            double u = u0 + (u1 - u0) * s, v = v0 + (v1 - v0) * (0.5 + 0.45 * Math.Sin(7 * s + random.NextDouble()));
            uv[i] = new Point2D(u, v);
            Point3D p = surface.Value(u, v);
            poles[i] = new Point3D(p.X + noise * (random.NextDouble() - 0.5), p.Y + noise * (random.NextDouble() - 0.5),
                                   p.Z + noise * (random.NextDouble() - 0.5));
            if (weighted)
            {
                weights[i] = Math.Pow(10, -3 + 6 * random.NextDouble());
            }
        }

        var onSurface = new BSplineCurve2D(uv, knots, mults, degree);
        var curve = new BSplineCurve3D(poles, knots, mults, degree, false, weights);
        return (curve, onSurface);
    }

    private static Surface Make(string kind, double scale, double far)
    {
        var at = new CoordinateSystem(new Point3D(far, -0.7 * far, 0.3 * far), new Direction3D(0.2, -0.3, 1), new Direction3D(1, 0.4, 0.1));
        return kind switch
        {
            "plane" => new PlaneSurface(at),
            "cylinder" => new CylindricalSurface(at, 7 * scale),
            "cone" => new ConicalSurface(at, Angle.FromRadians(0.4), 3 * scale),
            "sphere" => new SphericalSurface(at, 5 * scale),
            "torus" => new ToroidalSurface(at, 9 * scale, 2 * scale),
            _ => Spline(scale, far, kind == "rational"),
        };
    }

    // A bicubic over 6 × 5 spans, wavy, optionally rational (weights 0.2..5)
    private static BSplineSurface Spline(double scale, double far, bool rational)
    {
        const int nu = 9, nv = 8;
        var poles = new Point3D[nu * nv];
        var weights = new double[nu * nv];
        for (int i = 0; i < nu; i++)
        {
            for (int j = 0; j < nv; j++)
            {
                poles[(i * nv) + j] = new Point3D(far + scale * i, -0.7 * far + scale * j, 0.3 * far + scale * Math.Sin(i + (0.7 * j)));
                weights[(i * nv) + j] = rational ? Math.Pow(5, Math.Cos(i * 1.3 + j)) : 1;
            }
        }

        return new BSplineSurface(new Grid<Point3D>(poles, nu, nv), [0, 1, 2, 3, 4, 5, 6], [0, 1, 2, 3, 4, 5], [4, 1, 1, 1, 1, 1, 4],
                                  [4, 1, 1, 1, 1, 4], 3, 3, weights: rational ? new Grid<double>(weights, nu, nv) : default);
    }

    private static (double U0, double U1, double V0, double V1) Box(string kind, double scale) => kind switch
    {
        "plane" => (-3 * scale, 4 * scale, -2 * scale, 5 * scale),
        "cylinder" or "cone" => (0.3, 5.9, -2 * scale, 3 * scale),
        "sphere" => (0.1, 6.0, -1.4, 1.45),
        "torus" => (0.2, 6.1, -2.8, 2.9),
        _ => (0.05, 5.95, 0.05, 4.95),
    };

    public static TheoryData<string, double, double, bool, int> Cases()
    {
        var data = new TheoryData<string, double, double, bool, int>();
        foreach (string kind in new[] { "plane", "cylinder", "cone", "sphere", "torus", "spline", "rational" })
        {
            data.Add(kind, 1, 0, false, 1);
            data.Add(kind, 1, 0, true, 2);
            data.Add(kind, 1e-3, 0, false, 3);
            data.Add(kind, 1e3, 0, true, 4);
            data.Add(kind, 1, 1e4, false, 5);
        }

        return data;
    }

    [Theory]
    [MemberData(nameof(Cases))]
    public void The_bound_holds_and_proves_a_thousandth_above_the_largest(string kind, double scale, double far, bool weighted, int seed)
    {
        Surface surface = Make(kind, scale, far);
        (double u0, double u1, double v0, double v1) = Box(kind, scale);
        foreach (double noise in new[] { 1e-3 * scale, 1e-7 * scale })
        {
            var random = new Random(seed * 7919 + (noise > 1e-5 * scale ? 1 : 2));
            (BSplineCurve3D curve, BSplineCurve2D onSurface) = Near(surface, random, u0, u1, v0, v1, 12, 3 + seed % 4, noise, weighted);
            (double largest, double at) = Measure(curve, onSurface, surface);
            double first = curve.FirstParameter, last = curve.LastParameter;
            CurveOnSurfaceBound above = CurveOnSurfaceProof.Of(curve, Placement.Identity, onSurface, surface, Placement.Identity, first, last,
                                                               largest * (1 + 1e-3));
            CurveOnSurfaceBound below = CurveOnSurfaceProof.Of(curve, Placement.Identity, onSurface, surface, Placement.Identity, first, last,
                                                               largest * (1 - 1e-3));
            CurveOnSurfaceBound tight = CurveOnSurfaceProof.Of(curve, Placement.Identity, onSurface, surface, Placement.Identity, first, last,
                                                               largest * (1 + 1e-5));
            output.WriteLine($"{kind} x{scale} far {far} weighted {weighted} noise {noise:G2}: largest {largest:G6} at {at:G6}; " +
                             $"+1e-3 {above.Verdict} {above.Bound:G6} ({above.Pieces}); −1e-3 {below.Verdict} ({below.Pieces}) " +
                             $"witness {below.Witness:G6}; +1e-5 {tight.Verdict} ({tight.Pieces}) {tight.Reason}");
            Assert.Equal(CurveOnSurfaceVerdict.Proved, above.Verdict);
            Assert.True(above.Bound >= largest, $"bound {above.Bound:R} under the largest found {largest:R}");
            Assert.NotEqual(CurveOnSurfaceVerdict.Proved, below.Verdict);
            Assert.True(below.Witness <= largest * (1 + 1e-6), "a witness above the largest measured");
        }
    }

    // The same placed: the surface rotated and moved, the curve's points placed the same way
    [Theory]
    [InlineData("cylinder")]
    [InlineData("spline")]
    [InlineData("torus")]
    public void A_placement_is_applied_exactly(string kind)
    {
        Surface surface = Make(kind, 1, 0);
        (double u0, double u1, double v0, double v1) = Box(kind, 1);
        var random = new Random(17);
        (BSplineCurve3D local, BSplineCurve2D onSurface) = Near(surface, random, u0, u1, v0, v1, 9, 4, 1e-6, false);
        var transform = new Transform3D();
        transform = transform.WithRotation(new Axis3D(new Point3D(1, 2, 3), new Direction3D(0.3, 0.5, 0.8)), Angle.FromRadians(0.77));
        transform = transform.WithTranslationPart(new Vector3D(3e3, -2e3, 5e2));
        var placement = new Placement(transform);
        var placedCurve = (BSplineCurve3D)local.Transformed(transform);
        (double largest, _) = Measure(placedCurve, onSurface, surface, transform);
        double first = local.FirstParameter, last = local.LastParameter;
        // The curve stored placed (identity placement) against the surface under a placement
        CurveOnSurfaceBound above = CurveOnSurfaceProof.Of(placedCurve, Placement.Identity, onSurface, surface, placement, first, last, largest * (1 + 1e-3));
        CurveOnSurfaceBound below = CurveOnSurfaceProof.Of(placedCurve, Placement.Identity, onSurface, surface, placement, first, last, largest * (1 - 1e-3));
        output.WriteLine($"{kind}: largest {largest:G6}, above {above.Verdict} {above.Bound:G6}, below {below.Verdict}");
        Assert.Equal(CurveOnSurfaceVerdict.Proved, above.Verdict);
        Assert.NotEqual(CurveOnSurfaceVerdict.Proved, below.Verdict);
    }

    // A circle on a cylinder over a line in (u, v): the same point up to rounding, proved within 1e-12 of 7
    [Fact]
    public void A_circle_on_a_cylinder_is_proved_to_rounding()
    {
        var at = new CoordinateSystem(new Point3D(1, 2, 3), new Direction3D(0, 0.6, 0.8), new Direction3D(1, 0, 0));
        var cylinder = new CylindricalSurface(at, 7);
        var circle = new CircleCurve3D(new Frame3D(new Point3D(1, 2 + (0.6 * 1.5), 3 + (0.8 * 1.5)), new Direction3D(0, 0.6, 0.8), new Direction3D(1, 0, 0)), 7);
        var line = new LineCurve2D(new Point2D(0, 1.5), new Direction2D(1, 0));
        CurveOnSurfaceBound bound = CurveOnSurfaceProof.Of(circle, Placement.Identity, line, cylinder, Placement.Identity, 0, 2 * Math.PI, 1e-12);
        output.WriteLine($"{bound.Verdict} {bound.Bound:G6} pieces {bound.Pieces}");
        Assert.Equal(CurveOnSurfaceVerdict.Proved, bound.Verdict);
    }

    // A narrow tooth: one pole of a many-span 3D curve moved by 1e-4 (a feature a few spans wide among 200): the tooth's
    // height is proved, a target under it refused
    [Fact]
    public void A_narrow_tooth_among_many_spans_is_found()
    {
        Surface surface = Make("cylinder", 1, 0);
        var random = new Random(5);
        (BSplineCurve3D curve, BSplineCurve2D onSurface) = Near(surface, random, 0.3, 5.9, -2, 3, 200, 3, 0, false);
        var poles = curve.InternalPoles().ToArray();
        poles[137] = new Point3D(poles[137].X + 1e-4, poles[137].Y, poles[137].Z);
        var toothed = new BSplineCurve3D(poles, [.. curve.Knots], [.. curve.Multiplicities], 3);
        (double largest, _) = Measure(toothed, onSurface, surface);
        CurveOnSurfaceBound above = CurveOnSurfaceProof.Of(toothed, Placement.Identity, onSurface, surface, Placement.Identity,
                                                           toothed.FirstParameter, toothed.LastParameter, largest * (1 + 1e-3));
        CurveOnSurfaceBound below = CurveOnSurfaceProof.Of(toothed, Placement.Identity, onSurface, surface, Placement.Identity,
                                                           toothed.FirstParameter, toothed.LastParameter, largest * (1 - 1e-3));
        output.WriteLine($"largest {largest:G6}; above {above.Verdict} {above.Bound:G6} ({above.Pieces}); below {below.Verdict} {below.Witness:G6}");
        Assert.Equal(CurveOnSurfaceVerdict.Proved, above.Verdict);
        Assert.Equal(CurveOnSurfaceVerdict.Refuted, below.Verdict);
    }

    // The Taylor models themselves: f(τ) inside its model at points across the range, for products, reciprocals and cos/sin
    [Fact]
    public void Taylor_models_hold_their_functions()
    {
        var space = new TaylorSpace(6, 0.05);
        Taylor x = space.Affine(Enclosure.Of(1.25), Enclosure.Of(1));
        Assert.True(space.TryCosSin(space.Multiply(x, x), out Taylor cos, out Taylor sin));
        Assert.True(space.TryReciprocal(space.Add(space.Multiply(x, x), Enclosure.Of(0.5)), out Taylor inverse));
        for (int i = 0; i <= 200; i++)
        {
            double tau = -0.05 + (0.1 * i / 200);
            double value = 1.25 + tau;
            Check(space, cos, tau, Math.Cos(value * value));
            Check(space, sin, tau, Math.Sin(value * value));
            Check(space, inverse, tau, 1 / ((value * value) + 0.5));
        }
    }

    private static void Check(TaylorSpace space, Taylor f, double tau, double expected)
    {
        Enclosure value = f.Rest;
        Enclosure power = Enclosure.Of(1);
        for (int k = 0; k < f.Terms.Length; k++)
        {
            value = value + (f.Terms[k] * power);
            power = power * Enclosure.Of(tau);
        }

        double slack = 4e-16 * Math.Abs(expected);
        Assert.True(value.Low - slack <= expected && expected <= value.High + slack,
                    $"{expected:R} outside [{value.Low:R}, {value.High:R}] at {tau}");
        Assert.True(value.High - value.Low < 1e-4, $"model too wide: {value.High - value.Low}");
        _ = space;
    }
}
