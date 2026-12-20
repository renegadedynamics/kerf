// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Approximation;
using Kerf.Engine.Numerics;
using Kerf.Geometry;
using Kerf.Topology;
using Xunit.Abstractions;

namespace Kerf.Kernel.ModelingData.Tests;

/// <summary>
/// Decision 98301 (lane BPE2): the models added for surfaces of extrusion and revolution, periodic B-spline curves and
/// surfaces, parabolas, and offset curves and surfaces, checked as BPE's were, against an independent measure in fixed
/// point at 2⁻²⁵⁶ (<see cref="ExactGeometry"/>: B-splines by their basis functions, a periodic one's parameter brought
/// into its period exactly, revolution by Rodrigues' formula with the unit axis, offsets by their definitions): every
/// knot span of both curves (a periodic one's at every period the range reaches), 64 points a span, every local peak
/// refined. For each model: the bound is never under the largest found, a target a thousandth under it is never
/// proved, and a target a thousandth over it is proved. Attacked at scales 1e-3 and 1e3, 1e4 and 1e6 from the origin,
/// revolution axes through the curve (poles), extrusion directions not unit in doubles, seams inside a piece and at its
/// ends, offset surfaces near the focal distance, rational basis curves.
/// </summary>
public class CurveOnSurfaceProofMoreTests(ITestOutputHelper output)
{
    // ------------------------------------------------------------------------------------------------------------------
    // The measure

    // The B-spline whose knots cut the curve's polynomial pieces, if any (through trims and offsets)
    private static (double[] Knots, bool Periodic, double First, double Last)? KnotsOf(object curve)
    {
        while (true)
        {
            switch (curve)
            {
                case TrimmedCurve3D t: curve = t.BasisCurve; continue;
                case TrimmedCurve2D t: curve = t.BasisCurve; continue;
                case OffsetCurve3D o: curve = o.BasisCurve; continue;
                case OffsetCurve2D o: curve = o.BasisCurve; continue;
                case BSplineCurve3D s: return ([.. s.Knots], s.IsPeriodic, s.FirstParameter, s.LastParameter);
                case BSplineCurve2D s: return ([.. s.Knots], s.IsPeriodic, s.FirstParameter, s.LastParameter);
                default: return null;
            }
        }
    }

    private static void AddKnots(SortedSet<double> breaks, object curve, double first, double last)
    {
        if (KnotsOf(curve) is not { } k)
        {
            return;
        }

        double period = k.Last - k.First;
        int from = k.Periodic ? (int)Math.Floor((first - k.First) / period) - 1 : 0, to = k.Periodic ? (int)Math.Floor((last - k.First) / period) + 1 : 0;
        for (int m = from; m <= to; m++)
        {
            foreach (double knot in k.Knots)
            {
                double at = knot + (m * period);
                if (at > first && at < last)
                {
                    breaks.Add(at);
                }
            }
        }
    }

    private static Point3D Placed(Point3D p, Transform3D? placed) => placed is { } t ? p.Transformed(t) : p;

    // |C(t) − S(c(t))| exactly, the surface placed by the transform (if any)
    private static double ExactDistance(Curve3D curve, Curve2D onSurface, Surface surface, double t, Transform3D? placed)
    {
        Fx ft = Fx.Of(t);
        Fx[] c = ExactGeometry.Curve(curve, ft).P;
        Fx[] uv = ExactGeometry.Curve(onSurface, ft).P;
        Fx[] s = ExactGeometry.Surface(surface, uv[0], uv[1]);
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

    // The largest distance found: every knot of both curves (a periodic one's moved by every whole period the range
    // reaches; 16 even spans where there are none), 64 points a span, every local peak refined by golden section in
    // doubles, each candidate then evaluated in fixed point
    internal static (double Largest, double At) Measure(Curve3D curve, Curve2D onSurface, Surface surface, double first, double last,
                                                        Transform3D? placed = null)
    {
        var breaks = new SortedSet<double> { first, last };
        AddKnots(breaks, curve, first, last);
        AddKnots(breaks, onSurface, first, last);
        for (int i = 1; i < 16; i++)
        {
            breaks.Add(first + ((last - first) * i / 16));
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
            return curve.Value(t).DistanceTo(Placed(surface.Value(uv.X, uv.Y), placed));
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

    // The bar: the bound never under the largest found; a thousandth under never proved; a thousandth over proved
    private void Bar(string name, Curve3D curve, Curve2D onSurface, Surface surface, double first, double last,
                     Transform3D? placed = null, bool overMustProve = true)
    {
        (double largest, double at) = Measure(curve, onSurface, surface, first, last, placed);
        Placement placement = placed is { } t ? new Placement(t) : Placement.Identity;
        CurveOnSurfaceBound above = CurveOnSurfaceProof.Of(curve, Placement.Identity, onSurface, surface, placement, first, last, largest * (1 + 1e-3));
        CurveOnSurfaceBound below = CurveOnSurfaceProof.Of(curve, Placement.Identity, onSurface, surface, placement, first, last, largest * (1 - 1e-3));
        output.WriteLine($"{name}: largest {largest:G9} at {at:G6}; +1e-3 {above.Verdict} {above.Bound:G9} ({above.Pieces}) {above.Reason}; " +
                         $"−1e-3 {below.Verdict} ({below.Pieces}) witness {below.Witness:G9} {below.Reason}");
        Assert.NotEqual(CurveOnSurfaceVerdict.Unsupported, above.Verdict);
        Assert.NotEqual(CurveOnSurfaceVerdict.Proved, below.Verdict);
        Assert.True(below.Witness <= largest * (1 + 1e-6), $"a witness {below.Witness:R} above the largest measured {largest:R}");
        if (above.Verdict == CurveOnSurfaceVerdict.Proved)
        {
            Assert.True(above.Bound >= largest, $"bound {above.Bound:R} under the largest found {largest:R}");
        }

        if (overMustProve)
        {
            Assert.Equal(CurveOnSurfaceVerdict.Proved, above.Verdict);
        }
    }

    // ------------------------------------------------------------------------------------------------------------------
    // The cases

    // A clamped B-spline 2D curve through a box of (u, v), and a 3D curve near S of it: the same knots, poles S of the 2D
    // poles moved by up to `noise`, weighted (1e-2..1e2) where asked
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
        var weights = weighted ? new double[count] : [];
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
                weights[i] = Math.Pow(10, -2 + 4 * random.NextDouble());
            }
        }

        return (new BSplineCurve3D(poles, knots, mults, degree, false, weights), new BSplineCurve2D(uv, knots, mults, degree));
    }

    private static Point3D At(double far, double scale, double x, double y, double z) =>
        new(far + scale * x, -0.7 * far + scale * y, 0.3 * far + scale * z);

    // A wavy cubic in 3D over 8 spans, rational (weights 1e-2..1e2) where asked
    private static BSplineCurve3D Wavy(double far, double scale, bool rational, int seed)
    {
        var random = new Random(seed);
        const int n = 11;
        var poles = new Point3D[n];
        var weights = rational ? new double[n] : [];
        for (int i = 0; i < n; i++)
        {
            poles[i] = At(far, scale, 0.6 * i, Math.Sin(0.9 * i), 0.4 * Math.Cos(1.3 * i));
            if (rational)
            {
                weights[i] = Math.Pow(10, -2 + 4 * random.NextDouble());
            }
        }

        return new BSplineCurve3D(poles, [0, 1, 2, 3, 4, 5, 6, 7, 8], [4, 1, 1, 1, 1, 1, 1, 1, 4], 3, false, weights);
    }

    // A closed periodic rational cubic in 3D over 9 uneven spans
    private static BSplineCurve3D Loop(double far, double scale)
    {
        const int n = 9;
        var poles = new Point3D[n];
        var weights = new double[n];
        for (int i = 0; i < n; i++)
        {
            double a = 2 * Math.PI * i / n;
            poles[i] = At(far, scale, 3 * Math.Cos(a), 2 * Math.Sin(a), 0.5 * Math.Sin(3 * a));
            weights[i] = 1 + (0.6 * Math.Sin(2 * i));
        }

        return new BSplineCurve3D(poles, [0, 1, 2.2, 3, 4, 5.1, 6, 7, 8, 9], [1, 1, 1, 1, 1, 1, 1, 1, 1, 1], 3, true, weights);
    }

    // A non-unit-in-doubles direction (normalized from awkward components)
    private static readonly Direction3D s_extrusion = new(0.3, -0.2, 1.0 / 3);

    public static TheoryData<string, double, double> Extrusions()
    {
        var data = new TheoryData<string, double, double>();
        foreach (string basis in new[] { "spline", "rational", "ellipse", "parabola", "periodic" })
        {
            data.Add(basis, 1, 0);
            data.Add(basis, 1e-3, 0);
            data.Add(basis, 1e3, 0);
            data.Add(basis, 1, 1e4);
            data.Add(basis, 1, 1e6);
        }

        return data;
    }

    private static (Curve3D Basis, double U0, double U1) Basis(string kind, double scale, double far, int seed)
    {
        var frame = new Frame3D(At(far, scale, 0.2, -0.1, 0.3), new Direction3D(0.1, 0.9, -0.3), new Direction3D(1, 0.2, 0.4));
        return kind switch
        {
            "spline" => (Wavy(far, scale, false, seed), 0.05, 7.95),
            "rational" => (Wavy(far, scale, true, seed), 0.05, 7.95),
            "ellipse" => (new EllipseCurve3D(frame, 3 * scale, 1.2 * scale), 0.3, 5.9),
            "circle" => (new CircleCurve3D(frame, 2 * scale), 0.3, 5.9),
            // a closed rational periodic B-spline, the range across its seam at 9
            "periodic" => (Loop(far, scale), 5.5, 12.5),
            _ => (new ParabolaCurve3D(frame, 0.7 * scale), -2.5 * scale, 3.0 * scale),
        };
    }

    [Theory]
    [MemberData(nameof(Extrusions))]
    public void Extrusion_meets_the_bar(string basis, double scale, double far)
    {
        (Curve3D curve, double u0, double u1) = Basis(basis, scale, far, 3);
        var surface = new ExtrusionSurface(curve, s_extrusion);
        foreach (double noise in new[] { 1e-3 * scale, 1e-7 * scale })
        {
            var random = new Random(basis.Length * 13 + (noise > 1e-5 * scale ? 1 : 2));
            (BSplineCurve3D c3, BSplineCurve2D c2) = Near(surface, random, u0, u1, -2 * scale, 3 * scale, 10, 3, noise, basis == "rational");
            Bar($"extrusion of {basis} x{scale} far {far} noise {noise:G2}", c3, c2, surface, c3.FirstParameter, c3.LastParameter);
        }
    }

    public static TheoryData<string, double, double> Revolutions()
    {
        var data = new TheoryData<string, double, double>();
        foreach (string basis in new[] { "spline", "rational", "circle", "line-through-axis", "spline-through-axis", "periodic" })
        {
            data.Add(basis, 1, 0);
            data.Add(basis, 1e-3, 0);
            data.Add(basis, 1e3, 0);
            data.Add(basis, 1, 1e4);
            data.Add(basis, 1, 1e6);
        }

        return data;
    }

    // A surface of revolution: the axis through At(0, 0, 0) along (0.2, −0.3, 1); the basis in a plane holding it (or
    // crossing it, a pole)
    private static (RevolutionSurface Surface, double V0, double V1) Revolution(string kind, double scale, double far)
    {
        var axisDirection = new Direction3D(0.2, -0.3, 1);
        var axis = new Axis3D(At(far, scale, 0, 0, 0), axisDirection);
        Vector3D z = new(axisDirection.X, axisDirection.Y, axisDirection.Z);
        Vector3D x = new Vector3D(1, 0, 0).Cross(z).Normalized().Cross(z).Normalized();
        Point3D InPlane(double r, double h) => axis.Origin.Translated((x * (r * scale)) + (z * (h * scale)));
        switch (kind)
        {
            case "circle":
                return (new RevolutionSurface(new CircleCurve3D(new Frame3D(InPlane(5, 1), new Direction3D(x.Cross(z)), new Direction3D(x)), 1.5 * scale), axis), 0.2, 6.0);
            case "periodic":
                // a closed periodic B-spline in the meridian plane (a spline torus), the range across its seam at 9
                {
                    const int n = 9;
                    var poles = new Point3D[n];
                    for (int i = 0; i < n; i++)
                    {
                        double a = 2 * Math.PI * i / n;
                        poles[i] = InPlane(5 + (1.5 * Math.Cos(a)), 1 + (1.2 * Math.Sin(a)));
                    }

                    var loop = new BSplineCurve3D(poles, [0, 1, 2.2, 3, 4, 5.1, 6, 7, 8, 9], [1, 1, 1, 1, 1, 1, 1, 1, 1, 1], 3, true);
                    return (new RevolutionSurface(loop, axis), 5.5, 12.5);
                }

            case "line-through-axis":
                // a line crossing the axis at h = 2: the surface is a double cone with its apex on the axis
                {
                    Point3D a = InPlane(-3, -1), b = InPlane(3, 5);
                    return (new RevolutionSurface(new LineCurve3D(new Axis3D(a, new Direction3D(b.X - a.X, b.Y - a.Y, b.Z - a.Z))), axis), 0.3 * scale, 8.2 * scale);
                }

            default:
                {
                    bool through = kind == "spline-through-axis";
                    bool rational = kind == "rational";
                    const int n = 9;
                    var poles = new Point3D[n];
                    var weights = rational ? new double[n] : [];
                    var random = new Random(11);
                    for (int i = 0; i < n; i++)
                    {
                        double r = through ? -2.5 + (0.7 * i) : 3 + Math.Sin(i);
                        poles[i] = InPlane(r, 0.8 * i);
                        if (rational)
                        {
                            weights[i] = Math.Pow(10, -2 + 4 * random.NextDouble());
                        }
                    }

                    return (new RevolutionSurface(new BSplineCurve3D(poles, [0, 1, 2, 3, 4, 5, 6], [4, 1, 1, 1, 1, 1, 4], 3, false, weights), axis), 0.05, 5.95);
                }
        }
    }

    [Theory]
    [MemberData(nameof(Revolutions))]
    public void Revolution_meets_the_bar(string basis, double scale, double far)
    {
        (RevolutionSurface surface, double v0, double v1) = Revolution(basis, scale, far);
        foreach (double noise in new[] { 1e-3 * scale, 1e-7 * scale })
        {
            var random = new Random(basis.Length * 17 + (noise > 1e-5 * scale ? 1 : 2));
            (BSplineCurve3D c3, BSplineCurve2D c2) = Near(surface, random, 0.1, 6.1, v0, v1, 10, 3, noise, basis == "rational");
            Bar($"revolution of {basis} x{scale} far {far} noise {noise:G2}", c3, c2, surface, c3.FirstParameter, c3.LastParameter);
        }
    }

    // A curve through the pole itself: the 2D curve at the v where the basis crosses the axis, u sweeping (every u the
    // same point), the 3D curve the pole moved a little
    [Fact]
    public void Revolution_at_its_pole()
    {
        (RevolutionSurface surface, _, _) = Revolution("line-through-axis", 1, 0);
        double vPole = 0.5 * (0.3 + 8.2);
        // the v of the apex: the basis line's parameter where it meets the axis
        var line = (LineCurve3D)surface.BasisCurve;
        double best = double.PositiveInfinity;
        for (int i = 0; i <= 200000; i++)
        {
            double v = 0.3 + (7.9 * i / 200000);
            Point3D p = line.Value(v);
            Vector3D w = new(p.X - surface.Axis.Origin.X, p.Y - surface.Axis.Origin.Y, p.Z - surface.Axis.Origin.Z);
            double d = w.Cross(new Vector3D(surface.Axis.Direction)).Magnitude;
            if (d < best)
            {
                best = d;
                vPole = v;
            }
        }

        var onSurface = new LineCurve2D(new Point2D(0, vPole), new Direction2D(1, 0.01));
        var random = new Random(5);
        var poles = new Point3D[8];
        for (int i = 0; i < poles.Length; i++)
        {
            Point2D uv = onSurface.Value(6.0 * i / (poles.Length - 1));
            Point3D p = surface.Value(uv.X, uv.Y);
            poles[i] = new Point3D(p.X + 1e-6 * random.NextDouble(), p.Y, p.Z);
        }

        // A Bézier-like B-spline over [0, 6] near the curve
        var curve = new BSplineCurve3D(poles, [0, 6], [8, 8], 7);
        Bar("revolution pole", curve, onSurface, surface, 0, 6);
    }

    // ---------------- Periodic B-splines ----------------

    // A periodic 2D B-spline loop in a box, its knots uneven; and a periodic 3D curve near S of it (the same knots)
    private static (BSplineCurve3D Curve, BSplineCurve2D OnSurface) PeriodicNear(Surface surface, Random random, double uc, double vc,
                                                                                  double ru, double rv, double noise, bool weighted, double shift = 0)
    {
        const int n = 9;
        var knots = new double[n + 1];
        var mults = new int[n + 1];
        for (int i = 0; i <= n; i++)
        {
            knots[i] = shift + i + (i == 0 || i == n ? 0 : (random.NextDouble() - 0.5) * 0.5);
            mults[i] = 1;
        }

        var uv = new Point2D[n];
        var poles = new Point3D[n];
        var weights = weighted ? new double[n] : [];
        for (int i = 0; i < n; i++)
        {
            double a = 2 * Math.PI * i / n;
            uv[i] = new Point2D(uc + (ru * Math.Cos(a)), vc + (rv * Math.Sin(a)));
            Point3D p = surface.Value(uv[i].X, uv[i].Y);
            poles[i] = new Point3D(p.X + noise * (random.NextDouble() - 0.5), p.Y + noise * (random.NextDouble() - 0.5),
                                   p.Z + noise * (random.NextDouble() - 0.5));
            if (weighted)
            {
                weights[i] = Math.Pow(10, -1.5 + 3 * random.NextDouble());
            }
        }

        return (new BSplineCurve3D(poles, knots, mults, 3, true, weights), new BSplineCurve2D(uv, knots, mults, 3, true));
    }

    public static TheoryData<string, string> PeriodicCurves()
    {
        var data = new TheoryData<string, string>();
        foreach (string surface in new[] { "plane", "cylinder", "cylinder-far", "plane-tiny", "plane-huge" })
        {
            foreach (string range in new[] { "base", "across", "two-periods", "negative", "at-seams", "shifted-knots" })
            {
                data.Add(surface, range);
            }
        }

        data.Add("cylinder", "rational");
        return data;
    }

    [Theory]
    [MemberData(nameof(PeriodicCurves))]
    public void Periodic_curves_meet_the_bar(string kind, string range)
    {
        double scale = kind switch { "plane-tiny" => 1e-3, "plane-huge" => 1e3, _ => 1 };
        double far = kind == "cylinder-far" ? 1e4 : 0;
        var at = new CoordinateSystem(At(far, 1, 0, 0, 0), new Direction3D(0.2, -0.3, 1), new Direction3D(1, 0.4, 0.1));
        Surface surface = kind.StartsWith("plane", StringComparison.Ordinal) ? new PlaneSurface(at) : new CylindricalSurface(at, 4);
        (double uc, double vc, double ru, double rv) = surface is PlaneSurface ? (0.5 * scale, 0.2 * scale, 3 * scale, 2 * scale) : (3.0, 0.5, 2.5, 2.0);
        foreach (double noise in new[] { 1e-3 * scale, 1e-7 * scale })
        {
            var random = new Random(range.Length * 7 + kind.Length + (noise > 1e-5 * scale ? 1 : 2));
            double shift = range == "shifted-knots" ? 0.123456789 : 0;
            (BSplineCurve3D c3, BSplineCurve2D c2) = PeriodicNear(surface, random, uc, vc, ru, rv, noise, range == "rational", shift);
            double k0 = c3.FirstParameter, p = c3.LastParameter - c3.FirstParameter;
            (double first, double last) = range switch
            {
                "base" or "rational" => (k0, k0 + p),
                "across" => (k0 + (0.37 * p), k0 + (1.21 * p)),
                "two-periods" => (k0 + (0.6 * p), k0 + (2.45 * p)),
                "negative" => (k0 - (0.71 * p), k0 + (0.33 * p)),
                "at-seams" => (k0 + p, k0 + (2 * p)),
                _ => (k0 + (2.5 * p), k0 + (3.9 * p)),
            };
            Bar($"periodic curve on {kind} {range} noise {noise:G2} [{first:G6}, {last:G6}]", c3, c2, surface, first, last);
        }
    }

    // ElSLib's torus evaluator sets to 0 each frame coefficient at most 10·(R + r)·ε in doubles (OCC620): a circle of
    // the torus itself, its distance from the formula's surface at rounding, must have a bound that holds that
    // zeroing too (at u = π/2 the evaluator drops the X term), and so is at least it (review of BPE2)
    [Theory]
    [InlineData(1.0, 0.0)]
    [InlineData(1.0, 1e4)]
    [InlineData(1e3, 0.0)]
    public void A_torus_bound_holds_its_evaluators_zeroing(double scale, double far)
    {
        double major = 9 * scale, minor = 2 * scale, v0 = 0.8;
        var at = new CoordinateSystem(new Point3D(far, -0.7 * far, 0.3 * far), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0));
        var torus = new ToroidalSurface(at, major, minor);
        var center = new Point3D(far, -0.7 * far, (0.3 * far) + (minor * Math.Sin(v0)));
        var circle = new CircleCurve3D(new Frame3D(center, new Direction3D(0, 0, 1), new Direction3D(1, 0, 0)), major + (minor * Math.Cos(v0)));
        var line = new LineCurve2D(new Point2D(0, v0), new Direction2D(1, 0));
        double zeroing = 10 * (major + minor) * 2.220446049250313E-16;
        CurveOnSurfaceBound bound = CurveOnSurfaceProof.Of(circle, Placement.Identity, line, torus, Placement.Identity, 0.2, 3.0, 1e-9 * scale);
        double atHalfPi = circle.Value(Math.PI / 2).DistanceTo(torus.Value(Math.PI / 2, v0));
        double dense = 0;
        for (int i = 0; i <= 20000; i++)
        {
            double t = 0.2 + (2.8 * i / 20000);
            dense = Math.Max(dense, circle.Value(t).DistanceTo(torus.Value(t, v0)));
        }

        output.WriteLine($"torus x{scale} far {far}: {bound.Verdict} bound {bound.Bound:R} ({bound.Pieces}); zeroing {zeroing:R}; at π/2 {atHalfPi:R}; dense {dense:R}");
        Assert.Equal(CurveOnSurfaceVerdict.Proved, bound.Verdict);
        Assert.True(bound.Bound >= zeroing, "the bound leaves out the evaluator's zeroing");
        Assert.True(bound.Bound >= atHalfPi && bound.Bound >= dense, "the bound is under the evaluator's distance");
    }

    // A rational B-spline surface whose patch weights differ by an ulp is evaluated as not rational
    // (SurfaceBSplSLib's PrepareEval): it is modelled so, and the bound holds the evaluator's points (review of BPE2)
    [Fact]
    public void A_patch_with_weights_an_ulp_apart_is_modelled_as_its_evaluator_takes_it()
    {
        const int nu = 4, nv = 4;
        var poles = new Point3D[nu * nv];
        var weights = new double[nu * nv];
        for (int i = 0; i < nu; i++)
        {
            for (int j = 0; j < nv; j++)
            {
                poles[(i * nv) + j] = new Point3D(i, j, Math.Sin(i + (0.7 * j)));
                weights[(i * nv) + j] = (i + j) % 2 == 0 ? 3.0 : Math.BitIncrement(3.0);
            }
        }

        var surface = new BSplineSurface(new Grid<Point3D>(poles, nu, nv), [0, 1], [0, 1], [4, 4], [4, 4], 3, 3, false, false,
                                         new Grid<double>(weights, nu, nv));
        var random = new Random(3);
        (BSplineCurve3D c3, BSplineCurve2D c2) = Near(surface, random, 0.05, 0.95, 0.05, 0.95, 6, 3, 1e-6, false);
        Bar("weights an ulp apart", c3, c2, surface, c3.FirstParameter, c3.LastParameter);
    }

    // A periodic cubic whose knots (the seam among them) have multiplicity 3, its degree, so only C0 there: ranges
    // starting and ending exactly on a knot, in its own period and 1000 periods away (the knots moved there are exact
    // doubles), and on the seam: the span holding each end is the evaluator's, the neighbour's agrees there only in
    // value (review of BPE2)
    [Theory]
    [InlineData(0, 0.0, 1.0)]
    [InlineData(0, 0.0, 0.5)]
    [InlineData(1000, 0.0, 1.0)]
    [InlineData(1000, 0.25, 1.75)]
    [InlineData(-3, 0.5, 2.0)]
    public void Periodic_curves_with_C0_knots_ending_exactly_on_them(int periods, double from, double to)
    {
        var plane = new PlaneSurface(new CoordinateSystem(new Point3D(1, 2, 3), new Direction3D(0.2, -0.3, 1), new Direction3D(1, 0.4, 0.1)));
        double[] knots = [0, 1, 2, 3, 4];
        int[] mults = [3, 1, 3, 1, 3];
        const int n = 8;
        var uv = new Point2D[n];
        var poles = new Point3D[n];
        var random = new Random(41);
        for (int i = 0; i < n; i++)
        {
            double a = 2 * Math.PI * i / n;
            uv[i] = new Point2D(3 * Math.Cos(a), 2 * Math.Sin(a) + (0.4 * Math.Cos(3 * a)));
            Point3D p = plane.Value(uv[i].X, uv[i].Y);
            poles[i] = new Point3D(p.X + (1e-4 * random.NextDouble()), p.Y - (1e-4 * random.NextDouble()), p.Z + (1e-4 * random.NextDouble()));
        }

        var c3 = new BSplineCurve3D(poles, knots, mults, 2 + 1, true);
        var c2 = new BSplineCurve2D(uv, knots, mults, 3, true);
        double period = 4, first = (periods * period) + (from * period), last = (periods * period) + (to * period);
        Bar($"periodic C0 knots m={periods} [{first}, {last}]", c3, c2, plane, first, last);
    }

    // A wavy bicubic, periodic in u (or v), over 7 spans, rational where asked
    private static BSplineSurface PeriodicSurface(bool inU, bool rational, double scale, double far)
    {
        const int np = 7, nq = 8;
        int nu = inU ? np : nq, nv = inU ? nq : np;
        var poles = new Point3D[nu * nv];
        var weights = new double[nu * nv];
        for (int i = 0; i < nu; i++)
        {
            for (int j = 0; j < nv; j++)
            {
                int around = inU ? i : j, along = inU ? j : i;
                double a = 2 * Math.PI * around / np;
                poles[(i * nv) + j] = At(far, scale, (3 + (0.4 * Math.Sin(along + around))) * Math.Cos(a), (3 + (0.3 * Math.Cos(along))) * Math.Sin(a), along);
                weights[(i * nv) + j] = rational ? Math.Pow(4, Math.Cos((i * 1.3) + j)) : 1;
            }
        }

        double[] periodicKnots = [0, 1, 2.1, 3, 3.8, 5, 6, 7];
        int[] periodicMults = [1, 1, 1, 1, 1, 1, 1, 1];
        double[] clampedKnots = [0, 1, 2, 3, 4, 5];
        int[] clampedMults = [4, 1, 1, 1, 1, 4];
        return inU
            ? new BSplineSurface(new Grid<Point3D>(poles, nu, nv), periodicKnots, clampedKnots, periodicMults, clampedMults, 3, 3, true, false,
                                 rational ? new Grid<double>(weights, nu, nv) : default)
            : new BSplineSurface(new Grid<Point3D>(poles, nu, nv), clampedKnots, periodicKnots, clampedMults, periodicMults, 3, 3, false, true,
                                 rational ? new Grid<double>(weights, nu, nv) : default);
    }

    public static TheoryData<string, double, double> PeriodicSurfaces()
    {
        var data = new TheoryData<string, double, double>();
        foreach (string kind in new[] { "u", "v", "u-rational" })
        {
            data.Add(kind, 1, 0);
            data.Add(kind, 1e-3, 0);
            data.Add(kind, 1e3, 0);
            data.Add(kind, 1, 1e4);
        }

        return data;
    }

    [Theory]
    [MemberData(nameof(PeriodicSurfaces))]
    public void Periodic_surfaces_meet_the_bar(string kind, double scale, double far)
    {
        bool inU = kind.StartsWith('u');
        BSplineSurface surface = PeriodicSurface(inU, kind.EndsWith("rational", StringComparison.Ordinal), scale, far);
        foreach (double noise in new[] { 1e-3 * scale, 1e-7 * scale })
        {
            var random = new Random(kind.Length * 5 + (noise > 1e-5 * scale ? 1 : 2));
            // across the seam at 7 (and the next at 14), the other parameter within [0.1, 4.9]
            (double u0, double u1, double v0, double v1) = inU ? (5.3, 15.1, 0.1, 4.9) : (0.1, 4.9, -1.7, 8.6);
            (BSplineCurve3D c3, BSplineCurve2D c2) = Near(surface, random, u0, u1, v0, v1, 12, 3, noise, false);
            Bar($"periodic surface in {kind} x{scale} far {far} noise {noise:G2}", c3, c2, surface, c3.FirstParameter, c3.LastParameter);
        }
    }

    // The periodic models' reading of the poles (unperiodized pole i is stored pole i mod n) is the evaluator's: the
    // exact evaluation (which reads them so too) against Kerf's in doubles, inside and outside the period
    [Fact]
    public void Periodic_poles_are_read_as_the_evaluator_reads_them()
    {
        var random = new Random(9);
        var plane = new PlaneSurface(new CoordinateSystem(new Point3D(0, 0, 0), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0)));
        foreach (bool weighted in new[] { false, true })
        {
            (BSplineCurve3D c3, BSplineCurve2D c2) = PeriodicNear(plane, random, 0, 0, 3, 2, 1e-3, weighted, 0.37);
            double k0 = c3.FirstParameter, p = c3.LastParameter - k0;
            for (int i = 0; i <= 400; i++)
            {
                double t = k0 - p + (3 * p * i / 400);
                Fx[] e3 = ExactGeometry.Curve(c3, Fx.Of(t)).P, e2 = ExactGeometry.Curve(c2, Fx.Of(t)).P;
                Point3D v3 = c3.Value(t);
                Point2D v2 = c2.Value(t);
                Assert.True(Math.Abs(e3[0].ToDouble() - v3.X) + Math.Abs(e3[1].ToDouble() - v3.Y) + Math.Abs(e3[2].ToDouble() - v3.Z) < 1e-12, $"3D at {t}");
                Assert.True(Math.Abs(e2[0].ToDouble() - v2.X) + Math.Abs(e2[1].ToDouble() - v2.Y) < 1e-12, $"2D at {t}");
            }
        }

        foreach (bool inU in new[] { true, false })
        {
            BSplineSurface surface = PeriodicSurface(inU, true, 1, 0);
            for (int i = 0; i <= 60; i++)
            {
                for (int j = 0; j <= 20; j++)
                {
                    double around = -7 + (21.0 * i / 60), along = 5.0 * j / 20;
                    (double u, double v) = inU ? (around, along) : (along, around);
                    Fx[] e = ExactGeometry.Surface(surface, Fx.Of(u), Fx.Of(v));
                    Point3D q = surface.Value(u, v);
                    Assert.True(Math.Abs(e[0].ToDouble() - q.X) + Math.Abs(e[1].ToDouble() - q.Y) + Math.Abs(e[2].ToDouble() - q.Z) < 1e-11, $"surface at {u}, {v}");
                }
            }
        }

        // and revolution and extrusion by the exact formulas against the evaluator
        (RevolutionSurface revolution, _, _) = Revolution("rational", 1, 0);
        var extrusion = new ExtrusionSurface(Wavy(0, 1, true, 2), s_extrusion);
        for (int i = 0; i <= 40; i++)
        {
            double u = 0.1 + (6.0 * i / 40), v = 0.05 + (5.9 * i / 40);
            foreach ((Surface s, double a, double b) in new[] { ((Surface)revolution, u, v), (extrusion, 7.9 * i / 40, u - 3) })
            {
                Fx[] e = ExactGeometry.Surface(s, Fx.Of(a), Fx.Of(b));
                Point3D q = s.Value(a, b);
                Assert.True(Math.Abs(e[0].ToDouble() - q.X) + Math.Abs(e[1].ToDouble() - q.Y) + Math.Abs(e[2].ToDouble() - q.Z) < 1e-12, $"{s.GetType().Name} at {a}, {b}");
            }
        }
    }

    // ---------------- Parabolas ----------------

    public static TheoryData<double, double> Parabolas() => new() { { 1, 0 }, { 1e-3, 0 }, { 1e3, 0 }, { 1, 1e4 }, { 1, 1e6 } };

    // A 3D parabola against a 2D parabola on a plane, the 3D one's frame tilted a little off the plane
    [Theory]
    [MemberData(nameof(Parabolas))]
    public void Parabolas_meet_the_bar(double scale, double far)
    {
        var at = new CoordinateSystem(At(far, scale, 1, 2, 3), new Direction3D(0.2, -0.3, 1), new Direction3D(1, 0.4, 0.1));
        var plane = new PlaneSurface(at);
        var frame2 = new Frame2D(new Point2D(0.3 * scale, -0.2 * scale), new Direction2D(0.6, 0.8), new Direction2D(-0.8, 0.6));
        var onSurface = new ParabolaCurve2D(frame2, 0.8 * scale);
        foreach (double tilt in new[] { 1e-3, 1e-7 })
        {
            Point3D o = plane.Value(frame2.Origin.X, frame2.Origin.Y);
            Point3D xEnd = plane.Value(frame2.Origin.X + frame2.XDirection.X, frame2.Origin.Y + frame2.XDirection.Y);
            Point3D yEnd = plane.Value(frame2.Origin.X + frame2.YDirection.X, frame2.Origin.Y + frame2.YDirection.Y);
            Vector3D x = new(xEnd.X - o.X, xEnd.Y - o.Y, xEnd.Z - o.Z), y = new(yEnd.X - o.X, yEnd.Y - o.Y, yEnd.Z - o.Z);
            Vector3D n = x.Cross(y);
            Vector3D yTilted = y + (n * tilt);
            var frame3 = new Frame3D(o, new Direction3D(x.Cross(yTilted)), new Direction3D(x));
            var curve = new ParabolaCurve3D(frame3, 0.8 * scale);
            double half = 3 * scale;
            Bar($"parabola x{scale} far {far} tilt {tilt:G2}", curve, onSurface, plane, -half, 1.3 * half);
        }
    }

    // ---------------- Offsets ----------------

    public static TheoryData<double, double, bool> OffsetCurves() =>
        new() { { 1, 0, false }, { 1, 0, true }, { 1e-3, 0, false }, { 1e3, 0, true }, { 1, 1e4, false }, { 1, 1e6, true } };

    // A 3D offset curve (of a planar B-spline lifted a little out of the plane, moved a little within it) against a 2D
    // offset curve of the same B-spline's (x, y), on the plane z = 0 placed far
    [Theory]
    [MemberData(nameof(OffsetCurves))]
    public void Offset_curves_meet_the_bar(double scale, double far, bool rational)
    {
        var plane = new PlaneSurface(new CoordinateSystem(new Point3D(far, -0.7 * far, 0), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0)));
        foreach (double noise in new[] { 1e-3 * scale, 1e-7 * scale })
        {
            var random = new Random((int)(noise / scale * 1e7) + (rational ? 3 : 0));
            const int n = 10;
            var uv = new Point2D[n];
            var poles = new Point3D[n];
            var weights = rational ? new double[n] : [];
            for (int i = 0; i < n; i++)
            {
                uv[i] = new Point2D(scale * 0.8 * i, scale * Math.Sin(0.7 * i));
                poles[i] = new Point3D(far + uv[i].X + (noise * random.NextDouble()), -0.7 * far + uv[i].Y, noise * (random.NextDouble() - 0.5));
                if (rational)
                {
                    weights[i] = Math.Pow(10, -1 + 2 * random.NextDouble());
                }
            }

            double[] knots = [0, 1, 2, 3, 4, 5, 6, 7];
            int[] mults = [4, 1, 1, 1, 1, 1, 1, 4];
            var basis2 = new BSplineCurve2D(uv, knots, mults, 3, false, weights);
            var basis3 = new BSplineCurve3D(poles, knots, mults, 3, false, weights);
            double d = 0.4 * scale;
            var c2 = new OffsetCurve2D(basis2, d);
            var c3 = new OffsetCurve3D(basis3, d, new Direction3D(0, 0, 1));
            Bar($"offset curves x{scale} far {far} rational {rational} noise {noise:G2}", c3, c2, plane, 0.01, 6.99);
        }
    }

    public static TheoryData<string, double, double> OffsetSurfaces()
    {
        var data = new TheoryData<string, double, double>();
        foreach (string kind in new[] { "spline", "near-focal", "nearer-focal", "cylinder", "revolution" })
        {
            data.Add(kind, 1, 0);
            data.Add(kind, 1e-3, 0);
            data.Add(kind, 1e3, 0);
            data.Add(kind, 1, 1e4);
        }

        return data;
    }

    // A quarter cylinder of radius R as a rational quadratic B-spline (normal outward), offset by d
    private static BSplineSurface QuarterCylinder(double scale, double far)
    {
        double r = 2 * scale;
        Point3D[] poles =
        [
            At(far, 1, r, 0, 0), At(far, 1, r, 0, 3 * scale),
            At(far, 1, r, r, 0), At(far, 1, r, r, 3 * scale),
            At(far, 1, 0, r, 0), At(far, 1, 0, r, 3 * scale),
        ];
        double w = Math.Sqrt(0.5);
        return new BSplineSurface(new Grid<Point3D>(poles, 3, 2), [0, 1], [0, 1], [3, 3], [2, 2], 2, 1, false, false,
                                  new Grid<double>(new double[] { 1, 1, w, w, 1, 1 }, 3, 2));
    }

    [Theory]
    [MemberData(nameof(OffsetSurfaces))]
    public void Offset_surfaces_meet_the_bar(string kind, double scale, double far)
    {
        Surface basis;
        double offset;
        (double u0, double u1, double v0, double v1) box;
        switch (kind)
        {
            case "spline":
                basis = PeriodicSurface(false, true, scale, far);
                offset = 0.3 * scale;
                box = (0.1, 4.9, 0.3, 6.7);
                break;
            case "near-focal":
            case "nearer-focal":
                // inward towards the axis: the offset's radius 2·(1 − 0.98) or 2·(1 − 0.999) of the scale
                basis = QuarterCylinder(scale, far);
                offset = (kind == "near-focal" ? -1.96 : -1.998) * scale;
                box = (0.05, 0.95, 0.05, 0.95);
                break;
            case "cylinder":
                // an equivalent surface exists: the offset evaluates as a cylinder of radius r + d
                basis = new CylindricalSurface(new CoordinateSystem(At(far, scale, 0, 0, 0), new Direction3D(0.2, -0.3, 1), new Direction3D(1, 0.4, 0.1)), 3 * scale);
                offset = 0.7 * scale;
                box = (0.3, 5.9, -2 * scale, 3 * scale);
                break;
            default:
                {
                    (RevolutionSurface revolution, double v0, double v1) = Revolution("rational", scale, far);
                    basis = revolution;
                    offset = 0.5 * scale;
                    box = (0.1, 6.1, v0, v1);
                    break;
                }
        }

        var surface = new OffsetSurface(basis, offset);
        foreach (double noise in new[] { 1e-3 * scale, 1e-7 * scale })
        {
            var random = new Random(kind.Length * 3 + (noise > 1e-5 * scale ? 1 : 2));
            (BSplineCurve3D c3, BSplineCurve2D c2) = Near(surface, random, box.u0, box.u1, box.v0, box.v1, 10, 3, noise, false);
            Bar($"offset of {kind} by {offset:G3} x{scale} far {far} noise {noise:G2}", c3, c2, surface, c3.FirstParameter, c3.LastParameter);
        }
    }

    public static TheoryData<string, double, double> Tight()
    {
        var data = new TheoryData<string, double, double>();
        foreach (string kind in new[] { "extrusion-u", "extrusion-v", "revolution-u", "revolution-v", "offset-v", "offset-cylinder-u" })
        {
            foreach (double delta in new[] { 1e-7, 1e-10 })
            {
                data.Add(kind, delta, 0);
                data.Add(kind, delta, 1e4);
            }
        }

        return data;
    }

    // The tight regime of Boolean tolerances: a 3D curve that is S of the curve on it moved by δ (the cancellation the
    // models must keep), along an iso line of the new surfaces: a target a ten-thousandth under the largest never
    // proved; one a thousandth over proved at δ = 1e-7, and at δ = 1e-10 one 1e-12 over (a hundredth), the margin a
    // Boolean's tolerance of 1e-7 carries (1e-5 of it): a thousandth of 1e-10 is under the models' rounding at a
    // point here, about 1e-13 on geometry of size 5 (cosine and sine taken within 8 ulps, de Boor's steps on weights
    // 1e-2 to 1e2, the unit axis), and stays Unproved, never Proved wrongly (decision 98901)
    [Theory]
    [MemberData(nameof(Tight))]
    public void Tight_curves_on_the_new_surfaces_meet_the_bar(string kind, double delta, double far)
    {
        var move = new Vector3D(0.6 * delta, -0.48 * delta, 0.64 * delta);
        Curve3D curve;
        Curve2D onSurface;
        Surface surface;
        double first, last;
        switch (kind)
        {
            case "extrusion-u":
                {
                    // v = 1.3: the basis curve moved by 1.3·D, and by δ
                    BSplineCurve3D basis = Wavy(far, 1, true, 4);
                    surface = new ExtrusionSurface(basis, s_extrusion);
                    Vector3D d = new Vector3D(s_extrusion.X, s_extrusion.Y, s_extrusion.Z) * 1.3;
                    curve = (Curve3D)basis.Translated(d + move);
                    onSurface = new LineCurve2D(new Point2D(0, 1.3), new Direction2D(1, 0));
                    (first, last) = (0.05, 7.95);
                    break;
                }

            case "extrusion-v":
                {
                    BSplineCurve3D basis = Wavy(far, 1, true, 4);
                    surface = new ExtrusionSurface(basis, s_extrusion);
                    curve = new LineCurve3D(new Axis3D(basis.Value(3.7).Translated(move), s_extrusion));
                    onSurface = new LineCurve2D(new Point2D(3.7, 0), new Direction2D(0, 1));
                    (first, last) = (-4, 5);
                    break;
                }

            case "revolution-u":
                {
                    // v = 2.2: the circle the basis's point there turns on, its radius δ more
                    (RevolutionSurface revolution, _, _) = Revolution("rational", 1, far);
                    surface = revolution;
                    Point3D p = revolution.BasisCurve.Value(2.2);
                    Axis3D axis = revolution.Axis;
                    Vector3D z = new(axis.Direction);
                    Vector3D w = new(p.X - axis.Origin.X, p.Y - axis.Origin.Y, p.Z - axis.Origin.Z);
                    Vector3D along = z * w.Dot(z);
                    Vector3D radial = w - along;
                    Point3D center = axis.Origin.Translated(along);
                    curve = new CircleCurve3D(new Frame3D(center, axis.Direction, new Direction3D(radial)), radial.Magnitude + delta);
                    onSurface = new LineCurve2D(new Point2D(0, 2.2), new Direction2D(1, 0));
                    (first, last) = (0.2, 6.1);
                    break;
                }

            case "revolution-v":
                {
                    // u = 0.9: the basis turned by 0.9 about the axis, and moved by δ
                    (RevolutionSurface revolution, double v0, double v1) = Revolution("rational", 1, far);
                    surface = revolution;
                    var turn = new Transform3D().WithRotation(revolution.Axis, Angle.FromRadians(0.9));
                    curve = (Curve3D)((Curve3D)revolution.BasisCurve.Transformed(turn)).Translated(move);
                    onSurface = new LineCurve2D(new Point2D(0.9, 0), new Direction2D(0, 1));
                    (first, last) = (v0, v1);
                    break;
                }

            case "offset-cylinder-u":
                {
                    // the offset of a cylinder: its equivalent surface; v = 0.4, the circle of radius r + d + δ
                    var at = new CoordinateSystem(At(far, 1, 0, 0, 0), new Direction3D(0.2, -0.3, 1), new Direction3D(1, 0.4, 0.1));
                    surface = new OffsetSurface(new CylindricalSurface(at, 3), 0.7);
                    Point3D center = at.Origin.Translated(new Vector3D(at.ZDirection) * 0.4);
                    curve = new CircleCurve3D(new Frame3D(center, at.ZDirection, at.XDirection), 3.7 + delta);
                    onSurface = new LineCurve2D(new Point2D(0, 0.4), new Direction2D(1, 0));
                    (first, last) = (0.2, 6.1);
                    break;
                }

            default:
                {
                    // the offset of a quarter cylinder (a rational B-spline) near its focal distance, along v at u = 0.37:
                    // a straight line, the 3D curve a degree 1 B-spline through its ends moved by δ
                    var offset = new OffsetSurface(QuarterCylinder(1, far), -1.96);
                    surface = offset;
                    Point3D a = offset.Value(0.37, 0).Translated(move), b = offset.Value(0.37, 1).Translated(move);
                    curve = new BSplineCurve3D([a, b], [0, 1], [2, 2], 1);
                    onSurface = new LineCurve2D(new Point2D(0.37, 0), new Direction2D(0, 1));
                    (first, last) = (0, 1);
                    break;
                }
        }

        (double largest, double at2) = Measure(curve, onSurface, surface, first, last);
        double margin = delta < 1e-9 ? 1e-2 : 1e-3;
        CurveOnSurfaceBound over = CurveOnSurfaceProof.Of(curve, Placement.Identity, onSurface, surface, Placement.Identity, first, last, largest * (1 + margin));
        CurveOnSurfaceBound thousandth = CurveOnSurfaceProof.Of(curve, Placement.Identity, onSurface, surface, Placement.Identity, first, last, largest * (1 + 1e-3));
        CurveOnSurfaceBound under = CurveOnSurfaceProof.Of(curve, Placement.Identity, onSurface, surface, Placement.Identity, first, last, largest * (1 - 1e-4));
        output.WriteLine($"{kind} δ {delta:G3} far {far}: largest {largest:R} at {at2:G6}; +{margin:G1} {over.Verdict} {over.Bound:R} ({over.Pieces}) {over.Reason}; " +
                         $"+1e-3 {thousandth.Verdict} ({thousandth.Pieces}); −1e-4 {under.Verdict} w {under.Witness:R} ({under.Pieces}) {under.Reason}");
        Assert.NotEqual(CurveOnSurfaceVerdict.Refuted, thousandth.Verdict);
        Assert.True(largest > 0.5 * delta, "the measure missed the move");
        Assert.Equal(CurveOnSurfaceVerdict.Proved, over.Verdict);
        Assert.True(over.Bound >= largest);
        Assert.NotEqual(CurveOnSurfaceVerdict.Proved, under.Verdict);
    }

    // A placement on the new kinds: a revolution surface rotated and moved
    [Fact]
    public void A_placed_revolution_meets_the_bar()
    {
        (RevolutionSurface surface, double v0, double v1) = Revolution("rational", 1, 0);
        var random = new Random(23);
        (BSplineCurve3D local, BSplineCurve2D onSurface) = Near(surface, random, 0.1, 6.1, v0, v1, 9, 4, 1e-6, false);
        var transform = new Transform3D()
            .WithRotation(new Axis3D(new Point3D(1, 2, 3), new Direction3D(0.3, 0.5, 0.8)), Angle.FromRadians(0.77))
            .WithTranslationPart(new Vector3D(3e3, -2e3, 5e2));
        var placedCurve = (BSplineCurve3D)local.Transformed(transform);
        Bar("placed revolution", placedCurve, onSurface, surface, local.FirstParameter, local.LastParameter, transform);
    }

    // The inverse square root model holds its function, and is refused where the series can't converge
    [Fact]
    public void Inverse_square_root_models_hold_their_functions()
    {
        var space = new TaylorSpace(10, 0.05);
        Taylor x = space.Affine(Enclosure.Of(1.25), Enclosure.Of(1));
        Taylor f = space.Add(space.Multiply(x, x), Enclosure.Of(0.5));
        Assert.True(space.TryInverseSqrt(f, out Taylor g));
        for (int i = 0; i <= 400; i++)
        {
            double tau = -0.05 + (0.1 * i / 400);
            double value = 1.25 + tau;
            double expected = 1 / Math.Sqrt((value * value) + 0.5);
            Enclosure at = g.Rest;
            Enclosure power = Enclosure.Of(1);
            for (int k = 0; k < g.Terms.Length; k++)
            {
                at = at + (g.Terms[k] * power);
                power = power * Enclosure.Of(tau);
            }

            double slack = 4e-16 * expected;
            Assert.True(at.Low - slack <= expected && expected <= at.High + slack, $"{expected:R} outside [{at.Low:R}, {at.High:R}] at {tau}");
            Assert.True(at.High - at.Low < 1e-12, $"model too wide: {at.High - at.Low}");
        }

        // x² over [−0.05, 0.05] about 0: the range holds 0, refused
        Taylor near = space.Multiply(space.Affine(Enclosure.Of(0), Enclosure.Of(1)), space.Affine(Enclosure.Of(0), Enclosure.Of(1)));
        Assert.False(space.TryInverseSqrt(near, out _));
        // 1 + 30τ over [−0.05, 0.05]: strays past half its constant, refused
        Assert.False(space.TryInverseSqrt(space.Affine(Enclosure.Of(1), Enclosure.Of(30)), out _));
    }

    // An offset surface over an extrusion of an offset curve would need the curve's second derivative: Unsupported at
    // once, not a budget of pieces spent
    [Fact]
    public void An_offset_needing_second_derivatives_is_unsupported_at_once()
    {
        var profile = new OffsetCurve3D(Wavy(0, 1, false, 1), 0.2, new Direction3D(0, 0, 1));
        var surface = new OffsetSurface(new ExtrusionSurface(profile, s_extrusion), 0.1);
        var curve = new LineCurve3D(new Axis3D(new Point3D(0, 0, 0), new Direction3D(1, 0, 0)));
        var onSurface = new LineCurve2D(new Point2D(1, 0), new Direction2D(0, 1));
        CurveOnSurfaceBound bound = CurveOnSurfaceProof.Of(curve, Placement.Identity, onSurface, surface, Placement.Identity, 0, 1, 1e-3);
        output.WriteLine($"{bound.Verdict} ({bound.Pieces}) {bound.Reason}");
        Assert.Equal(CurveOnSurfaceVerdict.Unsupported, bound.Verdict);
        Assert.Equal(0, bound.Pieces);
    }

    // An offset curve whose basis has a cusp (a degenerate tangent): never proved there, never a wrong bound
    [Fact]
    public void An_offset_at_a_degenerate_tangent_is_never_proved_there()
    {
        // a planar cubic Bézier-like B-spline with a cusp at t = 0.5 (its two middle poles swapped across)
        Point2D[] uv = [new(0, 0), new(2, 1), new(0, 1), new(2, 0)];
        var basis2 = new BSplineCurve2D(uv, [0, 1], [4, 4], 3);
        double tCusp = -1;
        double least = double.PositiveInfinity;
        for (int i = 0; i <= 100000; i++)
        {
            double t = i / 100000.0;
            Vector2D d = basis2.DN(t, 1);
            if (d.Magnitude < least)
            {
                least = d.Magnitude;
                tCusp = t;
            }
        }

        output.WriteLine($"least |C'| {least:G3} at {tCusp}");
        var basis3 = new BSplineCurve3D([.. uv.Select(p => new Point3D(p.X, p.Y, 0))], [0, 1], [4, 4], 3);
        var plane = new PlaneSurface(new CoordinateSystem(new Point3D(0, 0, 0), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0)));
        var c2 = new OffsetCurve2D(basis2, 0.1, skipContinuityCheck: true);
        var c3 = new OffsetCurve3D(basis3, 0.1, new Direction3D(0, 0, 1), skipContinuityCheck: true);
        CurveOnSurfaceBound bound = CurveOnSurfaceProof.Of(c3, Placement.Identity, c2, plane, Placement.Identity, 0, 1, 1e-6, 400);
        output.WriteLine($"{bound.Verdict} {bound.Bound:G6} ({bound.Pieces}) {bound.Reason}");
        Assert.NotEqual(CurveOnSurfaceVerdict.Refuted, bound.Verdict);
        Assert.NotEqual(CurveOnSurfaceVerdict.Unsupported, bound.Verdict);
        if (least < 1e-6)
        {
            Assert.NotEqual(CurveOnSurfaceVerdict.Proved, bound.Verdict);
        }
    }
}
