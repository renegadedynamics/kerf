// Decisions 3436-3441: the BPE2 review's independent checks (round 1), kept as regression tests. Measure: Kerf's own evaluators (the objects), 2e5
// even samples plus every knot, the 60 largest local peaks refined by golden section.

using Kerf.Engine.Approximation;
using Kerf.Geometry;
using Kerf.Topology;
using Xunit.Abstractions;

namespace Kerf.Kernel.ModelingData.Tests;

public class CurveOnSurfaceProofReviewTests(ITestOutputHelper output)
{
    private static double Dist(Curve3D c3, Curve2D c2, Surface s, Transform3D? tr, double t)
    {
        Point2D uv = c2.Value(t);
        Point3D p = s.Value(uv.X, uv.Y);
        if (tr is { } m)
        {
            p = p.Transformed(m);
        }

        return c3.Value(t).DistanceTo(p);
    }

    internal static (double Largest, double At) Dense(Curve3D c3, Curve2D c2, Surface s, Transform3D? tr, double first, double last,
                                                     IEnumerable<double>? breaks = null, int n = 200000)
    {
        var ts = new List<double>(n + 64);
        for (int i = 0; i <= n; i++)
        {
            ts.Add(first + ((last - first) * i / n));
        }

        if (breaks is not null)
        {
            ts.AddRange(breaks.Where(b => b >= first && b <= last));
        }

        ts.Sort();
        double[] d = [.. ts.Select(t => Dist(c3, c2, s, tr, t))];
        var peaks = new List<int>();
        for (int i = 0; i < d.Length; i++)
        {
            if ((i == 0 || d[i - 1] <= d[i]) && (i + 1 == d.Length || d[i + 1] <= d[i]))
            {
                peaks.Add(i);
            }
        }

        double best = 0, at = first;
        foreach (int i in peaks.OrderByDescending(i => d[i]).Take(60))
        {
            if (d[i] > best)
            {
                best = d[i];
                at = ts[i];
            }

            double lo = ts[Math.Max(i - 1, 0)], hi = ts[Math.Min(i + 1, ts.Count - 1)];
            for (int step = 0; step < 80; step++)
            {
                double m1 = lo + ((hi - lo) * 0.381966), m2 = lo + ((hi - lo) * 0.618034);
                if (Dist(c3, c2, s, tr, m1) > Dist(c3, c2, s, tr, m2))
                {
                    hi = m2;
                }
                else
                {
                    lo = m1;
                }
            }

            double tt = 0.5 * (lo + hi), v = Dist(c3, c2, s, tr, tt);
            if (v > best)
            {
                best = v;
                at = tt;
            }
        }

        return (best, at);
    }

    private void Check(string name, Curve3D c3, Curve2D c2, Surface s, double first, double last, Transform3D? tr = null,
                       IEnumerable<double>? breaks = null)
    {
        (double largest, double at) = Dense(c3, c2, s, tr, first, last, breaks);
        Placement placement = tr is { } m ? new Placement(m) : Placement.Identity;
        CurveOnSurfaceBound under = CurveOnSurfaceProof.Of(c3, Placement.Identity, c2, s, placement, first, last, largest * (1 - 1e-3));
        CurveOnSurfaceBound over = CurveOnSurfaceProof.Of(c3, Placement.Identity, c2, s, placement, first, last, largest * (1 + 1e-3));
        output.WriteLine($"{name}: largest {largest:G10} at {at:R}; -1e-3 {under.Verdict} w {under.Witness:G10} ({under.Pieces}) {under.Reason}; " +
                         $"+1e-3 {over.Verdict} b {over.Bound:G10} ({over.Pieces}) {over.Reason}");
        Assert.NotEqual(CurveOnSurfaceVerdict.Unsupported, over.Verdict);
        Assert.NotEqual(CurveOnSurfaceVerdict.Proved, under.Verdict);
        Assert.NotEqual(CurveOnSurfaceVerdict.Refuted, over.Verdict);
        if (under.Verdict == CurveOnSurfaceVerdict.Refuted)
        {
            Assert.True(under.Witness <= largest * (1 + 1e-9), $"witness {under.Witness:R} above largest {largest:R}");
        }
    }

    // A 3D B-spline near S(c) (same knots as the 2D curve): poles of S at the 2D poles, placed, moved by noise
    private static BSplineCurve3D Near(Surface s, BSplineCurve2D c2, double[] knots, int[] mults, int degree, double noise, int seed,
                                       Transform3D? tr = null, double[]? weights = null)
    {
        var random = new Random(seed);
        var stored = c2.InternalPoles(); int n = stored.Length();
        var poles = new Point3D[n];
        for (int i = 0; i < n; i++)
        {
            Point2D uv = stored.Value(stored.Lower() + i);
            Point3D p = s.Value(uv.X, uv.Y);
            if (tr is { } m)
            {
                p = p.Transformed(m);
            }

            poles[i] = new Point3D(p.X + (noise * (random.NextDouble() - 0.5)), p.Y + (noise * (random.NextDouble() - 0.5)),
                                   p.Z + (noise * (random.NextDouble() - 0.5)));
        }

        return new BSplineCurve3D(poles, knots, mults, degree, false, weights ?? []);
    }

    private static (BSplineCurve2D C2, double[] Knots, int[] Mults) Wander(double t0, double t1, int spans, double u0, double u1,
                                                                            double v0, double v1, int seed)
    {
        var random = new Random(seed);
        var knots = new double[spans + 1];
        var mults = new int[spans + 1];
        for (int i = 0; i <= spans; i++)
        {
            knots[i] = t0 + ((t1 - t0) * i / spans);
            mults[i] = i == 0 || i == spans ? 4 : 1;
        }

        int count = spans + 3;
        var uv = new Point2D[count];
        for (int i = 0; i < count; i++)
        {
            double s = (double)i / (count - 1);
            uv[i] = new Point2D(u0 + ((u1 - u0) * s), v0 + ((v1 - v0) * (0.5 + (0.45 * Math.Sin((5 * s) + random.NextDouble())))));
        }

        return (new BSplineCurve2D(uv, knots, mults, 3), knots, mults);
    }

    // ---------------------------------------------------------------------------------------------------------------
    // Revolution: a basis crossing the axis transversally, and a smooth pole; mirrored placement

    private static RevolutionSurface CrossingRevolution(bool rational)
    {
        Point3D[] poles = [new(-1, 0, 0), new(-0.4, 0, 0.5), new(0.3, 0, 0.7), new(0.8, 0, 1.4), new(1.2, 0, 1.5)];
        double[] w = rational ? [1, 1e-3, 1e3, 0.5, 1] : [];
        var basis = new BSplineCurve3D(poles, [0, 1, 2], [4, 1, 4], 3, false, w);
        return new RevolutionSurface(basis, new Axis3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1)));
    }

    [Theory]
    [InlineData(false, false, 1e-4)]
    [InlineData(true, false, 1e-4)]
    [InlineData(false, true, 1e-4)]
    [InlineData(true, true, 1e-6)]
    public void Revolution_basis_crossing_the_axis(bool rational, bool mirrored, double noise)
    {
        RevolutionSurface s = CrossingRevolution(rational);
        // find v where the basis crosses x = 0
        double lo = 0, hi = 2;
        for (int i = 0; i < 200; i++)
        {
            double mid = 0.5 * (lo + hi);
            if (s.BasisCurve.Value(mid).X < 0)
            {
                lo = mid;
            }
            else
            {
                hi = mid;
            }
        }

        double vx = 0.5 * (lo + hi);
        (BSplineCurve2D c2, double[] knots, int[] mults) = Wander(0, 3, 9, 0.2, 5.8, vx - 0.3, vx + 0.3, 7);
        Transform3D? tr = mirrored ? Transform3D.Mirror(new Frame3D(new Point3D(1, 2, 3), new Direction3D(0.3, -0.5, 0.8))) : null;
        BSplineCurve3D c3 = Near(s, c2, knots, mults, 3, noise, 11, tr);
        Check($"rev cross r={rational} m={mirrored} n={noise}", c3, c2, s, 0, 3, tr, knots);
    }

    // ---------------------------------------------------------------------------------------------------------------
    // Periodic B-spline surface with multiplicity 2 at the seam and inside; far periods

    private static BSplineSurface SeamSurface(bool rational)
    {
        // u periodic: knots 0,1,2,3,4 mults 2,1,2,1,2 (degree 3): 6 poles; v clamped degree 2: 3 poles
        int nu = 6, nv = 3;
        var poles = new Point3D[nu * nv];
        var weights = new double[nu * nv];
        var random = new Random(3);
        for (int i = 0; i < nu; i++)
        {
            double a = 2 * Math.PI * i / nu;
            for (int j = 0; j < nv; j++)
            {
                double r = 2 + (0.3 * Math.Sin(i + j));
                poles[(i * nv) + j] = new Point3D(r * Math.Cos(a), r * Math.Sin(a), j + (0.2 * Math.Cos(3 * i)));
                weights[(i * nv) + j] = Math.Pow(10, -2 + (4 * random.NextDouble()));
            }
        }

        return new BSplineSurface(new Grid<Point3D>(poles, nu, nv), [0, 1, 2, 3, 4], [0, 1], [2, 1, 2, 1, 2], [3, 3], 3, 2, true, false,
                                  rational ? new Grid<double>(weights, nu, nv) : default);
    }

    [Theory]
    [InlineData(false, 0)]
    [InlineData(true, 0)]
    [InlineData(false, 1000)]
    [InlineData(true, 1000)]
    [InlineData(true, -7)]
    public void Periodic_surface_multiplicity_two_at_the_seam(bool rational, int periods)
    {
        BSplineSurface s = SeamSurface(rational);
        double shift = 4.0 * periods;
        // 2D curve crossing the seam (u = 0 + shift) and the interior double knot (u = 2), several times
        (BSplineCurve2D c2, double[] knots, int[] mults) = Wander(0, 1, 7, shift - 1.3, shift + 2.4, 0.1, 0.9, 5);
        BSplineCurve3D c3 = Near(s, c2, knots, mults, 3, 1e-4, 13);
        Check($"periodic surface r={rational} m={periods}", c3, c2, s, 0, 1, null, knots);
    }

    [Theory]
    [InlineData(0)]
    [InlineData(1000)]
    public void Periodic_surface_iso_line_ending_on_the_seam(int periods)
    {
        BSplineSurface s = SeamSurface(true);
        double shift = 4.0 * periods;
        // t is u: [shift − 1.5, shift], ending exactly on the seam
        var c2 = new LineCurve2D(new Point2D(0, 0.37), new Direction2D(1, 0));
        double first = shift - 1.5, last = shift;
        // 3D curve: a cubic B-spline over [first, last] near the iso line
        int spans = 6;
        var knots = new double[spans + 1];
        var mults = new int[spans + 1];
        for (int i = 0; i <= spans; i++)
        {
            knots[i] = first + ((last - first) * i / spans);
            mults[i] = i == 0 || i == spans ? 4 : 1;
        }

        var random = new Random(2);
        var poles = new Point3D[spans + 3];
        for (int i = 0; i < poles.Length; i++)
        {
            double u = first + ((last - first) * i / (poles.Length - 1));
            Point3D p = s.Value(u, 0.37);
            poles[i] = new Point3D(p.X + (1e-4 * random.NextDouble()), p.Y, p.Z - (1e-4 * random.NextDouble()));
        }

        var c3 = new BSplineCurve3D(poles, knots, mults, 3);
        Check($"periodic surface iso to seam m={periods}", c3, c2, s, first, last, null, knots);
    }

    // ---------------------------------------------------------------------------------------------------------------
    // Periodic rational curves with extreme weights, multiplicity 2 at the seam, m = 1000

    [Theory]
    [InlineData(0.0, -0.6, 0.7)]
    [InlineData(1000.0, -0.6, 0.7)]
    [InlineData(1000.0, -1.1, 0.0)]
    [InlineData(-3.0, 0.0, 6.4)]
    [InlineData(1000.0, 0.0, 9.0)]
    public void Periodic_rational_curves_extreme_weights(double periods, double from, double to)
    {
        // knots 0,1,2.2,3,4.5 mults 2,1,2,1,2 (degree 3): 6 poles, period 4.5
        double[] knots = [0, 1, 2.2, 3, 4.5];
        int[] mults = [2, 1, 2, 1, 2];
        var random = new Random(9);
        int n = 6;
        var p3 = new Point3D[n];
        var p2 = new Point2D[n];
        var w = new double[n];
        for (int i = 0; i < n; i++)
        {
            double a = 2 * Math.PI * i / n;
            double x = 3 * Math.Cos(a), y = 2 * Math.Sin(a);
            p2[i] = new Point2D(x, y);
            p3[i] = new Point3D(x, y, 1e-3 * Math.Sin(3 * a + 0.4));
            w[i] = i % 2 == 0 ? 1e-3 * (1 + random.NextDouble()) : 1e3 * (1 + random.NextDouble());
        }

        var c3 = new BSplineCurve3D(p3, knots, mults, 3, true, w);
        var c2 = new BSplineCurve2D(p2, knots, mults, 3, true, w);
        var plane = new PlaneSurface(new CoordinateSystem());
        double shift = 4.5 * periods;
        double first = shift + from, last = shift + to;
        var breaks = new List<double>();
        for (int m = -2; m <= 4; m++)
        {
            foreach (double k in knots)
            {
                breaks.Add(shift + k + (4.5 * m));
            }
        }

        Check($"periodic rational curve m={periods} [{from},{to}]", c3, c2, plane, first, last, null, breaks);
    }

    // ---------------------------------------------------------------------------------------------------------------
    // Offsets near the focal distance

    [Theory]
    [InlineData(-0.9999)]
    [InlineData(-0.99)]
    [InlineData(0.5)]
    public void Offset_of_a_rational_cylinder_near_its_focal_distance(double fraction)
    {
        // quarter circle radius 2, rational quadratic in u; linear in v
        const double r = 2, h = 0.70710678118654757;
        Point3D[] poles = [new(r, 0, 0), new(r, 0, 3), new(r, r, 0), new(r, r, 3), new(0, r, 0), new(0, r, 3)];
        double[] weights = [1, 1, h, h, 1, 1];
        var basis = new BSplineSurface(new Grid<Point3D>(poles, 3, 2), [0, 1], [0, 1], [3, 3], [2, 2], 2, 1, false, false,
                                       new Grid<double>(weights, 3, 2));
        var s = new OffsetSurface(basis, fraction * r);
        (BSplineCurve2D c2, double[] knots, int[] mults) = Wander(0, 1, 6, 0.05, 0.95, 0.1, 0.9, 4);
        BSplineCurve3D c3 = Near(s, c2, knots, mults, 3, 1e-5, 17);
        Check($"offset cylinder {fraction}", c3, c2, s, 0, 1, null, knots);
    }

    [Theory]
    [InlineData(-0.9999)]
    [InlineData(0.9999)]
    public void Offset_curves_near_their_focal_distance(double fraction)
    {
        // a periodic cubic loop near a circle of radius 1 (curvature about 1)
        int n = 8;
        var p2 = new Point2D[n];
        for (int i = 0; i < n; i++)
        {
            double a = 2 * Math.PI * i / n;
            p2[i] = new Point2D(1.15 * Math.Cos(a), 1.15 * Math.Sin(a));
        }

        double[] knots = [0, 1, 2, 3, 4, 5, 6, 7, 8];
        int[] mults = [1, 1, 1, 1, 1, 1, 1, 1, 1];
        var b2 = new BSplineCurve2D(p2, knots, mults, 3, true);
        var p3 = p2.Select(p => new Point3D(p.X, p.Y, 0)).ToArray();
        var b3 = new BSplineCurve3D(p3, knots, mults, 3, true);
        // the radius of curvature varies; pick the offset from the smallest
        double rmin = double.MaxValue;
        for (int i = 0; i < 4000; i++)
        {
            double t = 8.0 * i / 4000;
            var d1 = b2.Derivative(t, 1);
            var d2 = b2.Derivative(t, 2);
            double k = Math.Abs((d1.X * d2.Y) - (d1.Y * d2.X)) / Math.Pow((d1.X * d1.X) + (d1.Y * d1.Y), 1.5);
            rmin = Math.Min(rmin, 1 / k);
        }

        double d = fraction * rmin;
        var c2 = new OffsetCurve2D(b2, d);
        // 3D: the same offset (direction z: C' × z = (y', −x', 0), as the 2D normal), lifted by a small wave in z
        var c3raw = new OffsetCurve3D(b3, d, new Direction3D(0, 0, 1));
        var plane = new PlaneSurface(new CoordinateSystem(new Point3D(0, 0, 1e-5), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0)));
        Check($"offset curves {fraction} rmin {rmin:G6}", c3raw, c2, plane, -1.3, 5.2, null, knots.Select(k => k).Concat(knots.Select(k => k - 8)));
    }

    // ---------------------------------------------------------------------------------------------------------------
    // Offset of a surface of revolution near its axis: OCCT's revolution D1 zeroes ∂S/∂u within Precision.Confusion
    // of the axis, so its offset takes the singular branch there

    [Fact]
    public void Offset_of_a_revolution_near_its_axis_probe()
    {
        // cubic arch through the axis perpendicularly: a smooth pole at v = 0.5
        Point3D[] poles = [new(-1, 0, 0), new(-1, 0, 1), new(1, 0, 1), new(1, 0, 0)];
        var basis = new BSplineCurve3D(poles, [0, 1], [4, 4], 3);
        var rev = new RevolutionSurface(basis, new Axis3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1)));
        var off = new OffsetSurface(rev, 0.5);
        output.WriteLine($"offset rep: {off.HasEvalRepresentation}");
        foreach (double rho in new[] { 1e-5, 2e-7, 9e-8, 5e-8, 1e-8, 3e-9 })
        {
            double v = 0.5 + (rho / 3);
            Point3D b = basis.Value(v);
            var d1 = basis.Derivative(v, 1);
            // regular formula at u = 0: N ∝ (z', 0, −x')
            double len = Math.Sqrt((d1.X * d1.X) + (d1.Z * d1.Z));
            var regular = new Point3D(b.X + (0.5 * d1.Z / len), 0, b.Z - (0.5 * d1.X / len));
            string occt;
            try
            {
                Point3D o = off.Value(0, v);
                occt = $"{o} diff {o.DistanceTo(regular):G6}";
            }
            catch (Exception e)
            {
                occt = e.GetType().Name;
            }

            output.WriteLine($"rho {b.X:G6}: regular {regular}; evaluator {occt}");
            foreach (double u in new[] { 0.1, 0.5, 1.0, 2.0 })
            {
                var t = new Transform3D().WithRotation(new Axis3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1)), Angle.FromRadians(u));
                Point3D reg = regular.Transformed(t);
                try
                {
                    Point3D o = off.Value(u, v);
                    output.WriteLine($"   u {u}: evaluator {o} regular {reg} diff {o.DistanceTo(reg):G6}");
                }
                catch (Exception e)
                {
                    output.WriteLine($"   u {u}: {e.GetType().Name}");
                }
            }
        }
    }

    [Theory]
    [InlineData(5e-8)]
    [InlineData(2e-8)]
    public void Offset_of_a_revolution_near_its_axis(double rho)
    {
        Point3D[] poles = [new(-1, 0, 0), new(-1, 0, 1), new(1, 0, 1), new(1, 0, 0)];
        var basis = new BSplineCurve3D(poles, [0, 1], [4, 4], 3);
        var rev = new RevolutionSurface(basis, new Axis3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1)));
        const double d = 0.5;
        var off = new OffsetSurface(rev, d);
        // v where the basis is rho from the axis
        double lo = 0.5, hi = 0.6;
        for (int i = 0; i < 200; i++)
        {
            double mid = 0.5 * (lo + hi);
            if (basis.Value(mid).X < rho)
            {
                lo = mid;
            }
            else
            {
                hi = mid;
            }
        }

        double v = 0.5 * (lo + hi);
        Point3D b = basis.Value(v);
        var d1 = basis.Derivative(v, 1);
        double len = Math.Sqrt((d1.X * d1.X) + (d1.Z * d1.Z));
        // the regular offset's iso-v circle about the axis: radius x + d·z'/|C'|, height z − d·x'/|C'|
        double radius = b.X + (d * d1.Z / len), height = b.Z - (d * d1.X / len);
        var circle = new CircleCurve3D(new Frame3D(new Point3D(0, 0, height), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0)), Math.Abs(radius));
        var c2 = new LineCurve2D(new Point2D(0, v), new Direction2D(1, 0));
        (double largest, double at) = Dense(circle, c2, off, null, 0.1, 1.1, null, 20000);
        bool falseProved = false;
        foreach (double target in new[] { 1e-10, 1e-7, 1e-6, 1e-4, 1e-2 })
        {
            CurveOnSurfaceBound tight = CurveOnSurfaceProof.Of(circle, Placement.Identity, c2, off, Placement.Identity, 0.1, 1.1, target);
            output.WriteLine($"rho {b.X:G6} radius {radius:G6}: evaluator's largest {largest:G6} at {at:G6}; proof at {target}: {tight.Verdict} bound {tight.Bound:G6} ({tight.Pieces}) {tight.Reason}");
            falseProved |= tight.Verdict == CurveOnSurfaceVerdict.Proved && tight.Bound < largest;
        }

        Assert.False(falseProved, "false Proved: a bound under the evaluator's distance");
    }

    // ---------------------------------------------------------------------------------------------------------------
    // Extrusion of a periodic rational basis, far periods, mirrored placement

    [Theory]
    [InlineData(0, false)]
    [InlineData(1000, true)]
    public void Extrusion_of_a_periodic_basis_far_and_mirrored(int periods, bool mirrored)
    {
        double[] knots = [0, 1, 2.2, 3, 4.5];
        int[] mults = [2, 1, 2, 1, 2];
        int n = 6;
        var p3 = new Point3D[n];
        var w = new double[n];
        for (int i = 0; i < n; i++)
        {
            double a = 2 * Math.PI * i / n;
            p3[i] = new Point3D(3 * Math.Cos(a), 2 * Math.Sin(a), 0.3 * Math.Sin(2 * a));
            w[i] = i % 2 == 0 ? 1e-2 : 1e2;
        }

        var basis = new BSplineCurve3D(p3, knots, mults, 3, true, w);
        var s = new ExtrusionSurface(basis, new Direction3D(0.2, 0.1, 1));
        double shift = 4.5 * periods;
        (BSplineCurve2D c2, double[] tk, int[] tm) = Wander(0, 1, 7, shift - 1.2, shift + 5.5, -1, 1, 21);
        Transform3D? tr = mirrored ? Transform3D.Mirror(new Point3D(0.5, -1, 2)) : null;
        BSplineCurve3D c3 = Near(s, c2, tk, tm, 3, 1e-4, 23, tr);
        Check($"extrusion periodic m={periods} mirrored={mirrored}", c3, c2, s, 0, 1, tr, tk);
    }

    [TimingFact]
    [Trait("Category", "Timing")]
    public void Timing_probe()
    {
        var sw = System.Diagnostics.Stopwatch.StartNew();
        // BPE kinds: a B-spline curve near a cylinder and a torus; BPE2 kinds: revolution, periodic surface
        var cyl = new CylindricalSurface(new CoordinateSystem(), 2);
        var torus = new ToroidalSurface(new CoordinateSystem(), 3, 1);
        RevolutionSurface rev = CrossingRevolution(false);
        BSplineSurface seam = SeamSurface(true);
        var cases = new List<(string, Surface, double, double, double, double)>
        {
            ("cylinder", cyl, 0.1, 5.5, 0, 3), ("torus", torus, 0.1, 5.5, 0.2, 5), ("revolution", rev, 0.2, 5.8, 0.6, 1.2), ("seam", seam, -1.3, 2.4, 0.1, 0.9),
        };
        foreach ((string name, Surface s, double u0, double u1, double v0, double v1) in cases)
        {
            (BSplineCurve2D c2, double[] knots, int[] mults) = Wander(0, 1, 12, u0, u1, v0, v1, 31);
            BSplineCurve3D c3 = Near(s, c2, knots, mults, 3, 1e-7, 37);
            double largest = Dense(c3, c2, s, null, 0, 1, knots, 20000).Largest;
            sw.Restart();
            CurveOnSurfaceBound b = default;
            for (int k = 0; k < 5; k++)
            {
                b = CurveOnSurfaceProof.Of(c3, Placement.Identity, c2, s, Placement.Identity, 0, 1, largest * (1 + 1e-5));
            }

            output.WriteLine($"TIMING {name}: {sw.ElapsedMilliseconds / 5.0} ms {b.Verdict} ({b.Pieces})");
        }
    }
}
