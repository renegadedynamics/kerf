// Decision 3172 (P6, G2 review 3 N3): a point by length on a spline whose speed varies by orders of magnitude. The edge
// of a loft onto a rational face of weight 1e-3 is 836,190 long; one PositionAt took up to 0.9 s and 2001 per edge
// minutes, as each integral ran to every halving at each step of OCCT's search. Now it walks the panels its length
// settled on. Held against an independent arc length (adaptive Gauss-Legendre on the curve's derivative).
namespace Kerf.Modeling.Tests.Topology;

using System.Diagnostics;
using Kerf.Construction;
using Kerf.Modeling;
using static Kerf.Modeling.Operations;

public class StiffArcLengthTests
{
    private static Point3D P(double x, double y, double z) => new(x, y, z);

    private static readonly double[] X = [0, -0.5384693101056831, 0.5384693101056831, -0.9061798459386640, 0.9061798459386640];
    private static readonly double[] W = [0.5688888888888889, 0.4786286704993665, 0.4786286704993665, 0.2369268850561891, 0.2369268850561891];

    private static double Gauss(Func<double, double> f, double a, double b)
    {
        double m = (a + b) / 2, r = (b - a) / 2, s = 0;
        for (int i = 0; i < 5; i++)
        {
            s += W[i] * f(m + (r * X[i]));
        }
        return s * r;
    }

    private static double Adaptive(Func<double, double> f, double a, double b, double whole, double tol, int depth)
    {
        double m = (a + b) / 2, l = Gauss(f, a, m), r = Gauss(f, m, b);
        return depth > 40 || Math.Abs(l + r - whole) <= tol
            ? l + r
            : Adaptive(f, a, m, l, tol / 2, depth + 1) + Adaptive(f, m, b, r, tol / 2, depth + 1);
    }

    private static double Length(EdgeCurve c, double a, double b, double tol) =>
        Adaptive(u => c.Derivative(u, 1).Magnitude, a, b, Gauss(u => c.Derivative(u, 1).Magnitude, a, b), tol, 0);

    // The point at fraction t of the length, as the edge runs, by bisection on the independent length
    private static Point3D Truth(Edge e, double t, out double length)
    {
        var c = e.AsCurve();
        double a = c.Range.Minimum, b = c.Range.Maximum;
        length = Length(c, a, b, 1e-8);
        double tol = 1e-14 * Math.Max(1, length), target = (e.IsForward ? t : 1 - t) * length, lo = a, hi = b;
        for (int i = 0; i < 200 && hi - lo > 1e-16 * Math.Max(1, Math.Abs(hi)); i++)
        {
            double m = (lo + hi) / 2;
            if (Length(c, a, m, tol) < target)
            {
                lo = m;
            }
            else
            {
                hi = m;
            }
        }
        return c.Evaluate((lo + hi) / 2);
    }

    private static Shape RationalLoft()
    {
        const double w = 1e-3;
        var poles = new Point3D[6];
        for (int i = 0; i < 2; i++)
        {
            poles[i * 3] = P(10 * i, 0, 0);
            poles[(i * 3) + 1] = P(10 * i, 5, 0);
            poles[(i * 3) + 2] = P(10 * i, 10, 4);
        }
        var surface = new BSplineSurface(new Grid<Point3D>(poles, 2, 3), [0, 1], [0, 1], [2, 2], [3, 3], 1, 2,
                                         weights: new Grid<double>(new double[] { 1, w, 1, 1, w, 1 }, 2, 3));
        var face = ShapeFactory.FromSurface(surface, null, null, null, true).Value;
        Wire Line(Point3D a, Point3D b) => ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Line(a, b).Value]).Value;
        var made = SurfaceLoft([Line(P(0, 0, 0), P(10, 0, 0)), Line(P(0, -8, 2.56), P(10, -8, 2.56))],
                               new ModelLoftOptions { Start = new SectionCondition.Curvature([face], 1) });
        Assert.True(made.IsSuccess, made.IsSuccess ? "" : made.Error!.Message);
        return made.Value.Surface;
    }

    [Fact]
    public void A_point_by_length_on_the_loft_onto_a_rational_face_is_right_and_quick()
    {
        var edges = RationalLoft().Edges().ToList();
        var stiff = edges.Where(e => e.Length > 1e5).ToList();
        Assert.Equal(2, stiff.Count);
        // A cost guard, its bound stretched by the machine's load now (LoadFactor), so the suites side by side don't fail it
        TimeSpan bound = LoadFactor.Stretched(TimeSpan.FromSeconds(0.5));
        for (int i = 0; i < edges.Count; i++)
        {
            var e = edges[i];
            for (int k = 0; k <= 16; k++)
            {
                double t = k / 16.0;
                var clock = Stopwatch.StartNew();
                var p = e.PositionAt(t);
                var took = clock.Elapsed;
                // One pause of the machine's (a collection, a thread not scheduled) can take longer than the bound: a call
                // over it is timed again on a curve made afresh, which remembers nothing, and the least of three counts
                for (int again = 0; again < 2 && took >= bound; again++)
                {
                    var fresh = RationalLoft().Edges().ToList()[i];
                    clock.Restart();
                    fresh.PositionAt(t);
                    took = clock.Elapsed < took ? clock.Elapsed : took;
                }
                // No single call near the second Swarf allows (it took up to 0.9 s, now about 15 ms)
                Assert.True(took < bound, $"PositionAt({t}) took {took.TotalSeconds:F2} s against {bound.TotalSeconds:F2} s");
                var truth = Truth(e, t, out double length);
                // Within the length's precision (one part in 1e9) of the true point; it is about 1e-11 of the length
                Assert.True(p.DistanceTo(truth) <= 1e-9 * length, $"t {t}: {p} against {truth}, {p.DistanceTo(truth) / length:E2} of {length}");
            }
        }
        // The ends are the ends, exactly
        foreach (var e in stiff)
        {
            Assert.Equal(e.StartPoint(), e.PositionAt(0));
            Assert.Equal(e.EndPoint(), e.PositionAt(1));
        }
    }

    [Fact]
    public void A_point_by_length_on_a_bezier_that_almost_stops_at_its_start_is_right()
    {
        var e = new Bezier(P(0, 0, 0), P(0, 0, 0.01), P(10, 10, 0), P(10, 0, 0)).Edge;
        for (int k = 0; k <= 16; k++)
        {
            double t = k / 16.0;
            var truth = Truth(e, t, out double length);
            var p = e.PositionAt(t);
            // 6.6e-14 of the length; before it was 2.4e-10, within the 1e-9 asked as well
            Assert.True(p.DistanceTo(truth) <= 1e-11 * length, $"t {t}: {p.DistanceTo(truth) / length:E2} of the length");
        }
    }
    // Poles (0, 3, -1, 1) on the x axis: the curve turns back where its speed passes through zero, a kink in the speed
    // that makes it stiff (review 1, N2), with no extreme weight
    private static Edge Backtrack() => new Bezier(P(0, 0, 0), P(3, 0, 0), P(-1, 0, 0), P(1, 0, 0)).Edge;

    [Fact]
    public void A_tiny_length_on_a_stiff_curve_is_measured_not_snapped_to_the_start()
    {
        // Review 1, N1: lengths up to Precision.Confusion (1e-7) answered the start exactly on a stiff curve
        var e = Backtrack();
        foreach (double t in new[] { 1e-9, 1e-8, 1e-6 })
        {
            var truth = Truth(e, t, out double length);
            var p = e.PositionAt(t);
            Assert.True(p.X > 0, $"t {t}: {p} is the start");
            // Within a hundredth of the length asked of the true point: far tighter than the 1e-9 absolute a length under 1
            // is settled to (decision 1768), which the walk beats here (4e-12 at 1e-6, under 1e-12 at 1e-9)
            Assert.True(p.DistanceTo(truth) <= 0.01 * t * length, $"t {t}: {p} against {truth}");
        }
        Assert.Equal(e.StartPoint(), e.PositionAt(0));
    }

    [Fact]
    public void Points_by_length_on_shared_curves_from_many_threads_are_those_of_curves_seen_afresh()
    {
        // Decision 3174: a frozen curve keeps its stiffness verdict and panels; kept ones are shared across threads, and
        // the answers are those of a curve whose verdict nothing has kept yet, bit for bit
        Func<Edge>[] makers =
        [
            Backtrack,
            () => new Bezier(P(0, 0, 0), P(0, 0, 0.01), P(10, 10, 0), P(10, 0, 0)).Edge,
            () => new Spline(Enumerable.Range(0, 12).Select(i => P(i, Math.Sin(i), 0.1 * i * i)).ToArray()).Edge,
        ];
        var ts = Enumerable.Range(0, 64).Select(i => (i + 0.37) / 64.0).ToArray();
        foreach (var make in makers)
        {
            var fresh = ts.Select(t => make().PositionAt(t)).ToArray();
            var shared = make();
            var together = new Point3D[ts.Length];
            Parallel.For(0, ts.Length, new ParallelOptions { MaxDegreeOfParallelism = 8 }, i => together[i] = shared.PositionAt(ts[i]));
            var again = ts.Select(t => shared.PositionAt(t)).ToArray();
            Assert.Equal(fresh, together);
            Assert.Equal(fresh, again);
        }
    }
}
