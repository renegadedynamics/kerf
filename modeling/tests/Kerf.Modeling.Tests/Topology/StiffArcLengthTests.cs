// Decision 90341 (P6, G2 review 3 N3): a point by length on a spline whose speed varies by orders of magnitude. The edge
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
                               new ModelLoftOptions { Start = new SectionCondition.Curvature([face]) });
        Assert.True(made.IsSuccess, made.IsSuccess ? "" : made.Error!.Message);
        return made.Value.Surface;
    }

    [Fact]
    public void A_point_by_length_on_the_loft_onto_a_rational_face_is_right_and_quick()
    {
        var edges = RationalLoft().Edges().ToList();
        var stiff = edges.Where(e => e.Length > 1e5).ToList();
        Assert.Equal(2, stiff.Count);
        var clock = Stopwatch.StartNew();
        foreach (var e in edges)
        {
            for (int k = 0; k <= 16; k++)
            {
                double t = k / 16.0;
                var start = clock.Elapsed;
                var p = e.PositionAt(t);
                // No single call near the second Swarf allows (it took up to 0.9 s, now about 15 ms)
                Assert.True((clock.Elapsed - start).TotalSeconds < 0.5, $"PositionAt({t}) took {(clock.Elapsed - start).TotalSeconds:F2} s");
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
}
