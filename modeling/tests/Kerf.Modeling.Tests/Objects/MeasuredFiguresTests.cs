// Figures raised from AtLeast to Measured (decision 3516), each against an independent dense measure written here, knowing
// nothing of how the producer samples: evenly at tens of thousands of places, every local largest then refined by golden
// section between its neighbors. The figure must not be below it. The cases are the attack ledger's: a narrow tooth of
// short spans between even samples, far from the origin (1e6), tiny (1e-3) and huge (1e5) parts, and tolerances at the edge
// of what the result reaches.
using Kerf.Construction;
using Kerf.Geometry;
using Microsoft.CodeAnalysis;
using Microsoft.CodeAnalysis.CSharp;
using Microsoft.CodeAnalysis.CSharp.Syntax;
using Xunit.Abstractions;

namespace Kerf.Modeling.Tests.Objects;

using Kerf.Modeling;

public class MeasuredFiguresTests(ITestOutputHelper output)
{
    private static Point3D P(double x, double y, double z) => new(x, y, z);
    private static readonly Direction3D DZ = new(0, 0, 1), DX = new(1, 0, 0);

    // ---- The independent measure ----

    /// <summary>The largest of f over [a, b]: n + 1 even places, every local largest within half the largest sampled
    /// refined by 80 golden-section steps between its neighbors.</summary>
    internal static (double Value, double At) Dense(Func<double, double> f, double a, double b, int n = 20000)
    {
        var x = new double[n + 1];
        var y = new double[n + 1];
        for (int i = 0; i <= n; i++)
        {
            x[i] = a + (b - a) * i / n;
            y[i] = f(x[i]);
        }
        (double Value, double At) best = (double.NegativeInfinity, a);
        double sampled = y.Max();
        for (int i = 0; i <= n; i++)
        {
            if (y[i] > best.Value)
                best = (y[i], x[i]);
            // Every local largest within half the largest sampled (so dense a sampling can't rise twofold between places)
            if ((i > 0 && y[i] < y[i - 1]) || (i < n && y[i] < y[i + 1]) || y[i] < 0.5 * sampled)
                continue;
            double lo = x[Math.Max(0, i - 1)], hi = x[Math.Min(n, i + 1)];
            const double g = 0.6180339887498949;
            double c = hi - g * (hi - lo), d = lo + g * (hi - lo), fc = f(c), fd = f(d);
            for (int k = 0; k < 80; k++)
            {
                if (fc > best.Value)
                    best = (fc, c);
                if (fd > best.Value)
                    best = (fd, d);
                if (fc >= fd)
                {
                    (hi, d, fd) = (d, c, fc);
                    c = hi - g * (hi - lo);
                    fc = f(c);
                }
                else
                {
                    (lo, c, fc) = (c, d, fd);
                    d = lo + g * (hi - lo);
                    fd = f(d);
                }
            }
        }
        return best;
    }

    /// <summary>The nearest distance from p to a curve, by golden section about the nearest of its points at the parameters given.</summary>
    private static double Nearest(Func<double, Point3D> curve, double[] ts, Point3D p)
    {
        var given = Array.ConvertAll(ts, t => curve(t).DistanceTo(p));
        int k = 0;
        for (int i = 1; i < ts.Length; i++)
            if (given[i] < given[k])
                k = i;
        double lo = ts[Math.Max(0, k - 1)], hi = ts[Math.Min(ts.Length - 1, k + 1)];
        const double g = 0.6180339887498949;
        for (int i = 0; i < 60; i++)
        {
            double c = hi - g * (hi - lo), d = lo + g * (hi - lo);
            if (curve(c).DistanceTo(p) <= curve(d).DistanceTo(p))
                hi = d;
            else
                lo = c;
        }
        return Math.Min(curve(0.5 * (lo + hi)).DistanceTo(p), given[k]);
    }

    // ---- A curve with a tooth: four short spans a 2e-3 of its length wide, its tip 0.3 high ----

    private static BSplineCurve3D Tooth(double scale, Point3D at, double z)
    {
        var knots = new List<double> { 0, 0.2, 0.4, 0.499, 0.4995, 0.5, 0.5005, 0.501, 0.6, 0.8, 1 };
        int degree = 3, n = knots.Count + degree - 1;
        var poles = new Point3D[n];
        for (int i = 0; i < n; i++)
        {
            // Greville abscissae: x runs evenly with the parameter, y rises to the tooth at its middle pole
            double g = 0;
            var full = Enumerable.Repeat(0.0, degree).Concat(knots).Concat(Enumerable.Repeat(1.0, degree)).ToList();
            for (int j = 1; j <= degree; j++)
                g += full[i + j];
            g /= degree;
            double y = Math.Abs(g - 0.5) < 1e-3 ? 0.3 : 0.05 * Math.Sin(6 * g);
            poles[i] = P(at.X + scale * 10 * g, at.Y + scale * y, at.Z + scale * z);
        }
        var mults = knots.Select((_, i) => i == 0 || i == knots.Count - 1 ? degree + 1 : 1).ToArray();
        return new BSplineCurve3D(poles, [.. knots], mults, degree);
    }

    // ---- ProjectedCurve ----

    public static TheoryData<double, double> Places() => new()
    {
        { 1, 0 },
        { 1, 1e6 },
        { 1e-3, 0 },
        { 1e5, 0 },
    };

    [Theory]
    [MemberData(nameof(Places))]
    public void A_projected_curve_s_deviation_is_not_below_a_dense_measure(double scale, double far)
    {
        var at = P(far, -far, 0);
        var given = Tooth(scale, at, 5);
        // Onto the plane z = at.Z along -z: the true projection at t is the given point dropped onto it
        var plane = Face.FromSurface(new PlaneSurface(new CoordinateSystem(at, DZ, DX)),
                                     (new Interval(-scale, 12 * scale), new Interval(-2 * scale, 2 * scale))).Value;
        var made = ProjectedCurve.Make(EdgeExtensions.FromCurve(given), [plane], new ProjectionOptions { Direction = new Vector3D(0, 0, -1) });
        Assert.True(made.IsSuccess, made.Error?.Message);
        var r = made.Value.Report;
        Assert.Equal(1, r.Pieces);
        Assert.True(made.Value.Edge.TryGetCurve(out var fit, out var range));
        // The fit runs on the given curve's parameter (one edge: 0 to 1): matched there, as the report measures it
        double Off(double t)
        {
            var p = given.Evaluate(t);
            return fit!.Evaluate(range.Minimum + t * (range.Maximum - range.Minimum)).DistanceTo(P(p.X, p.Y, at.Z));
        }
        var (dense, where) = Dense(Off, 0, 1, 40000);
        output.WriteLine($"scale {scale}, far {far}: stated {r.Deviation}, dense {dense:G6} at t = {where:G6}, tolerance {r.AppliedTolerance.Value:G3}");
        Assert.Equal(FigureBasis.Measured, r.Deviation.Basis);
        Assert.True(r.Deviation.Value >= dense, $"stated {r.Deviation.Value:G17} below the dense measure {dense:G17}");
        Assert.True(r.Deviation.Value <= r.AppliedTolerance.Value);
    }

    [Theory]
    [InlineData(1e-7)]
    [InlineData(3e-8)]
    [InlineData(1e-9)]
    public void A_projected_curve_at_a_tight_tolerance_is_within_it_or_refused(double tolerance)
    {
        var given = Tooth(1, P(0, 0, 0), 5);
        var plane = Face.FromSurface(new PlaneSurface(new CoordinateSystem(Point3D.Origin, DZ, DX)),
                                     (new Interval(-1, 12), new Interval(-2, 2))).Value;
        var made = ProjectedCurve.Make(EdgeExtensions.FromCurve(given), [plane], new ProjectionOptions { Direction = new Vector3D(0, 0, -1), Tolerance = tolerance });
        if (!made.IsSuccess)
        {
            output.WriteLine($"{tolerance:G3}: refused, {made.Error!.Code}");
            Assert.Equal(ModelingDiagnostics.CurveInexact, made.Error!.Code);
            return;
        }
        var r = made.Value.Report;
        Assert.True(made.Value.Edge.TryGetCurve(out var fit, out var range));
        double Off(double t)
        {
            var p = given.Evaluate(t);
            return fit!.Evaluate(range.Minimum + t * (range.Maximum - range.Minimum)).DistanceTo(P(p.X, p.Y, 0));
        }
        var (dense, _) = Dense(Off, 0, 1, 40000);
        output.WriteLine($"{tolerance:G3}: stated {r.Deviation}, dense {dense:G6}");
        Assert.True(r.Deviation.Value <= tolerance, $"{r.Deviation.Value} past {tolerance}");
        Assert.True(r.Deviation.Value >= dense, $"stated {r.Deviation.Value:G17} below the dense measure {dense:G17}");
    }

    // ---- SectionCurve ----

    // A B-spline surface over [0, 10]² (its x and y its parameters) with a narrow ridge along x = 5 + y / 20 a fiftieth wide
    private static Face Ridged(double scale, Point3D at, out Func<double, double, Point3D> surface)
    {
        int degree = 3;
        var uKnots = new List<double> { 0, 2, 4, 4.9, 4.95, 5, 5.05, 5.1, 6, 8, 10 };
        var vKnots = new List<double> { 0, 2.5, 5, 7.5, 10 };
        double[] Greville(List<double> knots)
        {
            var full = Enumerable.Repeat(knots[0], degree).Concat(knots).Concat(Enumerable.Repeat(knots[^1], degree)).ToList();
            return [.. Enumerable.Range(0, knots.Count + degree - 1).Select(i => Enumerable.Range(1, degree).Sum(j => full[i + j]) / degree)];
        }
        var gu = Greville(uKnots);
        var gv = Greville(vKnots);
        var poles = new Point3D[gu.Length * gv.Length];
        for (int i = 0; i < gu.Length; i++)
            for (int j = 0; j < gv.Length; j++)
            {
                double h = Math.Abs(gu[i] - 5) < 1e-9 ? 0.5 : 0.1 * Math.Sin(gu[i] / 3) * Math.Cos(gv[j] / 4);
                poles[i * gv.Length + j] = P(at.X + scale * gu[i], at.Y + scale * gv[j], at.Z + scale * h);
            }
        int[] Mults(List<double> k) => [.. k.Select((_, i) => i == 0 || i == k.Count - 1 ? degree + 1 : 1)];
        var bspline = new BSplineSurface(new Grid<Point3D>(poles, gu.Length, gv.Length), [.. uKnots], [.. vKnots], Mults(uKnots), Mults(vKnots), degree, degree);
        surface = bspline.Evaluate;
        return Face.FromSurface(bspline).Value;
    }

    [Theory]
    [MemberData(nameof(Places))]
    public void A_section_curve_s_deviation_is_not_below_a_dense_measure(double scale, double far)
    {
        var at = P(far, far, -far);
        var ridged = Ridged(scale, at, out var s);
        // The plane through the ridge's crest, slanted: x = 5 + y / 20 (in the surface's own units)
        var normal = new Vector3D(1, -1.0 / 20, 0).Normalized();
        var plane = Face.FromSurface(new PlaneSurface(new CoordinateSystem(P(at.X + 5 * scale, at.Y, at.Z), new Direction3D(normal.X, normal.Y, normal.Z), DZ)),
                                     (new Interval(-2 * scale, 2 * scale), new Interval(-2 * scale, 12 * scale))).Value;
        var made = SectionCurve.Make(ridged, plane);
        Assert.True(made.IsSuccess, made.Error?.Message);
        var r = made.Value.Report;
        Assert.True(made.Value.Edge.TryGetCurve(out var curve, out var range));
        // The true section: for each v, the u where the surface meets the plane (by bisection), its point; the section's
        // points' distance from it the nearest by golden section
        Point3D True(double v)
        {
            double Side(double u) => (s(u, v) - P(at.X + 5 * scale, at.Y, at.Z)).Dot(normal);
            double lo = 4.5, hi = 5.6, low = Side(lo);
            for (int i = 0; i < 64; i++)
            {
                double m = 0.5 * (lo + hi);
                if (m == lo || m == hi)
                    break;
                double side = Side(m);
                if (side * low > 0)
                    (lo, low) = (m, side);
                else
                    hi = m;
            }
            return s(0.5 * (lo + hi), v);
        }
        var vs = Enumerable.Range(0, 2001).Select(i => 10.0 * i / 2000).ToArray();
        var truth = vs.Select(True).ToArray();
        double Off(double t)
        {
            var q = curve!.Evaluate(range.Minimum + t * (range.Maximum - range.Minimum));
            int k = 0;
            for (int i = 1; i < truth.Length; i++)
                if (truth[i].DistanceTo(q) < truth[k].DistanceTo(q))
                    k = i;
            return Nearest(True, [.. new[] { vs[Math.Max(0, k - 1)], vs[k], vs[Math.Min(vs.Length - 1, k + 1)] }.Distinct()], q);
        }
        var (dense, where) = Dense(Off, 0, 1, 2000);
        output.WriteLine($"scale {scale}, far {far}: stated {r.Deviation}, dense {dense:G6} at {where:G6}, tolerance {r.AppliedTolerance.Value:G3}, exact {r.Exact}");
        Assert.Equal(FigureBasis.Measured, r.Deviation.Basis);
        Assert.True(r.Deviation.Value >= dense, $"stated {r.Deviation.Value:G17} below the dense measure {dense:G17}");
    }

    // ---- BridgeCurve ----

    [Theory]
    [MemberData(nameof(Places))]
    public void A_bridge_s_largest_curvature_is_not_below_a_dense_measure(double scale, double far)
    {
        // Two arcs bridged G3 to G3 with long weights: a degree-7 Bézier bending sharply near its ends
        var o = P(far, far, far);
        Edge Arc(double cx, double from, double to) =>
            ShapeFactory.Arc(new Circle3D(new Frame3D(P(o.X + scale * cx, o.Y, o.Z), new Direction3D(0, 0, 1)), scale), Angle.FromDegrees(from), Angle.FromDegrees(to)).Value;
        var made = BridgeCurve.Make(new BridgeEnd(Arc(0, 0, 90), 1.0) { Continuity = GeometricContinuity.G3, Weight = 2.5 },
                                    new BridgeEnd(Arc(4, 90, 180), 0.0) { Continuity = GeometricContinuity.G3, Weight = 2.5 });
        Assert.True(made.IsSuccess, made.Error?.Message);
        var r = made.Value.Report;
        Assert.True(made.Value.Edge.TryGetCurve(out var c, out var range));
        double K(double t)
        {
            var d1 = c!.Derivative(t, 1);
            var d2 = c.Derivative(t, 2);
            double v = d1.Magnitude;
            return d1.Cross(d2).Magnitude / (v * v * v);
        }
        var (dense, _) = Dense(K, range.Minimum, range.Maximum, 40000);
        output.WriteLine($"scale {scale}, far {far}: stated {r.MaxCurvature}, dense {dense:G9}");
        Assert.Equal(FigureBasis.Measured, r.MaxCurvature.Basis);
        Assert.True(r.MaxCurvature.Value >= dense, $"stated {r.MaxCurvature.Value:G17} below the dense measure {dense:G17}");
        Assert.True(r.MaxCurvature.Value <= dense * (1 + 1e-6), "and found, not overstated past its rounding");
    }

    // ---- NetworkSurface ----

    // A 3 x 3 network over [0, 10]²: the middle section a B-spline with a narrow bump (short spans), the others gentle
    private static (List<IShape> Sections, List<IShape> Rails) Bumped(double scale, Point3D at)
    {
        Point3D Q(double x, double y, double z) => P(at.X + scale * x, at.Y + scale * y, at.Z + scale * z);
        IShape Through(params Point3D[] points) => new Spline(points);
        double Height(double x, double y) => 0.3 * Math.Sin(x / 4) * Math.Cos(y / 5);
        var sections = new List<IShape>();
        foreach (double y in new[] { 0.0, 5, 10 })
        {
            var xs = y == 5 ? new[] { 0, 2, 4, 4.8, 4.9, 5, 5.1, 5.2, 6, 8, 10 } : [0, 2.5, 5, 7.5, 10];
            sections.Add(Through([.. xs.Select(x => Q(x, y, Height(x, y) + (y == 5 && Math.Abs(x - 5) < 0.15 ? 0.2 * (1 - Math.Abs(x - 5) / 0.15) : 0)))]));
        }
        var rails = new List<IShape>();
        foreach (double x in new[] { 0.0, 5, 10 })
            rails.Add(Through([.. new[] { 0.0, 2.5, 5, 7.5, 10 }.Select(y => Q(x, y, Height(x, y) + (x == 5 && y == 5 ? 0.2 : 0)))]));
        return (sections, rails);
    }

    // A point's distance from a face's surface: Gauss-Newton on its first derivatives from the nearest of a grid
    // (the kernel's extrema converge to an absolute 1e-12 or so, too coarse for a 1e-3 part's rounding-level figures)
    private static Func<Point3D, double> Foot(Face face)
    {
        var surface = face.ToSurface().Value;
        var (ub, vb) = face.UVBounds().Value;
        // Seeded from the nearest of a 40 x 40 grid of the face's parameters, evaluated once for every point asked
        var grid = new List<(Point3D Point, double U, double V)>();
        for (int i = 0; i <= 40; i++)
            for (int j = 0; j <= 40; j++)
            {
                double gu = ub.Minimum + ub.Length * i / 40, gv = vb.Minimum + vb.Length * j / 40;
                grid.Add((surface.Evaluate(gu, gv), gu, gv));
            }
        return p => Foot(surface, grid, p);
    }

    private static double Foot(FaceSurface surface, List<(Point3D Point, double U, double V)> grid, Point3D p)
    {
        double u = grid[0].U, v = grid[0].V, best = double.PositiveInfinity;
        foreach (var (point, gu, gv) in grid)
        {
            double d = point.DistanceTo(p);
            if (d < best)
                (best, u, v) = (d, gu, gv);
        }
        var q = surface.Evaluate(u, v);
        for (int i = 0; i < 40; i++)
        {
            var d = surface.Derivatives(u, v, 1);
            var (su, sv, r) = (d.DerivativeU, d.DerivativeV, p - q);
            double a = su.Dot(su), b = su.Dot(sv), c = sv.Dot(sv), det = a * c - b * b;
            if (!(det > 0))
                break;
            double du = (c * su.Dot(r) - b * sv.Dot(r)) / det, dv = (a * sv.Dot(r) - b * su.Dot(r)) / det;
            var next = surface.Evaluate(u + du, v + dv);
            if (!(next.DistanceTo(p) < q.DistanceTo(p)))
                break;
            (u, v, q) = (u + du, v + dv, next);
        }
        return q.DistanceTo(p);
    }

    public static TheoryData<double, double> NetworkPlaces() => new()
    {
        { 1, 0 },
        { 1, 1e4 },
        { 1e-3, 0 },
        { 1e5, 0 },
    };

    [Theory]
    [MemberData(nameof(NetworkPlaces))]
    public void A_network_surface_s_deviations_are_not_below_a_dense_measure(double scale, double far)
    {
        var (sections, rails) = Bumped(scale, P(far, 0, -far));
        var made = NetworkSurface.Make(sections, rails, new NetworkSurfaceOptions { Fit = NetworkFit.ExactElseApproximate });
        Assert.True(made.IsSuccess, made.Error?.Message);
        var r = made.Value.Report;
        var foot = Foot(made.Value.Faces().Single());
        // Each curve's points from the face: the distance from the face itself (the kernel's projection), every curve
        // densely; a lower figure than the report's both ways, which it must not be below
        foreach (var (shape, report) in sections.Zip(r.Sections).Concat(rails.Zip(r.Rails)))
        {
            var edge = ((IShape)shape).AsShape().SubShapes<Edge>().Single();
            Assert.True(edge.TryGetCurve(out var curve, out var range));
            double Off(double t) => foot(curve!.Evaluate(range.Minimum + t * (range.Maximum - range.Minimum)));
            var (dense, _) = Dense(Off, 0, 1, 1000);
            output.WriteLine($"curve {report.Given}: stated {report.Deviation}, dense {dense:G6}");
            Assert.Equal(FigureBasis.Measured, report.Deviation.Basis);
            Assert.True(report.Deviation.Value >= dense, $"curve {report.Given}: stated {report.Deviation.Value:G17} below {dense:G17}");
        }
        Assert.True(r.Deviation.Value >= r.Sections.Concat(r.Rails).Max(c => c.Deviation.Value));
        output.WriteLine($"scale {scale}, far {far}: exact {r.Exact}, stated {r.Deviation}, tolerance {r.AppliedTolerance.Value:G3}, ripple {r.Ripple}");
    }

    [Theory]
    [InlineData(1, 0)]
    [InlineData(1, 1e4)]
    public void A_network_surface_s_ripple_is_not_below_a_dense_measure(double scale, double far)
    {
        var (sections, rails) = Bumped(scale, P(far, far, 0));
        var made = NetworkSurface.Make(sections, rails, new NetworkSurfaceOptions { Fit = NetworkFit.ExactElseApproximate });
        Assert.True(made.IsSuccess, made.Error?.Message);
        var r = made.Value.Report;
        Assert.True(r.Exact, "the exact network, whose cells are the kernel's isos");
        // The cells: the kernel's isos of the same curves (the surface built exactly is the kernel's Gordon surface)
        Curve3D C(IShape s) { var e = s.AsShape().SubShapes<Edge>().Single(); e.TryGetCurve(out var c, out var range); return new TrimmedCurve3D(c!, range.Minimum, range.Maximum); }
        var gordon = Surfaces.Gordon([.. sections.Select(C)], [.. rails.Select(C)], r.AppliedTolerance.Value).Value;
        var surface = gordon.Surface;
        var (ub, vb) = surface.Bounds;
        double[] us = [.. gordon.GuideParameters.Append(ub.Minimum).Append(ub.Maximum).Distinct().Order()];
        double[] vs = [.. gordon.ProfileParameters.Append(vb.Minimum).Append(vb.Maximum).Distinct().Order()];
        double worst = 0;
        for (int a = 0; a + 1 < us.Length; a++)
            for (int b = 0; b + 1 < vs.Length; b++)
            {
                if (us[a + 1] - us[a] < 1e-9 || vs[b + 1] - vs[b] < 1e-9)
                    continue;
                Point3D p00 = surface.Evaluate(us[a], vs[b]), p10 = surface.Evaluate(us[a + 1], vs[b]), p01 = surface.Evaluate(us[a], vs[b + 1]), p11 = surface.Evaluate(us[a + 1], vs[b + 1]);
                double diagonal = Math.Max(p00.DistanceTo(p11), p10.DistanceTo(p01));
                Vector3D V(Point3D p) => new(p.X, p.Y, p.Z);
                double Bulge(double s, double t)
                {
                    double uu = us[a] + s * (us[a + 1] - us[a]), vv = vs[b] + t * (vs[b + 1] - vs[b]);
                    var c = (1 - t) * V(surface.Evaluate(uu, vs[b])) + t * V(surface.Evaluate(uu, vs[b + 1])) + (1 - s) * V(surface.Evaluate(us[a], vv)) + s * V(surface.Evaluate(us[a + 1], vv))
                            - ((1 - s) * (1 - t) * V(p00) + s * (1 - t) * V(p10) + (1 - s) * t * V(p01) + s * t * V(p11));
                    return (V(surface.Evaluate(uu, vv)) - c).Magnitude / diagonal;
                }
                // 60 rows, each row's largest by the dense measure across
                for (int i = 1; i < 60; i++)
                    worst = Math.Max(worst, Dense(t => Bulge(i / 60.0, t), 0, 1, 60).Value);
            }
        output.WriteLine($"scale {scale}, far {far}: stated ripple {r.Ripple}, dense {worst:G6}");
        Assert.Equal(FigureBasis.Measured, r.Ripple!.Value.Basis);
        Assert.True(r.Ripple.Value.Value >= worst * (1 - 1e-9), $"stated {r.Ripple.Value.Value:G17} below the dense measure {worst:G17}");
    }

    [Theory]
    [InlineData(1e-4)]
    [InlineData(1e-6)]
    [InlineData(1e-8)]
    public void A_network_surface_at_a_tight_tolerance_is_within_it_or_refused(double tolerance)
    {
        var (sections, rails) = Bumped(1, P(0, 0, 0));
        var made = NetworkSurface.Make(sections, rails, new NetworkSurfaceOptions { Fit = NetworkFit.ExactElseApproximate, Tolerance = tolerance });
        if (!made.IsSuccess)
        {
            output.WriteLine($"{tolerance:G3}: refused, {made.Error!.Code}");
            Assert.Equal(ModelingDiagnostics.NetworkInexact, made.Error!.Code);
            return;
        }
        var r = made.Value.Report;
        output.WriteLine($"{tolerance:G3}: exact {r.Exact}, stated {r.Deviation}");
        Assert.True(r.Deviation.Value <= tolerance, $"{r.Deviation.Value} past {tolerance}");
    }

    // ---- The shared measure: every peak, the share only ordering the cost (the review's demonstration) ----

    // A degree-9 polynomial on [0, 1] whose samples at i/11 are within about 1 but which reaches 6.69 at 0.031 (the review's)
    private static readonly double[] Extremal = [1.0, 441.65908876412095, -11148.545679505874, 105723.95042846994, -514116.21771495155, 1433243.2691038405,
                                                 -2381562.7328673215, 2330054.119939089, -1238146.6299945142, 275511.12769612955];

    private static double Poly(double x)
    {
        double s = 0;
        for (int i = Extremal.Length - 1; i >= 0; i--)
            s = s * x + Extremal[i];
        return s;
    }

    [Theory]
    [InlineData(0.0)]
    [InlineData(0.25)]
    [InlineData(0.5)]
    public void A_degree_9_span_peaking_far_above_its_samples_is_found_whatever_the_share(double share)
    {
        // Span [0, 1]: a smooth peak of 1. Span [1, 2]: 0.2 |p|, sampled at the degree plus two: its samples all under a
        // quarter of the largest, its peak 1.34. The share only orders the refinement (coarse first): it skips nothing
        double F(double t) => t <= 1 ? 0.2 + 0.8 * Math.Pow(Math.Sin(Math.PI * t), 2) : 0.2 * Math.Abs(Poly(t - 1));
        var sites = DenseMeasure.Sites(0, 2, [1.0], 9 + 2);
        var found = DenseMeasure.LargestAt(F, sites, double.NegativeInfinity, 1e-6, share);
        double truth = 0;
        for (int i = 0; i <= 2_000_000; i++)
            truth = Math.Max(truth, F(2.0 * i / 2_000_000));
        output.WriteLine($"share {share}: {found.Value:G9} at {found.At:G6}; truth {truth:G9}");
        Assert.True(truth > 1.3, $"{truth}");
        Assert.True(found.Value >= truth, $"{found.Value:G17} below {truth:G17}");
        Assert.True(found.Value <= truth * (1 + 1e-5), "found, not overstated past its possible rise");
    }

    [Fact]
    public void A_peak_at_a_kink_is_stated_no_lower_than_its_top()
    {
        // |t - c| reversed: a tent whose top lies between samples; a located peak is short of the top by its slope times
        // the bracket left, which the figure adds back
        const double c = 0.3141592653589793;
        double F(double t) => 1 - 3 * Math.Abs(t - c);
        var sites = DenseMeasure.Sites(0, 1, [], 7);
        foreach (double precision in new[] { 0.0, 1e-6, 1e-3 })
        {
            var found = DenseMeasure.LargestAt(F, sites, double.NegativeInfinity, precision);
            output.WriteLine($"precision {precision}: {found.Value:G17}");
            Assert.True(found.Value >= 1, $"precision {precision}: {found.Value:G17} below the top, 1");
        }
    }

    [Fact]
    public void A_kink_narrower_than_the_samples_spacing_is_stated_no_lower_than_its_top()
    {
        // The review of round 2's: tents 0.6 of the sample spacing wide, at 199 places across a span: the samples' secant is
        // shallower than the tent, so the rise is taken from Brent's own last points about the peak too
        var sites = DenseMeasure.Sites(0, 1, [], 8);
        double h = 1.0 / 8, worst = 0;
        for (int pos = 1; pos < 200; pos++)
        {
            double c = 3 * h + pos * h / 200.0, width = 0.6 * h;
            double F(double t) => 1 - Math.Min(1, Math.Abs(t - c) / width);
            var found = DenseMeasure.LargestAt(F, sites, double.NegativeInfinity, 1e-6, 0.25);
            if (found.Value > 0.5)
                worst = Math.Max(worst, 1 - found.Value);
        }
        output.WriteLine($"narrow tent: worst shortfall below the top (1) {worst:G3}; rounding allowance at 1: {Figure.RoundingAllowance(1, 1):G3}");
        Assert.True(worst <= Figure.RoundingAllowance(1, 1), $"{worst:G3}");
    }

    [Theory]
    [InlineData(1e4)]
    [InlineData(1e5)]
    [InlineData(1e6)]
    public void Rounding_between_two_breaks_that_are_one_knot_is_not_stated_as_rise(double reach)
    {
        // Decision 3463: a smooth measure of 2.45e-8 mm at most whose values round as distances between points `reach` out do,
        // with a break found twice, 1e-16 to 1e-13 apart. The rounding over that gap is no slope the peak could rise by
        double allowance = Figure.RoundingAllowance(0, reach), most = double.NegativeInfinity, least = double.PositiveInfinity;
        foreach (double gap in new[] { 1.2e-16, 1e-15, 1e-14, 1e-13 })
            for (int pos = 0; pos < 200; pos++)
            {
                double knot = 0.3 + pos * 0.002;
                double F(double t) => 2.45e-8 * (1 - (t - 0.5) * (t - 0.5)) + 5e-17 * reach * Math.Sin(1e17 * t);
                var sites = DenseMeasure.Sites(0, 1, [knot, knot + gap], 8);
                double found = DenseMeasure.LargestAt(F, sites, allowance).Value - 2.45e-8;
                (most, least) = (Math.Max(most, found), Math.Min(least, found));
            }
        output.WriteLine($"{reach}: {least:G3} to {most:G3} from the peak; the allowance {allowance:G3}");
        Assert.InRange(most, -allowance, allowance);
        Assert.InRange(least, -allowance, allowance);
    }

    [Theory]
    [InlineData(0.0, 3e-11)]
    [InlineData(0.0, 1e-11)]
    [InlineData(0.0, 1e-12)]
    [InlineData(1e4, 1e-6)]
    [InlineData(1e4, 1e-8)]
    [InlineData(1e6, 1e-4)]
    [InlineData(1e8, 1e-2)]
    [InlineData(0.0, 1e-3)]
    public void A_peak_on_spans_narrower_than_the_least_step_is_stated_no_lower_than_its_top(double from, double span)
    {
        // Review 1 of decision 3463: on spans no wider than a few of Brent's least steps he takes none or few, and the
        // figure is the samples' largest plus their slope over the bracket. A slope over the least step at least, whatever
        // the bracket, fell up to 4 % short of the top
        double start = from + 0.4321, smooth = 0, kink = 0;
        double[] knots = [.. Enumerable.Range(0, 5).Select(i => start + i * span)];
        var sites = DenseMeasure.Sites(from, from + 1, knots, 8);
        for (int n = 0; n < 60; n++)
        {
            double top = 2 + (n + 0.5) / 60;
            smooth = Math.Max(smooth, 1 - DenseMeasure.LargestAt(t => Math.Exp(-3 * Math.Pow((t - start) / span - top, 2)), sites, 1e-13).Value);
            kink = Math.Max(kink, 1 - DenseMeasure.LargestAt(t => Math.Max(0, 1 - 0.7 * Math.Abs((t - start) / span - top)), sites, 1e-13).Value);
        }
        output.WriteLine($"from {from}, spans of {span}: short by {smooth:G3} smooth, {kink:G3} at a kink");
        Assert.InRange(smooth, double.NegativeInfinity, 1e-12);
        Assert.InRange(kink, double.NegativeInfinity, 1e-12);
    }

    [Fact]
    public void A_plateau_of_equal_samples_hiding_bumps_is_refined()
    {
        // The review of round 2's: every sample 0.5 exactly, a bump between each two
        int m = 16;
        var sites = DenseMeasure.Sites(0, 1, [], m);
        double F(double t) { double s = Math.Sin(Math.PI * t * m); return 0.5 + Math.Sin(Math.PI * t) * (s * s < 1e-20 ? 0 : s * s); }
        var found = DenseMeasure.LargestAt(F, sites, double.NegativeInfinity, 1e-6, 0);
        double truth = 0;
        for (int i = 0; i <= 2_000_000; i++)
            truth = Math.Max(truth, F(i / 2_000_000.0));
        output.WriteLine($"plateau: found {found.Value:G9} truth {truth:G9}");
        Assert.True(found.Value >= truth * (1 - 1e-9), $"{found.Value} below {truth}");
    }

    [Fact]
    public void The_coarse_pass_drops_no_lobe_the_full_pass_finds()
    {
        // The review of round 2's sweep: Gaussian, tent and Lorentzian lobes on a span sampled under the share, at 97 places
        // and six widths: the share's coarse pass finds whatever refining every peak fully finds
        int each = 8, coarseOnly = 0;
        var sites = DenseMeasure.Sites(0, 2, [1.0], each);
        double h = 1.0 / each;
        foreach (string shape in new[] { "gauss", "tent", "lorentz" })
            foreach (double w in new[] { 0.05, 0.1, 0.2, 0.35, 0.5, 0.8 })
                for (int pos = 0; pos < 97; pos++)
                {
                    double center = 1 + 2 * h + pos * (2 * h) / 97.0, width = w * h;
                    double Lobe(double t) => shape switch
                    {
                        "gauss" => Math.Exp(-Math.Pow((t - center) / width, 2)),
                        "tent" => Math.Max(0, 1 - Math.Abs(t - center) / width),
                        _ => 1 / (1 + Math.Pow((t - center) / width, 2)),
                    };
                    double F(double t) => t <= 1 ? 0.2 + 0.8 * Math.Pow(Math.Sin(Math.PI * t), 2) : 0.01 + 1.3 * Lobe(t);
                    double truth = 1.31;
                    var full = DenseMeasure.LargestAt(F, sites, double.NegativeInfinity, 1e-6, 0);
                    var coarse = DenseMeasure.LargestAt(F, sites, double.NegativeInfinity, 1e-6, 0.25);
                    if (full.Value >= truth * (1 - 1e-9) && !(coarse.Value >= truth * (1 - 1e-9)))
                        coarseOnly++;
                }
        Assert.Equal(0, coarseOnly);
    }

    // ---- The allowance: every measured figure through Figure.Measured ----

    // Statements the syntax check allows, each with why: a file and a text the statement contains
    private static readonly (string File, string Contains, string Why)[] Allowed =
    [
        ("KeptVolumes.cs", "new Figure(volume, EdgeStrips.MayNeedClosing", "KeptVolumes' own private record named Figure (a volume and a flag), not Kerf.Figure"),
        ("CurveTracer.cs", "figure = figure with { Value = settled };", "a section's figure raised to the floor Newton's method settles to, never lowered (decision 3518)"),
        ("Assurance.cs", "t with { Value = t.Value * factor }", "an applied tolerance (not a figure) scaled with its shape"),
        ("Assurance.cs", "f.Deviation with { Value = f.Deviation.Value * factor }", "a face figure scaled with its shape by a uniform scale: its allowance scales with its coordinates"),
    ];

    /// <summary>
    /// Reads every C# file of the kernel's and Kerf.Modeling's sources as syntax (Roslyn) and fails on any way to state a
    /// Measured figure other than <see cref="Figure.Measured"/>: the member <c>FigureBasis.Measured</c> anywhere but a
    /// comparison or a pattern; a Figure made (<c>new Figure(…)</c>, or a target-typed <c>new(…)</c> whose arguments name a
    /// basis) whose basis isn't a named basis other than Measured (a variable, another figure's <c>.Basis</c>, a cast, a
    /// conditional naming Measured); a cast to <c>FigureBasis</c>; a <c>with</c> setting a figure's <c>Basis</c>; and
    /// <c>using static</c> of <c>FigureBasis</c>. Line breaks, comments and spacing don't hide any of them. (Figure.Max
    /// keeps the less sure basis and the larger value: from figures stated as allowed, it states nothing new.)
    /// </summary>
    [Fact]
    public void Every_measured_figure_in_the_source_is_stated_through_the_shared_allowance()
    {
        var dir = new DirectoryInfo(AppContext.BaseDirectory);
        while (dir is not null && !File.Exists(Path.Combine(dir.FullName, "Kerf.slnx")))
            dir = dir.Parent;
        Assert.NotNull(dir);
        var offenders = new List<string>();
        int files = 0;
        foreach (var root in new[] { Path.Combine(dir!.FullName, "kernel", "src"), Path.Combine(dir.FullName, "modeling", "src") })
            foreach (var file in Directory.EnumerateFiles(root, "*.cs", SearchOption.AllDirectories))
            {
                if (file.Contains($"{Path.DirectorySeparatorChar}obj{Path.DirectorySeparatorChar}") || Path.GetFileName(file) == "Figure.cs")
                    continue;
                files++;
                var text = File.ReadAllText(file);
                if (!text.Contains("Figure", StringComparison.Ordinal))
                    continue;
                var tree = CSharpSyntaxTree.ParseText(text);
                var name = Path.GetFileName(file);
                void Flag(SyntaxNode node, string what)
                {
                    var statement = node.AncestorsAndSelf().FirstOrDefault(a => a is StatementSyntax or MemberDeclarationSyntax) ?? node;
                    var flat = string.Join(" ", statement.ToString().Split((char[])['\r', '\n', ' ', '\t'], StringSplitOptions.RemoveEmptyEntries));
                    if (Allowed.Any(x => x.File == name && flat.Contains(x.Contains, StringComparison.Ordinal)))
                        return;
                    offenders.Add($"{Path.GetRelativePath(dir.FullName, file)}:{node.GetLocation().GetLineSpan().StartLinePosition.Line + 1}: {what}: {flat[..Math.Min(160, flat.Length)]}");
                }
                foreach (var (node, what) in Bypasses(tree.GetRoot()))
                    Flag(node, what);
            }
        Assert.True(files > 1000, $"only {files} files read");
        Assert.True(offenders.Count == 0, "Measured stated without Figure.Measured:\n" + string.Join("\n", offenders));
    }

    // The check itself, on the bypasses the review listed: each must be caught
    [Theory]
    [InlineData("var f = new Figure(x,\n    FigureBasis.Measured);")]
    [InlineData("using static Kerf.FigureBasis;")]
    [InlineData("var f = new Figure(x, (FigureBasis)3);")]
    [InlineData("var f = new Figure(x, other.Basis);")]
    [InlineData("Figure f = new(x, other.Basis);")]
    [InlineData("var g = f with { Basis = b };")]
    [InlineData("var f = new Figure(x, capped ? FigureBasis.AtLeast : FigureBasis.Measured);")]
    [InlineData("var b = FigureBasis\n  .Measured;")]
    // The review of round 2's: target-typed with a variable basis, an alias, initializers, a raising with, a parse, global::,
    // qualified, named arguments
    [InlineData("Figure f = new(x, b);")]
    [InlineData("Figure Make(double v, FigureBasis kind) => new(v, kind);")]
    [InlineData("var f = new Figure(x, FigureBasis.Exact) { Basis = b };")]
    [InlineData("var g = stated with { Value = found };")]
    [InlineData("var f = new Figure(x, Enum.Parse<FigureBasis>(\"Measured\"));")]
    [InlineData("using FB = Kerf.FigureBasis; class C { Figure M(double x) => new(x, FB.Measured); }")]
    [InlineData("class C { Figure M(double x) => new(x, global::Kerf.FigureBasis.Measured); }")]
    [InlineData("var f = new Kerf.Figure(x, Kerf.FigureBasis.Measured);")]
    [InlineData("var f = new Figure(Basis: FigureBasis.Measured, Value: x);")]
    [InlineData("var f = new Figure(Basis: b, Value: x);")]
    [InlineData("FigureBasis b = default; b++; var f = new Figure(x, FigureBasis.Exact) with { Basis = b };")]
    public void The_source_check_catches_each_bypass(string code)
    {
        var tree = CSharpSyntaxTree.ParseText(code);
        bool caught = Bypasses(tree.GetRoot()).Any();
        Assert.True(caught, code);
    }

    private static string Bare(string text) => text.Replace("global::", "", StringComparison.Ordinal).Replace(" ", "", StringComparison.Ordinal);

    private static bool IsBasisType(string text) => Bare(text) is "FigureBasis" or "Kerf.FigureBasis";

    private static bool IsFigureType(string text) => Bare(text).TrimEnd('?') is "Figure" or "Kerf.Figure";

    private static bool NamedBasis(ExpressionSyntax e) => e switch
    {
        MemberAccessExpressionSyntax m => IsBasisType(m.Expression.ToString()) && m.Name.Identifier.Text is "Exact" or "Proved" or "AtLeast" or "Estimate",
        ConditionalExpressionSyntax c => NamedBasis(c.WhenTrue) && NamedBasis(c.WhenFalse),
        ParenthesizedExpressionSyntax p => NamedBasis(p.Expression),
        _ => false,
    };

    // A Figure's basis argument: the one named Basis, else the second
    private static ExpressionSyntax? BasisArgument(ArgumentListSyntax? list)
    {
        if (list is null)
            return null;
        var named = list.Arguments.FirstOrDefault(a => a.NameColon?.Name.Identifier.Text == "Basis");
        if (named is not null)
            return named.Expression;
        var positional = list.Arguments.Where(a => a.NameColon is null).ToList();
        return positional.Count >= 2 ? positional[1].Expression : null;
    }

    // Whether a target-typed new(...) is made as a Figure, read from its place: a variable, field or property declared a
    // Figure, a member or local function returning one (by its arrow or a return), a with on a Figure's member is not this
    private static bool TargetIsFigure(SyntaxNode node)
    {
        for (var at = node.Parent; at is not null; at = at.Parent)
        {
            switch (at)
            {
                case ParenthesizedExpressionSyntax or ConditionalExpressionSyntax or SwitchExpressionArmSyntax or SwitchExpressionSyntax
                     or CastExpressionSyntax or BinaryExpressionSyntax:
                    continue;
                case EqualsValueClauseSyntax { Parent: VariableDeclaratorSyntax { Parent: VariableDeclarationSyntax d } }:
                    return IsFigureType(d.Type.ToString());
                case EqualsValueClauseSyntax { Parent: PropertyDeclarationSyntax p }:
                    return IsFigureType(p.Type.ToString());
                case EqualsValueClauseSyntax { Parent: ParameterSyntax q }:
                    return q.Type is { } t && IsFigureType(t.ToString());
                case ArrowExpressionClauseSyntax or ReturnStatementSyntax:
                    var member = at.Ancestors().FirstOrDefault(x => x is MethodDeclarationSyntax or PropertyDeclarationSyntax or LocalFunctionStatementSyntax
                                                                        or IndexerDeclarationSyntax or OperatorDeclarationSyntax or ConversionOperatorDeclarationSyntax);
                    return member switch
                    {
                        MethodDeclarationSyntax m => IsFigureType(m.ReturnType.ToString()),
                        PropertyDeclarationSyntax p => IsFigureType(p.Type.ToString()),
                        LocalFunctionStatementSyntax l => IsFigureType(l.ReturnType.ToString()),
                        IndexerDeclarationSyntax i => IsFigureType(i.Type.ToString()),
                        _ => false,
                    };
                default:
                    return false;
            }
        }
        return false;
    }

    // Every way a source can state a Measured figure other than Figure.Measured (see the test above)
    private static IEnumerable<(SyntaxNode Node, string What)> Bypasses(SyntaxNode root)
    {
        foreach (var node in root.DescendantNodes())
        {
            switch (node)
            {
                case UsingDirectiveSyntax u when u.Name is { } name && IsBasisType(name.ToString()) && (u.StaticKeyword.Text == "static" || u.Alias is not null):
                    yield return (u, u.Alias is not null ? "an alias of FigureBasis" : "using static FigureBasis");
                    break;
                case MemberAccessExpressionSyntax m when m.Name.Identifier.Text == "Measured" && IsBasisType(m.Expression.ToString()):
                    {
                        // Allowed only compared: ==, !=, <, <=, >, >=, or a pattern (is, switch arm, relational)
                        var parent = m.Parent;
                        while (parent is ParenthesizedExpressionSyntax)
                            parent = parent.Parent;
                        bool compared = parent is BinaryExpressionSyntax b && (b.IsKind(SyntaxKind.EqualsExpression) || b.IsKind(SyntaxKind.NotEqualsExpression) || b.IsKind(SyntaxKind.LessThanExpression)
                                                                   || b.IsKind(SyntaxKind.LessThanOrEqualExpression) || b.IsKind(SyntaxKind.GreaterThanExpression) || b.IsKind(SyntaxKind.GreaterThanOrEqualExpression))
                                        || parent is ConstantPatternSyntax or RelationalPatternSyntax
                                        || parent?.Parent is IsPatternExpressionSyntax or SwitchExpressionArmSyntax or CasePatternSwitchLabelSyntax;
                        if (!compared)
                            yield return (m, "FigureBasis.Measured stated");
                        break;
                    }
                case CastExpressionSyntax c when IsBasisType(c.Type.ToString()):
                    yield return (c, "a cast to FigureBasis");
                    break;
                case ObjectCreationExpressionSyntax o when IsFigureType(o.Type.ToString()):
                    if (BasisArgument(o.ArgumentList) is not { } basis || !NamedBasis(basis))
                        yield return (o, "a Figure made with a basis that isn't named (nor Measured)");
                    if (o.Initializer is { } init && init.Expressions.Any(e => e is AssignmentExpressionSyntax a && a.Left.ToString() is "Basis" or "Value"))
                        yield return (o, "a Figure's initializer setting its Basis or Value");
                    break;
                case ImplicitObjectCreationExpressionSyntax i when i.ArgumentList.Arguments.Count == 2
                                                               && (TargetIsFigure(i) || i.ArgumentList.Arguments[1].ToString().Contains("Basis", StringComparison.Ordinal)
                                                                   || i.ArgumentList.Arguments.Any(a => a.NameColon?.Name.Identifier.Text == "Basis")):
                    if (BasisArgument(i.ArgumentList) is not { } implicitBasis || !NamedBasis(implicitBasis))
                        yield return (i, "a target-typed Figure made with a basis that isn't named");
                    break;
                case WithExpressionSyntax w when w.Initializer.Expressions.Any(e => e is AssignmentExpressionSyntax a && a.Left.ToString() == "Basis"):
                    yield return (w, "a with setting Basis");
                    break;
                case WithExpressionSyntax w when w.Initializer.Expressions.Any(e => e is AssignmentExpressionSyntax a && a.Left.ToString() == "Value"):
                    yield return (w, "a with setting Value (allowed only where listed: a figure raised, never lowered)");
                    break;
            }
        }
    }
}
