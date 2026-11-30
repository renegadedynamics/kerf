// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Engine.Geometry.Bounds;
using Kerf.Engine.Geometry.Bounds.Computation;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;
using Xunit.Abstractions;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// K-40: a box holds what it bounds. A face on a periodic B-spline across its seam was bounded by a grid of samples (its
/// range lies past the surface's stored period), which a rational or uneven surface bulges past between samples. The sweep
/// tries every kind of spline range against a dense sample of what it bounds.
/// </summary>
public class SeamBoxTests(ITestOutputHelper output)
{
    // The reviewer's probe: periodic in U, 8 spans of degree 3, each knot of multiplicity 2, rational (weights 0.3 to 4) and
    // non-uniform; degree 1 in V, its poles round Z at radii 2 to 13, at z = 0 and 1
    private static BSplineSurface Probe(int seed)
    {
        const int degree = 3, multiplicity = 2, spans = 8;
        int count = spans * multiplicity;
        var rng = new Random(seed);
        var points = new Point3D[count * 2];
        var weights = new double[count * 2];
        for (int i = 0; i < count; i++)
        {
            double angle = 2 * Math.PI * i / count, r = 2 + 11 * rng.NextDouble(), w = 0.3 + 3.7 * rng.NextDouble();
            points[i * 2] = new Point3D(r * Math.Cos(angle), r * Math.Sin(angle), 0);
            points[i * 2 + 1] = new Point3D(r * Math.Cos(angle), r * Math.Sin(angle), 1);
            weights[i * 2] = weights[i * 2 + 1] = w;
        }
        return new BSplineSurface(new Grid<Point3D>(points, count, 2), Knots(rng, uniform: false), [0, 1], [.. Enumerable.Repeat(multiplicity, spans + 1)],
                                  [2, 2], degree, 1, uPeriodic: true, weights: new Grid<double>(weights, count, 2));
    }

    // A face from u = −0.5 to 0.5, kept as [7.5, 8.5]: its box was a grid of samples, 0.015 short of the face in y
    [Theory]
    [InlineData(1)]
    [InlineData(2)]
    [InlineData(3)]
    [InlineData(4)]
    public void A_rational_periodic_face_across_its_seam_is_held_by_its_box(int seed)
    {
        BSplineSurface surface = Probe(seed);
        Face face = Face.FromSurface(surface, (new Interval(-0.5, 0.5), new Interval(0, 1))).Value;
        var (u, v) = face.UVBounds;
        BoundingBox points = FacePoints(surface, u, v, 2000, 2);
        foreach (bool optimal in new[] { false, true })
        {
            BoundingBox box = face.BoundingBox(optimal);
            output.WriteLine($"uv {u} {v}, optimal {optimal}: box {box.Min} .. {box.Max}; points {points.Min} .. {points.Max}");
            Assert.True(Short(box, points, 0) <= 0, $"box {box.Min} .. {box.Max} misses points {points.Min} .. {points.Max}");
        }
    }

    // The sweep: every box of every face and edge below holds a dense sample of it (to rounding). Splines periodic in U, in V
    // or both, of degree 2, 3 and 5, each knot of every multiplicity from 1 to the degree, rational or not, knots even or
    // not, over a range inside the period, across the seam, the whole period and a whole period across the seam; the same
    // surfaces through an offset and a trimmed surface, and offsets of ruled ones (degree 1 across); Bézier surfaces and
    // curves whole and in part; periodic curves alike. Each face's loose box (BRepBndLib::Add) and optimal box (AddOptimal,
    // AddCurvedFaceOptimal), each edge's, and the geometric bounds of the raw range and the raw range a period on. All the
    // cases take about a minute, so by default every fourth is run (the same ones on every machine); KERF_BOX_SWEEP=1 runs
    // them all. Before K-40's fixes 1400 of the 4880 boxes fell short: 1256 loose ones, every one over a range past the
    // stored period and every Bézier part's, by up to 1.5, and 144 faces' optimal boxes, by up to 10.4. Faces' optimal boxes
    // that AdjustFaceBox cuts back to their edges still fall short: that is a known gap, decision 12403, left to K-40b, and
    // is held apart (asserted to be there) from any other shortfall of an optimal box, which fails
    [Fact]
    public void Every_spline_box_holds_its_points()
    {
        int stride = Environment.GetEnvironmentVariable("KERF_BOX_SWEEP") == "1" ? 1 : 4, cases = 0;
        bool Take() => cases++ % stride == 0;
        var failures = new List<string>();
        int checks = 0;
        void Check(string what, Box box, BoundingBox points)
        {
            checks++;
            double size = points.Min.DistanceTo(points.Max);
            double shortBy = Short(new BoundingBox(box.CornerMin(), box.CornerMax()), points, 1e-10 * Math.Max(1, size));
            if (shortBy > 0)
            {
                failures.Add(FormattableString.Invariant($"{what}: short by {shortBy:G3}"));
            }
        }
        void CheckBox(string what, BoundingBox box, BoundingBox points)
            => Check(what, new Box(box.Min, box.Max), points);
        // A face's optimal box: short only as the known gap (AdjustFaceBox's cut, K-40b) or it is a failure like any other
        var knownGap = new List<string>();
        void CheckOptimal(string what, Face face, Surface surface, BoundingBox box, BoundingBox points)
        {
            checks++;
            double size = points.Min.DistanceTo(points.Max), slack = 1e-10 * Math.Max(1, size);
            double shortBy = Short(box, points, slack);
            if (shortBy <= 0)
            {
                return;
            }
            string line = FormattableString.Invariant($"{what}: short by {shortBy:G3}");
            (IsCutToEdges(face, surface, box, points, size) ? knownGap : failures).Add(line);
        }

        (double, double)[] periodicRanges = [(1.3, 3.7), (-0.5, 0.5), (0, 8), (-3.3, 4.7)];
        string[] rangeNames = ["inside", "across", "whole", "whole across"];
        foreach (int degree in new[] { 2, 3, 5 })
        {
            for (int m = 1; m <= degree; m++)
            {
                foreach (bool rational in new[] { false, true })
                {
                    foreach (bool uniform in new[] { true, false })
                    {
                        int seed = degree * 1000 + m * 100 + (rational ? 10 : 0) + (uniform ? 1 : 0);
                        foreach (Periodicity periodic in Enum.GetValues<Periodicity>())
                        {
                            BSplineSurface surface = Spline(degree, m, rational, uniform, periodic, seed);
                            for (int r = 0; r < periodicRanges.Length; r++)
                            {
                                var (a, b) = periodicRanges[r];
                                var (u, v) = periodic switch
                                {
                                    Periodicity.U => (new Interval(a, b), new Interval(0.4, 2.6)),
                                    Periodicity.V => (new Interval(0.4, 2.6), new Interval(a, b)),
                                    _ => (new Interval(a, b), new Interval(a, b)),
                                };
                                string name = $"spline {periodic} d{degree} m{m}{(rational ? " rational" : "")}{(uniform ? "" : " uneven")} {rangeNames[r]}";
                                if (Take())
                                {
                                    SweepSurface(name, surface, u, v, Check, CheckBox, CheckOptimal);
                                }
                                if (periodic == Periodicity.U && m < degree && Take())
                                {
                                    var offset = new OffsetSurface(surface, rational ? -0.7 : 0.7);
                                    SweepSurface($"offset {name}", offset, u, v, Check, CheckBox, CheckOptimal);
                                }
                                if (periodic == Periodicity.U && m < degree && Take())
                                {
                                    // An offset of a ruled surface, which isn't ruled: not bounded by its edges
                                    var ruled = new OffsetSurface(Ruled(degree, m, rational, uniform, seed), rational ? 0.7 : -0.7);
                                    SweepSurface($"offset ruled {name}", ruled, u, new Interval(0, 1), Check, CheckBox, CheckOptimal);
                                }
                                if (periodic == Periodicity.U && Take())
                                {
                                    var trimmed = new TrimmedSurface(surface, a, b, 0.4, 2.6);
                                    SweepFace($"trimmed {name}", trimmed, Face.FromSurface(trimmed).Value, CheckBox, CheckOptimal);
                                }
                            }
                        }
                        BSplineCurve3D curve = PeriodicCurve(degree, m, rational, uniform, seed);
                        for (int r = 0; r < periodicRanges.Length; r++)
                        {
                            var (a, b) = periodicRanges[r];
                            if (Take())
                            {
                                SweepCurve($"curve d{degree} m{m}{(rational ? " rational" : "")}{(uniform ? "" : " uneven")} {rangeNames[r]}", curve, a, b, Check, CheckBox);
                            }
                        }
                    }
                }
            }
        }
        foreach (var (du, dv) in new[] { (2, 2), (3, 3), (5, 5), (3, 2), (5, 3) })
        {
            foreach (bool rational in new[] { false, true })
            {
                int seed = du * 10 + dv + (rational ? 500 : 0);
                BezierSurface bezier = Bezier(du, dv, rational, seed);
                foreach (var (u, v) in new[] { (new Interval(0, 1), new Interval(0, 1)), (new Interval(0.2, 0.7), new Interval(0.1, 0.9)), (new Interval(0.6, 1), new Interval(0, 0.35)) })
                {
                    if (Take())
                    {
                        SweepSurface($"bezier {du}x{dv}{(rational ? " rational" : "")} {u} {v}", bezier, u, v, Check, CheckBox, CheckOptimal);
                    }
                }
                BezierCurve3D bc = BezierCurve(du, rational, seed);
                foreach (var (a, b) in new[] { (0.0, 1.0), (0.2, 0.7), (0.65, 1.0) })
                {
                    if (Take())
                    {
                        SweepCurve($"bezier curve d{du}{(rational ? " rational" : "")} [{a}, {b}]", bc, a, b, Check, CheckBox);
                    }
                }
            }
        }
        output.WriteLine($"{checks} boxes checked of {cases} cases (every {stride}), {failures.Count} short, "
                         + $"{knownGap.Count} faces' optimal boxes cut back to their edges (the known gap, K-40b)");
        // Grouped by kind of box and of shape, the degree, multiplicity and Bézier ranges left out
        foreach (var group in failures.GroupBy(f => System.Text.RegularExpressions.Regex.Replace(f[..f.LastIndexOf(':')], @" d\d m\d| \[[^\]]*\]| \d+x\d+", "")).OrderBy(g => g.Key))
        {
            output.WriteLine($"{group.Count(),4} {group.Key}, at most {group.Max(f => double.Parse(f[(f.LastIndexOf(' ') + 1)..], System.Globalization.CultureInfo.InvariantCulture)):G3}");
        }
        foreach (string failure in failures.Take(60))
        {
            output.WriteLine(failure);
        }
        Assert.True(failures.Count == 0, $"{failures.Count} of {checks} boxes miss what they bound; the first: {string.Join("; ", failures.Take(5))}");
        // The known gap (decision 12403): AdjustFaceBox cuts a trimmed face's optimal box back to its edges where its search
        // finds no extremum near a side, or the nearest outside the face, though the face reaches past its edges inside it.
        // K-40b closes it; this then fails, as a reminder to take the gap out of this test and of decision 12403
        Assert.True(knownGap.Count > 0, "no face's optimal box is cut short by AdjustFaceBox any more: K-40b's gap is closed; update this test and decision 12403");
        foreach (string gap in knownGap.Take(20))
        {
            output.WriteLine($"known gap: {gap}");
        }
    }

    private enum Periodicity { U, V, Both }

    private void SweepSurface(string name, Surface surface, Interval u, Interval v, Action<string, Box, BoundingBox> check, Action<string, BoundingBox, BoundingBox> checkBox,
                              Action<string, Face, Surface, BoundingBox, BoundingBox> checkOptimal)
    {
        // The geometric bounds over the raw range, and over it a period on where the surface is periodic
        BoundingBox raw = FacePoints(surface, u, v, 120, 120);
        var bounds = new SurfaceBounds(surface);
        check($"{name}: surface box", bounds.Box(u.Min, u.Max, v.Min, v.Max, 0), raw);
        check($"{name}: surface optimal box", bounds.BoxOptimal(u.Min, u.Max, v.Min, v.Max, 0), raw);
        if (surface.IsUPeriodic || surface.IsVPeriodic)
        {
            double du = surface.IsUPeriodic ? surface.UPeriod : 0, dv = surface.IsVPeriodic ? surface.VPeriod : 0;
            check($"{name}: surface box a period on", bounds.Box(u.Min + du, u.Max + du, v.Min + dv, v.Max + dv, 0), raw);
        }
        SweepFace(name, surface, Face.FromSurface(surface, (u, v)).Value, checkBox, checkOptimal);
    }

    private static void SweepFace(string name, Surface surface, Face face, Action<string, BoundingBox, BoundingBox> checkBox,
                                  Action<string, Face, Surface, BoundingBox, BoundingBox> checkOptimal)
    {
        var (fu, fv) = face.UVBounds;
        BoundingBox points = FacePoints(surface, fu, fv, 120, 120);
        checkBox($"{name}: face box", face.BoundingBox(), points);
        checkOptimal($"{name}: face optimal box", face, surface, face.BoundingBox(optimal: true), points);
    }

    // Whether a face's optimal box falls short only by AdjustFaceBox's cut: the surface's own optimal box over the face's
    // parameters holds the points, and every side that misses them is the box of the face's edges there
    private static bool IsCutToEdges(Face face, Surface surface, BoundingBox box, BoundingBox points, double size)
    {
        var (u, v) = face.UVBounds;
        Box whole = new SurfaceBounds(surface).BoxOptimal(u.Min, u.Max, v.Min, v.Max, 0);
        double slack = 1e-10 * Math.Max(1, size), same = 1e-6 * Math.Max(1, size);
        if (Short(new BoundingBox(whole.CornerMin(), whole.CornerMax()), points, slack) > 0)
        {
            return false;
        }
        var edges = BoundingBox.Empty;
        foreach (Edge edge in face.AllEdges())
        {
            edges = edges.Union(edge.BoundingBox(optimal: true));
        }
        (double Box, double Points, double Edges)[] sides =
        [
            (-box.Min.X, -points.Min.X, -edges.Min.X), (-box.Min.Y, -points.Min.Y, -edges.Min.Y), (-box.Min.Z, -points.Min.Z, -edges.Min.Z),
            (box.Max.X, points.Max.X, edges.Max.X), (box.Max.Y, points.Max.Y, edges.Max.Y), (box.Max.Z, points.Max.Z, edges.Max.Z),
        ];
        return sides.All(side => side.Points - side.Box <= slack || Math.Abs(side.Box - side.Edges) <= same);
    }

    private static void SweepCurve(string name, Curve3D curve, double a, double b, Action<string, Box, BoundingBox> check, Action<string, BoundingBox, BoundingBox> checkBox)
    {
        BoundingBox points = CurvePoints(curve, a, b, 4000);
        var bounds = new CurveBounds(curve);
        check($"{name}: curve box", bounds.Box(a, b, 0), points);
        check($"{name}: curve optimal box", bounds.BoxOptimal(a, b, 0), points);
        if (curve.IsPeriodic)
        {
            check($"{name}: curve box a period on", bounds.Box(a + curve.Period, b + curve.Period, 0), points);
        }
        Edge edge = Edge.FromCurve(curve, new Interval(a, b)).Value;
        checkBox($"{name}: edge box", edge.BoundingBox(), points);
        checkBox($"{name}: edge optimal box", edge.BoundingBox(optimal: true), points);
    }

    // 8 spans over [0, 8], even or of random lengths
    private static double[] Knots(Random rng, bool uniform)
    {
        var lengths = Enumerable.Range(0, 8).Select(_ => uniform ? 1 : 0.3 + rng.NextDouble()).ToArray();
        double total = lengths.Sum();
        var knots = new double[9];
        for (int k = 1; k <= 8; k++)
        {
            knots[k] = knots[k - 1] + 8 * lengths[k - 1] / total;
        }
        knots[8] = 8;
        return knots;
    }

    // A periodic direction: 8 spans each knot of multiplicity m. A non-periodic one: degree 2, 3 spans over [0, 3]. Periodic
    // in one direction, the poles go round Z at radii 2 to 13 and climb with the other; in both, round a torus of radii 10
    // to 15 and 2 to 6. Weights 0.3 to 4 where rational
    private static BSplineSurface Spline(int degree, int m, bool rational, bool uniform, Periodicity periodic, int seed)
    {
        var rng = new Random(seed * 7 + (int)periodic);
        int around = 8 * m, along = 5;
        bool uP = periodic != Periodicity.V, vP = periodic != Periodicity.U;
        int nu = uP ? around : along, nv = vP ? around : along;
        var points = new Point3D[nu * nv];
        var weights = new double[nu * nv];
        for (int i = 0; i < nu; i++)
        {
            for (int j = 0; j < nv; j++)
            {
                double r = 2 + 11 * rng.NextDouble();
                if (periodic == Periodicity.Both)
                {
                    double a = 2 * Math.PI * i / nu, c = 2 * Math.PI * j / nv, big = 10 + 5 * rng.NextDouble(), small = 2 + 4 * rng.NextDouble();
                    points[i * nv + j] = new Point3D((big + small * Math.Cos(c)) * Math.Cos(a), (big + small * Math.Cos(c)) * Math.Sin(a), small * Math.Sin(c));
                }
                else
                {
                    int k = uP ? i : j, h = uP ? j : i;
                    double a = 2 * Math.PI * k / around;
                    points[i * nv + j] = new Point3D(r * Math.Cos(a), r * Math.Sin(a), h + rng.NextDouble() - 0.5);
                }
                weights[i * nv + j] = rational ? 0.3 + 3.7 * rng.NextDouble() : 1;
            }
        }
        double[] periodicKnots = Knots(rng, uniform);
        int[] periodicMults = [.. Enumerable.Repeat(m, 9)];
        double[] openKnots = [0, 1, 2, 3];
        int[] openMults = [3, 1, 1, 3];
        return new BSplineSurface(new Grid<Point3D>(points, nu, nv),
                                  uP ? periodicKnots : openKnots, vP ? periodicKnots : openKnots,
                                  uP ? periodicMults : openMults, vP ? periodicMults : openMults,
                                  uP ? degree : 2, vP ? degree : 2, uP, vP,
                                  rational ? new Grid<double>(weights, nu, nv) : default);
    }

    // Periodic in U as the probe is, of degree 1 in V over one span: its poles round Z at radii 2 to 13, at z = 0 and 1
    private static BSplineSurface Ruled(int degree, int m, bool rational, bool uniform, int seed)
    {
        var rng = new Random(seed * 11 + 3);
        int count = 8 * m;
        var points = new Point3D[count * 2];
        var weights = new double[count * 2];
        for (int i = 0; i < count; i++)
        {
            double angle = 2 * Math.PI * i / count, r = 2 + 11 * rng.NextDouble(), w = 0.3 + 3.7 * rng.NextDouble();
            points[i * 2] = new Point3D(r * Math.Cos(angle), r * Math.Sin(angle), 0);
            points[i * 2 + 1] = new Point3D(r * Math.Cos(angle), r * Math.Sin(angle), 1);
            weights[i * 2] = weights[i * 2 + 1] = rational ? w : 1;
        }
        return new BSplineSurface(new Grid<Point3D>(points, count, 2), Knots(rng, uniform), [0, 1], [.. Enumerable.Repeat(m, 9)], [2, 2],
                                  degree, 1, uPeriodic: true, weights: rational ? new Grid<double>(weights, count, 2) : default);
    }

    private static BSplineCurve3D PeriodicCurve(int degree, int m, bool rational, bool uniform, int seed)
    {
        var rng = new Random(seed * 13 + 5);
        int count = 8 * m;
        var poles = new Point3D[count];
        var weights = new double[count];
        for (int i = 0; i < count; i++)
        {
            double a = 2 * Math.PI * i / count, r = 2 + 11 * rng.NextDouble();
            poles[i] = new Point3D(r * Math.Cos(a), r * Math.Sin(a), 2 * rng.NextDouble() - 1);
            weights[i] = 0.3 + 3.7 * rng.NextDouble();
        }
        return new BSplineCurve3D(poles, Knots(rng, uniform), [.. Enumerable.Repeat(m, 9)], degree, periodic: true, rational ? weights : default);
    }

    private static BezierSurface Bezier(int du, int dv, bool rational, int seed)
    {
        var rng = new Random(seed);
        var points = new Point3D[(du + 1) * (dv + 1)];
        var weights = new double[points.Length];
        for (int i = 0; i <= du; i++)
        {
            for (int j = 0; j <= dv; j++)
            {
                points[i * (dv + 1) + j] = new Point3D(i * 3 + 4 * rng.NextDouble(), j * 3 + 4 * rng.NextDouble(), 10 * rng.NextDouble() - 5);
                weights[i * (dv + 1) + j] = 0.3 + 3.7 * rng.NextDouble();
            }
        }
        return new BezierSurface(new Grid<Point3D>(points, du + 1, dv + 1), rational ? new Grid<double>(weights, du + 1, dv + 1) : default);
    }

    private static BezierCurve3D BezierCurve(int degree, bool rational, int seed)
    {
        var rng = new Random(seed + 1);
        var poles = Enumerable.Range(0, degree + 1).Select(i => new Point3D(i * 3 + 4 * rng.NextDouble(), 10 * rng.NextDouble() - 5, 10 * rng.NextDouble() - 5)).ToArray();
        var weights = Enumerable.Range(0, degree + 1).Select(_ => 0.3 + 3.7 * rng.NextDouble()).ToArray();
        return new BezierCurve3D(poles, rational ? weights : default);
    }

    private static BoundingBox FacePoints(Surface surface, Interval u, Interval v, int nu, int nv)
    {
        var points = new Point3D[(nu + 1) * (nv + 1)];
        for (int i = 0; i <= nu; i++)
        {
            for (int j = 0; j <= nv; j++)
            {
                points[i * (nv + 1) + j] = surface.Evaluate(u.Min + (u.Max - u.Min) * i / nu, v.Min + (v.Max - v.Min) * j / nv);
            }
        }
        return BoundingBox.Of(points);
    }

    private static BoundingBox CurvePoints(Curve3D curve, double a, double b, int n)
        => BoundingBox.Of([.. Enumerable.Range(0, n + 1).Select(i => curve.Evaluate(a + (b - a) * i / n))]);

    // How far the points reach past the box, less the slack; 0 or less where it holds them
    private static double Short(BoundingBox box, BoundingBox points, double slack)
        => new[]
        {
            box.Min.X - points.Min.X, box.Min.Y - points.Min.Y, box.Min.Z - points.Min.Z,
            points.Max.X - box.Max.X, points.Max.Y - box.Max.Y, points.Max.Z - box.Max.Z,
        }.Max() - slack;
}
