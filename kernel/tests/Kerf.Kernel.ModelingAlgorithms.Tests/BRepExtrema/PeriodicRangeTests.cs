// Kerf: tests of distances to a periodic B-spline over a range that leaves its first period (decisions 83101 to 83103).
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Engine.Extrema;
using Kerf.Engine.Geometry.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// The truths come from the curve's own points: 500 in every knot span of the range, each local least refined. None of the
/// kernel's searches is used for them.
/// </summary>
public class PeriodicRangeTests
{
    // The range in periods from the first knot. The first two stay in the first period: they were right, and are the neighbours
    public static TheoryData<int, bool, double, double> Ranges()
    {
        var data = new TheoryData<int, bool, double, double>();
        foreach (int degree in new[] { 1, 2, 3, 5 })
        {
            foreach (bool sharp in new[] { false, true })
            {
                foreach (var (from, to) in new[] { (0, 1), (0.11, 0.83), (0.37, 1.37), (-0.37, 0.63), (-1, 0), (1, 2), (2.37, 3.37), (0.8, 1.3), (0.9999999999999998, 1.9999999999999998) })
                {
                    data.Add(degree, sharp, from, to);
                }
            }
        }

        return data;
    }

    // A closed curve about 100 across: smooth (simple knots), or with a corner at every knot (as many as the degree)
    private static BSplineCurve3D Curve(Random random, int degree, bool sharp, bool flat)
    {
        int spans = random.Next(8, 13), each = sharp ? degree : 1, count = spans * each;
        Point3D[] corners = [.. Enumerable.Range(0, count).Select(i =>
        {
            double angle = 2 * Math.PI * i / count, radius = 40 + 60 * random.NextDouble();
            return new Point3D(radius * Math.Cos(angle), radius * Math.Sin(angle), flat ? 0 : 30 * random.NextDouble());
        })];
        double[] knots = [.. Enumerable.Range(0, spans + 1).Select(i => (double)i)];
        return new BSplineCurve3D(corners, knots, [.. knots.Select(_ => each)], degree, true);
    }

    private static BSplineCurve2D Flat(BSplineCurve3D c) => new([.. c.ControlPoints.Select(p => new Point2D(p.X, p.Y))],
        [.. Enumerable.Range(1, c.KnotCount).Select(c.Knot)], [.. Enumerable.Range(1, c.KnotCount).Select(c.Multiplicity)], c.Degree, true);

    private static double Least(Func<double, double> f, double a, double b)
    {
        double[] ends = [a, .. Enumerable.Range((int)Math.Floor(a) - 1, (int)(b - a) + 4).Select(k => (double)k).Where(k => k > a && k < b), b];
        double[] at = [.. Enumerable.Range(0, ends.Length - 1).SelectMany(i => Enumerable.Range(0, 500).Select(j => ends[i] + (ends[i + 1] - ends[i]) * j / 500)), b];
        double[] values = [.. at.Select(f)];
        double best = values.Min();
        for (int i = 0; i < at.Length; i++)
        {
            if ((i > 0 && values[i] > values[i - 1]) || (i < at.Length - 1 && values[i] > values[i + 1]))
            {
                continue;
            }

            foreach (int side in new[] { Math.Max(0, i - 1), Math.Min(at.Length - 1, i + 1) })
            {
                double lo = Math.Min(at[side], at[i]), hi = Math.Max(at[side], at[i]);
                for (int k = 0; k < 60; k++)
                {
                    double p = lo + (hi - lo) / 3, q = hi - (hi - lo) / 3;
                    if (f(p) < f(q)) { hi = q; } else { lo = p; }
                }

                best = Math.Min(best, f((lo + hi) / 2));
            }
        }

        return best;
    }

    private static Edge EdgeOf(Curve3D curve, double a, double b)
    {
        var builder = new BrepBuilder();
        Edge edge = new();
        builder.MakeEdge(ref edge, curve, 1e-7);
        Vertex start = new(), end = new();
        builder.MakeVertex(ref start, curve.Evaluate(a), 1e-7);
        if (curve.Evaluate(a).DistanceTo(curve.Evaluate(b)) < 1e-9)
        {
            end = start;
        }
        else
        {
            builder.MakeVertex(ref end, curve.Evaluate(b), 1e-7);
        }

        builder.Add(edge, start.Oriented(Orientation.Forward));
        builder.Add(edge, end.Oriented(Orientation.Reversed));
        builder.Range(edge, a, b);
        return edge;
    }

    private static Point3D Near(Random random, Curve3D c, double t) =>
        c.Evaluate(t).Translated(new Vector3D(random.NextDouble() - 0.5, random.NextDouble() - 0.5, random.NextDouble() - 0.5));

    // Decision 83101: up to 60 of 240 points a row were too long at degree 1, by up to 165, and up to 9 at the others
    [Theory]
    [MemberData(nameof(Ranges))]
    public void ThePointToCurveSearchLooksAtEverySpan(int degree, bool sharp, double from, double to)
    {
        for (int seed = 0; seed < 6; seed++)
        {
            var random = new Random(seed * 7 + degree);
            BSplineCurve3D curve = Curve(random, degree, sharp, true);
            double period = curve.LastParameter, a = from * period, b = to * period;
            var search = new CurvePointExtrema();
            search.Initialize(new CurveAdaptor(curve, a, b), a, b);
            var flat = new ExtPC2d();
            flat.Initialize(new CurveAdaptor2D(Flat(curve), a, b), a, b);
            for (int i = 0; i < 20; i++)
            {
                Point3D p = i % 2 == 0 ? Near(random, curve, a + (b - a) * random.NextDouble())
                    : new Point3D(260 * (random.NextDouble() - 0.5), 260 * (random.NextDouble() - 0.5), 20 * random.NextDouble());
                double right = Least(t => curve.Evaluate(t).DistanceTo(p), a, b);

                search.Perform(p);
                search.TrimmedSquareDistances(out double d1, out double d2, out _, out _);
                double found = Enumerable.Range(1, search.ExtCount).Select(search.SquareDistance).Append(d1).Append(d2).Min();
                Assert.True(Allowed(degree, sharp, from) || Math.Abs(Math.Sqrt(found) - right) < 1e-5, $"3D, seed {seed}, point {i}: {Math.Sqrt(found)} for {right}");

                double rightFlat = Math.Sqrt(Math.Max(0, right * right - p.Z * p.Z));
                flat.Perform(new Point2D(p.X, p.Y));
                flat.TrimmedSquareDistances(out d1, out d2, out _, out _);
                found = Enumerable.Range(1, flat.ExtCount).Select(flat.SquareDistance).Append(d1).Append(d2).Min();
                Assert.True(Allowed(degree, sharp, from) || Math.Abs(Math.Sqrt(found) - rightFlat) < 1e-5, $"2D, seed {seed}, point {i}: {Math.Sqrt(found)} for {rightFlat}");
            }
        }

        // Within its first period a curve with corners keeps OCCT's samples, which can miss a point beside a corner
        static bool Allowed(int degree, bool sharp, double from) => (sharp || degree == 1) && (from is 0 or 0.11);
    }

    // Decision 83102: a distance to an edge is right and proved wherever its range lies
    [Theory]
    [MemberData(nameof(Ranges))]
    public void ADistanceToAnEdgeIsRightAndProved(int degree, bool sharp, double from, double to)
    {
        // A box of a curve that starts a rounding below its last knot can't be made (a failure that is said; before too)
        if (from is > 0.99 and < 1)
        {
            return;
        }

        for (int seed = 0; seed < 3; seed++)
        {
            var random = new Random(seed * 7 + degree);
            BSplineCurve3D curve = Curve(random, degree, sharp, false);
            double period = curve.LastParameter, a = from * period, b = to * period;
            Edge edge = EdgeOf(curve, a, b);
            for (int i = 0; i < 8; i++)
            {
                Point3D p = Near(random, curve, a + (b - a) * random.NextDouble());
                Check(Vertex.VertexAt(p), Least(t => curve.Evaluate(t).DistanceTo(p), a, b), $"seed {seed}, point {i}");
            }

            for (int i = 0; i < 2; i++)
            {
                var p = new Point3D(200 * (random.NextDouble() - 0.5), 200 * (random.NextDouble() - 0.5), 60 * random.NextDouble());
                var along = new Direction3D(random.NextDouble() - 0.5, random.NextDouble() - 0.5, random.NextDouble() - 0.5);
                var line = new LineCurve3D(p, along);
                Check(EdgeOf(line, 0, 40), Least(t =>
                {
                    Point3D c = curve.Evaluate(t);
                    return c.DistanceTo(line.Evaluate(Math.Clamp(new Vector3D(p, c).Dot(new Vector3D(p, line.Evaluate(1))), 0, 40)));
                }, a, b), $"seed {seed}, line {i}");
            }

            void Check(Shape other, double right, string what)
            {
                var result = other.Distance(edge);
                Assert.True(result.IsSuccess, what);
                Assert.True(Math.Abs(result.Value.Value - right) <= 1e-6, $"{what}: {result.Value.Value} for {right}");
                Assert.Empty(result.Diagnostics);
            }
        }
    }

    // Decision 83103: the ends of the range, on the curve's adaptors, are the curve's own points there
    [Theory]
    [MemberData(nameof(Ranges))]
    public void TheRangesEndsAreOnTheCurve(int degree, bool sharp, double from, double to)
    {
        BSplineCurve3D curve = Curve(new Random(degree), degree, sharp, true);
        double a = from * curve.LastParameter, b = to * curve.LastParameter;
        BSplineCurve2D flat = Flat(curve);
        var adaptor = new CurveAdaptor2D(flat, a, b);
        var solid = new CurveAdaptor(curve, a, b);
        foreach (double t in new[] { a, b })
        {
            Assert.True(adaptor.Value(t).DistanceTo(flat.Evaluate(t)) < 1e-9);
            Assert.True(solid.Value(t).DistanceTo(curve.Evaluate(t)) < 1e-9);
            adaptor.D1(t, out Point2D p, out _);
            Assert.True(p.DistanceTo(flat.Evaluate(t)) < 1e-9);
        }
    }

    // Decision 83104: the parameter came round to 4.4e-16 below the first knot, and the last span's polynomial gave
    // (-2110, 920, 0) there. The distance was then measured to it, and said to be proved
    [Fact]
    public void TheSeamOfACurveManyPeriodsUpIsOnTheCurve()
    {
        double[] knots = [-3.7, -3.5, -3.3, -3.1, -2.9, -2.7];
        Point3D[] poles = [new(100, 0, 0), new(30, 90, 0), new(-80, 60, 0), new(-80, -60, 0), new(30, -90, 0)];
        var curve = new BSplineCurve3D(poles, knots, [1, 1, 1, 1, 1, 1], 3, true);
        Assert.True(new CurveAdaptor(curve, 46.5, 47.5).Value(47.3).DistanceTo(new Point3D(70.0 / 3, 70, 0)) < 1e-9);

        // Where the wild point was: the curve is 100 across
        var far = Vertex.VertexAt(new Point3D(-2110, 920, 0));
        double right = Least(t => curve.Evaluate(-3.7 + t).DistanceTo(new Point3D(-2110, 920, 0)), 0, 1);
        var result = far.Distance(EdgeOf(curve, 46.5, 47.5));
        Assert.True(Math.Abs(result.Value.Value - right) < 1e-6, $"{result.Value.Value} for {right}");
        Assert.Empty(result.Diagnostics);
    }

    public static TheoryData<int, bool> Degrees()
    {
        var data = new TheoryData<int, bool>();
        for (int degree = 1; degree <= 9; degree++)
        {
            data.Add(degree, false);
            data.Add(degree, true);
        }

        return data;
    }

    // Decision 83104: at the seam of any period, and one rounding to either side, the parameter could come round to just
    // outside the first period: below the first knot from above, or above the last from below
    [Theory]
    [MemberData(nameof(Degrees))]
    public void TheAdaptorsAreOnTheirCurvesAndSurfacesAtEverySeam(int degree, bool rational)
    {
        int[] periods = [-1000, -51, -50, -16, -7, -3, -2, -1, 0, 1, 2, 3, 7, 16, 50, 51, 1000];
        for (int seed = 0; seed < 12; seed++)
        {
            var random = new Random((degree * 100) + seed);
            double first = seed % 3 == 0 ? 0 : Math.Round(20 * (random.NextDouble() - 0.5), 1 + (seed % 3));
            double period = seed % 4 == 0 ? 2 * Math.PI : Math.Round(0.5 + (20 * random.NextDouble()), 2);
            int spans = degree + 3, across = 1 + ((degree + seed) % 4), rows = across + 3;
            double[] along = [.. Enumerable.Range(0, spans + 1).Select(i => first + (period * i / spans))];
            double[] over = [.. Enumerable.Range(0, rows + 1).Select(i => (0.6 * period * i / rows) - first)];
            double Weight() => rational ? Math.Pow(10, random.NextDouble() - 0.5) : 1;
            Point3D Pole(int i, int j)
            {
                double u = 2 * Math.PI * i / spans, v = 2 * Math.PI * j / rows, r = 60 + (20 * Math.Cos(v)) + (5 * random.NextDouble());
                return new Point3D(r * Math.Cos(u), r * Math.Sin(u), 20 * Math.Sin(v));
            }

            Point3D[] poles = [.. Enumerable.Range(0, spans).Select(i => Pole(i, 0))];
            double[] weights = [.. poles.Select(_ => Weight())];
            int[] ones = [.. along.Select(_ => 1)];
            var curve = rational ? new BSplineCurve3D(poles, along, ones, degree, true, weights) : new BSplineCurve3D(poles, along, ones, degree, true);
            Point2D[] flatPoles = [.. poles.Select(p => new Point2D(p.X, p.Y))];
            var flat = rational ? new BSplineCurve2D(flatPoles, along, ones, degree, true, weights) : new BSplineCurve2D(flatPoles, along, ones, degree, true);
            var net = new Grid<Point3D>(Enumerable.Range(0, spans * rows).Select(k => Pole(k / rows, k % rows)).ToArray(), spans, rows);
            var surface = rational
                ? new BSplineSurface(net, along, over, ones, [.. over.Select(_ => 1)], degree, across, true, true,
                    new Grid<double>(Enumerable.Range(0, spans * rows).Select(_ => Weight()).ToArray(), spans, rows))
                : new BSplineSurface(net, along, over, ones, [.. over.Select(_ => 1)], degree, across, true, true);

            var space = new CurveAdaptor(curve);
            var plane = new CurveAdaptor2D(flat);
            var sheet = new SurfaceAdaptor(surface);
            double tolerance = 1e-6, middle = over[0] + (0.45 * (over[^1] - over[0])), centre = first + (0.45 * period);
            foreach (int k in periods)
            {
                double u = first + (k * period), v = over[0] + (k * (over[^1] - over[0]));
                foreach (int side in new[] { -1, 0, 1 })
                {
                    double at = Beside(u, side), beside = Beside(v, side);
                    string where = $"seed {seed}, period {k}, side {side}";
                    Assert.True(space.Value(at).DistanceTo(curve.Evaluate(first)) < tolerance, where);
                    Assert.True(plane.Value(at).DistanceTo(flat.Evaluate(first)) < tolerance, where);
                    Assert.True(sheet.Value(at, middle).DistanceTo(surface.Evaluate(first, middle)) < tolerance, where + " in u");
                    Assert.True(sheet.Value(centre, beside).DistanceTo(surface.Evaluate(centre, over[0])) < tolerance, where + " in v");
                    Assert.True(sheet.Value(at, beside).DistanceTo(surface.Evaluate(first, over[0])) < tolerance, where + " in both");
                    sheet.D1(at, beside, out Point3D p, out _, out _);
                    Assert.True(p.DistanceTo(surface.Evaluate(first, over[0])) < tolerance, where + " with derivatives");

                    // Where the other parameter is at the face's end, its span's side is looked for first (decision 83103)
                    sheet.D1(at, over[0], out p, out _, out _);
                    Assert.True(p.DistanceTo(surface.Evaluate(first, over[0])) < tolerance, where + " in u, at v's end");
                    sheet.D1(first, beside, out p, out _, out _);
                    Assert.True(p.DistanceTo(surface.Evaluate(first, over[0])) < tolerance, where + " in v, at u's end");
                    new SurfaceAdaptor(surface, at, at + (0.4 * period), over[0], over[^1]).D1(at, middle, out p, out _, out _);
                    Assert.True(p.DistanceTo(surface.Evaluate(first, middle)) < tolerance, where + " start of a face's range");

                    // And as the start and the end of a range (decision 83103)
                    Assert.True(new CurveAdaptor(curve, at, at + (0.4 * period)).Value(at).DistanceTo(curve.Evaluate(first)) < tolerance, where + " start");
                    Assert.True(new CurveAdaptor(curve, at - (0.4 * period), at).Value(at).DistanceTo(curve.Evaluate(first)) < tolerance, where + " end");
                    Assert.True(new CurveAdaptor2D(flat, at, at + (0.4 * period)).Value(at).DistanceTo(flat.Evaluate(first)) < tolerance, where + " start, flat");
                    Assert.True(new CurveAdaptor2D(flat, at - (0.4 * period), at).Value(at).DistanceTo(flat.Evaluate(first)) < tolerance, where + " end, flat");
                }
            }
        }

        static double Beside(double t, int side) => side < 0 ? Math.BitDecrement(t) : side > 0 ? Math.BitIncrement(t) : t;
    }

    // The Geom2dGcc oracle's Circ2dTanCen(curve, centre) #40, where OCCT finds no extremum over the moved range and throws. The
    // range's one extremum is a corner at the seam, the farthest point: a circle through it isn't tangent to the curve, so
    // there is none, as on the same curve with its knots starting one later, where the range is in the first period
    [Fact]
    public void ACornerAtTheSeamOfAMovedRangeIsNoTangency()
    {
        Point2D a = new(-1.2426339887281106, 4.9897531582926185), b = new(-7.676841652801652, -5.538876380556671);
        const double first = 3.977956356936115, second = 5.929148495629966, third = 6.211071164445521, from = 6.102479762743055, to = 7.668484631695566;
        foreach (double weight in new[] { 1, 0.3 })
        {
            var moved = new BSplineCurve2D([a, b], [first, second, third], [1, 1, 1], 1, true, [1, weight]);
            var unmoved = new BSplineCurve2D([b, a], [second, third, second + (third - first)], [1, 1, 1], 1, true, [weight, 1]);
            var centre = new Point2D(0.8042485531439301, -7.610770843741843);
            double[] distances = [.. Enumerable.Range(0, 200001).Select(i => moved.Evaluate(from + (to - from) * i / 200000).DistanceTo(centre))];
            Assert.Equal(1, Enumerable.Range(1, 199999).Count(i => (distances[i] - distances[i - 1]) * (distances[i + 1] - distances[i]) < 0));
            Assert.Equal(a.DistanceTo(centre), distances.Max(), 1e-3);
            // Neither slope of the distance there is nothing
            Assert.True(moved.Evaluate(third).DistanceTo(centre) - moved.Evaluate(third - 1e-6).DistanceTo(centre) > 1e-6);
            Assert.True(moved.Evaluate(third).DistanceTo(centre) - moved.Evaluate(third + 1e-6).DistanceTo(centre) > 1e-7);
            foreach (var curve in new[] { moved, unmoved })
            {
                var adaptor = new CurveAdaptor2D(new TrimmedCurve2D(curve, from, to));
                var extrema = new ExtPC2d(centre, adaptor, from, to, 1e-7);
                Assert.Equal(1, extrema.ExtCount);
                Assert.Equal(third, extrema.Point(1).Parameter(), 1e-9);
                Assert.False(Solve(adaptor, centre).IsDone);
            }
        }
    }

    // And a tangency that is one is found, at the seam too, on a smooth closed curve moved by a third of a period
    [Fact]
    public void ACircleTangentAtOrPastTheSeamIsFound()
    {
        var curve = Flat(Curve(new Random(83101), 3, false, true));
        double period = curve.LastParameter - curve.FirstParameter;
        foreach (double at in new[] { 1.0, 1.1 })
        {
            // The centre a little off the curve, along its normal at the touching point
            double t = curve.FirstParameter + at * period;
            curve.D1(t, out Point2D on, out Vector2D slope);
            var centre = on.Translated(new Vector2D(-slope.Y, slope.X) * (0.5 / slope.Magnitude));
            var solver = Solve(new CurveAdaptor2D(new TrimmedCurve2D(curve, curve.FirstParameter + 0.37 * period, curve.FirstParameter + 1.37 * period)), centre);
            Assert.True(solver.IsDone);
            Assert.Equal(0.5, solver.ThisSolution(1).Radius, 1e-9);
        }
    }

    private static Kerf.Engine.Construction.Constraints.Circ2dTanCen Solve(CurveAdaptor2D curve, Point2D centre) =>
        new(new Kerf.Engine.Construction.Constraints.QualifiedCurve(curve, Kerf.Engine.Construction.Constraints.Qualifier.Unqualified),
            new Kerf.Engine.Geometry.Objects.CartesianPoint2(centre.X, centre.Y), 1e-7);
}
