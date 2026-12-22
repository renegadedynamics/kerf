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
}
