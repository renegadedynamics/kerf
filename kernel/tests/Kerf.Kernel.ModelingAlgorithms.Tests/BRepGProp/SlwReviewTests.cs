// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine;
using Kerf.Engine.Measurement;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>Review 1 of lane SLW: what it found (decision 89216).</summary>
public class SlwReviewTests
{
    /// <summary>
    /// The evaluations kept while a face is integrated about one point are of the surface's own (u, v): one recorded across, with U
    /// and V changed over, isn't what an integration along asks for at the same two numbers, nor the other way round. The two
    /// integrations can go different ways, as across is given up where a precision isn't met.
    /// </summary>
    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void What_is_kept_across_is_not_read_back_along(bool acrossFirst)
    {
        var poles = new NCollection_Array2<Point3D>(1, 2, 1, 2);
        (poles[1, 1], poles[1, 2], poles[2, 1], poles[2, 2]) = (new(0, 0, 0), new(0, 3, 1), new(7, 0, 2), new(7, 3, 5));
        Face face = AcrossMeasureTests.Of(new BezierSurface(poles), AcrossMeasureTests.Ring(0.5, 0.5, 0.4, 20));
        NormalTape tape = NormalTape.Rent();
        try
        {
            var integrand = new FaceIntegrand(face) { Tape = tape };
            tape.Begin(face);
            tape.Pass(1e-6);
            integrand.Across = acrossFirst;
            integrand.Normal(0.25, 0.75, out _, out _);
            tape.Replay();
            tape.Begin(face);
            tape.Pass(1e-6);
            integrand.Across = !acrossFirst;
            integrand.Normal(0.25, 0.75, out Point3D read, out _);

            integrand.Tape = null;
            integrand.Normal(0.25, 0.75, out Point3D fresh, out _);
            Assert.Equal(fresh, read);
        }
        finally
        {
            NormalTape.Return(tape);
        }
    }

    /// <summary>
    /// A flat strip of many spans, cut along one side by a polyline of more: the long side, met after the polyline, is split at its
    /// own worst interval and not at one of the polyline's, whose errors are still in the work vectors past what's cleared for it.
    /// The strip's area is a sum over its pieces of a one-dimensional integral, so the truth owes nothing to the integrator.
    /// </summary>
    [Theory]
    [InlineData(80, 300, 1e-4, false)]
    [InlineData(200, 1000, 1e-8, false)]
    [InlineData(80, 300, 1e-6, true)]
    public void A_later_arc_is_not_split_where_an_earlier_one_was(int spans, int arcSpans, double eps, bool confirmed)
    {
        var wrong = new List<string>();
        for (int seed = 0; seed < 25; seed++)
        {
            (Face face, double area) = Strip(seed, spans, arcSpans);
            double figure;
            if (confirmed)
            {
                // As Face.Area asks for it
                var properties = new Properties(new Point3D(0, 0, 0));
                MassPropertiesBuilder.SurfaceProperties(face, properties, eps, closeGaps: true, confirm: true);
                figure = properties.Mass();
            }
            else
            {
                var properties = new Sinert();
                properties.SetLocation(new Point3D(0, 0, 0));
                properties.Perform(new FaceIntegrand(face), new Domain(face), eps);
                figure = properties.Mass();
            }

            double off = Math.Abs(figure / area - 1);
            if (off > eps)
            {
                wrong.Add($"{seed}: {figure:R} against {area:R}, {off:E1} out");
            }
        }

        Assert.True(wrong.Count == 0, string.Join("; ", wrong));
    }

    private static (Face Face, double Area) Strip(int seed, int spans, int arcSpans)
    {
        const double Left = 0.01, Wide = 0.98, Top = 0.8, Length = 5;
        var random = new Random(seed);
        double[] knots = Uneven(random, spans);
        double[] w = [.. knots.Select(_ => 0.6 + random.NextDouble())];
        double[] v = [.. Enumerable.Range(0, arcSpans + 1).Select(_ => 0.2 + 0.1 * random.NextDouble())];
        var poles = new NCollection_Array2<Point3D>(1, spans + 1, 1, 2);
        var weights = new NCollection_Array2<double>(1, spans + 1, 1, 2);
        for (int i = 0; i <= spans; i++)
        {
            for (int j = 0; j < 2; j++)
            {
                poles[i + 1, j + 1] = new Point3D(Length * knots[i], j, 0);
                weights[i + 1, j + 1] = w[i];
            }
        }

        var surface = new BSplineSurface(poles, weights, NCollection_Array1<double>.From(knots), NCollection_Array1<double>.From([0, 1]),
                                         NCollection_Array1<int>.From([.. knots.Select((_, i) => i == 0 || i == spans ? 2 : 1)]),
                                         NCollection_Array1<int>.From([2, 2]), 1, 1);
        double[] at = Uneven(random, arcSpans);
        var bottom = new BSplineCurve2D([.. at.Select((t, i) => new Point2D(Left + Wide * t, v[i]))], at, [.. at.Select((_, i) => i == 0 || i == arcSpans ? 2 : 1)], 1);

        // The height at each u by the speed along x, each piece between breaks by five points of Gauss, in quarters
        double[] nodes = [0, 0.5384693101056831, 0.9061798459386640], shares = [0.5688888888888889, 0.4786286704993665, 0.2369268850561891];
        double[] breaks = [.. knots.Where(k => k > Left && k < Left + Wide).Concat(at.Select(t => Left + Wide * t)).Order()];
        double area = 0;
        for (int i = 0; i + 1 < breaks.Length; i++)
        {
            double middle = 0.5 * (breaks[i] + breaks[i + 1]);
            int k = Array.FindLastIndex(knots, x => x < middle), m = Array.FindLastIndex(at, t => t < (middle - Left) / Wide);
            double wide = knots[k + 1] - knots[k], quarter = 0.25 * (breaks[i + 1] - breaks[i]);
            for (int q = 0; q < 4; q++)
            {
                for (int g = -2; g <= 2; g++)
                {
                    double u = breaks[i] + quarter * (q + 0.5 + 0.5 * Math.Sign(g) * nodes[Math.Abs(g)]);
                    double z = (u - knots[k]) / wide, over = w[k] * (1 - z) + w[k + 1] * z, y = ((u - Left) / Wide - at[m]) / (at[m + 1] - at[m]);
                    area += 0.5 * quarter * shares[Math.Abs(g)] * Length * w[k] * w[k + 1] / (over * over) * (Top - v[m] - (v[m + 1] - v[m]) * y);
                }
            }
        }

        (Point2D a, Point2D b) = (bottom.Value(0), bottom.Value(1));
        (Point2D c, Point2D d) = (new(b.X, Top), new(a.X, Top));
        return (AcrossMeasureTests.Of(surface, bottom, Line(b, c), Line(c, d), Line(d, a)), area);

        static Curve2D Line(Point2D from, Point2D to) =>
            new TrimmedCurve2D(new LineCurve2D(from, new Direction2D(to.X - from.X, to.Y - from.Y)), 0, from.DistanceTo(to));
    }

    private static double[] Uneven(Random random, int spans)
    {
        double[] knots = new double[spans + 1];
        for (int i = 1; i <= spans; i++)
        {
            knots[i] = knots[i - 1] + 0.05 + random.NextDouble();
        }

        return [.. knots.Select(k => k / knots[spans])];
    }
}
