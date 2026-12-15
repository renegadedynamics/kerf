// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Geometry.Conversion;
using Kerf.Geometry;

namespace Kerf.Kernel.ModelingData.Tests;

/// <summary>
/// Decision 90382: a segment of a B-spline, and its Bézier arcs, on knots crowded closer than the segment's tolerance
/// (1e-9). Inserting the start merged it with the last knot within 1e-9 rather than the one it stands on, and the start
/// was taken past every knot within 1e-9: the segment lost its first span and was off the curve there. Checked against
/// de Boor's algorithm on the poles and knots as given, independent of the kernel's evaluation.
/// </summary>
public class BezierCrowdedKnotsTests
{
    // Fifty knots 1e-11 apart from 0 (all within 1e-9 of it, none within Epsilon(1.0) of another), then even to 1
    private static (BSplineCurve3D Curve, Point3D[] Poles, double[] Flat, int Degree) Crowded(int degree, int count)
    {
        int spans = count - degree;
        var knots = Enumerable.Range(0, spans + 1)
            .Select(i => i <= 50 ? i * 1e-11 : 50e-11 + (1 - 50e-11) * (i - 50) / (spans - 50)).ToArray();
        knots[^1] = 1;
        var mults = Enumerable.Range(0, spans + 1).Select(i => i == 0 || i == spans ? degree + 1 : 1).ToArray();
        var poles = Enumerable.Range(0, count).Select(i => new Point3D(0.25 * i, 0, 0.5 * Math.Sin(0.3 * i))).ToArray();
        var flat = knots.SelectMany((k, i) => Enumerable.Repeat(k, mults[i])).ToArray();
        return (new BSplineCurve3D(poles, knots, mults, degree), poles, flat, degree);
    }

    private static Point3D DeBoor(Point3D[] poles, double[] flat, int p, double u)
    {
        int s = p;
        while (s < poles.Length - 1 && !(u < flat[s + 1]))
            s++;
        var d = new Point3D[p + 1];
        for (int j = 0; j <= p; j++)
            d[j] = poles[j + s - p];
        for (int r = 1; r <= p; r++)
            for (int j = p; j >= r; j--)
            {
                double den = flat[j + 1 + s - r] - flat[j + s - p], a = den == 0 ? 0 : (u - flat[j + s - p]) / den;
                d[j] = new Point3D((1 - a) * d[j - 1].X + a * d[j].X, (1 - a) * d[j - 1].Y + a * d[j].Y, (1 - a) * d[j - 1].Z + a * d[j].Z);
            }
        return d[p];
    }

    [Theory]
    [InlineData(3, 100)]
    [InlineData(5, 120)]
    [InlineData(9, 150)]
    public void A_segment_of_crowded_knots_keeps_every_span_on_the_curve(int degree, int count)
    {
        var (curve, poles, flat, p) = Crowded(degree, count);
        var segment = (BSplineCurve3D)curve.Copy();
        segment.Segment(0, 1);
        Assert.Equal(curve.KnotCount, segment.KnotCount);
        for (int i = 1; i < curve.KnotCount; i++)
            for (int q = 0; q < 4; q++)
            {
                double u = curve.Knot(i) + (curve.Knot(i + 1) - curve.Knot(i)) * q / 4;
                Assert.True(segment.Evaluate(u).DistanceTo(DeBoor(poles, flat, p, u)) < 1e-9, $"span {i} at {q / 4.0}");
            }
    }

    [Theory]
    [InlineData(3, 100)]
    [InlineData(5, 120)]
    [InlineData(9, 150)]
    public void Every_arc_of_crowded_knots_is_on_the_curve(int degree, int count)
    {
        var (curve, poles, flat, p) = Crowded(degree, count);
        var converter = new BSplineCurveToBezierCurve(curve, curve.FirstParameter, curve.LastParameter, 1e-9);
        Assert.Equal(curve.KnotCount - 1, converter.ArcCount);
        var knots = new Kerf.Engine.NCollection_Array1<double>(1, converter.ArcCount + 1);
        converter.Knots(knots);
        for (int i = 1; i <= converter.ArcCount; i++)
        {
            Assert.Equal(curve.Knot(i), knots[i]);
            var arc = converter.Arc(i);
            for (int q = 0; q <= 4; q++)
                Assert.True(arc.Evaluate(q / 4.0).DistanceTo(DeBoor(poles, flat, p, knots[i] + (knots[i + 1] - knots[i]) * q / 4)) < 1e-9,
                    $"arc {i} at {q / 4.0}");
        }
    }

    [Fact]
    public void An_arc_from_inside_crowded_knots_is_not_moved_past_a_knot()
    {
        // From 1.5e-11, within 5e-10 of the knots 2e-11 to 5e-10: OCCT moved the start onto the last of them, 5e-10, and the
        // arcs left out 48 spans; the start is moved only onto the next knot past it, and here, with a knot past that within
        // the tolerance too, it stays
        var (curve, poles, flat, p) = Crowded(3, 100);
        var converter = new BSplineCurveToBezierCurve(curve, 1.5e-11, 1, 1e-9);
        var knots = new Kerf.Engine.NCollection_Array1<double>(1, converter.ArcCount + 1);
        converter.Knots(knots);
        Assert.Equal(1.5e-11, knots[1]);
        Assert.Equal(curve.KnotCount - 2, converter.ArcCount);
        Assert.True(converter.Arc(1).Evaluate(0).DistanceTo(DeBoor(poles, flat, p, 1.5e-11)) < 1e-9);
    }
}
