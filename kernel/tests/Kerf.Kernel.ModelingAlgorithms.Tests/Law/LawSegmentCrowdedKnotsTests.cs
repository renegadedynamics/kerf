// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Construction.Laws;
using Kerf.Engine.Foundation;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// Decision 90422: a B-spline law's <c>Segment</c> on knots closer than Epsilon(1.0) (k⁸ from 0 over 100 spans: five
/// gaps below 2.2e-16). Its eps merged the bound inserted at 0 with the last of them, and the segment lost their spans.
/// Checked against de Boor's algorithm on the poles and knots as given.
/// </summary>
public class LawSegmentCrowdedKnotsTests
{
    private static double DeBoor(double[] poles, double[] flat, int p, double u)
    {
        int s = p;
        while (s < poles.Length - 1 && !(u < flat[s + 1]))
            s++;
        var d = new double[p + 1];
        for (int j = 0; j <= p; j++)
            d[j] = poles[j + s - p];
        for (int r = 1; r <= p; r++)
            for (int j = p; j >= r; j--)
            {
                double den = flat[j + 1 + s - r] - flat[j + s - p], a = den == 0 ? 0 : (u - flat[j + s - p]) / den;
                d[j] = (1 - a) * d[j - 1] + a * d[j];
            }
        return d[p];
    }

    [Fact]
    public void SegmentKeepsEverySpanOfCrowdedKnots()
    {
        int degree = 3, spans = 100, n = spans + degree;
        var ku = Enumerable.Range(0, spans + 1).Select(i => Math.Pow((double)i / spans, 8)).ToArray();
        var mu = ku.Select((_, i) => i == 0 || i == spans ? degree + 1 : 1).ToArray();
        var pv = Enumerable.Range(0, n).Select(i => Math.Sin(0.3 * i) + 0.01 * i).ToArray();
        var knots = new NCollection_Array1<double>(1, ku.Length);
        var mults = new NCollection_Array1<int>(1, ku.Length);
        var poles = new NCollection_Array1<double>(1, n);
        for (int i = 0; i < ku.Length; i++)
        {
            knots[i + 1] = ku[i];
            mults[i + 1] = mu[i];
        }
        for (int i = 0; i < n; i++)
            poles[i + 1] = pv[i];
        var flat = ku.SelectMany((k, i) => Enumerable.Repeat(k, mu[i])).ToArray();

        var law = new BSpline(poles, knots, mults, degree).Segmented(0, 1);
        Assert.Equal(ku.Length, law.Knots().Count);
        for (int i = 0; i < spans; i++)
            for (int k = 0; k < 4; k++)
            {
                double u = ku[i] + k / 4.0 * (ku[i + 1] - ku[i]);
                Assert.True(Math.Abs(law.Value(u) - DeBoor(pv, flat, degree, u)) < 1e-12, $"at {u}");
            }
    }
}
