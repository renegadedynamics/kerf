// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Geometry.Conversion;
using Kerf.Geometry;

namespace Kerf.Kernel.ModelingData.Tests;

/// <summary>
/// Decision 90302: raising a curve's own knots to the degree (IncreaseMultiplicity) inserts each at itself, with no
/// tolerance beyond an ulp. With OCCT's Epsilon(1.0) two knots a few ulps apart below 0.25 matched as one, one left below
/// the degree, and BSplineCurveToBezierCurve, which takes every knot as of the degree, read past the poles.
/// </summary>
public class BezierNearKnotsTests
{
    private static BSplineCurve3D Paired(int degree, int count, int ulps)
    {
        var spans = count - degree;
        var knots = Enumerable.Range(0, spans + 1).Select(i => (double)i / spans).ToArray();
        for (int i = 2; i < knots.Length - 1; i += 2)
        {
            var x = knots[i - 1];
            for (int q = 0; q < ulps; q++)
                x = Math.BitIncrement(x);
            knots[i] = x;
        }
        var mults = Enumerable.Range(0, spans + 1).Select(i => i == 0 || i == spans ? degree + 1 : 1).ToArray();
        var poles = Enumerable.Range(0, count).Select(i => new Point3D(0.25 * i, 0, 0.5 * Math.Sin(0.3 * i))).ToArray();
        return new BSplineCurve3D(poles, knots, mults, degree);
    }

    [Theory]
    [InlineData(25, 60, 5)]
    [InlineData(25, 300, 5)]
    [InlineData(9, 100, 2)]
    [InlineData(3, 100, 3)]
    public void Knots_a_few_ulps_apart_each_raised_to_the_degree_and_every_arc_on_the_curve(int degree, int count, int ulps)
    {
        var curve = Paired(degree, count, ulps);
        var converter = new BSplineCurveToBezierCurve(curve, curve.FirstParameter, curve.LastParameter, 1e-9);
        Assert.Equal(curve.KnotCount - 1, converter.ArcCount);
        var knots = new Kerf.Engine.NCollection_Array1<double>(1, converter.ArcCount + 1);
        converter.Knots(knots);
        for (int i = 1; i <= converter.ArcCount; i++)
        {
            var arc = converter.Arc(i);
            Assert.Equal(degree, arc.Degree);
            // the arc's ends are the curve at its knots, its middle the curve halfway (evaluated on the curve as given)
            for (int q = 0; q <= 2; q++)
                Assert.True(arc.Evaluate(q / 2.0).DistanceTo(curve.Evaluate(knots[i] + (knots[i + 1] - knots[i]) * q / 2)) < 1e-9,
                    $"arc {i} at {q / 2.0}");
        }
    }
    [Theory]
    [InlineData(3, 40, 3)]
    [InlineData(9, 60, 2)]
    public void A_surface_with_U_knots_a_few_ulps_apart_converts_to_patches_on_the_surface(int degree, int count, int ulps)
    {
        // Decision 90302 for surfaces (review 1's N3): IncreaseUMultiplicity and IncreaseVMultiplicity raise the surface's
        // own knots, by index, with no tolerance beyond an ulp, as the curve's do. The surface's U knots are the curve's
        // above, paired a few ulps apart below 0.25; V is a line, degree 1
        var curve = Paired(degree, count, ulps);
        var uKnots = Enumerable.Range(0, curve.KnotCount).Select(k => curve.Knots[k]).ToArray();
        var uMults = Enumerable.Range(0, curve.KnotCount).Select(k => curve.Multiplicities[k]).ToArray();
        var poles = curve.ControlPoints.SelectMany(p => new[] { p, p + new Vector3D(0, 1, 0) }).ToArray();
        var surface = new BSplineSurface(new Grid<Point3D>(poles, count, 2), uKnots, [0.0, 1.0], uMults, [2, 2], degree, 1);
        var converter = new BSplineSurfaceToBezierSurface(surface);
        Assert.Equal(curve.KnotCount - 1, converter.UPatchCount);
        var knots = new Kerf.Engine.NCollection_Array1<double>(1, converter.UPatchCount + 1);
        converter.UKnots(knots);
        for (int i = 1; i <= converter.UPatchCount; i++)
        {
            var patch = converter.Patch(i, 1);
            for (int q = 0; q <= 2; q++)
                for (int r = 0; r <= 1; r++)
                    Assert.True(patch.Value(q / 2.0, r).DistanceTo(surface.Value(knots[i] + (knots[i + 1] - knots[i]) * q / 2, r)) < 1e-9,
                        $"patch {i} at ({q / 2.0}, {r})");
        }
    }
}
