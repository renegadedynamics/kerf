// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Geometry;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary>
/// <c>ToBSpline</c>'s approximation is checked densely, made piece by piece where the whole misses the tolerance, and
/// fails with <c>geometry.conversion-inexact</c> where even that does (the K3d spike's finding: the bumped circle's
/// offset came back 0.2 mm off when asked for 1e-7, saying nothing).
/// </summary>
public class CheckedApproximationTests
{
    // A closed cubic B-spline through n points round a circle of radius r, one pushed out by `bump`: one curve of n − 1
    // spans, smooth all round, as Swarf's spline loop is drawn (the K3d spike's bumped circle)
    private static BSplineCurve3D BumpedCircle(double r, int n, double bump)
    {
        var points = new List<Point3D>();
        for (int k = 0; k < n; k++)
        {
            var a = 2 * Math.PI * (k + 0.5) / n;
            var rr = r + (k == 0 ? bump : 0);
            points.Add(new Point3D(rr * Math.Cos(a), rr * Math.Sin(a), 0));
        }
        var (first, last) = (points[0], points[^1]);
        var middle = new Point3D((first.X + last.X) / 2, (first.Y + last.Y) / 2, 0);
        var poles = new List<Point3D> { middle };
        poles.AddRange(points);
        poles.Add(middle);
        var spans = poles.Count - 3;
        var knots = Enumerable.Range(0, spans + 1).Select(i => (double)i).ToArray();
        var mults = knots.Select((_, i) => i == 0 || i == spans ? 4 : 1).ToArray();
        return new BSplineCurve3D([.. poles], knots, mults, 3);
    }

    // The largest distance between the curve and its approximation at the same parameter, at 20000 points
    private static double Densely(Curve3D curve, Curve3D fit)
    {
        var (a, b) = (curve.Range.Minimum, curve.Range.Maximum);
        double largest = 0;
        for (int k = 0; k <= 20000; k++)
        {
            var u = a + (b - a) * k / 20000;
            largest = Math.Max(largest, curve.Evaluate(u).DistanceTo(fit.Evaluate(u)));
        }
        return largest;
    }

    private static readonly ConversionOptions Fine = new()
    {
        Tolerance = 1e-7, Continuity = Continuity.C2, MaxSegments = 100, MaxDegree = 9, ForceApproximation = true,
    };

    [Theory]
    [InlineData(32, 6, 0.7)]
    [InlineData(64, 4, 0.35)]
    public void A_long_offset_curve_is_approximated_within_its_tolerance_piece_by_piece(int points, double bump, double offset)
    {
        // The bumped circles of radius 50, offset as their tapers' far ends are: approximated whole, OCCT's approximation
        // ran out of segments and came back 0.2 mm and 4.7 mm off. Now within 1e-7 by a dense check of its own, keeping the
        // curve's parameter, and at least C1 where the offset itself is
        var circle = BumpedCircle(50, points, bump);
        var curve = new OffsetCurve3D(circle, offset, Direction3D.UnitZ);
        var fit = curve.ToBSpline(Fine).Value;
        Assert.Equal(curve.Range.Minimum, fit.Range.Minimum);
        Assert.Equal(curve.Range.Maximum, fit.Range.Maximum);
        Assert.True(Densely(curve, fit) <= 1e-7, $"{Densely(curve, fit)} off");
    }

    [Fact]
    public void An_approximation_that_cant_reach_its_tolerance_fails_with_a_code()
    {
        // A tolerance no approximation of degree 2 in one segment per piece can reach
        var curve = new OffsetCurve3D(BumpedCircle(50, 32, 6), 0.7, Direction3D.UnitZ);
        var result = curve.ToBSpline(Fine with { Tolerance = 1e-13, MaxSegments = 1, MaxDegree = 2 });
        Assert.False(result.IsSuccess);
        Assert.Equal(GeometryDiagnostics.ConversionInexact, result.Error!.Code);
        Assert.True(result.Error.TryGetValue("tolerance", out var tolerance));
        Assert.Equal(1e-13, tolerance);
        Assert.True(result.Error.TryGetValue("largest", out var largest));
        Assert.True(largest > 1e-13);
        Assert.Contains("couldn't be approximated within 1E-13", result.Error.Message);
    }

    [Fact]
    public void A_curve_approximated_well_whole_is_as_before()
    {
        // An ellipse's offset is within the tolerance at once: one approximation, its parameter kept
        var ellipse = new EllipseCurve3D(new Ellipse3D(Frame3D.World, 8, 4));
        var curve = new TrimmedCurve3D(new OffsetCurve3D(ellipse, 0.5, Direction3D.UnitZ), 0, Math.PI);
        var fit = curve.ToBSpline(Fine).Value;
        Assert.True(Densely(curve, fit) <= 1e-7);
        Assert.True(fit.Knots.Count < 40);
    }

    // Decision 2797 (the review's B2): with the default options, which convert exactly where OCCT can, an offset curve went
    // to GeomConvert, which approximates an offset within a fixed 1e-4 and keeps it: the bumped circle's offset came back
    // 6.4e-5 off for 1e-7, silently. An offset curve is approximated within the tolerance asked, or the conversion fails
    [Theory]
    [InlineData(32, 6, 0.7)]
    [InlineData(64, 4, 0.35)]
    public void An_offset_curve_converted_with_the_default_options_is_within_the_tolerance_asked(int points, double bump, double offset)
    {
        var curve = new OffsetCurve3D(BumpedCircle(50, points, bump), offset, Direction3D.UnitZ);
        var result = curve.ToBSpline(new ConversionOptions { Tolerance = 1e-7 });
        if (result.TryGetValue(out var fit))
        {
            Assert.Empty(result.Diagnostics);
            Assert.True(Densely(curve, fit) <= 1e-7, $"{Densely(curve, fit)} off");
        }
        else
        {
            Assert.Equal(GeometryDiagnostics.ConversionInexact, result.Error!.Code);
        }
    }
}
