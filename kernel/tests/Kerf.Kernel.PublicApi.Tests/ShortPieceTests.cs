// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary>
/// A piece of a periodic curve or surface too short for the kernel to resolve (decision 12001). OCCT's edge and face
/// builders took a range shorter than <see cref="Tolerances.Parametric"/> (1e-9) for the whole period, so 5e-10 of a
/// circle came back as the whole circle; the kernel refuses it with <c>construction.piece-too-short</c>, and a piece just
/// longer, or one just short of the whole turn, is the piece asked for.
/// </summary>
public class ShortPieceTests
{
    private static readonly double[] Radii = [1, 1e3, 1e5];

    // Spans below the limit, from well above rounding to just under it, and spans just above it to 1e-8
    private static readonly double[] TooShort = [1e-12, 1e-11, 3e-11, 1e-10, 5e-10, 9e-10];
    private static readonly double[] Resolved = [1.01e-9, 1.5e-9, 2e-9, 5e-9, 1e-8];

    // Where a piece starts: at the seam (0), ending at it (2π − span), straddling it (−span/2) and away from it
    private static IEnumerable<(string Where, double Start)> Starts(double span) =>
        [("at the seam", 0), ("ending at the seam", 2 * Math.PI - span), ("across the seam", -span / 2), ("away from the seam", 1.3)];

    private static double SpanOf(Edge edge)
    {
        Assert.True(edge.TryGetCurve(out _, out var range));
        return range.Max - range.Min;
    }

    private static void AssertTooShort<T>(Result<T> result, string what)
    {
        Assert.False(result.IsSuccess, $"{what}: a piece below the kernel's resolution was built");
        Assert.Equal(ShapeFactory.PieceTooShort, result.Error!.Code);
    }

    [Fact]
    public void A_piece_of_a_circle_too_short_to_resolve_is_refused_not_made_whole()
    {
        foreach (double r in Radii)
        {
            var circle = new Circle3D(Frame3D.World, r);
            foreach (double span in TooShort)
                foreach (var (where, start) in Starts(span))
                {
                    AssertTooShort(Edge.Arc(circle, start, start + span), $"R {r}, span {span}, {where}");
                    AssertTooShort(Edge.FromCurve(new CircleCurve3D(circle), new Interval(start, start + span)), $"R {r}, span {span}, {where}, from the curve");
                }
        }
    }

    [Fact]
    public void A_piece_of_a_circle_just_long_enough_is_the_piece()
    {
        foreach (double r in Radii)
        {
            var circle = new Circle3D(Frame3D.World, r);
            foreach (double span in Resolved)
                foreach (var (where, start) in Starts(span))
                {
                    var edge = Edge.Arc(circle, start, start + span);
                    Assert.True(edge.IsSuccess, $"R {r}, span {span}, {where}: {edge.Error?.Message}");
                    Assert.Equal(span, SpanOf(edge.Value), 1e-14);
                }
        }
    }

    // The other way: a piece within 1e-9 of the whole turn is that piece, neither the whole circle nor nothing
    [Fact]
    public void A_piece_just_short_of_a_whole_circle_is_that_piece()
    {
        foreach (double r in Radii)
        {
            var circle = new Circle3D(Frame3D.World, r);
            foreach (double gap in TooShort.Concat(Resolved))
                foreach (var (where, start) in Starts(gap))
                {
                    var edge = Edge.Arc(circle, start, start + 2 * Math.PI - gap);
                    Assert.True(edge.IsSuccess, $"R {r}, gap {gap}, {where}: {edge.Error?.Message}");
                    Assert.Equal(2 * Math.PI - gap, SpanOf(edge.Value), 1e-14);
                }
        }
    }

    // Kept from OCCT: a range that is empty, or a whole turn, within rounding, is the whole circle
    [Fact]
    public void An_empty_range_or_a_whole_turn_is_still_the_whole_circle()
    {
        var circle = new Circle3D(Frame3D.World, 2);
        foreach (var (a, b) in new[] { (0.0, 2 * Math.PI), (1.0, 1.0), (0.3, 0.3 + 2 * Math.PI), (-1.0, -1.0 + 2 * Math.PI) })
        {
            var edge = Edge.Arc(circle, a, b);
            Assert.True(edge.IsSuccess);
            Assert.Equal(2 * Math.PI, SpanOf(edge.Value), 1e-14);
            Assert.Single(edge.Value.AllVertices());
        }
    }

    [Fact]
    public void Other_periodic_curves_refuse_a_piece_too_short()
    {
        var ellipse = new EllipseCurve3D(Frame3D.World, 3, 1);
        // A closed cubic B-spline through six poles, periodic over [0, 6]
        Point3D[] poles = [new(2, 0, 0), new(1, 2, 0), new(-1, 2, 0), new(-2, 0, 0), new(-1, -2, 0), new(1, -2, 0)];
        var spline = new BSplineCurve3D(poles, [0, 1, 2, 3, 4, 5, 6], [1, 1, 1, 1, 1, 1, 1], 3, periodic: true);
        Assert.True(spline.IsPeriodic);
        foreach (Curve3D curve in new Curve3D[] { ellipse, spline })
        {
            double period = curve.LastParameter - curve.FirstParameter;
            foreach (double span in TooShort)
            {
                AssertTooShort(Edge.FromCurve(curve, new Interval(0, span)), $"{curve.GetType().Name}, span {span}");
                AssertTooShort(Edge.FromCurve(curve, new Interval(period - span, period)), $"{curve.GetType().Name}, span {span} ending at the seam");
            }
            foreach (double span in Resolved)
                Assert.Equal(span, SpanOf(Edge.FromCurve(curve, new Interval(0, span)).Value), 1e-14);
            Assert.Equal(period - 5e-10, SpanOf(Edge.FromCurve(curve, new Interval(0, period - 5e-10)).Value), 1e-14);
        }
    }

    // The same rule for an edge made from a curve on a surface, in the surface's parameters
    [Fact]
    public void A_piece_of_a_curve_on_a_surface_too_short_is_refused()
    {
        var plane = new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.World)));
        var circle = new CircleCurve2D(Frame2D.World, 1e3);
        AssertTooShort(Edge.FromCurve(circle, plane, new Interval(0, 5e-10)), "a circle on a plane");
        AssertTooShort(Edge.FromCurve(circle, plane, new Interval(2 * Math.PI - 5e-10, 2 * Math.PI)), "a circle on a plane, at the seam");
        Assert.True(Edge.FromCurve(circle, plane, new Interval(0, 2e-9)).IsSuccess);
    }

    // A face on a cylinder between angles too close to resolve was the whole turn of the cylinder
    [Fact]
    public void A_face_too_narrow_round_a_periodic_surface_is_refused()
    {
        foreach (double r in Radii)
        {
            var cylinder = new CylindricalSurface(CoordinateSystem.World, r);
            foreach (double span in TooShort)
                foreach (var (where, start) in Starts(span))
                    AssertTooShort(Face.FromSurface(cylinder, (new Interval(start, start + span), new Interval(0, 1))), $"R {r}, span {span}, {where}");
            var narrow = Face.FromSurface(cylinder, (new Interval(0, 2e-9), new Interval(0, 1)));
            Assert.True(narrow.IsSuccess, narrow.Error?.Message);
            // The narrow strip, r × 2e-9 by 1, not the whole cylinder
            Assert.Equal(r * 2e-9, Kerf.Measurement.MeasureOperations.IntegrateArea(narrow.Value), r * 2e-9 * 1e-6);
        }
    }
}
