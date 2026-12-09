// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary>
/// A piece of a periodic curve or surface too short for the kernel to resolve (decision 2859). OCCT's edge and face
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
        return range.Maximum - range.Minimum;
    }

    private static void AssertTooShort<T>(Result<T> result, string what)
    {
        Assert.False(result.IsSuccess, $"{what}: a piece below the kernel's resolution was built");
        Assert.Equal(ConstructionDiagnostics.PieceTooShort, result.Error!.Code);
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
                    AssertTooShort(Edge.Arc(circle, Angle.FromRadians(start), Angle.FromRadians(start + span)), $"R {r}, span {span}, {where}");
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
                    var edge = Edge.Arc(circle, Angle.FromRadians(start), Angle.FromRadians(start + span));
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
                    var edge = Edge.Arc(circle, Angle.FromRadians(start), Angle.FromRadians(start + 2 * Math.PI - gap));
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
            var edge = Edge.Arc(circle, Angle.FromRadians(a), Angle.FromRadians(b));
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
            Assert.Equal(r * 2e-9, Kerf.Measurement.MeasureOperations.IntegrateArea(narrow.Value).Value, r * 2e-9 * 1e-6);
        }
    }
    // Round 2. A whole turn a little over, by rounding, is the whole circle: the span asked for is judged before it is
    // reduced into the period, where 2π + 1e-12 became 1e-12 and was refused (as were the kernel's own whole turns, 4
    // units in the last place over)
    [Fact]
    public void A_whole_turn_over_or_under_by_rounding_is_the_whole_circle_or_the_piece()
    {
        foreach (double r in new[] { 1e-3, 1, 1e6 })
        {
            var circle = new Circle3D(Frame3D.World, r);
            foreach (double a in new[] { 0, 0.3, -1, 2 * Math.PI })
                foreach (double d in new[] { 1e-15, 4e-15, 1e-14, 1e-13, 1e-12, 1e-11, 1e-10, 9e-10 })
                {
                    var over = Edge.Arc(circle, Angle.FromRadians(a), Angle.FromRadians(a + 2 * Math.PI + d));
                    Assert.True(over.IsSuccess, $"R {r}, a {a}, a whole turn and {d}: {over.Error?.Message}");
                    double span = SpanOf(over.Value);
                    Assert.True(span >= 2 * Math.PI - 1e-14 && span <= 2 * Math.PI + 1e-9, $"R {r}, a {a}, a whole turn and {d}: spans {span}");
                    var under = Edge.Arc(circle, Angle.FromRadians(a), Angle.FromRadians(a + 2 * Math.PI - d));
                    Assert.True(under.IsSuccess, $"R {r}, a {a}, a whole turn less {d}: {under.Error?.Message}");
                    // The piece asked for, within rounding (a + 2π − 1e-15 may round to a + 2π)
                    double left = SpanOf(under.Value);
                    Assert.True(left <= 2 * Math.PI + 1e-14 && left >= 2 * Math.PI - d - 1e-14, $"R {r}, a {a}, a whole turn less {d}: spans {left}");
                }
        }
        var cylinder = new CylindricalSurface(CoordinateSystem.World, 1);
        foreach (var (a, b) in new[] { (0.0, 2 * Math.PI + 1e-12), (0.3, 0.3 + 2 * Math.PI + 1e-13) })
        {
            var face = Face.FromSurface(cylinder, (new Interval(a, b), new Interval(0, 1)));
            Assert.True(face.IsSuccess, face.Error?.Message);
            Assert.Equal(2 * Math.PI, Kerf.Measurement.MeasureOperations.IntegrateArea(face.Value).Value, 1e-6);
        }
    }

    // A trimmed curve brings its parameters into the period, which kept the noise of a whole turn at 100000.1 but lost
    // its size; it keeps the span asked for now, so the edge of it is the whole circle
    [Fact]
    public void A_trimmed_whole_turn_from_large_angles_is_the_whole_circle()
    {
        var circle = new CircleCurve3D(new Circle3D(Frame3D.World, 2));
        foreach (double a in new[] { 0.1, 1000.1, 1e5 + 0.1, 1e6 + 0.1 })
        {
            var edge = Edge.FromCurve(new TrimmedCurve3D(circle, a, a + 2 * Math.PI));
            Assert.True(edge.IsSuccess, $"from {a}: {edge.Error?.Message}");
            Assert.Equal(4 * Math.PI, Kerf.Measurement.MeasureOperations.IntegrateLength(edge.Value).Value, 1e-6);
            Assert.True(Edge.FromCurve(circle, new Interval(a, a + 2 * Math.PI)).IsSuccess, $"from {a}");
        }
    }

    // At large parameters a short piece is a few units in the last place: judged against nothing at the period's scale,
    // not the parameters', it is refused, where it was the whole circle. Through a trimmed curve, which keeps the span
    [Fact]
    public void A_short_piece_at_large_parameters_is_refused()
    {
        var circle = new Circle3D(Frame3D.World, 1);
        foreach (var (k, s) in new[] { (1e5, 3e-10), (1e5, 5e-10), (1e6, 5e-10), (1e6, 1e-9) })
        {
            double a = k * 2 * Math.PI, b = a + s;
            Assert.True(b > a && b - a < 1e-9, $"k {k}, s {s}: {b - a}");
            AssertTooShort(Edge.Arc(circle, Angle.FromRadians(a), Angle.FromRadians(b)), $"k {k}, s {s}");
            AssertTooShort(Edge.FromCurve(new TrimmedCurve3D(new CircleCurve3D(circle), a, b)), $"k {k}, s {s}, trimmed");
        }
        // Bringing a trim one unit in the last place short of 42 turns into the period took its 5.7e-14 below the
        // trimmed curve's own precision and widened it to a whole turn: the trimmed curve keeps the span asked for, and
        // the edge of it is refused
        double turns = 42 * 2 * Math.PI, before = Math.BitDecrement(turns);
        var sliver = new TrimmedCurve3D(new CircleCurve3D(circle), before, turns);
        Assert.Equal(turns - before, sliver.LastParameter - sliver.FirstParameter, 1e-20);
        AssertTooShort(Edge.FromCurve(sliver), "one unit in the last place short of 42 turns, trimmed");
        // Longer than the limit, the piece; the same parameter twice, the whole circle, as ever
        double far = 1e6 * 2 * Math.PI;
        Assert.InRange(SpanOf(Edge.Arc(circle, Angle.FromRadians(far), Angle.FromRadians(far + 5e-9)).Value), 4e-9, 6e-9);
        Assert.Equal(2 * Math.PI, SpanOf(Edge.Arc(circle, Angle.FromRadians(far), Angle.FromRadians(far)).Value), 1e-9);
    }
    // Round 3: with a period far from 2π the band of nothing was the period's, 2 units in its last place, wider than the
    // limit above about 4.2e6: on a periodic spline of period 1e7, spans of 5e-10 and 9e-10 at 0 were the whole curve.
    // Now the same parameter twice means equal parameters: a span the parameters can hold, under the limit, is refused;
    // one they round to nothing (the ends the same double) is the whole curve, as nothing can tell it apart
    [Fact]
    public void Short_pieces_of_curves_with_large_periods_are_refused()
    {
        Point3D[] poles = [new(2, 0, 0), new(1, 2, 0), new(-1, 2, 0), new(-2, 0, 0), new(-1, -2, 0), new(1, -2, 0)];
        foreach (double period in new[] { 1e7, 1e8 })
        {
            double[] knots = [.. Enumerable.Range(0, 7).Select(k => k * period / 6)];
            var spline = new BSplineCurve3D(poles, knots, [1, 1, 1, 1, 1, 1, 1], 3, periodic: true);
            Assert.Equal(period, spline.LastParameter - spline.FirstParameter, period * 1e-15);
            foreach (double at in new[] { 0, 0.5 * period, 0.9 * period })
                foreach (double s in new[] { 5e-10, 9e-10, 2e-9 })
                {
                    double b = at + s, held = b - at;
                    var edge = Edge.FromCurve(spline, new Interval(at, b));
                    string what = FormattableString.Invariant($"period {period}, at {at}, span {s} (held as {held})");
                    if (held == 0)
                        Assert.Equal(period, SpanOf(edge.Value), period * 1e-15);   // the same parameter twice
                    else if (held < Tolerances.Parametric)
                        AssertTooShort(edge, what);
                    else
                        Assert.Equal(held, SpanOf(edge.Value), 1e-15 * period);
                }
            // The reviewer's repros, at 0 where the parameters hold them
            AssertTooShort(Edge.FromCurve(spline, new Interval(0, 5e-10)), $"period {period}, 5e-10 at 0");
            AssertTooShort(Edge.FromCurve(spline, new Interval(0, 9e-10)), $"period {period}, 9e-10 at 0");
        }
    }
}
