// BridgeCurve (decisions 92401 to 92406): a Bézier between two points on curves, G0 to G3 at each end, measured. Every
// expected figure here is worked out in the test from first principles: the input curves' closed forms (a line, a circle,
// the parabola y = x²) and the bridge's own Bézier poles through the Bernstein derivative formulas, never through the
// code under test's frames.
using System.Diagnostics;
using Kerf.Construction;
using Kerf.Geometry;
using Xunit.Abstractions;

namespace Kerf.Modeling.Tests.Objects;

using Kerf.Modeling;

public class BridgeCurveTests(ITestOutputHelper output)
{
    private static Point3D P(double x, double y, double z = 0) => new(x, y, z);
    private static Vector3D V(double x, double y, double z = 0) => new(x, y, z);

    /// <summary>A point, unit tangent, curvature vector and dk/ds, all in one direction of travel.</summary>
    private readonly record struct Frame(Point3D Point, Vector3D T, Vector3D K, Vector3D J)
    {
        // The other way along: the tangent and dk/ds turn, the curvature vector doesn't
        public Frame Reversed => new(Point, -1 * T, K, -1 * J);
    }

    // From a curve's derivatives r', r'', r''' by any parameter, expanded (not the code's cross-product form):
    // k = (v² r'' − (r'·r'') r')/v⁴, and dk/ds = (dk/dt)/v with dk/dt differentiated term by term
    private static Frame Of(Point3D p, Vector3D d1, Vector3D d2, Vector3D d3)
    {
        double v2 = d1.Dot(d1), v = Math.Sqrt(v2), a = d1.Dot(d2);
        var num = d2 * v2 - d1 * a;
        var k = num * (1 / (v2 * v2));
        var dnum = d2 * (2 * a) + d3 * v2 - d2 * a - d1 * (d2.Dot(d2) + d1.Dot(d3));
        var dk = dnum * (1 / (v2 * v2)) - num * (4 * a / (v2 * v2 * v2));
        return new Frame(p, d1 * (1 / v), k, dk * (1 / v));
    }

    // A circle about c of radius r in XY, at angle θ, going counterclockwise: k = (c − p)/r², dk/ds = −T/r²
    private static Frame Circle(Point3D c, double r, double degrees)
    {
        double t = degrees * Math.PI / 180;
        var p = c + V(r * Math.Cos(t), r * Math.Sin(t));
        var tangent = V(-Math.Sin(t), Math.Cos(t));
        return new Frame(p, tangent, (c - p) * (1 / (r * r)), tangent * (-1 / (r * r)));
    }

    // The parabola y = x² at x, going toward +x: r' = (1, 2x), r'' = (0, 2), r''' = 0
    private static Frame Parabola(double x) => Of(P(x, x * x), V(1, 2 * x), V(0, 2), V(0, 0));

    // A line's frame: no curvature
    private static Frame Straight(Point3D p, Vector3D direction) => new(p, direction * (1 / direction.Magnitude), V(0, 0), V(0, 0));

    // The bridge's poles, and its frames from them: B'(0) = nΔP0, B''(0) = n(n−1)Δ²P0, B'''(0) = n(n−1)(n−2)Δ³P0; at the
    // end the same of the poles reversed, which is the bridge walked back from its end
    private static IReadOnlyList<Point3D> Poles(BridgeCurve b)
    {
        var curve = b.Edge.AsCurve();
        if (curve.TryGetLine(out _))
            return [b.Edge.StartPoint(), b.Edge.EndPoint()];
        Assert.True(curve.TryGetBezier(out var bezier));
        return bezier.ControlPoints;
    }

    private static Frame FromPoles(IReadOnlyList<Point3D> q)
    {
        int n = q.Count - 1;
        var zero = V(0, 0);
        var d1 = (q[1] - q[0]) * n;
        var d2 = n >= 2 ? ((q[2] - q[1]) - (q[1] - q[0])) * (n * (n - 1)) : zero;
        var d3 = n >= 3 ? ((q[3] - q[2]) - (q[2] - q[1]) * 2 + (q[1] - q[0])) * (n * (n - 1) * (n - 2)) : zero;
        return Of(q[0], d1, d2, d3);
    }

    private static Frame BridgeStart(BridgeCurve b) => FromPoles(Poles(b));

    // Walked back from its end: the way out of the end's curve into the bridge
    private static Frame BridgeEndOut(BridgeCurve b) => FromPoles([.. Poles(b).Reverse()]);

    // The curve's frame (out of the curve into the bridge) and the bridge's agree to the level asked, to 1e-9
    private static void Joins(Frame curve, Frame bridge, GeometricContinuity level)
    {
        Assert.True((curve.Point - bridge.Point).Magnitude < 1e-9, $"gap {(curve.Point - bridge.Point).Magnitude}");
        if (level >= GeometricContinuity.G1)
            Assert.True((curve.T - bridge.T).Magnitude < 1e-9, $"tangent {curve.T} against {bridge.T}");
        double size = 1;
        if (level >= GeometricContinuity.G2)
            Assert.True((curve.K - bridge.K).Magnitude < 1e-9 * Math.Max(1 / size, curve.K.Magnitude), $"curvature {curve.K} against {bridge.K}");
        if (level >= GeometricContinuity.G3)
            Assert.True((curve.J - bridge.J).Magnitude < 1e-8 * Math.Max(1, curve.J.Magnitude), $"dk/ds {curve.J} against {bridge.J}");
    }

    private static void Measured(BridgeEndReport end, GeometricContinuity level)
    {
        Assert.Equal(level, end.Continuity);
        Assert.True(end.Gap <= 1e-9);
        if (level >= GeometricContinuity.G1)
            Assert.True(end.TangentAngle!.Value.Radians <= 1e-9);
        if (level >= GeometricContinuity.G2)
            Assert.True(end.CurvatureError <= 1e-9, $"curvature error {end.CurvatureError}");
        if (level >= GeometricContinuity.G3)
            Assert.True(end.CurvatureRateError <= 1e-8, $"rate error {end.CurvatureRateError}");
    }

    // The guide's curves: a quarter arc of radius 2 about the origin, and the quadratic Bézier from (-3, 3)
    private static Edge Arc => new CenterArc(P(0, 0), 2, Angle.FromDegrees(0), Angle.FromDegrees(90)).Edge;
    private static readonly Point3D[] Quad = [P(-3, 3), P(-4, 5), P(-2, 7)];
    private static Edge QuadEdge => new Bezier(Quad).Edge;
    // The quadratic's frame at t, toward increasing t: B' = 2((1−t)ΔP0 + tΔP1), B'' = 2Δ²P0
    private static Frame QuadAt(double t)
    {
        var (a, b) = (Quad[1] - Quad[0], Quad[2] - Quad[1]);
        var p = Quad[0] + a * (2 * t) + (b - a) * (t * t);
        return Of(p, (a * (1 - t) + b * t) * 2, (b - a) * 2, V(0, 0));
    }

    [Theory]
    [InlineData(GeometricContinuity.G0, 1)]
    [InlineData(GeometricContinuity.G1, 3)]
    [InlineData(GeometricContinuity.G2, 5)]
    [InlineData(GeometricContinuity.G3, 7)]
    public void Arc_to_spline_meets_each_level_at_both_ends(GeometricContinuity level, int degree)
    {
        var b = new BridgeCurve(new BridgeEnd(Arc, 1.0) { Continuity = level }, new BridgeEnd(QuadEdge, 0.0) { Continuity = level });
        Assert.Equal(degree, b.Report.Degree);
        Assert.Equal(degree + 1, Poles(b).Count);
        // Out of the arc's end at 90°, on along it; out of the quadratic's start, back along it
        Joins(Circle(P(0, 0), 2, 90), BridgeStart(b), level);
        Joins(QuadAt(0).Reversed, BridgeEndOut(b), level);
        Measured(b.Report.Start, level);
        Measured(b.Report.End, level);
        Assert.True(b.Report.Start.AtCurveEnd && b.Report.End.AtCurveEnd);
    }

    [Fact]
    public void Former_cusp_the_start_of_the_first_and_end_of_the_second_leave_outward()
    {
        // BlendCurve ran back along both curves here: its tangent at (2, 0) was the arc's own (0, 1), a 180° turn
        var b = new BridgeCurve(new BridgeEnd(Arc, 0.0), new BridgeEnd(QuadEdge, 1.0));
        var start = BridgeStart(b);
        Check.AlmostEqual(P(2, 0), start.Point, 12);
        Assert.True((start.T - V(0, -1)).Magnitude < 1e-12, $"{start.T}");
        Joins(Circle(P(0, 0), 2, 0).Reversed, start, GeometricContinuity.G2);
        // At the quadratic's end the bridge carries on along it, out of its end, and comes back to it
        var end = BridgeEndOut(b);
        Assert.True((end.T - V(1, 1) * (1 / Math.Sqrt(2))).Magnitude < 1e-12, $"{end.T}");
        Joins(QuadAt(1), end, GeometricContinuity.G2);
        Measured(b.Report.Start, GeometricContinuity.G2);
        Measured(b.Report.End, GeometricContinuity.G2);
    }

    [Theory]
    [InlineData(2, 0.5)]
    [InlineData(0.25, 4)]
    [InlineData(1, 1)]
    [InlineData(1.5, 1.5)]
    public void Former_weights_wrong_tension_keeps_G2_and_G3(double w0, double w1)
    {
        // BlendCurve's curvature at an end was off by the weight squared (0.5 for 0.125, 0.105 for 0.419 at (2, 0.5))
        foreach (var level in new[] { GeometricContinuity.G2, GeometricContinuity.G3 })
        {
            var b = new BridgeCurve(new BridgeEnd(Arc, 1.0) { Weight = w0, Continuity = level }, new BridgeEnd(QuadEdge, 0.0) { Weight = w1, Continuity = level });
            Joins(Circle(P(0, 0), 2, 90), BridgeStart(b), level);
            Joins(QuadAt(0).Reversed, BridgeEndOut(b), level);
            // The tension is geometric: the first pole is the weight times the chord over the degree from the end
            var q = Poles(b);
            double chord = (q[^1] - q[0]).Magnitude;
            int n = q.Count - 1;
            Assert.Equal(w0 * chord / n, (q[1] - q[0]).Magnitude, 12);
            Assert.Equal(w1 * chord / n, (q[^2] - q[^1]).Magnitude, 12);
        }
    }

    [Fact]
    public void The_tension_does_not_depend_on_the_parametrization()
    {
        // The same segment along x as a line, and as a quadratic Bézier running unevenly along it (x = 0.2t + 0.8t²)
        var line = new Line(P(0, 0), P(1, 0)).Edge;
        var uneven = new Bezier(P(0, 0), P(0.1, 0), P(1, 0)).Edge;
        var target = new CenterArc(P(3, 2), 1, Angle.FromDegrees(180), Angle.FromDegrees(90)).Edge;
        foreach (var level in new[] { GeometricContinuity.G1, GeometricContinuity.G2, GeometricContinuity.G3 })
        {
            var a = Poles(new BridgeCurve(new BridgeEnd(line, 1.0) { Continuity = level }, new BridgeEnd(target, 0.0) { Continuity = level }));
            var b = Poles(new BridgeCurve(new BridgeEnd(uneven, 1.0) { Continuity = level }, new BridgeEnd(target, 0.0) { Continuity = level }));
            for (int i = 0; i < a.Count; i++)
                Check.AlmostEqual(a[i], b[i], 10);
        }
    }

    [Fact]
    public void Lines_in_line_give_a_straight_bridge()
    {
        var b = new BridgeCurve(new BridgeEnd(new Line(P(0, 0), P(1, 0)).Edge, 1.0) { Continuity = GeometricContinuity.G3 },
                                new BridgeEnd(new Line(P(4, 0), P(6, 0)).Edge, 0.0) { Continuity = GeometricContinuity.G3 });
        Assert.All(Poles(b), q => Assert.Equal(0, q.Y, 15));
        // 0, raised by its rounding allowance (decision 98701)
        Assert.InRange(b.Report.MaxCurvature.Value, 0, 1e-11);
        // Measured on its one span, every peak refined (decision 98702), even where it reads 0
        Assert.Equal(FigureBasis.Measured, b.Report.MaxCurvature.Basis);
        Assert.Equal(0, b.Report.Inflections);
        Joins(Straight(P(1, 0), V(1, 0)), BridgeStart(b), GeometricContinuity.G3);
        Joins(Straight(P(4, 0), V(-1, 0)), BridgeEndOut(b), GeometricContinuity.G3);
    }

    [Fact]
    public void A_bridge_asked_G0_at_both_ends_is_a_line_its_curvature_an_exact_zero()
    {
        // Degree 1: no curvature to sample, so the figure is exact (decision 97601)
        var b = new BridgeCurve(new BridgeEnd(new Line(P(0, 0), P(1, 0)).Edge, 1.0) { Continuity = GeometricContinuity.G0 },
                                new BridgeEnd(new Line(P(4, 1), P(6, 1)).Edge, 0.0) { Continuity = GeometricContinuity.G0 });
        Assert.Equal(1, b.Report.Degree);
        Assert.Equal(new Figure(0, FigureBasis.Exact), b.Report.MaxCurvature);
    }

    [Fact]
    public void Lines_offset_give_one_inflection_and_G2_flat_ends()
    {
        var b = new BridgeCurve(new BridgeEnd(new Line(P(0, 0), P(1, 0)).Edge, 1.0), new BridgeEnd(new Line(P(4, 1), P(6, 1)).Edge, 0.0));
        Joins(Straight(P(1, 0), V(1, 0)), BridgeStart(b), GeometricContinuity.G2);
        Joins(Straight(P(4, 1), V(-1, 0)), BridgeEndOut(b), GeometricContinuity.G2);
        Assert.Equal(1, b.Report.Inflections);
        Assert.True(b.Report.MaxCurvature.Value > 0);
        Assert.Equal(FigureBasis.Measured, b.Report.MaxCurvature.Basis);
    }

    [Theory]
    [InlineData(GeometricContinuity.G3, GeometricContinuity.G1, 5)]
    [InlineData(GeometricContinuity.G0, GeometricContinuity.G2, 3)]
    [InlineData(GeometricContinuity.G2, GeometricContinuity.G3, 6)]
    [InlineData(GeometricContinuity.G1, GeometricContinuity.G0, 2)]
    public void Mixed_levels_take_the_degree_they_need(GeometricContinuity at0, GeometricContinuity at1, int degree)
    {
        var circle = new CenterArc(P(5, 0), 1.5, Angle.FromDegrees(0), Angle.FromDegrees(360)).Edge;
        var b = new BridgeCurve(new BridgeEnd(Arc, 1.0) { Continuity = at0 }, new BridgeEnd(circle, P(5, 1.5)) { Continuity = at1 });
        Assert.Equal(degree, b.Report.Degree);
        Joins(Circle(P(0, 0), 2, 90), BridgeStart(b), at0);
        // Inside a closed curve the bridge arrives along it, counterclockwise: out of it backward
        Joins(Circle(P(5, 0), 1.5, 90).Reversed, BridgeEndOut(b), at1);
        Measured(b.Report.Start, at0);
        Measured(b.Report.End, at1);
        Assert.False(b.Report.End.AtCurveEnd);
    }

    [Fact]
    public void Inside_a_curve_the_bridge_leaves_along_it_and_flips()
    {
        // A circle (closed, so no end) and a line's middle; ends anywhere, as fractions or points
        var circle = new CenterArc(P(0, 0), 2, Angle.FromDegrees(0), Angle.FromDegrees(360)).Edge;
        var line = new Line(P(6, -3), P(6, 3)).Edge;
        foreach (bool flip0 in new[] { false, true })
            foreach (bool flip1 in new[] { false, true })
            {
                var b = new BridgeCurve(new BridgeEnd(circle, 0.0) { Flip = flip0, Continuity = GeometricContinuity.G3 },
                                        new BridgeEnd(line, 0.5) { Flip = flip1, Continuity = GeometricContinuity.G3 });
                var c = Circle(P(0, 0), 2, 0);
                Joins(flip0 ? c.Reversed : c, BridgeStart(b), GeometricContinuity.G3);
                var l = Straight(P(6, 0), V(0, 1));
                // Arriving along the line (+y) means leaving it backward, unless flipped
                Joins(flip1 ? l : l.Reversed, BridgeEndOut(b), GeometricContinuity.G3);
                Measured(b.Report.Start, GeometricContinuity.G3);
                Measured(b.Report.End, GeometricContinuity.G3);
            }
    }

    [Fact]
    public void A_parabola_inside_as_a_Bezier_and_as_a_BSpline()
    {
        // y = x² from x = -1 to 1: the quadratic Bézier (-1, 1), (0, -1), (1, 1), and the same as a B-spline
        Point3D[] poles = [P(-1, 1), P(0, -1), P(1, 1)];
        var target = new Line(P(2, 3), P(4, 3)).Edge;
        foreach (var curve in new[] { new Bezier(poles).Edge, new BSpline(poles, [0, 0, 0, 1, 1, 1], 2).Edge })
            foreach (double x in new[] { -0.5, 0.25, 0.6 })
            {
                var b = new BridgeCurve(new BridgeEnd(curve, P(x, x * x)) { Continuity = GeometricContinuity.G3 },
                                        new BridgeEnd(target, 0.0) { Continuity = GeometricContinuity.G3 });
                Joins(Parabola(x), BridgeStart(b), GeometricContinuity.G3);
                Joins(Straight(P(2, 3), V(-1, 0)), BridgeEndOut(b), GeometricContinuity.G3);
            }
    }

    [Fact]
    public void A_rational_quarter_circle_inside()
    {
        // The quarter circle of radius 3 as a rational quadratic Bézier, weights 1, √2/2, 1, at 30°
        double r = 3, h = Math.Sqrt(0.5);
        var quarter = new Bezier([P(r, 0), P(r, r), P(0, r)], [1, h, 1]).Edge;
        var at = Circle(P(0, 0), r, 30);
        var target = new CenterArc(P(8, 0), 1, Angle.FromDegrees(-90), Angle.FromDegrees(180)).Edge;
        foreach (var level in new[] { GeometricContinuity.G1, GeometricContinuity.G2, GeometricContinuity.G3 })
        {
            var b = new BridgeCurve(new BridgeEnd(quarter, at.Point) { Continuity = level, Flip = true },
                                    new BridgeEnd(target, 1.0) { Continuity = level });
            Joins(at.Reversed, BridgeStart(b), level);
            Joins(Circle(P(8, 0), 1, 90), BridgeEndOut(b), level);
            Measured(b.Report.Start, level);
        }
    }

    [Fact]
    public void A_wire_smooth_at_a_joint_takes_G1_and_refuses_G2_where_its_curvature_jumps()
    {
        // A line into a tangent quarter arc: G1 at the joint, its curvature 0 then 1
        var wire = Wire.FromEdges([new Line(P(0, 0), P(1, 0)).Edge, new CenterArc(P(1, 1), 1, Angle.FromDegrees(-90), Angle.FromDegrees(90)).Edge]).Value;
        var target = new Line(P(5, -2), P(6, -2)).Edge;
        var g1 = new BridgeCurve(new BridgeEnd(wire, P(1, 0)) { Continuity = GeometricContinuity.G1 }, new BridgeEnd(target, 0.0));
        Joins(Straight(P(1, 0), V(1, 0)), BridgeStart(g1), GeometricContinuity.G1);
        var g2 = BridgeCurve.Make(new BridgeEnd(wire, P(1, 0)), new BridgeEnd(target, 0.0));
        Assert.Equal(ModelingDiagnostics.BridgeEndUndefined, g2.Error!.Code);
        // A corner refuses even G1, and G0 is fine
        var corner = (Wire)new Polyline(P(0, 0), P(1, 0), P(1, 1)).Shape;
        Assert.Equal(ModelingDiagnostics.BridgeEndUndefined, BridgeCurve.Make(new BridgeEnd(corner, P(1, 0)) { Continuity = GeometricContinuity.G1 }, new BridgeEnd(target, 0.0)).Error!.Code);
        Assert.True(BridgeCurve.Make(new BridgeEnd(corner, P(1, 0)) { Continuity = GeometricContinuity.G0 }, new BridgeEnd(target, 0.0)).IsSuccess);
    }

    [Fact]
    public void A_BSpline_knot_where_the_curvature_jumps_takes_G1_and_refuses_G2()
    {
        // Degree 2, knot 1 single (C1): straight before it, bending after; the knot is at (1.5, 0)
        var spline = new BSpline([P(0, 0), P(1, 0), P(2, 0), P(2, 1)], [0, 0, 0, 1, 2, 2, 2], 2).Edge;
        var target = new Line(P(5, -2), P(6, -2)).Edge;
        var g1 = new BridgeCurve(new BridgeEnd(spline, P(1.5, 0)) { Continuity = GeometricContinuity.G1 }, new BridgeEnd(target, 0.0));
        Joins(Straight(P(1.5, 0), V(1, 0)), BridgeStart(g1), GeometricContinuity.G1);
        var g2 = BridgeCurve.Make(new BridgeEnd(spline, P(1.5, 0)), new BridgeEnd(target, 0.0));
        Assert.Equal(ModelingDiagnostics.BridgeEndUndefined, g2.Error!.Code);
    }

    [Fact]
    public void Far_out_and_small_it_stays_true()
    {
        foreach (var (offset, scale) in new[] { (1e5, 1.0), (0.0, 1e-4), (0.0, 1e4), (1e3, 1e-2) })
        {
            Point3D S(double x, double y) => P(offset + x * scale, offset + y * scale, offset);
            var arc = new CenterArc(S(0, 0), 2 * scale, Angle.FromDegrees(0), Angle.FromDegrees(90)).Edge;
            var line = new Line(S(-3, 3), S(-3, 6)).Edge;
            var b = BridgeCurve.Make(new BridgeEnd(arc, 1.0) { Continuity = GeometricContinuity.G3 }, new BridgeEnd(line, 0.0) { Continuity = GeometricContinuity.G3 });
            Assert.True(b.IsSuccess, $"{offset} {scale}: {b.Error?.Message}");
            Assert.True(b.Value.Report.Start.CurvatureError <= 1e-6 && b.Value.Report.End.CurvatureRateError <= 1e-6);
        }
    }

    [Fact]
    public void Refused_inputs_say_why()
    {
        var a = new Line(P(0, 0), P(1, 0)).Edge;
        var b = new Line(P(2, 1), P(3, 1)).Edge;
        // A point off its curve
        var off = BridgeCurve.Make(new BridgeEnd(a, P(1 + 2e-6, 0)), new BridgeEnd(b, 0.0));
        Assert.Equal(ModelingDiagnostics.PointNotOnCurve, off.Error!.Code);
        // Both ends one point
        var c = new Line(P(1, 0), P(1, 5)).Edge;
        Assert.Equal(ModelingDiagnostics.BridgeEndsCoincide, BridgeCurve.Make(new BridgeEnd(a, 1.0), new BridgeEnd(c, 0.0)).Error!.Code);
        // No direction: a Bézier whose second pole sits on its first; G0 takes it, with no angle to report
        var stalled = new Bezier(P(0, 0), P(0, 0), P(1, 1), P(2, 0)).Edge;
        Assert.Equal(ModelingDiagnostics.BridgeEndUndefined, BridgeCurve.Make(new BridgeEnd(stalled, 0.0) { Continuity = GeometricContinuity.G1 }, new BridgeEnd(b, 1.0)).Error!.Code);
        var g0 = new BridgeCurve(new BridgeEnd(stalled, 0.0) { Continuity = GeometricContinuity.G0 }, new BridgeEnd(b, 1.0));
        Assert.Null(g0.Report.Start.TangentAngle);
        // Flipped at an end
        Assert.Equal(ModelingDiagnostics.BridgeFlipAtEnd, BridgeCurve.Make(new BridgeEnd(a, 1.0) { Flip = true }, new BridgeEnd(b, 0.0)).Error!.Code);
        // A bridge pulled so long it crosses itself: the guide's arc and quadratic at weights 3. Its poles worked out here
        // from the closed forms cross as a polyline of 2000 pieces, so the curve crosses itself
        var loops = BridgeCurve.Make(new BridgeEnd(Arc, 1.0) { Weight = 3 }, new BridgeEnd(QuadEdge, 0.0) { Weight = 3 });
        Assert.Equal(ModelingDiagnostics.BridgeLoops, loops.Error!.Code);
        Assert.True(CrossesItself(G2Poles(Circle(P(0, 0), 2, 90), QuadAt(0).Reversed, 3, 3)));
        Assert.False(CrossesItself(G2Poles(Circle(P(0, 0), 2, 90), QuadAt(0).Reversed, 1, 1)));
        Assert.Contains(loops.Error.Values, x => x.Name == "t");
    }

    // The G2-to-G2 quintic from two frames (each out of its curve) at weights w0, w1 of the chord: P1 = P0 + (s/5)T,
    // P2 = 2P1 − P0 + s²k/20, and the same from the end
    private static Point3D[] G2Poles(Frame a, Frame b, double w0, double w1)
    {
        double chord = (b.Point - a.Point).Magnitude;
        Point3D[] Side(Frame f, double s)
        {
            var q1 = f.Point + f.T * (s / 5);
            return [f.Point, q1, q1 + (q1 - f.Point) + f.K * (s * s / 20)];
        }
        var x = Side(a, w0 * chord);
        var y = Side(b, w1 * chord);
        return [x[0], x[1], x[2], y[2], y[1], y[0]];
    }

    // Whether a planar Bézier's polyline of 2000 pieces crosses itself (two pieces not next to each other properly crossing)
    private static bool CrossesItself(Point3D[] poles)
    {
        const int count = 2000;
        var pts = new Point3D[count + 1];
        for (int i = 0; i <= count; i++)
        {
            // de Casteljau
            var q = (Point3D[])poles.Clone();
            double t = (double)i / count;
            for (int r = 1; r < q.Length; r++)
                for (int k = 0; k < q.Length - r; k++)
                    q[k] = q[k] + (q[k + 1] - q[k]) * t;
            pts[i] = q[0];
        }
        static double Cross(Point3D o, Point3D a, Point3D b) => (a.X - o.X) * (b.Y - o.Y) - (a.Y - o.Y) * (b.X - o.X);
        for (int i = 0; i < count; i++)
            for (int j = i + 2; j < count; j++)
                if (Cross(pts[i], pts[i + 1], pts[j]) * Cross(pts[i], pts[i + 1], pts[j + 1]) < 0
                    && Cross(pts[j], pts[j + 1], pts[i]) * Cross(pts[j], pts[j + 1], pts[i + 1]) < 0)
                    return true;
        return false;
    }

    [Fact]
    public void Wrong_arguments_are_argument_errors()
    {
        var a = new Line(P(0, 0), P(1, 0)).Edge;
        var b = new Line(P(2, 1), P(3, 1)).Edge;
        KerfAssert.Throws<ArgumentNullException>(() => new BridgeCurve(null!, new BridgeEnd(b, 0.0)));
        KerfAssert.Throws<ArgumentNullException>(() => new BridgeCurve(new BridgeEnd(null!, 1.0), new BridgeEnd(b, 0.0)));
        KerfAssert.Throws<ArgumentException>(() => new BridgeCurve(new BridgeEnd(a, default(CurvePosition)), new BridgeEnd(b, 0.0)));
        foreach (double u in new[] { -0.1, 1.5, double.NaN })
            KerfAssert.Throws<ArgumentOutOfRangeException>(() => new BridgeCurve(new BridgeEnd(a, u), new BridgeEnd(b, 0.0)));
        foreach (double w in new[] { 0, -1, double.NaN, double.PositiveInfinity })
            KerfAssert.Throws<ArgumentOutOfRangeException>(() => BridgeCurve.Make(new BridgeEnd(a, 1.0) { Weight = w }, new BridgeEnd(b, 0.0)));
        KerfAssert.Throws<ArgumentOutOfRangeException>(() => new BridgeCurve(new BridgeEnd(a, 1.0) { Continuity = (GeometricContinuity)4 }, new BridgeEnd(b, 0.0)));
        KerfAssert.Throws<ArgumentException>(() => new BridgeCurve(new BridgeEnd(new Box(1, 1, 1), 1.0), new BridgeEnd(b, 0.0)));
    }

    [Fact]
    public void The_guides_examples_build()
    {
        // As modeling/docs/guide.md writes them
        var a = new CenterArc(new Point3D(0, 0, 0), 2, Angle.FromDegrees(0), Angle.FromDegrees(90));
        var b = new Spline(new Point3D(-3, 3, 0), new Point3D(-4, 5, 0), new Point3D(-2, 7, 0));
        var bridge = new BridgeCurve(new BridgeEnd(a, 1.0) { Weight = 0.8 }, new BridgeEnd(b, 0.0));
        var other = BridgeCurve.Make(new BridgeEnd(a, 0.0) { Continuity = GeometricContinuity.G3 },
                                     new BridgeEnd(b, 0.3) { Flip = true });
        Assert.True(bridge.Report.End.CurvatureError <= 1e-9);
        Assert.True(other.IsSuccess, other.Error?.Message);
        Joins(Circle(P(0, 0), 2, 0).Reversed, BridgeStart(other.Value), GeometricContinuity.G3);

        // The bridge surface: two planes' edges, one at z = 0 ending at x = 2, one at z = 1 starting at x = 4
        var faceA = ShapeFactory.Polygon([P(0, 0), P(2, 0), P(2, 4), P(0, 4)], closed: true).Value;
        var faceB = ShapeFactory.Polygon([P(4, 0, 1), P(6, 0, 1), P(6, 4, 1), P(4, 4, 1)], closed: true).Value;
        var fa = ShapeFactory.FromWires(faceA, []).Value;
        var fb = ShapeFactory.FromWires(faceB, []).Value;
        var wireA = Wire.FromEdges([new Line(P(2, 0), P(2, 4)).Edge]).Value;
        var wireB = Wire.FromEdges([new Line(P(4, 0, 1), P(4, 4, 1)).Edge]).Value;
        var bridgeSurface = Operations.SurfaceLoft([wireA, wireB], new ModelLoftOptions
        {
            Start = new SectionCondition.Curvature([fa]),
            End = new SectionCondition.Curvature([fb]),
        });
        Assert.True(bridgeSurface.IsSuccess, bridgeSurface.Error?.Message);
        Assert.InRange(bridgeSurface.Value.Report.Start!.CurvatureFromRequested!.Value.Value, 0, 1e-6);
        Assert.InRange(bridgeSurface.Value.Report.End!.CurvatureFromRequested!.Value.Value, 0, 1e-6);
    }

    // Review 1 of BRG: the seam of a closed single edge was never checked, its frame taken from whichever side the
    // parameter landed on
    [Fact]
    public void Closed_edge_seam_corner_is_refused()
    {
        var target = new Line(P(10, -5), P(11, -5)).Edge;
        var spline = new Spline(P(0, 0), P(2, -1), P(4, 0), P(2, 3), P(0, 0)).Edge;          // 26° seam corner
        var drop = new Bezier(P(0, 0), P(3, 3), P(-3, 3), P(0, 0)).Edge;                     // 90° seam corner
        foreach (var c in new[] { spline, drop })
        {
            foreach (CurvePosition at in new CurvePosition[] { 0.0, 1.0, P(0, 0) })
                Assert.Equal(ModelingDiagnostics.BridgeEndUndefined,
                    BridgeCurve.Make(new BridgeEnd(c, at) { Continuity = GeometricContinuity.G1 }, new BridgeEnd(target, 0.0)).Error?.Code);
            // Position alone needs no direction there
            Assert.True(BridgeCurve.Make(new BridgeEnd(c, 0.0) { Continuity = GeometricContinuity.G0 }, new BridgeEnd(target, 0.0)).IsSuccess);
        }
    }

    [Fact]
    public void A_smooth_closed_seam_still_builds()
    {
        // Ahead on the x axis, so the bridge arches over or under to it whichever way it leaves the circle
        var target = new Line(P(10, 0), P(11, 0)).Edge;
        // A circle's seam is smooth to every order: G3 there, either way, at 0 or 1 or the point
        var circle = new CenterArc(P(0, 0), 2, Angle.FromDegrees(0), Angle.FromDegrees(360)).Edge;
        foreach (CurvePosition at in new CurvePosition[] { 0.0, 1.0, P(2, 0) })
            foreach (bool flip in new[] { false, true })
            {
                var b = new BridgeCurve(new BridgeEnd(circle, at) { Continuity = GeometricContinuity.G3, Flip = flip }, new BridgeEnd(target, 0.0));
                var c = Circle(P(0, 0), 2, 0);
                Joins(flip ? c.Reversed : c, BridgeStart(b), GeometricContinuity.G3);
            }
        // A periodic spline is smooth at its seam to G1 (it is only C1 there, knots of multiplicity 2: found in review 1),
        // so G1 builds and G2 is refused, as at any break
        var periodic = new Spline([P(0, 0), P(2, -1), P(4, 0), P(2, 3)], periodic: true).Edge;
        Assert.True(BridgeCurve.Make(new BridgeEnd(periodic, 0.0) { Continuity = GeometricContinuity.G1 }, new BridgeEnd(target, 0.0)).IsSuccess);
    }

    // Review 1 of BRG: a trimmed edge keeps its whole B-spline, so its end at a knot of it was compared with the piece
    // beyond the edge and refused
    [Fact]
    public void Trimmed_edge_ending_at_an_underlying_knot_builds()
    {
        var target = new Line(P(10, -5), P(11, -5)).Edge;
        var left = new BSpline([P(0, 0), P(1, 0), P(2, 0), P(2, 1), P(2, 2)], [0, 0, 0, 1, 1, 2, 2, 2], 2).Edge.Trim(P(0, 0), P(2, 0));
        var r = BridgeCurve.Make(new BridgeEnd(left, 1.0) { Continuity = GeometricContinuity.G1 }, new BridgeEnd(target, 0.0) { Continuity = GeometricContinuity.G1 });
        Assert.True(r.IsSuccess, r.Error?.Message);
        Joins(Straight(P(2, 0), V(1, 0)), BridgeStart(r.Value), GeometricContinuity.G1);
        // Straight up to the knot at (1.5, 0) and bending after it: trimmed there, the edge is straight, so its curvature
        // there is 0, from the side inside the edge, not the bending piece beyond it
        var straight = new BSpline([P(0, 0), P(1, 0), P(2, 0), P(2, 1)], [0, 0, 0, 1, 2, 2, 2], 2).Edge.Trim(P(0, 0), P(1.5, 0));
        foreach (var level in new[] { GeometricContinuity.G2, GeometricContinuity.G3 })
        {
            var r2 = BridgeCurve.Make(new BridgeEnd(straight, 1.0) { Continuity = level }, new BridgeEnd(target, 0.0));
            Assert.True(r2.IsSuccess, r2.Error?.Message);
            Joins(Straight(P(1.5, 0), V(1, 0)), BridgeStart(r2.Value), level);
        }
        // And from the other side: the bending piece trimmed from the knot, at its start
        var bending = new BSpline([P(0, 0), P(1, 0), P(2, 0), P(2, 1)], [0, 0, 0, 1, 2, 2, 2], 2).Edge.Trim(P(1.5, 0), P(2, 1));
        var r3 = BridgeCurve.Make(new BridgeEnd(bending, 0.0), new BridgeEnd(target, 0.0));
        Assert.True(r3.IsSuccess, r3.Error?.Message);
        Assert.True(BridgeStart(r3.Value).K.Magnitude > 0.1, $"{BridgeStart(r3.Value).K}");
    }

    [Fact]
    public void A_trimmed_edge_with_a_C0_knot_inside_is_still_refused_there()
    {
        // A corner at knot 1 (multiplicity 2 at degree 2): the polygon's corner (2, 0), inside the trimmed edge
        var cornered = new BSpline([P(0, 0), P(1, 0), P(2, 0), P(2, 1), P(2, 2)], [0, 0, 0, 1, 1, 2, 2, 2], 2).Edge.Trim(P(0.5, 0), P(2, 1.5));
        var target = new Line(P(10, -5), P(11, -5)).Edge;
        Assert.Equal(ModelingDiagnostics.BridgeEndUndefined,
            BridgeCurve.Make(new BridgeEnd(cornered, P(2, 0)) { Continuity = GeometricContinuity.G1 }, new BridgeEnd(target, 0.0)).Error?.Code);
    }

    // Review 2 of BRG: straight along x to (2, 0), a C0 knot at u = 1, then along y
    private static BSplineCurve3D Corner()
    {
        var e = new BSpline([P(0, 0), P(1, 0), P(2, 0), P(2, 1), P(2, 2)], [0, 0, 0, 1, 1, 2, 2, 2], 2).Edge;
        Assert.True(e.AsCurve().TryGetBSpline(out var bs));
        return bs;
    }

    [Fact]
    public void A_corner_within_tolerance_of_a_trimmed_end_is_refused()
    {
        var target = new Line(P(10, -5), P(11, -5)).Edge;
        var edge = Edge.FromCurve(Corner(), new Interval(0, 1 + 5e-10)).Value;
        var r = BridgeCurve.Make(new BridgeEnd(edge, 1.0) { Continuity = GeometricContinuity.G1 },
                                 new BridgeEnd(target, 0.0) { Continuity = GeometricContinuity.G1 });
        Assert.Equal(ModelingDiagnostics.BridgeEndUndefined, r.Error?.Code);
        // A stub past the corner shorter than the tolerance hides it: refused, given as the end or as the corner
        foreach (double d in new[] { 1e-11, 5e-10, 1e-9, 3e-9, 1e-8 })
        {
            var stub = Edge.FromCurve(Corner(), new Interval(0, 1 + d)).Value;
            foreach (CurvePosition at in new CurvePosition[] { 1.0, P(2, 0) })
                Assert.Equal(ModelingDiagnostics.BridgeEndUndefined,
                    BridgeCurve.Make(new BridgeEnd(stub, at) { Continuity = GeometricContinuity.G1 }, new BridgeEnd(target, 0.0) { Continuity = GeometricContinuity.G1 }).Error?.Code);
        }
        // Ending at the knot, within rounding of it, or before it: the edge is straight there, and the bridge leaves +x
        foreach (double d in new[] { 0.0, 1e-13, -1e-13, -5e-10, -3e-9 })
        {
            var edgeTo = Edge.FromCurve(Corner(), new Interval(0, 1 + d)).Value;
            var built = BridgeCurve.Make(new BridgeEnd(edgeTo, 1.0) { Continuity = GeometricContinuity.G1 }, new BridgeEnd(target, 0.0) { Continuity = GeometricContinuity.G1 });
            Assert.True(built.IsSuccess, $"{d}: {built.Error?.Message}");
            Assert.True((BridgeStart(built.Value).T - V(1, 0)).Magnitude < 1e-9, $"{d}: {BridgeStart(built.Value).T}");
        }
        // Inside an edge running on past the corner, a point at it or within the tolerance of it is refused
        var whole = Edge.FromCurve(Corner(), new Interval(0, 2)).Value;
        foreach (double d in new[] { 0.0, 1e-12, 5e-10, 3e-9 })
            Assert.Equal(ModelingDiagnostics.BridgeEndUndefined,
                BridgeCurve.Make(new BridgeEnd(whole, whole.AsCurve().Evaluate(1 - d)) { Continuity = GeometricContinuity.G1 }, new BridgeEnd(target, 0.0) { Continuity = GeometricContinuity.G1 }).Error?.Code);
    }

    [Fact]
    public void A_closed_NURBS_circle_with_uneven_seam_speeds_builds()
    {
        // Parametrically C0 at its seam (its spans' lengths in parameter differ), geometrically a circle throughout
        double h = Math.Sqrt(0.5);
        Point3D[] poles = [P(1, 0), P(1, 1), P(0, 1), P(-1, 1), P(-1, 0), P(-1, -1), P(0, -1), P(1, -1), P(1, 0)];
        double[] w = [1, h, 1, h, 1, h, 1, h, 1];
        var target = new Line(P(5, 5), P(6, 5)).Edge;
        foreach (var knots in new[] { new double[] { 0, 0, 0, 1, 1, 2, 2, 3, 3, 5, 5, 5 }, new double[] { 0, 0, 0, 0.1, 0.1, 2, 2, 3, 3, 4, 4, 4 } })
        {
            var circle = new BSpline(poles, knots, 2, w).Edge;
            foreach (var edge in new[] { circle, circle.Reversed(), circle.Reversed(true) })
                foreach (double at in new[] { 0.0, 1.0 })
                    foreach (bool flip in new[] { false, true })
                        foreach (var level in new[] { GeometricContinuity.G1, GeometricContinuity.G2, GeometricContinuity.G3 })
                        {
                            var r = BridgeCurve.Make(new BridgeEnd(edge, at) { Continuity = level, Flip = flip }, new BridgeEnd(target, 0.0));
                            Assert.True(r.IsSuccess || r.Error!.Code == ModelingDiagnostics.BridgeLoops, $"false refusal: {r.Error?.Message}");
                            if (r.IsSuccess)
                            {
                                var t = BridgeStart(r.Value).T;
                                Assert.True(Math.Abs(t.X) < 1e-9 && Math.Abs(Math.Abs(t.Y) - 1) < 1e-9, $"{t}");
                            }
                        }
        }
    }

    [Fact]
    public void A_reversed_closed_seam_corner_is_refused_any_way_given()
    {
        var target = new Line(P(10, -5), P(11, -5)).Edge;
        var spline = new Spline(P(0, 0), P(2, -1), P(4, 0), P(2, 3), P(0, 0)).Edge;
        var drop = new Bezier(P(0, 0), P(3, 3), P(-3, 3), P(0, 0)).Edge;
        foreach (var c in new[] { spline, drop })
            foreach (var e in new[] { c.Reversed(), c.Reversed(true) })
                foreach (CurvePosition at in new CurvePosition[] { 0.0, 1.0, P(0, 0) })
                    foreach (int which in new[] { 0, 1 })
                    {
                        var mine = new BridgeEnd(e, at) { Continuity = GeometricContinuity.G1 };
                        var other = new BridgeEnd(target, which == 0 ? 0.0 : 1.0);
                        var r = which == 0 ? BridgeCurve.Make(mine, other) : BridgeCurve.Make(other, mine);
                        Assert.Equal(ModelingDiagnostics.BridgeEndUndefined, r.Error?.Code);
                    }
        var wire = Wire.FromEdges([drop.Reversed()]).Value;
        Assert.Equal(ModelingDiagnostics.BridgeEndUndefined, BridgeCurve.Make(new BridgeEnd(wire, 0.0) { Continuity = GeometricContinuity.G1 }, new BridgeEnd(target, 0.0)).Error?.Code);
    }

    [Fact]
    public void Full_circles_build_either_way()
    {
        var target = new Line(P(5, 5), P(6, 5)).Edge;
        var full = new Circle(1).Edges().First();
        foreach (var level in new[] { GeometricContinuity.G1, GeometricContinuity.G2, GeometricContinuity.G3 })
            foreach (double at in new[] { 0.0, 1.0, 0.5 })
            {
                var r = BridgeCurve.Make(new BridgeEnd(full, at) { Continuity = level, Flip = true }, new BridgeEnd(target, 0.0));
                var r2 = BridgeCurve.Make(new BridgeEnd(full.Reversed(), at) { Continuity = level }, new BridgeEnd(target, 0.0));
                Assert.True(r.IsSuccess || r.Error!.Code == ModelingDiagnostics.BridgeLoops, r.Error?.Message);
                Assert.True(r2.IsSuccess || r2.Error!.Code == ModelingDiagnostics.BridgeLoops, r2.Error?.Message);
            }
    }

    [Fact]
    public void Flip_at_a_G0_end_is_passed_over()
    {
        var a = new Line(P(0, 0), P(1, 0)).Edge;
        var b = new Line(P(2, 1), P(3, 1)).Edge;
        var flipped = new BridgeCurve(new BridgeEnd(a, 1.0) { Flip = true, Continuity = GeometricContinuity.G0 }, new BridgeEnd(b, 0.0) { Continuity = GeometricContinuity.G0 });
        Assert.Equal(1, flipped.Report.Degree);
        Assert.Equal(ModelingDiagnostics.BridgeFlipAtEnd,
            BridgeCurve.Make(new BridgeEnd(a, 1.0) { Flip = true, Continuity = GeometricContinuity.G1 }, new BridgeEnd(b, 0.0)).Error?.Code);
    }

    [Fact]
    public void Cost_of_a_bridge()
    {
        var spline = new Spline(P(-3, 3), P(-4, 5), P(-2, 7)).Edge;
        BridgeCurve Make() => new(new BridgeEnd(Arc, 1.0), new BridgeEnd(spline, 0.3) { Continuity = GeometricContinuity.G3, Flip = true });
        for (int i = 0; i < 20; i++)
            Make();
        var clock = Stopwatch.StartNew();
        const int count = 200;
        for (int i = 0; i < count; i++)
            Make();
        double ms = clock.Elapsed.TotalMilliseconds / count;
        output.WriteLine($"a G2-to-G3 bridge: {ms:F3} ms");
        Assert.True(ms < 20, $"{ms} ms");
    }
}
