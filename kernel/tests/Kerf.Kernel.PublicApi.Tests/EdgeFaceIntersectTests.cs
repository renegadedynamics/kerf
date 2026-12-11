// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Collections.Immutable;
using System.Diagnostics;
using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary>
/// Where an edge meets a face (decisions 89601 to 89606): every place within the tolerance T is in a meeting and every
/// meeting is within 1.1T, checked against a dense referee of the exact distance, with review 5's failing inputs (M5 to
/// M7, S13, S14) among them.
/// </summary>
public class EdgeFaceIntersectTests
{
    private const double T = 1e-6;
    private static readonly IntersectionOptions Options = new() { Tolerance = T };

    private static Edge EdgeOf(Curve3D curve, Interval? range = null) => ShapeFactory.FromCurve(curve, range).Value;

    private static Face Side(Solid solid, SurfaceKind kind) =>
        solid.AllFaces().First(f => f.TryGetSurface(out Surface? s) && s.Kind == kind);

    private static Face Square(double size, double z = 0) =>
        ShapeFactory.FromSurface(new PlaneSurface(new Point3D(0, 0, z), Direction3D.UnitZ), (new Interval(-size, size), new Interval(-size, size)), checkResult: true).Value;

    private static Face CylinderSide(double radius = 5, double height = 10) =>
        Side(Primitives.Cylinder(radius, height).Value.Shape, SurfaceKind.Cylinder);

    private static ImmutableArray<EdgeFaceMeeting> Meet(Edge edge, Face face, IntersectionOptions? options = null)
    {
        var result = edge.Intersect(face, options ?? Options);
        Assert.True(result.IsSuccess, string.Join("; ", result.Diagnostics.Select(d => d.Message)));
        return result.Value;
    }

    /// <summary>
    /// The referee: the exact distance sampled densely along the curve, each sampled local minimum refined by golden
    /// section. No place within T may be outside every meeting; no place inside one may be beyond 1.1T.
    /// </summary>
    private static void Referee(Curve3D curve, double first, double last, ImmutableArray<EdgeFaceMeeting> meetings, Func<Point3D, double> distance, int samples = 20_000)
    {
        bool Covered(double t) => meetings.Any(m => m.Start.Parameter <= m.End.Parameter
            ? t >= m.Start.Parameter - 1e-12 && t <= m.End.Parameter + 1e-12
            : t >= m.Start.Parameter - 1e-12 || t <= m.End.Parameter + 1e-12);
        bool Inside(double t) => meetings.Any(m => m.Start.Parameter <= m.End.Parameter
            ? t > m.Start.Parameter + 1e-12 && t < m.End.Parameter - 1e-12
            : t > m.Start.Parameter + 1e-12 || t < m.End.Parameter - 1e-12);
        double D(double t) => distance(curve.Evaluate(t));
        double previous = double.MaxValue, before = double.MaxValue;
        for (int k = 0; k <= samples; k++)
        {
            double t = first + ((last - first) * k / samples), d = D(t);
            Assert.False(d <= T && !Covered(t), $"missed: t {t:R} at distance {d:R}");
            Assert.False(d > 1.1 * T * (1 + 1e-9) && Inside(t), $"reported beyond 1.1T: t {t:R} at distance {d:R}");
            if (k >= 2 && previous <= before && previous <= d && previous < 3 * T)
            {
                double lo = first + ((last - first) * (k - 2) / samples), hi = t;
                for (int g = 0; g < 100; g++)
                {
                    double m1 = lo + ((hi - lo) * 0.382), m2 = lo + ((hi - lo) * 0.618);
                    if (D(m1) < D(m2))
                    {
                        hi = m2;
                    }
                    else
                    {
                        lo = m1;
                    }
                }

                double tm = (lo + hi) / 2;
                Assert.False(D(tm) <= T && !Covered(tm), $"missed a narrow place: t {tm:R} at distance {D(tm):R}");
            }

            before = previous;
            previous = d;
        }
    }

    private static double PlaneDistance(Point3D p, double size) =>
        Math.Sqrt(Math.Pow(Math.Max(0, Math.Abs(p.X) - size), 2) + Math.Pow(Math.Max(0, Math.Abs(p.Y) - size), 2) + (p.Z * p.Z));

    private static double CylinderDistance(Point3D p, double radius, double height)
    {
        double rho = Math.Sqrt((p.X * p.X) + (p.Y * p.Y)), dz = Math.Max(0, Math.Max(-p.Z, p.Z - height));
        return Math.Sqrt(((rho - radius) * (rho - radius)) + (dz * dz));
    }

    [Theory]
    [InlineData(1e-3)]
    [InlineData(1)]
    [InlineData(1e4)]
    public void A_line_crossing_a_square_once_is_one_crossing_at_every_scale(double scale)
    {
        var line = new LineCurve3D(new Point3D(-0.3 * scale, 0.1 * scale, -0.5 * scale), new Direction3D(0.6, 0.1, 1));
        Edge edge = EdgeOf(line, new Interval(0, 1.2 * scale));
        Face face = Square(scale);
        var meetings = Meet(edge, face);
        var crossing = Assert.Single(meetings);
        Assert.Equal(MeetingKind.Crossing, crossing.Kind);
        Assert.True(Math.Abs(crossing.Point.Point.Z) <= 1e-12 * scale + 1e-15, $"z {crossing.Point.Point.Z}");
        Assert.Equal(FaceSide.Front, crossing.Side);
        Referee(line, 0, 1.2 * scale, meetings, p => PlaneDistance(p, scale));
    }

    [Fact]
    public void A_line_crossing_the_plane_outside_the_face_meets_nothing_and_one_beside_its_edge_meets_its_boundary()
    {
        Face face = Square(1);
        Edge outside = EdgeOf(new LineCurve3D(new Point3D(1 + 2e-6, 0, -1), Direction3D.UnitZ), new Interval(0, 2));
        Assert.Empty(Meet(outside, face));
        Edge beside = EdgeOf(new LineCurve3D(new Point3D(1 + 5e-7, 0, -1), Direction3D.UnitZ), new Interval(0, 2));
        var meeting = Assert.Single(Meet(beside, face));
        Assert.True(meeting.Flags.HasFlag(MeetingFlags.OnBoundary));
        Assert.True(meeting.Point.Distance <= T);
    }

    [Fact]
    public void A_line_lying_in_a_face_is_one_stretch_to_its_boundary()
    {
        Face face = Square(1);
        var line = new LineCurve3D(new Point3D(-2, 0.3, 2e-7), Direction3D.UnitX);
        var meetings = Meet(EdgeOf(line, new Interval(0, 4)), face);
        var stretch = Assert.Single(meetings);
        Assert.Equal(MeetingKind.Stretch, stretch.Kind);
        Assert.Equal(1, stretch.Start.Parameter, 2e-6);
        Assert.Equal(3, stretch.End.Parameter, 2e-6);
        Assert.True(stretch.Flags.HasFlag(MeetingFlags.OnBoundary));
        Referee(line, 0, 4, meetings, p => PlaneDistance(p, 1));
    }

    [Theory]
    [InlineData(0)]
    [InlineData(2e-8)]
    [InlineData(5e-8)]
    [InlineData(2e-7)]
    [InlineData(4e-7)]
    public void Review_5_M6_a_circle_hovering_inside_a_cylinder_is_one_stretch(double shift)
    {
        var circle = new CircleCurve3D(new Frame3D(new Point3D(shift, 0, 1), Direction3D.UnitZ, Direction3D.UnitX), 5 - 5e-7);
        var meetings = Meet(EdgeOf(circle), CylinderSide());
        var stretch = Assert.Single(meetings);
        Assert.Equal(MeetingKind.Stretch, stretch.Kind);
        Referee(circle, 0, 2 * Math.PI, meetings, p => CylinderDistance(p, 5, 10));
    }

    [Theory]
    [InlineData(1.05e-6, 1e-7)]
    [InlineData(1.05e-6, 7e-7)]
    [InlineData(1.05e-6, 2e-7)]
    [InlineData(1.2e-6, 2e-7)]
    [InlineData(1.5e-6, 5e-7)]
    [InlineData(1.1e-6, 0)]
    public void Review_5_M7_and_S13_near_coaxial_circles_are_right_and_quick(double inset, double shift)
    {
        var circle = new CircleCurve3D(new Frame3D(new Point3D(shift, 0, 1), Direction3D.UnitZ, Direction3D.UnitX), 5 - inset);
        var clock = Stopwatch.StartNew();
        var meetings = Meet(EdgeOf(circle), CylinderSide());
        Assert.True(clock.ElapsedMilliseconds < 2000, $"{clock.ElapsedMilliseconds} ms");
        Referee(circle, 0, 2 * Math.PI, meetings, p => CylinderDistance(p, 5, 10));
        if (inset - shift < T)
        {
            // M7: the least distance 9.5e-7 is within the tolerance, a run 10 mm long: a stretch, never nothing
            Assert.Contains(meetings, m => m.Kind == MeetingKind.Stretch);
        }
    }

    // Review 5's M5: z = x²/20000 as a clamped cubic of 1000 spans, the pole nearest c lowered to make a narrow dip
    private static BSplineCurve3D Dipped(double c, double m)
    {
        int spans = 1000, degree = 3;
        var knots = Enumerable.Range(0, spans + 1).Select(i => -1 + (2.0 * i / spans)).ToArray();
        var flat = new List<double> { -1, -1, -1 };
        flat.AddRange(knots);
        flat.AddRange([1, 1, 1]);
        var poles = new Point3D[spans + degree];
        int near = 0;
        for (int i = 0; i < poles.Length; i++)
        {
            double t1 = flat[i + 1], t2 = flat[i + 2], t3 = flat[i + 3];
            double xi = (t1 + t2 + t3) / 3;
            poles[i] = new Point3D(xi, 0, ((t1 * t2) + (t1 * t3) + (t2 * t3)) / 3 / 20000);
            if (Math.Abs(xi - c) < Math.Abs(poles[near].X - c))
            {
                near = i;
            }
        }

        poles[near] = new Point3D(poles[near].X, 0, poles[near].Z - (1.5 * ((c * c / 20000) - m)));
        var multiplicities = Enumerable.Repeat(1, spans + 1).ToArray();
        multiplicities[0] = multiplicities[^1] = 4;
        return new BSplineCurve3D(poles, knots, multiplicities, degree);
    }

    [Theory]
    [InlineData(0.15, -5e-7)]
    [InlineData(0.15, 5e-7)]
    [InlineData(0.144, 5e-7)]
    [InlineData(0.16, -5e-7)]
    public void Review_5_M5_a_narrow_dip_beside_a_touch_is_found(double c, double m)
    {
        BSplineCurve3D spline = Dipped(c, m);
        var meetings = Meet(EdgeOf(spline), Square(10));
        Referee(spline, -1, 1, meetings, p => PlaneDistance(p, 10), samples: 400_000);
        Assert.Contains(meetings, x => Math.Abs(x.Point.Point.X - c) < 0.01 || (x.Start.Point.X <= c && x.End.Point.X >= c));
    }

    [Theory]
    [InlineData(1e-4, 0)]
    [InlineData(1e-4, -2e-6)]
    [InlineData(1e-4, 2e-6)]
    [InlineData(1e4, 0)]
    [InlineData(1e4, 2e-6)]
    [InlineData(1e-6, 2e-6)]
    [InlineData(1e6, 0)]
    [InlineData(1e6, 2e-6)]
    public void Review_5_S14_extreme_weights_are_right(double w, double offset)
    {
        var bezier = new BezierCurve3D([new Point3D(-1, 0, 1), new Point3D(0, 0, -1 / w), new Point3D(1, 0, 1)], [1, w, 1]);
        Face face = Square(10, offset);
        var meetings = Meet(EdgeOf(bezier), face);
        Referee(bezier, 0, 1, meetings, p => PlaneDistance(new Point3D(p.X, p.Y, p.Z - offset), 10), samples: 200_000);
    }

    [Theory]
    [InlineData(-0.5)]
    [InlineData(0)]
    [InlineData(0.5)]
    [InlineData(1)]
    [InlineData(1.05)]
    [InlineData(2)]
    public void Grazes_at_a_fraction_of_the_tolerance_are_found_or_not_as_the_referee_says(double gap)
    {
        var circle = new CircleCurve3D(new Frame3D(new Point3D(0, 0, 5 + (gap * T)), Direction3D.UnitY, Direction3D.UnitX), 5);
        var meetings = Meet(EdgeOf(circle), Square(10));
        Referee(circle, 0, 2 * Math.PI, meetings, p => PlaneDistance(p, 10), samples: 200_000);
        if (gap >= 1.1)
        {
            Assert.Empty(meetings);
        }

        if (gap < 1)
        {
            Assert.Single(meetings);
        }
    }

    [Fact]
    public void An_exact_tangency_is_one_touch_with_no_warning_and_a_shallow_double_crossing_is_two_crossings()
    {
        Face side = CylinderSide(0.1, 1);
        var tangent = EdgeOf(new LineCurve3D(new Point3D(0.1, -1, 0.5), Direction3D.UnitY), new Interval(0, 2));
        var result = tangent.Intersect(side, Options);
        var touch = Assert.Single(result.Value);
        Assert.Equal(MeetingKind.Touch, touch.Kind);
        Assert.Empty(result.Diagnostics);
        Assert.True(touch.End.Parameter - touch.Start.Parameter > 1e-4, "the touch carries its measured extent");

        var through = EdgeOf(new LineCurve3D(new Point3D(0.1 - 1e-9, -1, 0.5), Direction3D.UnitY), new Interval(0, 2));
        var two = Meet(through, side);
        Assert.Equal(2, two.Count(m => m.Kind == MeetingKind.Crossing));
    }

    [Fact]
    public void A_line_crossing_a_hole_s_rim_within_the_tolerance_meets_the_rim_and_in_the_hole_meets_nothing()
    {
        Solid box = Primitives.Box(10, 10, 10).Value.Shape;
        Solid hole = Primitives.Cylinder(2, 20, new Frame3D(new Point3D(5, 5, -5), Direction3D.UnitZ)).Value.Shape;
        Face top = box.Cut(hole).Value.Shape.AllFaces().Where(f => f.TryGetSurface(out Surface? s) && s.Kind == SurfaceKind.Plane)
            .OrderBy(f => f.CenterOfArea().Value.Z).Last();
        Assert.Empty(Meet(EdgeOf(new LineCurve3D(new Point3D(5, 5.5, 9), Direction3D.UnitZ), new Interval(0, 2)), top));
        var rim = Assert.Single(Meet(EdgeOf(new LineCurve3D(new Point3D(5, 7 - 5e-7, 9), Direction3D.UnitZ), new Interval(0, 2)), top));
        Assert.True(rim.Flags.HasFlag(MeetingFlags.OnBoundary));
        Assert.Empty(Meet(EdgeOf(new LineCurve3D(new Point3D(5, 7 - 5e-6, 9), Direction3D.UnitZ), new Interval(0, 2)), top));
    }

    [Fact]
    public void Spheres_tori_and_cones_are_crossed_where_the_referee_says()
    {
        Face sphere = Side(Primitives.Sphere(3).Value.Shape, SurfaceKind.Sphere);
        var line = new LineCurve3D(new Point3D(-5, 1, 0.5), Direction3D.UnitX);
        var meetings = Meet(EdgeOf(line, new Interval(0, 10)), sphere);
        Assert.Equal(2, meetings.Length);
        Assert.All(meetings, m => Assert.Equal(MeetingKind.Crossing, m.Kind));
        Referee(line, 0, 10, meetings, p => Math.Abs(Math.Sqrt((p.X * p.X) + (p.Y * p.Y) + (p.Z * p.Z)) - 3));

        Face torus = Side(Primitives.Torus(10, 2).Value.Shape, SurfaceKind.Torus);
        var across = new LineCurve3D(new Point3D(-15, 0, 0.5), Direction3D.UnitX);
        var four = Meet(EdgeOf(across, new Interval(0, 30)), torus);
        Assert.Equal(4, four.Length);
        Referee(across, 0, 30, four, p =>
        {
            double rho = Math.Sqrt((p.X * p.X) + (p.Y * p.Y)) - 10;
            return Math.Abs(Math.Sqrt((rho * rho) + (p.Z * p.Z)) - 2);
        });

        Face cone = Side(Primitives.Cone(4, 1, 6).Value.Shape, SurfaceKind.Cone);
        var through = new LineCurve3D(new Point3D(-5, 0.2, 3), Direction3D.UnitX);
        var cut = Meet(EdgeOf(through, new Interval(0, 10)), cone);
        Assert.Equal(2, cut.Length);
        Referee(through, 0, 10, cut, p =>
        {
            // Radius 4 at z 0 to 1 at z 6: the side's distance, its generator a segment
            double rho = Math.Sqrt((p.X * p.X) + (p.Y * p.Y));
            var a = (R: 4.0, Z: 0.0);
            var b = (R: 1.0, Z: 6.0);
            double dr = b.R - a.R, dz = b.Z - a.Z, f = Math.Clamp((((rho - a.R) * dr) + ((p.Z - a.Z) * dz)) / ((dr * dr) + (dz * dz)), 0, 1);
            return Math.Sqrt(Math.Pow(rho - (a.R + (f * dr)), 2) + Math.Pow(p.Z - (a.Z + (f * dz)), 2));
        });
    }

    [Fact]
    public void A_work_limit_reached_fails_as_unsettled_and_never_returns_part_of_an_answer()
    {
        var line = new LineCurve3D(new Point3D(-0.3, 0.1, -0.5), new Direction3D(0.6, 0.1, 1));
        var result = EdgeOf(line, new Interval(0, 1.2)).Intersect(Square(1), Options with { WorkLimit = 5 });
        Assert.False(result.IsSuccess);
        Assert.Equal(MeasurementDiagnostics.IntersectionUnsettled, result.Diagnostics[0].Code);
    }

    [Fact]
    public void Hostile_inputs_end_within_the_limit_right_or_unsettled()
    {
        // A curve lying exactly in the plane (every coefficient nought: L2's hang), far from the origin, and a spline of
        // many spans
        var inPlane = new BezierCurve3D([new Point3D(-1, 0, 0), new Point3D(0, 1, 0), new Point3D(1, 0, 0)]);
        var clock = Stopwatch.StartNew();
        Assert.True(EdgeOf(inPlane).Intersect(Square(10), Options).IsSuccess);
        var far = new LineCurve3D(new Point3D(1e9, 0, -1), Direction3D.UnitZ);
        Face farFace = ShapeFactory.FromSurface(new PlaneSurface(new Point3D(1e9, 0, 0), Direction3D.UnitZ), (new Interval(-1, 1), new Interval(-1, 1)), checkResult: true).Value;
        var r = EdgeOf(far, new Interval(0, 2)).Intersect(farFace, Options);
        Assert.True(r.IsSuccess || r.Diagnostics[0].Code == MeasurementDiagnostics.IntersectionUnsettled);
        var many = Meet(EdgeOf(Dipped(0.3, 1e-3)), Square(10, 1));
        Assert.Empty(many);
        Assert.True(clock.ElapsedMilliseconds < 10_000, $"{clock.ElapsedMilliseconds} ms");
    }

    [Fact]
    public void Bad_options_are_argument_errors()
    {
        Edge edge = EdgeOf(new LineCurve3D(new Point3D(0, 0, -1), Direction3D.UnitZ), new Interval(0, 2));
        Face face = Square(1);
        Assert.ThrowsAny<ArgumentException>(() => edge.Intersect(face, new IntersectionOptions { Tolerance = 0 }));
        Assert.ThrowsAny<ArgumentException>(() => edge.Intersect(face, new IntersectionOptions { Tolerance = double.NaN }));
        Assert.ThrowsAny<ArgumentException>(() => edge.Intersect(face, new IntersectionOptions { StretchLength = -1 }));
        Assert.ThrowsAny<ArgumentException>(() => edge.Intersect(face, new IntersectionOptions { WorkLimit = 0 }));
    }
}
