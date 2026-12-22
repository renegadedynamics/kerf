// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Collections.Immutable;
using System.Diagnostics;
using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Healing;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary>
/// Where an edge meets a face (decisions 3223 to 3228): every place within the tolerance T is in a meeting and every
/// meeting is within 1.1T, checked against a dense referee of the exact distance, with review 5's failing inputs (M5 to
/// M7, S13, S14) among them.
/// </summary>
public class EdgeFaceIntersectTests
{
    private const double T = 1e-6;
    private static readonly MeetingOptions Options = new() { Tolerance = T };

    private static Edge EdgeOf(Curve3D curve, Interval? range = null) => ShapeFactory.FromCurve(curve, range).Value;

    private static Face Side(Solid solid, SurfaceKind kind) =>
        solid.AllFaces().First(f => f.TryGetSurface(out Surface? s) && s.Kind == kind);

    private static Face Square(double size, double z = 0) =>
        ShapeFactory.FromSurface(new PlaneSurface(new Point3D(0, 0, z), Direction3D.UnitZ), (new Interval(-size, size), new Interval(-size, size)), checkResult: true).Value;

    private static Face CylinderSide(double radius = 5, double height = 10) =>
        Side(Primitives.Cylinder(radius, height).Value.Shape, SurfaceKind.Cylinder);

    private static ImmutableArray<EdgeFaceMeeting> Meet(Edge edge, Face face, MeetingOptions? options = null)
    {
        var result = edge.FindMeetings(face, options ?? Options);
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
        var result = tangent.FindMeetings(side, Options);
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
        var result = EdgeOf(line, new Interval(0, 1.2)).FindMeetings(Square(1), Options with { WorkLimit = 5 });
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
        Assert.True(EdgeOf(inPlane).FindMeetings(Square(10), Options).IsSuccess);
        var far = new LineCurve3D(new Point3D(1e9, 0, -1), Direction3D.UnitZ);
        Face farFace = ShapeFactory.FromSurface(new PlaneSurface(new Point3D(1e9, 0, 0), Direction3D.UnitZ), (new Interval(-1, 1), new Interval(-1, 1)), checkResult: true).Value;
        var r = EdgeOf(far, new Interval(0, 2)).FindMeetings(farFace, Options);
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
        Assert.ThrowsAny<ArgumentException>(() => edge.FindMeetings(face, new MeetingOptions { Tolerance = 0 }));
        Assert.ThrowsAny<ArgumentException>(() => edge.FindMeetings(face, new MeetingOptions { Tolerance = double.NaN }));
        Assert.ThrowsAny<ArgumentException>(() => edge.FindMeetings(face, new MeetingOptions { StretchLength = -1 }));
        Assert.ThrowsAny<ArgumentException>(() => edge.FindMeetings(face, new MeetingOptions { WorkLimit = 0 }));
    }

    /// <summary>
    /// The kind, side and flag referee (review 1's S6), where the face's nearest point is on the surface: the exact signed
    /// distance, sampled densely over each meeting, changes sign once in a crossing and never in a touch (unless it may be
    /// two); a crossing's side is the sign after it, a touch's the sign at its point; a meeting flagged
    /// <see cref="MeetingFlags.NearTolerance"/> has no place within T, and one not flagged has its point within T.
    /// <paramref name="front"/> is the sign of the signed distance on the face's front.
    /// </summary>
    private static void KindReferee(Curve3D curve, ImmutableArray<EdgeFaceMeeting> meetings, Func<Point3D, double> signed, Func<Point3D, double> distance, int front = 1)
    {
        foreach (EdgeFaceMeeting m in meetings)
        {
            double a = m.Start.Parameter, b = m.End.Parameter;
            Assert.True(b >= a, $"{m.Kind} runs backwards");
            Assert.True(m.Point.Parameter >= a && m.Point.Parameter <= b, $"{m.Kind}'s point {m.Point.Parameter:R} lies outside its run [{a:R}, {b:R}] (review 2's M2)");
            const int n = 4000;
            int changes = 0, last = 0;
            double least = double.MaxValue;
            for (int k = 0; k <= n; k++)
            {
                Point3D p = curve.Evaluate(a + ((b - a) * k / n));
                double v = signed(p);
                least = Math.Min(least, distance(p));
                int sign = Math.Abs(v) <= 1e-13 * (1 + Math.Abs(p.X) + Math.Abs(p.Y) + Math.Abs(p.Z)) ? 0 : Math.Sign(v);
                if (sign != 0)
                {
                    if (last != 0 && sign != last)
                    {
                        changes++;
                    }

                    last = sign;
                }
            }

            FaceSide SideOf(double v) => Math.Sign(v) * front > 0 ? FaceSide.Front : FaceSide.Back;
            switch (m.Kind)
            {
                case MeetingKind.Crossing:
                    Assert.True(changes == 1, $"a crossing at {m.Point.Parameter:R} with {changes} sign changes");
                    Assert.Equal(SideOf(signed(m.End.Point)), m.Side);
                    break;
                case MeetingKind.Touch when m.Flags.HasFlag(MeetingFlags.MayBeTwoCrossings):
                    // Unresolved: even, a touch or two crossings, never one (review 2's M1)
                    Assert.True(changes % 2 == 0, $"a touch that may be two crossings at {m.Point.Parameter:R} with {changes} sign changes");
                    break;
                case MeetingKind.Touch:
                    Assert.True(changes == 0, $"a touch at {m.Point.Parameter:R} with {changes} sign changes");
                    if (Math.Abs(signed(m.Point.Point)) > 1e-12)
                    {
                        Assert.Equal(SideOf(signed(m.Point.Point)), m.Side);
                    }

                    break;
            }

            if (m.Flags.HasFlag(MeetingFlags.NearTolerance))
            {
                Assert.True(least > T * (1 - 1e-9), $"{m.Kind} flagged near the tolerance has a place {least:R} from the face");
            }
            else
            {
                Assert.True(m.Point.Distance <= T * (1 + 1e-9), $"{m.Kind} not flagged near the tolerance has its point {m.Point.Distance:R} from the face");
            }
        }
    }

    [Theory]
    [InlineData(0.0, 0.6)]
    [InlineData(0.6, 1.4)]
    [InlineData(-0.3, 0.3)]
    public void Review_1_M1_a_periodic_spline_edge_past_its_period_keeps_every_crossing(double from, double to)
    {
        var ring = Enumerable.Range(0, 8).Select(i => new Point3D(Math.Cos(i * Math.PI / 4), Math.Sin(i * Math.PI / 4), i % 2 == 0 ? -0.5 : 0.5)).ToArray();
        BSplineCurve3D spline = GeometryOperations.Interpolate(ring, new InterpolationOptions { Periodic = true }).Value;
        double f = spline.FirstParameter, period = spline.LastParameter - spline.FirstParameter;
        double a = f + (from * period), b = f + (to * period);
        Edge edge = EdgeOf(spline, new Interval(a, b));
        Assert.True(edge.TryGetCurve(out Curve3D? curve, out Interval range));
        var meetings = Meet(edge, Square(2));
        int truth = 0, last = 0;
        for (int k = 0; k <= 200_000; k++)
        {
            int sign = Math.Sign(curve!.Evaluate(range.Minimum + ((range.Maximum - range.Minimum) * k / 200_000)).Z);
            truth += last != 0 && sign != 0 && sign != last ? 1 : 0;
            last = sign == 0 ? last : sign;
        }

        Assert.True(truth > 0);
        Assert.Equal(truth, meetings.Count(m => m.Kind == MeetingKind.Crossing));
        Referee(curve!, range.Minimum, range.Maximum, meetings, p => PlaneDistance(p, 2), samples: 100_000);
        KindReferee(curve!, meetings, p => p.Z, p => PlaneDistance(p, 2));
    }

    [Fact]
    public void Review_1_M2_a_face_whose_edges_have_only_curves_on_it_is_trimmed_by_them()
    {
        var plane = new PlaneSurface(new Point3D(0, 0, 0), Direction3D.UnitZ);
        var corners = new[] { new Point2D(0, 0), new Point2D(1, 0), new Point2D(1, 1), new Point2D(0, 1) };
        var edges = new List<Edge>();
        for (int i = 0; i < 4; i++)
        {
            Point2D a = corners[i], b = corners[(i + 1) % 4];
            edges.Add(ShapeFactory.FromCurve(new LineCurve2D(a, new Direction2D(b.X - a.X, b.Y - a.Y)), plane, new Interval(0, 1), computeCurve3D: false).Value);
        }

        Face face = ShapeFactory.FromSurface(plane, null, ShapeFactory.FromEdges(edges).Value, null, checkResult: false).Value;
        Assert.DoesNotContain(face.AllEdges(), e => e.TryGetCurve(out _, out _));
        var stretch = Assert.Single(Meet(EdgeOf(new LineCurve3D(new Point3D(0.5, 0.5, 0), Direction3D.UnitX), new Interval(0, 2.5)), face));
        Assert.Equal(MeetingKind.Stretch, stretch.Kind);
        Assert.Equal(0.5, stretch.End.Parameter, 2e-6);
        Assert.Empty(Meet(EdgeOf(new LineCurve3D(new Point3D(2, 0.5, -1), Direction3D.UnitZ), new Interval(0, 2)), face));
    }

    // The pointed cone of radius 1 at z 0 to its apex at z 1; the signed distance from its side (positive outside, behind
    // the apex the apex's distance)
    private static double ConeSigned(Point3D p)
    {
        double rho = Math.Sqrt((p.X * p.X) + (p.Y * p.Y)), zeta = 1 - p.Z, s = Math.Sqrt(0.5);
        return (s * rho) + (s * zeta) >= 0 ? (s * rho) - (s * zeta) : Math.Sqrt((rho * rho) + (zeta * zeta));
    }

    [Theory]
    [InlineData(0.0, 0.0, 0.5, 1.0, 0.0, 0.0)]
    [InlineData(0.0, 0.0, 0.99, 1.0, 0.0, 0.0)]
    [InlineData(0.0, 0.0, 1.05, 1.0, 0.0, 0.0)]
    [InlineData(0.3, 0.0, -2.0, 0.0, 0.0, 1.0)]
    [InlineData(0.7, 0.0, -2.0, 0.0, 0.0, 1.0)]
    [InlineData(0.0, 0.0, 0.3, 1.0, 0.3, 0.2)]
    [InlineData(0.0, 0.0, 1.0, 0.0, 0.0, -1.0)]
    // Review 2's M1: through the apex, down and up the axis, at 30° and 1e-15 off the axis: one crossing each
    [InlineData(0.0, 0.0, 0.0, 0.0, 0.0, -1.0)]
    [InlineData(0.0, 0.0, 0.0, 0.0, 0.0, 1.0)]
    [InlineData(0.0, 0.0, 0.0, 0.5, 0.0, -0.8660254037844386)]
    [InlineData(1e-9, 0.0, 0.0, 0.0, 0.0, -1.0)]
    public void Review_1_M3_kinds_and_sides_near_a_cone_s_apex_are_the_exact_signed_distance_s(double x, double y, double zT, double dx, double dy, double dz)
    {
        Face side = Side(Primitives.Cone(1, 0, 1).Value.Shape, SurfaceKind.Cone);
        var dir = new Direction3D(dx, dy, dz);
        var through = new Point3D(x * T, y * T, 1 + (zT * T));
        var line = new LineCurve3D(new Point3D(through.X - (2 * dir.X), through.Y - (2 * dir.Y), through.Z - (2 * dir.Z)), dir);
        var meetings = Meet(EdgeOf(line, new Interval(0, 4)), side);
        if (zT < 1)
        {
            Assert.NotEmpty(meetings);
        }

        KindReferee(line, meetings, ConeSigned, p => Math.Abs(ConeSigned(p)), front: 1);
    }

    [Fact]
    public void Review_1_M5_many_touches_end_within_the_work_limit_quickly()
    {
        // A cubic wobbling about the tolerance over 10,000 spans: 5,001 touches
        int spans = 10_000, n = spans + 3;
        var poles = Enumerable.Range(0, n).Select(i => new Point3D(-0.9 + (1.8 * i / (n - 1)), 0.1, i % 2 == 0 ? 2.2e-6 : 0.2e-6)).ToArray();
        var knots = Enumerable.Range(0, spans + 1).Select(i => (double)i).ToArray();
        var multiplicities = knots.Select((_, i) => i == 0 || i == spans ? 4 : 1).ToArray();
        Edge edge = EdgeOf(new BSplineCurve3D(poles, knots, multiplicities, 3));
        var clock = Stopwatch.StartNew();
        var result = edge.FindMeetings(Square(1), Options);
        Assert.True(clock.ElapsedMilliseconds < 20_000, $"{clock.ElapsedMilliseconds} ms");
        Assert.True(result.IsSuccess || result.Diagnostics[0].Code == MeasurementDiagnostics.IntersectionUnsettled);
    }

    // A 10 × 10 plate with an ellipse hole (semi-axes 3 and 1.5)
    private static Face EllipseHoled()
    {
        Wire outer = ShapeFactory.Polygon([new Point3D(-5, -5, 0), new Point3D(5, -5, 0), new Point3D(5, 5, 0), new Point3D(-5, 5, 0)], closed: true).Value;
        Wire hole = ShapeFactory.FromEdges([ShapeFactory.FromCurve(new EllipseCurve3D(new Frame3D(new Point3D(0, 0, 0), new Direction3D(0, 0, -1), Direction3D.UnitX), 3, 1.5)).Value]).Value;
        return ShapeFactory.FromWires(outer, [hole]).Value;
    }

    [Theory]
    [InlineData(0.5)]
    [InlineData(1.0)]
    [InlineData(1.05)]
    [InlineData(2.0)]
    public void Review_1_M6_a_crossing_inside_an_edge_s_tube_is_on_the_face_and_not_near_the_tolerance(double gap)
    {
        Face face = EllipseHoled();
        var line = new LineCurve3D(new Point3D(3 + (gap * T), 0, -1), Direction3D.UnitZ);
        var crossing = Assert.Single(Meet(EdgeOf(line, new Interval(0, 2)), face));
        Assert.Equal(MeetingKind.Crossing, crossing.Kind);
        Assert.Equal(0, crossing.Point.Distance, 1e-12);
        Assert.False(crossing.Flags.HasFlag(MeetingFlags.NearTolerance));
    }

    [Fact]
    public void Review_1_S1_a_face_s_own_spline_and_ellipse_edges_and_lines_near_them_settle()
    {
        BSplineCurve3D spline = GeometryOperations.Interpolate([new Point3D(0, 0, 0), new Point3D(1, 1, 0), new Point3D(2, 0.5, 0), new Point3D(3, 1.2, 0), new Point3D(4, 0, 0)]).Value;
        Edge splineEdge = EdgeOf(spline, new Interval(spline.FirstParameter, spline.LastParameter));
        Face bounded = ShapeFactory.FromWire(ShapeFactory.FromEdges([splineEdge, ShapeFactory.Line(new Point3D(4, 0, 0), new Point3D(0, 0, 0)).Value]).Value).Value;
        foreach (double tol in new[] { 1e-6, 1e-7 })
        {
            foreach (Edge own in bounded.AllEdges())
            {
                var stretch = Assert.Single(Meet(own, bounded, new MeetingOptions { Tolerance = tol }));
                Assert.Equal(MeetingKind.Stretch, stretch.Kind);
                Assert.True(stretch.Flags.HasFlag(MeetingFlags.OnBoundary));
            }
        }

        // Beside the spline at the point (1, 1): within T it meets the boundary, beyond 1.1T nothing
        Assert.Single(Meet(EdgeOf(new LineCurve3D(new Point3D(1, 1 + (0.5 * T), -1), Direction3D.UnitZ), new Interval(0, 2)), bounded));
        Assert.Empty(Meet(EdgeOf(new LineCurve3D(new Point3D(1, 1 + (2 * T), -1), Direction3D.UnitZ), new Interval(0, 2)), bounded));
        Assert.Single(Meet(EdgeOf(new LineCurve3D(new Point3D(0.5, -1, 0), Direction3D.UnitY), new Interval(0, 3)), bounded));

        Face holed = EllipseHoled();
        Edge ellipse = holed.AllEdges().First(e => e.TryGetCurve(out Curve3D? c, out _) && c is EllipseCurve3D or TrimmedCurve3D);
        Assert.Equal(MeetingKind.Stretch, Assert.Single(Meet(ellipse, holed)).Kind);
        // A line in the plate's plane through the hole: two stretches, the hole between them
        var across = Meet(EdgeOf(new LineCurve3D(new Point3D(-6, 0.3, 0), Direction3D.UnitX), new Interval(0, 12)), holed);
        Assert.Equal(2, across.Length);
        Assert.All(across, m => Assert.Equal(0, m.Point.Distance, 1e-12));
    }

    [Theory]
    [InlineData(1e-6)]
    [InlineData(1e-7)]
    public void Review_1_S2_coordinates_far_from_the_origin_settle(double tol)
    {
        var o = new Point3D(1e6, 7e5, -4e5);
        Face face = ShapeFactory.FromSurface(new PlaneSurface(o, Direction3D.UnitZ), (new Interval(-1, 1), new Interval(-1, 1)), checkResult: true).Value;
        var circle = new CircleCurve3D(new Frame3D(new Point3D(o.X, o.Y, o.Z + 0.5 + (0.5 * tol)), Direction3D.UnitY, Direction3D.UnitX), 0.5);
        // The circle's run within the band is about 2√(R·T) long, a stretch at the default length
        var options = new MeetingOptions { Tolerance = tol, StretchLength = 1 };
        var touch = Assert.Single(Meet(EdgeOf(circle), face, options));
        Assert.Equal(MeetingKind.Touch, touch.Kind);
        Assert.Equal(FaceSide.Front, touch.Side);
        var line = new LineCurve3D(new Point3D(o.X + 0.2, o.Y + 0.1, o.Z - 1), new Direction3D(0.1, 0.2, 1));
        var crossing = Assert.Single(Meet(EdgeOf(line, new Interval(0, 2)), face, options));
        Assert.Equal(MeetingKind.Crossing, crossing.Kind);
        Face torus = Side(Primitives.Torus(1, 0.25, new Frame3D(o, Direction3D.UnitZ, Direction3D.UnitX)).Value.Shape, SurfaceKind.Torus);
        var grazing = Assert.Single(Meet(EdgeOf(new LineCurve3D(new Point3D(o.X + 1, o.Y - 2, o.Z + 0.25 + (0.5 * tol)), Direction3D.UnitY), new Interval(0, 4)), torus, options));
        Assert.Equal(FaceSide.Front, grazing.Side);
    }

    [Theory]
    [InlineData(0.0, 0.0, -1.0)]
    [InlineData(0.0, 0.0, 1.0)]
    [InlineData(0.0, 0.5, -0.8660254037844386)]
    public void Review_2_M1_a_line_through_a_cone_s_apex_crosses_once_with_no_warning(double dx, double dy, double dz)
    {
        Face side = Side(Primitives.Cone(1, 0, 1).Value.Shape, SurfaceKind.Cone);
        var dir = new Direction3D(dx, dy, dz);
        var line = new LineCurve3D(new Point3D(-1.5 * dir.X, -1.5 * dir.Y, 1 - (1.5 * dir.Z)), dir);
        var result = EdgeOf(line, new Interval(0, 2.5)).FindMeetings(side, Options);
        var crossing = Assert.Single(result.Value);
        Assert.Equal(MeetingKind.Crossing, crossing.Kind);
        Assert.Empty(result.Diagnostics);
        // The side it goes to: down the axis or slanting down into the cone's inside is the back, up out of it the front
        Assert.Equal(dz < 0 ? FaceSide.Back : FaceSide.Front, crossing.Side);
        KindReferee(line, result.Value, ConeSigned, p => Math.Abs(ConeSigned(p)), front: 1);
    }

    [Theory]
    [InlineData(1.035)]
    [InlineData(1.02)]
    [InlineData(0.5)]
    public void Review_2_M2_the_nearest_place_lies_in_its_run_and_beyond_the_tolerance_is_flagged(double gap)
    {
        Face square = ShapeFactory.FromSurface(new PlaneSurface(new Point3D(0, 0, 0), Direction3D.UnitZ), (new Interval(-1, 1), new Interval(-1, 1)), checkResult: true).Value;
        var line = new LineCurve3D(new Point3D(1 + (gap * T), -2, 0), Direction3D.UnitY);
        foreach (EdgeFaceMeeting m in Meet(EdgeOf(line, new Interval(0, 4)), square))
        {
            Assert.InRange(m.Point.Parameter, m.Start.Parameter, m.End.Parameter);
            Assert.Equal(gap * T, m.Point.Distance, 1e-12);
            Assert.Equal(gap > 1, m.Flags.HasFlag(MeetingFlags.NearTolerance));
        }
    }

    [Theory]
    [InlineData(5e-8)]
    [InlineData(9e-8)]
    public void Review_2_M3_within_an_edge_s_own_tolerance_the_distance_is_the_true_one(double gap)
    {
        // The square's edges carry 1e-7; asked at 1e-9, a meeting 50 to 90 T beside an edge is that far from the face
        Face square = ShapeFactory.FromSurface(new PlaneSurface(new Point3D(0, 0, 0), Direction3D.UnitZ), (new Interval(-1, 1), new Interval(-1, 1)), checkResult: true).Value;
        var options = new MeetingOptions { Tolerance = 1e-9 };
        var vertical = Assert.Single(Meet(EdgeOf(new LineCurve3D(new Point3D(1 + gap, 0.2, -1), Direction3D.UnitZ), new Interval(0, 2)), square, options));
        Assert.True(vertical.Flags.HasFlag(MeetingFlags.OnBoundary));
        Assert.True(vertical.Flags.HasFlag(MeetingFlags.NearTolerance));
        Assert.Equal(gap, vertical.Point.Distance, 1e-12);
        var along = Assert.Single(Meet(EdgeOf(new LineCurve3D(new Point3D(1 + gap, -2, 0), Direction3D.UnitY), new Interval(0, 4)), square, options));
        Assert.True(along.Flags.HasFlag(MeetingFlags.NearTolerance));
        Assert.Equal(gap, along.Point.Distance, 1e-12);
    }

    [Fact]
    public void The_depth_limit_is_named_as_such()
    {
        // Coordinates 2.3e7 at T = 1e-6, past the envelope where every case decides, and this one can't be told apart
        double off = 3e13 * 1e-6 / Math.Sqrt(1.65);
        var o = new Point3D(off, off * 0.7, -off * 0.4);
        Face square = ShapeFactory.FromSurface(new PlaneSurface(o, Direction3D.UnitZ), (new Interval(-1, 1), new Interval(-1, 1)), checkResult: true).Value;
        var line = new LineCurve3D(new Point3D(o.X + 0.2, o.Y + 0.3, o.Z - 1), new Direction3D(0.3, 0.1, 1));
        var result = EdgeOf(line, new Interval(0, 2)).FindMeetings(square, Options);
        Assert.False(result.IsSuccess);
        Assert.Equal(MeasurementDiagnostics.IntersectionUnsettled, result.Diagnostics[0].Code);
        Assert.Contains("depth limit", result.Diagnostics[0].Message);
        Assert.Contains("coordinates up to", result.Diagnostics[0].Message);
    }

    [Theory]
    [InlineData(1e-17, "an edge or curve 4 long")]
    [InlineData(1e-15, "an edge or curve 4 long")]
    public void Review_2_S2_past_what_doubles_decide_the_depth_limit_names_the_cause(double tolerance, string cause)
    {
        var line = new LineCurve3D(new Point3D(-2, 0.2, 0.3), Direction3D.UnitX);
        var clock = Stopwatch.StartNew();
        var result = EdgeOf(line, new Interval(0, 4)).FindMeetings(Side(Primitives.Sphere(1).Value.Shape, SurfaceKind.Sphere), new MeetingOptions { Tolerance = tolerance });
        Assert.True(clock.Elapsed.TotalSeconds < 5, $"{clock.Elapsed.TotalSeconds} s");
        Assert.False(result.IsSuccess);
        Assert.Equal(MeasurementDiagnostics.IntersectionUnsettled, result.Diagnostics[0].Code);
        Assert.Contains("depth limit", result.Diagnostics[0].Message);
        Assert.Contains(cause, result.Diagnostics[0].Message);
        Assert.True(result.Diagnostics[0].TryGetValue("needed", out double needed) && needed > tolerance);
    }

    [Fact]
    public void Review_2_S2_an_object_too_long_for_the_tolerance_names_its_length_and_easy_ones_decide()
    {
        // A square 3e6 across at 1e-6 is past what doubles decide: the depth limit names the length; one 2e5 across decides
        Face big = Square(1.5e6);
        var past = EdgeOf(new LineCurve3D(new Point3D(0.3e6, 0.45e6, -1.5e6), new Direction3D(0.3, 0.1, 1)), new Interval(0, 3e6)).FindMeetings(big, Options);
        Assert.False(past.IsSuccess);
        Assert.Contains("depth limit", past.Diagnostics[0].Message);
        Assert.Contains("an edge or curve", past.Diagnostics[0].Message);
        Assert.True(past.Diagnostics[0].TryGetValue("needed", out double needed) && needed > T && needed < 10 * T);
        Face within = Square(1e5);
        Assert.Single(Meet(EdgeOf(new LineCurve3D(new Point3D(0.2e5, 0.3e5, -1e5), new Direction3D(0.3, 0.1, 1)), new Interval(0, 2e5)), within));
        // At coordinates 1.5e13 T the far square decides
        double off = 1.5e13 * T;
        Face far = ShapeFactory.FromSurface(new PlaneSurface(new Point3D(off, 0, 0), Direction3D.UnitZ), (new Interval(-1, 1), new Interval(-1, 1)), checkResult: true).Value;
        Assert.Single(Meet(EdgeOf(new LineCurve3D(new Point3D(off + 0.2, 0.3, -1), new Direction3D(0.3, 0.1, 1)), new Interval(0, 2)), far));
        // Past the envelope, an easy case still decides (no up-front refusal): a circle hovering 0.5T over a square at 1e14 T
        double off2 = 1e14 * T;
        Face farther = ShapeFactory.FromSurface(new PlaneSurface(new Point3D(off2, 0, 0), Direction3D.UnitZ), (new Interval(-1, 1), new Interval(-1, 1)), checkResult: true).Value;
        Edge hover = EdgeOf(new CircleCurve3D(new Frame3D(new Point3D(off2, 0, 0.5 * T), Direction3D.UnitZ, Direction3D.UnitX), 0.5), new Interval(0, 2 * Math.PI));
        var hovering = hover.FindMeetings(farther, Options);
        Assert.True(hovering.IsSuccess, hovering.Diagnostics.FirstOrDefault()?.Message);
        Assert.Single(hovering.Value);
    }

    [Fact]
    public void Review_2_S1_a_face_of_many_holes_is_read_once_and_a_crossing_is_quick()
    {
        // 2,500 holes: each edge and vertex read once by sets, the reading counted, and the tubes indexed
        int k = 50;
        var outer = ShapeFactory.Polygon([new Point3D(0, 0, 0), new Point3D(k, 0, 0), new Point3D(k, k, 0), new Point3D(0, k, 0)], closed: true).Value;
        var holes = new List<Wire>();
        for (int i = 0; i < k; i++)
        {
            for (int j = 0; j < k; j++)
            {
                holes.Add(ShapeFactory.FromEdges([ShapeFactory.FromCurve(new CircleCurve3D(new Frame3D(new Point3D(i + 0.5, j + 0.5, 0), new Direction3D(0, 0, -1), Direction3D.UnitX), 0.3)).Value]).Value);
            }
        }

        Face plate = ShapeFactory.FromWires(outer, holes, checkResult: false).Value;
        Edge through = EdgeOf(new LineCurve3D(new Point3D(0.05, 0.05, -1), Direction3D.UnitZ), new Interval(0, 2));
        Assert.Single(Meet(through, plate));
        var clock = Stopwatch.StartNew();
        Assert.Single(Meet(through, plate));
        Assert.True(clock.Elapsed.TotalSeconds < 2, $"{clock.Elapsed.TotalSeconds} s");
        // A line across a row of holes, just past one hole's rim: its meetings beside the rim, and each tube visit counted
        Edge row = EdgeOf(new LineCurve3D(new Point3D(-0.5, 0.5, 0.3 * T), Direction3D.UnitX), new Interval(0, k + 1));
        var meetings = Meet(row, plate);
        Assert.Equal(k + 1, meetings.Length);
        Assert.All(meetings, m => Assert.Equal(MeetingKind.Stretch, m.Kind));
        // The reading alone is past a work limit of a few units: unsettled, loud, and saying so
        var starved = through.FindMeetings(plate, Options with { WorkLimit = 100 });
        Assert.False(starved.IsSuccess);
        Assert.Contains("reading the face", starved.Diagnostics[0].Message);
        Assert.Contains("raising MeetingOptions.WorkLimit may let it answer", starved.Diagnostics[0].Message);
        // Review 3's S1: a limit that covers the reading (about 22,500 units here) and the classifier's making (5,000) but
        // not the 51 runs fails in the face, saying a larger limit may answer, and the default answers (the runs need
        // about 39,000; decision 3341)
        var tight = row.FindMeetings(plate, Options with { WorkLimit = 32_000 });
        Assert.False(tight.IsSuccess);
        Assert.Contains("near the edge curve's parameter", tight.Diagnostics[0].Message);
        Assert.Contains("raising MeetingOptions.WorkLimit may let it answer", tight.Diagnostics[0].Message);
    }

    // A k × k plate with a round hole of radius 0.3 in each unit square
    private static Face Perforated(int k)
    {
        var outer = ShapeFactory.Polygon([new Point3D(0, 0, 0), new Point3D(k, 0, 0), new Point3D(k, k, 0), new Point3D(0, k, 0)], closed: true).Value;
        var holes = new List<Wire>();
        for (int i = 0; i < k; i++)
        {
            for (int j = 0; j < k; j++)
            {
                holes.Add(ShapeFactory.FromEdges([ShapeFactory.FromCurve(new CircleCurve3D(new Frame3D(new Point3D(i + 0.5, j + 0.5, 0), new Direction3D(0, 0, -1), Direction3D.UnitX), 0.3)).Value]).Value);
            }
        }

        return ShapeFactory.FromWires(outer, holes, checkResult: false).Value;
    }

    [Fact]
    public void Poffast_wobbles_over_plates_of_thousands_of_holes_answer_under_the_default_limit()
    {
        // Review 3's S1 rows, unsettled under the default limit while each classifier call counted a third of the face's
        // edges: the classifier's trees make a call a few microseconds and its count follows that (decision 3340). A
        // B-spline wobbling 0.2T to 2.2T over the bottom strip between the holes: one run in the face for every two spans
        // Each plate's tight limit is past its reading and the classifier's making (about 54,000 and 110,000 units) and
        // short of its runs (about 77,000 and 133,000)
        foreach (var (k, spans, tightLimit) in new[] { (70, 4000, 64_000), (100, 2000, 121_000) })
        {
            Face plate = Perforated(k);
            var poles = Enumerable.Range(0, spans + 3).Select(i => new Point3D(0.02 + ((k - 0.04) * i / (spans + 2)), 0.02, i % 2 == 0 ? 2.2 * T : 0.2 * T)).ToArray();
            var knots = Enumerable.Range(0, spans + 1).Select(i => (double)i).ToArray();
            var multiplicities = knots.Select((_, i) => i == 0 || i == spans ? 4 : 1).ToArray();
            Edge wobble = EdgeOf(new BSplineCurve3D(poles, knots, multiplicities, 3), new Interval(0, spans));
            var clock = Stopwatch.StartNew();
            var meetings = Meet(wobble, plate);
            Assert.Equal((spans / 2) + 1, meetings.Length);
            Assert.True(clock.Elapsed.TotalSeconds < 20, $"{k * k} holes: {clock.Elapsed.TotalSeconds} s");
            // Still bounded: a limit past the reading but short of the runs is unsettled, and says a larger one may answer
            var tight = wobble.FindMeetings(plate, Options with { WorkLimit = tightLimit });
            Assert.False(tight.IsSuccess);
            Assert.Equal(MeasurementDiagnostics.IntersectionUnsettled, tight.Diagnostics[0].Code);
            Assert.Contains("near the edge curve's parameter", tight.Diagnostics[0].Message);
            Assert.Contains("raising MeetingOptions.WorkLimit may let it answer", tight.Diagnostics[0].Message);
        }
    }

    [Fact]
    public void Review_1_S5_strictly_a_run_within_an_edge_s_own_larger_tolerance_is_undecided()
    {
        Face a = ShapeFactory.FromSurface(new PlaneSurface(new Point3D(0, 0, 0), Direction3D.UnitZ), (new Interval(0, 1), new Interval(0, 1)), checkResult: true).Value;
        Face b = ShapeFactory.FromSurface(new PlaneSurface(new Point3D(0, 0, 0), Direction3D.UnitZ), (new Interval(1.00004, 2), new Interval(0, 1)), checkResult: true).Value;
        Shape sewn = HealingOperations.Sew([a, b], new SewOptions { Tolerance = 1e-4 }).Value.Shape;
        Face left = sewn.AllFaces().OrderBy(f => f.CenterOfArea().Value.X).First();
        Assert.Contains(left.AllEdges(), e => e.Tolerance > 1e-5);
        Edge along = EdgeOf(new LineCurve3D(new Point3D(1.00001, -0.5, 0), Direction3D.UnitY), new Interval(0, 2));
        var strict = along.FindMeetings(left, Options with { CountEdgeTolerances = false });
        Assert.False(strict.IsSuccess);
        Assert.Equal(MeasurementDiagnostics.IntersectionUndecided, strict.Diagnostics[0].Code);
        var counted = Assert.Single(Meet(along, left));
        Assert.True(counted.Flags.HasFlag(MeetingFlags.OnBoundary));
    }

    [Fact]
    public void Review_1_N6_a_seam_cuts_but_doesn_t_bound()
    {
        Face side = CylinderSide(1, 2);
        Edge graze = EdgeOf(new LineCurve3D(new Point3D(1 + (0.5 * T), -2, 0.7), Direction3D.UnitY), new Interval(0, 4));
        var meeting = Assert.Single(Meet(graze, side));
        Assert.False(meeting.Flags.HasFlag(MeetingFlags.OnBoundary));
    }

    [Fact]
    public void Kinds_sides_and_flags_agree_with_the_exact_signed_distance_across_the_sweep()
    {
        // Lines, an ellipse, a parabola and a spline against the square, grazing at fractions of T and crossing (S6)
        var curves = new List<(Curve3D Curve, double A, double B)>
        {
            (new LineCurve3D(new Point3D(-0.3, 0.1, -0.5), new Direction3D(0.6, 0.1, 1)), 0, 1.2),
            (new EllipseCurve3D(new Frame3D(new Point3D(0.1, 0, 0.2), new Direction3D(0, 1, 0.3), Direction3D.UnitX), 0.7, 0.4), 0, 2 * Math.PI),
            (new ParabolaCurve3D(new Frame3D(new Point3D(0, 0, -0.1), Direction3D.UnitY, Direction3D.UnitZ), 0.5), -1, 1),
            (GeometryOperations.Interpolate([new Point3D(-0.8, -0.5, -0.3), new Point3D(-0.2, 0, 0.4), new Point3D(0.3, 0.2, -0.2), new Point3D(0.8, 0.6, 0.3)]).Value, 0, 1),
        };
        foreach (double gap in new[] { -0.5, 0.5, 0.99, 1.05 })
        {
            curves.Add((new CircleCurve3D(new Frame3D(new Point3D(0, 0, 0.5 + (gap * T)), Direction3D.UnitY, Direction3D.UnitX), 0.5), 0, 2 * Math.PI));
            curves.Add((new CircleCurve3D(new Frame3D(new Point3D(0, 0, -0.5 - (gap * T)), Direction3D.UnitY, Direction3D.UnitX), 0.5), 0, 2 * Math.PI));
        }

        Face face = Square(1);
        foreach (var (curve, a0, b0) in curves)
        {
            double a = curve is BSplineCurve3D s ? s.FirstParameter : a0, b = curve is BSplineCurve3D t ? t.LastParameter : b0;
            var meetings = Meet(EdgeOf(curve, new Interval(a, b)), face);
            Referee(curve, a, b, meetings, p => PlaneDistance(p, 1), samples: 100_000);
            KindReferee(curve, meetings, p => p.Z, p => PlaneDistance(p, 1));
        }
    }

    // ---- Freeform faces and offset curves (decisions 3230 and 3231)

    private static BSplineSurface Wave()
    {
        const int n = 9;
        var points = new Point3D[n * n];
        for (int i = 0; i < n; i++)
        {
            for (int j = 0; j < n; j++)
            {
                double x = -1 + (2.0 * i / (n - 1)), y = -1 + (2.0 * j / (n - 1));
                points[(i * n) + j] = new Point3D(x, y, 0.3 * Math.Sin(1.3 * x) * Math.Cos(0.9 * y));
            }
        }

        return GeometryOperations.Approximate(new Grid<Point3D>(points, n, n)).Value;
    }

    private static Face Natural(Surface surface, double? v0 = null, double? v1 = null)
    {
        var (u, v) = surface.Bounds;
        return ShapeFactory.FromSurface(surface, (u, new Interval(v0 ?? v.Minimum, v1 ?? v.Maximum)), checkResult: true).Value;
    }

    // The surface's point, unit normal and unit u tangent at (u, v)
    private static (Point3D P, Vector3D N, Vector3D U) Frame(Surface s, double u, double v)
    {
        var d = s.Derivatives(u, v, 1);
        Vector3D n = d.DerivativeU.Cross(d.DerivativeV);
        return (d.Point, n * (1 / n.Magnitude), d.DerivativeU * (1 / d.DerivativeU.Magnitude));
    }

    private static Edge Segment(Point3D a, Vector3D along, double from, double to) =>
        EdgeOf(new LineCurve3D(a, new Direction3D(along.X, along.Y, along.Z)), new Interval(from * along.Magnitude, to * along.Magnitude));

    [Fact]
    public void A_line_crossing_a_spline_face_once_is_one_crossing_within_the_tolerance()
    {
        BSplineSurface wave = Wave();
        Face face = Natural(wave);
        var (u, v) = wave.Bounds;
        var (p, n, t) = Frame(wave, u.Minimum + (0.37 * (u.Maximum - u.Minimum)), v.Minimum + (0.41 * (v.Maximum - v.Minimum)));
        var meetings = Meet(Segment(p, (n * 0.6) + (t * 0.8), -0.5, 0.5), face);
        var crossing = Assert.Single(meetings);
        Assert.Equal(MeetingKind.Crossing, crossing.Kind);
        Assert.True(crossing.Point.Distance <= T);
        Assert.True(crossing.Point.Point.DistanceTo(p) < 1e-5);
    }

    // Review 4's S1: a curve lying within T of a tilted flat freeform face, out through its border, was refused at the
    // depth limit (no direction parted the border's cell from the curve just past it, in its own plane)
    [Fact]
    public void A_line_lying_in_a_tilted_flat_spline_face_and_leaving_it_is_one_stretch()
    {
        var e1 = new Vector3D(1, 0, 0.2);
        e1 *= 1 / e1.Magnitude;
        Vector3D normal = e1.Cross(new Vector3D(0, 1, -0.3));
        normal *= 1 / normal.Magnitude;
        Vector3D e2 = normal.Cross(e1);
        Point3D At(double x, double y, double z) => Point3D.Origin + (e1 * x) + (e2 * y) + (normal * z);
        var poles = new Point3D[16];
        for (int i = 0; i < 4; i++)
        {
            for (int j = 0; j < 4; j++)
            {
                poles[(i * 4) + j] = At(-1 + (2.0 * i / 3), -1 + (2.0 * j / 3), 0);
            }
        }

        Face face = Natural(new BezierSurface(new Grid<Point3D>(poles, 4, 4)));
        foreach (double z in new[] { 0, 0.5 * T, -0.99 * T })
        {
            Point3D start = At(-2, 0.1, z), end = At(2, 0.1, z);
            var result = EdgeOf(new LineCurve3D(start, new Direction3D(end.X - start.X, end.Y - start.Y, end.Z - start.Z)), new Interval(0, 4)).FindMeetings(face, Options);
            Assert.True(result.IsSuccess, string.Join("; ", result.Diagnostics.Select(d => d.Message)));
            var stretch = Assert.Single(result.Value);
            Assert.Equal(MeetingKind.Stretch, stretch.Kind);
            Assert.Equal(1, stretch.Start.Parameter, 1e-3);
            Assert.Equal(3, stretch.End.Parameter, 1e-3);
        }
    }

    [Fact]
    public void A_rational_Bezier_face_is_crossed_once_and_a_graze_beyond_the_tolerance_misses_it()
    {
        var poles = new Point3D[16];
        var weights = new double[16];
        for (int i = 0; i < 4; i++)
        {
            for (int j = 0; j < 4; j++)
            {
                double x = -1 + (2.0 * i / 3), y = -1 + (2.0 * j / 3);
                poles[(i * 4) + j] = new Point3D(x, y, 0.4 * Math.Sin((1.7 * x) + 0.5) * Math.Cos(1.1 * y));
                weights[(i * 4) + j] = 1 + (0.5 * Math.Sin(i + (2 * j)));
            }
        }

        var patch = new BezierSurface(new Grid<Point3D>(poles, 4, 4), new Grid<double>(weights, 4, 4));
        Face face = Natural(patch);
        var (p, n, t) = Frame(patch, 0.37, 0.41);
        var crossing = Assert.Single(Meet(Segment(p, (n * 0.6) + (t * 0.8), -0.5, 0.5), face));
        Assert.Equal(MeetingKind.Crossing, crossing.Kind);
        Assert.True(crossing.Point.Point.DistanceTo(p) < 1e-5);
        // Along the tangent, 2T off on the side the surface bends away from: nothing
        var d2 = patch.Derivatives(0.37, 0.41, 2);
        Vector3D away = d2.DerivativeUU.Dot(n) > 0 ? n * -1 : n;
        Assert.Empty(Meet(Segment(p + (away * (2 * T)), t, -0.3, 0.3), face));
    }

    [Theory]
    [InlineData(0.5, true)]
    [InlineData(0.99, true)]
    [InlineData(1.2, false)]
    [InlineData(2, false)]
    public void A_line_along_an_extrusion_at_a_fraction_of_the_tolerance_is_a_stretch_or_nothing(double gap, bool met)
    {
        var profile = new Point3D[7];
        for (int k = 0; k < 7; k++)
        {
            double x = -1 + (k / 3.0);
            profile[k] = new Point3D(x, 0.3 * Math.Sin(2 * x), 0);
        }

        var surface = new ExtrusionSurface(GeometryOperations.Interpolate(profile).Value, Direction3D.UnitZ);
        Face face = Natural(surface, 0, 2);
        var (p, n, _) = Frame(surface, surface.Bounds.U.Minimum + (0.4 * surface.Bounds.U.Length), 1);
        var meetings = Meet(Segment(p + (n * (gap * T)), Vector3D.UnitZ, -0.5, 0.5), face);
        if (met)
        {
            var stretch = Assert.Single(meetings);
            Assert.Equal(MeetingKind.Stretch, stretch.Kind);
            Assert.Equal(gap * T, stretch.Point.Distance, 0.01 * T);
        }
        else
        {
            Assert.Empty(meetings);
        }
    }

    [Fact]
    public void A_chord_of_a_surface_of_revolution_across_its_seam_crosses_twice_and_its_pole_once()
    {
        var points = new Point3D[6];
        for (int k = 0; k < 6; k++)
        {
            double z = -1 + (k / 2.5);
            points[k] = new Point3D(1 + (0.3 * Math.Sin(2 * z)), 0, z);
        }

        var vase = new RevolutionSurface(GeometryOperations.Interpolate(points).Value, new Axis3D(Point3D.Origin, Direction3D.UnitZ));
        var meetings = Meet(EdgeOf(new LineCurve3D(new Point3D(0.5, -3, 0.1), Direction3D.UnitY), new Interval(0, 6)), Natural(vase));
        Assert.Equal(2, meetings.Length);
        Assert.All(meetings, m => Assert.Equal(MeetingKind.Crossing, m.Kind));

        var dome = new Point3D[6];
        for (int k = 0; k < 6; k++)
        {
            double a = Math.PI / 2 * k / 5;
            dome[k] = new Point3D(Math.Sin(a) * (1 + (0.1 * Math.Sin(3 * a))), 0, Math.Cos(a));
        }

        var cap = new RevolutionSurface(GeometryOperations.Interpolate(dome).Value, new Axis3D(Point3D.Origin, Direction3D.UnitZ));
        var result = EdgeOf(new LineCurve3D(new Point3D(0, 0, 0.5), Direction3D.UnitZ), new Interval(0, 1)).FindMeetings(Natural(cap), Options);
        Assert.True(result.IsSuccess, string.Join("; ", result.Diagnostics.Select(d => d.Message)));
        var pole = Assert.Single(result.Value);
        Assert.Equal(MeetingKind.Crossing, pole.Kind);
        Assert.Empty(result.Diagnostics);
    }

    [Fact]
    public void An_offset_face_is_crossed_where_its_basis_is_left_at_the_offset()
    {
        BSplineSurface wave = Wave();
        var offset = new OffsetSurface(wave, 0.2);
        var meetings = Meet(EdgeOf(new LineCurve3D(new Point3D(0.1, 0.2, -1), Direction3D.UnitZ), new Interval(0, 2)), Natural(offset));
        var crossing = Assert.Single(meetings);
        Assert.Equal(MeetingKind.Crossing, crossing.Kind);
        // On the basis's normal 0.2 away: its distance from the basis is 0.2
        var basis = EdgeOf(new LineCurve3D(new Point3D(0.1, 0.2, -1), Direction3D.UnitZ), new Interval(0, 2)).FindMeetings(Natural(wave), Options).Value;
        Assert.True(crossing.Point.Point.Z > Assert.Single(basis).Point.Point.Z + 0.15);
    }

    [Fact]
    public void A_trimmed_spline_face_is_met_inside_its_boundary_and_not_outside()
    {
        BSplineSurface wave = Wave();
        var (u, v) = wave.Bounds;
        double cu = (u.Minimum + u.Maximum) / 2, cv = (v.Minimum + v.Maximum) / 2, r = 0.3 * Math.Min(u.Length, v.Length);
        Edge rim = ShapeFactory.FromCurve(new CircleCurve2D(new Axis2D(new Point2D(cu, cv), Direction2D.UnitX), r), wave).Value;
        Face disk = ShapeFactory.FromSurface(wave, null, ShapeFactory.FromEdges([rim]).Value, null, checkResult: false).Value;
        var (inside, ni, _) = Frame(wave, cu, cv);
        Assert.Single(Meet(Segment(inside, ni, -0.3, 0.3), disk));
        var (outside, no, _) = Frame(wave, cu + (1.4 * r), cv);
        Assert.Empty(Meet(Segment(outside, no, -0.3, 0.3), disk));
    }

    // At 1e4 a short part's own poles would turn its offset's normal by their rounding times the offset (a crossing read
    // as a touch, others missed): the normals come from the whole basis piece
    [Theory]
    [InlineData(1)]
    [InlineData(1e4)]
    public void An_offset_curve_crosses_a_plane_where_the_exact_offset_does(double scale)
    {
        // The offset of a wave in the xy plane, by 0.05 in the plane, against the plane x = 0.3 (all times the scale)
        var points = new Point3D[7];
        for (int k = 0; k < 7; k++)
        {
            double x = -1 + (k / 3.0);
            points[k] = new Point3D(x * scale, 0.3 * Math.Sin(3 * x) * scale, 0);
        }

        BSplineCurve3D basis = GeometryOperations.Interpolate(points).Value;
        var curve = new OffsetCurve3D(basis, 0.05 * scale, Direction3D.UnitZ);
        double x0 = 0.3 * scale;
        Face plane = ShapeFactory.FromSurface(new PlaneSurface(new Point3D(x0, 0, 0), Direction3D.UnitX), (new Interval(-2 * scale, 2 * scale), new Interval(-2 * scale, 2 * scale)), checkResult: true).Value;
        var meetings = Meet(EdgeOf(curve, new Interval(basis.FirstParameter, basis.LastParameter)), plane);
        var crossing = Assert.Single(meetings);
        Assert.Equal(MeetingKind.Crossing, crossing.Kind);
        Assert.True(Math.Abs(crossing.Point.Point.X - x0) <= T);
        Assert.True(Math.Abs(curve.Evaluate(crossing.Point.Parameter).X - x0) <= T);
    }

    // A NURBS sphere: the tensor product of a circle (u) and a semicircle (v), its poles at v's ends
    private static BSplineSurface NurbsSphere(Point3D c, double r)
    {
        double h = Math.Sqrt(0.5);
        double[] cx = [1, 1, 0, -1, -1, -1, 0, 1, 1], cy = [0, 1, 1, 1, 0, -1, -1, -1, 0];
        double[] rr = [0, 1, 1, 1, 0], zz = [-1, -1, 0, 1, 1], wv = [1, h, 1, h, 1];
        var poles = new Point3D[9 * 5];
        var weights = new double[9 * 5];
        for (int i = 0; i < 9; i++)
        {
            for (int j = 0; j < 5; j++)
            {
                poles[(i * 5) + j] = new Point3D(c.X + (cx[i] * rr[j] * r), c.Y + (cy[i] * rr[j] * r), c.Z + (zz[j] * r));
                weights[(i * 5) + j] = (i % 2 == 0 ? 1 : h) * wv[j];
            }
        }

        return new BSplineSurface(new Grid<Point3D>(poles, 9, 5), [0, 0.25, 0.5, 0.75, 1], [0, 0.5, 1], [3, 2, 2, 2, 3], [3, 2, 3], 2, 2, false, false, new Grid<double>(weights, 9, 5));
    }

    // Review 5's M1: a line through a NURBS sphere's pole at 85° from its normal crosses once; every piece there was read by
    // its ends alone, and those alike went unrecorded, so the walk's last sign stayed the first and the crossing came back
    // as a touch that may be two, on the wrong side
    [Fact]
    public void A_steep_line_through_a_NURBS_sphere_s_pole_crosses_it_once()
    {
        const double r = 1e4;
        BSplineSurface sphere = NurbsSphere(new Point3D(0.1 * r, -0.2 * r, 0.05 * r), r);
        var (bu, bv) = sphere.Bounds;
        double u = (bu.Minimum + bu.Maximum) / 2;
        Point3D pole = sphere.Evaluate(u, bv.Maximum);
        var d1 = sphere.Derivatives(u, bv.Maximum - (1e-4 * bv.Length), 1);
        Vector3D a = d1.DerivativeU.Cross(d1.DerivativeV);
        a *= 1 / a.Magnitude;
        Vector3D q1 = (Math.Abs(a.X) < 0.9 ? Vector3D.UnitX : Vector3D.UnitY).Cross(a);
        q1 *= 1 / q1.Magnitude;
        Vector3D q2 = a.Cross(q1);
        double th = 85 * Math.PI / 180, az = 10 * Math.PI / 180;
        Vector3D d = (a * Math.Cos(th)) + (((q1 * Math.Cos(az)) + (q2 * Math.Sin(az))) * Math.Sin(th));
        d *= 1 / d.Magnitude;
        var result = EdgeOf(new LineCurve3D(pole + (d * -200), new Direction3D(d.X, d.Y, d.Z)), new Interval(0, 400)).FindMeetings(Natural(sphere), Options);
        Assert.True(result.IsSuccess, string.Join("; ", result.Diagnostics.Select(x => x.Message)));
        var crossing = Assert.Single(result.Value);
        Assert.Equal(MeetingKind.Crossing, crossing.Kind);
        Assert.False(crossing.Flags.HasFlag(MeetingFlags.MayBeTwoCrossings));
        Assert.True(crossing.Point.Point.DistanceTo(pole) < 1e-3);
    }

    // Review 4's pole fix in Signed: down a dome's axis far from the origin, the normal at the pole is noise, and the
    // crossing there was read as a touch
    [Fact]
    public void A_line_down_a_dome_s_axis_far_from_the_origin_crosses_it_once()
    {
        var o = new Point3D(1e5, 7e4, -4e4);
        var dome = new Point3D[6];
        for (int k = 0; k < 6; k++)
        {
            double a = Math.PI / 2 * k / 5;
            dome[k] = new Point3D(o.X + (Math.Sin(a) * (1 + (0.1 * Math.Sin(3 * a)))), o.Y, o.Z + Math.Cos(a));
        }

        var cap = new RevolutionSurface(GeometryOperations.Interpolate(dome).Value, new Axis3D(o, Direction3D.UnitZ));
        Point3D top = cap.Evaluate(0, cap.Bounds.V.Minimum);
        var result = EdgeOf(new LineCurve3D(top + new Vector3D(0, 0, -0.5), Direction3D.UnitZ), new Interval(0, 1)).FindMeetings(Natural(cap), Options);
        Assert.True(result.IsSuccess, string.Join("; ", result.Diagnostics.Select(x => x.Message)));
        var crossing = Assert.Single(result.Value);
        Assert.Equal(MeetingKind.Crossing, crossing.Kind);
        Assert.True(crossing.Point.Point.DistanceTo(top) < 1e-5);
    }

    // A cubic profile that turns back on itself, extruded: two sheets about gap apart, joined at a tip near x = 0.5
    private static BezierSurface Taco(double gap)
    {
        double e = gap * 4 / 3;
        Point3D[] profile = [new(-1, 0, 0), new(1.2, 0, 0), new(1.2, 0, e), new(-1, 0, e)];
        var poles = new Point3D[8];
        for (int i = 0; i < 4; i++)
        {
            poles[i * 2] = profile[i] + new Vector3D(0, -1, 0);
            poles[(i * 2) + 1] = profile[i] + new Vector3D(0, 1, 0);
        }

        return new BezierSurface(new Grid<Point3D>(poles, 4, 2));
    }

    // Review 4's S3: on a patch that folds back, a foot kept on the far sheet kept every witness out; it is searched part
    // by part, each one sheet. A line through both sheets crosses each once; one between them, beyond T of both, meets none
    [Theory]
    [InlineData(30)]
    [InlineData(1000)]
    public void A_line_through_a_folded_patch_crosses_each_sheet_and_one_between_them_meets_neither(double gapT)
    {
        BezierSurface taco = Taco(gapT * T);
        Face face = Natural(taco);
        var d = new Vector3D(0.3, 0.05, 1);
        d *= 1 / d.Magnitude;
        var through = EdgeOf(new LineCurve3D(new Point3D(0.2, 0.1, 0.5 * gapT * T) + (d * -0.01), new Direction3D(d.X, d.Y, d.Z)), new Interval(0, 0.02)).FindMeetings(face, Options);
        Assert.True(through.IsSuccess, string.Join("; ", through.Diagnostics.Select(x => x.Message)));
        Assert.Equal(2, through.Value.Length);
        Assert.All(through.Value, m => Assert.Equal(MeetingKind.Crossing, m.Kind));
        Assert.NotEqual(through.Value[0].Side, through.Value[1].Side);

        // Between the sheets (over x from −0.5 to 0, at least a third of the gap from each), along x away from the tip
        var between = EdgeOf(new LineCurve3D(new Point3D(-0.5, 0.1, 0.5 * gapT * T), Direction3D.UnitX), new Interval(0, 0.5)).FindMeetings(face, Options);
        Assert.True(between.IsSuccess, string.Join("; ", between.Diagnostics.Select(x => x.Message)));
        Assert.Empty(between.Value);
    }

    // Review 5's M3: an asymmetric fold (a rational quartic profile, extruded), its tip off the parts' halving lines, so a
    // part at the fourth halving held both sheets and the foot found in it lay on the far one: a line through both sheets
    // near the tip read as one crossing on the wrong side. Parts are halved until one sheet (or smaller than T, when a
    // foot there reads no side and the call is loud): two crossings on opposite sides, or a refusal, never a guess
    // The third: one sheet by its normals' cone, a part near the tip still bends back until its two sides face each other,
    // and a warm foot on the far side, 1419T off, was kept without searching the part again (a crossing read as a touch)
    [Theory]
    [InlineData(1.2862513181223774, 1.5660794956451651, 0.25709480226835923, 5, 1.1417403621276478, 0.4285390689508831, -0.011689358120050028, 1.174168650625888, 0.4272434612524772, 0.011692846775270169)]
    [InlineData(1.2862513181223774, 1.5660794956451651, 0.25709480226835923, 5, 1.1863708305839917, -0.3309094716529743, -0.015695054329605083, 1.2111289840535262, -0.32969284910593205, 0.015698474722685405)]
    [InlineData(1.6450353350700047, 1.2172278658567126, 0.3890106221609798, 30000, 0.9303472928862686, -0.21844248320834825, -0.00027911010825322144, 0.9303429818476732, -0.2185320643994537, 0.021179595370583226)]
    public void A_line_through_both_sheets_near_an_asymmetric_fold_s_tip_crosses_twice_or_is_refused(double w2, double x2, double z2, double epsT, double x0, double y0, double z0, double x1, double y1, double z1)
    {
        double eps = epsT * T;
        double[] px = [-1, x2, x2, 0.8 * x2, -1], pz = [0, 0, z2, 1, 1], pw = [1, w2, 1, 1, 1];
        var poles = new Point3D[10];
        var weights = new double[10];
        for (int i = 0; i < 5; i++)
        {
            for (int j = 0; j < 2; j++)
            {
                poles[(i * 2) + j] = new Point3D(px[i], -1 + (2 * j), pz[i] * eps);
                weights[(i * 2) + j] = pw[i];
            }
        }

        Face face = Natural(new BezierSurface(new Grid<Point3D>(poles, 5, 2), new Grid<double>(weights, 5, 2)));
        var a = new Point3D(x0, y0, z0);
        var d = new Vector3D(x1 - x0, y1 - y0, z1 - z0);
        var result = EdgeOf(new LineCurve3D(a, new Direction3D(d.X, d.Y, d.Z)), new Interval(0, d.Magnitude)).FindMeetings(face, Options);
        if (result.IsSuccess)
        {
            Assert.Equal(2, result.Value.Length);
            Assert.All(result.Value, m => Assert.Equal(MeetingKind.Crossing, m.Kind));
            Assert.NotEqual(result.Value[0].Side, result.Value[1].Side);
        }
        else
        {
            Assert.Contains(result.Diagnostics, x => x.Code == MeasurementDiagnostics.IntersectionUnsettled || x.Code == MeasurementDiagnostics.IntersectionUndecided);
        }
    }

    // Review 6's S1: a line along a sphere's pole normal, 1.05T or 3T beside the pole at size 1e-3 and T 1e-9, crosses the
    // sphere; the foot stalled at the pole and read 1.6 to 3T there, so the crossing came back NearTolerance, beyond the
    // reported set's 1.1T. A crossing away from the face's bounding edges meets the face: never NearTolerance, its
    // distance within the tolerance
    [Theory]
    [InlineData(false, 1.05)]
    [InlineData(false, 3)]
    [InlineData(true, 1.05)]
    [InlineData(true, 3)]
    public void A_crossing_beside_a_NURBS_sphere_s_pole_is_never_near_the_tolerance(bool offset, double besideT)
    {
        const double size = 1e-3, t = 1e-9;
        BSplineSurface sphere = NurbsSphere(new Point3D(0.1 * size, -0.2 * size, 0.05 * size), size);
        Surface surface = offset ? new OffsetSurface(sphere, 0.2 * size) : sphere;
        var (bu, bv) = surface.Bounds;
        double u = (bu.Minimum + bu.Maximum) / 2;
        Point3D pole = surface.Evaluate(u, bv.Maximum);
        var d1 = surface.Derivatives(u, bv.Maximum - (1e-4 * bv.Length), 1);
        Vector3D a = d1.DerivativeU.Cross(d1.DerivativeV);
        a *= 1 / a.Magnitude;
        Vector3D q1 = (Math.Abs(a.X) < 0.9 ? Vector3D.UnitX : Vector3D.UnitY).Cross(a);
        q1 *= 1 / q1.Magnitude;
        Vector3D q2 = a.Cross(q1);
        Face face = Natural(surface);
        var options = new MeetingOptions { Tolerance = t };
        for (int k = 0; k < 12; k++)
        {
            double az = 2 * Math.PI * (k + 0.37) / 12;
            Vector3D beside = (q1 * Math.Cos(az)) + (q2 * Math.Sin(az));
            Point3D start = pole + (beside * (besideT * t)) + (a * (-0.3 * size));
            var result = EdgeOf(new LineCurve3D(start, new Direction3D(a.X, a.Y, a.Z)), new Interval(0, 0.6 * size)).FindMeetings(face, options);
            if (!result.IsSuccess)
            {
                continue;
            }

            Assert.All(result.Value.Where(m => m.Kind == MeetingKind.Crossing), m =>
            {
                if (m.Flags.HasFlag(MeetingFlags.OnBoundary))
                {
                    // By a bounding edge (the offset face's edges meet at its pole) the face may end, so the distance is
                    // that edge's, within its own tolerance (1e-7 here), as the flag says
                    Assert.True(m.Point.Distance <= 1e-7, $"azimuth {k}: {m.Point.Distance / t:G4}T");
                    return;
                }

                Assert.False(m.Flags.HasFlag(MeetingFlags.NearTolerance), $"azimuth {k}: {m.Point.Distance / t:G4}T");
                Assert.True(m.Point.Distance <= 1.1 * t, $"azimuth {k}: {m.Point.Distance / t:G4}T");
            });
        }
    }

    // A ramp wound 1.5 times round the z axis (one Bézier patch, degree 12 along the turn, linear across), rising pitch per
    // radian: every normal within a right angle of the axis, yet it lies over itself
    private static BezierSurface Ramp(double pitch, double inner = 1, double outer = 1.5)
    {
        const int n = 12, m = 400;
        double turn = 3 * Math.PI;
        double Bern(int i, double x)
        {
            double r = 1, c = 1;
            for (int k = 0; k < i; k++)
            {
                r *= x;
            }

            for (int k = 0; k < n - i; k++)
            {
                r *= 1 - x;
            }

            for (int k = 1; k <= i; k++)
            {
                c = c * (n - i + k) / k;
            }

            return r * c;
        }

        // Least squares fit of the circle on [0, 3π]
        double[] Fit(Func<double, double> f)
        {
            var a = new double[n + 1, n + 2];
            for (int i = 0; i <= n; i++)
            {
                for (int k = 0; k < m; k++)
                {
                    double x = k / (m - 1.0), bi = Bern(i, x);
                    for (int j = 0; j <= n; j++)
                    {
                        a[i, j] += bi * Bern(j, x);
                    }

                    a[i, n + 1] += bi * f(turn * x);
                }
            }

            for (int col = 0; col <= n; col++)
            {
                int pivot = col;
                for (int r = col + 1; r <= n; r++)
                {
                    pivot = Math.Abs(a[r, col]) > Math.Abs(a[pivot, col]) ? r : pivot;
                }

                for (int j = 0; j <= n + 1; j++)
                {
                    (a[col, j], a[pivot, j]) = (a[pivot, j], a[col, j]);
                }

                for (int r = 0; r <= n; r++)
                {
                    if (r != col)
                    {
                        double f2 = a[r, col] / a[col, col];
                        for (int j = 0; j <= n + 1; j++)
                        {
                            a[r, j] -= f2 * a[col, j];
                        }
                    }
                }
            }

            return [.. Enumerable.Range(0, n + 1).Select(i => a[i, n + 1] / a[i, i])];
        }

        double[] cx = Fit(Math.Cos), cy = Fit(Math.Sin);
        var poles = new Point3D[(n + 1) * 2];
        for (int i = 0; i <= n; i++)
        {
            double z = pitch * turn * i / n;
            poles[i * 2] = new Point3D(inner * cx[i], inner * cy[i], z);
            poles[(i * 2) + 1] = new Point3D(outer * cx[i], outer * cy[i], z);
        }

        return new BezierSurface(new Grid<Point3D>(poles, n + 1, 2));
    }

    // Review 6's S2: the ramp's turns 1.5T apart; a line along the top turn 0.5T under it lies 1T over the turn below, and
    // the foot kept on that one (the patch one sheet by its normals' cone) read 1T on the wrong side. Over the plane square
    // to the axis the ramp isn't one to one, so it is searched part by part: 0.5T on the side under the top turn (the other
    // side from a line 0.5T over it), or refused
    [Fact]
    public void A_line_between_the_turns_of_a_ramp_lying_over_itself_reads_the_nearer_turn()
    {
        double pitch = 1.5 * T / (2 * Math.PI), th = 1.275 * 2 * Math.PI, rad = 1.25;
        Face face = Natural(Ramp(pitch));
        var at = new Point3D(rad * Math.Cos(th), rad * Math.Sin(th), pitch * th);
        var tangent = new Vector3D(-Math.Sin(th) * rad, Math.Cos(th) * rad, pitch);
        tangent *= 1 / tangent.Magnitude;
        EdgeFaceMeeting? Along(double g)
        {
            Point3D start = at + new Vector3D(0, 0, g * T) + (tangent * -0.15);
            var result = EdgeOf(new LineCurve3D(start, new Direction3D(tangent.X, tangent.Y, tangent.Z)), new Interval(0, 0.3)).FindMeetings(face, Options);
            if (!result.IsSuccess)
            {
                Assert.Contains(result.Diagnostics, x => x.Code == MeasurementDiagnostics.IntersectionUndecided || x.Code == MeasurementDiagnostics.IntersectionUnsettled);
                return null;
            }

            var meeting = Assert.Single(result.Value);
            Assert.True(meeting.Point.Distance <= 0.55 * T, $"{g}T: {meeting.Point.Distance / T:G4}T");
            return meeting;
        }

        var over = Along(0.5);
        var under = Along(-0.5);
        Assert.NotNull(over);
        if (under is not null)
        {
            Assert.NotEqual(over.Side, under.Side);
        }
    }

    // Review 7's M1: the natural ramp's turns 1.5T apart. A segment up the axis's direction crossing one turn and stopping
    // 0.35 of the gap short of the next (or starting 0.35 of it past the one before) read the nearer turn all along, so the
    // signed distance jumped between turns without passing nought; a piece judged monotone hid the jump, and the crossing
    // came back a touch (one through both turns, one crossing). Now as many crossings as it crosses turns, or refused
    [Theory]
    [InlineData(-0.3, 0.65, 1)]
    [InlineData(0.35, 1.4, 1)]
    [InlineData(-0.3, 1.3, 2)]
    public void A_segment_through_the_turns_of_a_ramp_lying_over_itself_crosses_each_turn_once_or_is_refused(double from, double to, int crossings)
    {
        double pitch = 1.5 * T / (2 * Math.PI), gap = 2 * Math.PI * pitch;
        Face face = Natural(Ramp(pitch));
        for (int k = 0; k < 8; k++)
        {
            // Turns with a turn over them: θ in [0.1, π − 0.1]
            double th = 0.1 + ((Math.PI - 0.2) * (k + 0.5) / 8), rad = 1.1 + (0.3 * k / 7);
            var at = new Point3D(rad * Math.Cos(th), rad * Math.Sin(th), pitch * th);
            var result = EdgeOf(new LineCurve3D(at + new Vector3D(0, 0, from * gap), new Direction3D(0, 0, 1)), new Interval(0, (to - from) * gap)).FindMeetings(face, Options);
            if (!result.IsSuccess)
            {
                Assert.Contains(result.Diagnostics, x => x.Code == MeasurementDiagnostics.IntersectionUndecided || x.Code == MeasurementDiagnostics.IntersectionUnsettled);
                continue;
            }

            Assert.True(result.Value.Count(m => m.Kind == MeetingKind.Crossing) == crossings, $"#{k}: {string.Join(", ", result.Value.Select(m => $"{m.Kind} {m.Side} {m.Flags}"))}");
        }
    }

    // Review 7's S1: a valley z = c·√(x² + ε²), 80° flanks, ε = 0.1T (its bottom 0.018T round), one exact rational conic
    // patch extruded: one sheet over the plane, yet a warm foot within 1.03T on its far flank is not its nearest point. A line
    // across it 0.5T over its bottom crosses both flanks; with the warm foot kept on the far flank it came back one crossing.
    // The warm foot is kept only on a part that curves gently beside the band's reach: two crossings, or refused
    [Fact]
    public void A_line_across_a_valley_with_a_bottom_far_rounder_than_the_tolerance_crosses_both_flanks_or_is_refused()
    {
        double c = Math.Tan(80 * Math.PI / 180), eps = 0.1 * T, a = 1e-4, l = 0.5e-4;
        double z2 = c * Math.Sqrt((a * a) + (eps * eps)), z1 = c * eps * eps / Math.Sqrt((a * a) + (eps * eps)), w1 = (z2 - (c * eps)) / ((c * eps) - z1);
        Point3D[] poles = [new(-a, -l, z2), new(-a, l, z2), new(0, -l, z1), new(0, l, z1), new(a, -l, z2), new(a, l, z2)];
        Face face = Natural(new BezierSurface(new Grid<Point3D>(poles, 3, 2), new Grid<double>(new double[] { 1, 1, w1, w1, 1, 1 }, 3, 2)));
        foreach (double dz in new[] { 0.45, 0.5, 0.55 })
        {
            foreach (int way in new[] { 1, -1 })
            {
                var start = new Point3D(-3 * T * way, 0.1e-4, (c * eps) + (dz * T));
                var result = EdgeOf(new LineCurve3D(start, new Direction3D(way, 0, 0)), new Interval(0, 8 * T)).FindMeetings(face, Options);
                if (!result.IsSuccess)
                {
                    Assert.Contains(result.Diagnostics, x => x.Code == MeasurementDiagnostics.IntersectionUndecided || x.Code == MeasurementDiagnostics.IntersectionUnsettled);
                    continue;
                }

                string got = string.Join(", ", result.Value.Select(m => $"{m.Kind} {m.Side} {m.Flags}"));
                Assert.True(result.Value.Count(m => m.Kind == MeetingKind.Crossing) == 2 || result.Value.Any(m => m.Flags.HasFlag(MeetingFlags.MayBeTwoCrossings)), $"{dz}T, {way}: {got}");
            }
        }
    }

    // Review 8's M1: a polyline whose corners lie on the ramp ([from 0.3 of the gap under turn A up to it,] along a rule of A
    // 100T, lying on it, so the walk spends its pieces; straight up to the point of turn B above; 0.3 of the gap on, through
    // B). The piece from A up to B had both ends within rounding of nought, so its continuity went unchecked, and the jump
    // between the turns half way up flipped the parity: one crossing came back a touch, two came back one crossing. Now
    // as many crossings as it crosses turns, or refused
    [Theory]
    [InlineData(false, 1.0)]
    [InlineData(false, 1.5)]
    [InlineData(false, 2.0)]
    [InlineData(true, 1.0)]
    [InlineData(true, 1.5)]
    [InlineData(true, 2.0)]
    public void A_polyline_along_one_turn_of_a_ramp_and_up_through_the_next_crosses_each_turn_it_crosses_or_is_refused(bool fromBelow, double gapT)
    {
        double pitch = gapT * T / (2 * Math.PI), gap = gapT * T, turn = 3 * Math.PI;
        BezierSurface ramp = Ramp(pitch);
        Face face = Natural(ramp);
        for (int k = 0; k < 8; k++)
        {
            double t0 = (0.1 + ((turn - (2 * Math.PI) - 0.2) * (0.1 + (0.8 * (k + 0.5) / 8)))) / turn, s1 = 0.15 + 2e-4;
            Point3D p0 = ramp.Evaluate(t0, 0.15), p1 = ramp.Evaluate(t0, s1);
            // The point of turn B over P1: Newton on its x and y
            double tt = t0 + (2 * Math.PI / turn), ss = s1;
            for (int it = 0; it < 60; it++)
            {
                var d = ramp.Derivatives(tt, ss, 1);
                double fx = d.Point.X - p1.X, fy = d.Point.Y - p1.Y;
                double det = (d.DerivativeU.X * d.DerivativeV.Y) - (d.DerivativeU.Y * d.DerivativeV.X);
                tt -= ((fx * d.DerivativeV.Y) - (fy * d.DerivativeV.X)) / det;
                ss -= ((d.DerivativeU.X * fy) - (d.DerivativeU.Y * fx)) / det;
            }

            Point3D p2 = ramp.Evaluate(tt, ss), p3 = p2 + new Vector3D(0, 0, 0.3 * gap);
            List<Point3D> points = fromBelow ? [p0 + new Vector3D(0, 0, -0.3 * gap), p0, p1, p2, p3] : [p0, p1, p2, p3];
            var knots = new List<double> { 0 };
            for (int i = 1; i < points.Count; i++)
            {
                knots.Add(knots[^1] + points[i].DistanceTo(points[i - 1]));
            }

            int[] mults = [.. knots.Select((_, i) => i == 0 || i == knots.Count - 1 ? 2 : 1)];
            var polyline = new BSplineCurve3D([.. points], [.. knots], mults, 1);
            var result = EdgeOf(polyline, new Interval(0, knots[^1])).FindMeetings(face, Options);
            if (!result.IsSuccess)
            {
                Assert.Contains(result.Diagnostics, x => x.Code == MeasurementDiagnostics.IntersectionUndecided || x.Code == MeasurementDiagnostics.IntersectionUnsettled);
                continue;
            }

            Assert.True(result.Value.Count(m => m.Kind == MeetingKind.Crossing) == (fromBelow ? 2 : 1), $"#{k}: {string.Join(", ", result.Value.Select(m => $"{m.Kind} {m.Side} {m.Flags}"))}");
        }
    }

    // Review 8's S1: ordinary lines crossing an offset NURBS sphere once, within about 26° of its pole, at up to 45° from
    // its normal, were refused: the cut lemma's Hessian bound over the whole of D took D from cells of some 130T kept whole
    // as flat, and S's movement over it from its speeds, which round a pole run the ring's length. Now with those cells
    // quartered and the movement bounded by the box S lies in: each answered, one crossing
    [Theory]
    [InlineData(0.15)]
    [InlineData(0.2)]
    public void A_line_crossing_an_offset_NURBS_sphere_near_its_pole_crosses_it_once(double fromPole)
    {
        BSplineSurface sphere = NurbsSphere(new Point3D(0.1, -0.2, 0.05), 1);
        var surface = new OffsetSurface(sphere, 0.2);
        var (bu, bv) = surface.Bounds;
        Face face = Natural(surface);
        var random = new Random(5);
        for (int k = 0; k < 8; k++)
        {
            bool low = k % 2 == 0;
            double v = low ? bv.Minimum + (fromPole * bv.Length) : bv.Maximum - (fromPole * bv.Length);
            double u = bu.Minimum + (random.NextDouble() * bu.Length);
            var (p, n, _) = Frame(surface, u, v);
            var a = new Vector3D(random.NextDouble() - 0.5, random.NextDouble() - 0.5, random.NextDouble() - 0.5);
            Vector3D t = a - (n * a.Dot(n));
            t *= 1 / t.Magnitude;
            double angle = random.NextDouble() * Math.PI / 4;
            Vector3D dir = (n * Math.Cos(angle)) + (t * Math.Sin(angle));
            dir *= 1 / dir.Magnitude;
            var result = EdgeOf(new LineCurve3D(p + (dir * -0.3), new Direction3D(dir.X, dir.Y, dir.Z)), new Interval(0, 0.6)).FindMeetings(face, Options);
            Assert.True(result.IsSuccess, $"#{k}: {string.Join("; ", result.Diagnostics.Select(x => x.Message))}");
            var crossing = Assert.Single(result.Value);
            Assert.Equal(MeetingKind.Crossing, crossing.Kind);
        }
    }

    // Review 9's S1′: lines crossing an offset NURBS sphere (radius 1, offset 0.2) 18–24° from its pole, at up to 45° from
    // its normal, half length 0.3 of the offset's radius, each crossing once. Review 9's build refused these (26 of 540 at T
    // 1e-7, T 1e-6 and offset 1e5), base answered them: the cut lemma's lower bound on the offset's cross product took
    // |N_e| ≤ |D_e| / |D|, about twice the truth on the rational sphere's patches, and came to about a fortieth of the true
    // cross product. Now from N × D_e, D's tangential part: each answered, one crossing. The rows are review 9's offprobe
    // lines (seeds 21, 23 and 22, polar angles 18, 21 and 24°), its 0.3° line (#6 at 24°) in the fact below
    [Theory]
    [InlineData(1e-7, 0, 0.2910077772684849, -0.5178424028870137, 1.1912678195541841, -0.27040247742165513, -0.398377856504303, 0.8764574054974196)] // 18°, #6, 26.4° from the normal
    [InlineData(1e-7, 0, 0.41575983436892316, -0.3944311987551073, 1.1912678195541841, 0.11796037402972621, -0.32562569518491363, 0.9381115375018628)] // 18°, #14, 12.6° from the normal
    [InlineData(1e-7, 0, -0.22633280269248732, -0.37610981215396255, 1.1912678195541841, -0.07339691307474958, 0.013098458190794304, 0.9972167886393217)] // 18°, #18, 14.9° from the normal
    [InlineData(1e-7, 0, 0.4118199757330321, -0.4006889802253453, 1.1912678195541841, 0.09362330999512045, -0.22827868229498066, 0.9690838555229495)] // 18°, #21, 10.2° from the normal
    [InlineData(1e-7, 0, -0.07663298732606477, 0.12604992230992484, 1.1912678195541841, -0.16435140528982495, 0.6046721318551954, 0.7793331948126891)] // 18°, #36, 21.6° from the normal
    [InlineData(1e-7, 0, 0.4178949842147378, -0.39092025314552004, 1.1912678195541841, 0.29216332243887566, 0.022829781792191726, 0.9560959125970566)] // 18°, #43, 10.6° from the normal
    [InlineData(1e-7, 0, 0.28018867282793614, -0.5240984514534817, 1.1912678195541841, 0.14986180731169282, -0.2646560239366107, 0.9526272238936578)] // 18°, #44, 0.3° from the normal
    [InlineData(1e-7, 0, -0.220218390827878, -0.38699718240027636, 1.1912678195541841, -0.4545475009454197, -0.7127960349031728, 0.5341426607289375)] // 18°, #48, 42.2° from the normal
    [InlineData(1e-7, 0, -0.2262400065397904, -0.023718344167762778, 1.1912678195541841, 0.09492040376285286, 0.5237893519599217, 0.8465428705759103)] // 18°, #51, 31.1° from the normal
    [InlineData(1e-7, 0, -0.3074970783127643, -0.33741126890774636, 1.1702965117966422, -0.34471740425045627, -0.7203418485238932, 0.6018949513594612)] // 21°, #10, 40.4° from the normal
    [InlineData(1e-7, 0, 0.2347865322522083, -0.60837276645205, 1.1702965117966422, -0.2996399343559367, -0.5522879833081391, 0.7779420886110987)] // 21°, #21, 28.3° from the normal
    [InlineData(1e-7, 0, -0.03282632136685601, 0.20901454009414477, -1.070296511796642, -0.1257401680461355, 0.2970055698122827, -0.9465606698147832)] // 21°, #23, 2.8° from the normal
    [InlineData(1e-7, 0, 0.22783774676998114, -0.610601066921471, 1.1702965117966422, -0.18432220912442643, -0.7379254769600183, 0.6492236237821456)] // 21°, #39, 33.0° from the normal
    [InlineData(1e-7, 0, 0.5126636099867423, -0.3210143406749216, 1.1702965117966422, 0.33062931339494717, -0.14858197026071587, 0.9319912313093024)] // 21°, #49, 2.8° from the normal
    [InlineData(1e-7, 0, 0.16176133520148367, 0.28416061477132976, -1.046254549171121, 0.23143601910564707, 0.7496282505925747, -0.6200764912283379)] // 24°, #4, 28.3° from the normal
    [InlineData(1e-7, 0, 0.5828632554722006, -0.2711971905092491, 1.1462545491711211, 0.5385307849760941, -0.18331954890312774, 0.8224223590242339)] // 24°, #17, 11.8° from the normal
    [InlineData(1e-7, 0, 0.5850639465774431, -0.25421190969092905, 1.1462545491711211, 0.10852102531099685, 0.30848349261430835, 0.9450191118966473)] // 24°, #32, 26.7° from the normal
    [InlineData(1e-6, 0, 0.27503920227887, 0.12690830781063772, 1.1912678195541841, -0.17531891460532228, -0.07244198362080541, 0.9818428780567158)] // 18°, #0, 27.3° from the normal
    [InlineData(1e-6, 0, 0.2759757317199192, 0.12640512541269455, 1.1912678195541841, 0.07444534674179176, 0.2489208757966902, 0.965658473758245)] // 18°, #51, 4.4° from the normal
    [InlineData(1e-6, 0, -0.08322004814546644, 0.12239444475302419, 1.1912678195541841, 0.41943215126185407, 0.5942305032828276, 0.6862701942064006)] // 18°, #55, 41.6° from the normal
    [InlineData(1e-6, 0, -0.30782766482320023, -0.3364269821594379, 1.1702965117966422, -0.05931574515898139, 0.3792425174723554, 0.923394149492764)] // 21°, #48, 33.0° from the normal
    [InlineData(1e-6, 0, 0.5837585239989584, -0.26483559115155203, -1.046254549171121, 0.38133158531253275, 0.08856718244009151, -0.9201858922183355)] // 24°, #30, 8.3° from the normal
    [InlineData(1e-6, 1e5, 99999.92076578844, 69999.47537273458, -30001.091267819556, -0.31645221760083125, -0.2081246876349341, -0.9254956014873206)] // 18°, #0, 10.3° from the normal
    [InlineData(1e-6, 1e5, 100000.42512419721, 69999.62166879006, -29998.808732180445, 0.7035475489822014, 0.3706121390345735, 0.6063559092821269)] // 18°, #33, 44.6° from the normal
    [InlineData(1e-6, 1e5, 100000.51102020209, 69999.67351632859, -29998.829703488205, 0.06672673154187508, -0.47919757120507517, 0.875166973239333)] // 21°, #34, 27.1° from the normal
    public void A_line_crossing_an_offset_NURBS_sphere_18_to_24_degrees_from_its_pole_crosses_it_once(double tolerance, double offset, double px, double py, double pz, double dx, double dy, double dz) =>
        OffsetPolarBandLineCrossesOnce(tolerance, offset, new Point3D(px, py, pz), new Vector3D(dx, dy, dz));

    // Review 9's repro: 0.3° from the normal, 24° from the pole, T 1e-7; undecided at 71be3f6a7, one crossing on base
    [Fact]
    public void A_line_0_3_degrees_from_the_normal_crossing_an_offset_NURBS_sphere_24_degrees_from_its_pole_crosses_it_once() =>
        OffsetPolarBandLineCrossesOnce(1e-7, 0, new Point3D(0.5833289903029552, -0.2679635972734512, 1.1462545491711211), new Vector3D(0.400254630104229, -0.051941618782804344, 0.9149307620352202));

    // The line through p along dir, 0.36 each way (0.3 of the offset sphere's radius 1.2), against the 0.2 offset of the unit
    // NURBS sphere about (0.1, −0.2, 0.05) moved by (1, 0.7, −0.3)·offset: one crossing, on the offset sphere within T
    private static void OffsetPolarBandLineCrossesOnce(double tolerance, double offset, Point3D p, Vector3D dir)
    {
        var c = new Point3D(offset + 0.1, (0.7 * offset) - 0.2, (-0.3 * offset) + 0.05);
        var surface = new OffsetSurface(NurbsSphere(c, 1), 0.2, skipContinuityCheck: true);
        Face face = ShapeFactory.FromSurface(surface, ((Interval, Interval)?)null, null).Value;
        var line = new LineCurve3D(p + (dir * -0.36), new Direction3D(dir.X, dir.Y, dir.Z));
        var result = EdgeOf(line, new Interval(0, 0.72)).FindMeetings(face, new MeetingOptions { Tolerance = tolerance });
        Assert.True(result.IsSuccess, string.Join("; ", result.Diagnostics.Select(x => $"{x.Code}: {x.Message}")));
        var crossing = Assert.Single(result.Value);
        Assert.Equal(MeetingKind.Crossing, crossing.Kind);
        Point3D q = crossing.Point.Point;
        Assert.True(Math.Abs(Math.Sqrt(((q.X - c.X) * (q.X - c.X)) + ((q.Y - c.Y) * (q.Y - c.Y)) + ((q.Z - c.Z) * (q.Z - c.Z))) - 1.2) <= tolerance, $"{q}");
    }

    // Review 8's M2, a stated limit of decision 3230 until 0.13.0: a ramp wound round its axis within a few T of the curve
    // (its turns 1.5T apart, its radius 0.05T to 6T). The cells near a vertical segment a few T off the axis hold a whole
    // turn and are joined, so a piece holding both a crossing and the jump between turns was read by its alike ends: a
    // segment crossing one turn came back a touch, one crossing two turns one crossing, unflagged. Decision 92801 requires
    // the near surface one sheet over a plane too: the turns lie over each other, so a piece near both is halved on, and
    // refused at the limits. Of the 144 calls (16 segments at 9 places) the base gave 51 wrong, 38 right and 55 refused; now
    // 52 right and 92 refused, none wrong, and none the base answered rightly refused. A segment through the upper turn
    // alone is answered at most places; through both (the jump within T of a crossing all along) it is refused
    [Fact]
    public void A_segment_through_a_ramp_wound_within_a_few_T_of_it_crosses_each_turn_once_or_is_refused()
    {
        foreach (var (rad, from, to, crossings) in TightRampSegments())
        {
            int? got = TightRampCrossings(rad, from, to);
            if (got is not null)
            {
                Assert.True(got == crossings, $"radius {rad}T, {from} to {to} of the gap: {got} crossings for {crossings}");
            }

            // The upper turn alone, one sheet near the crossing, is answered somewhere round the ramp at every radius
            Assert.True(got is not null || from < 0, $"radius {rad}T, {from} to {to} of the gap: refused all round");
        }
    }

    // Vertical segments through the tight ramp: (radius in T, from and to in gaps from a point of a turn with a turn above,
    // the crossings): through both turns (review 7's mode 7) and through the upper alone (mode 8)
    private static IEnumerable<(double Rad, double From, double To, int Crossings)> TightRampSegments()
    {
        foreach (double rad in new[] { 1.34, 1.6, 2.0, 2.17, 2.2, 2.6, 3.0, 3.4 })
        {
            yield return (rad, -0.3, 1.3, 2);
            yield return (rad, 0.35, 1.4, 1);
        }
    }

    // The crossings of a vertical segment through the tight ramp at 9 places round it, or null where refused; the most
    // wrong of them as the count where any differs. A crossing whose run comes within T of the ramp's first edge (the
    // places nearest it) is flagged on the boundary and counted: it is the turn's crossing all the same
    private static int? TightRampCrossings(double rad, double from, double to)
    {
        double pitch = 1.5 * T / (2 * Math.PI), gap = 1.5 * T, turn = 3 * Math.PI, inner = 0.05 * T, outer = 6 * T;
        BezierSurface ramp = Ramp(pitch, inner, outer);
        Face face = Natural(ramp);
        int? answer = null;
        for (int k = 0; k < 9; k++)
        {
            double t0 = (0.1 + ((turn - (2 * Math.PI) - 0.2) * (k + 0.5) / 9)) / turn;
            Point3D at = ramp.Evaluate(t0, ((rad * T) - inner) / (outer - inner));
            var result = EdgeOf(new LineCurve3D(at + new Vector3D(0, 0, from * gap), Direction3D.UnitZ), new Interval(0, (to - from) * gap)).FindMeetings(face, Options);
            if (!result.IsSuccess)
            {
                continue;
            }

            int got = result.Value.Count(m => m.Kind == MeetingKind.Crossing);
            int expected = from < 0 ? 2 : 1;
            if (answer is null || (answer == expected && got != expected))
            {
                answer = got;
            }
        }

        return answer;
    }

    // Review 10's S1, a stated limit of decision 3230: lines the lane's base 58a96641d answered and the continuity check
    // of a piece read by its ends (review 7's M1, review 8's M1) now refuses at the work limit. On the cubic-semicircle
    // sphere's 0.51 inward offset, 2° from its pole, the crossing's piece at the resolution is read by its ends with
    // 24,000 units of 201,800 left, and showing the cells near it one piece (NearJoined) quarters the pole's fan down to
    // twice its 1e-13 reach and spends them. Not the bound of round 10: these were refused at review 8's build too, and with
    // the old bound restored. This documents that they are loud (never wrong); the strict test below is the target
    [Fact]
    public void Known_limit_lines_near_an_inward_offset_spheres_pole_are_refused_at_the_work_limit_never_wrong()
    {
        int refused = 0;
        foreach (var (tolerance, p, dir, crossings) in SemicircleSphereLines())
        {
            var result = SemicircleSphereMeetings(tolerance, p, dir);
            if (!result.IsSuccess)
            {
                Assert.Equal(MeasurementDiagnostics.IntersectionUnsettled, result.Diagnostics[0].Code);
                refused++;
                continue;
            }

            Assert.Equal(crossings, result.Value.Count(m => m.Kind == MeetingKind.Crossing));
        }

        Assert.True(refused > 0, "the stated limit no longer refuses: flip this to the skipped test below");
    }

    [Fact(Skip = "Known limit (decision 3230, review 10's S1): refused at the work limit near an inward offset sphere's pole; listed for 0.13.0")]
    public void Lines_near_an_inward_offset_spheres_pole_cross_it_as_many_times_as_they_do()
    {
        foreach (var (tolerance, p, dir, crossings) in SemicircleSphereLines())
        {
            var result = SemicircleSphereMeetings(tolerance, p, dir);
            Assert.True(result.IsSuccess, string.Join("; ", result.Diagnostics.Select(x => $"{x.Code}: {x.Message}")));
            Assert.Equal(crossings, result.Value.Count(m => m.Kind == MeetingKind.Crossing));
        }
    }

    // Review 10's A1 lines (seed 41): T, start, direction, crossings (length 0.612)
    private static IEnumerable<(double T, Point3D P, Vector3D Dir, int Crossings)> SemicircleSphereLines()
    {
        var p0 = new Point3D(0.039739347794695457, -0.31626469632225757, -0.17864151877124446);
        var d0 = new Vector3D(0.1396110688837579, 0.3700617822223976, -0.918456872576779);
        yield return (1e-6, p0, d0, 1);
        yield return (1e-7, p0, d0, 1);
        yield return (1e-7, new Point3D(0.3499747359382487, -0.37470759964375105, -0.39081664137658434), new Vector3D(-0.82785178363484, 0.5138122860587732, -0.22507411896455715), 2);
    }

    // The unit sphere about (0.1, −0.2, 0.05) made of the 9-pole quadratic circle round and one rational cubic semicircle
    // along ((0, −1), (2, −1), (2, 1), (0, 1), weights 1, 1/3, 1/3, 1), offset by −0.49
    private static Result<ImmutableArray<EdgeFaceMeeting>> SemicircleSphereMeetings(double tolerance, Point3D p, Vector3D dir)
    {
        double h = Math.Sqrt(0.5);
        double[] cx = [1, 1, 0, -1, -1, -1, 0, 1, 1], cy = [0, 1, 1, 1, 0, -1, -1, -1, 0], wu = [1, h, 1, h, 1, h, 1, h, 1];
        double[] mr = [0, 2, 2, 0], mz = [-1, -1, 1, 1], mw = [1, 1.0 / 3, 1.0 / 3, 1];
        var poles = new Point3D[36];
        var weights = new double[36];
        for (int i = 0; i < 9; i++)
        {
            for (int j = 0; j < 4; j++)
            {
                poles[(i * 4) + j] = new Point3D(0.1 + (cx[i] * mr[j]), -0.2 + (cy[i] * mr[j]), 0.05 + mz[j]);
                weights[(i * 4) + j] = wu[i] * mw[j];
            }
        }

        var basis = new BSplineSurface(new Grid<Point3D>(poles, 9, 4), [0, 0.25, 0.5, 0.75, 1], [0, 1], [3, 2, 2, 2, 3], [4, 4], 2, 3, false, false, new Grid<double>(weights, 9, 4));
        Face face = ShapeFactory.FromSurface(new OffsetSurface(basis, -0.49), ((Interval, Interval)?)null, null).Value;
        return EdgeOf(new LineCurve3D(p, new Direction3D(dir.X, dir.Y, dir.Z)), new Interval(0, 0.612)).FindMeetings(face, new MeetingOptions { Tolerance = tolerance });
    }

    // Review 5's M2: with a cell compared counted as a glance, a curve lying along a bumpy face of 120 × 120 bicubic patches
    // ran 209 s within its default limit; its supports, past the boxes, are now counted a unit, and every patch's box a
    // foot compares a quarter of a glance, so the call answers or is refused at the limit within seconds
    [Fact]
    public void A_curve_lying_along_a_face_of_many_bumpy_patches_ends_within_seconds()
    {
        const int np = 120, m = np + 3;
        var points = new Point3D[m * m];
        for (int i = 0; i < m; i++)
        {
            for (int j = 0; j < m; j++)
            {
                points[(i * m) + j] = new Point3D(i / (m - 1.0), j / (m - 1.0), 0.02 * Math.Sin(i * 1.3) * Math.Cos(j * 0.7));
            }
        }

        double[] knots = [.. Enumerable.Range(0, np + 1).Select(k => (double)k / np)];
        int[] mults = [.. knots.Select((_, k) => k == 0 || k == np ? 4 : 1)];
        var surface = new BSplineSurface(new Grid<Point3D>(points, m, m), knots, knots, mults, mults, 3, 3);
        Face face = ShapeFactory.FromSurface(surface, ((Interval, Interval)?)null, null).Value;
        Point3D[] wiggle = [.. Enumerable.Range(0, 120).Select(k => surface.Evaluate(0.02 + (0.96 * k / 119.0), 0.5 + (0.4 * Math.Sin(k * 0.37))))];
        BSplineCurve3D curve = GeometryOperations.Interpolate(wiggle).Value;
        var clock = Stopwatch.StartNew();
        var result = EdgeOf(curve, new Interval(curve.FirstParameter, curve.LastParameter)).FindMeetings(face, Options);
        clock.Stop();
        Assert.True(result.IsSuccess || result.Diagnostics[0].Code == MeasurementDiagnostics.IntersectionUnsettled);
        // What this guards: that the call ends near its work limit rather than running on, as it did for 209 s. It takes
        // about 3.5 s in Release and 23 s in Debug alone, and a full run's load took it to 35 s, past the old bound of 30.
        // The bound of 60 s leaves that room in either configuration, and the regression's 209 s fails it by more than
        // three times. One run: a second would double a long test's cost for little
        Assert.True(clock.Elapsed.TotalSeconds < 60, $"{clock.Elapsed.TotalSeconds:F1} s");
    }

    // ---- Across a closed edge's seam (decision 82803) ----

    // A circle of radius 8 about z whose seam is at the given angle, and a wall in the XZ plane between two values of x
    private static Edge Ring(double seam) =>
        EdgeOf(new CircleCurve3D(new Frame3D(new Point3D(0, 0, 0), Direction3D.UnitZ, new Direction3D(Math.Cos(seam), Math.Sin(seam), 0)), 8));

    private static Face Wall(double from, double to, double y = 0, double top = 50) =>
        ShapeFactory.FromSurface(new PlaneSurface(new CoordinateSystem(new Frame3D(new Point3D(0, y, 0), new Direction3D(0, 1, 0), new Direction3D(1, 0, 0)))),
            (new Interval(from, to), new Interval(-50, top)), checkResult: true).Value;

    // GitHub issue 105: the crossing at the seam was given half-way round, at (-8, 0, 0)
    [Theory]
    [InlineData(4, 12, 1)]
    [InlineData(-12, 12, 2)]
    [InlineData(8, 12, 1)]
    [InlineData(-12, -4, 1)]
    public void A_crossing_at_a_closed_edges_own_start_is_there(double from, double to, int count)
    {
        foreach (Edge ring in new[] { Ring(0), (Edge)Ring(0).Reversed() })
        {
            var meetings = Meet(ring, Wall(from, to));
            Assert.Equal(count, meetings.Length);
            foreach (EdgeFaceMeeting m in meetings)
            {
                Assert.Equal(MeetingKind.Crossing, m.Kind);
                Assert.Equal(8, Math.Abs(m.Point.Point.X), 9);
                Assert.InRange(m.Point.Point.X, from - 1e-9, to + 1e-9);
                Assert.InRange(m.Point.Distance, 0, 1e-12);
            }

            // The same as where the seam is elsewhere
            var elsewhere = Meet(Ring(1), Wall(from, to));
            Assert.Equal(elsewhere.Select(m => (Math.Round(m.Point.Point.X, 9), m.Side)).Order(), meetings.Select(m => (Math.Round(m.Point.Point.X, 9), m.Side)).Order());
        }
    }

    [Theory]
    [InlineData(0)]
    [InlineData(1e-9)]
    [InlineData(-1e-9)]
    [InlineData(3e-7)]
    [InlineData(-3e-7)]
    [InlineData(1.03e-6)]
    [InlineData(-1.03e-6)]
    [InlineData(1e-3)]
    [InlineData(-1e-3)]
    public void A_crossing_near_a_closed_edges_seam_is_where_it_is(double seam)
    {
        EdgeFaceMeeting m = Assert.Single(Meet(Ring(seam / 8), Wall(4, 12)));
        Assert.Equal(MeetingKind.Crossing, m.Kind);
        Assert.True(m.Point.Point.DistanceTo(new Point3D(8, 0, 0)) < 1e-9, $"{m.Point.Point}");
    }

    [Fact]
    public void Two_crossings_either_side_of_a_seam_part_there_not_half_way_round()
    {
        // A wall 2e-7 inside the tangent at the seam: the ring crosses it twice within one run across the seam
        double depth = 2e-7, half = Math.Sqrt(2 * 8 * depth);
        Face wall = ShapeFactory.FromSurface(new PlaneSurface(new Point3D(8 - depth, 0, 0), new Direction3D(1, 0, 0)),
            (new Interval(-3, 3), new Interval(-3, 3)), checkResult: true).Value;
        var options = new MeetingOptions { Tolerance = T, StretchLength = 1 };
        foreach (double seam in new[] { 0, 1e-5, -1e-5, 1.0 })
        {
            var meetings = Meet(Ring(seam), wall, options);
            Assert.Equal(2, meetings.Length);
            Assert.All(meetings, m =>
            {
                Assert.Equal(MeetingKind.Crossing, m.Kind);
                Assert.Equal(half, Math.Abs(m.Point.Point.Y), 6);
                Assert.True(m.Start.Point.DistanceTo(m.Point.Point) < 0.01 && m.End.Point.DistanceTo(m.Point.Point) < 0.01, $"seam {seam}: {m}");
            });
            Assert.Equal(2, meetings.Select(m => m.Side).Distinct().Count());
        }
    }

    [Fact]
    public void Other_closed_curves_and_faces_cross_at_the_seam()
    {
        var ellipse = EdgeOf(new EllipseCurve3D(new Ellipse3D(Frame3D.XY, 8, 5)));
        var smooth = EdgeOf(BSplineCurve3D.Interpolate([new Point3D(8, 0, 0), new Point3D(0, 6, 0), new Point3D(-7, 0, 0), new Point3D(0, -5, 0)],
            new InterpolationOptions { Periodic = true, Tolerance = 1e-7 }).Value);
        var cornered = EdgeOf(new BezierCurve3D([new Point3D(8, 0, 0), new Point3D(4, 14, 0), new Point3D(-20, 0, 0), new Point3D(4, -14, 0), new Point3D(8, 0, 0)]));
        Face cylinder = (Face)CylinderSide(5, 30).Moved(Placement.Translation(8, -5, -15));
        Face beside = ShapeFactory.FromSurface(new PlaneSurface(new Point3D(8, 0, 0), new Direction3D(1, 0, 0)),
            (new Interval(-3, 3), new Interval(-3, 3)), checkResult: true).Value;
        foreach (var (name, edge) in new[] { ("circle", Ring(0)), ("ellipse", ellipse), ("smooth spline", smooth), ("cornered curve", cornered) })
        {
            foreach (Face face in new[] { Wall(4, 12), Wall(8, 12), Wall(4, 12, top: 0), cylinder })
            {
                EdgeFaceMeeting at = Meet(edge, face).MinBy(m => m.Point.Point.DistanceTo(new Point3D(8, 0, 0)))!;
                Assert.Equal(MeetingKind.Crossing, at.Kind);
                Assert.True(at.Point.Point.DistanceTo(new Point3D(8, 0, 0)) < 1e-9, $"{name}: {at.Point.Point}");
            }

            // A touch at the seam stays one; the other two curves go through the plane there
            if (name is not ("circle" or "ellipse"))
            {
                continue;
            }

            EdgeFaceMeeting touch = Meet(edge, beside, new MeetingOptions { Tolerance = T, StretchLength = 1 }).MinBy(m => m.Point.Point.DistanceTo(new Point3D(8, 0, 0)))!;
            Assert.Equal(MeetingKind.Touch, touch.Kind);
            Assert.True(touch.Point.Point.DistanceTo(new Point3D(8, 0, 0)) < 1e-5, $"{name}: {touch.Point.Point}");
        }
    }
}
