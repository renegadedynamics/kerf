// Splines through points with conditions on their tangents (decisions 3413 and 3414): each condition measured on the
// curve to 1e-9 rad, the conflicts and undefined directions refused, and the brief's variant sweep
using Kerf.Geometry;

namespace Kerf.Modeling.Tests.Objects;

using Kerf.Modeling;

public class SplinePointTests
{
    private static Point3D P(double x, double y, double z = 0) => new(x, y, z);

    private static double Angle(Vector3D a, Vector3D b) => Math.Atan2(a.CrossMagnitude(b), a.Dot(b));

    // The tangent where the curve passes a point, as it runs
    private static Vector3D TangentThrough(Spline spline, Point3D point)
    {
        var f = spline.Edge.ParameterAtPoint(point);
        return spline.Edge.TangentAt(f);
    }

    // The same B-spline to the last bit: degree, knots and control points
    private static bool Identical(Edge a, Edge b)
    {
        a.AsCurve().TryGetBSpline(out var s1);
        b.AsCurve().TryGetBSpline(out var s2);
        return s1 is not null && s2 is not null && s1.Degree == s2.Degree && s1.IsPeriodic == s2.IsPeriodic
               && s1.Knots.ToArray().SequenceEqual(s2.Knots.ToArray()) && s1.Multiplicities.ToArray().SequenceEqual(s2.Multiplicities.ToArray())
               && Enumerable.Range(0, s1.ControlPointCount).All(i => s1.ControlPoints[i].Equals(s2.ControlPoints[i]));
    }

    private static Diagnostic Error<T>(Result<T> result)
    {
        Assert.False(result.IsSuccess, "expected a failure");
        return result.Error!;
    }

    [Fact]
    public void Free_points_make_the_same_spline_as_ever()
    {
        Point3D[] points = [P(0, 0), P(3, 5, 1), P(7, -2, 2), P(10, 1)];
        var free = Spline.Make(points.Select(p => new SplinePoint(p))).Value;
        var plain = new Spline(points);
        Assert.True(Identical(free.Edge, plain.Edge));
        Assert.Equal(points.Select(p => new SplinePoint(p)), plain.Points);
    }

    [Theory]
    [InlineData(2, 1.0)]
    [InlineData(3, 1.0)]
    [InlineData(50, 1.0)]
    [InlineData(50, 1e-3)]
    [InlineData(50, 1e4)]
    [InlineData(5, 1e-3)]
    [InlineData(5, 1e4)]
    public void Along_conditions_hold_to_1e_9_rad_at_every_point_through_2_to_50_points(int count, double scale)
    {
        var points = Enumerable.Range(0, count)
            .Select(i => new SplinePoint(P(i * scale, Math.Sin(i * 0.7) * scale * 3, Math.Cos(i * 0.3) * scale))
            {
                Tangents = [new SplineTangent.Along(new Vector3D(1, Math.Cos(i * 0.7), -0.2))],
            }).ToList();
        var spline = Spline.Make(points).Value;
        foreach (var p in points)
        {
            Assert.True(spline.Edge.DistanceTo(p.Point) <= 1e-9 * scale * count * 3);
            var along = ((SplineTangent.Along)p.Tangents[0]).Direction;
            Assert.True(Angle(TangentThrough(spline, p.Point), along) <= 1e-9);
        }
    }

    [Theory]
    [InlineData(0.01)]
    [InlineData(1)]
    [InlineData(100)]
    public void A_weight_changes_how_far_the_direction_carries_not_the_direction(double weight)
    {
        var spline = new Spline([new SplinePoint(P(0, 0)) { Tangents = [new SplineTangent.Along(new Vector3D(0, 1, 0))], Weight = weight }, P(10, 0), P(20, 5)]);
        Assert.True(Angle(spline.Edge.TangentAt(0), new Vector3D(0, 1, 0)) <= 1e-9);
        // The derivative's length is the weight, in chord-length parameters
        var curve = spline.Edge.AsCurve();
        Assert.Equal(weight, curve.Derivative(curve.Range.Minimum, 1).Magnitude, 9);
    }

    [Fact]
    public void Without_a_weight_a_tangent_has_the_length_the_kernel_gives_it_beside_weighted_ones_too()
    {
        SplinePoint First(double? weight) => new SplinePoint(P(0, 0)) { Tangents = [new SplineTangent.Along(new Vector3D(0, 1, 0.3))], Weight = weight };
        SplinePoint Third(double? weight) => new SplinePoint(P(9, 4, 1)) { Tangents = [new SplineTangent.Along(new Vector3D(1, -1, 0))], Weight = weight };
        double Speed(Spline s, int point)
        {
            var curve = s.Edge.AsCurve();
            double[] at = [0, 0, P(0, 0).DistanceTo(P(4, 3)) + P(4, 3).DistanceTo(P(9, 4, 1))];
            return curve.Derivative(curve.Range.Minimum + at[point], 1).Magnitude;
        }
        var natural = new Spline([First(null), P(4, 3), Third(null), P(12, 0)]);
        var mixed = new Spline([First(null), P(4, 3), Third(2.5), P(12, 0)]);
        var other = new Spline([First(0.5), P(4, 3), Third(null), P(12, 0)]);
        Assert.Equal(Speed(natural, 0), Speed(mixed, 0), 12);
        Assert.Equal(2.5, Speed(mixed, 2), 9);
        Assert.Equal(Speed(natural, 2), Speed(other, 2), 12);
        Assert.Equal(0.5, Speed(other, 0), 9);
    }

    [Fact]
    public void Each_kind_of_condition_holds_measured()
    {
        var tilted = Frame3D.At(P(0, 0, 0), new Vector3D(1, 0, 0), new Vector3D(0, 1, 1));
        var square = new SplinePoint(P(0, 0)).With(new SplineTangent.PerpendicularTo(tilted));
        var inPlane = new SplinePoint(P(10, 3, 1)).With(new SplineTangent.TangentTo(Frame3D.XY));
        var sphere = new Sphere(5).Faces()[0];
        var onFace = new SplinePoint(P(20, 0, 0) + new Vector3D(0, 0, 0));
        var spline = Spline.Make([square, inPlane, P(15, 8, 3), P(20, 10, 0)]).Value;
        Assert.True(Angle(spline.Edge.TangentAt(0), new Vector3D(0, 1, 1)) <= 1e-9);
        Assert.True(Math.Abs(TangentThrough(spline, P(10, 3, 1)).Normalized().Z) <= 1e-9);
        // Tangent to a sphere at a point on it
        var p0 = P(0, 0, 5);
        var touching = Spline.Make([new SplinePoint(p0).With(new SplineTangent.TangentToFace(sphere)), P(3, 1, 8), P(6, 0, 7)]).Value;
        Assert.True(Math.Abs(touching.Edge.TangentAt(0).Normalized().Z) <= 1e-9);
        _ = onFace;
    }

    [Fact]
    public void Square_to_a_plane_leaves_along_its_normal_never_against_it()
    {
        var down = Frame3D.At(P(0, 0, 0), new Vector3D(1, 0, 0), new Vector3D(0, 0, -1));
        var spline = new Spline([new SplinePoint(P(0, 0, 0)).With(new SplineTangent.PerpendicularTo(down)), P(5, 0, 10), P(10, 0, 10)]);
        Assert.True(Angle(spline.Edge.TangentAt(0), new Vector3D(0, 0, -1)) <= 1e-9);
    }

    [Fact]
    public void Two_planes_give_their_line_and_a_direction_out_of_a_plane_asked_is_a_conflict()
    {
        var spline = new Spline([new SplinePoint(P(0, 0, 0)).With(new SplineTangent.TangentTo(Frame3D.XY)).With(new SplineTangent.TangentTo(Frame3D.XZ)),
                                 P(5, 3, 1), P(10, 0, 0)]);
        Assert.True(Angle(spline.Edge.TangentAt(0), new Vector3D(1, 0, 0)) <= 1e-9);

        var conflict = Spline.Make([new SplinePoint(P(0, 0, 0)).With(new SplineTangent.Along(new Vector3D(1, 0, 0))).With(new SplineTangent.PerpendicularTo(Frame3D.XY)),
                                    P(5, 3, 1)]);
        var error = Error(conflict);
        Assert.Equal(ModelingDiagnostics.SplineTangentsConflict, error.Code);
        Assert.True(error.TryGetValue("angle", out double angle) && Math.Abs(angle - Math.PI / 2) < 1e-12);
        Assert.True(error.TryGetValue("point", out double point) && point == 0);

        var outOfPlane = Spline.Make([P(0, 0, 0), new SplinePoint(P(5, 3, 1)).With(new SplineTangent.Along(new Vector3D(0, 0, 1))).With(new SplineTangent.TangentTo(Frame3D.XY)),
                                      P(10, 0, 0)]);
        Assert.Equal(ModelingDiagnostics.SplineTangentsConflict, Error(outOfPlane).Code);
    }

    [Fact]
    public void A_plane_the_curve_runs_square_to_leaves_the_tangent_undefined()
    {
        // Straight up through (0, 0, 5): tangent to XY there has no direction the curve takes
        var undefined = Spline.Make([P(0, 0, 0), new SplinePoint(P(0, 0, 5)).With(new SplineTangent.TangentTo(Frame3D.XY)), P(0, 0, 10)]);
        Assert.Equal(ModelingDiagnostics.SplineTangentUndefined, Error(undefined).Code);
    }

    [Fact]
    public void Tangent_to_a_face_needs_the_point_on_it()
    {
        var sphere = new Sphere(5).Faces()[0];
        var off = Spline.Make([new SplinePoint(P(0, 0, 6)).With(new SplineTangent.TangentToFace(sphere)), P(3, 1, 8)]);
        var error = Error(off);
        Assert.Equal(ModelingDiagnostics.PointNotOnFace, error.Code);
        Assert.True(error.TryGetValue("distance", out double d) && Math.Abs(d - 1) < 1e-6);
    }

    [Fact]
    public void Coincident_points_in_a_row_are_refused_with_the_index()
    {
        var error = Error(Spline.Make([P(0, 0), P(5, 5), P(5, 5 + 1e-7), P(10, 0)]));
        Assert.Equal(ModelingDiagnostics.SplinePointsCoincident, error.Code);
        Assert.True(error.TryGetValue("point", out double i) && i == 2);
        // A periodic spline given its first point again at the end
        var closing = Error(Spline.Make([P(0, 0), P(5, 5), P(10, 0), P(0, 0)], periodic: true));
        Assert.Equal(ModelingDiagnostics.SplinePointsCoincident, closing.Code);
        Assert.Contains("give its first point once", closing.Message, StringComparison.Ordinal);
    }

    [Fact]
    public void A_periodic_spline_takes_a_condition_at_its_seam()
    {
        var spline = new Spline([new SplinePoint(P(10, 0)).With(new SplineTangent.Along(new Vector3D(0.3, 1, 0))), P(0, 10), P(-10, 0), P(0, -10)], periodic: true);
        Assert.True(spline.Edge.IsClosed);
        Assert.True(Angle(spline.Edge.TangentAt(0), new Vector3D(0.3, 1, 0)) <= 1e-9);
        Assert.True(Angle(spline.Edge.TangentAt(1), new Vector3D(0.3, 1, 0)) <= 1e-9);
    }

    [Fact]
    public void Arguments_wrong_on_their_own_are_the_caller_s_mistake()
    {
        KerfAssert.Throws<ArgumentException>(() => Spline.Make([P(0, 0)]));
        KerfAssert.Throws<ArgumentException>(() => Spline.Make([P(0, 0), P(1, 1)], periodic: true));
        KerfAssert.Throws<ArgumentException>(() => Spline.Make([new SplinePoint(P(0, 0)) { Weight = 0 }, P(1, 1)]));
        KerfAssert.Throws<ArgumentException>(() => Spline.Make([new SplinePoint(P(0, 0)) { Weight = double.NaN }, P(1, 1)]));
        KerfAssert.Throws<ArgumentException>(() => Spline.Make([new SplinePoint(P(0, 0)).With(new SplineTangent.Along(new Vector3D(0, 0, 0))), P(1, 1)]));
        KerfAssert.Throws<ArgumentException>(() => Spline.Make([P(double.NaN, 0), P(1, 1)]));
    }

    [Fact]
    public void Splines_are_made_alike_from_many_threads()
    {
        SplinePoint[] points = [new SplinePoint(P(0, 0)).With(new SplineTangent.TangentTo(Frame3D.XZ)), P(3, 5, 1), P(7, -2, 2), new SplinePoint(P(10, 1)).With(new SplineTangent.Along(new Vector3D(1, 1, 0)))];
        var expected = new Spline(points).Edge;
        var made = new Edge[32];
        Parallel.For(0, 32, new ParallelOptions { MaxDegreeOfParallelism = 8 }, i => made[i] = new Spline(points).Edge);
        Assert.All(made, e => Assert.True(Identical(e, expected)));
    }

    // The points and conditions turned about an axis through the origin, then moved
    private static SplinePoint[] Turned(IEnumerable<SplinePoint> points, Vector3D axis, double angle, Vector3D move)
    {
        Vector3D Turn(Vector3D v) => v * Math.Cos(angle) + axis.Cross(v) * Math.Sin(angle) + axis * (axis.Dot(v) * (1 - Math.Cos(angle)));
        return [.. points.Select(p => p with
        {
            Point = P(0, 0) + Turn(p.Point - P(0, 0)) + move,
            Tangents = [.. p.Tangents.Select(t => t switch
            {
                SplineTangent.Along a => new SplineTangent.Along(Turn(a.Direction)),
                SplineTangent.TangentTo a => (SplineTangent)new SplineTangent.TangentTo(Frame3D.At(P(0, 0), zDirection: Turn((Vector3D)a.Plane.ZDirection))),
                _ => throw new InvalidOperationException(),
            })],
        })];
    }

    // GitHub issue 104: 22.575085 at 20 degrees, 22.759240 at 45 and 22.950714 at 70
    [Theory]
    [InlineData(0)]
    [InlineData(20)]
    [InlineData(45)]
    [InlineData(70)]
    [InlineData(90)]
    [InlineData(200)]
    public void A_spline_with_a_tangent_keeps_its_length_as_it_is_turned(double degrees)
    {
        SplinePoint[] points = [new SplinePoint(P(0, 0)).With(new SplineTangent.Along(new Vector3D(0, 1, 0))), P(10, 0), P(20, 5)];
        var spline = Spline.Make(Turned(points, new Vector3D(0, 0, 1), degrees * Math.PI / 180, Vector3D.Zero)).Value;
        Assert.Equal(23.178303, spline.Edges()[0].Length, 6);
    }

    [Fact]
    public void A_spline_turned_and_moved_in_space_is_the_same_curve_turned()
    {
        var flat = Frame3D.At(P(0, 0), zDirection: new Vector3D(1, 2, -1));
        SplinePoint Along(Point3D p, double x, double y, double z) => new SplinePoint(p).With(new SplineTangent.Along(new Vector3D(x, y, z)));
        (SplinePoint[] Points, bool Periodic)[] cases =
        [
            ([Along(P(0, 0), 1, 0, 0), P(4, 3, 1), P(9, -1, 2)], false),
            ([Along(P(0, 0), 1, 2, 3), P(4, 3, 1), Along(P(9, -1, 2), 0, -1, 1) with { Weight = 1.5 }, P(12, 0, 5)], false),
            ([P(0, 0), P(4, 3, 1), P(9, -1, 2), Along(P(12, 0, 5), 0, 0, 2)], false),
            ([Along(P(0, 0), 0, 0, 1), Along(P(5, 1, 2), 1, 1, 0)], false),
            ([Along(P(0, 0), 1, 1, 0), P(8, 1, 3), P(3, 7, -2)], true),
            ([P(0, 0), new SplinePoint(P(4, 3, 1)).With(new SplineTangent.TangentTo(flat)), P(9, -1, 2)], false),
            // Through two points, the free direction a plane projects was rounding: the shape came of the turn
            ([new SplinePoint(P(0, 0)).With(new SplineTangent.TangentTo(flat)), P(4, 3, 1)], false),
            ([Along(P(0, 0), 0, 0, 1), new SplinePoint(P(4, 3, 1)).With(new SplineTangent.TangentTo(flat))], false),
        ];
        var axis = new Vector3D(2, -3, 5).Normalized();
        var move = new Vector3D(7, -20, 11);
        for (int c = 0; c < cases.Length; c++)
        {
            var (points, periodic) = cases[c];
            var edge = Spline.Make(points, periodic).Value.Edge;
            for (int k = 1; k < 8; k++)
            {
                var turned = Spline.Make(Turned(points, axis, k * 0.8, move), periodic).Value.Edge;
                for (int i = 0; i <= 20; i++)
                {
                    var expected = Turned([new SplinePoint(edge.PositionAt(i / 20.0))], axis, k * 0.8, move)[0].Point;
                    Assert.True(expected.DistanceTo(turned.PositionAt(i / 20.0)) < 1e-7, $"case {c}, turn {k}, at {i / 20.0}");
                }
            }
        }
    }

    [Fact]
    public void A_plane_condition_through_two_points_takes_the_line_between_them()
    {
        // The line's direction projected into the plane; it was whatever rounding left of a curve standing still there
        var spline = Spline.Make([new SplinePoint(P(0, 0)).With(new SplineTangent.TangentTo(Frame3D.XY)), P(3, 4, 5)]).Value;
        Assert.True(Angle(TangentThrough(spline, P(0, 0)), new Vector3D(3, 4, 0)) < 1e-9);
    }

    [Fact]
    public void Tangents_along_the_axes_of_a_flat_curve_make_the_same_spline_as_ever()
    {
        // Bit for bit the kernel's own scaling, as before 0.13.0 (decision 82802)
        Point3D[] at = [P(0, 0), P(3, 5), P(7, -2), P(10, 1)];
        Vector3D[] tangents = [new(0, 1, 0), Vector3D.Zero, new(-1, 0, 0), new(1, 0, 0)];
        var parameters = new double[at.Length];
        for (int i = 1; i < at.Length; i++)
            parameters[i] = parameters[i - 1] + at[i - 1].DistanceTo(at[i]);
        var kernel = BSplineCurve3D.Interpolate(at, new InterpolationOptions { Tangents = [.. tangents], Parameters = [.. parameters], Tolerance = 1e-6 }).Value;
        var spline = Spline.Make(at.Zip(tangents, (p, t) => t.Magnitude > 0 ? new SplinePoint(p).With(new SplineTangent.Along(t)) : p)).Value;
        Assert.True(Identical(EdgeExtensions.FromCurve(kernel), spline.Edge));
    }
}
