// Curves joined from lines, arcs and splines, with smooth joins and the report of every join's angle (decision 84005)
using Kerf.Geometry;

namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;

public class CurveJoinTests
{
    private static Point3D P(double x, double y, double z = 0) => new(x, y, z);

    private static Diagnostic Error<T>(Result<T> result)
    {
        Assert.False(result.IsSuccess, "expected a failure");
        return result.Error!;
    }

    [Fact]
    public void Elements_join_end_to_start_and_every_join_is_reported()
    {
        var curve = Curve.Join([new Line(P(0, 0), P(10, 0)), new ThreePointArc(P(10, 0), P(15, 5), P(20, 0)), new Line(P(20, 0), P(20, -5))]).Value;
        Assert.Single(curve.Wires());
        var joins = curve.Joins().Value;
        Assert.Equal(2, joins.Length);
        Assert.Equal(P(10, 0), joins[0].Point);
        Assert.Equal(90, joins[0].Angle.Degrees, 9);   // the arc leaves straight up
        Assert.False(joins[0].Smooth);
        Assert.Equal(0, joins[1].Angle.Degrees, 9);    // the arc ends heading straight down, as the last line runs
        Assert.True(joins[1].Smooth);
        Assert.False(curve.IsClosed);
    }

    [Fact]
    public void A_gap_is_refused_saying_where_and_whether_reversing_would_close_it()
    {
        var gap = Error(Curve.Join([new Line(P(0, 0), P(10, 0)), new Line(P(10, 1), P(20, 0))]));
        Assert.Equal(ModelingDiagnostics.PathNotJoined, gap.Code);
        Assert.True(gap.TryGetValue("join", out double j) && j == 0);
        Assert.True(gap.TryGetValue("distance", out double d) && Math.Abs(d - 1) < 1e-12);
        var reversed = Error(Curve.Join([new Line(P(0, 0), P(10, 0)), new Line(P(20, 0), P(10, 0))]));
        Assert.Contains("reversed would start there", reversed.Message, StringComparison.Ordinal);
    }

    // Ends meet where they are closer than the larger of their vertices' tolerances, 1e-7 for curves Kerf makes, as
    // Wire.FromEdges joins them
    [Theory]
    [InlineData(0.5e-7, true)]
    [InlineData(0.99e-7, true)]
    [InlineData(1.01e-7, false)]
    [InlineData(5e-7, false)]
    public void A_gap_is_joined_within_the_ends_vertex_tolerance_and_refused_beyond(double gap, bool joins)
    {
        var a = new Line(P(-10, 0), P(0, 0));
        Assert.Equal(1e-7, a.Edge.LastVertex.Tolerance);
        var result = Curve.Join([a, new Line(P(gap, 0), P(10, 0))]);
        Assert.Equal(joins, result.IsSuccess);
        var smooth = Curve.Join([a, new Spline(P(gap, 0), P(5, 3), P(10, 0))], [0]);
        Assert.Equal(joins, smooth.IsSuccess);
        if (!joins)
        {
            Assert.Equal(ModelingDiagnostics.PathNotJoined, result.Error!.Code);
            Assert.True(result.Error.TryGetValue("distance", out double d) && Math.Abs(d - gap) < 1e-15);
            Assert.True(result.Error.TryGetValue("tolerance", out double t) && t == 1e-7);
        }
    }

    [Fact]
    public void A_join_s_index_is_into_Edges_even_where_they_are_listed_in_another_order_than_the_chain()
    {
        var e1 = new Line(P(0, 0), P(10, 0)).Edge;
        var e2 = new Line(P(10, 0), P(10, 10)).Edge;
        var e3 = new Line(P(10, 10), P(0, 10)).Edge;
        var wire = Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([e3, e1, e2]).Value;
        foreach (var curve in new[] { new Curve([wire]), new Curve(wire.AsShape()) })
        {
            var edges = curve.Edges();
            foreach (var join in curve.Joins().Value)
                Assert.True(edges[join.Index].EndPoint().DistanceTo(join.Point) <= 1e-9 || edges[join.Index].StartPoint().DistanceTo(join.Point) <= 1e-9 && !edges[join.Index].IsForward,
                            $"join at {join.Point}: edge {join.Index} runs {edges[join.Index].StartPoint()} to {edges[join.Index].EndPoint()}");
        }
    }

    [Fact]
    public void Lines_join_smoothly_only_where_collinear_else_the_angle_is_said()
    {
        var straight = Curve.Join([new Line(P(0, 0), P(10, 0)), new Line(P(10, 0), P(20, 0))], [0]).Value;
        Assert.True(straight.Joins().Value[0].Smooth);
        var bent = Error(Curve.Join([new Line(P(0, 0), P(10, 0)), new Line(P(10, 0), P(20, 1))], [0]));
        Assert.Equal(ModelingDiagnostics.JoinNotSmooth, bent.Code);
        Assert.True(bent.TryGetValue("angle", out double a) && Math.Abs(a - Math.Atan(0.1)) < 1e-12);
    }

    [Fact]
    public void A_spline_beside_a_line_or_arc_takes_its_direction()
    {
        var line = new Line(P(0, 0), P(10, 0));
        var spline = new Spline(P(10, 0), P(15, 6), P(20, 0));
        var arc = new ThreePointArc(P(20, 0), P(25, -3), P(30, 0));
        var curve = Curve.Join([line, spline, arc], [0, 1]).Value;
        var joins = curve.Joins().Value;
        Assert.All(joins, j => Assert.True(j.Angle.Radians <= 1e-9, $"join {j.Index}: {j.Angle}"));
        // The line and arc are as given
        Assert.True(curve.Edges()[0].IsGeometricallyEqual(line.Edge, 1e-9));
        Assert.True(curve.Edges()[2].IsGeometricallyEqual(arc.Edge, 1e-9));
    }

    [Theory]
    [InlineData(1e-3)]
    [InlineData(1e4)]
    public void Smooth_joins_hold_tiny_and_huge(double s)
    {
        Point3D Q(double x, double y) => new(x * s, y * s, 0);
        var curve = Curve.Join([new Line(Q(0, 0), Q(10, 0)), new Spline(Q(10, 0), Q(15, 6), Q(20, 0)), new ThreePointArc(Q(20, 0), Q(25, -3), Q(30, 0)),
                                new Spline(Q(30, 0), Q(35, 4), Q(40, 0))], [0, 1, 2]).Value;
        Assert.All(curve.Joins().Value, j => Assert.True(j.Angle.Radians <= 1e-9, $"join {j.Index}: {j.Angle}"));
        Assert.Equal(40 * s, curve.EndPoint().X, 9);
    }

    [Fact]
    public void Splines_joined_smoothly_share_the_direction_one_spline_through_them_would_have()
    {
        var a = new Spline(P(0, 0), P(5, 4), P(10, 0));
        var b = new Spline(P(10, 0), P(15, -4), P(20, 0, 3));
        var curve = Curve.Join([a, b], [0]).Value;
        var join = curve.Joins().Value[0];
        Assert.True(join.Angle.Radians <= 1e-9);
        var whole = new Spline(P(0, 0), P(5, 4), P(10, 0), P(15, -4), P(20, 0, 3)).Edge;
        var at = whole.ParameterAtPoint(P(10, 0));
        Assert.True(curve.Edges()[0].TangentAt(1).AngleTo(whole.TangentAt(at)).Radians <= 1e-9);
    }

    [Fact]
    public void A_spline_s_own_condition_at_a_join_that_disagrees_is_a_conflict()
    {
        var line = new Line(P(0, 0), P(10, 0));
        var spline = new Spline([new SplinePoint(P(10, 0)).With(new SplineTangent.Along(new Vector3D(0, 1, 0))), P(15, 6), P(20, 0)]);
        Assert.Equal(ModelingDiagnostics.SplineTangentsConflict, Error(Curve.Join([line, spline], [0])).Code);
    }

    [Fact]
    public void A_closed_chain_reports_its_closing_join_and_can_be_smooth_all_round()
    {
        var a = new Spline(P(10, 0), P(0, 10), P(-10, 0));
        var b = new Spline(P(-10, 0), P(0, -10), P(10, 0));
        var sharp = Curve.Join([a, b]).Value;
        Assert.True(sharp.IsClosed);
        Assert.Equal(2, sharp.Joins().Value.Length);
        Assert.False(sharp.Joins().Value[1].Smooth);
        var round = Curve.Join([a, b], [0, 1]).Value;
        Assert.All(round.Joins().Value, j => Assert.True(j.Angle.Radians <= 1e-9, $"join {j.Index}: {j.Angle}"));
        // The closing join asked where the curve doesn't close
        Assert.Equal(ModelingDiagnostics.PathNotJoined, Error(Curve.Join([new Line(P(0, 0), P(1, 0)), new Line(P(1, 0), P(1, 1))], [1])).Code);
    }

    [Fact]
    public void An_arc_and_a_spline_and_a_moved_spline_join_smoothly_and_a_spline_changed_by_an_operation_can_t_be_bent()
    {
        var arc = new ThreePointArc(P(0, 0), P(5, 5), P(10, 0));
        var moved = new Spline(P(0, 0), P(5, -6), P(10, 0)).Moved(Placement.Translation(10, 0, 0));
        var curve = Curve.Join([arc, moved], [0]).Value;
        Assert.True(curve.Joins().Value[0].Angle.Radians <= 1e-9);
        // A copy whose shape is new (mirrored) has points that no longer describe it
        var mirrored = new Spline(P(10, 0), P(15, 6), P(20, 0)).Mirrored(Frame3D.XZ.Offset(0));
        var refused = Curve.Join([arc, (Spline)mirrored.Moved(Placement.Translation(0, 0, 0))], [0]);
        Assert.False(refused.IsSuccess);
    }

    [Fact]
    public void Joins_of_a_curve_that_is_several_chains_is_a_failure()
    {
        var two = new Curve([new Line(P(0, 0), P(1, 0)).Edge, new Line(P(5, 0), P(6, 0)).Edge]);
        Assert.Equal(ModelingDiagnostics.PathNotJoined, Error(two.Joins()).Code);
        Assert.Empty(new Curve([new Line(P(0, 0), P(1, 0)).Edge]).Joins().Value);
    }

    [Fact]
    public void Arguments_wrong_on_their_own_are_the_caller_s_mistake()
    {
        KerfAssert.Throws<ArgumentException>(() => Curve.Join([]));
        KerfAssert.Throws<ArgumentException>(() => Curve.Join([new Line(P(0, 0), P(1, 0))], [1]));
        KerfAssert.Throws<ArgumentException>(() => Curve.Join([new Line(P(0, 0), P(1, 0))], [-1]));
    }
}
