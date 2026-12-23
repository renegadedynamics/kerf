using Kerf.Construction;
using Kerf.Exchange;
using Kerf.Offsets;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests;

using Kerf.Modeling;

public partial class QuietWarningTests
{
    [Fact]
    public void A_spline_with_a_tangent_at_one_of_two_points_notes_that_it_stops_at_the_other()
    {
        var pulled = new SplinePoint(P(0, 0)).With(new SplineTangent.Along(new Vector3D(1, 1, 0)));
        Says(ModelingDiagnostics.SplineEndStops, Spline.Make([pulled, P(10, 0)]));
        Says(ModelingDiagnostics.SplineEndStops, Spline.Make([P(10, 0), pulled]));
        // A note is no failure of what can't carry it
        Assert.True(new Spline([pulled, P(10, 0)]).Edge.Length > 10);
        Quiet(Spline.Make(P(0, 0), P(10, 0)));
        Quiet(Spline.Make([pulled, P(10, 0), P(20, 5)]));
        Quiet(Spline.Make([pulled, new SplinePoint(P(10, 0)).With(new SplineTangent.Along(new Vector3D(1, 0, 0)))]));
    }

    [Theory]
    [InlineData(1e-2, 0)]
    [InlineData(1, 0)]
    [InlineData(1, 1e5)]
    [InlineData(1e3, 0)]
    public void Where_a_curve_stops_its_tangent_is_the_way_it_runs_there(double size, double far)
    {
        // Its derivative there is nought, or what rounding leaves of it, which pointed anywhere; at 1000 times the size the end's
        // parameter is found a hair past it, where the curve runs back. The curve's Bézier form gives the way in: its middle
        // control points at 1/3 and at the end itself, so it comes in along (10, 0) less the first of them, (2, -1)
        Point3D Q(double x, double y) => new(far + x * size, far + y * size, 0);
        var pulled = new SplinePoint(Q(0, 0)).With(new SplineTangent.Along(new Vector3D(1, 1, 0)));
        var ends = new Spline([pulled, Q(10, 0)]).Edges()[0];
        var starts = new Spline([new SplinePoint(Q(10, 0)), pulled]).Edges()[0];
        Vector3D near = new Vector3D(2, -1, 0).Normalized(), away = new Vector3D(-4, -1, 0).Normalized();
        void Is(Vector3D expected, Vector3D made) => Assert.True((expected - made).Magnitude < 1e-3, $"{made} for {expected}");
        Is(near, ends.TangentAt(1 - 1e-8));
        Is(near, ends.TangentAt(1));
        Is(near, ends.TangentAt(Q(10, 0)));
        Is(near, ends.TangentAt(ends.Length, PositionMode.Length));
        Is(-near, ends.Reversed().TangentAt(0));
        Is(-near, ends.Reversed(true).TangentAt(0));
        Is(away, starts.TangentAt(1e-8));
        Is(away, starts.TangentAt(0));
        Is(-away, starts.Reversed().TangentAt(1));
        // As part of a wire, whichever edge the place falls on
        var wire = Kerf.Construction.ShapeFactory.FromEdges([ends, new Line(Q(10, 0), Q(5, -10)).Edges()[0]]).Value;
        Is(near, wire.Edges()[0].TangentAt(1));
        // What asks for the tangent works: a piece of the curve from the stop
        foreach (var (piece, from, to) in new[] { (ends.Trim(1, 0.5), 1.0, 0.5), (ends.Reversed().Trim(0, 0.5), 1.0, 0.5) })
        {
            Assert.True(piece.PositionAt(0).DistanceTo(ends.PositionAt(from)) < 1e-6 * size);
            Assert.True(piece.PositionAt(1).DistanceTo(ends.PositionAt(to)) < 1e-6 * size);
        }
    }

    [Fact]
    public void A_corner_where_a_curve_stops_is_filleted_and_tapered()
    {
        var pulled = new SplinePoint(P(0, 0)).With(new SplineTangent.Along(new Vector3D(1, 1, 0)));
        var stops = new Spline([pulled, P(10, 0)]).Edges()[0];
        var wire = Kerf.Construction.ShapeFactory.FromEdges([stops, new Line(P(10, 0), P(5, -10)).Edges()[0], new Line(P(5, -10), P(0, 0)).Edges()[0]]).Value;
        var face = new Sketch([Kerf.Construction.ShapeFactory.FromWires(wire, []).Value]);
        // Against the same face with the curve cut 1e-5 short of its end: 0.0593419 off, and 58.56889 tapered
        var filleted = Fillet(face, [face.Vertices().MinBy(v => v.Point.DistanceTo(P(10, 0)))], 0.5).Value;
        Assert.Equal(0.059342, face.Area - filleted.Area, 5);
        Assert.Equal(58.5689, Extrude(face, 1, new ModelExtrudeOptions { Taper = Angle.FromDegrees(5) }).Value.Volume, 2);
    }

    [Fact]
    public void A_short_handle_keeps_its_direction_and_a_cusp_has_none()
    {
        Assert.True((new Bezier([P(0, 0), P(10, 0), P(10, 10 - 1e-7), P(10, 10)]).TangentAt(1) - new Vector3D(0, 1, 0)).Magnitude < 1e-6);
        // A handle on its end, at either end, and two of them
        Assert.True((new Bezier([P(0, 0), P(0, 0), P(10, 10), P(20, 0)]).TangentAt(0) - new Vector3D(1, 1, 0).Normalized()).Magnitude < 1e-6);
        Assert.True((new Bezier([P(0, 0), P(10, 10), P(20, 0), P(20, 0)]).TangentAt(1) - new Vector3D(1, -1, 0).Normalized()).Magnitude < 1e-6);
        Assert.True((new Bezier([P(0, 0), P(0, 0), P(0, 0), P(20, 0)]).TangentAt(0) - new Vector3D(1, 0, 0)).Magnitude < 1e-6);
        // Crossed handles of a cusp: the curve stops half way and turns back
        var cusp = new Bezier([P(0, 0), P(10, 10), P(0, 10), P(10, 0)]);
        Assert.Equal(ModelingDiagnostics.NotMeasurable, Assert.Throws<ModelingException>(() => cusp.TangentAt(0.5)).Diagnostics[0].Code);
    }

    [Fact]
    public void Reversing_a_reversed_edge_turns_it_round_with_or_without_its_curve_rebuilt()
    {
        foreach (Edge edge in new[] { new Line(P(0, 0), P(10, 0)).Edges()[0], new CenterArc(P(0, 0), 5, Angle.FromDegrees(10), Angle.FromDegrees(80)).Edges()[0] })
            foreach (Edge given in new[] { edge, edge.Reversed() })
                foreach (bool rebuilt in new[] { true, false })
                {
                    var turned = given.Reversed(rebuilt);
                    Assert.True(turned.PositionAt(0).DistanceTo(given.PositionAt(1)) < 1e-9);
                    Assert.True(turned.PositionAt(1).DistanceTo(given.PositionAt(0)) < 1e-9);
                    if (rebuilt)
                        Assert.True(turned.IsForward);
                }
    }

    [Fact]
    public void ConnectEdges_says_a_branch_and_a_repeated_edge()
    {
        Edge E(Point3D a, Point3D b) => new Line(a, b).Edges()[0];
        Edge a = E(P(0, 0), P(10, 0)), b = E(P(10, 0), P(20, 5)), c = E(P(10, 0), P(20, -5));
        Says(ModelingDiagnostics.EdgesBranch, ConnectEdges([a, b, c]));
        Says(ModelingDiagnostics.EdgesRepeated, ConnectEdges([a, b, a]));
        Says(ModelingDiagnostics.EdgesRepeated, ConnectEdges([a, b, E(P(10, 0), P(0, 0))]));
        // An arc and its chord share both ends and are two edges; separate chains, a closed one and a circle are ordinary
        Quiet(ConnectEdges([a, new RadiusArc(P(0, 0), P(10, 0), 8).Edges()[0]]));
        Quiet(ConnectEdges([a, b, E(P(50, 0), P(60, 0))]));
        Quiet(ConnectEdges(new Rectangle(10, 10).Edges()));
        Quiet(ConnectEdges(new Circle(5).Edges()));
        // An edge shorter than the tolerance is no branch of the two it joins
        Quiet(ConnectEdges([a, E(P(10, 0), P(10.2, 0)), E(P(10.2, 0), P(20, 5))], 0.5));
    }

    [Fact]
    public void Trace_says_faces_out_of_one_plane()
    {
        Says(ModelingDiagnostics.TraceNotFlat, Trace(new Polyline(P(0, 0, 0), P(20, 0, 0), P(20, 0, 15)), 2));
        Quiet(Trace(new Polyline(P(0, 0, 0), P(20, 0, 0), P(20, 15, 0)), 2));
        Quiet(Trace(new Line(P(0, 0, 0), P(10, 5, 15)), 2));
        Quiet(Trace(new CenterArc(P(0, 0, 3), 10, Angle.FromDegrees(0), Angle.FromDegrees(120)), 2));
        // Paths that start along Z have no direction across them in the XY plane
        Assert.Equal(30, Quiet(Trace(new Line(P(0, 0, 0), P(0, 0, 15)), 2)).Area, 9);
        Assert.Equal(30, Quiet(Trace(new Line(P(0, 0, 15), P(0, 0, 0)), 2)).Area, 9);
        Assert.Equal(2 * 35, Quiet(Trace(new Polyline(P(0, 0, 0), P(0, 0, 15), P(0, 20, 15)), 2)).Area, 9);
        // Two lines at two heights are each flat
        Quiet(Trace((IEnumerable<IShape>)[new Line(P(0, 0, 0), P(10, 0, 0)), new Line(P(0, 5, 3), P(10, 5, 3))], 2));
    }

    [Fact]
    public void A_polyline_says_where_it_doubles_back_or_crosses_itself()
    {
        var code = ModelingDiagnostics.PolylineCrossesItself;
        Says(code, Polyline.Make(P(0, 0), P(10, 0), P(5, 0)));
        Says(code, Polyline.Make(P(0, 0), P(10, 0), P(0, 0)));
        Says(code, Polyline.Make([P(0, 0), P(10, 0), P(5, 0)], close: true));
        Says(code, Polyline.Make([P(0, 0), P(10, 10), P(10, 0), P(0, 10)], close: true));
        Says(code, Polyline.Make(P(0, 0), P(10, 0), P(10, 10), P(5, 10), P(5, -4)));
        Says(code, Polyline.Make(P(0, 0), P(10, 0), P(10, 10), P(5, 0)));                 // touches, its end on a side
        Says(code, Polyline.Make(P(0, 0), P(30, 0), P(30, 5), P(20, 0), P(10, 0)));        // runs along itself

        Quiet(Polyline.Make(P(0, 0), P(10, 0)));
        Quiet(Polyline.Make(P(0, 0), P(10, 0), P(20, 0)));
        Quiet(Polyline.Make([P(0, 0), P(10, 0), P(10, 10)], close: true));
        Quiet(Polyline.Make(P(0, 0), P(10, 0), P(10, 10), P(0, 10), P(0, 0)));             // closed by hand
        Quiet(Polyline.Make([P(0, 0), P(10, 0), P(10, 10), P(0, 0)], close: true));        // and by both
        Quiet(Polyline.Make(P(0, 0), P(10, 0), P(0, 1e-3)));                               // a sharp corner
        Quiet(Polyline.Make(P(0, 0, 0), P(10, 10, 0), P(10, 0, 5), P(0, 10, 5)));          // passes over itself
    }

    [Theory]
    [InlineData(0)]
    [InlineData(30)]
    [InlineData(90)]
    public void A_hatch_of_many_lines_is_looked_at_whole(double degrees)
    {
        // Lines side by side overlap along most ways: the search takes one across them, however they run, and finds a last
        // segment that crosses the others half way
        var turn = Transform3D.Rotation(Axis3D.ZAxis, Angle.FromDegrees(degrees));
        var hatch = Enumerable.Range(0, 8000).Select(i => P(i % 4 is 1 or 2 ? 1000 : 0, i / 2 * 0.2)).Select(p => p.Transformed(turn)).ToList();
        Quiet(Polyline.Make(hatch));
        Says(ModelingDiagnostics.PolylineCrossesItself, Polyline.Make([.. hatch, P(500, 300).Transformed(turn)]));
    }
}
