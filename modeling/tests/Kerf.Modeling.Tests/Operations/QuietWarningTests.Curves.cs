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
        // Its derivative there is nought, or what rounding leaves of it, and no direction either way
        Assert.Equal(ModelingDiagnostics.NotMeasurable, Assert.Throws<ModelingException>(() => new Spline([pulled, P(10, 0)]).TangentAt(1)).Diagnostics[0].Code);
        Assert.Equal(ModelingDiagnostics.NotMeasurable, Assert.Throws<ModelingException>(() => new Spline([P(10, 0), pulled]).TangentAt(0)).Diagnostics[0].Code);

        // Nor at a thousand times the size, where the end's parameter is found a hair past it
        Assert.Equal(ModelingDiagnostics.NotMeasurable, Assert.Throws<ModelingException>(() => new Spline([pulled, P(10000, 0)]).TangentAt(1)).Diagnostics[0].Code);
        // Beside the stop the curve has a direction, onwards to the end
        Assert.True(new Spline([pulled, P(10, 0)]).TangentAt(0.9999).X > 0.8);

        Quiet(Spline.Make(P(0, 0), P(10, 0)));
        Quiet(Spline.Make([pulled, P(10, 0), P(20, 5)]));
        Quiet(Spline.Make([pulled, new SplinePoint(P(10, 0)).With(new SplineTangent.Along(new Vector3D(1, 0, 0)))]));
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
    }

    [Fact]
    public void Trace_says_faces_out_of_one_plane()
    {
        Says(ModelingDiagnostics.TraceNotFlat, Trace(new Polyline(P(0, 0, 0), P(20, 0, 0), P(20, 0, 15)), 2));
        Quiet(Trace(new Polyline(P(0, 0, 0), P(20, 0, 0), P(20, 15, 0)), 2));
        Quiet(Trace(new Line(P(0, 0, 0), P(10, 5, 15)), 2));
        Quiet(Trace(new CenterArc(P(0, 0, 3), 10, Angle.FromDegrees(0), Angle.FromDegrees(120)), 2));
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
}
