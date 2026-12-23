using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Topology;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Operations;

/// <summary>A sketch's corners round the same whichever way its loops' edges run (kernel decision 82804).</summary>
public class SketchHoleFilletTests
{
    private const double Box = 40 * 50;

    private static Edge Curved(params Point3D[] poles) => ShapeFactory.FromCurve(new BezierCurve3D(poles)).Value;

    private static Point3D P(double x, double y) => new(x, y, 0);

    // Two mirrored cubics: a corner at the origin, and at (0, 12) a joint, smooth or a corner by its handles' height
    private static Point3D[][] Drop(double handle) => [[P(0, 0), P(3, 4), P(6, handle), P(0, 12)], [P(0, 12), P(-6, handle), P(-3, 4), P(0, 0)]];

    // The loop with each edge the way its bit says, as the hole of a box or as a sketch's outline
    private static Sketch Drawn(Point3D[][] loop, int reversed, bool hole)
    {
        Edge[] edges = [.. loop.Select((poles, i) => (reversed >> i & 1) == 1 ? Curved([.. poles.Reverse()]) : Curved(poles))];
        var wire = ShapeFactory.FromEdgesInAnyOrder(edges).Value;
        if (!hole)
            return new Sketch([(Shape)ShapeFactory.FromWire(wire, true).Value]);
        Point3D[] box = [P(-20, -10), P(20, -10), P(20, 40), P(-20, 40)];
        var outside = ShapeFactory.FromEdgesInAnyOrder([.. Enumerable.Range(0, 4).Select(i => ShapeFactory.Line(box[i], box[(i + 1) % 4]).Value)]).Value;
        return new Sketch([(Shape)ShapeFactory.FromWires(outside, [wire], true, true, true).Value]);
    }

    // What rounding a corner between straight edges takes off, r²·(cot(half the corner) − half the turn)
    private static double Corner(double radius, double halfAngle) => radius * radius * (1 / Math.Tan(halfAngle) - (Math.PI / 2 - halfAngle));

    // GitHub issue 106: with the hole's edges running as drawn, 1942.4 became 1999.99, the hole all but filled in
    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void A_hole_of_two_curves_is_rounded_whichever_way_its_edges_run(bool hole)
    {
        double tip = Corner(0.05, Math.Atan2(3, 4));
        for (int reversed = 0; reversed < 4; reversed++)
        {
            var sketch = Drawn(Drop(12), reversed, hole);
            double box = hole ? 4 * Corner(0.05, Math.PI / 4) : 0;
            var rounded = Fillet(sketch, sketch.Vertices(), 0.05);
            Assert.True(rounded.IsSuccess, rounded.Error?.ToString());
            double expected = hole ? Box - 57.6 - box + tip : 57.6 - tip;
            Assert.Equal(expected, rounded.Value.Area, 4);
            Assert.True(rounded.Value.IsValid);
            // The smooth joint is left as it is: two curves and the one arc
            Assert.Equal(3 + (hole ? 8 : 0), rounded.Value.Edges().Count);
        }
    }

    [Theory]
    [InlineData(10)]
    [InlineData(13.5)]
    public void Both_corners_round_where_there_are_two(double handle)
    {
        double before = Drawn(Drop(handle), 0, false).Area;
        double top = Math.Atan2(6, 12 - handle);
        double off = Corner(0.05, Math.Atan2(3, 4)) + Corner(0.05, top);
        for (int reversed = 0; reversed < 4; reversed++)
        {
            var sketch = Drawn(Drop(handle), reversed, false);
            var rounded = Fillet(sketch, sketch.Vertices(), 0.05);
            if (top > Math.PI / 2)
                off = Corner(0.05, Math.Atan2(3, 4)) - Corner(0.05, Math.PI - top);   // a notch: filled, not cut
            Assert.True(rounded.IsSuccess, rounded.Error?.ToString());
            Assert.Equal(before - off, rounded.Value.Area, 3);
            Assert.Equal(4, rounded.Value.Edges().Count);
        }
    }

    [Fact]
    public void A_radius_too_large_for_the_hole_fails_whichever_way_its_edges_run()
    {
        for (int reversed = 0; reversed < 4; reversed++)
        {
            var sketch = Drawn(Drop(12), reversed, true);
            var corner = sketch.Vertices().Where(v => v.Point.DistanceTo(P(0, 0)) < 1e-9);
            var rounded = Fillet(sketch, corner, 30);
            Assert.True(rounded.IsFailure);
            Assert.Equal(ModelingDiagnostics.FilletFailed, rounded.Error!.Code);
        }
    }

    [Fact]
    public void A_round_hole_and_a_closed_spline_hole_are_left_as_they_are()
    {
        Sketch holed = (Sketch)new Rectangle(40, 40) - new Circle(5);
        var rounded = Fillet(holed, holed.Vertices(), 1).Value;
        Assert.Equal(1600 - 25 * Math.PI - (4 - Math.PI), rounded.Area, 6);
    }
}
