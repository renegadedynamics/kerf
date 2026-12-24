// SurfaceLoft of curves of one edge (decision 84105, issue 154): an arc, a line or a spline, as an object or as its edge,
// is the wire of that edge. An object doesn't show whether it holds an edge or a wire, so the difference threw.
using Kerf.Construction;
using Kerf.Healing;

namespace Kerf.Modeling.Tests.Operations;

using static Kerf.Modeling.Operations;

public class SurfaceLoftCurveTests
{
    private static Point3D P(double x, double y, double z) => new(x, y, z);

    private static IShape Curve(string kind, double z) => kind switch
    {
        "arc" => new ThreePointArc(P(0, 0, z), P(5, 3 - z / 5, z), P(10, 0, z)),
        "line" => new Line(P(0, 0, z), P(10, z / 5, z)),
        _ => new Spline([P(0, 0, z), P(4, 2, z), P(7, 1 + z / 10, z), P(10, 0, z)]),
    };

    [Theory]
    [InlineData("arc", "arc")]
    [InlineData("line", "line")]
    [InlineData("spline", "spline")]
    [InlineData("arc", "spline")]
    public void Curves_of_one_edge_loft_as_their_wires_do(string first, string last)
    {
        IShape a = Curve(first, 0), b = Curve(last, 5);
        var expected = SurfaceLoft([Wire.FromEdges([a.Edges()[0]]).Value, Wire.FromEdges([b.Edges()[0]]).Value]).Value.Surface;
        var objects = SurfaceLoft([a, b]);
        Assert.True(objects.IsSuccess, objects.Error?.Message);
        var edges = SurfaceLoft([a.Edges()[0], b.Edges()[0]]);
        Assert.True(edges.IsSuccess, edges.Error?.Message);
        foreach (var surface in new[] { objects.Value.Surface, edges.Value.Surface })
        {
            Assert.True(surface.Faces().Single().Validate().IsValid);
            Assert.Equal(expected.Faces().Single().Area, surface.Faces().Single().Area, 1e-12);
            // Its rims are the curves given
            foreach (var given in new[] { a, b })
                foreach (double t in new[] { 0, 0.3, 0.7, 1 })
                    Assert.True(surface.Faces().Single().DistanceTo(given.Edges()[0].PositionAt(t)) < 1e-7);
        }
    }

    [Fact]
    public void A_curve_a_wire_and_a_point_mix()
    {
        var bent = new Polyline([P(0, 0, 0), P(5, 3, 0), P(10, 0, 0)]);
        var made = SurfaceLoft(new IShape[] { bent, Curve("arc", 5) });
        Assert.True(made.IsSuccess, made.Error?.Message);
        var tip = SurfaceLoft([Curve("arc", 0).Edges()[0], (Shape)ShapeFactory.VertexAt(P(5, 0, 8))]);
        Assert.True(tip.IsSuccess, tip.Error?.Message);
    }

    [Fact]
    public void Two_edges_apart_are_still_refused_and_messages_say_an_Edge()
    {
        var face = new Rectangle(4, 4).Faces()[0];
        var refused = Assert.ThrowsAny<ArgumentException>(() => SurfaceLoft([(Shape)face, Curve("arc", 5).Edges()[0]]));
        Assert.Contains("Section 0 is a Face, where a surface loft takes wires, edges and points.", refused.Message);
        var solid = Assert.ThrowsAny<ArgumentException>(() => Loft([(Shape)Curve("arc", 0).Edges()[0], Curve("arc", 5).Edges()[0]], ModelLoftOptions.Default));
        Assert.Contains("is an Edge, where", solid.Message);
        Assert.DoesNotContain("a Edge", solid.Message);
    }
}
