// A vertex's Position is its own point (decision 84504, issue 188); any other shape's is its placement's origin, as it was.
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Topology;

public class VertexPositionTests
{
    private static void AtItsPoint(IShape shape, int corners)
    {
        var vertices = shape.Vertices();
        Assert.Equal(corners, vertices.Count);
        foreach (var vertex in vertices)
        {
            Assert.Equal(vertex.Point, vertex.Position);
            Assert.True(vertex.Position.DistanceTo(vertex.Center()) < 1e-12);
            Assert.Equal(vertex.Point, ((Shape)vertex).Position);   // the same asked of the vertex as a plain shape
        }
        Assert.Equal(corners, vertices.Select(v => v.Position).Distinct().Count());
    }

    [Fact]
    public void A_corner_is_where_it_is_not_where_the_shape_was_put()
    {
        var box = new Box(10, 20, 30);
        AtItsPoint(box, 8);
        Assert.Contains(box.Vertices(), v => v.Position.DistanceTo(new Point3D(5, 10, 15)) < 1e-12);
        var placed = Placement.Translation(new Vector3D(100, -3, 7)) * (Placement.Rotation(Angle.FromDegrees(10), Angle.FromDegrees(20), Angle.FromDegrees(30)) * new Box(1, 2, 3));
        AtItsPoint(placed, 8);
        AtItsPoint(Placement.Translation(new Vector3D(4, 5, 6)) * (Part)(new Box(1, 2, 3) - new Cylinder(0.2, 5)), 10);
        // The value it gave until 0.14
        Assert.Single(placed.Vertices().Select(v => v.Placement.Origin).Distinct());
    }

    [Fact]
    public void Any_other_shapes_position_is_its_placements_origin_as_it_was()
    {
        var placed = Placement.Translation(new Vector3D(100, -3, 7)) * new Box(1, 2, 3);
        foreach (IShape shape in new IShape[] { placed, placed.Solids()[0], placed.Faces()[0], placed.Edges()[0], placed.Faces()[0].Wires()[0] })
            Assert.Equal(shape.Placement.Origin, shape.Position);
    }

    [Fact]
    public void The_tree_shows_a_corner_at_its_point()
    {
        var corner = new Box(10, 20, 30).Vertices().OrderByDistanceTo(new Point3D(5, 10, 15))[0];
        Assert.Contains("(5, 10, 15)", corner.ShowTopology(showCenter: false));
    }
}
