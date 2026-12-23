// Kernel decision 82451: what a Part holds inside it is no distance from it. A Part's shape is a compound, and the distance
// looked for an inside only in a shape that is itself a solid, so a cylinder of 4 x 10 inside one of 30 x 80 was 26 away.
namespace Kerf.Modeling.Tests.Topology;

using Kerf.Measurement;
using Kerf.Modeling;

public class PartDistanceInsideTests
{
    private static Part Outer => new(new Cylinder(30, 80));

    private static Part Inner => new(new Cylinder(4, 10));

    [Fact]
    public void A_part_inside_another_is_no_distance_from_it()
    {
        Assert.Equal(0, Outer.DistanceTo(Inner));
        Assert.Equal(0, Inner.DistanceTo(Outer));
        Assert.Equal(Outer.Solids()[0].DistanceTo(Inner), Outer.DistanceTo(Inner));
        Assert.Equal([0.0], Outer.Distances(Inner));
        Result<DistanceResult> result = MeasureOperations.Distance((Shape)Outer, (Shape)Inner);
        Assert.Empty(result.Diagnostics);
        Assert.True(result.Value.IsInside);
    }

    [Fact]
    public void A_point_inside_a_part_is_its_own_closest_point()
    {
        var p = new Point3D(1, 2, 3);
        Assert.Equal((0.0, p, p), Outer.DistanceToWithClosestPoints(p));
        Assert.Equal((p, p), Outer.ClosestPoints(p));
    }

    [Fact]
    public void A_part_in_a_bore_or_outside_keeps_its_distance()
    {
        Part bored = Outer - new Cylinder(10, 80);
        Assert.Equal(6, bored.DistanceTo(Inner), 9);
        Assert.Equal(70, Outer.DistanceTo(new Part(Placement.Translation(104, 0, 0) * new Cylinder(4, 10))), 9);
    }

    // What a vertex has in common with a part is itself where it lies in it, as with the part's solid
    [Fact]
    public void A_vertex_inside_a_part_is_common_to_them()
    {
        Vertex vertex = global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(1, 2, 3));
        Assert.False((vertex & (Shape)Outer.Solids()[0]).IsDefault);
        Assert.False((vertex & (Shape)Outer).IsDefault);
    }
}
