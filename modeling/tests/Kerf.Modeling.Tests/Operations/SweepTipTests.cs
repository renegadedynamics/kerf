// Kernel decision 93804: a multi-section sweep of a face and a point dropped the point without a word and swept the face
// alone, a cylinder of 785.4 where the cone of 261.8 was asked. The point is now the sweep's tip; anywhere else it is
// refused
using Kerf.Construction;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Operations;

using Kerf.Modeling;

public class SweepTipTests
{
    private static readonly Wire Ring = ShapeFactory.FromEdges([ShapeFactory.Circle(new Circle3D(new Frame3D(new Point3D(5, 0, 0), Direction3D.UnitZ), 5)).Value]).Value;
    private static readonly Face Disc = ShapeFactory.FromWire(Ring).Value;
    private static readonly Edge Path = ShapeFactory.Line(new Point3D(5, 0, 0), new Point3D(5, 0, 10)).Value;
    private static readonly double Cone = Math.PI * 25 * 10 / 3;

    [Fact]
    public void A_face_swept_to_a_point_is_the_cone()
    {
        var swept = Sweep(new IShape[] { Disc, Vertex.VertexAt(new Point3D(5, 0, 10)) }, Path, new ModelSweepOptions { Multisection = true });
        Assert.True(swept.IsSuccess, swept.IsFailure ? swept.Error!.Message : null);
        Assert.Single(swept.Value.Shape.Solids());
        Assert.Equal(Cone, swept.Value.Shape.Volume, 6);
    }

    [Fact]
    public void A_point_swept_to_a_face_is_the_cone()
    {
        var swept = Sweep(new IShape[] { Vertex.VertexAt(new Point3D(5, 0, 0)), Placement.Translation(0, 0, 10) * Disc }, Path, new ModelSweepOptions { Multisection = true });
        Assert.True(swept.IsSuccess, swept.IsFailure ? swept.Error!.Message : null);
        Assert.Equal(Cone, swept.Value.Shape.Volume, 6);
    }

    [Fact]
    public void A_point_anywhere_else_is_refused()
    {
        var tip = Vertex.VertexAt(new Point3D(5, 0, 10));
        // Not a multi-section sweep: each section is swept alone, and a point sweeps nothing
        Assert.ThrowsAny<ArgumentException>(() => Sweep(new IShape[] { Disc, tip }, Path));
        // Curves with a point (it threw "The shape is null" from the kernel)
        Assert.ThrowsAny<ArgumentException>(() => Sweep(new IShape[] { Ring, tip }, Path, new ModelSweepOptions { Multisection = true }));
        // A point between sections
        Assert.ThrowsAny<ArgumentException>(() => Sweep(new IShape[] { Disc, Vertex.VertexAt(new Point3D(5, 0, 5)), Placement.Translation(0, 0, 10) * Disc },
                                                                 Path, new ModelSweepOptions { Multisection = true }));
    }
}
