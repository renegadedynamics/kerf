// A sweep's result is checked for folding or crossing itself (kernel decision 2866), a shell's too: a circle of radius 4.5
// swept round a bend of radius 3 came back a valid solid of exactly the Pappus volume, 599.58, though it passes through
// itself, and its shell unchecked. Also the 2D chamfers longer than their edges (decision 2867) and the multi-section
// sweep made a shell.
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests;

using Kerf.Modeling;

public class SweepCheckedTests
{
    private static Point3D P(double x, double y, double z = 0) => new(x, y, z);

    // A bend of radius 3, from (0, 0, 0) through (3, 3, 0) to (6, 0, 0)
    private static Wire Bend() => global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([new ThreePointArc(P(0, 0), P(3, 3), P(6, 0)).Edge]).Value;

    // A circle of radius 4.5 square to the bend's start
    private static Wire Wide() => global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.At(P(0, 0), new Vector3D(0, 0, 1), new Vector3D(0, 1, 0)), 4.5)).Value]).Value;

    private const string Folds = "construction.sweep-folds";

    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void A_sweep_round_a_bend_tighter_than_its_profile_fails(bool makeSolid)
    {
        // Solid.Sweep of a wire, deleted (decision 3039): the kernel's sweep, as the factory asked for it
        var failure = global::Kerf.Construction.Sweeps.Sweep(Wide(), Bend(), new global::Kerf.Construction.SweepOptions { MakeSolid = makeSolid });
        Assert.Equal(Folds, failure.Error!.Code.Value);
    }

    [Fact]
    public void A_shell_swept_round_a_bend_tighter_than_its_profile_fails()
    {
        // Measured before it is built (kernel decision 86004): the profile reaches past the bend's centre
        var made = Sweep(Wide(), Bend(), new ModelSweepOptions { Clean = false });
        Assert.True(made.IsFailure);
        Assert.Equal(ModelingDiagnostics.SweepTooTight, made.Error!.Code);
    }

    [Fact]
    public void The_sweep_operation_says_it_folds()
    {
        var made = Sweep([global::Kerf.Construction.ShapeFactory.FromWire(Wide()).Value], Bend());
        Assert.True(made.IsFailure);
        Assert.Equal(ModelingDiagnostics.SweepTooTight, made.Error!.Code);
    }

    [Fact]
    public void A_profile_that_fits_the_bend_is_swept()
    {
        // Radius 2 round the bend of radius 3: Pappus, the area times the length of the centre's path
        var swept = (Solid)global::Kerf.Construction.Sweeps.Sweep(global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.At(P(0, 0), new Vector3D(0, 0, 1), new Vector3D(0, 1, 0)), 2)).Value]).Value, Bend()).Value.Shape;
        Assert.True(swept.IsValid);
        Assert.Equal(Math.PI * 4 * 3 * Math.PI, swept.Volume, 6);
    }

    [Fact]
    public void A_multi_section_sweep_made_a_shell_is_a_shell()
    {
        var path = global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Line(P(0, 0), P(0, 0, 10)).Value]).Value;
        Wire[] profiles = [global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 2)).Value]).Value, global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY.Offset(10), 3)).Value]).Value];
        // Shell.SweepMulti, deleted (decision 3039): the kernel's sweep through the profiles, not closed into a solid
        var shell = (Shell)global::Kerf.Construction.Sweeps.Sweep([.. profiles], path, new global::Kerf.Construction.SweepOptions { MakeSolid = false }).Value.Shape;
        Assert.True(shell.IsValid);
    }

    // Both corners of a short side of a 10 by 2 rectangle
    private static (Wire Rectangle, List<Vertex> Corners) Rectangle()
    {
        var rectangle = global::Kerf.Construction.ShapeFactory.Polygon([Frame3D.XY.FromLocalCoordinates(new Point3D(10 / 2.0, 2 / 2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(10 / 2.0, 2 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(10 / -2.0, 2 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(10 / -2.0, 2 / 2.0, 0))], closed: true).Value;
        return (rectangle, rectangle.Vertices().Where(v => v.Center().X > 0).ToList());
    }

    [Theory]
    [InlineData(1.1)]
    [InlineData(1.5)]
    [InlineData(2.5)]
    [InlineData(3)]
    [InlineData(4)]
    public void A_2D_chamfer_longer_than_its_edge_is_refused(double length)
    {
        // At 2.5 it came back a valid face of the rectangle's area, its corners outside it
        var (rectangle, corners) = Rectangle();
        Assert.Equal("fillet.too-large", Assert.Throws<ModelingException>(() => rectangle.Chamfer2DOrThrow(length, length, corners)).Diagnostics[0].Code.Value);
        Assert.Equal("fillet.too-large", Assert.Throws<ModelingException>(() => global::Kerf.Construction.ShapeFactory.FromWire(rectangle).Value.Chamfer2DOrThrow(length, length, corners)).Diagnostics[0].Code.Value);
    }

    [Theory]
    [InlineData(0.9)]
    [InlineData(1.0)]
    public void A_2D_chamfer_that_fits_is_made(double length)
    {
        var (rectangle, corners) = Rectangle();
        Assert.Equal(20 - length * length, global::Kerf.Construction.ShapeFactory.FromWire(rectangle.Chamfer2DOrThrow(length, length, corners)).Value.Area, 9);
        Assert.Equal(20 - length * length, global::Kerf.Construction.ShapeFactory.FromWire(rectangle).Value.Chamfer2DOrThrow(length, length, corners).Area, 9);
    }
}
