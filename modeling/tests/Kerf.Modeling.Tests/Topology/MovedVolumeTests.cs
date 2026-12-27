using Kerf.Measurement;

namespace Kerf.Modeling.Tests;

/// <summary>
/// <c>Volume</c> of a solid moved or turned is its original's, the figure the kernel keeps for its <c>TShape</c> in its own
/// frame (kernel decisions 3020 and 3097): the same bits as the original's, measured once, negative where it's reversed; a
/// mirrored placement is measured as placed, and a parallel scope integrates at home, the same bits.
/// </summary>
public class MovedVolumeTests
{
    private static long Bits(double value) => BitConverter.DoubleToInt64Bits(value);

    // Integrated now, as placed, never read from the kernel's table
    private static double AsPlaced(Shape shape) => MeasureOperations.IntegratedVolume(shape, MassOptions.Default);

    private static Shape Placed(Shape shape, Transform3D transform) => shape.MovedAsPlacement(new Placement(transform));

    // A torus, a sphere less a box (a Boolean's result, which its check measured) and a loft from a rectangle to a circle
    public static TheoryData<string> Solids => ["torus", "sphere less box", "loft"];

    private static Shape Made(string name) => name switch
    {
        "torus" => new Torus(6, 1.5).Shape,
        // A part's cut, which carries the kernel's warning that it couldn't orient a shape; a kernel shape's can't (decision 3031)
        "sphere less box" => (new Sphere(5) - Placement.Translation(3, 3, 3) * new Box(6, 6, 6)).Shape,
        _ => (Solid)global::Kerf.Construction.Sweeps.Loft([
            global::Kerf.Construction.ShapeFactory.Polygon([Frame3D.XY.FromLocalCoordinates(new Point3D(10 / 2.0, 6 / 2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(10 / 2.0, 6 / -2.0, 0)),
                          Frame3D.XY.FromLocalCoordinates(new Point3D(10 / -2.0, 6 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(10 / -2.0, 6 / 2.0, 0))], closed: true).Value,
            global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(new Frame3D(new Point3D(0, 0, 12), Direction3D.UnitZ), 4)).Value]).Value]).Value.Shape,
    };

    private static readonly Transform3D[] Motions =
    [
        new Transform3D().WithTranslation(new Vector3D(3, 0, 0)),
        new Transform3D().WithTranslation(new Vector3D(1.6e4, -17.734, 7.5)),
        new Transform3D().WithRotation(new Axis3D(Point3D.Origin, Direction3D.UnitZ), Math.PI / 2),
        new Transform3D().WithRotation(new Axis3D(new Point3D(1, 2, 3), new Direction3D(1, 1, 0)), 0.576) * new Transform3D().WithTranslation(new Vector3D(0, 0, 40)),
    ];

    [Theory]
    [MemberData(nameof(Solids))]
    public void A_moved_or_turned_copy_has_its_originals_volume_measured_once(string name)
    {
        Shape solid = Made(name);
        double home = solid.Volume;
        Assert.Equal(Bits(AsPlaced(solid)), Bits(home));
        int measured = KeptVolumes.s_measured, read = KeptVolumes.s_read;
        foreach (Transform3D motion in Motions)
        {
            Shape moved = Placed(solid, motion);
            Assert.Equal(Bits(home), Bits(moved.Volume));
            Assert.Equal(Bits(-home), Bits(moved.Reversed().Volume));
            // A part moved by the operator, and a compound of copies, read it too
            Assert.Equal(Bits(home), Bits(((Part)(new Placement(motion) * new Part(solid))).Volume));
            // As placed, the integration differs from home's by its rounding
            Assert.Equal(home, AsPlaced(moved), 1e-12 * Math.Abs(home));
        }
        Assert.Equal(Bits(-home), Bits(solid.Reversed().Volume));
        Assert.Equal(Bits(home + home), Bits(new Part([Placed(solid, Motions[0]), Placed(solid, Motions[1])]).Volume));
        Assert.Equal(measured, KeptVolumes.s_measured);
        Assert.True(KeptVolumes.s_read - read >= 3 * Motions.Length);
    }

    [Fact]
    public void A_mirrored_copy_is_measured_as_placed()
    {
        Shape torus = new Torus(6, 1.5).Shape;
        double home = torus.Volume;
        Shape mirrored = Placed(torus, new Transform3D().WithMirror(new Frame3D(new Point3D(5e3, 0, 0), Direction3D.UnitX)));
        Assert.Equal(-1.0, mirrored.Placement.Transform.ScaleFactor);
        foreach (Shape placed in new[] { mirrored, mirrored.Reversed() })
        {
            Assert.Equal(Bits(AsPlaced(placed)), Bits(placed.Volume));
        }
        // As before: a placement with a mirror turns the faces' orientation, so the integration's sign, inside out
        Assert.Equal(-home, mirrored.Volume, 1e-12 * home);
    }

    [Fact]
    public void A_parallel_scope_integrates_the_copy_at_home_to_the_same_bits()
    {
        Shape solid = Made("sphere less box");
        double home = solid.Volume;
        Shape moved = Placed(solid, Motions[3]);
        int measured = KeptVolumes.s_measured, read = KeptVolumes.s_read;
        using (ParallelVolumes.Use())
        {
            Assert.Equal(Bits(home), Bits(moved.Volume));
            Assert.Equal(Bits(-home), Bits(moved.Reversed().Volume));
        }
        // Integrated, not read
        Assert.Equal((measured, read), (KeptVolumes.s_measured, KeptVolumes.s_read));
    }
}
