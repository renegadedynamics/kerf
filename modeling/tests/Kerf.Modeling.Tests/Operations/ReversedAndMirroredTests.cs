// Lane PFA's features on faces turned over and on mirrored parts, where an orientation read wrong puts a side, a wall or a head on the
// wrong side
using static Kerf.Modeling.Operations;
using static Kerf.Modeling.Tests.Operations.PartFeatureWorlds;

namespace Kerf.Modeling.Tests.Operations;

using Kerf.Modeling;

public class ReversedAndMirroredTests
{
    private static Point3D P(double x, double y, double z = 0) => new(x, y, z);

    // A 40 x 30 face with a hole of radius 5, turned over: its normal down
    private static Face Under() => (Face)(-new Rectangle(40, 30).Subtract(new Circle(5)).Value.Faces()[0]);

    [Fact]
    public void A_face_turned_over_is_extruded_down_and_its_second_side_up()
    {
        var under = Under();
        Assert.Equal(-1, under.NormalAt().Z, 1e-12);
        var area = 1200 - 25 * Math.PI;
        var part = Made(Extrude(under, 3, new ModelExtrudeOptions { SecondAmount = 5 }), 8 * area);
        Assert.Equal((-3.0, 5.0), Heights(part));
        Assert.Equal((-4.0, -1.0), Heights(Made(Extrude(under, 3, new ModelExtrudeOptions { StartOffset = 1 }), 3 * area)));
        var slab = Placement.Translation(0, 0, -20) * new Box(100, 100, 10);
        Assert.Equal((-13.0, 0.0), Heights(Made(Extrude(under, Until.Next, slab, new ModelExtrudeOptions { EndOffset = -2 }), 13 * area)));
    }

    [Fact]
    public void A_face_turned_over_keeps_its_walls_inside_it()
    {
        var part = Made(Extrude(Under(), 5, new ModelExtrudeOptions { Thin = ThinWall.Inside(2) }), 5 * (1200 - 36 * 26 + 24 * Math.PI), solids: 2);
        Assert.Equal((-5.0, 0.0), Heights(part));
    }

    [Fact]
    public void A_mirrored_plates_holes()
    {
        // 40 x 30 x 10 with a step 4 high on its left half before the mirror, on its right after: the far head finds the lower face
        var plate = (Part)Mirror((Part)(new Box(40, 30, 10) + Placement.Translation(-10, 0, -7) * new Box(20, 30, 4)), Frame3D.YZ);
        var far = new ModelHoleOptions { FarSide = true };
        var volume = 12000 + 2400;
        Made(CutCounterBoreHole(plate, [Placement.Translation(10, 0, 5)], 2, 4, 3, options: far), volume - 14 * 4 * Math.PI - 3 * 12 * Math.PI);
        Made(CutCounterBoreHole(plate, [Placement.Translation(-10, 0, 5)], 2, 4, 3, options: far), volume - 10 * 4 * Math.PI - 3 * 12 * Math.PI);
        var point = 4 * Math.PI * 2 / Math.Tan(59 * Math.PI / 180) / 3;
        Made(CutHole(plate, [Placement.Translation(10, 0, 5)], 2, 11, new ModelHoleOptions { DrillPoint = ModelHoleOptions.UsualDrillPoint }), volume - 44 * Math.PI - point);
    }

    [Fact]
    public void A_mirrored_profile_turns_and_stops_where_its_mirror_image_does()
    {
        // A 4 x 6 section 10 out from the axis, turned to a mirrored wall: a quarter turn less the wall's half thickness
        var section = Placement.FromFrame(Frame3D.At(P(10, 0, 0), zDirection: new Vector3D(0, -1, 0), xDirection: new Vector3D(1, 0, 0))) * new Rectangle(4, 6);
        var wall = Placement.Translation(0, 15, 0) * new Box(2, 30, 20);
        var plain = Revolve(section, Axis3D.ZAxis, Until.Next, wall);
        var mirrored = Revolve(Mirror(section, Frame3D.XZ), Axis3D.ZAxis, Until.Next, (Part)Mirror(wall, Frame3D.XZ),
                               new ModelRevolveOptions());
        Assert.True(plain.IsSuccess, plain.Error?.Message);
        // The section is its own mirror image and the wall is now the other way: one of the two turns a half further than the other
        Assert.True(mirrored.IsSuccess, mirrored.Error?.Message);
        // Turned a quarter, less the strip 1 wide the wall's half takes: 6 high times the ring sector 8 to 12 beyond x = 1
        static double Ring(double r) => (r * r * Math.Acos(1 / r) - Math.Sqrt(r * r - 1)) / 2;
        var quarter = 6 * (Ring(12) - Ring(8));
        var half = 6 * Math.PI * (144 - 64) / 2;
        double[] both = [.. new[] { plain.Value.Volume, mirrored.Value.Volume }.Order()];
        Assert.Equal(quarter, both[0], 1e-6);
        Assert.Equal(quarter + half, both[1], 1e-6);
        Assert.True(plain.Value.IsValid && mirrored.Value.IsValid);
    }

    private static (double, double) Heights(Part part)
    {
        var box = part.Bounds().Value;
        return (Math.Round(box.Minimum.Z, 6), Math.Round(box.Maximum.Z, 6));
    }
}
