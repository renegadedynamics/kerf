using System.Reflection;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Operations;

using Kerf.Modeling;

/// <summary>
/// Holes cut into a part (<see cref="Operations.CutHole"/> and its counterbored and countersunk kin): through or blind,
/// from any face and at an angle, and the holes that can't be cut as asked failing with <c>modeling.hole-failed</c>.
/// Before these, a hole given no depth threw <see cref="ArgumentException"/> ("No depth provided"), as the objects and
/// their <c>Make…</c> twins did, and a through hole made by hand with a depth of the bounding box's diagonal (as Swarf did)
/// cut the material behind its start too, the far arm of a U channel included.
/// </summary>
public class HoleTests
{
    private const string HoleFailed = "modeling.hole-failed";

    // A plate 40 x 30 x 10, centred, so its top is at z = 5: 12000
    private static readonly Part Plate = new Box(40, 30, 10);

    private static Location At(double x, double y, double z, double zx = 0, double zy = 0, double zz = 1) =>
        new(new Plane(new Point3D(x, y, z), zDir: new Vector3D(zx, zy, zz)));

    private static readonly Location Top = At(0, 0, 5);

    private static void Near(double expected, double actual, double relative = 1e-7) =>
        Assert.True(Math.Abs(expected - actual) <= relative * Math.Abs(expected), $"expected {expected:R}, was {actual:R}");

    private static void Fails(Result<Part> result, string says)
    {
        Assert.True(result.IsFailure, "expected a failure");
        Assert.Equal(HoleFailed, result.Error!.Code.Value);
        Assert.Contains(says, result.Error.Message, StringComparison.Ordinal);
    }

    // ---- Through: the volume removed is the cylinder's, exactly ----

    [Fact]
    public void A_through_hole_goes_right_through_a_plate()
    {
        // Radius 2 through 10: 12000 - pi * 4 * 10. The box's six faces and the hole's wall: 7
        var holed = CutHole(Plate, [Top], 2).Value;
        Near(12000 - 40 * Math.PI, holed.Volume);
        Assert.Equal(7, holed.Faces().Count);
        Assert.True(holed.IsValid);
    }

    [Fact]
    public void A_through_hole_from_the_bottom_or_the_side_goes_through()
    {
        // From the bottom, Z down out of it: the same 40 pi. From the side at x = 20, along -x through 40: 160 pi
        Near(12000 - 40 * Math.PI, CutHole(Plate, [At(0, 0, -5, zz: -1)], 2).Value.Volume);
        Near(12000 - 160 * Math.PI, CutHole(Plate, [At(20, 0, 0, zx: 1, zz: 0)], 2).Value.Volume);
    }

    [Fact]
    public void A_through_hole_starting_in_the_air_above_goes_through()
    {
        // From 15 above the top, Z up: the hole meets the plate and goes through it, 40 pi
        Near(12000 - 40 * Math.PI, CutHole(Plate, [At(0, 0, 20)], 2).Value.Volume);
    }

    [Fact]
    public void A_through_hole_on_a_step_goes_through_what_is_below_it()
    {
        // A base 40 x 30 x 10 (z 0 to 10) and a block 20 x 30 x 10 on its right half (z 10 to 20): 18000. From the lower
        // step's top at x = -10: through 10, 40 pi. From the block's top at x = 10: through 20, 80 pi
        var stepped = new Box(40, 30, 10, align: new(Align.Center, Align.Center, Align.Min))
                      + new Pos(10, 0, 15) * new Box(20, 30, 10);
        Near(18000, stepped.Volume);
        Near(18000 - 40 * Math.PI, CutHole(stepped, [At(-10, 0, 10)], 2).Value.Volume);
        Near(18000 - 80 * Math.PI, CutHole(stepped, [At(10, 0, 20)], 2).Value.Volume);
        Near(18000 - 120 * Math.PI, CutHole(stepped, [At(-10, 0, 10), At(10, 0, 20)], 2).Value.Volume);
    }

    [Fact]
    public void Through_goes_on_past_a_cavity_through_the_material_beyond()
    {
        // A block 40 x 30 x 30 (z 0 to 30) with a closed void 20 x 20 x 10 inside (z 10 to 20): 36000 - 4000 = 32000.
        // Through from the top: 10 of material, 10 of air, 10 of material, so 20 of hole: 80 pi. Blind to 5: 20 pi
        var block = new Box(40, 30, 30, align: new(Align.Center, Align.Center, Align.Min)) - new Pos(0, 0, 15) * new Box(20, 20, 10);
        Near(32000, block.Volume);
        Near(32000 - 80 * Math.PI, CutHole(block, [At(0, 0, 30)], 2).Value.Volume);
        Near(32000 - 20 * Math.PI, CutHole(block, [At(0, 0, 30)], 2, depth: 5).Value.Volume);
    }

    // A U channel: a base 40 x 30 x 5 (z 0 to 5) and two arms 5 thick and 15 tall at x = -20 to -15 and 15 to 20:
    // 6000 + 2 * 2250 = 10500. Its left arm's inner face is at x = -15, facing +x across a gap of 30
    private static readonly Part Channel = new Box(40, 30, 5, align: new(Align.Center, Align.Center, Align.Min))
                                           + new Pos(-17.5, 0, 12.5) * new Box(5, 30, 15) + new Pos(17.5, 0, 12.5) * new Box(5, 30, 15);

    private static readonly Location InnerFace = At(-15, 0, 12.5, zx: 1, zz: 0);

    [Fact]
    public void Through_from_inside_a_channel_goes_through_the_arm_drilled_and_not_the_one_behind()
    {
        Near(10500, Channel.Volume);
        // Through the left arm: 5 of hole, 20 pi. Swarf's way, the object at a depth of the diagonal, cut both arms (40 pi):
        // the object cuts as far behind its start as ahead
        Near(10500 - 20 * Math.PI, CutHole(Channel, [InnerFace], 2).Value.Volume);
        Near(10500 - 40 * Math.PI, Channel.Subtract(InnerFace * new Hole(2, Channel.Shape.Bounds().Diagonal + 1)).Value.Volume);
        // A counterbore 4 across and 1 deep with it: 16 pi * 1 + 4 pi * 4 = 32 pi. Swarf's way bored the far arm out at
        // the counterbore's radius too: 112 pi
        Near(10500 - 32 * Math.PI, CutCounterBoreHole(Channel, [InnerFace], 2, 4, 1).Value.Volume);
        // Down through the floor between the arms, from z = 5: 5 of hole, 20 pi
        Near(10500 - 20 * Math.PI, CutHole(Channel, [At(0, 0, 5)], 2).Value.Volume);
    }

    [Fact]
    public void A_hole_at_an_angle_goes_through()
    {
        // Tilted 30 degrees from the plate's normal, the hole is a slanted cylinder between two parallel planes: its
        // cross-section, pi * 4, times its length along its axis between them, 10 / cos 30 (Cavalieri)
        var tilted = At(0, 0, 5, zx: Math.Sin(Math.PI / 6), zz: Math.Cos(Math.PI / 6));
        Near(12000 - 40 * Math.PI / Math.Cos(Math.PI / 6), CutHole(Plate, [tilted], 2).Value.Volume);
    }

    [Fact]
    public void A_hole_from_a_curved_face_inside_a_bore_clears_it()
    {
        // A tube of radii 10 and 5, 20 tall: 1500 pi. A hole of radius 1 from the bore's wall at (5, 0, 10) out through
        // the tube along +x. It removes, over its cross-section (y, z) of radius 1, the material between the inner and
        // outer surfaces: the integral of 2 sqrt(1 - y^2) (sqrt(100 - y^2) - sqrt(25 - y^2)) over y from -1 to 1. Starting
        // on a concave face, it has to clear the sliver above its start that a plane there would leave.
        var tube = new Cylinder(10, 20, align: new(Align.Center, Align.Center, Align.Min)) - new Cylinder(5, 20, align: new(Align.Center, Align.Center, Align.Min));
        var removed = Integrate(y => 2 * Math.Sqrt(1 - y * y) * (Math.Sqrt(100 - y * y) - Math.Sqrt(25 - y * y)), -1, 1);
        var holed = CutHole(tube, [At(5, 0, 10, zx: -1, zz: 0)], 1).Value;
        Near(1500 * Math.PI - removed, holed.Volume, 1e-6);
    }

    // Simpson's rule over the substitution y = sin t, which takes the square root's infinite slope at the ends out
    private static double Integrate(Func<double, double> f, double a, double b)
    {
        const int n = 20000;
        double G(double t) => f(Math.Sin(t)) * Math.Cos(t);
        var (ta, tb) = (Math.Asin(a), Math.Asin(b));
        var h = (tb - ta) / n;
        var sum = G(ta) + G(tb);
        for (var i = 1; i < n; i++)
            sum += G(ta + i * h) * (i % 2 == 1 ? 4 : 2);
        return sum * h / 3;
    }

    [Fact]
    public void A_counterbored_and_a_countersunk_hole_go_through()
    {
        // Counterbore radius 4, depth 3, hole radius 2 through 10: 16 pi * 3 + 4 pi * 7 = 76 pi; six faces, the
        // counterbore's wall and floor and the hole's wall: 9
        var bored = CutCounterBoreHole(Plate, [Top], 2, 4, 3).Value;
        Near(12000 - 76 * Math.PI, bored.Volume);
        Assert.Equal(9, bored.Faces().Count);
        // A countersink of radius 4 at 90 degrees is a cone 4 deep, its radius 2 at a depth of 2. The hole, 40 pi, and the
        // cone's frustum from radius 4 to 2 outside it: pi * 2 / 3 * (16 + 8 + 4) - 4 pi * 2 = 32 pi / 3. Six faces, the
        // cone's and the hole's wall: 8
        var sunk = CutCounterSinkHole(Plate, [Top], 2, 4, counterSinkAngle: 90).Value;
        Near(12000 - 40 * Math.PI - 32 * Math.PI / 3, sunk.Volume);
        Assert.Equal(8, sunk.Faces().Count);
    }

    [Fact]
    public void A_blind_hole_goes_to_its_depth()
    {
        // Radius 2, 4 deep: 16 pi; six faces, the wall and the floor: 8. Counterbored (4, 1) to 6: 16 pi + 4 pi * 5 = 36 pi
        var blind = CutHole(Plate, [Top], 2, depth: 4).Value;
        Near(12000 - 16 * Math.PI, blind.Volume);
        Assert.Equal(8, blind.Faces().Count);
        Near(12000 - 36 * Math.PI, CutCounterBoreHole(Plate, [Top], 2, 4, 1, depth: 6).Value.Volume);
    }

    [Theory]
    [InlineData(1e6)]
    [InlineData(-3e7)]
    public void A_through_hole_far_from_the_origin_goes_through(double offset)
    {
        var far = new Pos(offset, offset, offset) * Plate;
        Near(12000 - 40 * Math.PI, CutHole(far, [At(offset, offset, offset + 5)], 2).Value.Volume, 1e-6);
    }

    [Fact]
    public void A_through_hole_in_a_very_small_or_very_large_part_goes_through()
    {
        // The plate scaled by 1e-3 and by 1e4, with the hole: (12000 - 40 pi) times the cube of the scale
        foreach (var s in new[] { 1e-3, 1e4 })
        {
            var plate = new Box(40 * s, 30 * s, 10 * s);
            Near((12000 - 40 * Math.PI) * s * s * s, CutHole(plate, [At(0, 0, 5 * s)], 2 * s).Value.Volume, 1e-6);
        }
    }

    // ---- What the result records ----

    [Fact]
    public void A_through_hole_records_what_it_made_as_a_blind_one_does()
    {
        // The cut's history: the hole's wall is what the tool brought in (Select.Last), and the rims where it met the
        // plate are new, two through (top and bottom) and one blind, as a hole cut by hand with the object records
        var through = CutHole(Plate, [Top], 2).Value;
        Assert.NotNull(through.History);
        Assert.Contains(through.Faces(Select.Last), f => f.GeomType == GeomType.Cylinder);
        Assert.Equal(2, through.Edges(Select.New).Where(GeomType.Circle).Count);
        var blind = CutHole(Plate, [Top], 2, depth: 4).Value;
        var byHand = Plate.Subtract(Top * new Hole(2, 4)).Value;
        Assert.Equal(byHand.Faces(Select.Last).Count, blind.Faces(Select.Last).Count);
        Assert.Equal(byHand.Edges(Select.New).Count, blind.Edges(Select.New).Count);
    }

    // ---- What can't be cut as asked: a coded failure, never a throw or the part unchanged ----

    [Fact]
    public void A_hole_that_misses_the_part_fails()
    {
        Fails(CutHole(Plate, [At(100, 0, 5)], 2), "misses the part");
        // The second of two, named
        Fails(CutHole(Plate, [Top, At(100, 0, 5)], 2), "hole 2");
        // Starting below the plate, Z up, so cutting down away from it
        Fails(CutHole(Plate, [At(0, 0, -20)], 2), "misses the part");
        Fails(CutCounterSinkHole(Plate, [At(100, 0, 5)], 2, 4), "misses the part");
    }

    [Fact]
    public void A_blind_hole_that_ends_before_the_part_fails()
    {
        Fails(CutHole(Plate, [At(0, 0, 20)], 2, depth: 5), "doesn't reach the part");
    }

    [Fact]
    public void A_hole_that_would_remove_the_whole_part_fails()
    {
        Fails(CutHole(Plate, [Top], 100), "remove the whole part");
    }

    [Fact]
    public void A_hole_starting_inside_the_part_or_pointing_into_it_fails()
    {
        // From the plate's middle it would cut only from there down, half a hole
        Fails(CutHole(Plate, [At(0, 0, 0)], 2), "starts inside the part");
        // On the top with Z down, into the plate
        Fails(CutHole(Plate, [At(0, 0, 5, zz: -1)], 2), "points into it");
    }

    [Fact]
    public void Sizes_that_would_make_another_hole_fail()
    {
        Fails(CutHole(Plate, [Top], 0), "radius must be a positive number");
        Fails(CutHole(Plate, [Top], double.NaN), "radius must be a positive number");
        Fails(CutHole(Plate, [Top], 2, depth: 0), "depth must be a positive number");
        Fails(CutHole(Plate, [Top], 2, depth: double.PositiveInfinity), "depth must be a positive number");
        Fails(CutHole(Plate, [], 2), "No locations");
        Fails(CutHole(new Part(), [Top], 2), "no volume");
        Fails(CutCounterBoreHole(Plate, [Top], 2, 2, 1), "wider than the hole");
        Fails(CutCounterBoreHole(Plate, [Top], 2, 4, 3, depth: 3), "deeper than its counterbore");
        // Through, a counterbore deeper than the plate is the whole hole
        Fails(CutCounterBoreHole(Plate, [Top], 2, 4, 12), "goes as deep as the part reaches");
        Fails(CutCounterSinkHole(Plate, [Top], 2, 1), "wider than the hole");
        // Through a plate 1 thick, a 90 degree countersink from radius 4 is still 3 across where it comes out: the
        // countersink would be the whole hole (it narrows to the hole's radius 2 only 2 down)
        Fails(CutCounterSinkHole(new Box(40, 30, 1), [At(0, 0, 0.5)], 2, 4, counterSinkAngle: 90), "would be the whole hole");
        Fails(CutCounterSinkHole(Plate, [Top], 2, 4, counterSinkAngle: 180), "angle");
        // A 90 degree countersink of radius 4 is a cone 4 deep: a hole 3 deep would have its tip poking out below
        Fails(CutCounterSinkHole(Plate, [Top], 2, 4, depth: 3, counterSinkAngle: 90), "at least 4 deep");
    }

    [Fact]
    public void Nulls_are_argument_errors()
    {
        Assert.Throws<ArgumentNullException>(() => CutHole(null!, [Top], 2));
        Assert.Throws<ArgumentNullException>(() => CutHole(Plate, null!, 2));
    }

    [Fact]
    public void The_hole_objects_take_a_depth()
    {
        // A tool can't go through a part it doesn't know: a hole object given no depth threw "No depth provided" (as
        // build123d's do outside a builder); now it must be given one, and CutHole with none goes through
        foreach (var type in new[] { typeof(Hole), typeof(CounterBoreHole), typeof(CounterSinkHole) })
            foreach (var constructor in type.GetConstructors())
                Assert.Equal(typeof(double), constructor.GetParameters().Single(p => p.Name == "depth").ParameterType);
        foreach (var name in new[] { nameof(MakeHole), nameof(MakeCounterBoreHole), nameof(MakeCounterSinkHole) })
            Assert.Equal(typeof(double), typeof(Kerf.Modeling.Operations).GetMethod(name, BindingFlags.Public | BindingFlags.Static)!
                                                                          .GetParameters().Single(p => p.Name == "depth").ParameterType);
    }
}
