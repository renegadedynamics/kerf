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
/// <remarks>
/// What a hole removes (decision 9901): ahead of its start plane (through the location, square to its Z) everything
/// inside its outline, to its depth or through; behind it, only the piece of the part the start point is on (the sliver of
/// a tilted or curved start face). Volumes are worked by hand in the comments, as multiples of pi where they are.
/// </remarks>
public class HoleTests
{
    private const string HoleFailed = "modeling.hole-failed";
    private const string HoleChangedSolids = "modeling.hole-changed-solids";

    // A plate 40 x 30 x 10, centred, so its top is at z = 5: 12000
    private static readonly Part Plate = new Box(40, 30, 10);

    private static Location At(double x, double y, double z, double zx = 0, double zy = 0, double zz = 1) =>
        new(new Plane(new Point3D(x, y, z), zDir: new Vector3D(zx, zy, zz)));

    private static readonly Location Top = At(0, 0, 5);

    private static void Near(double expected, double actual, double relative = 1e-7) =>
        Assert.True(Math.Abs(expected - actual) <= relative * Math.Abs(expected), $"expected {expected:R}, was {actual:R}");

    // A success with no warnings, its volume as worked
    private static Part Cut(Result<Part> result, double volume, double relative = 1e-7)
    {
        Assert.True(result.IsSuccess, result.IsFailure ? result.Error!.Message : "");
        Assert.Empty(result.Diagnostics);
        Near(volume, result.Value.Volume, relative);
        Assert.True(result.Value.IsValid);
        return result.Value;
    }

    private static void Fails(Result<Part> result, string says)
    {
        Assert.True(result.IsFailure, result.IsSuccess ? $"expected a failure, was a part of volume {result.Value.Volume:R}" : "");
        Assert.Equal(HoleFailed, result.Error!.Code.Value);
        Assert.Contains(says, result.Error.Message, StringComparison.Ordinal);
    }

    // The volume of what a part has inside a box: to show a neighbour of a hole untouched
    private static double Within(Part part, Part box) => part.Common(box.Shape).Value.Volume;

    // ---- Through: the volume removed is the cylinder's, exactly ----

    [Fact]
    public void A_through_hole_goes_right_through_a_plate()
    {
        // Radius 2 through 10: 12000 - pi * 4 * 10. The box's six faces and the hole's wall: 7
        var holed = Cut(CutHole(Plate, [Top], 2), 12000 - 40 * Math.PI);
        Assert.Equal(7, holed.Faces().Count);
    }

    [Fact]
    public void A_through_hole_from_the_bottom_or_the_side_goes_through()
    {
        // From the bottom, Z down out of it: the same 40 pi. From the side at x = 20, along -x through 40: 160 pi
        Cut(CutHole(Plate, [At(0, 0, -5, zz: -1)], 2), 12000 - 40 * Math.PI);
        Cut(CutHole(Plate, [At(20, 0, 0, zx: 1, zz: 0)], 2), 12000 - 160 * Math.PI);
    }

    [Fact]
    public void A_through_hole_on_a_step_goes_through_what_is_below_it()
    {
        // A base 40 x 30 x 10 (z 0 to 10) and a block 20 x 30 x 10 on its right half (z 10 to 20): 18000. From the lower
        // step's top at x = -10: through 10, 40 pi. From the block's top at x = 10: through 20, 80 pi
        var stepped = new Box(40, 30, 10, align: new(Align.Center, Align.Center, Align.Min))
                      + new Pos(10, 0, 15) * new Box(20, 30, 10);
        Near(18000, stepped.Volume);
        Cut(CutHole(stepped, [At(-10, 0, 10)], 2), 18000 - 40 * Math.PI);
        Cut(CutHole(stepped, [At(10, 0, 20)], 2), 18000 - 80 * Math.PI);
        Cut(CutHole(stepped, [At(-10, 0, 10), At(10, 0, 20)], 2), 18000 - 120 * Math.PI);
    }

    [Fact]
    public void Through_goes_on_past_a_cavity_through_the_material_beyond()
    {
        // A block 40 x 30 x 30 (z 0 to 30) with a closed void 20 x 20 x 10 inside (z 10 to 20): 36000 - 4000 = 32000.
        // Through from the top: 10 of material, 10 of air, 10 of material, so 20 of hole: 80 pi. Blind to 5: 20 pi
        var block = new Box(40, 30, 30, align: new(Align.Center, Align.Center, Align.Min)) - new Pos(0, 0, 15) * new Box(20, 20, 10);
        Near(32000, block.Volume);
        Cut(CutHole(block, [At(0, 0, 30)], 2), 32000 - 80 * Math.PI);
        Cut(CutHole(block, [At(0, 0, 30)], 2, depth: 5), 32000 - 20 * Math.PI);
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
        Cut(CutHole(Channel, [InnerFace], 2), 10500 - 20 * Math.PI);
        Near(10500 - 40 * Math.PI, Channel.Subtract(InnerFace * new Hole(2, Channel.Shape.Bounds().Diagonal + 1)).Value.Volume);
        // A counterbore 4 across and 1 deep with it: 16 pi * 1 + 4 pi * 4 = 32 pi. Swarf's way bored the far arm out at
        // the counterbore's radius too: 112 pi
        Cut(CutCounterBoreHole(Channel, [InnerFace], 2, 4, 1), 10500 - 32 * Math.PI);
        // Down through the floor between the arms, from z = 5: 5 of hole, 20 pi
        Cut(CutHole(Channel, [At(0, 0, 5)], 2), 10500 - 20 * Math.PI);
    }

    // ---- At an angle: the sliver of the tilted face behind the start plane is cut, whatever the angle ----

    // A plate 200 x 30 x 10, long enough that a hole tilted towards -x from x = 30 enters and leaves through its top and
    // bottom at every angle below (at 80 degrees it runs 10 tan 80 = 56.7 along x, its mouths 2 / cos 80 = 11.5 long)
    private static readonly Part LongPlate = new Box(200, 30, 10);

    private static Location Tilted(double degrees, double x = 30) =>
        At(x, 0, 5, zx: Math.Sin(degrees * Math.PI / 180), zz: Math.Cos(degrees * Math.PI / 180));

    [Theory]
    [InlineData(30)]
    [InlineData(45)]
    [InlineData(50)]
    [InlineData(60)]
    [InlineData(70)]
    [InlineData(80)]
    public void A_hole_at_an_angle_goes_through_whole(double degrees)
    {
        // Tilted from the plate's normal, the hole is a slanted cylinder between two parallel planes: its cross-section,
        // pi * 4, times its length along its axis between them, 10 / cos (Cavalieri): 46.188 pi at 30 degrees, 56.569 pi at
        // 45, 62.229 pi at 50, 80 pi at 60, 116.95 pi at 70, 230.35 pi at 80. A fixed clearance behind the start left
        // part of the mouth uncut past 45 degrees (62.206 pi at 50), where the sliver stands r tan of the angle high
        var removed = 40 * Math.PI / Math.Cos(degrees * Math.PI / 180);
        Cut(CutHole(LongPlate, [Tilted(degrees)], 2), 60000 - removed);
        // A blind one, half as deep along its axis as the plate is through it, T / 2 with T = 10 / cos: in the hole's frame
        // (u across it in the tilt's direction, w along its axis) the top face is w = u tan and the floor w = T / 2, which
        // lies between the top and the bottom (w = u tan + T) all across the hole, as 4 tan < T. The length removed,
        // T / 2 - u tan, has a u term that cancels over the disc: 4 pi T / 2
        Cut(CutHole(LongPlate, [Tilted(degrees)], 2, depth: 5 / Math.Cos(degrees * Math.PI / 180)), 60000 - removed / 2);
    }

    [Fact]
    public void A_hole_at_an_angle_on_the_small_plate_removes_what_lies_inside_it()
    {
        // From the centre of the 40 x 30 plate at 30 degrees the hole stays inside the plate: 40 pi / cos 30, as before
        var tilted = At(0, 0, 5, zx: Math.Sin(Math.PI / 6), zz: Math.Cos(Math.PI / 6));
        Cut(CutHole(Plate, [tilted], 2), 12000 - 40 * Math.PI / Math.Cos(Math.PI / 6));
        // At 60 and 70 degrees it comes out through the plate's end (its axis reaches x = -17.3 and -27.5 at the bottom, its
        // mouth 4 and 5.8 long), so it removes less than 40 pi / cos: what a long tilted cylinder has in common with the
        // plate, which is what a hole through it must remove
        foreach (var degrees in new[] { 60.0, 70.0 })
        {
            var location = Tilted(degrees, 0);
            var cylinder = Solid.MakeCylinder(2, 100, new Plane(new Point3D(0, 0, 50), zDir: new Vector3D(0, 0, -1))).Moved(location);
            var inside = Plate.Common(cylinder).Value.Volume;
            Assert.True(inside < 40 * Math.PI / Math.Cos(degrees * Math.PI / 180));
            Cut(CutHole(Plate, [location], 2), 12000 - inside, 1e-6);
        }
    }

    [Fact]
    public void A_counterbored_or_countersunk_hole_at_an_angle_goes_through_whole()
    {
        // At 30 degrees, a counterbore 4 across and 3 deep, the hole 2 across. In the hole's frame (u across it in the
        // tilt's direction, w along its axis), the top face is w = u tan 30 and the bottom w = u tan 30 + T, T = 10 / cos 30.
        // Over the hole's own disc, radius 2, the length removed is T: 4 pi T. Over the ring from 2 to 4 it is from the top
        // face to the counterbore's floor at w = 3, 3 - u tan 30 (positive, as 4 tan 30 < 3), whose u term cancels over
        // the ring: 12 pi * 3. So 4 pi T + 36 pi = 82.188 pi
        var t = 10 / Math.Cos(Math.PI / 6);
        Cut(CutCounterBoreHole(LongPlate, [Tilted(30)], 2, 4, 3), 60000 - 4 * Math.PI * t - 36 * Math.PI);
        // A countersink 4 across at 90 degrees: over the ring from 2 to 4, from the top face to the cone, w = 4 - rho,
        // which is max(0, 4 - rho - u tan 30), integrated numerically
        var tan = Math.Tan(Math.PI / 6);
        var ring = Polar((rho, angle) => Math.Max(0, 4 - rho - rho * Math.Cos(angle) * tan), 2, 4);
        Cut(CutCounterSinkHole(LongPlate, [Tilted(30)], 2, 4, 90), 60000 - 4 * Math.PI * t - ring, 1e-6);
    }

    // The integral of f(rho, angle) rho over the ring from a to b, by Simpson's rule in both
    private static double Polar(Func<double, double, double> f, double a, double b)
    {
        const int n = 2000;
        var (hr, ha) = ((b - a) / n, 2 * Math.PI / n);
        double sum = 0;
        for (var i = 0; i <= n; i++)
        {
            var rho = a + i * hr;
            var wr = i == 0 || i == n ? 1 : i % 2 == 1 ? 4 : 2;
            double inner = 0;
            for (var j = 0; j < n; j++)
                inner += f(rho, j * ha);   // periodic, so the plain sum is exact to high order
            sum += wr * inner * ha * rho;
        }
        return sum * hr / 3;
    }

    // ---- Behind the start: only the start's own sliver, never a neighbour ----

    [Fact]
    public void A_hole_from_inside_a_slot_leaves_the_far_arm_alone()
    {
        // A base 40 x 30 x 5 (z 0 to 5) with two arms 10 thick and 20 tall either side of a slot 2 wide (x -11 to -1 and 1
        // to 11, z 5 to 25): 6000 + 2 * 6000 = 18000. A hole of radius 3 from the left arm's inner face, x = -1, out
        // through it along -x: 9 pi * 10 = 90 pi. A clearance of the radius behind the start would cut 1 into the far arm
        var arm = new Pos(6, 0, 15) * new Box(10, 30, 20);
        var slot = new Box(40, 30, 5, align: new(Align.Center, Align.Center, Align.Min)) + new Pos(-6, 0, 15) * new Box(10, 30, 20) + arm;
        Near(18000, slot.Volume);
        var holed = Cut(CutHole(slot, [At(-1, 0, 15, zx: 1, zz: 0)], 3), 18000 - 90 * Math.PI);
        Near(6000, Within(holed, arm));
    }

    // A plate with a boss 10 x 10 x 10 standing on its top beside the origin, its face towards the origin at x = `face`
    private static (Part Part, Part Boss) WithBoss(double face)
    {
        var boss = new Pos(face + 5, 0, 10) * new Box(10, 10, 10);
        return (Plate + boss, boss);
    }

    [Fact]
    public void A_hole_beside_a_boss_leaves_the_boss_alone()
    {
        // The boss's face at x = 3: a counterbore 4 across and 3 deep at the origin, 16 pi * 3 + 4 pi * 7 = 76 pi, cut under
        // the boss's edge; the boss, 1000, untouched. A clearance behind the start notched it: 80.62 pi
        var (part, boss) = WithBoss(3);
        Near(13000, part.Volume);
        Near(1000, Within(Cut(CutCounterBoreHole(part, [Top], 2, 4, 3), 13000 - 76 * Math.PI), boss));
        // A countersink 4 across at 90 degrees: 40 pi + 32 pi / 3 (as on the plate), the boss untouched (it was 55.28 pi)
        Near(1000, Within(Cut(CutCounterSinkHole(part, [Top], 2, 4, 90), 13000 - 40 * Math.PI - 32 * Math.PI / 3), boss));
        // A plain hole of radius 2 with the boss's face at x = 1: 40 pi (it was 41.56 pi)
        var (near, nearBoss) = WithBoss(1);
        Near(1000, Within(Cut(CutHole(near, [Top], 2), 13000 - 40 * Math.PI), nearBoss));
    }

    [Fact]
    public void A_hole_from_a_curved_face_inside_a_bore_clears_it()
    {
        // A tube of radii 10 and 5, 20 tall: 1500 pi. A hole of radius 1 from the bore's wall at (5, 0, 10) out through
        // the tube along +x. It removes, over its cross-section (y, z) of radius 1, the material between the inner and
        // outer surfaces: the integral of 2 sqrt(1 - y^2) (sqrt(100 - y^2) - sqrt(25 - y^2)) over y from -1 to 1. Starting
        // on a concave face, it has to clear the sliver behind its start plane that a plane there would leave; the far
        // wall of the tube, behind it too, is left
        var tube = new Cylinder(10, 20, align: new(Align.Center, Align.Center, Align.Min)) - new Cylinder(5, 20, align: new(Align.Center, Align.Center, Align.Min));
        var removed = Integrate(y => 2 * Math.Sqrt(1 - y * y) * (Math.Sqrt(100 - y * y) - Math.Sqrt(25 - y * y)), -1, 1);
        Cut(CutHole(tube, [At(5, 0, 10, zx: -1, zz: 0)], 1), 1500 * Math.PI - removed, 1e-6);
    }

    [Fact]
    public void A_hole_radially_into_a_cylinder_goes_through_it()
    {
        // A cylinder of radius 10, 20 tall: 2000 pi. A hole of radius 1 from its side at (10, 0, 10), along -x through it:
        // over its cross-section the chord 2 sqrt(100 - y^2), so the integral of 2 sqrt(1 - y^2) 2 sqrt(100 - y^2). The
        // face curves away from the start plane, so nothing stands behind it
        var rod = new Cylinder(10, 20, align: new(Align.Center, Align.Center, Align.Min));
        var removed = Integrate(y => 4 * Math.Sqrt(1 - y * y) * Math.Sqrt(100 - y * y), -1, 1);
        Cut(CutHole(rod, [At(10, 0, 10, zx: 1, zz: 0)], 1), 2000 * Math.PI - removed, 1e-6);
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
    public void A_start_on_an_edge_or_a_corner_cuts_what_is_there()
    {
        // On the top's edge at x = 20: half the hole, 20 pi. At the corner (20, 15): a quarter, 10 pi
        Cut(CutHole(Plate, [At(20, 0, 5)], 2), 12000 - 20 * Math.PI);
        Cut(CutHole(Plate, [At(20, 15, 5)], 2), 12000 - 10 * Math.PI);
    }

    // ---- Existing holes: decided by what the hole removes, not by its axis ----

    [Fact]
    public void An_existing_hole_can_be_enlarged_or_counterbored()
    {
        // The plate with a hole of radius 2 through it: 12000 - 40 pi. Enlarged to radius 3 from the hole's mouth, where
        // the start is in the air but its outline meets the material round the mouth: (9 - 4) pi * 10 = 50 pi more
        var holed = Cut(CutHole(Plate, [Top], 2), 12000 - 40 * Math.PI);
        Cut(CutHole(holed, [Top], 3), 12000 - 90 * Math.PI);
        // Counterbored 4 across and 3 deep: (16 - 4) pi * 3 = 36 pi more
        Cut(CutCounterBoreHole(holed, [Top], 2, 4, 3), 12000 - 76 * Math.PI);
    }

    [Fact]
    public void A_start_in_the_air_beside_something_standing_behind_it_fails()
    {
        // The plate with a hole of radius 2 and a boss whose face is at x = 3: counterbored 4 across from the hole's mouth,
        // the start is in the air and on no piece of the part, so the boss's foot inside the outline, behind the start
        // plane, can't be told from a tilted face's sliver. Refused, not guessed either way
        var (part, _) = WithBoss(3);
        var holed = CutHole(part, [Top], 2).Value;
        Fails(CutCounterBoreHole(holed, [Top], 2, 4, 3), "can't be told from the face to drill");
    }

    [Fact]
    public void A_start_in_a_corner_with_its_Z_along_a_wall_fails()
    {
        // At the boss's foot, (3, 0, 5), Z up runs along the boss's face: just behind the start is that face, not air
        var (part, _) = WithBoss(3);
        Fails(CutHole(part, [At(3, 0, 5)], 2), "Z lying along a face at its start");
    }

    [Fact]
    public void A_tube_can_be_bored_out_from_its_end()
    {
        // A tube of radii 10 and 5, 20 tall (z 0 to 20): 1500 pi. Bored to radius 7 from its end, 5 deep: (49 - 25) pi * 5
        // = 120 pi; through: 480 pi. The start, on the axis, is in the bore's air
        var tube = new Cylinder(10, 20, align: new(Align.Center, Align.Center, Align.Min)) - new Cylinder(5, 20, align: new(Align.Center, Align.Center, Align.Min));
        Cut(CutHole(tube, [At(0, 0, 20)], 7, depth: 5), 1500 * Math.PI - 120 * Math.PI);
        Cut(CutHole(tube, [At(0, 0, 20)], 7), 1500 * Math.PI - 480 * Math.PI);
    }

    [Fact]
    public void A_tiny_hole_in_a_huge_part_is_cut()
    {
        // A hole of radius 0.01 through a plate 10000 x 10000 x 10: 1e9 - pi * 1e-4 * 10, which a volume compared with a
        // tolerance would take for nothing
        var huge = new Box(10000, 10000, 10);
        var holed = CutHole(huge, [Top], 0.01).Value;
        Assert.Contains(holed.Faces(), f => f.GeomType == GeomType.Cylinder);
        Near(1e9 - 1e-3 * Math.PI, holed.Volume, 1e-12);
    }

    [Theory]
    [InlineData(1e6)]
    [InlineData(-3e7)]
    public void A_through_hole_far_from_the_origin_goes_through(double offset)
    {
        var far = new Pos(offset, offset, offset) * Plate;
        Cut(CutHole(far, [At(offset, offset, offset + 5)], 2), 12000 - 40 * Math.PI, 1e-6);
    }

    [Fact]
    public void A_through_hole_in_a_very_small_or_very_large_part_goes_through()
    {
        // The plate scaled by 1e-3 and by 1e4, with the hole: (12000 - 40 pi) times the cube of the scale
        foreach (var s in new[] { 1e-3, 1e4 })
        {
            var plate = new Box(40 * s, 30 * s, 10 * s);
            Cut(CutHole(plate, [At(0, 0, 5 * s)], 2 * s), (12000 - 40 * Math.PI) * s * s * s, 1e-6);
        }
    }

    [Fact]
    public void A_location_on_a_reversed_face_points_out()
    {
        // LocationAt on each of the plate's faces, the reversed ones among them, gives a Z out of the plate: a hole of
        // radius 2 through it from each, 4 pi times the plate's size across that face
        var reversed = 0;
        foreach (var face in Plate.Faces())
        {
            if (face.AsShape().Orientation == Kerf.Topology.Orientation.Reversed)
                reversed++;
            var at = face.LocationAt(face.Center());
            var z = new Plane(at).ZDir;
            var across = Math.Abs(z.X) * 40 + Math.Abs(z.Y) * 30 + Math.Abs(z.Z) * 10;
            Cut(CutHole(Plate, [at], 2), 12000 - 4 * Math.PI * across);
        }
        Assert.True(reversed > 0, "the plate has no reversed face to try");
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

    [Fact]
    public void Counterbored_countersunk_and_several_holes_record_what_they_made()
    {
        // Counterbored through: the counterbore's wall and floor and the hole's wall are the tool's (Last), the rims at the
        // top (radius 4) and the bottom (radius 2) new, as the object cut by hand to the plate's depth records
        var bored = CutCounterBoreHole(Plate, [Top], 2, 4, 3).Value;
        var boredByHand = Plate.Subtract(Top * new CounterBoreHole(2, 4, 3, 10)).Value;
        Assert.Equal(3, bored.Faces(Select.Last).Count);
        Assert.Equal(boredByHand.Faces(Select.Last).Count, bored.Faces(Select.Last).Count);
        Assert.Equal([2.0, 4.0], bored.Edges(Select.New).Where(GeomType.Circle).Select(e => e.Radius).Order());
        // Countersunk through at 90 degrees: the cone and the hole's wall, Last; the rim at the bottom, radius 2, new. The
        // rim at the top, radius 4, is the cone's own edge, where it is widest, so it is the tool's
        var sunk = CutCounterSinkHole(Plate, [Top], 2, 4, 90).Value;
        Assert.Equal(2, sunk.Faces(Select.Last).Count);
        Assert.Contains(sunk.Faces(Select.Last), f => f.GeomType == GeomType.Cone);
        Assert.Equal([2.0], sunk.Edges(Select.New).Where(GeomType.Circle).Select(e => e.Radius));
        // From the channel's inner face, with the far arm behind the start inside the outline, the hole starts at its start
        // plane: its rim there is the tool's (Last), and only the rim on the outer face is new
        var arm = CutHole(Channel, [InnerFace], 2).Value;
        Assert.Single(arm.Edges(Select.New).Where(GeomType.Circle));
        // Three holes at once: their walls Last, as for three cut by hand at once, and their six rims, top and bottom, new
        Location[] three = [At(-10, 0, 5), Top, At(10, 0, 5)];
        var holes = CutHole(Plate, three, 2).Value;
        var holesByHand = Plate.Subtract(three.Select(l => (l * new Hole(2, 10)).Shape)).Value;
        Assert.Equal(holesByHand.Faces(Select.Last).Count, holes.Faces(Select.Last).Count);
        Assert.All(holes.Faces(Select.Last), f => Assert.Equal(GeomType.Cylinder, f.GeomType));
        Assert.Equal(6, holes.Edges(Select.New).Where(GeomType.Circle).Count);
    }

    // ---- What can't be cut as asked: a coded failure, never a throw or the part unchanged ----

    [Fact]
    public void A_start_in_the_air_off_the_part_fails_saying_how_far_off()
    {
        // 15 above the plate's top: the hole would start wherever the part happened to begin along its axis
        Fails(CutHole(Plate, [At(0, 0, 20)], 2), "starts in the air, 15 from the part");
        Fails(CutHole(Plate, [At(0, 0, 20)], 2, depth: 5), "starts in the air, 15 from the part");
        // A counterbore from there came out a plain hole, as a success; a countersink from 1 above, cut short (42.33 pi)
        Fails(CutCounterBoreHole(Plate, [At(0, 0, 20)], 2, 4, 3), "starts in the air, 15 from the part");
        Fails(CutCounterSinkHole(Plate, [At(0, 0, 6)], 2, 4, 90), "starts in the air, 1 from the part");
        // Off to the side (100 - 20 - 2 = 78 off), and the second of two, named
        Fails(CutHole(Plate, [At(100, 0, 5)], 2), "starts in the air, 78 from the part");
        Fails(CutHole(Plate, [Top, At(100, 0, 5)], 2), "The hole 2,");
        // Below the plate, Z up: 15 off
        Fails(CutHole(Plate, [At(0, 0, -20)], 2), "starts in the air, 15 from the part");
    }

    [Fact]
    public void A_hole_that_would_remove_nothing_fails()
    {
        // Beside the plate, its outline touching the plate's side at x = 20 but removing nothing
        Fails(CutHole(Plate, [At(22, 0, 5)], 2), "would remove nothing");
        // In an existing hole's mouth, the same size as the hole: nothing more to remove
        var holed = CutHole(Plate, [Top], 2).Value;
        Fails(CutHole(holed, [Top], 2), "would remove nothing");
    }

    [Fact]
    public void A_head_with_nowhere_to_sit_fails_saying_how_thick_the_material_is()
    {
        // A counterbore 11 deep in the 10 thick plate, the hole 15 deep: it bored right through, a plain hole of radius 4
        Fails(CutCounterBoreHole(Plate, [Top], 2, 4, 11, depth: 15), "the material at its start is only 10 thick along its axis");
        // Through, a counterbore 12 deep in it
        Fails(CutCounterBoreHole(Plate, [Top], 2, 4, 12), "nowhere for its head to sit");
        // From the channel's outer face (its arm 5 thick), a counterbore 6 deep: the step would land in the gap
        Fails(CutCounterBoreHole(Channel, [At(-20, 0, 12.5, zx: -1, zz: 0)], 2, 4, 6), "the material at its start is only 5 thick along its axis");
        // Through a plate 1 thick, a 90 degree countersink from radius 4 narrows to the hole's radius 2 only 2 down
        Fails(CutCounterSinkHole(new Box(40, 30, 1), [At(0, 0, 0.5)], 2, 4, 90), "the material at its start is only 1 thick along its axis");
        // A counterbore near an edge, its floor partly on material, is fine: centred at x = 17.5 on the plate, the
        // counterbore of radius 4 hangs 1.5 over the edge. Its part on the plate: the circle of radius 4 less the segment
        // beyond x = 20, 16 acos(2.5 / 4) - 2.5 sqrt(16 - 2.5^2); less the hole's circle, times 3; and the hole's 40 pi
        var onPlate = 16 * Math.PI - (16 * Math.Acos(2.5 / 4) - 2.5 * Math.Sqrt(16 - 2.5 * 2.5));
        Cut(CutCounterBoreHole(Plate, [At(17.5, 0, 5)], 2, 4, 3), 12000 - 40 * Math.PI - 3 * (onPlate - 4 * Math.PI));
    }

    [Fact]
    public void A_hole_starting_inside_the_part_or_pointing_into_it_fails()
    {
        // From the plate's middle it would cut only from there down, half a hole
        Fails(CutHole(Plate, [At(0, 0, 0)], 2), "starts inside the part");
        // On the top with Z down, into the plate
        Fails(CutHole(Plate, [At(0, 0, 5, zz: -1)], 2), "Z pointing into the part");
        // On the top with Z along it, which cut a groove 44 pi long the top as a success
        Fails(CutHole(Plate, [At(0, 0, 5, zx: 1, zz: 0)], 2), "Z lying along a face at its start");
    }

    [Theory]
    [InlineData(1)]
    [InlineData(1e-3)]
    [InlineData(1e4)]
    public void A_reversed_Z_on_a_thin_wall_fails(double scale)
    {
        // A wall 0.01 thick, under 1% of the hole's radius 2, so a point 1% of the radius behind the start lands past its
        // far face, in the air: the test point is halfway to the far face, whatever the scale
        var wall = new Box(40 * scale, 30 * scale, 0.01 * scale);
        Fails(CutHole(wall, [At(0, 0, 0.005 * scale, zz: -1)], 2 * scale), "Z pointing into the part");
        Cut(CutHole(wall, [At(0, 0, 0.005 * scale)], 2 * scale), (12 - 0.04 * Math.PI) * scale * scale * scale, 1e-6);
    }

    [Fact]
    public void Losing_or_splitting_a_solid_is_said()
    {
        // The plate and a pin of radius 1 and length 5 standing clear above it (z 6 to 11): 12000 + 5 pi. A hole of radius 2
        // from the pin's top through both takes the pin away whole: 5 pi + 40 pi, with a warning
        var pin = new Pos(0, 0, 8.5) * new Cylinder(1, 5);
        var pinned = Plate + pin;
        Assert.Equal(2, pinned.Solids().Count);
        var through = CutHole(pinned, [At(0, 0, 11)], 2);
        Near(12000 - 40 * Math.PI, through.Value.Volume);
        Assert.Equal(HoleChangedSolids, Assert.Single(through.Diagnostics).Code.Value);
        Assert.Contains("took away a whole solid", through.Diagnostics[0].Message, StringComparison.Ordinal);
        // Blind, 6 deep: only the pin, taken away
        var blind = CutHole(pinned, [At(0, 0, 11)], 2, depth: 6);
        Near(12000, blind.Value.Volume);
        Assert.Equal(HoleChangedSolids, Assert.Single(blind.Diagnostics).Code.Value);
        // A hole of radius 16 across the plate 30 wide splits it in two: the circle less the two segments beyond y = 15,
        // each 256 acos(15/16) - 15 sqrt(31), times 10
        var segment = 256 * Math.Acos(15.0 / 16) - 15 * Math.Sqrt(31);
        var split = CutHole(Plate, [Top], 16);
        Near(12000 - 10 * (256 * Math.PI - 2 * segment), split.Value.Volume);
        Assert.Equal(2, split.Value.Solids().Count);
        Assert.Equal(HoleChangedSolids, Assert.Single(split.Diagnostics).Code.Value);
        Assert.Contains("split the part", split.Diagnostics[0].Message, StringComparison.Ordinal);
    }

    [Fact]
    public void A_hole_that_would_remove_the_whole_part_fails()
    {
        Fails(CutHole(Plate, [Top], 100), "remove the whole part");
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
        Fails(CutCounterSinkHole(Plate, [Top], 2, 1, 90), "wider than the hole");
        Fails(CutCounterSinkHole(Plate, [Top], 2, 4, 180), "angle");
        // A 90 degree countersink of radius 4 is a cone 4 deep: a hole 3 deep would have its tip poking out below
        Fails(CutCounterSinkHole(Plate, [Top], 2, 4, 90, depth: 3), "at least 4 deep");
    }

    [Fact]
    public void Nulls_are_argument_errors()
    {
        Assert.Throws<ArgumentNullException>(() => CutHole(null!, [Top], 2));
        Assert.Throws<ArgumentNullException>(() => CutHole(Plate, null!, 2));
        var location = Assert.Throws<ArgumentNullException>(() => CutCounterBoreHole(Plate, [Top, null!], 2, 4, 1));
        Assert.Equal("at", location.ParamName);
        Assert.Contains("Location 2 of 2 is null", location.Message, StringComparison.Ordinal);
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

    [Fact]
    public void Each_cut_takes_its_depth_last_and_a_countersink_its_angle()
    {
        // A depth given by place can't be taken for another size: it is last, and a countersink's angle comes before it,
        // with no default, so (part, at, 2, 4, 90) is 90 degrees
        foreach (var name in new[] { nameof(CutHole), nameof(CutCounterBoreHole), nameof(CutCounterSinkHole) })
            Assert.Equal("depth", typeof(Kerf.Modeling.Operations).GetMethod(name, BindingFlags.Public | BindingFlags.Static)!.GetParameters()[^1].Name);
        var angle = typeof(Kerf.Modeling.Operations).GetMethod(nameof(CutCounterSinkHole))!.GetParameters().Single(p => p.Name == "counterSinkAngle");
        Assert.False(angle.HasDefaultValue);
    }
}
