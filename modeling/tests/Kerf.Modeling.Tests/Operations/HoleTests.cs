using System.Reflection;
using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Measurement;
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
/// What a hole removes (decision 2946): ahead of its start plane (through the location, square to its Z) everything
/// inside its outline, to its depth or through; behind it, only what lies between the plane and the surface of the face it
/// starts on, on that surface's material side (the wedge of a tilted or curved start face), never what stands proud of the
/// face. Volumes are worked by hand in the comments, as multiples of pi where they are.
/// </remarks>
public class HoleTests
{
    private const string HoleFailed = "modeling.hole-failed";
    private const string HoleChangedSolids = "modeling.hole-changed-solids";

    // A plate 40 x 30 x 10, centred, so its top is at z = 5: 12000
    private static readonly Part Plate = new Box(40, 30, 10);

    private static Placement At(double x, double y, double z, double zx = 0, double zy = 0, double zz = 1) =>
        Placement.FromFrame(Frame3D.At(new Point3D(x, y, z), zDirection: new Vector3D(zx, zy, zz)));

    private static readonly Placement Top = At(0, 0, 5);

    private static void Near(double expected, double actual, double relative = 1e-7) =>
        Assert.True(Math.Abs(expected - actual) <= relative * Math.Abs(expected), $"expected {expected:R}, was {actual:R}");

    // A success with no warnings, its volume as worked. Kernel decision 3022's word that the cut was made again to close its
    // faces' gaps says only that it took longer: a tilted hole at a step's edge or a tube's bore has a crossing in a vertex's
    // tolerance, which the kernel closes
    private static Part Cut(Result<Part> result, double volume, double relative = 1e-7, DiagnosticCode? alsoWarned = null)
    {
        Assert.True(result.IsSuccess, result.IsFailure ? result.Error!.Message : "");
        Assert.Empty(result.Diagnostics.Where(d => d.Code != BooleanDiagnostics.MadeAgainClosed && d.Code != alsoWarned));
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
    private static double Within(Part part, Part box) => part.Intersect(box.Shape).Value.Volume;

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
        var stepped = new Box(40, 30, 10, align: new(Align.Center, Align.Center, Align.Minimum))
                      + Placement.Translation(10, 0, 15) * new Box(20, 30, 10);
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
        var block = new Box(40, 30, 30, align: new(Align.Center, Align.Center, Align.Minimum)) - Placement.Translation(0, 0, 15) * new Box(20, 20, 10);
        Near(32000, block.Volume);
        Cut(CutHole(block, [At(0, 0, 30)], 2), 32000 - 80 * Math.PI);
        Cut(CutHole(block, [At(0, 0, 30)], 2, depth: 5), 32000 - 20 * Math.PI);
    }

    // A U channel: a base 40 x 30 x 5 (z 0 to 5) and two arms 5 thick and 15 tall at x = -20 to -15 and 15 to 20:
    // 6000 + 2 * 2250 = 10500. Its left arm's inner face is at x = -15, facing +x across a gap of 30
    private static readonly Part Channel = new Box(40, 30, 5, align: new(Align.Center, Align.Center, Align.Minimum))
                                           + Placement.Translation(-17.5, 0, 12.5) * new Box(5, 30, 15) + Placement.Translation(17.5, 0, 12.5) * new Box(5, 30, 15);

    private static readonly Placement InnerFace = At(-15, 0, 12.5, zx: 1, zz: 0);

    [Fact]
    public void Through_from_inside_a_channel_goes_through_the_arm_drilled_and_not_the_one_behind()
    {
        Near(10500, Channel.Volume);
        // Through the left arm: 5 of hole, 20 pi. Swarf's way, the object at a depth of the diagonal, cut both arms (40 pi):
        // the object cuts as far behind its start as ahead
        Cut(CutHole(Channel, [InnerFace], 2), 10500 - 20 * Math.PI);
        Near(10500 - 40 * Math.PI, Channel.Subtract(InnerFace * new Hole(2, Channel.Shape.Bounds().Value.Diagonal + 1)).Value.Volume);
        // A counterbore 4 across and 1 deep with it: 16 pi * 1 + 4 pi * 4 = 32 pi. Swarf's way bored the far arm out at
        // the counterbore's radius too: 112 pi
        Cut(CutCounterBoreHole(Channel, [InnerFace], 2, 4, 1), 10500 - 32 * Math.PI);
        // Down through the floor between the arms, from z = 5: 5 of hole, 20 pi
        Cut(CutHole(Channel, [At(0, 0, 5)], 2), 10500 - 20 * Math.PI);
    }

    // ---- At an angle: the wedge of the tilted face behind the start plane is cut, whatever the angle ----

    // A plate 200 x 30 x 10, long enough that a hole tilted towards -x from x = 30 enters and leaves through its top and
    // bottom at every angle below (at 80 degrees it runs 10 tan 80 = 56.7 along x, its mouths 2 / cos 80 = 11.5 long)
    private static readonly Part LongPlate = new Box(200, 30, 10);

    private static Placement Tilted(double degrees, double x = 30) =>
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
            var cylinder = global::Kerf.Construction.Primitives.Cylinder(2, 100, Frame3D.At(new Point3D(0, 0, 50), zDirection: new Vector3D(0, 0, -1))).Value.Shape.Moved(location);
            var inside = Plate.Intersect(cylinder).Value.Volume;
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
        Cut(CutCounterSinkHole(LongPlate, [Tilted(30)], 2, 4, Angle.FromDegrees(90)), 60000 - 4 * Math.PI * t - ring, 1e-6);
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

    // ---- Behind the start: only the start face's wedge, never a neighbour ----

    [Fact]
    public void A_hole_from_inside_a_slot_leaves_the_far_arm_alone()
    {
        // A base 40 x 30 x 5 (z 0 to 5) with two arms 10 thick and 20 tall either side of a slot 2 wide (x -11 to -1 and 1
        // to 11, z 5 to 25): 6000 + 2 * 6000 = 18000. A hole of radius 3 from the left arm's inner face, x = -1, out
        // through it along -x: 9 pi * 10 = 90 pi. A clearance of the radius behind the start would cut 1 into the far arm
        var arm = Placement.Translation(6, 0, 15) * new Box(10, 30, 20);
        var slot = new Box(40, 30, 5, align: new(Align.Center, Align.Center, Align.Minimum)) + Placement.Translation(-6, 0, 15) * new Box(10, 30, 20) + arm;
        Near(18000, slot.Volume);
        var holed = Cut(CutHole(slot, [At(-1, 0, 15, zx: 1, zz: 0)], 3), 18000 - 90 * Math.PI);
        Near(6000, Within(holed, arm));
    }

    // A plate with a boss 10 x 10 x 10 standing on its top beside the origin, its face towards the origin at x = `face`
    private static (Part Part, Part Boss) WithBoss(double face)
    {
        var boss = Placement.Translation(face + 5, 0, 10) * new Box(10, 10, 10);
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
        Near(1000, Within(Cut(CutCounterSinkHole(part, [Top], 2, 4, Angle.FromDegrees(90)), 13000 - 40 * Math.PI - 32 * Math.PI / 3), boss));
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
        var tube = new Cylinder(10, 20, align: new(Align.Center, Align.Center, Align.Minimum)) - new Cylinder(5, 20, align: new(Align.Center, Align.Center, Align.Minimum));
        var removed = Integrate(y => 2 * Math.Sqrt(1 - y * y) * (Math.Sqrt(100 - y * y) - Math.Sqrt(25 - y * y)), -1, 1);
        Cut(CutHole(tube, [At(5, 0, 10, zx: -1, zz: 0)], 1), 1500 * Math.PI - removed, 1e-6);
    }

    [Fact]
    public void A_hole_from_a_bore_is_cleaned_without_a_warning_whichever_way_it_points()
    {
        // The clean joins the hole's wall into one face whose seam steps round it; points on such a face were read as off it, so
        // the check took a right result for a wrong one (kernel decision 87408), only where the hole pointed along x
        var tube = new Cylinder(10, 20, align: new(Align.Center, Align.Center, Align.Minimum)) - new Cylinder(5, 20, align: new(Align.Center, Align.Center, Align.Minimum));
        var removed = Integrate(y => 2 * Math.Sqrt(1 - y * y) * (Math.Sqrt(100 - y * y) - Math.Sqrt(25 - y * y)), -1, 1);
        for (var i = 0; i < 12; i++)
        {
            double x = Math.Cos(i * Math.PI / 6), y = Math.Sin(i * Math.PI / 6);
            var made = Cut(CutHole(tube, [At(5 * x, 5 * y, 10, zx: -x, zy: -y, zz: 0)], 1), 1500 * Math.PI - removed, 1e-6, BooleanDiagnostics.LooseInput);
            Assert.Equal(5, made.Faces().Count);
            // Points of the wall by the bore, each side of the hole, are on it
            foreach (var side in new[] { -0.8, 0.8 })
                foreach (var up in new[] { -0.6, 0.6 })
                    Assert.InRange(made.Shape.DistanceTo(Vertex.VertexAt(new Point3D(4.96 * x - side * y, 4.96 * y + side * x, 10 + up)).AsShape()), 0, 1e-9);
        }
    }

    [Theory]
    [InlineData(14.5, 4, 16, 6, 3)]
    [InlineData(16, 7.5, 17, 9.5, 3.5)]
    [InlineData(12.5, 3.5, 18, 5.5, 2.5)]
    public void A_cleaned_hole_from_a_bore_is_empty_where_it_should_be(double outer, double inner, double height, double z, double radius)
    {
        // In a hole along x the wall's face is wider than one turn and its wire passes a point three times: the walk of it stopped
        // short, and points in the open hole were told to be in the part (kernel decision 87409)
        var up = new Alignment(Align.Center, Align.Center, Align.Minimum);
        var tube = new Cylinder(outer, height, align: up) - new Cylinder(inner, height, align: up);
        double Volume(double r) => (outer * outer - inner * inner) * Math.PI * height
            - Integrate(s => 2 * r * r * Math.Sqrt(1 - s * s) * (Math.Sqrt(outer * outer - r * r * s * s) - Math.Sqrt(inner * inner - r * r * s * s)), -1, 1);
        var made = Cut(CutHole(tube, [At(inner, 0, z, zx: -1, zz: 0)], radius), Volume(radius), 1e-5);
        var solid = made.Shape.SubShapes<Solid>().Single();
        for (var i = 1; i < 20; i++)
            for (var j = 1; j < 20; j++)
                for (var k = 1; k < 20; k++)
                {
                    double x = inner / 2 + (outer - inner / 2) * i / 20, y = 1.3 * radius * (j - 9.7) / 10, up1 = 1.3 * radius * (k - 9.7) / 10;
                    double from = Math.Sqrt(x * x + y * y), off = Math.Sqrt(y * y + up1 * up1);
                    if (Math.Abs(from - inner) < 1e-3 || Math.Abs(from - outer) < 1e-3 || Math.Abs(off - radius) < 1e-3 || Math.Abs(z + up1) < 1e-3 || Math.Abs(z + up1 - height) < 1e-3)
                        continue;
                    var inside = from > inner && from < outer && off > radius && z + up1 > 0 && z + up1 < height;
                    Assert.Equal(inside ? Containment.In : Containment.Out, solid.Classify(new Point3D(x, y, z + up1)).Value);
                }

        // Widened from the same place, it is cleaned too; the edges left unused were said before that decision, of a right result
        Cut(CutHole(made, [At(inner, 0, z, zx: -1, zz: 0)], 1.25 * radius), Volume(1.25 * radius), 1e-5, new DiagnosticCode("boolean.face-builder-unused-edges"));
    }

    [Fact]
    public void A_hole_radially_into_a_cylinder_goes_through_it()
    {
        // A cylinder of radius 10, 20 tall: 2000 pi. A hole of radius 1 from its side at (10, 0, 10), along -x through it:
        // over its cross-section the chord 2 sqrt(100 - y^2), so the integral of 2 sqrt(1 - y^2) 2 sqrt(100 - y^2). The
        // face curves away from the start plane, so nothing stands behind it
        var rod = new Cylinder(10, 20, align: new(Align.Center, Align.Center, Align.Minimum));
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
    public void A_counterbore_from_an_existing_holes_mouth_beside_a_boss_leaves_the_boss_alone()
    {
        // The plate with a hole of radius 2 and a boss whose face is at x = 3, counterbored 4 across and 3 deep from the
        // hole's mouth. The start is in the air, but the top's surface passes through it, so the top is the face it starts
        // on, square to the axis: the cut begins at the plane, under the boss's edge, as from the top's material. 40 pi and
        // then 36 pi more, the boss's 1000 untouched. Decided by what the start touched, this was refused, as the boss's foot
        // couldn't be told from a tilted face's sliver
        var (part, boss) = WithBoss(3);
        var holed = Cut(CutHole(part, [Top], 2), 13000 - 40 * Math.PI);
        Near(1000, Within(Cut(CutCounterBoreHole(holed, [Top], 2, 4, 3), 13000 - 76 * Math.PI), boss));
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
        var tube = new Cylinder(10, 20, align: new(Align.Center, Align.Center, Align.Minimum)) - new Cylinder(5, 20, align: new(Align.Center, Align.Center, Align.Minimum));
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
        Assert.Contains(holed.Faces(), f => f.GeometryKind == GeometryKind.Cylinder);
        Near(1e9 - 1e-3 * Math.PI, holed.Volume, 1e-12);
    }

    [Theory]
    [InlineData(1e6)]
    [InlineData(-3e7)]
    public void A_through_hole_far_from_the_origin_goes_through(double offset)
    {
        var far = Placement.Translation(offset, offset, offset) * Plate;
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
            var at = face.PlacementAt(face.Center());
            var z = at.Frame.ZDirection;
            var across = Math.Abs(z.X) * 40 + Math.Abs(z.Y) * 30 + Math.Abs(z.Z) * 10;
            Cut(CutHole(Plate, [at], 2), 12000 - 4 * Math.PI * across);
        }
        Assert.True(reversed > 0, "the plate has no reversed face to try");
    }

    // ---- Behind a tilted start: only what lies between the plane and the start face's surface ----

    private static readonly double Cos30 = Math.Cos(Math.PI / 6);

    [Theory]
    [InlineData(2.5)]
    [InlineData(2)]
    public void A_tilted_hole_beside_a_boss_leaves_the_boss_alone(double face)
    {
        // A hole of radius 2 at the top's centre, tilted 30 degrees towards a boss whose face is at x = 2.5 or 2, which stands
        // behind the tilted start plane inside the outline. The hole removes what the plate (z -5 to 5) has inside the
        // slanted cylinder, 40 pi / cos 30 by Cavalieri (it leaves through the bottom at x = -5.8). Of that, the wedge
        // between the start plane and the top, behind the plane, is tan 30 times the integral of u over the half of the
        // disc where the top is behind it, tan 30 * 2 * 2^3 / 3 = 3.079; at x = 2 the hole's mouth (2 / cos 30 = 2.31 across)
        // runs under the boss, and the wedge with it. The boss stands proud of the top and is left whole: decided by what
        // the start touched, the boss at x = 2 was joined to the wedge, and a tunnel was bored up through it (94.75)
        var (part, boss) = WithBoss(face);
        var holed = Cut(CutHole(part, [At(0, 0, 5, zx: 0.5, zz: Cos30)], 2), 13000 - 40 * Math.PI / Cos30);
        Near(1000, Within(holed, boss));
    }

    [Theory]
    [InlineData(-3)]
    [InlineData(-1)]
    public void A_tilted_hole_on_a_steps_lower_level_leaves_the_riser_alone(double x)
    {
        // The step (a base z 0 to 10, and a block x 0 to 20, z 10 to 20 on it) with a hole of radius 2 from the lower level at
        // x, tilted 30 degrees towards the riser at x = 0, so the block stands behind the start plane inside the outline. The
        // hole removes what the base has inside the slanted cylinder, 40 pi / cos 30 (it leaves through the bottom at
        // x - 5.8), the wedge under the lower level included, which from x = -1 runs on under the block. The block, 6000, is
        // untouched from both (from x = -1 it lost 116.8)
        var block = Placement.Translation(10, 0, 15) * new Box(20, 30, 10);
        var stepped = new Box(40, 30, 10, align: new(Align.Center, Align.Center, Align.Minimum)) + block;
        var holed = Cut(CutHole(stepped, [At(x, 0, 10, zx: 0.5, zz: Cos30)], 2), 18000 - 40 * Math.PI / Cos30);
        Near(6000, Within(holed, block));
    }

    [Fact]
    public void A_start_in_a_concave_corner_fails()
    {
        // At the boss's foot, (3, 0, 5), tilted 20 degrees away from the boss: the top and the boss's face both pass through
        // the start and meet with material behind both, so it has no one face. Cut from the piece the start touched, the boss
        // lost 16.6 here and 1.94 from 1e-4 nearer the origin
        var (part, _) = WithBoss(3);
        var away = 20 * Math.PI / 180;
        Fails(CutHole(part, [At(3, 0, 5, zx: -Math.Sin(away), zz: Math.Cos(away))], 2), "corner that isn't convex");
    }

    [Fact]
    public void A_start_where_the_top_runs_smoothly_into_a_fillet_is_cut_square_and_refused_tilted()
    {
        // The plate with its top edge at x = 20 filleted to radius 2: 12000 - (4 - pi) 30. Square to the top on the line
        // x = 18 where the fillet meets it, nothing of either face stands behind the start plane, so how they meet doesn't
        // matter: a hole of radius 1 through removes 10 over its disc, less, over the half beyond x = 18, the fillet's drop
        // below the top, 2 - sqrt(4 - u^2) at u past the line
        var edge = Plate.Edges().First(e => Math.Abs(e.Center().X - 20) < 1e-9 && Math.Abs(e.Center().Z - 5) < 1e-9);
        var filleted = Fillet(Plate.Shape, [edge], 2).Value;
        var drop = Polar((rho, angle) => rho * Math.Cos(angle) is var u && u > 0 ? 2 - Math.Sqrt(4 - u * u) : 0, 0, 1);
        Cut(CutHole(filleted, [At(18, 0, 5)], 1), 12000 - (4 - Math.PI) * 30 - 10 * Math.PI + drop, 1e-6);
        // Tilted, one face's wedge would be the other's air: the start has no one face, and fails as a smooth join
        Fails(CutHole(filleted, [At(18, 0, 5, zx: -0.5, zz: Cos30)], 1), "where one face runs smoothly into another");
    }

    [Fact]
    public void A_start_on_a_convex_edge_cuts_what_is_under_both_faces()
    {
        // On the edge of the top and the side x = 20, tilted 30 degrees from the top's normal. Slice the plate at height z:
        // the slanted cylinder's section is an ellipse of semi-axes a = 2 / cos 30 (along x) and b = 2, its centre on the axis,
        // cut by the side x = 20 at s = (distance to the side) / a across it; the unit disc's part with X <= s is
        // g(s) = pi - acos s + s sqrt(1 - s^2).
        // Tilted away from the side, the axis runs into the plate, x = 20 - (5 - z) tan 30, so s = (5 - z) / 4: half the
        // ellipse at the top, the whole of it from z = 1 down. Nothing of the plate is behind the start plane. The volume is
        // ab (4 * integral of g over 0 to 1 + 6 pi) = (4 / cos 30)(4 (pi - 2/3) + 6 pi) = (4 / cos 30)(10 pi - 8/3)
        Cut(CutHole(Plate, [At(20, 0, 5, zx: 0.5, zz: Cos30)], 2), 12000 - 4 / Cos30 * (10 * Math.PI - 8.0 / 3));
        // Tilted towards the side, its Z beyond the side's plane: the axis runs out through the side, x = 20 + (5 - z) tan 30,
        // s = -(5 - z) / 4, and nothing is cut below z = 1. Most of what is cut lies behind the start plane, under both the
        // top and the side: ab * 4 * integral of g over -1 to 0 = (4 / cos 30) * 4 * (pi - (pi - 1) - 1/3) = 32 / (3 cos 30)
        Cut(CutHole(Plate, [At(20, 0, 5, zx: -0.5, zz: Cos30)], 2), 12000 - 32 / (3 * Cos30));
    }

    [Fact]
    public void A_tilted_existing_hole_can_be_enlarged_or_counterbored_from_its_own_location()
    {
        // A hole of radius 2 at 30 degrees through the long plate, then at the same location, in its mouth: enlarged to
        // radius 3, 90 pi / cos 30 in all (59673.516 left); or counterbored (2, 4, 3), the same as counterboring the plate
        // there, as the hole already there is the counterbore's own: 4 pi * 10 / cos 30 + 36 pi. Both were refused, the start
        // in the air with the part behind its plane touching its outline
        var holed = Cut(CutHole(LongPlate, [Tilted(30)], 2), 60000 - 40 * Math.PI / Cos30);
        Cut(CutHole(holed, [Tilted(30)], 3), 60000 - 90 * Math.PI / Cos30);
        Cut(CutCounterBoreHole(holed, [Tilted(30)], 2, 4, 3), 60000 - 4 * Math.PI * 10 / Cos30 - 36 * Math.PI);
    }

    [Fact]
    public void A_hole_from_a_tubes_bore_can_be_enlarged_from_its_own_location()
    {
        // The tube of radii 10 and 5 with a hole of radius 1 out through its wall from the bore at (5, 0, 10), then enlarged
        // to 1.5 from there, in the hole's mouth: the bore's surface passes through the start, so the bore is the face it
        // starts on. What the tube has inside the radius 1.5: over its cross-section, between the bore and the outside,
        // the integral of 2 sqrt(1.5^2 - y^2) (sqrt(100 - y^2) - sqrt(25 - y^2)), with y = 1.5 s
        var tube = new Cylinder(10, 20, align: new(Align.Center, Align.Center, Align.Minimum)) - new Cylinder(5, 20, align: new(Align.Center, Align.Center, Align.Minimum));
        var start = At(5, 0, 10, zx: -1, zz: 0);
        double Removed(double r) => Integrate(s => r * r * 2 * Math.Sqrt(1 - s * s) * (Math.Sqrt(100 - r * r * s * s) - Math.Sqrt(25 - r * r * s * s)), -1, 1);
        var holed = Cut(CutHole(tube, [start], 1), 1500 * Math.PI - Removed(1), 1e-6);
        // The kernel's face builder leaves edges of the bore's earlier hole unused, which the result carries since unit ERR
        // (decision 3033), where it went to the ambient scope alone; the volume is as worked
        Cut(CutHole(holed, [start], 1.5), 1500 * Math.PI - Removed(1.5), 1e-6, new DiagnosticCode("boolean.face-builder-unused-edges"));
    }

    [Fact]
    public void A_start_on_no_faces_surface_fails()
    {
        // Inside an existing hole of radius 2, 2 below the top: in the air, 2 from the hole's wall, and no face's surface
        // passes through the start
        var holed = CutHole(Plate, [Top], 2).Value;
        Fails(CutHole(holed, [At(0, 0, 3)], 3), "starts in the air, 2 from the part, on no face of it");
        // Level with the top but over a pocket 10 x 10 x 3 wider than the outline, as a hole placed from the stock's top
        // before the pocket was cut: the top's plane passes through the start, but the top is beyond the outline, 3 above
        // the floor. Started on the floor, it goes through the 7 left: 12000 - 300 - 28 pi
        var pocketed = Plate - Placement.Translation(0, 0, 3.5) * new Box(10, 10, 3);
        Fails(CutHole(pocketed, [Top], 2), "starts in the air, 3 from the part, on no face of it");
        Cut(CutHole(pocketed, [At(0, 0, 2)], 2), 12000 - 300 - 28 * Math.PI);
    }

    [Fact]
    public void A_hole_on_a_sphere_square_or_tilted_is_cut()
    {
        // A ball of radius 10: 4000 pi / 3. A hole of radius 1 square to it at (10, 0, 0) leaves the napkin ring,
        // 4 pi / 3 (100 - 1)^(3/2)
        var ball = new Part(global::Kerf.Construction.Primitives.Sphere(10).Value.Shape);
        Cut(CutHole(ball, [At(10, 0, 0, zx: 1, zz: 0)], 1), 4 * Math.PI / 3 * Math.Pow(99, 1.5), 1e-6);
        // Tilted 30 degrees, its axis passes 10 sin 30 = 5 from the centre; behind the start plane the ball stands up under
        // it, which is cut too, so it removes all the ball has inside the cylinder: over the disc, the chord
        // 2 sqrt(100 - d^2), d the line's distance from the centre
        var removed = Polar((rho, angle) => 2 * Math.Sqrt(100 - Math.Pow(5 + rho * Math.Cos(angle), 2) - Math.Pow(rho * Math.Sin(angle), 2)), 0, 1);
        Cut(CutHole(ball, [At(10, 0, 0, zx: Cos30, zz: 0.5)], 1), 4000 * Math.PI / 3 - removed, 1e-6);
    }

    [Theory]
    [InlineData(0)]
    [InlineData(30)]
    public void A_hole_on_a_cone_square_or_tilted_is_cut(double degrees)
    {
        // A cone of base radius 10 and height 20 (radius (20 - z) / 2): 2000 pi / 3. A hole of radius 1 at (5, 0, 10) on its
        // side, whose outward normal is (2, 0, 1) / sqrt 5 (26.57 degrees above the x axis), square to it or tilted 30 degrees
        // further up. Square, the face curves away from the start plane and nothing stands behind it; tilted, the cone stands
        // behind the plane inside the outline, and all of that is between the plane and the face, which is cut. Either way the
        // hole removes all the cone has inside the cylinder: over the disc, the chord of each line through the cone (out
        // through the far side square, through the base tilted)
        var cone = new Part(global::Kerf.Construction.Primitives.Cone(10, 0, 20).Value.Shape);
        var tilt = Math.Atan2(1, 2) + degrees * Math.PI / 180;
        var z = new Vector3D(Math.Cos(tilt), 0, Math.Sin(tilt));
        var across = new Vector3D(Math.Sin(tilt), 0, -Math.Cos(tilt));
        var removed = Polar((rho, angle) => ConeChord(new Point3D(5 + rho * Math.Cos(angle) * across.X, rho * Math.Sin(angle), 10 + rho * Math.Cos(angle) * across.Z),
                                                      -z, 0.5, 20), 0, 1);
        Cut(CutHole(cone, [At(5, 0, 10, zx: z.X, zz: z.Z)], 1), 2000 * Math.PI / 3 - removed, 1e-6);
    }

    [Fact]
    public void A_hole_on_a_torus_is_cut_square_and_refused_tilted()
    {
        // A torus of radii 10 and 3 about z: 2 pi^2 * 10 * 9 = 180 pi^2. A hole of radius 1 square to its outside at
        // (13, 0, 0), along -x, through all: through the near side of the tube, across the middle and through the far side.
        // A line along x at (y, z) is in the tube where sqrt(x^2 + y^2) is within w = sqrt(9 - z^2) of 10: twice
        // sqrt((10 + w)^2 - y^2) - sqrt((10 - w)^2 - y^2), integrated over the disc
        var torus = new Part(global::Kerf.Construction.Primitives.Torus(10, 3).Value.Shape);
        var removed = Polar((rho, angle) =>
        {
            var (y, z) = (rho * Math.Cos(angle), rho * Math.Sin(angle));
            var w = Math.Sqrt(9 - z * z);
            return 2 * (Math.Sqrt(Math.Pow(10 + w, 2) - y * y) - Math.Sqrt(Math.Pow(10 - w, 2) - y * y));
        }, 0, 1);
        // The cut on the torus is kept uncleaned, as cleaning would make it invalid: the warning is the result's since unit
        // ERR (decision 3033), where it went to the ambient scope alone
        Cut(CutHole(torus, [At(13, 0, 0, zx: 1, zz: 0)], 1), 180 * Math.PI * Math.PI - removed, 1e-6, ModelingDiagnostics.NotCleaned);
        // Tilted 30 degrees, the tube stands behind the start plane inside the outline, and on a torus what lies between them
        // can't be told soundly (a line can cross it four times): refused
        Fails(CutHole(torus, [At(13, 0, 0, zx: Cos30, zz: 0.5)], 1), "starts on a toroidal face");
    }

    // The length of the line o + t d inside the cone x^2 + y^2 <= (k (h - z))^2, 0 <= z <= h, which is convex: between the
    // roots of the quadratic, within the slab
    private static double ConeChord(Point3D o, Vector3D d, double k, double h)
    {
        var (lo, hi) = ((0 - o.Z) / d.Z, (h - o.Z) / d.Z);
        if (lo > hi)
            (lo, hi) = (hi, lo);
        var w = h - o.Z;
        var a = k * k * d.Z * d.Z - d.X * d.X - d.Y * d.Y;
        var b = -2 * k * k * w * d.Z - 2 * o.X * d.X - 2 * o.Y * d.Y;
        var c = k * k * w * w - o.X * o.X - o.Y * o.Y;
        Assert.True(a < 0);
        var disc = b * b - 4 * a * c;
        if (disc <= 0)
            return 0;
        var (r1, r2) = ((-b + Math.Sqrt(disc)) / (2 * a), (-b - Math.Sqrt(disc)) / (2 * a));
        return Math.Max(0, Math.Min(hi, Math.Max(r1, r2)) - Math.Max(lo, Math.Min(r1, r2)));
    }

    // ---- A curved start face narrower than the hole's mouth ----

    // What the part has inside the cylinder of `radius` along the location's Z, 100 either side of it: a Boolean of its
    // own, for a hole that is to remove all of the part inside its outline, behind its start plane as well as ahead
    private static double Inside(Part part, Placement at, double radius) =>
        part.Intersect(global::Kerf.Construction.Primitives.Cylinder(radius, 200, Frame3D.At(new Point3D(0, 0, 100), zDirection: new Vector3D(0, 0, -1))).Value.Shape.Moved(at)).Value.Volume;

    // The plate with its top edge at x = 20 filleted to radius 2: the fillet's axis is y at (18, 3), and it meets the top
    // on the line x = 18 and the side on z = 3
    private static Part TopFilleted()
    {
        var edge = Plate.Edges().First(e => Math.Abs(e.Center().X - 20) < 1e-9 && Math.Abs(e.Center().Z - 5) < 1e-9);
        return Fillet(Plate.Shape, [edge], 2).Value;
    }

    // On the fillet, halfway round it: (18 + sqrt 2, 0, 3 + sqrt 2), its normal (1, 0, 1) / sqrt 2, 45 degrees up from x;
    // `tilt` more degrees towards the top
    private static Placement OnTheFillet(double tilt)
    {
        var angle = (45 + tilt) * Math.PI / 180;
        return At(18 + Math.Sqrt(2), 0, 3 + Math.Sqrt(2), zx: Math.Cos(angle), zz: Math.Sin(angle));
    }

    [Fact]
    public void A_tilted_start_where_the_top_meets_a_narrow_fillet_leaves_nothing_in_the_mouth()
    {
        // The plate with its vertical corner edge at (20, 15) filleted to radius 0.5 (12000 - 10 (0.25 - pi / 16)), and a
        // hole of radius 2 starting on the edge where the top meets the fillet, (19.5 + 0.5 / sqrt 2, 14.5 + 0.5 / sqrt 2, 5),
        // tilted 30 degrees towards the plate's inside. Behind the start plane, inside the outline, is only the plate's
        // corner, under the top, the fillet and the two sides the fillet runs smoothly into, so the hole removes all the
        // plate has inside its cylinder: 11992.521 left, by a Boolean of its own. Built from the fillet's surface, the wedge
        // was only what lay within the fillet's cylinder, and 2.176 of the top's own material was left standing in the
        // mouth (11994.697), with no word; from 0.01 onto the top, on the top alone, it was all cut, a jump of 2.18
        var corner = Plate.Edges().First(e => Math.Abs(e.Center().X - 20) < 1e-9 && Math.Abs(e.Center().Y - 15) < 1e-9);
        var filleted = Fillet(Plate.Shape, [corner], 0.5).Value;
        Near(12000 - 10 * (0.25 - Math.PI / 16), filleted.Volume);
        var s = Math.Sin(Math.PI / 6) / Math.Sqrt(2);
        foreach (var onto in new[] { 0.0, 0.01 })
        {
            var at = At(19.5 + Math.Sqrt(0.125) - onto, 14.5 + Math.Sqrt(0.125) - onto, 5, zx: -s, zy: -s, zz: Cos30);
            var inside = Inside(filleted, at, 2);
            Cut(CutHole(filleted, [at], 2), filleted.Volume - inside);
        }
    }

    [Fact]
    public void A_tilted_start_on_a_fillet_narrower_than_the_hole_leaves_nothing_in_the_mouth()
    {
        // A hole of radius 3 in the middle of the top edge's fillet of radius 2, tilted 30 degrees from its normal towards
        // the top: behind the start plane inside the outline lie the fillet and the top it runs smoothly into, and nothing
        // else, so the hole removes all the plate has inside its cylinder, by a Boolean of its own. Built from the fillet's
        // surface alone, the wedge left 0.0916 of the top's material behind the plane in the mouth
        var filleted = TopFilleted();
        Near(12000 - (4 - Math.PI) * 30, filleted.Volume);
        var at = OnTheFillet(30);
        Cut(CutHole(filleted, [at], 3), filleted.Volume - Inside(filleted, at, 3));
        // Square to the fillet the plate lies wholly ahead of the start plane (it is convex), and the hole removes all of it
        // inside the cylinder, as before
        Cut(CutHole(filleted, [OnTheFillet(0)], 3), filleted.Volume - Inside(filleted, OnTheFillet(0), 3));
    }

    [Fact]
    public void A_tilted_start_on_a_narrow_fillet_with_something_standing_behind_it_fails()
    {
        // The same hole on the fillet with a boss 4 x 10 x 10 standing on the top at x 13 to 17, behind the start plane inside
        // the outline: the mouth runs off the fillet onto the top, and what lies between the plane and them can't be built
        // from the fillet's surface, which would leave the top's material standing in the mouth
        var part = TopFilleted() + Placement.Translation(15, 0, 10) * new Box(4, 10, 10);
        Fails(CutHole(part, [OnTheFillet(30)], 3), "starts on a cylindrical face of radius 2 (a fillet, say), and behind its start plane the hole's " +
                                                    "mouth (radius 3) runs off that face: it runs smoothly on into the faces beside it");
        // A boss standing on a rod, inside a tilted hole's mouth: the boss's side rises beyond the rod's surface there, and
        // what of the part in the mouth is the rod's own and what stands proud can't be told from the rod's surface. A rod of
        // radius 10 along z, the boss at x 8 to 16, y 3 to 9, z -5 to 5; the hole of radius 2 at (10, 0, 0), tilted 30 degrees
        // from the rod's normal towards the boss. The rod and boss: 4000 pi + 480, less the boss's part inside the rod, 10
        // times the area between x = 8 and the circle over y from 3 to 6, F(6) - F(3) - 24 with F(y) = y sqrt(100 - y^2) / 2
        // + 50 asin(y / 10). Square to the rod the hole is cut, the boss untouched: the rod's chord 2 sqrt(100 - y^2) over the
        // disc, by Cavalieri
        double F(double y) => y * Math.Sqrt(100 - y * y) / 2 + 50 * Math.Asin(y / 10);
        var boss = Placement.Translation(12, 6, 0) * new Box(8, 6, 10);
        var rod = new Cylinder(10, 40) + boss;
        var volume = 4000 * Math.PI + 480 - 10 * (F(6) - F(3) - 24);
        Near(volume, rod.Volume);
        Fails(CutHole(rod, [At(10, 0, 0, zx: Cos30, zy: 0.5, zz: 0)], 2), "a face beside it rises beyond its surface there");
        var removed = Polar((rho, angle) => 2 * Math.Sqrt(100 - Math.Pow(rho * Math.Cos(angle), 2)), 0, 2);
        Near(480, Within(Cut(CutHole(rod, [At(10, 0, 0, zx: 1, zz: 0)], 2), volume - removed, 1e-6), boss));
    }

    // ---- A free-form start face ----

    // A U bracket seen from above, 30 tall (z 0 to 30): a base y 0 to 10 across x -20 to 20, a far arm x 15 to 20 and a near
    // arm x -20 to -15, both y 10 to 40, the near arm's inner face a spline through (-15, 10), (-13, 25) and (-15, 40),
    // bulging towards the far arm, its normal +x at its middle by symmetry. And the far arm, to show it untouched
    private static (Part Part, Part FarArm) SplineBracket()
    {
        Point3D P(double x, double y) => new(x, y, 0);
        var profile = global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Line(P(-20, 0), P(20, 0)).Value, global::Kerf.Construction.ShapeFactory.Line(P(20, 0), P(20, 40)).Value, global::Kerf.Construction.ShapeFactory.Line(P(20, 40), P(15, 40)).Value,
                                 global::Kerf.Construction.ShapeFactory.Line(P(15, 40), P(15, 10)).Value, global::Kerf.Construction.ShapeFactory.Line(P(15, 10), P(-15, 10)).Value,
                                 new Spline([P(-15, 10), P(-13, 25), P(-15, 40)]).Edge,
                                 global::Kerf.Construction.ShapeFactory.Line(P(-15, 40), P(-20, 40)).Value, global::Kerf.Construction.ShapeFactory.Line(P(-20, 40), P(-20, 0)).Value]).Value;
        return (new Part((Solid)global::Kerf.Construction.Sweeps.Extrude(global::Kerf.Construction.ShapeFactory.FromWire(profile).Value, new Vector3D(0, 0, 30)).Value.Shape), Placement.Translation(17.5, 25, 15) * new Box(5, 30, 30));
    }

    [Fact]
    public void A_hole_square_to_a_free_form_face_leaves_a_far_arm_alone()
    {
        // A hole of radius 2 square to the spline face at its middle, (-13, 25, 15), out through the near arm along -x. The
        // face curves away from the start plane, so nothing of it is behind; the far arm is, inside the outline, but meets
        // the face nowhere, and is left alone. This failed, the start on a free-form face with some of the part behind its
        // plane. The hole removes what the near arm has inside the cylinder ahead of the start, by a Boolean of its own
        var (bracket, farArm) = SplineBracket();
        Assert.Contains(bracket.Faces(), f => f.ToSurface().Value.Kind is not (SurfaceKind.Plane or SurfaceKind.Cylinder));
        var at = At(-13, 25, 15, zx: 1, zz: 0);
        var ahead = bracket.Intersect(global::Kerf.Construction.Primitives.Cylinder(2, 50, Frame3D.At(new Point3D(-13, 25, 15), zDirection: new Vector3D(-1, 0, 0))).Value.Shape).Value.Volume;
        Assert.True(ahead > 4 * Math.PI * 5);
        Near(4500, Within(Cut(CutHole(bracket, [at], 2), bracket.Volume - ahead), farArm));
        // Tilted 30 degrees towards +y, the face rises behind the start plane on one side of the start: that piece of the
        // part behind the plane meets the face, and on a free-form face what lies between the plane and it can't be told
        // from what stands beyond it, so the hole fails
        Fails(CutHole(bracket, [At(-13, 25, 15, zx: Cos30, zy: 0.5, zz: 0)], 2), "meets that face. On a face of that kind a line can cross the surface more than twice");
    }

    // ---- More cases behind a tilted start ----

    [Fact]
    public void A_start_just_off_a_bosss_foot_tilted_away_cuts_the_bosss_foot_ahead_of_its_plane()
    {
        // 1e-4 from the boss's foot, at (3 - 1e-4, 0, 5), tilted 20 degrees away from the boss (Z towards -x): the start is on
        // the top alone. Ahead of the start plane the hole removes everything inside its outline, and the boss's foot is
        // there: between the top (z = 5) and the plane, over the half of the disc on the boss's side, the plane rising above
        // the top by u tan 20 at u across it. That is the wedge of a tilted start turned over, tan 20 * 2 * 2^3 / 3 =
        // tan 20 * 16 / 3 = 1.941 (the 1e-4 between the start and the boss's face takes about 1e-8 from it). It is right that
        // the boss loses it: it lies ahead of the plane, inside the outline, where the hole removes all, as the forward
        // cylinder passes through the boss's corner; what stands behind the plane is left. The plate loses 40 pi / cos 20 by
        // Cavalieri, its own wedge behind the plane included (the hole leaves through the bottom at x = 6.6)
        var (part, boss) = WithBoss(3);
        var away = 20 * Math.PI / 180;
        var foot = Math.Tan(away) * 16 / 3;
        var holed = Cut(CutHole(part, [At(3 - 1e-4, 0, 5, zx: -Math.Sin(away), zz: Math.Cos(away))], 2), 13000 - 40 * Math.PI / Math.Cos(away) - foot);
        Near(1000 - foot, Within(holed, boss), 1e-6);
    }

    [Fact]
    public void A_tilted_hole_from_a_reversed_face_leaves_a_boss_under_it_alone()
    {
        // The plate's bottom (z = -5), a reversed face, with a boss 10 x 10 x 10 under it, its face towards the origin at
        // x = 2. A hole of radius 2 from the bottom's centre tilted 30 degrees towards the boss, Z (0.5, 0, -cos 30): the
        // wedge between the start plane and the bottom is cut, as on the top, and the boss, behind the plane inside the
        // outline, is left. 13000 - 40 pi / cos 30 = 12854.896, the boss's 1000 untouched
        Assert.Equal(Kerf.Topology.Orientation.Reversed, Plate.Faces().Single(f => Math.Abs(f.Center().Z + 5) < 1e-9).AsShape().Orientation);
        var boss = Placement.Translation(7, 0, -10) * new Box(10, 10, 10);
        var holed = Cut(CutHole(Plate + boss, [At(0, 0, -5, zx: 0.5, zz: -Cos30)], 2), 13000 - 40 * Math.PI / Cos30);
        Near(12854.896, holed.Volume);
        Near(1000, Within(holed, boss));
    }

    [Theory]
    [InlineData(0, 1)]
    [InlineData(1, 0)]
    public void A_tilted_hole_from_a_tubes_bore_clears_its_wedge_and_leaves_the_far_wall(double along, double across)
    {
        // The tube of radii 10 and 5, 20 tall, and a hole of radius 1 from its bore at (5, 0, 10) out through its wall, tilted
        // 20 degrees from the bore's normal (-1, 0, 0) along the tube's axis (towards +z) or across it (towards +y). It
        // removes what the near wall (x > 0) has inside its cylinder, both behind the start plane, between it and the bore,
        // and ahead; the far wall, across the bore at x < 0, is left. Against a Boolean of its own: the tube, the cylinder
        // 100 either side of the start, and the half x > 0
        var tube = new Cylinder(10, 20, align: new(Align.Center, Align.Center, Align.Minimum)) - new Cylinder(5, 20, align: new(Align.Center, Align.Center, Align.Minimum));
        var tilt = 20 * Math.PI / 180;
        var at = At(5, 0, 10, zx: -Math.Cos(tilt), zy: across * Math.Sin(tilt), zz: along * Math.Sin(tilt));
        var near = Placement.Translation(50, 0, 10) * new Box(100, 100, 100);
        var removed = tube.Intersect(global::Kerf.Construction.Primitives.Cylinder(1, 200, Frame3D.At(new Point3D(0, 0, 100), zDirection: new Vector3D(0, 0, -1))).Value.Shape.Moved(at)).Value
                          .Intersect(near.Shape).Value.Volume;
        Assert.True(removed > 5 * Math.PI);
        Cut(CutHole(tube, [at], 1), 1500 * Math.PI - removed);
    }

    [Fact]
    public void A_counterbore_whose_floor_is_partly_cut_away_by_a_neighbouring_hole_is_seated()
    {
        // The plate with a hole of radius 3 through it at x = 5.5 (90 pi), then a counterbore (2, 4, 3) at the origin: the
        // neighbouring hole takes a lens out of the counterbore's floor, but the rest of the floor is there to seat a head.
        // Down to 3 the counterbore removes its disc of radius 4 less the lens it shares with the hole there; below, the
        // hole of radius 2, which the other (from x = 2.5) doesn't meet, 4 pi * 7. The lens of circles of radii 4 and 3,
        // 5.5 apart: 16 acos((5.5^2 + 16 - 9) / 44) + 9 acos((5.5^2 + 9 - 16) / 33) - sqrt(1.5 * 6.5 * 4.5 * 12.5) / 2
        var lens = 16 * Math.Acos((5.5 * 5.5 + 16 - 9) / 44) + 9 * Math.Acos((5.5 * 5.5 + 9 - 16) / 33) - Math.Sqrt(1.5 * 6.5 * 4.5 * 12.5) / 2;
        var holed = Cut(CutHole(Plate, [At(5.5, 0, 5)], 3), 12000 - 90 * Math.PI);
        Cut(CutCounterBoreHole(holed, [Top], 2, 4, 3), 12000 - 90 * Math.PI - 3 * (16 * Math.PI - lens) - 28 * Math.PI);
    }

    // ---- A head's seat is a face ----

    [Fact]
    public void A_counterbore_as_deep_as_the_plate_has_nowhere_to_sit()
    {
        // (2, 4, 10) in the plate 10 thick: its floor would be the far face, and the result a plain hole of radius 4 right
        // through (12000 - 160 pi = 11497.345), which passed as seated on the counterbore's rim on the far face
        Fails(CutCounterBoreHole(Plate, [Top], 2, 4, 10), "the material at its start is only 10 thick along its axis");
        // A hair shallower, 9.999, leaves a floor 0.001 thick: 16 pi * 9.999 + 4 pi * 0.001
        Cut(CutCounterBoreHole(Plate, [Top], 2, 4, 9.999), 12000 - Math.PI * (16 * 9.999 + 4 * 0.001));
    }

    [Fact]
    public void A_counterbore_meeting_a_wide_hole_from_the_far_side_has_nowhere_to_sit()
    {
        // A blind hole of radius 4, 7 deep from the bottom (16 pi * 7, its floor at z = 2), then a counterbore (2, 4, 3) from
        // the top, its floor at z = 2 too: the seam where the walls meet is no floor, facing away from the start, and the
        // result would be a hole of radius 4 right through
        var blind = Cut(CutHole(Plate, [At(0, 0, -5, zz: -1)], 4, depth: 7), 12000 - 112 * Math.PI);
        Fails(CutCounterBoreHole(blind, [Top], 2, 4, 3), "the material at its start is only 3 thick along its axis");
    }

    [Fact]
    public void A_counterbore_in_an_existing_hole_as_wide_as_it_fails_saying_so()
    {
        // A blind hole of radius 4, 5 deep (80 pi), then a counterbore (2, 4, 3) in its mouth: the floor would be inside the
        // hole already there, where the material under the head begins only 5 down
        var blind = Cut(CutHole(Plate, [Top], 4, depth: 5), 12000 - 80 * Math.PI);
        Fails(CutCounterBoreHole(blind, [Top], 2, 4, 3), "as by a hole as wide as the head already there: the material under the head begins only 5 from its start");
    }

    [Fact]
    public void A_countersink_whose_ring_is_on_the_far_face_has_nowhere_to_sit()
    {
        // (2, 4, 90) narrows to the hole 2 down: on a plate 2 thick its ring is on the far face, a knife edge
        Fails(CutCounterSinkHole(new Box(40, 30, 2), [At(0, 0, 1)], 2, 4, Angle.FromDegrees(90)), "the material at its start is only 2 thick along its axis");
        // On one 2.5 thick the hole carries on 0.5 below the cone: the frustum from radius 4 to 2 over 2,
        // pi 2 / 3 (16 + 8 + 4) = 56 pi / 3, and the hole's 4 pi * 0.5
        Cut(CutCounterSinkHole(new Box(40, 30, 2.5), [At(0, 0, 1.25)], 2, 4, Angle.FromDegrees(90)), 3000 - 56 * Math.PI / 3 - 2 * Math.PI);
    }

    [Fact]
    public void A_countersink_in_a_wider_existing_hole_sits_where_its_cone_meets_the_wall()
    {
        // The plate with a hole of radius 3 (90 pi), then a countersink (2, 5, 90): the cone, radius 5 - h at depth h, meets
        // the wall at radius 3, 2 down. It removes the frustum from 5 to 3 over 2, pi 2 / 3 (25 + 15 + 9) = 98 pi / 3, less
        // the 9 pi * 2 of it already gone: 44 pi / 3. The hole of radius 2 is inside the one there. This failed, saying the
        // material was only 10 thick, more than the 3 the ring was from the start
        var holed = Cut(CutHole(Plate, [Top], 3), 12000 - 90 * Math.PI);
        Cut(CutCounterSinkHole(holed, [Top], 2, 5, Angle.FromDegrees(90)), 12000 - 90 * Math.PI - 44 * Math.PI / 3);
    }

    // ---- What the result records ----

    [Fact]
    public void A_through_hole_records_what_it_made_as_a_blind_one_does()
    {
        // The cut's history: the hole's wall is what the tool brought in (Select.Last), and the rims where it met the
        // plate are new, two through (top and bottom) and one blind, as a hole cut by hand with the object records
        var through = CutHole(Plate, [Top], 2).Value;
        Assert.NotNull(through.History);
        Assert.Contains(through.Faces(Select.Last).Value, f => f.GeometryKind == GeometryKind.Cylinder);
        Assert.Equal(2, through.Edges(Select.New).Value.Where(GeometryKind.Circle).Count);
        var blind = CutHole(Plate, [Top], 2, depth: 4).Value;
        var byHand = Plate.Subtract(Top * new Hole(2, 4)).Value;
        Assert.Equal(byHand.Faces(Select.Last).Value.Count, blind.Faces(Select.Last).Value.Count);
        Assert.Equal(byHand.Edges(Select.New).Value.Count, blind.Edges(Select.New).Value.Count);
    }

    [Fact]
    public void Counterbored_countersunk_and_several_holes_record_what_they_made()
    {
        // Counterbored through: the counterbore's wall and floor and the hole's wall are the tool's (Last), the rims at the
        // top (radius 4) and the bottom (radius 2) new, as the object cut by hand to the plate's depth records
        var bored = CutCounterBoreHole(Plate, [Top], 2, 4, 3).Value;
        var boredByHand = Plate.Subtract(Top * new CounterBoreHole(2, 4, 3, 10)).Value;
        Assert.Equal(3, bored.Faces(Select.Last).Value.Count);
        Assert.Equal(boredByHand.Faces(Select.Last).Value.Count, bored.Faces(Select.Last).Value.Count);
        Assert.Equal([2.0, 4.0], bored.Edges(Select.New).Value.Where(GeometryKind.Circle).Select(e => e.Radius).Order());
        // Countersunk through at 90 degrees: the cone and the hole's wall, Last; the rim at the bottom, radius 2, new. The
        // rim at the top, radius 4, is the cone's own edge, where it is widest, so it is the tool's
        var sunk = CutCounterSinkHole(Plate, [Top], 2, 4, Angle.FromDegrees(90)).Value;
        Assert.Equal(2, sunk.Faces(Select.Last).Value.Count);
        Assert.Contains(sunk.Faces(Select.Last).Value, f => f.GeometryKind == GeometryKind.Cone);
        Assert.Equal([2.0], sunk.Edges(Select.New).Value.Where(GeometryKind.Circle).Select(e => e.Radius));
        // From the channel's inner face, with the far arm behind the start inside the outline, the hole starts at its start
        // plane: its rim there is the tool's (Last), and only the rim on the outer face is new
        var arm = CutHole(Channel, [InnerFace], 2).Value;
        Assert.Single(arm.Edges(Select.New).Value.Where(GeometryKind.Circle));
        // Three holes at once: their walls Last, as for three cut by hand at once, and their six rims, top and bottom, new
        Placement[] three = [At(-10, 0, 5), Top, At(10, 0, 5)];
        var holes = CutHole(Plate, three, 2).Value;
        var holesByHand = Plate.Subtract(three.Select(l => (l * new Hole(2, 10)).Shape)).Value;
        Assert.Equal(holesByHand.Faces(Select.Last).Value.Count, holes.Faces(Select.Last).Value.Count);
        Assert.All(holes.Faces(Select.Last).Value, f => Assert.Equal(GeometryKind.Cylinder, f.GeometryKind));
        Assert.Equal(6, holes.Edges(Select.New).Value.Where(GeometryKind.Circle).Count);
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
        Fails(CutCounterSinkHole(Plate, [At(0, 0, 6)], 2, 4, Angle.FromDegrees(90)), "starts in the air, 1 from the part");
        // Off to the side, the start 100 - 20 = 80 off (the top's plane passes through it, but the top is beyond its outline),
        // and the second of two, named
        Fails(CutHole(Plate, [At(100, 0, 5)], 2), "starts in the air, 80 from the part, on no face of it");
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
        Fails(CutCounterSinkHole(new Box(40, 30, 1), [At(0, 0, 0.5)], 2, 4, Angle.FromDegrees(90)), "the material at its start is only 1 thick along its axis");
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
        // In an existing hole's mouth with Z down: the start is in the air, and the top it starts on faces the other way
        var holed = CutHole(Plate, [Top], 2).Value;
        Fails(CutHole(holed, [At(0, 0, 5, zz: -1)], 3), "Z pointing into the part: the face it starts on faces the other way");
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
        var pin = Placement.Translation(0, 0, 8.5) * new Cylinder(1, 5);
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
        Fails(CutHole(Plate, [], 2), "No placements");
        Fails(CutHole(new Part(), [Top], 2), "no volume");
        Fails(CutCounterBoreHole(Plate, [Top], 2, 2, 1), "wider than the hole");
        Fails(CutCounterBoreHole(Plate, [Top], 2, 4, 3, depth: 3), "deeper than its counterbore");
        Fails(CutCounterSinkHole(Plate, [Top], 2, 1, Angle.FromDegrees(90)), "wider than the hole");
        Fails(CutCounterSinkHole(Plate, [Top], 2, 4, Angle.FromDegrees(180)), "angle");
    }

    [Fact]
    public void A_countersink_deeper_than_its_hole_is_cut_off_at_the_holes_floor()
    {
        // A 90 degree countersink of radius 4 is a cone 4 deep. In a hole 3 deep it narrows to the hole 2 down (56 pi / 3), and
        // the hole goes on 1 (4 pi): its tip inside it was refused, and by the hole object left poking out below
        double wide = 56 * Math.PI / 3, frustum = Math.PI / 3 * (16 + 4 * 2.5 + 6.25) * 1.5;
        Cut(CutCounterSinkHole(Plate, [Top], 2, 4, Angle.FromDegrees(90), depth: 3), 12000 - wide - 4 * Math.PI);
        // 1.5 deep it never narrows to the hole: a pocket with a flat floor, of radius 2.5; and 2 deep just does
        Cut(CutCounterSinkHole(Plate, [Top], 2, 4, Angle.FromDegrees(90), depth: 1.5), 12000 - frustum);
        Cut(CutCounterSinkHole(Plate, [Top], 2, 4, Angle.FromDegrees(90), depth: 2), 12000 - wide);
        // The same by the objects, and through a plate as thin as the cone is deep
        foreach (var (depth, taken) in new[] { (3.0, wide + 4 * Math.PI), (2, wide), (1.5, frustum) })
            Near(12000 - taken, (Plate - Top * new CounterSinkHole(2, 4, depth, Angle.FromDegrees(90))).Volume);
        Near(2700 - Math.PI * (1.7 * 1.7 * 3 + (3.15 * 3.15 + 3.15 * 1.7 - 2 * 1.7 * 1.7) * 1.45 / 3),
             (new Box(30, 30, 3) - Placement.Translation(0, 0, 1.5) * new CounterSinkHole(1.7, 3.15, 3, Angle.FromDegrees(90))).Volume);
        // Out through the far face, a floor has nothing to sit on, as the ring hasn't
        Fails(CutCounterSinkHole(new Box(40, 30, 1), [At(0, 0, 0.5)], 2, 4, Angle.FromDegrees(90), depth: 1.5), "only 1 thick");
    }

    [Fact]
    public void Nulls_are_argument_errors()
    {
        KerfAssert.Throws<ArgumentNullException>(() => CutHole(null!, [Top], 2));
        KerfAssert.Throws<ArgumentNullException>(() => CutHole(Plate, null!, 2));
    }

    [Fact]
    public void The_hole_objects_take_a_depth()
    {
        // A tool can't go through a part it doesn't know: a hole object given no depth threw "No depth provided" (as
        // build123d's do outside a builder); now it must be given one, and CutHole with none goes through
        foreach (var type in new[] { typeof(Hole), typeof(CounterBoreHole), typeof(CounterSinkHole) })
            foreach (var constructor in type.GetConstructors())
                Assert.Equal(typeof(double), constructor.GetParameters().Single(p => p.Name == "depth").ParameterType);
        foreach (var type in new[] { typeof(Hole), typeof(CounterBoreHole), typeof(CounterSinkHole) })
            Assert.Equal(typeof(double), type.GetMethod("Make", BindingFlags.Public | BindingFlags.Static | BindingFlags.DeclaredOnly)!
                                             .GetParameters().Single(p => p.Name == "depth").ParameterType);
    }

    [Fact]
    public void Each_cut_takes_its_depth_last_and_a_countersink_its_angle()
    {
        // A depth given by place can't be taken for another size: it is the last size, before the options, and a countersink's angle comes before it,
        // with no default, so (part, at, 2, 4, 90) is 90 degrees
        foreach (var name in new[] { nameof(CutHole), nameof(CutCounterBoreHole), nameof(CutCounterSinkHole) })
            Assert.Equal(["depth", "options"], typeof(Kerf.Modeling.Operations).GetMethod(name, BindingFlags.Public | BindingFlags.Static)!.GetParameters()[^2..].Select(p => p.Name));
        var angle = typeof(Kerf.Modeling.Operations).GetMethod(nameof(CutCounterSinkHole))!.GetParameters().Single(p => p.Name == "counterSinkAngle");
        Assert.False(angle.HasDefaultValue);
    }
}
