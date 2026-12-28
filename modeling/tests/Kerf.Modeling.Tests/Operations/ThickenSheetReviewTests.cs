// The review of lane THK: bent sheets whose thickening as one comes out wrong, each against what it should hold, worked out by hand.
// A refusal passes where the right solid can't be built; a wrong solid doesn't, whatever it is warned of.
using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Offsets;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Operations;

using Kerf.Modeling;

public class ThickenSheetReviewTests
{
    private static Face Flat(params Point3D[] corners) => ShapeFactory.FromWire(ShapeFactory.Polygon(corners, closed: true).Value).Value;

    private static Sketch Sheet(params Face[] faces) => Sew(faces.Select(f => (IShape)f), new SheetOptions { MergeCoplanar = false }).Value;

    // Flats 30 high along a path of right angles, each of the length given, turning left
    private static Sketch Roll(params double[] lengths)
    {
        var faces = new List<Face>();
        double x = 0, y = 0;
        int[] dx = [1, 0, -1, 0], dy = [0, 1, 0, -1];
        for (int i = 0; i < lengths.Length; i++)
        {
            double x1 = x + lengths[i] * dx[i % 4], y1 = y + lengths[i] * dy[i % 4];
            faces.Add(Flat(new(x, y, 0), new(x1, y1, 0), new(x1, y1, 30), new(x, y, 30)));
            (x, y) = (x1, y1);
        }
        return Sheet([.. faces]);
    }

    // The volume is right, or that of the slabs with their missing wedge said, or it is refused: never anything else
    private static void RightOrSaid(Result<Part> thick, double right, double slabs, double within = 1e-6)
    {
        if (thick.IsFailure)
            return;
        Assert.True(thick.Value.IsValid, "an invalid solid was returned as a success");
        bool said = thick.Diagnostics.Any(d => d.Code == ModelingDiagnostics.ThickenCornerNotJoined);
        double volume = thick.Value.Volume;
        Assert.True(Math.Abs(volume - right) <= within * right || (said && Math.Abs(volume - slabs) <= within * slabs),
                    $"holds {volume}, not {right}; warned of {string.Join(", ", thick.Diagnostics.Where(d => d.Severity == Severity.Warning).Select(d => d.Code))}");
    }

    // A roll whose turns are 2 apart, thickened by 1.1 each way: the first flat's one side runs into the last's other side, 0.2 deep for
    // 18. The sheet's two sides then share more than the sheet, so their volumes' sum (decision 88805) counts that twice: the right fuse
    // was refused for it, and the faces sewn in its place gave a solid through itself, not valid, with nothing said
    [Theory]
    [InlineData(1.1)]
    [InlineData(1.6)]
    [InlineData(1.9)]
    public void A_roll_thickened_both_ways_into_its_next_turn_isnt_a_solid_through_itself(double t)
    {
        // Mitres outside and inside a bend cancel over both ways; the slabs leave a square t x t out at each of the four bends
        double twice = 96 * 2 * t * 30, shared = 18 * (2 * t - 2) * 30;
        // Where the outside corner of the last bend, or the first flat's end, is not both turns' the shared part is just that rectangle
        RightOrSaid(Thicken(Roll(20, 20, 20, 18, 18), t, new() { BothDirections = true }), twice - shared, twice - shared - 4 * t * t * 30);
    }

    // A capped cylinder cut askew, all its faces thickened outwards: the kernel gave the cylinder itself inside out (-5898.29), valid,
    // whatever the thickness; mitred with nothing said where the cylinder is turned about its axis, or as the round fallback where it isn't
    [Theory]
    [InlineData(0, 5)]
    [InlineData(0, 30)]
    [InlineData(77, 5)]
    [InlineData(77, 30)]
    public void A_cylinder_cut_askew_thickened_outwards_isnt_inside_out(double turned, double askew)
    {
        var thick = Thicken(CutCylinder(turned, askew).Faces(), 1);
        if (thick.IsSuccess)
        {
            // More than the slabs, 1850.8 at 30°, and less than the thickness over the outer cylinder's sides and ends
            Assert.InRange(thick.Value.Volume, 1800, 2300);
        }
    }

    [Theory]
    [InlineData(0, 30, JoinKind.Arc)]
    [InlineData(77, 30, JoinKind.Intersection)]
    public void The_kernel_doesnt_give_a_thickened_shell_of_negative_volume(double turned, double askew, JoinKind join)
    {
        var shell = Shell.Create([.. CutCylinder(turned, askew).Faces()]);
        var thick = shell.Thicken(1, new OffsetOptions { Tolerance = 1e-6, Join = join, IntersectAllFaces = true, RemoveInternalEdges = true });
        if (thick.TryGetValue(out var solid))
            Assert.InRange(((Shape)solid.Shape).Volume, 1800, 2300);
    }

    private static Part CutCylinder(double turned, double askew) =>
        (Part)(Placement.Rotation(z: Angle.FromDegrees(turned)) * (Part)new Cylinder(10, 20))
        - (Part)(Placement.Translation(0, 0, 10) * Placement.Rotation(x: Angle.FromDegrees(askew)) * Placement.Translation(0, 0, 15) * (Part)new Box(60, 60, 30));

    // A tab 10 wide and 3 high lanced up from a plate 30 x 20 out of a slot 0.6 wide, thickened by 1 outside its bend: the bend's round
    // runs under the plate beyond the slot, and was counted twice, warned of only as round
    [Fact]
    public void A_tab_whose_round_bend_runs_into_the_plate_beyond_its_slot_isnt_a_solid_through_itself()
    {
        var plate = ShapeFactory.FromWires(ShapeFactory.Polygon([new(-15, -10, 0), new(15, -10, 0), new(15, 10, 0), new(-15, 10, 0)], closed: true).Value,
            [ShapeFactory.Polygon([new(-5, 0, 0), new(-5, 0.6, 0), new(5, 0.6, 0), new(5, 0, 0)], closed: true).Value]).Value;
        var tab = Flat(new(-5, 0, 0), new(5, 0, 0), new(5, 0, 3), new(-5, 0, 3));
        double slabs = 600 - 6 + 30, beyond = 10 * (Math.PI / 4 - (0.6 * 0.8 + Math.Asin(0.6)) / 2);
        // Mitred, the wedge is 0.6 of its 1 x 1 clear of the plate; round, a quarter circle less what lies beyond the slot
        var thick = Thicken(Sheet(plate, tab), -1);
        double round = slabs + 10 * Math.PI / 4 - beyond, mitred = slabs + 6;
        RightOrSaid(thick, thick.IsSuccess && Math.Abs(thick.Value.Volume - mitred) < 1e-3 ? mitred : round, slabs);
    }

    // The inside of a bend across a hole: the slabs are kept, tolerance 1.5e-7, and the shell only compared with them; its own loose
    // tolerance, 0.0061, was warned of as the result's
    [Fact]
    public void A_shell_not_kept_warns_of_nothing()
    {
        Part cut = (Part)new Box(20, 30, 10) - (Part)(Placement.Translation(10, 0, 5) * (Part)new Sphere(4));
        var thick = Thicken(cut.Faces().Where(f => f.GeometryKind == GeometryKind.Plane && (f.Center().Z > 4 || f.Center().X > 9)), -1);
        Assert.True(thick.IsSuccess, thick.Error?.Message);
        double largest = thick.Value.Edges().Max(e => e.Tolerance);
        Assert.True(largest > 1e-4 || !thick.Diagnostics.Any(d => d.Code == OffsetDiagnostics.ToleranceGrown), $"warned of a grown tolerance, but the largest is {largest}");
    }
}
