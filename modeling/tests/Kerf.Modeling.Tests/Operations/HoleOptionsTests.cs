// Drill points and heads on the far side (lane PFA, decisions 81207 and 81208), against volumes worked by hand: a plate 40 x 30 x 10, 12000
using static Kerf.Modeling.Operations;
using static Kerf.Modeling.Tests.Operations.PartFeatureWorlds;

namespace Kerf.Modeling.Tests.Operations;

using Kerf.Modeling;

public class HoleOptionsTests
{
    private static readonly ModelHoleOptions Drilled = new() { DrillPoint = ModelHoleOptions.UsualDrillPoint };
    private static readonly ModelHoleOptions Far = new() { FarSide = true };

    private static Placement At(double x, double y, double z, double zx = 0, double zy = 0, double zz = 1) =>
        Placement.FromFrame(Frame3D.At(new Point3D(x, y, z), zDirection: new Vector3D(zx, zy, zz)));

    private static double Point(double radius, double degrees) => radius / Math.Tan(degrees * Math.PI / 360);

    [Theory, MemberData(nameof(Names), MemberType = typeof(PartFeatureWorlds))]
    public void A_drill_leaves_its_point_past_the_depth(string world)
    {
        var (s, at) = Of(world);
        var v = s * s * s;
        var plate = at * new Box(40 * s, 30 * s, 10 * s);
        Placement[] start = [at * At(0, 0, 5 * s)];
        var point = 4 * Math.PI * Point(2, 118) / 3;
        var made = Made(CutHole(plate, start, 2 * s, 4 * s, Drilled), (12000 - 16 * Math.PI - point) * v);
        Assert.Equal(8, made.Faces().Count);
        Made(CutHole(plate, start, 2 * s, 4 * s, new ModelHoleOptions { DrillPoint = Angle.FromDegrees(90) }), (12000 - 16 * Math.PI - 8 * Math.PI / 3) * v);
        Made(CutCounterBoreHole(plate, start, 2 * s, 4 * s, 3 * s, 6 * s, Drilled), (12000 - 24 * Math.PI - 36 * Math.PI - point) * v);
        // A 90 degree countersink of 4 over a hole of 2 takes 16 (4)/3 pi - 4 (2)/3 pi - 4 2 pi more than the hole
        Made(CutCounterSinkHole(plate, start, 2 * s, 4 * s, Angle.FromDegrees(90), 6 * s, Drilled), (12000 - 24 * Math.PI - 32 * Math.PI / 3 - point) * v);
    }

    [Theory, MemberData(nameof(Names), MemberType = typeof(PartFeatureWorlds))]
    public void Heads_on_the_far_side(string world)
    {
        var (s, at) = Of(world);
        var v = s * s * s;
        var plate = at * new Box(40 * s, 30 * s, 10 * s);
        Placement[] starts = [at * At(-10 * s, 0, 5 * s), at * At(10 * s, 0, 5 * s)];
        var bored = Made(CutCounterBoreHole(plate, starts, 2 * s, 4 * s, 3 * s, options: Far), (12000 - 2 * 76 * Math.PI) * v);
        // The heads are below: the top has 2 wide mouths, the bottom 4 wide ones
        Assert.Equal(2, bored.Edges().Count(e => e.Radius is { } r && Math.Abs(r - 4 * s) < 1e-9 && Math.Abs(at.Frame.ToLocalCoordinates(e.ArcCenter!.Value).Z + 5 * s) < 1e-8));
        Made(CutCounterSinkHole(plate, starts, 2 * s, 4 * s, Angle.FromDegrees(90), options: Far), (12000 - 2 * (40 + 32.0 / 3) * Math.PI) * v);
        Assert.Single(bored.Solids());
    }

    [Fact]
    public void A_point_that_comes_out_alone_is_warned_of()
    {
        var plate = (Part)new Box(40, 30, 10);
        var h = Point(2, 118);
        var limit = 10 - h;
        var made = CutHole(plate, [At(0, 0, 5)], 2, limit + 0.01, Drilled);
        Assert.True(made.IsSuccess);
        var warning = Assert.Single(made.Diagnostics);
        Assert.Equal(ModelingDiagnostics.HolePointBreaksThrough, warning.Code);
        Assert.True(warning.TryGetValue(DiagnosticValue.Limit, out double most));
        Assert.Equal(limit, most, 9);
        Assert.Empty(CutHole(plate, [At(0, 0, 5)], 2, limit - 0.01, Drilled).Diagnostics);
        // Right through to its full width is plain to see
        Assert.Empty(CutHole(plate, [At(0, 0, 5)], 2, 10.5, Drilled).Diagnostics);
        // Into a cross hole below: the point alone, then the whole drill
        var crossed = plate.Subtract(Placement.FromFrame(Frame3D.At(new Point3D(-30, 0, -2), zDirection: new Vector3D(1, 0, 0))) * new Cylinder(1, 200)).Value;
        Assert.Equal(ModelingDiagnostics.HolePointBreaksThrough, Assert.Single(CutHole(crossed, [At(0, 0, 5)], 2, 5.5, Drilled).Diagnostics).Code);
        Assert.Empty(CutHole(crossed, [At(0, 0, 5)], 2, 6.5, Drilled).Diagnostics);
        // Into a fine hole beside the axis, which leaves the part 10 down: going deeper to keep the point 10 up the axis would break through too,
        // so no depth is given
        var beside = plate.Subtract(Placement.Translation(0.5, 0, -2.25) * new Cylinder(0.1, 5.5)).Value;
        var broken = Assert.Single(CutHole(beside, [At(0, 0, 5)], 2, 3.9, Drilled).Diagnostics);
        Assert.Equal(ModelingDiagnostics.HolePointBreaksThrough, broken.Code);
        Assert.False(broken.TryGetValue(DiagnosticValue.Limit, out double _), broken.Message);
        Assert.DoesNotContain("most depth", broken.Message);
    }

    [Fact]
    public void The_far_head_starts_where_the_axis_last_leaves()
    {
        // A channel of two plates 10 thick, 20 apart: the head is in the far one
        var channel = (Part)(new Box(40, 30, 40) - new Box(60, 60, 20));
        Made(CutCounterBoreHole((Part)(channel + (Placement.Translation(17, 0, 0) * new Box(6, 30, 40))), [At(-5, 0, 20)], 2, 4, 3, options: Far),
             24000 + 6 * 30 * 20 - (4 * 20 + 12 * 3) * Math.PI);
        // Through a hole already there, its far mouth too: the flat face's
        var holed = ((Part)new Box(40, 30, 10)).Subtract(new Cylinder(1, 30)).Value;
        Made(CutCounterBoreHole(holed, [At(0, 0, 5)], 2, 4, 3, options: Far), 12000 - 76 * Math.PI);
    }

    [Fact]
    public void A_far_side_at_a_slant()
    {
        // A wedge: the far face slopes 45 degrees across x. The head's floor is 5 deep along the axis from where the axis leaves
        var block = (Part)new Box(40, 40, 40);
        var wedge = (Part)(block - (Placement.FromFrame(Frame3D.At(new Point3D(0, 0, -10), zDirection: new Vector3D(0.2, 0, -1))) * (Placement.Translation(0, 0, 50) * new Box(200, 200, 100))));
        var made = CutCounterBoreHole(wedge, [At(0, 0, 20)], 2, 4, 5, options: Far);
        // By symmetry about the axis the slope adds as much as it takes: pi (4 30 + 12 5)
        Made(made, wedge.Volume - Math.PI * 180, 1e-6);
    }

    [Fact]
    public void What_the_options_cannot_do()
    {
        var plate = (Part)new Box(40, 30, 10);
        Placement[] top = [At(0, 0, 5)];
        Refused(CutHole(plate, top, 2, null, Drilled), ModelingDiagnostics.HoleFailed, "no floor");
        Refused(CutHole(plate, top, 2, null, Far), ModelingDiagnostics.HoleFailed, "no head");
        Refused(CutCounterBoreHole(plate, top, 2, 4, 3, 5, Far), ModelingDiagnostics.HoleFailed, "right through");
        Refused(CutHole(plate, top, 2, 5, new ModelHoleOptions { DrillPoint = Angle.FromDegrees(180) }), ModelingDiagnostics.HoleFailed, "118");
        Refused(CutHole(plate, top, 2, 5, new ModelHoleOptions { DrillPoint = Angle.Zero }), ModelingDiagnostics.HoleFailed);
        // A far head as deep as the plate has no seat, one just shallower has
        Refused(CutCounterBoreHole(plate, top, 2, 4, 10, options: Far), ModelingDiagnostics.HoleFailed, "nowhere for its head to sit");
        Made(CutCounterBoreHole(plate, top, 2, 4, 9.99, options: Far), 12000 - Math.PI * (40 + 12 * 9.99));
        // A round far side narrower than the head's mouth is refused or cut as a near one there would be
        var rod = Placement.FromFrame(Frame3D.At(new Point3D(-20, 0, 0), zDirection: new Vector3D(1, 0, 0))) * new Cylinder(10, 100);
        var near = CutCounterBoreHole(rod, [At(0, 0, -10, 0, 0, -1)], 2, 4, 3).Value.Volume;
        Made(CutCounterBoreHole(rod, [At(0, 0, 10)], 2, 4, 3, options: Far), near, 1e-9);
    }
}
