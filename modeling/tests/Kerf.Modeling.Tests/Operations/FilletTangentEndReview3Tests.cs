using Kerf.Geometry;
using Kerf.Modeling;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Operations;

/// <summary>The third review of lane RCF: what the check of the faces within a blend's reach (decision 88711) still lets through. Both are older than the lane.</summary>
public class FilletTangentEndReview3Tests
{
    private static Part Block(double x0, double y0, double z0, double x1, double y1, double z1) =>
        Placement.Translation(x0, y0, z0) * new Box(x1 - x0, y1 - y0, z1 - z0, align: new Alignment(Align.Minimum, Align.Minimum, Align.Minimum));

    // A rod along a wall's foot, wholly inside the blend and out through its two flat ends. No face the blend made on a new surface touches it: the ends
    // are the plate's own planes carried on, which the check leaves out. Adds 321.903 for 291.743, 270 for 239.841 and 750 for 629.363, silent
    [Theory]
    [InlineData(5.0, 0.4, 1.0, false)]
    [InlineData(3.0, 0.4, 0.9, true)]
    [InlineData(5.0, 0.8, 1.6, true)]
    public void A_rod_wholly_inside_the_blend_is_not_counted_twice(double size, double rod, double off, bool chamfer)
    {
        Part wall = Block(-20, -30, -8, 40, 30, 0) + Block(-20, -30, -8, 0, 30, 20);
        Part stand = Block(-3, -44, -8, 6, -36, 12) + Block(-3, 36, -8, 6, 44, 12) + Block(-20, -44, -8, 40, 44, -4);
        Part part = wall + stand + Placement.Translation(off, 0, off) * (Placement.Rotation(x: Angle.FromDegrees(90)) * new Cylinder(rod, 80));
        Edge foot = part.Edges().Single(e => e.DistanceTo(new Point3D(0, 0, 0)) < 1e-6);
        Result<Part> made = chamfer ? Chamfer(part, [foot], size) : Fillet(part, [foot], size);
        if (made.IsSuccess)
        {
            double section = chamfer ? size * size / 2 : size * size * (1 - Math.PI / 4);
            Assert.Equal(part.Volume + 60 * (section - Math.PI * rod * rod), made.Value.Volume, 1e-3);
        }
    }

    // The same with a square rod, whose flats cross only the flats that end the blend, and with ends that are round and not flat
    [Theory]
    [InlineData(false, false)]
    [InlineData(false, true)]
    [InlineData(true, false)]
    [InlineData(true, true)]
    public void A_square_rod_or_a_round_end_changes_nothing_of_that(bool round, bool chamfer)
    {
        Part bar = Block(-20, -30, -8, 40, 30, 0) + Block(-20, -30, -8, 0, 30, 20);
        if (round)
        {
            bar = bar & (Placement.Translation(0, 0, -20) * new Cylinder(32, 60, align: new Alignment(Align.Center, Align.Center, Align.Minimum)));
        }
        Part stand = Block(-3, -44, -8, 6, -36, 12) + Block(-3, 36, -8, 6, 44, 12) + Block(-20, -44, -14, 40, 44, -10) + Block(-3, -44, -14, 6, -36, -8) + Block(-3, 36, -14, 6, 44, -8);
        Part part = bar + stand + Block(0.8, -40, 0.8, 1.4, 40, 1.4);
        Edge foot = part.Edges().Single(e => e.DistanceTo(new Point3D(0, 0, 0)) < 1e-6);
        Result<Part> made = chamfer ? Chamfer(part, [foot], 5) : Fillet(part, [foot], 5);
        Assert.True(made.IsFailure);
        Assert.Contains("passes through another part", made.Error!.Message, StringComparison.Ordinal);
    }

    // A boss's foot and the edge of its wide plate, nearer than the two rounds together. ChFi3d bridges them by a patch, with no crossing and no warning
    [Theory]
    [InlineData(5.0, 6.0)]
    [InlineData(3.0, 5.0)]
    [InlineData(2.0, 3.0)]
    public void The_foot_of_a_boss_and_the_edge_of_its_plate_together_are_what_they_are_one_after_the_other(double radius, double gap)
    {
        Part part = Block(0, -10, 0, 28 + gap, 26, 10) + Placement.Translation(8 + gap, 8, 0) * new Cylinder(8, 20, align: new Alignment(Align.Center, Align.Center, Align.Minimum));
        static bool OnTop(Edge e) => Math.Abs(e.PositionAt(0.5).Z - 10) < 1e-6 && Math.Abs(e.PositionAt(0).Z - 10) < 1e-6;
        Edge[] Foot(Part p) => [.. p.Edges().Where(e => OnTop(e) && Math.Abs(e.PositionAt(0.5).DistanceTo(new Point3D(8 + gap, 8, 10)) - 8) < 1e-6)];
        Edge end = part.Edges().Single(e => OnTop(e) && Math.Abs(e.PositionAt(0.5).X) < 1e-6);
        Part first = Fillet(part, [end], radius).Value;
        Result<Part> both = Fillet(part, [end, .. Foot(part)], radius);
        if (both.IsSuccess)
        {
            Assert.Equal(Fillet(first, Foot(first), radius).Value.Volume, both.Value.Volume, 1e-3);
        }
    }
}
