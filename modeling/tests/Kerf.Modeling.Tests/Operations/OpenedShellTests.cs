namespace Kerf.Modeling.Tests.Operations;

using Kerf.Geometry;
using Kerf.Modeling;
using Ops = Kerf.Modeling.Operations;
using static Kerf.Modeling.Operations;

/// <summary>
/// <c>Hollow</c> and an inward or outward <c>Offset</c> of a part opened beside a concave edge, which gave a closed solid with a face
/// of no thickness over the opening, valid and without a word (kernel decision 75001).
/// </summary>
public class OpenedShellTests
{
    // A box 20 x 16 x 10 about the origin with a pad 8 x 6 x 5 on the middle of its top
    private static Part Pad() => new Box(20, 16, 10).Add(Placement.Translation(0, 0, 7) * new Box(8, 6, 6)).Value;

    private static Face Side(Part part) => part.Faces().Single(f => f.Center().DistanceTo(new Point3D(0, -3, 7.5)) < 1e-6);

    [Fact]
    public void Hollow_and_offset_open_a_pads_side()
    {
        Part part = Pad();
        var options = new ModelOffsetOptions { Openings = [Side(part)] };
        foreach (Part made in new[] { Ops.Hollow(part, -0.4, options).Value, Ops.Offset(part, -0.4, options).Value })
        {
            Assert.True(made.IsValid);
            // The part less its void, by hand: the box's, the pad's, and the quarter rounds beside the pad's foot (kernel
            // OpenedLidTests has the sum)
            Assert.Equal(552.82794, made.Volume, 1e-3);
            Assert.True(made.Faces().Min(f => f.DistanceTo(new Point3D(0, -3, 7.5))) > 1);
        }
    }

    [Fact]
    public void Offset_outwards_opens_the_inside_of_an_L()
    {
        // An L of 16 along y: 20 x 10 with an arm 6 wide standing 9 above it, opened at the arm's inner side
        Part part = new Box(20, 16, 10).Add(Placement.Translation(-7, 0, 9) * new Box(6, 16, 10)).Value;
        Face inner = part.Faces().Single(f => f.Center().DistanceTo(new Point3D(-4, 0, 9.5)) < 1e-6);
        Part made = Ops.Offset(part, 0.4, new ModelOffsetOptions { Openings = [inner] }).Value;
        Assert.True(made.IsValid);
        // The kept faces (69 of the L's outline by 16, its two ends of 254) by 0.4, a quarter cylinder along each convex edge
        // between two of them (4 of 16, 69 at each end) and an eighth of a ball at each of their 8 corners
        double expected = (69 * 16 + 2 * 254) * 0.4 + (4 * 16 + 2 * 69) * Math.PI * 0.16 / 4 + 8 * Math.PI * 0.064 / 6;
        Assert.Equal(expected, made.Volume, 1e-3);
        Assert.True(made.Faces().Min(f => f.DistanceTo(new Point3D(-4, 0, 9.5))) > 0.5);
    }

    [Fact]
    public void An_opening_that_comes_out_shut_is_an_error()
    {
        Part part = Pad();
        var made = Ops.Hollow(part, -0.4, new ModelOffsetOptions { Openings = [Side(part)], Join = JoinKind.Intersection });
        Assert.False(made.IsSuccess);
        Assert.Contains(made.Diagnostics, d => d.Message.Contains("came out covered whole", StringComparison.Ordinal));
    }

    // The engine's solid here isn't valid once opened; carried by the failure, it was repaired into one shut again
    [Fact]
    public void An_opened_shell_that_isnt_valid_is_not_repaired_into_a_shut_one()
    {
        static Part Block(double x0, double y0, double z0, double x1, double y1, double z1) =>
            Placement.Translation((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * new Box(x1 - x0, y1 - y0, z1 - z0);
        // A slot in a plate's edge, running in under a pad
        Part part = Block(0, 0, 0, 25, 19, 8).Subtract(Block(16, 7, 4, 25, 10, 8)).Value.Add(Block(12, 3, 8, 18, 9, 15)).Value;
        Face side = part.Faces().Single(f => f.Center().DistanceTo(new Point3D(20.5, 10, 6)) < 1e-6);
        var made = Ops.Offset(part, 1, new ModelOffsetOptions { Openings = [side], Join = JoinKind.Intersection });
        Assert.False(made.IsSuccess);
    }

    // The offsets of faces that run on smoothly from the opening never meet it, and it came out shut: in silence where half its
    // width was up to √(t² + 2rt), within reach of the rounds' surfaces run on
    [Theory]
    [InlineData(40, 10, 20, false, 3, 2)]
    [InlineData(60, 36, 30, true, 10, 3)]
    [InlineData(40, 30, 20, false, 3, 2)]
    public void A_flat_top_with_rounded_edges_is_never_shut_in_silence(double x, double y, double z, bool all, double radius, double wall)
    {
        Part box = new Box(x, y, z);
        Part part = Ops.Fillet(box, box.Edges().Where(e => all || e.PositionAt(0.5).Z > z / 2 - 1e-6), radius).Value;
        Face top = part.Faces().Single(f => f.Center().DistanceTo(new Point3D(0, 0, z / 2)) < 1e-6);
        foreach (JoinKind join in new[] { JoinKind.Arc, JoinKind.Intersection })
        {
            Assert.False(Ops.Hollow(part, -wall, new ModelOffsetOptions { Openings = [top], Join = join }).IsSuccess);
        }
    }

    // The way round the changelog gives, as printed there
    [Fact]
    public void The_changelogs_way_round_a_rounded_top_is_exact()
    {
        const double wall = 2;
        Part box = new Box(40, 30, 20), cylinder = new Cylinder(20, 20);
        foreach (Part sharp in new[] { box, cylinder })
        {
            Part part = Fillet(sharp, sharp.Edges().Where(e => Math.Abs(e.PositionAt(0).Z - 10) < 1e-6 && Math.Abs(e.PositionAt(0.5).Z - 10) < 1e-6), 3).Value;
            Face top = part.Faces().Where(f => f.GeometryKind == GeometryKind.Plane).MaxBy(f => f.Center().Z)!;
            Part shell = part - Offset(part, -wall).Value - Extrude(top, -wall).Value;
            Assert.True(shell.IsValid);
            Assert.Equal(part.Volume - Offset(part, -wall).Value.Volume - top.Area * wall, shell.Volume, 1e-6 * part.Volume);
            Assert.True(shell.Faces().Min(f => f.DistanceTo(top.Center())) > 1);
        }
    }
}
