namespace Kerf.Modeling.Tests.Operations;

using Kerf.Geometry;
using Kerf.Modeling;
using Ops = Kerf.Modeling.Operations;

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

    // GitHub issue 179: the offsets of faces that run on smoothly from the opening never meet it, and it came out shut, in silence
    // where half its width was up to √(t² + 2rt), within reach of the rounds' surfaces run on
    [Theory]
    [InlineData(40, 10, 20, false, 3, 2)]
    [InlineData(60, 36, 30, true, 10, 3)]
    [InlineData(40, 30, 20, false, 3, 2)]
    [InlineData(40, 30, 20, true, 2, 2)]
    [InlineData(40, 30, 20, false, 2, 2)]
    [InlineData(40, 30, 20, true, 1, 2.5)]
    [InlineData(40, 30, 20, false, 1, 2.5)]
    public void A_flat_top_with_rounded_edges_is_opened(double x, double y, double z, bool all, double radius, double wall)
    {
        Part box = new Box(x, y, z);
        Part part = Ops.Fillet(box, box.Edges().Where(e => all || Near(e.PositionAt(0.5).Z, z / 2)), radius).Value;
        double expected = part.Volume - Inside(x, y, z, all, radius, wall);
        foreach (JoinKind join in new[] { JoinKind.Arc, JoinKind.Intersection })
        {
            var options = new ModelOffsetOptions { Openings = [Top(part)], Join = join };
            foreach (Part made in new[] { Ops.Hollow(part, -wall, options).Value, Ops.Offset(part, -wall, options).Value })
            {
                Assert.True(made.IsValid);
                Assert.Equal(expected, made.Volume, 1e-5 * expected);
                Assert.True(made.Faces().Min(f => f.DistanceTo(new Point3D(0, 0, z / 2))) > 0.5);
                // A lid holds nothing, but a mesh of it does
                Assert.Equal(expected, MeshVolume(made), 0.01 * expected);
            }
        }
    }

    // What is taken out: the block moved in by the wall, its rounds that much tighter, and over it the flat top's column, as wide
    // as the opening where the round is wider than the wall and as the inside where it isn't
    private static double Inside(double x, double y, double z, bool all, double radius, double wall)
    {
        double r = Math.Max(0, radius - wall), e = Math.Max(radius, wall), a = x - 2 * wall, b = y - 2 * wall, c = z - 2 * wall;
        double cut = (4 - Math.PI) * r * r, edges, corners;
        // Each rounded edge takes away r²(1 - π/4) of its length; two or three of them meeting at a corner share some of it
        if (all)
        {
            (edges, corners) = (cut * (a + b + c - 6 * r), 8 * (1 - Math.PI / 6) * r * r * r);
        }
        else
        {
            // Each side's cut run on into the corner, less what the two there share: ∫(r - √(r² - h²))² dh over the round's height
            (edges, corners) = (cut / 2 * (a + b), -4 * (5.0 / 3 - Math.PI / 2) * r * r * r);
        }
        return a * b * c - edges - corners + (x - 2 * e) * (y - 2 * e) * wall;
    }

    private static bool Near(double a, double b) => Math.Abs(a - b) < 1e-6;

    private static Face Top(Part part) => part.Faces().Where(f => f.GeometryKind == GeometryKind.Plane).MaxBy(f => f.Center().Z)!;

    private static double MeshVolume(Part part)
    {
        string file = Path.Combine(Path.GetTempPath(), $"{Guid.NewGuid():N}.stl");
        try
        {
            Exporters3D.ExportStl(part, file);
            return Importers.ImportStl(file).Value.Volume;
        }
        finally
        {
            File.Delete(file);
        }
    }

    [Theory]
    [InlineData(1.5, JoinKind.Arc)]
    [InlineData(1.5, JoinKind.Intersection)]
    [InlineData(4, JoinKind.Arc)]
    [InlineData(5.5, JoinKind.Intersection)]
    public void A_pot_with_a_rounded_rim_is_opened(double wall, JoinKind join)
    {
        Part cylinder = new Cylinder(25, 30);
        Part pot = Ops.Fillet(cylinder, cylinder.Edges().Where(e => Near(e.PositionAt(0.5).Z, 15) && Near(e.PositionAt(0).Z, 15)), 4).Value;
        Part made = Ops.Hollow(pot, -wall, new ModelOffsetOptions { Openings = [Top(pot)], Join = join }).Value;
        double r = Math.Max(0, 4 - wall), outer = 25 - wall, flat = 25 - Math.Max(4, wall);
        // The round's section of area r²(1 - π/4) turned about the axis: ∫π(R² - (R - r + √(r² - h²))²) dh
        double round = Math.PI * (outer * outer * r - ((outer - r) * (outer - r) * r + 2 * (outer - r) * Math.PI * r * r / 4 + 2 * r * r * r / 3));
        double expected = pot.Volume - (Math.PI * outer * outer * (30 - 2 * wall) - round) - Math.PI * flat * flat * wall;
        Assert.True(made.IsValid);
        Assert.Equal(expected, made.Volume, 1e-5 * expected);
        Assert.Equal(expected, MeshVolume(made), 0.02 * expected);
    }

    // A rounded top with a sharp bottom, and a side whose upper edge alone is rounded
    [Fact]
    public void Rounded_and_sharp_edges_of_openings_go_together()
    {
        Part box = new Box(40, 30, 20);
        Part part = Ops.Fillet(box, box.Edges().Where(e => Near(e.PositionAt(0.5).Z, 10)), 3).Value;
        double inside = Inside(40, 30, 20, false, 3, 2), column = 34 * 24 * 2;
        Face bottom = part.Faces().MinBy(f => f.Center().Z)!, side = part.Faces().MaxBy(f => f.Center().X)!;
        foreach (JoinKind join in new[] { JoinKind.Arc, JoinKind.Intersection })
        {
            Part through = Ops.Hollow(part, -2, new ModelOffsetOptions { Openings = [Top(part), bottom], Join = join }).Value;
            Assert.Equal(part.Volume - inside - 36 * 26 * 2, through.Volume, 1e-2);
            Assert.Equal(through.Volume, MeshVolume(through), 0.01 * through.Volume);
            // From the inside's floor at -8 to the round's edge at 7, 26 wide
            Part sideways = Ops.Hollow(part, -2, new ModelOffsetOptions { Openings = [side], Join = join }).Value;
            Assert.Equal(part.Volume - (inside - column) - 26 * 15 * 2, sideways.Volume, 1e-2);
            Assert.Equal(sideways.Volume, MeshVolume(sideways), 0.01 * sideways.Volume);
        }
    }

    // The record as any shell's: the outside its maker's, the inside new, and what is left of the opening the opening's
    [Theory]
    [InlineData(2, false)]
    [InlineData(3, false)]
    [InlineData(4, true)]
    public void A_rounded_tops_record_is_that_of_any_shell(double wall, bool rim)
    {
        Part box = new Box(40, 30, 20);
        Part part = Ops.Fillet(box, box.Edges().Where(e => Near(e.PositionAt(0.5).Z, 10)), 3).Value;
        Part shell = Ops.Offset(part, -wall, new ModelOffsetOptions { Openings = [Top(part)] }).Value;
        Assert.NotNull(shell.History);
        var made = shell.Faces(Select.New).Value;
        // The inside's floor and four sides, and where the wall is thinner than the round its four rounds and the opening's four walls
        Assert.Equal(wall < 3 ? 13 : 5, made.Count);
        Assert.All(made, f => Assert.True(Math.Abs(f.Center().X) < 20 - 1e-6 && Math.Abs(f.Center().Y) < 15 - 1e-6 && f.Center().Z > -10 + 1e-6));
        Assert.Equal((rim ? 10 : 9) + made.Count, shell.Faces().Count);
        Assert.Equal(rim, shell.Faces().Any(f => f.GeometryKind == GeometryKind.Plane && Near(f.Center().Z, 10)));
    }

    // A pad on the opening would come away with its own shell, and a taper's sides wouldn't go on up to the opening
    [Fact]
    public void A_rounded_opening_that_cant_be_shown_right_is_an_error()
    {
        Part box = new Box(40, 30, 20);
        Part rounded = Ops.Fillet(box, box.Edges().Where(e => Near(e.PositionAt(0.5).Z, 10)), 3).Value;
        Part padded = rounded.Add(Placement.Translation(0, 0, 12) * new Box(8, 6, 6)).Value;
        Face round = padded.Faces().Single(f => f.GeometryKind == GeometryKind.Plane && Near(f.Center().Z, 10));
        Assert.False(Ops.Hollow(padded, -2, new ModelOffsetOptions { Openings = [round] }).IsSuccess);

        Part taper = Ops.Extrude(new Rectangle(40, 30), 20, new ModelExtrudeOptions { Taper = Angle.FromDegrees(10) }).Value;
        Part tapered = Ops.Fillet(taper, taper.Edges().Where(e => Near(e.PositionAt(0.5).Z, 20)), 1).Value;
        Assert.False(Ops.Hollow(tapered, -3, new ModelOffsetOptions { Openings = [Top(tapered)] }).IsSuccess);
    }
}
