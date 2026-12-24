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
}
