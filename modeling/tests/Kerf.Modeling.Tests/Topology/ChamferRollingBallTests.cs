using Kerf.Fillets;
using Kerf.Modeling;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Topology;

/// <summary>
/// A chamfer by a ball's radius, through the kernel's options (decision 90703): the chord between the contacts of a ball of
/// that radius rolled along the edge.
/// </summary>
public class ChamferRollingBallTests
{
    private static readonly ChamferOptions Ball = new() { Mode = ChamferMode.RollingBall };

    [Theory]
    [InlineData(1)]
    [InlineData(2.5)]
    public void A_box_edge_takes_the_triangle_the_balls_contacts_make(double r)
    {
        // Between square faces the ball touches each r from the edge: a right triangle of legs r along the edge's 30
        var box = new Box(20, 30, 10);
        Edge edge = box.Edges().Single(e => Math.Abs(e.TangentAt(0.5).Y) > 0.5 && e.Center().X > 9 && e.Center().Z > 4);
        Result<Part> made = Chamfer(box, [edge], r, Ball);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(20 * 30 * 10 - r * r / 2 * 30, made.Value.Volume, 1e-9 * 6000);
    }

    [Fact]
    public void A_second_length_is_refused()
    {
        var box = new Box(20, 30, 10);
        Edge edge = box.Edges().Single(e => Math.Abs(e.TangentAt(0.5).Y) > 0.5 && e.Center().X > 9 && e.Center().Z > 4);
        Assert.ThrowsAny<ArgumentException>(() => Chamfer(box, [edge], 1, 2, null, Ball));
    }
}
