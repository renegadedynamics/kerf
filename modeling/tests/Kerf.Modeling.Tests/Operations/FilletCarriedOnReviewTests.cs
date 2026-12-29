using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Modeling;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Operations;

/// <summary>Review of rounds past the end of a face (decision 88714): what a round takes past the end of its own edge.</summary>
public class FilletCarriedOnReviewTests
{
    private static readonly Alignment Low = new(Align.Minimum, Align.Minimum, Align.Minimum), Centered = new(Align.Center, Align.Center, Align.Minimum);

    private static Part Block(double x0, double y0, double z0, double x1, double y1, double z1) =>
        Placement.Translation(x0, y0, z0) * (Part)new Box(x1 - x0, y1 - y0, z1 - z0, align: Low);

    private static Part Rod(double x, double y, double z, double r, double h) => Placement.Translation(x, y, z) * (Part)new Cylinder(r, h, align: Centered);

    // A rib whose top edge is broken by half a hole of radius 1.5, 3 wide. The part of the edge asked for ends at the hole, at y 23.8; what's
    // left of the edge on the other side, from 0 to 20.8, wasn't asked for. Its round is 6.2 long and at most 9 (1 - pi / 4) = 1.93 across at
    // radius 3, and what is level with the edge between them, behind the hole, is under 9 more: over 25 has taken the far part as well
    [Theory]
    [InlineData(2)] // Past the rib's thickness: refused before decision 88714, so this one is new
    [InlineData(10, Skip = "Older than decision 88714: within the thickness the rolling ball goes on past a round notch without fillet.past-edge-end. That warning's author has it")]
    public void A_round_that_goes_on_past_a_round_notch_into_the_rest_of_the_edge_says_so(double thick)
    {
        Part part = Block(0, 0, 0, 40, 30, 10) + Block(5, 0, 10, 5 + thick, 30, 14) - Rod(5 + thick, 22.3, -1, 1.5, 40);
        Edge edge = part.Edges().OrderBy(e => e.DistanceTo(new Point3D(5 + thick, 27, 14))).First();
        Result<Part> made = Fillet(part, [edge], 3);
        Assert.True(!made.IsSuccess || part.Volume - made.Value.Volume < 25 || made.Diagnostics.Any(static d => d.Code == FilletDiagnostics.PastEdgeEnd),
            made.IsSuccess ? $"took {part.Volume - made.Value.Volume:F3} with {string.Join(", ", made.Diagnostics.Select(static d => d.Code))}" : "");
    }

    // The edge of a flat 3 thick beside a round boss that stands over part of the round: the boss's wall goes on down to it. By a sum over the
    // plan, with nothing under the boss taken
    [Theory]
    [InlineData(3.996, 14.15900)]
    [InlineData(6.6, 30.83749)]
    public void A_round_past_the_thickness_under_a_boss_leaves_the_boss_its_wall(double r, double taken)
    {
        Part part = Block(-8, -8, 0, 8, 8, 3) + Rod(0, 0, 3, 5, 4) - Rod(0, 0, -1, 4, 10) - Block(4, -20, -9, 30, 20, 9);
        Edge edge = part.Edges().OrderBy(e => e.DistanceTo(new Point3D(4, 7, 3))).First();
        Result<Part> made = Fillet(part, [edge], r);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(made.Value.IsValid);
        Assert.Equal(taken, part.Volume - made.Value.Volume, 2e-3);
        Assert.Contains(made.Diagnostics, static d => d.Code == FilletDiagnostics.PastFaceEnd);
    }
}
