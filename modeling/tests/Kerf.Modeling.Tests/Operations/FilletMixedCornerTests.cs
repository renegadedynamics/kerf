// Corners where a convex edge and a concave one end together (kernel decision 95101): the warning where the corner is a patch, and
// no warning where it isn't.
namespace Kerf.Modeling.Tests;

using Kerf.Fillets;
using Kerf.Modeling;
using static Kerf.Modeling.Operations;

public class FilletMixedCornerTests
{
    // Two flats 8 thick, 40 long and 30 wide that meet at an angle; the root is the y axis from 0 to -30
    internal static Part Bracket(double degrees)
    {
        double a = degrees * Math.PI / 180, m = 8 / Math.Tan(a / 2), c = Math.Cos(a), s = Math.Sin(a);
        var outline = new Polygon([new(0, 0, 0), new(40, 0, 0), new(40, -8, 0), new(-m, -8, 0), new((40 * c) - (8 * s), (40 * s) + (8 * c), 0), new(40 * c, 40 * s, 0)]);
        return Placement.Rotation(x: Angle.FromDegrees(90)) * Extrude(outline, 30).Value;
    }

    internal static Edge Along(Part part, Func<Point3D, bool> on) => part.Edges().Single(e => new[] { 0.0, 0.3, 1 }.All(t => on(e.PositionAt(t))));

    internal static Edge Root(Part part) => Along(part, p => Math.Abs(p.X) < 1e-6 && Math.Abs(p.Z) < 1e-6);

    internal static Edge Front(Part part) => Along(part, p => Math.Abs(p.Y) < 1e-6 && Math.Abs(p.Z) < 1e-6 && p.X > -1e-6);

    // The front edge of the flat that rises, all but upright
    internal static Edge Riser(Part part, double degrees)
    {
        double a = degrees * Math.PI / 180;
        return Along(part, p => Math.Abs(p.Y) < 1e-6 && Math.Abs((p.X * Math.Sin(a)) - (p.Z * Math.Cos(a))) < 1e-6 && p.Z > -1e-6);
    }

    private static Result<Part> Blend(Part part, bool chamfer, double size, params Edge[] edges) => chamfer ? Chamfer(part, edges, size) : Fillet(part, edges, size);

    internal static Diagnostic[] Warned(Result<Part> made) => [.. made.Diagnostics.Where(d => d.Code == FilletDiagnostics.CornerPatched)];

    [Theory]
    [InlineData(45, false)]
    [InlineData(90, false)]
    [InlineData(120, false)]
    [InlineData(45, true)]
    [InlineData(90, true)]
    [InlineData(120, true)]
    public void A_patched_corner_is_warned_of(double degrees, bool chamfer)
    {
        Part part = Bracket(degrees);
        Edge root = Root(part), front = Front(part);
        Result<Part> made = Blend(part, chamfer, 2, root, front);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Diagnostic said = Assert.Single(Warned(made));
        Assert.False(said.IsError);
        Assert.Contains("(0, 0, 0)", said.Message, StringComparison.Ordinal);
        Assert.Contains("isn't the exact shape", said.Message, StringComparison.Ordinal);
        Assert.Equal(3, said.Shapes.Length);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void A_corner_with_every_edge_blended_is_not(bool chamfer)
    {
        Part part = Bracket(90);
        Result<Part> made = Blend(part, chamfer, 2, Root(part), Front(part), Riser(part, 90));
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Empty(Warned(made));
    }

    [Fact]
    public void Nor_edges_of_both_kinds_that_dont_meet_nor_one_kind_alone()
    {
        Part part = Bracket(90);
        Edge far = Along(part, p => Math.Abs(p.X - 40) < 1e-6 && Math.Abs(p.Z) < 1e-6);
        Assert.Empty(Warned(Fillet(part, [Root(part), far], 2)));
        Assert.Empty(Warned(Fillet(part, [Root(part)], 2)));
        Assert.Empty(Warned(Fillet(part, [Front(part), Riser(part, 90)], 2)));
    }

    // The corner far from the origin is worked on near it, and named where it is
    [Fact]
    public void The_place_said_is_the_callers()
    {
        Part part = Placement.Translation(1e6, 0, 0) * Bracket(90);
        Edge root = Along(part, p => Math.Abs(p.X - 1e6) < 1e-6 && Math.Abs(p.Z) < 1e-6), front = Along(part, p => Math.Abs(p.Y) < 1e-6 && Math.Abs(p.Z) < 1e-6 && p.X > 1e6 - 1e-6);
        Diagnostic said = Assert.Single(Warned(Fillet(part, [root, front], 2)));
        Assert.Contains("(1E+06, 0, 0)", said.Message, StringComparison.Ordinal);
    }
}
