// Moved inwards by more than it is deep, a solid leaves nothing. The kernel's offset can make two faces laid on
// each other then, valid and of volume 0, and Offset returned them (the pump housing trj4_s1-pe-203 of OCCT's data set, solid 1, by 2.8;
// 0.13.1 too). Kernel decision 4186. The parts here were refused before the rule too, by later checks and in other words: no small part that
// came back was found, and the two discs themselves are given to the check in the kernel's OffsetHoldsNothingTests.
namespace Kerf.Modeling.Tests;

using Kerf.Modeling;

public class OffsetLeavesNothingTests
{
    private static Part Round(double z0, double z1, double radius) => Placement.Translation(0, 0, (z0 + z1) / 2) * new Cylinder(radius, z1 - z0);

    private static Part Tube() => Round(0, 10, 21) - Round(0, 10, 19);

    // Linux finds the tube's result badly turned before it finds that it holds nothing: refused, for the other reason
    private static bool SaysSo(Diagnostic d) => d.Message.Contains("it holds nothing", StringComparison.Ordinal)
        || (!OperatingSystem.IsWindows() && d.Code == DiagnosticCode.InvalidResult && d.Message.Contains("Bad orientation of subshape", StringComparison.Ordinal));

    private static Part Slab() => new Box(40, 30, 2);

    // As that housing: a tube on a plate on a pipe, the plate's underside in two faces
    private static Part Housing()
    {
        var whole = Round(0, 1, 24) + (Round(-10, 0, 24) - Round(-10, 0, 20)) + (Round(1, 11, 21) - Round(1, 11, 19));
        var under = whole.Faces().Where(f => f.GeometryKind == GeometryKind.Plane && Math.Abs(f.Center().Z) < 1e-6).ToList();
        return Kerf.Modeling.Operations.SplitFaces(whole, under, Round(-1, 0.5, 19)).Value;
    }

    [Theory]
    [InlineData("tube", 1, JoinKind.Arc)]
    [InlineData("slab", 1, JoinKind.Intersection)]
    [InlineData("housing", 2, JoinKind.Arc)]
    public void An_offset_that_leaves_nothing_is_refused(string part, double by, JoinKind join)
    {
        var made = Kerf.Modeling.Operations.Offset(part switch { "tube" => Tube(), "slab" => Slab(), _ => Housing() }, -by, new ModelOffsetOptions { Join = join });
        Assert.True(made.IsFailure, made.IsSuccess ? $"volume {made.Value.Volume}" : "");
        Assert.Contains(made.Diagnostics, d => d.Code == DiagnosticCode.InvalidResult && SaysSo(d));
    }

    // Hollowed closed by as much, there is no room in it, and what was made for one is refused as such
    [Fact]
    public void A_closed_hollow_with_no_room_in_it_is_refused()
    {
        var made = Kerf.Modeling.Operations.Hollow(Tube(), -1);
        Assert.True(made.IsFailure, made.IsSuccess ? $"volume {made.Value.Volume}" : "");
        Assert.Contains(made.Diagnostics, d => SaysSo(d));
    }

    // Two slabs in one part, one 2 thick and one 10, moved inwards by a little less than 1: both are left, the first 4e-7 thick
    [Theory]
    [InlineData(JoinKind.Arc)]
    [InlineData(JoinKind.Intersection)]
    public void What_little_is_left_beside_another_solid_is_made(JoinKind join)
    {
        const double by = 1 - 2e-7;
        var part = Slab() + Placement.Translation(0, 0, 20) * new Box(40, 30, 10);

        var made = Kerf.Modeling.Operations.Offset(part, -by, new ModelOffsetOptions { Join = join });

        Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : "");
        Assert.Equal(2, made.Value.Solids().Count);
        double area = (40 - 2 * by) * (30 - 2 * by);
        Assert.Equal(area * (2 - 2 * by), made.Value.Solids().Min(s => s.Volume), 1e-4 * area * (2 - 2 * by));
        Assert.Equal(area * (10 - 2 * by), made.Value.Solids().Max(s => s.Volume), 1e-6);
    }

    // Four ten-millionths left between the two sides: thin, and right
    [Theory]
    [InlineData("tube", JoinKind.Intersection)]
    [InlineData("slab", JoinKind.Arc)]
    [InlineData("slab", JoinKind.Intersection)]
    public void What_little_an_offset_leaves_is_made(string part, JoinKind join)
    {
        const double by = 1 - 2e-7;
        double left = 2 - 2 * by;
        double right = part == "tube" ? Math.PI * 40 * left * (10 - 2 * by) : (40 - 2 * by) * (30 - 2 * by) * left;
        var made = Kerf.Modeling.Operations.Offset(part == "tube" ? Tube() : Slab(), -by, new ModelOffsetOptions { Join = join });
        Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : "");
        Assert.Equal(right, made.Value.Volume, 1e-4 * right);
    }
}
