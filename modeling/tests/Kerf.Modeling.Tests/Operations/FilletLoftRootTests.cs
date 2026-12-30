using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Topology;
using Xunit;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Operations;

/// <summary>Fillets along the root of a twisted lofted blade on a drum, whose strips meet at corners that hardly turn (kernel decision 95901).</summary>
public class FilletLoftRootTests
{
    private static Placement Turned(double x, double y, double z) => Placement.Rotation(Angle.FromDegrees(x), Angle.FromDegrees(y), Angle.FromDegrees(z));

    // An ellipse square to X at x = r, turned by `turn` less `twist` over the blade's length; its half axes from `wide` and `thick`
    private static Sketch Oval(double r, double turn, double twist, double wide, double wider, double thick)
    {
        double t = (r - 9) / 55;
        return (Sketch)(Placement.Translation(r, 0, 0) * Turned(0, 90, 0) * Turned(0, 0, turn - twist * t) * new Ellipse(wide + wider * t, thick - 0.7 * t));
    }

    private static Part Lofted(double[] at, double turn, double twist, double wide, double wider, double thick) =>
        Loft(at.Select(r => Oval(r, turn, twist, wide, wider, thick)).ToArray()).Value.Part;

    // The edges of the whole that lie on both parts
    private static Edge[] Root(Part whole, Part host, Part body) =>
        [.. whole.Edges().Where(e => new[] { 0.1, 0.37, 0.5, 0.81 }.All(u => On(host, e.PositionAt(u)) && On(body, e.PositionAt(u))))];

    private static bool On(Part part, Point3D p) => part.Faces().Any(f => f.DistanceTo(p) < 1e-4);

    private static (Part Part, Edge[] Root) Blade()
    {
        Part part = (Part)new Cylinder(14, 16) + Lofted([9, 22, 36, 50, 64], 138, 30, 8, 11, 1.5);
        Edge[] root = [.. part.Edges().Where(static e => Enumerable.Range(0, 5).All(i => e.PositionAt(i / 4.0) is var p && Math.Abs(Math.Sqrt(p.X * p.X + p.Y * p.Y) - 14) < 1e-3 && Math.Abs(p.Z) < 7.95)
                                                         && Math.Abs(e.PositionAt(0).Z - e.PositionAt(1).Z) < e.Length - 1e-6)];
        Assert.Equal(8, root.Length);
        return (part, root);
    }

    // The volumes are 0.13.1's, whose rounds were held to a ball at rest on the drum and the blade: on it to 0.001 of the radius but for a patch of 0.006 mm2
    [Theory]
    [InlineData(0.2, 0.283846)]
    [InlineData(0.5, 1.767973)]
    [InlineData(1.0, 7.033887)]
    public void The_whole_root_of_a_twisted_blade_is_rounded(double radius, double added)
    {
        (Part part, Edge[] root) = Blade();
        Result<Part> rounded = Fillet(part, root, radius);
        Part made = rounded.Value;
        Assert.True(made.IsValid);
        Assert.Equal(added, made.Volume - part.Volume, 2e-5 * radius);
        // One corner of three edges is filled where its mitre wasn't found, and says so; it's off the ball by about 0.0001 of the radius
        Diagnostic patched = Assert.Single(rounded.Diagnostics, static d => d.Code == FilletDiagnostics.CornerPatched);
        Assert.True(patched.TryGetValue("off", out double off));
        Assert.InRange(off, 0, 0.001 * radius);
    }

    [Fact]
    public void The_largest_round_of_a_twisted_blades_root_is_found()
    {
        (Part part, Edge[] root) = Blade();
        Assert.InRange(part.FindMaximumFilletRadius(root).Value, 1.45, 1.6);
    }

    [Fact]
    public void A_corner_that_isnt_closed_says_where_and_why()
    {
        Part host = (Part)new Cone(16, 12, 20), blade = Lofted([9, 25, 45, 64], 60, 45, 5, 6, 2), part = (Part)(host + blade);
        Result<Part> made = Fillet(part, Root(part, host, blade), 0.2);
        Assert.StartsWith("The fillet couldn't be built at the corner at (14.0196, 4.35019, -3.39486), where 2 edges that are rounded meet: ", made.Error!.Message);
        Assert.DoesNotContain("error: )", made.Error.Message);
    }

    // Two lofts end to end, joined at x = 13.2 inside a slab whose face is at 15: 0.13.1 refused it too, as it isn't right
    [Fact]
    public void A_patch_in_a_mitres_place_that_cant_be_held_to_the_ball_is_refused_with_its_reason()
    {
        Part host = (Part)(Placement.Translation(13, 0, 0) * new Box(4, 40, 40));
        Part blade = (Part)(Lofted([9, 13.2], 138, 30, 5, 11, 1.5) + Lofted([13.2, 30, 64], 138, 30, 5, 11, 1.5)), part = (Part)(host + blade);
        Result<Part> made = Fillet(part, Root(part, host, blade), 0.5);
        Assert.Contains("is wrong where two of them meet at a corner, at (15, 4.52874, 4.16027): the two rounds' meeting wasn't found", made.Error!.Message);
    }

    // The part can't be put together round this patch, where the engine throws: the message was "the operation failed"
    [Fact]
    public void A_corner_whose_patch_the_part_cant_be_joined_to_says_where()
    {
        Part host = (Part)new Cylinder(14, 30), blade = Lofted([9, 25, 45, 64], 150, 60, 4, 4, 2.5), part = (Part)(host + blade);
        Result<Part> made = Fillet(part, Root(part, host, blade), 0.2);
        Assert.Contains("is wrong where two of them meet at a corner, at (", made.Error!.Message);
        Assert.Contains("the two rounds' meeting wasn't found", made.Error.Message);
        Assert.DoesNotContain(made.Diagnostics, static d => d.Message.Contains("the operation failed", StringComparison.Ordinal));
    }
}
