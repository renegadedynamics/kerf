// A loft's result is checked (kernel decisions on branch fix/silent-wrongs): a closed loft of squares folded back on itself
// and was returned as valid with a third of its volume, and a loft from a section that isn't planar was returned invalid,
// without a word. Each now fails with its code; ordinary lofts are built as before.
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests;

using Kerf.Modeling;

public class LoftCheckedTests
{
    private static Point3D P(double x, double y, double z) => new(x, y, z);

    // A plane square to the circle of radius 30 about Z, at the given angle round it
    private static Plane RingPlane(double degrees)
    {
        var t = degrees * Math.PI / 180;
        return new Plane(P(30 * Math.Cos(t), 30 * Math.Sin(t), 0), new Vector3D(0, 0, 1), new Vector3D(-Math.Sin(t), Math.Cos(t), 0));
    }

    private static List<Shape> Ring(Func<Plane, Wire> section, params double[] angles) =>
        [.. angles.Select(a => (Shape)section(RingPlane(a))), section(RingPlane(angles[0]))];

    private static Wire Square(double side, double z) =>
        Wire.MakePolygon([P(side / 2, side / 2, z), P(-side / 2, side / 2, z), P(-side / 2, -side / 2, z), P(side / 2, -side / 2, z)]);

    // A square 20 wide with two opposite corners raised 1 mm, at the height given
    private static Wire Warped(double z) => Wire.MakePolygon([P(10, 10, z), P(-10, 10, z + 1), P(-10, -10, z), P(10, -10, z + 1)]);

    private static string CodeOf(Action loft) => Assert.Single(Assert.Throws<ModelingException>(loft).Diagnostics, d => d.IsError).Code.Value;

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void A_closed_loft_of_three_squares_that_folds_fails(bool ruled)
    {
        // It came back valid at 4,294.75 mm³ where its sections hold about 13,258: straight segments alone hold 12,627
        var sections = Ring(p => Wire.MakeRect(9, 9, p), 0, 120, 240);
        var failure = Assert.Throws<ModelingException>(() => Solid.MakeLoft(sections, ruled));
        Assert.Equal("construction.loft-folds", failure.Diagnostics[0].Code.Value);
        Assert.Contains("folds back on itself", failure.Message);
        // The folded loft is carried, to look at
        Assert.True(failure.TryGetInvalid(out _));
    }

    [Fact]
    public void A_closed_loft_of_four_squares_that_folds_fails()
    {
        // 8,323 where straight segments hold 13,746
        Assert.Equal("construction.loft-folds", Assert.Throws<ModelingException>(() => Solid.MakeLoft(Ring(p => Wire.MakeRect(9, 9, p), 0, 90, 180, 270))).Diagnostics[0].Code.Value);
    }

    [Fact]
    public void The_operation_says_the_loft_folds()
    {
        // The first face again at the end closes the ring
        List<Shape> faces = [.. new[] { 0.0, 120, 240 }.Select(a => (Shape)Face.Make(Wire.MakeRect(9, 9, RingPlane(a))))];
        var made = Loft([.. faces, faces[0]]);
        Assert.True(made.IsFailure);
        Assert.Equal("construction.loft-folds", made.Error!.Code.Value);
    }

    // Five regular hexagons of radius 5 round the ring, each in its plane square to the circle
    private static Wire Hexagon(Plane plane) =>
        Wire.MakePolygon([.. Enumerable.Range(0, 6).Select(k => plane.FromLocalCoords(P(5 * Math.Cos(k * Math.PI / 3), 5 * Math.Sin(k * Math.PI / 3), 0)))]);

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void A_closed_loft_of_five_hexagons_that_crosses_itself_fails(bool ruled)
    {
        // Smooth it was valid at a volume of -2,670, ruled at 1,853, where straight segments hold about 12,243: inside out where
        // it crosses itself, and crossing itself without folding (decision 10207)
        var failure = Assert.Throws<ModelingException>(() => Solid.MakeLoft(Ring(Hexagon, 0, 72, 144, 216, 288), ruled));
        Assert.Equal("construction.loft-folds", failure.Diagnostics[0].Code.Value);
    }

    [Fact]
    public void A_loft_that_folds_between_two_close_sections_fails()
    {
        // Circles of radius 5 at heights 0 and 20, then moved 12 across at 20.5 and 40: a fold within half a millimetre, finer
        // than an even grid's cells, which sampling each knot span finds
        static Wire At(double x, double z) => Wire.MakeCircle(5, new Plane(P(x, 0, z), new Vector3D(1, 0, 0), new Vector3D(0, 0, 1)));
        Assert.Equal("construction.loft-folds", CodeOf(() => Solid.MakeLoft([At(0, 0), At(0, 20), At(12, 20.5), At(12, 40)])));
    }

    [Theory]
    [InlineData(1e-7)]
    [InlineData(5e-7)]
    public void A_section_warped_by_less_than_its_tolerance_fails_as_not_planar(double lift)
    {
        // Planar to its edges' tolerance, so the cap was made, and invalid: it's the warp that did it
        var warped = Wire.MakePolygon([P(10, 10, 0), P(-10, 10, lift), P(-10, -10, 0), P(10, -10, lift)]);
        Assert.Equal("modeling.not-planar", Assert.Throws<ModelingException>(() => Solid.MakeLoft([warped, Square(16, 20)])).Diagnostics[0].Code.Value);
    }

    [Fact]
    public void A_closed_loft_of_circles_is_built()
    {
        // Three circles of radius 5 round the ring: between the 12,243 of straight segments and the 14,804 of a torus
        var loft = Solid.MakeLoft(Ring(p => Wire.MakeCircle(5, p), 0, 120, 240));
        Assert.True(loft.IsValid);
        Assert.Equal(12396.19, loft.Volume, 0.01);
    }

    [Fact]
    public void A_loft_whose_first_section_isnt_planar_fails_as_not_planar()
    {
        var failure = Assert.Throws<ModelingException>(() => Solid.MakeLoft([Warped(0), Square(16, 20)]));
        Assert.Equal("modeling.not-planar", failure.Diagnostics[0].Code.Value);
        Assert.Contains("first section", failure.Message);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void A_loft_whose_last_section_isnt_planar_fails_as_not_planar(bool ruled)
    {
        var failure = Assert.Throws<ModelingException>(() => Solid.MakeLoft([Square(16, 0), Warped(20)], ruled));
        Assert.Equal("modeling.not-planar", failure.Diagnostics[0].Code.Value);
        Assert.Contains("last section", failure.Message);
    }

    [Fact]
    public void A_shell_from_a_section_that_isnt_planar_is_built()
    {
        // A shell has no caps to make
        var shell = Shell.MakeLoft([Warped(0), Square(16, 20)]);
        Assert.True(shell.IsValid);
    }

    [Fact]
    public void A_section_that_isnt_planar_between_two_that_are_is_lofted()
    {
        var loft = Solid.MakeLoft([Square(16, 0), Warped(10), Square(16, 20)]);
        Assert.True(loft.IsValid);
        Assert.Equal(7000.13, loft.Volume, 0.01);
    }

    [Fact]
    public void A_ruled_loft_to_a_vertex_is_built()
    {
        // The cone's apex, where the derivatives vanish, isn't a fold
        var loft = Solid.MakeLoft([Wire.MakeCircle(10), Wire.MakeCircle(6, Plane.XY.Offset(10)), Vertex.Make(0, 0, 20)], ruled: true);
        Assert.True(loft.IsValid);
        Assert.Equal(2429.50, loft.Volume, 0.01);
    }

    [Theory]
    [InlineData("duct", 5721.74)]
    [InlineData("twisted rectangles", 6500.00)]
    [InlineData("three circles", 1457.70)]
    [InlineData("handle", 6436.37)]
    public void Ordinary_lofts_are_built_as_before(string name, double volume)
    {
        static Plane Arch(double degrees)
        {
            var t = degrees * Math.PI / 180;
            return new Plane(P(40 * Math.Cos(t), 0, 40 * Math.Sin(t)), new Vector3D(0, 1, 0), new Vector3D(Math.Sin(t), 0, -Math.Cos(t)));
        }
        List<Shape> sections = name switch
        {
            "duct" => [Wire.MakeCircle(10), Wire.MakePolygon([P(8, 8, 20), P(-8, 8, 20), P(-8, -8, 20), P(8, -8, 20)])],
            "twisted rectangles" => [Wire.MakePolygon([P(10, 5, 0), P(-10, 5, 0), P(-10, -5, 0), P(10, -5, 0)]),
                                     Wire.MakePolygon([P(-5, 10, 30), P(-5, -10, 30), P(5, -10, 30), P(5, 10, 30)])],
            "three circles" => [Wire.MakeCircle(10), Wire.MakeCircle(1, Plane.XY.Offset(10)), Wire.MakeCircle(10, Plane.XY.Offset(20))],
            _ => [Wire.MakeCircle(5, Arch(180)), Wire.MakeEllipse(4.5, 3, Arch(120)), Wire.MakeEllipse(4.5, 3, Arch(60)), Wire.MakeCircle(5, Arch(0))],
        };
        var loft = Solid.MakeLoft(sections);
        Assert.True(loft.IsValid);
        Assert.Equal(volume, loft.Volume, 0.01);
    }
}
