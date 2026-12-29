using Kerf.Construction;
using Kerf.Healing;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Topology;

/// <summary>What the second review of the general checks found (issue 214).</summary>
public class GeneralChecksSecondReviewTests
{
    private const string Cross = "kerf.faces-cross";

    private static Placement At(double x, double y, double z) => Placement.Translation(new Vector3D(x, y, z));

    private static Placement Turn(double x, double y, double z) => Placement.Rotation(Angle.FromDegrees(x), Angle.FromDegrees(y), Angle.FromDegrees(z));

    // A block 60 x 40 x 20 with a void whose skin comes out of its top: valid, and wrong before anything is done to it
    private static Part WithVoidOut(Part inner) =>
        new(ShapeFactory.FromShells([new Box(60, 40, 20).Shape.Shells().Single(), (Shell)((Shape)inner.Shape.Shells().Single()).Reversed()], checkResult: false).Value);

    private static Face Top(Part part) => part.Faces().Single(f => f.GeometryKind == GeometryKind.Plane && Math.Abs(f.Center().Z - 10) < 1e-9);

    // The top moved by a hundredth of the size, either way: the crossing moves with it, by far less than the tenth allowed for, and is the
    // input's whatever way the ball's pole and seam lie, or whichever of the void's walls come out at the new height
    [Theory]
    [InlineData("ball")]
    [InlineData("ring")]
    [InlineData("slanted box")]
    public void A_fault_of_the_input_isnt_laid_to_moving_the_face_it_goes_through(string kind)
    {
        var random = new Random(77);
        double U(double from, double to) => from + random.NextDouble() * (to - from);
        var blamed = new List<string>();
        for (int i = 0; i < 40; i++)
        {
            double up = U(0.5, 4), a = U(0, 360), b = U(0, 90), c = U(0, 360), by = U(0.2, 1);
            var at = At(U(-18, 18), U(-10, 10), 5 + up);
            Part inner = kind switch
            {
                "ball" => at * Turn(a, b, c) * new Sphere(5),
                "ring" => at * Turn(60, b, c) * new Torus(4, 1.5),
                _ => at * Turn(b / 4, 10, c) * new Box(6, 8, 10),
            };
            Part part = WithVoidOut(inner);
            foreach (double way in new[] { by, -by })
            {
                var made = OffsetFaces(part, [Top(part)], way);
                if (made.IsFailure && made.Error!.Code.Value == Cross)
                    blamed.Add($"{i}: up {up:F2}, turned {a:F0} {b:F0} {c:F0}, moved {way:F2}: {made.Error.Message}");
            }
        }
        Assert.True(blamed.Count == 0, $"{blamed.Count} blamed\n{string.Join('\n', blamed)}");
    }

    // A round bar kept as splines, good to 6e-5, laid on a plate 2e-4 too low: the Boolean leaves the two whole, with the right
    // volume to 1e-9, and at 1e-4 or 3e-4 nothing is said. It may be warned of, but isn't proved wrong by three times the looseness
    [Theory]
    [InlineData(1.5e-4)]
    [InlineData(2e-4)]
    public void Bodies_that_sink_into_each_other_by_about_their_looseness_arent_refused(double deep)
    {
        Part bar = (Part)((Part)(Turn(0, 90, 10) * new Cylinder(4, 20))).ToSplines(), plate = new Box(60, 60, 20);
        foreach (bool boss in new[] { true, false })
        {
            Part laid = At(0, 0, boss ? 14 - deep : 6 + deep) * bar;
            var made = boss ? plate.Add(laid) : plate.Subtract(laid);
            Assert.True(made.IsSuccess || made.Error!.Code.Value != Cross, made.IsFailure ? made.Error!.Message : "");
        }
    }

    // The same of a side drafted, whose wall is tilted as well as moved
    [Fact]
    public void Nor_to_drafting_it()
    {
        var random = new Random(5);
        double U(double from, double to) => from + random.NextDouble() * (to - from);
        int made = 0;
        string why = "";
        for (int i = 0; i < 20; i++)
        {
            Part part = WithVoidOut(At(25 + U(0.5, 4), U(-10, 10), U(-3, 3)) * Turn(U(0, 360), U(0, 90), U(0, 360)) * new Sphere(5));
            Face side = part.Faces().Single(f => f.GeometryKind == GeometryKind.Plane && Math.Abs(f.Center().X - 30) < 1e-9);
            var drafted = Draft(part, [side], Frame3D.XY, Angle.FromDegrees(U(1, 4)));
            made += drafted.IsSuccess ? 1 : 0;
            why = drafted.Error?.Message ?? why;
            Assert.True(drafted.IsSuccess || drafted.Error!.Code.Value != Cross, drafted.IsFailure ? $"{i}: {drafted.Error!.Message}" : "");
        }
        Assert.True(made > 0, "none was drafted: " + why);
    }

    // ---- A straight extrusion of a flat face whose outline was checked ----

    private static AssuranceNotChecked? Crossings(ModelShape made) => made.Assurance.NotChecked.SingleOrDefault(c => c.Code == Cross);

    private static Sketch Curved()
    {
        Point3D a = new(0, 0, 0), b = new(10, 0, 0);
        return new Sketch([(Shape)ShapeFactory.FromWire(ShapeFactory.FromEdgesInAnyOrder(
            [new Spline([a, new Point3D(3, 4, 0), new Point3D(7, 3, 0), b]).Edges()[0], new Spline([b, new Point3D(5, -4, 0), a]).Edges()[0]]).Value, true, true).Value]);
    }

    [Fact]
    public void The_walls_of_a_straight_extrusion_arent_looked_at_and_dont_cross_if_they_are()
    {
        Sketch plate = new Rectangle(30, 20), holed = plate.Subtract(At(4, 2, 0) * new Circle(3)).Value;
        (string Name, Func<Part> Make)[] straight =
        [
            ("text", () => Extrude(new Text("Kerf & co.", 10), 2).Value),
            ("text down", () => Extrude(new Text("8%", 10), -3).Value),
            ("text turned and far off", () => Extrude(At(5e4, 200, -30) * Turn(20, 30, 40) * new Text("Swage", 10), 2).Value),
            ("text aslant", () => Extrude(new Text("Swage", 10), 5, new ModelExtrudeOptions { Direction = new Direction3D(1, 1, 0.5) }).Value),
            ("a curved outline", () => Extrude(Curved(), 4).Value),
            ("a holed plate", () => Extrude(holed, 4).Value),
            ("a holed plate, both ways", () => Extrude(holed, 4, new ModelExtrudeOptions { BothDirections = true }).Value),
            ("a holed plate, two sides", () => Extrude(holed, 4, new ModelExtrudeOptions { SecondAmount = 7 }).Value),
            ("a polygon", () => Extrude(new RegularPolygon(10, 7), 1e-3).Value),
        ];
        foreach (var (name, make) in straight)
        {
            Part made = make();
            var said = Crossings(made);
            Assert.True(said is { Kind: NotCheckedKind.NotNeeded }, name);
            Assert.Contains("straight extrusion", said!.Reason, StringComparison.Ordinal);
            // The others are made all the same, and it isn't taken for a shape that needs none
            Assert.Equal(2, made.Assurance.Checks.Count(c => c.Code is "kerf.outline-open" or "kerf.tolerance-grown"));
            Assert.Null(GeneralChecks.ByConstruction(made.Assurance));
            using (GeneralChecks.WithoutSkips())
            {
                Part asked = make();
                Assert.Empty(asked.Warnings);
                Assert.True(asked.Assurance.Checks.Any(c => c.Code == Cross), name);
            }
        }
    }

    [Fact]
    public void Those_of_any_other_extrusion_are_and_so_is_what_is_made_from_one()
    {
        Sketch text = new Text("Kerf", 10), plate = new Rectangle(30, 20), holed = plate.Subtract(At(4, 2, 0) * new Circle(3)).Value;
        Part Of(Sketch profile, ModelExtrudeOptions options) => Extrude(profile, 2, options).Value;
        (string Name, Part Made)[] others =
        [
            ("tapered", Of(holed, new() { Taper = Angle.FromDegrees(3) })),
            ("both ways, fused", Of(Curved(), new() { BothDirections = true })),
            ("hardly out of its plane", Of(holed, new() { Direction = new Direction3D(1, 0, 0.005) })),
            ("too short", Extrude(holed, 1e-4).Value),
            ("cut", ((Part)Extrude(text, 2).Value).Subtract(new Box(100, 2, 1)).Value),
            ("added to", new Box(60, 20, 2).Add(Extrude(text, 2).Value).Value),
            ("scaled down", Extrude(holed, 2).Value.Scaled(1e-4)),
        ];
        Assert.All(others, o => Assert.True(Crossings(o.Made) is not { Kind: NotCheckedKind.NotNeeded }, o.Name));
        // Moved or evenly scaled it is as it was
        Assert.Equal(NotCheckedKind.NotNeeded, Crossings(Extrude(holed, 2).Value.Moved(At(1, 2, 3)))!.Kind);
        Assert.Equal(NotCheckedKind.NotNeeded, Crossings(Extrude(holed, 2).Value.Scaled(2))!.Kind);
    }

    [Fact]
    public void An_outline_that_crosses_itself_is_refused_by_its_own_check_before_any_skip()
    {
        Wire bow = ShapeFactory.Polygon([new(0, 0, 0), new(10, 10, 0), new(10, 0, 0), new(0, 10, 0)], closed: true).Value;
        var face = Face.FromWires(bow, [], planarOnly: true, checkResult: false).Value;
        Assert.False(((Shape)face).Validate().IsValid);
        var made = Extrude(new Sketch(face), 5);
        Assert.True(made.IsFailure || Crossings(made.Value) is not { Kind: NotCheckedKind.NotNeeded });
    }
}
