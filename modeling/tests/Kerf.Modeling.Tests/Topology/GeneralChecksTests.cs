// The general checks of what an operation gives (kernel decisions 88201 to 88204): each fault made by hand, as a step of the
// layer would give it, and what a result says of the checks it passed and those not made.
using Kerf.Healing;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Topology;

public class GeneralChecksTests
{
    private const string Outline = "kerf.invalid-result", Loose = "kerf.tolerance-grown";

    private static Shape Box() => new Box(10, 20, 30).Shape;

    private static ShapeAssurance Assurance(ModelShape made) => made.Assurance;

    // ---- An outline that doesn't close ----

    [Fact]
    public void A_result_with_an_open_outline_is_refused_with_the_shape_attached()
    {
        Shape wrong = WrongShapes.WithOpenOutline(Box());
        var made = Failures.Try(() => new Part(wrong));
        Assert.True(made.IsFailure);
        Assert.Equal(DiagnosticCode.InvalidResult, made.Error!.Code);
        Assert.Contains("doesn't close, at (", made.Error!.Message, StringComparison.Ordinal);
        Assert.Equal(ShapeKind.Face, Assert.Single(made.Error!.Shapes).Type);
        Assert.True(made.TryGetInvalid(out var carried));
        Assert.True(carried.Shape.Solids().Count == 1);

        // The shorthands throw the same
        var thrown = Assert.Throws<ModelingException>(() => Failures.Step(() => new Part(wrong)));
        Assert.Equal(DiagnosticCode.InvalidResult, thrown.Diagnostics.Single(d => d.IsError).Code);
        Assert.NotNull(Failures.InvalidOf(thrown));
    }

    [Fact]
    public void Faces_that_cross_along_an_edge_dividing_neither_are_refused()
    {
        Shape wrong = WrongShapes.WithUndividedCrossing();
        // What was silent: the validity check passes it
        Assert.True(wrong.Validate().IsValid);
        var made = Failures.Try(() => new Part(wrong));
        Assert.True(made.IsFailure);
        Assert.Equal(DiagnosticCode.InvalidResult, made.Error!.Code);
        Assert.Contains("go through each other along an edge that doesn't divide them, at (", made.Error!.Message, StringComparison.Ordinal);
        Assert.Equal(2, made.Error!.Shapes.Length);
        Assert.True(made.TryGetInvalid(out _));

        // As it was given, it is no operation's fault
        Assert.False(ResultChecks.CheckResult(wrong, [wrong]).Single(c => c.Code == DiagnosticCode.InvalidResult).Diagnostic!.IsError);
    }

    [Fact]
    public void Faces_that_only_touch_along_an_edge_arent()
    {
        // Each has an edge lying inside a face, dividing nothing, and is right
        var box = new Box(20, 20, 20);
        Part On(double z, Angle about, Part part) => part.Rotated(Axis3D.YAxis, about).Moved(Placement.Translation(new Vector3D(0, 0, z)));
        Part lying = new Cylinder(3, 10).Rotated(Axis3D.XAxis, Angle.FromDegrees(90));
        Part[] touching =
        [
            box.Add(On(13, default, lying)).Value,
            box.Add(On(10 + 3 * Math.Sqrt(2), Angle.FromDegrees(45), new Box(6, 6, 6))).Value,
            box.Subtract(On(13, default, lying)).Value,
            new Cylinder(5, 10).Add(new Cylinder(5, 10).Moved(Placement.Translation(new Vector3D(10, 0, 3)))).Value,
        ];
        Assert.All(touching, part =>
        {
            Assert.Contains(part.Shape.Faces(), f => ((Shape)f).Edges().Any(e => e.Orientation is Orientation.Internal));
            Assert.Contains(Assurance(part).Checks, c => c.Code == Outline);
        });
    }

    [Fact]
    public void The_place_an_outline_is_open_is_said_where_the_part_is()
    {
        Shape wrong = WrongShapes.WithOpenOutline(Box().Moved(Placement.Translation(new Vector3D(1000, 0, 0))));
        string said = Failures.Try(() => new Part(wrong)).Error!.Message;
        Assert.Matches(@"at \((995|1005), ", said);
    }

    [Fact]
    public void A_fault_of_an_input_isnt_the_operations()
    {
        // The wrong shape made outside Kerf's operations, then used: no operation is refused for it, and it is said
        var wrong = new Part(WrongShapes.WithOpenOutline(Box()));
        var turned = Failures.Try(() => new Part(wrong.Shape.Reversed()));
        Assert.True(turned.IsSuccess, turned.IsFailure ? turned.Error!.Message : "");
        var said = Assert.Single(turned.Diagnostics, d => d.Code == DiagnosticCode.InvalidResult);
        Assert.Equal(Severity.Warning, said.Severity);
        Assert.DoesNotContain(turned.Value.Assurance.Checks, c => c.Code == Outline);

        // Once said, it isn't said again by each operation after
        var again = Failures.Try(() => new Part(turned.Value.Shape.Reversed()));
        Assert.True(again.IsSuccess);
        Assert.DoesNotContain(again.Diagnostics, d => d.Code == DiagnosticCode.InvalidResult);
        Assert.Contains(again.Value.Warnings, d => ReferenceEquals(d, said));
    }

    [Fact]
    public void An_imported_file_with_an_open_outline_is_read_and_said()
    {
        string path = Path.Combine(Path.GetTempPath(), $"kerf-chk-{Guid.NewGuid():N}.brep");
        File.WriteAllText(path, WrongShapes.Text(WrongShapes.WithOpenOutline(Box())));
        try
        {
            var read = Importers.ImportBrep(path);
            Assert.True(read.IsSuccess);
            Assert.Contains(read.Diagnostics, d => d.Code == DiagnosticCode.InvalidResult && d.Severity == Severity.Warning);
        }
        finally
        {
            File.Delete(path);
        }
    }

    [Theory]
    [InlineData(0)]
    [InlineData(1)]
    [InlineData(2)]
    public void Outlines_that_do_close_pass(int which)
    {
        // An edge passed along twice (a round face's seam), an edge of no length (a ball's pole), a slit's edge used both ways
        Part right = which switch
        {
            0 => new Cylinder(5, 10),
            1 => new Sphere(5),
            _ => new Torus(10, 3),
        };
        Assert.Contains(Assurance(right).Checks, c => c.Code == Outline && c.Basis == CheckBasis.Proved);
    }

    // ---- Tolerance grown ----

    [Fact]
    public void A_result_much_looser_than_what_it_was_made_from_is_warned_of()
    {
        var box = new Box(10, 20, 30);
        var made = Failures.Try(() => new Part(WrongShapes.Loosened(box.Shape, 0.5)));
        Assert.True(made.IsSuccess);
        var said = Assert.Single(made.Diagnostics);
        Assert.Equal(DiagnosticCode.ToleranceGrown, said.Code);
        Assert.True(said.TryGetValue("largest", out double largest) && largest == 0.5);
        Assert.True(said.TryGetValue("inputs", out double inputs) && inputs == 1e-7);
        Assert.Contains(made.Value.Warnings, d => ReferenceEquals(d, said));
        Assert.DoesNotContain(Assurance(made.Value).Checks, c => c.Code == Loose);
        Assert.DoesNotContain(Assurance(made.Value).NotChecked, c => c.Code == Loose);
    }

    [Theory]
    [InlineData(0.02)]     // under a thousandth of its size
    [InlineData(9e-7)]     // under ten times the least tolerance
    public void A_result_a_little_loose_isnt(double tolerance)
    {
        var made = Failures.Try(() => new Part(WrongShapes.Loosened(Box(), tolerance)));
        Assert.Empty(made.Diagnostics);
        Assert.Contains(Assurance(made.Value).Checks, c => c.Code == Loose && c.Basis == CheckBasis.Proved);
    }

    [Fact]
    public void A_result_no_looser_than_what_it_was_made_from_isnt()
    {
        // Loose already as an object, and as a kernel shape given where an object goes
        Shape loose = WrongShapes.Loosened(Box(), 0.5);
        var part = new Part(loose);
        var far = new Box(1, 1, 1).Moved(Placement.Translation(new Vector3D(100, 0, 0)));
        foreach (var made in new[] { part.Add(far).Value, new Part(far).Add(loose).Value, new Part(far) + loose })
            Assert.DoesNotContain(made.Warnings, d => d.Code == DiagnosticCode.ToleranceGrown);
    }

    [Fact]
    public void An_operation_that_says_its_own_tolerance_grew_doesnt_say_it_twice()
    {
        var made = Failures.Try(() =>
        {
            WarningLog.Raise(Kerf.Booleans.BooleanDiagnostics.ToleranceGrown, "It grew.");
            return new Part(WrongShapes.Loosened(Box(), 0.5));
        });
        Assert.Equal(Kerf.Booleans.BooleanDiagnostics.ToleranceGrown, Assert.Single(made.Diagnostics).Code);
        Assert.DoesNotContain(Assurance(made.Value).Checks, c => c.Code == Loose);
    }

    // ---- What a result says ----

    [Fact]
    public void Every_result_says_of_each_check_what_became_of_it()
    {
        var box = new Box(10, 20, 30);
        Part[] results =
        [
            box, new Part(box.Shape), box.Subtract(new Cylinder(3, 40)).Value, Extrude(new Rectangle(4, 5), 6).Value,
            box.Moved(Placement.Translation(new Vector3D(1, 2, 3))), box.Scaled(2), Offset(box, 1).Value,
        ];
        foreach (var part in results)
            Assert.Equal(GeneralChecks.Unmade.Select(c => c.Code).Order(),
                         Assurance(part).Checks.Select(c => c.Code).Where(GeneralChecks.IsGeneral).Concat(Assurance(part).NotChecked.Select(c => c.Code)).Order());
    }

    [Fact]
    public void A_shape_no_operation_made_says_nothing_has_checked_it()
    {
        var part = new Part(Box());
        Assert.Empty(Assurance(part).Checks);
        Assert.All(Assurance(part).NotChecked, c => Assert.Equal(NotCheckedKind.NotRun, c.Kind));
        // Moving it doesn't check it either
        var moved = Failures.Step(() => { Assured.Keeps(); return part.Rewrapped(part.Shape.Moved(Placement.Translation(new Vector3D(1, 0, 0))), rigid: true); });
        Assert.Empty(Assurance(moved).Checks);
        Assert.All(Assurance(moved).NotChecked, c => Assert.Equal(NotCheckedKind.NotRun, c.Kind));
    }

    [Fact]
    public void A_move_keeps_what_is_known_of_its_part()
    {
        var part = new Box(10, 20, 30).Subtract(new Cylinder(3, 40)).Value;
        var moved = part.Moved(Placement.Translation(new Vector3D(1, 2, 3)));
        Assert.Equal(Assurance(part).Checks, Assurance(moved).Checks);
        Assert.Equal(Assurance(part).NotChecked, Assurance(moved).NotChecked);
        Assert.Equal(Assurance(part).Checks, Assurance(part.Scaled(2)).Checks);
        Assert.Equal(Assurance(part).NotChecked, part.Verify().Value.NotChecked);
    }

    [Fact]
    public void Only_what_the_outermost_operation_gives_is_checked()
    {
        // A wrong shape on the way to a right one isn't the operation's result
        var made = Failures.Try(() =>
        {
            var onTheWay = Failures.Try(() => new Part(WrongShapes.WithOpenOutline(Box())));
            Assert.True(onTheWay.IsSuccess);
            Assert.DoesNotContain(Assurance(onTheWay.Value).Checks, c => c.Code == Outline);
            return new Part(Box());
        });
        Assert.True(made.IsSuccess);
        Assert.Empty(made.Diagnostics);
        // And one it made on the way is no excuse for its result: it isn't taken for an input
        var loose = Failures.Try(() => { var onTheWay = new Part(WrongShapes.Loosened(Box(), 0.5)); return new Part(onTheWay.Shape.Reversed()); });
        Assert.Contains(loose.Diagnostics, d => d.Code == DiagnosticCode.ToleranceGrown);
    }

    // ---- The kernel's own ----

    [Fact]
    public void The_kernels_callers_get_the_same_checks()
    {
        Shape box = Box(), wrong = WrongShapes.WithOpenOutline(box);
        Assert.All(ResultChecks.CheckResult(box, []), c => Assert.Null(c.Diagnostic));
        Assert.True(ResultChecks.CheckResult(wrong, [box]).Single(c => c.Code == DiagnosticCode.InvalidResult).Diagnostic!.IsError);
        Assert.False(ResultChecks.CheckResult(wrong, [wrong]).Single(c => c.Code == DiagnosticCode.InvalidResult).Diagnostic!.IsError);
        Assert.Equal(CheckOutcome.Failed, ResultChecks.CheckResult(WrongShapes.Loosened(box, 0.5), [box]).Single(c => c.Code == DiagnosticCode.ToleranceGrown).Outcome);
        Assert.Empty(ResultChecks.CheckResult(box.Edges()[0], []));
    }
}
