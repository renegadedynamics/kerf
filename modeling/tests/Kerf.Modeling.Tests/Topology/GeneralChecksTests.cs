// The general checks of what an operation gives (kernel decisions 88201 to 88204): each fault made by hand, as a step of the
// layer would give it, and what a result says of the checks it passed and those not made.
using Kerf.Construction;
using Kerf.Healing;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Topology;

public class GeneralChecksTests
{
    private const string Outline = "kerf.outline-open", Loose = "kerf.tolerance-grown";

    private static Shape Box() => new Box(10, 20, 30).Shape;

    private static ShapeAssurance Assurance(ModelShape made) => made.Assurance;

    // ---- An outline that doesn't close ----

    [Fact]
    public void A_result_with_an_open_outline_is_refused_with_the_shape_attached()
    {
        Shape wrong = WrongShapes.WithOpenOutline(Box());
        var made = Failures.Try(() => new Part(wrong));
        Assert.True(made.IsFailure);
        Assert.Equal(DiagnosticCode.OutlineOpen, made.Error!.Code);
        Assert.Contains("doesn't close, at (", made.Error!.Message, StringComparison.Ordinal);
        Assert.Equal(ShapeKind.Face, Assert.Single(made.Error!.Shapes).Type);
        Assert.True(made.TryGetInvalid(out var carried));
        Assert.True(carried.Shape.Solids().Count == 1);

        // The shorthands throw the same
        var thrown = Assert.Throws<ModelingException>(() => Failures.Step(() => new Part(wrong)));
        Assert.Equal(DiagnosticCode.OutlineOpen, thrown.Diagnostics.Single(d => d.IsError).Code);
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
        Assert.Equal(Cross, made.Error!.Code.Value);
        Assert.Contains("pass through each other near (", made.Error!.Message, StringComparison.Ordinal);
        Assert.Equal(2, made.Error!.Shapes.Length);
        Assert.True(made.TryGetInvalid(out _));

        // As it was given, it is no operation's fault
        Assert.False(ResultChecks.CheckResult(wrong, [wrong]).Single(c => c.Code.Value == Cross).Diagnostic!.IsError);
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

    // Part of a round bar with a point, its tip on the Y axis: the sector of a circle from one angle to another
    private static (Part Body, double Area) Sector(double from, double to, double radius)
    {
        (double sin, double cos) = Math.SinCos((to - from) / 2 * Math.PI / 180);
        var tip = new Polyline(new Point3D(radius * cos, radius * sin, 0), new Point3D(0, 0, 0), new Point3D(radius * cos, -radius * sin, 0));
        var arc = new ThreePointArc(new Point3D(radius * cos, -radius * sin, 0), new Point3D(radius, 0, 0), new Point3D(radius * cos, radius * sin, 0));
        Part body = Extrude(FaceExtensions.MakeFromWires(ShapeFactory.FromEdgesInAnyOrder([.. tip.Shape.Edges(), .. arc.Shape.Edges()]).Value, null, null), 8, new ModelExtrudeOptions { BothDirections = true }).Value;
        // Z to -Y keeps X, and Y goes up
        return (body.Rotated(Axis3D.XAxis, Angle.FromDegrees(90)).Rotated(Axis3D.YAxis, Angle.FromDegrees(-(from + to) / 2)), radius * radius * (to - from) / 2 * Math.PI / 180);
    }

    private static (Part Body, double Area) Lying(double radius, bool above) =>
        (new Cylinder(radius, 16).Rotated(Axis3D.XAxis, Angle.FromDegrees(90)).Moved(Placement.Translation(new Vector3D(0, 0, above ? radius : -radius))), Math.PI * radius * radius);

    // Any number of bosses and voids whose tips, or sides, come to one line of a block's top: the volume is the sum, and nothing goes through
    [Fact]
    public void Bodies_that_meet_along_one_line_of_a_face_inside_and_out_are_right()
    {
        double[][] above = [[], [70, 110], [20, 60], [15, 40, 80, 120], [10, 30, 50, 70, 100, 165], [2, 30, 150, 178]];
        var wrong = new List<string>();
        int edges = 0;
        foreach (int up in Enumerable.Range(0, above.Length + 1))
            foreach (int down in Enumerable.Range(0, above.Length + 1))
                foreach (double along in new[] { 0.0, 3 })
                {
                    if (up == 0 && down == 0)
                        continue;
                    var bosses = Bodies(up, false);
                    var voids = Bodies(down, true);
                    // Some first one way and some the other, and the voids moved along the line
                    var made = Result<Part>.Success(new Box(30, 30, 20).Moved(Placement.Translation(new Vector3D(0, 0, -10))));
                    foreach (var step in along == 0 ? voids.Concat(bosses) : bosses.Concat(voids))
                        if (made.IsSuccess)
                            made = step.Void ? made.Value.Subtract(step.Body.Moved(Placement.Translation(new Vector3D(0, along, 0)))) : made.Value.Add(step.Body);
                    string name = $"{up} above, {down} below, {along} along";
                    if (made.IsFailure)
                    {
                        wrong.Add($"{name}: {made.Error!.Message}");
                        continue;
                    }
                    double volume = 18000 + 16 * (bosses.Sum(b => b.Area) - voids.Sum(b => b.Area));
                    if (Math.Abs(made.Value.Volume - volume) > 1e-3 || made.Value.Assurance.Checks.All(c => c.Code != Cross))
                        wrong.Add($"{name}: {made.Value.Volume} for {volume}; {string.Join("; ", made.Value.Warnings.Select(w => w.Message))}");
                    edges += made.Value.Shape.Faces().Sum(f => ((Shape)f).Edges().Count(e => e.Orientation is Orientation.Internal));
                }
        Assert.True(wrong.Count == 0, string.Join('\n', wrong));
        Assert.True(edges > 50, $"{edges}");

        List<(Part Body, double Area, bool Void)> Bodies(int which, bool below)
        {
            if (which == above.Length)
                return [(Lying(4, !below).Body, 16 * Math.PI, below)];
            var bodies = new List<(Part, double, bool)>();
            for (int i = 0; i < above[which].Length; i += 2)
            {
                var (body, area) = Sector(above[which][i] + (below ? 180 : 0), above[which][i + 1] + (below ? 180 : 0), 9);
                bodies.Add((body, area, below));
            }
            return bodies;
        }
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
        var said = Assert.Single(turned.Diagnostics, d => d.Code == DiagnosticCode.OutlineOpen);
        Assert.Equal(Severity.Warning, said.Severity);
        Assert.DoesNotContain(turned.Value.Assurance.Checks, c => c.Code == Outline);

        // Once said, it isn't said again by each operation after
        var again = Failures.Try(() => new Part(turned.Value.Shape.Reversed()));
        Assert.True(again.IsSuccess);
        Assert.DoesNotContain(again.Diagnostics, d => d.Code == DiagnosticCode.OutlineOpen);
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
            Assert.Contains(read.Diagnostics, d => d.Code == DiagnosticCode.OutlineOpen && d.Severity == Severity.Warning);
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
        using var asked = GeneralChecks.WithoutSkips();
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

    // ---- Faces that cross ----

    private const string Cross = "kerf.faces-cross", Untold = "kerf.crossing-undecided";

    // A folded strip, its outline drawn through the points given: each face right by itself
    private static Shape Strip(double height, params (double X, double Y)[] points) =>
        TopoUtil.Extrude(new Polyline([.. points.Select(p => new Point3D(p.X, p.Y, 0))]).Shape, new Vector3D(0, 0, height));

    private static Shape Crossed() => Strip(10, (0, 0), (20, 0), (20, 10), (10, 10), (10, -10));

    [Fact]
    public void A_solid_whose_faces_pass_through_each_other_is_refused()
    {
        Shape wrong = WrongShapes.WithFloorThrough();
        Assert.True(wrong.Validate().IsValid);
        var made = Failures.Try(() => new Part(wrong));
        Assert.True(made.IsFailure);
        Assert.Equal(Cross, made.Error!.Code.Value);
        Assert.Contains("pass through each other near (", made.Error!.Message, StringComparison.Ordinal);
        Assert.Equal(2, made.Error!.Shapes.Length);
        Assert.True(made.TryGetInvalid(out _));
        // Not where what it was made from had it already, here in faces since moved
        var theirs = ResultChecks.CheckResult(wrong.Moved(Placement.Translation(new Vector3D(1, 2, 3))), [wrong]).Single(c => c.Code.Value == Cross);
        Assert.Equal((CheckOutcome.Failed, Severity.Warning), (theirs.Outcome, theirs.Diagnostic!.Severity));
        Assert.Contains("was so already", theirs.Diagnostic!.Message, StringComparison.Ordinal);
    }

    [Fact]
    public void A_sheet_that_passes_through_itself_is_warned_of()
    {
        Shape wrong = Crossed();
        Assert.True(wrong.Validate().IsValid);
        var made = Failures.Try(() => new Part(wrong));
        Assert.True(made.IsSuccess);
        var said = Assert.Single(made.Diagnostics);
        Assert.Equal((Cross, Severity.Warning), (said.Code.Value, said.Severity));
        Assert.Equal(2, said.Shapes.Length);
        Assert.All(said.Shapes, f => Assert.Contains(wrong.Faces(), g => g.IsSame(f)));
        Assert.DoesNotContain(Assurance(made.Value).Checks, c => c.Code == Cross);
        Assert.DoesNotContain(Assurance(made.Value).NotChecked, c => c.Code == Cross);
    }

    [Fact]
    public void Faces_that_cross_far_from_the_origin_are_said_where_they_are()
    {
        var made = Failures.Try(() => new Part(Crossed().Moved(Placement.Translation(new Vector3D(1e6, 0, 0)))));
        var said = Assert.Single(made.Diagnostics, d => d.Code.Value == Cross);
        Assert.Matches(@"near \((1\.0000|1E\+06|9\.9999)", said.Message);
    }

    [Fact]
    public void Faces_that_only_come_near_each_other_arent()
    {
        // The last face stops short of the first, and then runs on beside it
        foreach (var right in new[] { Strip(10, (0, 0), (20, 0), (20, 10), (10, 10), (10, 0.01)), Strip(10, (0, 0), (20, 0), (20, 0.01), (1, 0.01)) })
        {
            var made = Failures.Try(() => new Part(right));
            Assert.Empty(made.Diagnostics);
            Assert.Contains(Assurance(made.Value).Checks, c => c.Code == Cross);
        }
        // Round walls a hair apart, whose meshes cross
        var pipe = Failures.Try(() => new Part(new Cylinder(20, 40).Subtract(new Cylinder(19.98, 40)).Value.Shape));
        Assert.Empty(pipe.Diagnostics);
        Assert.Contains(Assurance(pipe.Value).Checks, c => c.Code == Cross);
    }

    [Fact]
    public void A_crossing_what_it_was_given_already_had_isnt_said_again()
    {
        var wrong = Failures.Try(() => new Part(Crossed())).Value;
        var again = Failures.Try(() => new Part(wrong.Shape.Moved(Placement.Translation(new Vector3D(1, 2, 3)))));
        Assert.True(again.IsSuccess);
        Assert.Empty(again.Diagnostics);
        Assert.Single(again.Value.Warnings, d => d.Code.Value == Cross);
    }

    // A block with round voids that come out of its top, each at a place
    private static Shape WithVoidsOut(params double[] places) =>
        ShapeFactory.FromShells([new Box(100, 20, 20).Shape.Shells().Single(),
            .. places.Select(x => (Shell)((Shape)new Sphere(4, placement: Placement.Translation(new Vector3D(x, 0, 7)) * Placement.Rotation(Angle.FromDegrees(80), Angle.FromDegrees(30), default)).Shape.Shells().Single()).Reversed())],
            checkResult: false).Value;

    [Fact]
    public void A_crossing_an_operation_made_isnt_excused_by_another_it_was_given()
    {
        Shape one = WithVoidsOut(-30), both = WithVoidsOut(-30, 30);
        GeneralCheck Crossing(Shape result, params Shape[] inputs) => ResultChecks.CheckResult(result, inputs).Single(c => c.Code.Value == Cross);
        foreach (Shape result in new[] { both, WithVoidsOut(30, -30) })
        {
            var found = Crossing(result, one).Diagnostic!;
            Assert.True(found.IsError);
            Assert.DoesNotContain("already", found.Message, StringComparison.Ordinal);
            Assert.Matches(@"near \((2[6-9]|3[0-4])", found.Message);
        }
        // Each given, as they are, moved, mirrored, stretched and cut
        Part given = new(both);
        var known = Failures.Try(() => new Part(both.Reversed().Reversed()));
        Assert.True(known.IsFailure);
        foreach (Shape result in new[]
                 {
                     WithVoidsOut(-30, 30), both.Moved(Placement.Translation(new Vector3D(5, 6, 7)) * Placement.Rotation(Angle.FromDegrees(10), Angle.FromDegrees(20), Angle.FromDegrees(30))),
                     given.Mirrored(Frame3D.YZ).Shape, given.Mirrored(new Frame3D(new Point3D(3, 4, 5), new Direction3D(1, 2, 3))).Shape,
                 })
            Assert.Contains("was so already", Crossing(result, both).Diagnostic!.Message, StringComparison.Ordinal);
        foreach (var made in new[] { given.Intersect(new Box(60, 40, 40).Moved(Placement.Translation(new Vector3D(30, 0, 0)))), Failures.Try(() => (Part)Scale(given, new Vector3D(1, 2, 3))) })
        {
            Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : "");
            Assert.Equal(Severity.Warning, Assert.Single(made.Diagnostics, d => d.Code.Value == Cross).Severity);
        }
    }

    // However shallow the crossing a large part was given with, and whatever is done to it, no operation on it is refused for it
    [Theory]
    [InlineData(0.002)]
    [InlineData(0.02)]
    [InlineData(0.3)]
    public void A_shallow_crossing_of_a_large_part_is_never_laid_to_what_is_done_to_it(double past)
    {
        Shape block = new Box(1000, 1000, 200).Shape;
        Shape ball = new Sphere(20, placement: Placement.Translation(new Vector3D(0, 0, 80 + past)) * Placement.Rotation(Angle.FromDegrees(80), Angle.FromDegrees(30), default)).Shape;
        var big = new Part(ShapeFactory.FromShells([block.Shells().Single(), (Shell)((Shape)ball.Shells().Single()).Reversed()], checkResult: false).Value);
        var refused = new List<string>();
        int warned = 0;
        void Try(string what, Func<Result<Part>> make)
        {
            // An operation may refuse it for another reason (a Boolean that can't trace so shallow a crossing)
            var made = make();
            if (made.Diagnostics.Any(d => d.Code.Value == Cross && d.IsError))
                refused.Add($"{what}: {made.Error!.Message}");
            else if (made.IsSuccess && made.Diagnostics.Any(d => d.Code.Value == Cross))
                warned++;
        }
        foreach (double size in new[] { 3.0, 6, 14, 45, 150 })
            foreach (double aside in new[] { 0, 0.3 * size })
            {
                var near = new Box(size, size, size).Moved(Placement.Translation(new Vector3D(aside, 0.1 * aside, 100)));
                Try($"cut to {size} at {aside}", () => big.Intersect(near));
                Try($"turned and cut to {size} at {aside}", () => big.Moved(Placement.Translation(new Vector3D(7, 0, 0)) * Placement.Rotation(Angle.FromDegrees(0), Angle.FromDegrees(0), Angle.FromDegrees(35))).Intersect(near.Moved(Placement.Translation(new Vector3D(7, 0, 0)))));
                Try($"mirrored and cut to {size} at {aside}", () => big.Mirrored(Frame3D.YZ).Intersect(near));
            }
        Try("holed", () => big.Subtract(new Cylinder(5, 500).Moved(Placement.Translation(new Vector3D(100, 0, 0)))));
        Try("stretched", () => Failures.Try(() => (Part)Scale(big, new Vector3D(1, 1, 0.5))));
        Assert.True(refused.Count == 0, string.Join('\n', refused));
        Assert.True(warned > 0, $"{warned}");
    }

    [Fact]
    public void A_crossing_that_couldnt_be_told_isnt_said_by_each_operation_after()
    {
        var first = Failures.Try(() => new Part(Fan())).Value;
        Assert.Single(first.Warnings, d => d.Code.Value == Untold);
        var again = Failures.Try(() => new Part(first.Shape.Moved(Placement.Translation(new Vector3D(1, 2, 3)))));
        Assert.Empty(again.Diagnostics);
        Assert.Contains(Assurance(again.Value).NotChecked, c => c.Code == Cross && c.Kind == NotCheckedKind.Undecided);
    }

    [Fact]
    public void What_a_passed_check_didnt_ask_is_said()
    {
        AssuranceCheck Of(Part part) => Assurance(part).Checks.Single(c => c.Code == Cross);
        // Round walls about one axis are told apart, and nothing else is in reach
        Assert.Equal((CheckBasis.Proved, ""), (Of(new Cylinder(5, 10).Subtract(new Cylinder(3, 10)).Value).Basis, Of(new Cylinder(5, 10).Subtract(new Cylinder(3, 10)).Value).Note));
        // A slanted hole's wall shares corners with a face no plane tells it from
        var holed = new Cylinder(5, 10).Subtract(new Cylinder(1, 30).Rotated(Axis3D.XAxis, Angle.FromDegrees(90))).Value;
        Assert.Equal((CheckBasis.Sampled, "faces that share a corner weren't asked of each other"), (Of(holed).Basis, Of(holed).Note));
        var two = new Box(1, 1, 1).Add(new Box(1, 1, 1).Moved(Placement.Translation(new Vector3D(5, 0, 0)))).Value;
        Assert.Equal("its bodies weren't asked of each other", Of(two).Note);
    }

    // Narrow strips along a line, each turned about it from the one before and joined to it: every one's plane goes through all the
    // others, their boxes meet, and they pass so close that it takes many pieces to tell them apart
    private static Shape Fan()
    {
        const int Strips = 380;
        var place = Placement.Rotation(Angle.FromDegrees(10), Angle.FromDegrees(40), Angle.FromDegrees(50)).Transform;
        var points = new List<Point3D>();
        var faces = new List<int[]>();
        for (int i = 0; i < Strips; i++)
        {
            (double y, double z) = (5 * Math.Cos(i * 0.02), 5 * Math.Sin(i * 0.02));
            points.AddRange([place * new Point3D(1e-4 * i, -y, -z), place * new Point3D(1e-4 * i + 5e-5, -y, -z), place * new Point3D(1e-4 * i + 5e-5, y, z), place * new Point3D(1e-4 * i, y, z)]);
            int at = 4 * i;
            faces.Add([at, at + 1, at + 2, at + 3]);
            if (i < Strips - 1)
                faces.AddRange([[at + 1, at + 4, at + 7], [at + 1, at + 7, at + 2]]);
        }
        return ShapeFactory.FromPolygons(points, faces.Select(f => (new Plane3D(points[f[0]], new Direction3D((points[f[1]] - points[f[0]]).Cross(points[f[2]] - points[f[0]]))), f))).Value;
    }

    [Fact]
    public void Too_much_to_look_at_is_undecided_and_says_so()
    {
        Shape shell = Fan();
        var check = ResultChecks.CheckResult(shell, []).Single(c => c.Code.Value == Cross);
        Assert.Equal(CheckOutcome.Undecided, check.Outcome);
        Assert.Equal((Untold, false), (check.Diagnostic!.Code.Value, check.Diagnostic.IsError));
        Assert.Contains("too many", check.Reason, StringComparison.Ordinal);
    }

    // ---- What an attack on the checks found, by its classes ----

    private static Placement At(double x, double y, double z) => Placement.Translation(new Vector3D(x, y, z));

    private static GeneralCheck CrossingOf(Shape result, params Shape[] inputs) => ResultChecks.CheckResult(result, inputs).Single(c => c.Code.Value == Cross);

    // A solid with others' skins as its voids, wherever they lie
    private static Shape Voided(Part host, params Part[] voids) =>
        ShapeFactory.FromShells([host.Shape.Shells().Single(), .. voids.Select(static v => (Shell)((Shape)v.Shape.Shells().Single()).Reversed())], checkResult: false).Value;

    // A block whose top comes down to a point at a height, through its bottom under none
    private static Shape Spiked(double side, double height, double tip)
    {
        Point3D[] p = [new(0, 0, 0), new(side, 0, 0), new(side, side, 0), new(0, side, 0), new(0, 0, height), new(side, 0, height), new(side, side, height), new(0, side, height), new(side / 2, side / 2, tip)];
        int[][] faces = [[0, 3, 2, 1], [0, 1, 5, 4], [1, 2, 6, 5], [2, 3, 7, 6], [3, 0, 4, 7], [4, 5, 8], [5, 6, 8], [6, 7, 8], [7, 4, 8]];
        Shape shell = ShapeFactory.FromPolygons(p, faces.Select(f => (new Plane3D(p[f[0]], new Direction3D((p[f[1]] - p[f[0]]).Cross(p[f[2]] - p[f[0]]))), f))).Value;
        return ShapeFactory.FromShells([(Shell)shell], checkResult: false).Value;
    }

    [Fact]
    public void A_small_void_through_a_large_flat_face_is_found_wherever_it_is()
    {
        // What was missed: from the middles of the face's two triangles the nearest common point was past the void
        var random = new Random(88205);
        var missed = new List<string>();
        for (int n = 0; n < 400; n++)
        {
            double size = Math.Pow(10, -0.3 + 1.6 * random.NextDouble()), x = (random.NextDouble() - 0.5) * (90 - size), y = (random.NextDouble() - 0.5) * (90 - size);
            double deep = size * (random.NextDouble() - 0.5) * 0.9;
            Part small = random.Next(2) == 0 ? new Box(size, size, size) : new Cylinder(size / 2, size);
            var turned = Placement.Rotation(Angle.FromDegrees(random.Next(4) * 25), default, Angle.FromDegrees(random.Next(90)));
            if (CrossingOf(Voided(new Box(100, 100, 50), small.Moved(At(x, y, 25 + deep) * turned))).Outcome != CheckOutcome.Failed)
                missed.Add($"{n}: {size:G4} at {x:G4}, {y:G4}, {deep:G4}");
        }
        Assert.True(missed.Count == 0, string.Join('\n', missed));
        foreach (double side in new[] { 1.0, 20, 300 })
            foreach (double tip in new[] { 0.02, 0.1, 0.3 })
            {
                Assert.Equal(CheckOutcome.Failed, CrossingOf(Spiked(side, side / 2, -tip * side)).Outcome);
                Assert.Equal(CheckOutcome.Passed, CrossingOf(Spiked(side, side / 2, tip * side)).Outcome);
            }
    }

    [Fact]
    public void Faces_of_two_things_it_was_given_are_asked_of_each_other_and_of_one_are_said_not_to_be()
    {
        Part block = new Box(100, 100, 50), ball = new Sphere(5).Moved(At(20, 10, 24));
        Shape through = Voided(block, ball);
        Assert.Equal((CheckOutcome.Failed, true), (CrossingOf(through, block.Shape, ball.Shape).Outcome, CrossingOf(through, block.Shape, ball.Shape).Diagnostic!.IsError));
        // Its own, as it was: not asked again, so not proved
        Shape bad = Spiked(20, 10, -3);
        var again = CrossingOf(bad, bad);
        Assert.Equal(CheckOutcome.Passed, again.Outcome);
        Assert.NotEqual(FigureBasis.Proved, again.Basis);
        Assert.Contains("faces it was given weren't asked of each other again", again.Reason, StringComparison.Ordinal);
    }

    [Fact]
    public void A_crossing_in_a_file_is_said()
    {
        string path = Path.Combine(Path.GetTempPath(), $"kerf-chk-{Guid.NewGuid():N}.brep");
        File.WriteAllText(path, WrongShapes.Text(WrongShapes.WithUndividedCrossing()));
        try
        {
            var read = Importers.ImportBrep(path);
            Assert.True(read.IsSuccess);
            Assert.Equal(Severity.Warning, Assert.Single(read.Diagnostics, d => d.Code.Value == Cross).Severity);
        }
        finally
        {
            File.Delete(path);
        }
    }

    [Fact]
    public void A_fault_of_one_of_many_is_never_laid_to_what_is_done_to_them_all()
    {
        Part bad = new(Voided(new Box(100, 100, 50), new Box(10, 10, 10).Moved(At(30, -31, 25))));
        Part[] list = [bad, .. Enumerable.Range(0, 70).Select(i => (Part)new Box(5, 5, 5).Moved(At(200 + 10 * i, 0, 0)))];
        var refused = new List<string>();
        void Try(string what, Func<object> make)
        {
            // Not inside another step, whose inputs would be what is judged
            try
            {
                make();
            }
            catch (ModelingException e) when (e.Diagnostics.Any(static d => d.Code.Value == Cross))
            {
                refused.Add($"{what}: {e.Message}");
            }
        }
        foreach (var some in new[] { list[..2], list })
        {
            Try("scaled", () => Scale(some, 2));
            Try("stretched", () => Scale(some, new Vector3D(1, 2, 1)));
            Try("mirrored", () => Mirror(some, Frame3D.YZ));
        }
        // Bodies with next to no corners, which no map can be fitted to once stretched
        (string Name, Shape Shape)[] round =
        [
            ("ball in ball", Voided(new Sphere(40), new Sphere(8).Moved(At(0, 0, 38)))), ("ball in ring", Voided(new Torus(60, 25), new Sphere(8).Moved(At(60, 0, 23)))),
            ("ring in bar", Voided(new Cylinder(25, 100), new Torus(9, 3).Moved(At(23, 0, 17)))), ("ring in ball", Voided(new Sphere(40), new Torus(9, 3).Moved(At(0, 0, 38)))),
        ];
        foreach (var (name, shape) in round)
        {
            Assert.Equal(CheckOutcome.Failed, CrossingOf(shape).Outcome);
            foreach (var by in new[] { new Vector3D(1, 1, 1.5), new Vector3D(2, 3, 0.5) })
                Try($"{name} stretched", () => Scale(new Part(shape), by));
            Try($"{name} mirrored", () => Mirror(new Part(shape), new Frame3D(new Point3D(3, 4, 5), new Direction3D(1, 2, 3))));
        }
        Assert.True(refused.Count == 0, string.Join('\n', refused));
    }

    [Fact]
    public void Two_bodies_that_lie_over_each_other_and_share_an_edge_are_each_asked_by_itself()
    {
        // The second is the first less a corner, so both have the very edge the rod touches along
        Part first = new Box(40, 40, 10).Add(new Cylinder(3, 10).Rotated(Axis3D.XAxis, Angle.FromDegrees(90)).Moved(At(0, 0, 8))).Value;
        Part second = first.Subtract(new Box(4, 4, 30).Moved(At(18, 18, 0))).Value;
        var made = Split(new[] { first, second }, Frame3D.YZ, Keep.Both);
        Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : "");
        Assert.NotEqual(CheckOutcome.Failed, CrossingOf(Compound.Create([first.Shape, second.Shape])).Outcome);
    }

    // A face may be no wider than its edges are loose, and then no point is far inside it
    [Theory]
    [InlineData(1e-7, CheckOutcome.Failed)]
    [InlineData(0.004, CheckOutcome.Failed)]
    [InlineData(0.012, CheckOutcome.Undecided)]
    [InlineData(0.024, CheckOutcome.Undecided)]
    public void A_crossing_of_a_face_narrower_than_can_be_sure_is_undecided_not_passed(double loose, CheckOutcome expected)
    {
        Shape wrong = Voided(new Box(100, 100, 20), new Box(0.2, 0.2, 10).Moved(At(10, 7, -10)));
        if (loose > 1e-7)
            wrong = wrong.RaiseTolerances(wrong.Edges().Select(e => ((Shape)e, loose)).Concat(wrong.AllVertices().Select(v => ((Shape)v, loose)))).Value.Shape;
        Assert.Equal(expected, CrossingOf(wrong).Outcome);
    }

    private static Shape Shell(params Point3D[][] outlines)
    {
        Point3D[] points = [.. outlines.SelectMany(static o => o).Distinct()];
        return ShapeFactory.FromPolygons(points, outlines.Select(o => (new Plane3D(o[0], new Direction3D((o[1] - o[0]).Cross(o[2] - o[0]))), o.Select(p => Array.IndexOf(points, p)).ToArray()))).Value;
    }

    [Theory]
    [InlineData(20)]
    [InlineData(80)]
    public void Faces_of_two_given_bodies_are_asked_though_another_is_of_both(int strips)
    {
        // A lid of both, a floor of strips of the one and a wall through them of the other
        Point3D[][] floor = [.. Enumerable.Range(0, strips).Select(i => new Point3D[] { new(2 * i, 0, 0), new(2 * i + 2, 0, 0), new(2 * i + 2, 100, 0), new(2 * i, 100, 0) })];
        Point3D[] lid = [new(0, 0, 0), new(2, 0, 0), new(2, 0, 50), new(0, 0, 50)], wall = [new(0, 0, 50), new(2, 0, 50), new(4.3, 70, -20)];
        Shape all = Shell([lid, .. floor, wall]);
        Face Of(Point3D[] outline) => all.Faces().Single(f => ((Shape)f).AllVertices().Count() == outline.Length && outline.All(p => ((Shape)f).AllVertices().Any(v => v.Point.DistanceTo(p) < 1e-6)));
        Shape one = Held([Of(lid), .. floor.Select(Of)]), two = Held(Of(lid), Of(wall));
        Assert.Equal(CheckOutcome.Failed, CrossingOf(all).Outcome);
        Assert.Equal(CheckOutcome.Failed, CrossingOf(all, one, two).Outcome);

        // A shell of those very faces
        static Shape Held(params Face[] faces)
        {
            var builder = new Kerf.Engine.Topology.Brep.BrepBuilder();
            var shell = new Shell();
            builder.MakeShell(ref shell);
            Shape held = shell;
            foreach (Face face in faces)
                builder.Add(held, face);
            return held;
        }
    }

    [Fact]
    public void A_free_form_face_it_was_given_isnt_said_to_be_proved_either()
    {
        Shape wavy = ShapeFactory.FromCurve(new BSplineCurve3D([new(0, 0, 0), new(30, 10, 0), new(10, 30, 0), new(-10, 10, 0), new(20, 0, 0)], [0, 1, 2], [4, 1, 4], 3)).Value;
        Shape wall = TopoUtil.Extrude(wavy, new Vector3D(0, 0, 10));
        foreach (var check in new[] { CrossingOf(wall), CrossingOf(wall, wall) })
        {
            Assert.NotEqual(FigureBasis.Proved, check.Basis);
            Assert.Contains("crosses itself", check.Reason, StringComparison.Ordinal);
        }
    }

    [Fact]
    public void Sheets_that_cross_are_the_operations_fault_where_it_made_a_solid_of_them()
    {
        Shape solid = Spiked(20, 10, -3);
        Assert.True(CrossingOf(solid, [.. solid.Faces().Select(static f => (Shape)f)]).Diagnostic!.IsError);
        // However it is held
        foreach (var held in new[] { Orientation.Forward, Orientation.Reversed, Orientation.Internal, Orientation.External })
            Assert.Equal(CheckOutcome.Failed, CrossingOf(Compound.Create([solid.Oriented(held)])).Outcome);
    }

    [Theory]
    [InlineData(1e-6)]
    [InlineData(1e-4)]
    public void A_crossing_isnt_excused_by_a_loose_edge_near_it_of_a_right_input(double past)
    {
        // Each face a little past the next, sewn: valid, with its edges as loose
        (double x, double y, double z) = (50, 50, 10);
        double d = past;
        Face Wall(params Point3D[] p) => (Face)((Shape)ShapeFactory.FromPolygons(p, [(new Plane3D(p[0], new Direction3D((p[1] - p[0]).Cross(p[2] - p[0]))), [0, 1, 2, 3])]).Value).Faces().Single();
        Shape[] walls =
        [
            Wall(new(-x, -y, d - z), new(-x, y, d - z), new(x, y, d - z), new(x, -y, d - z)), Wall(new(-x, -y, z - d), new(x, -y, z - d), new(x, y, z - d), new(-x, y, z - d)),
            Wall(new(-x, d - y, -z), new(x, d - y, -z), new(x, d - y, z), new(-x, d - y, z)), Wall(new(-x, y - d, -z), new(-x, y - d, z), new(x, y - d, z), new(x, y - d, -z)),
            Wall(new(d - x, -y, -z), new(d - x, -y, z), new(d - x, y, z), new(d - x, y, -z)), Wall(new(x - d, -y, -z), new(x - d, y, -z), new(x - d, y, z), new(x - d, -y, z)),
        ];
        Shape sewn = HealingOperations.Sew(walls, new SewOptions { Tolerance = 10 * past }).Value.Shape;
        Shape box = ShapeFactory.FromShells([((Shape)sewn).Shells().Single()], checkResult: false).Value;
        Assert.Equal(CheckOutcome.Passed, CrossingOf(box, box).Outcome);
        foreach (double at in new[] { 30.0, 40, 44 })
        {
            Shape wrong = ShapeFactory.FromShells([box.Shells().Single(), (Shell)((Shape)new Box(6, 6, 20).Moved(At(at, at, -5)).Shape.Shells().Single()).Reversed()], checkResult: false).Value;
            Assert.True(CrossingOf(wrong, box).Diagnostic!.IsError, $"{at}");
        }
    }

    [Fact]
    public void One_parts_crossing_doesnt_excuse_the_same_made_in_another_at_its_place()
    {
        Part tool = new Cylinder(3, 10).Moved(At(-30, 0, -45)), same = new Cylinder(3, 10).Moved(At(-30, 0, -45));
        Part block = new Box(100, 100, 90), drum = new Cylinder(60, 90);
        Shape bad = Voided(block, tool), good = Voided(drum, new Sphere(4).Moved(At(10, 10, 0))), made = Voided(drum, new Sphere(4).Moved(At(10, 10, 0)), same);
        Assert.True(CrossingOf(made, good).Diagnostic!.IsError);
        Assert.True(CrossingOf(made, bad, good).Diagnostic!.IsError);
        Assert.True(CrossingOf(Compound.Create([bad.Moved(At(300, 0, 0)), made]), bad, good).Diagnostic!.IsError);
        // Its own, whichever came first
        Assert.False(CrossingOf(new Part(bad).Mirrored(Frame3D.YZ).Shape, good, bad).Diagnostic!.IsError);
        // Nor when a part joined on gives the face its surface
        Shape beside = new Box(100, 100, 90).Moved(At(100, 0, 0)).Shape;
        Assert.NotEqual(true, CrossingOf((new Part(bad) + new Part(beside)).Shape, beside, bad).Diagnostic?.IsError);
        Assert.NotEqual(true, CrossingOf((new Part(beside) + new Part(bad)).Shape, bad, beside).Diagnostic?.IsError);
    }

    [Fact]
    public void A_crossing_given_isnt_laid_to_what_rounds_or_moves_the_faces_at_it()
    {
        // A room out through the top: each of its upright edges, rounded, goes through the top beside where it did
        Part bad = new(Voided(new Box(100, 100, 50), new Box(10, 10, 10).Moved(At(30, -31, 25))));
        var upright = bad.Edges().Where(e => Math.Abs(e.Length - 10) < 1e-6 && Math.Abs(e.PositionAt(0.5).Z - 25) < 1e-6).ToList();
        Assert.Equal(4, upright.Count);
        var walls = bad.Faces().Where(f => Math.Abs(f.Area - 100) < 1e-6 && Math.Abs(f.Center().Z - 25) < 1e-6).ToList();
        Assert.Equal(4, walls.Count);
        int made = 0;
        void Asked(string what, Result<Part> result)
        {
            Assert.False(result.Error?.Code.Value == Cross, $"{what}: {result.Error?.Message}");
            made += result.IsSuccess ? 1 : 0;
        }
        foreach (double r in new[] { 0.01, 0.2, 1, 3 })
        {
            Asked($"one rounded to {r}", Fillet(bad, upright.Take(1), r));
            Asked($"all rounded to {r}", Fillet(bad, upright, r));
            Asked($"one wall moved by {r}", OffsetFaces(bad, walls.Take(1), r));
            Asked($"all walls moved by {r}", OffsetFaces(bad, walls, r));
            Asked($"all walls moved by {-r}", OffsetFaces(bad, walls, -r));
        }
        // But one more room out through the top beside it, nearer than a tenth of the size, is the operation's own
        Part block = new Box(100, 100, 50), first = new Box(10, 10, 10).Moved(At(30, -31, 25)), second = new Box(6, 6, 6).Moved(At(30, -21, 25));
        Assert.True(CrossingOf(Voided(block, first, second), Voided(block, first)).Diagnostic!.IsError);
        // Two slanted posts through each other, held as given; each wall moved out, their crossing runs past where it ended
        Part posts = new(Voided(new Box(100, 100, 100), Leaning(-10, 1, 0.7), Leaning(10, -1, -0.7)));
        Assert.Equal(CheckOutcome.Failed, CrossingOf(posts).Outcome);
        var sides = posts.Faces().Where(f => Math.Abs(f.Center().Z) < 1e-6 && Math.Abs(f.Center().X) < 15 && Math.Abs(f.Center().Y) < 15).ToList();
        Assert.Equal(8, sides.Count);
        foreach (double r in new[] { 0.5, 2, -0.5 })
        {
            Asked($"every side moved by {r}", OffsetFaces(posts, sides, r));
            for (int n = 0; n < sides.Count; n++)
                Asked($"side {n} moved by {r}", OffsetFaces(posts, [sides[n]], r));
        }

        static Part Leaning(double x, double y, double lean) =>
            new(TopoUtil.Extrude(new Rectangle(8, 8).Moved(At(x, y, -15)).Shape.Faces().Single(), new Vector3D(30 * lean, 0, 30)));
        Assert.True(made > 0);
    }

    [Fact]
    public void The_walls_of_a_bored_turned_part_and_a_gear_are_told_apart_without_a_mesh()
    {
        Part turned = new Cylinder(20, 10);
        foreach (int i in Enumerable.Range(1, 4))
            turned = turned.Add(new Cylinder(20 - 3 * i, 10).Moved(At(0, 0, 10 * i))).Value;
        Part bored = turned.Subtract(new Cylinder(4, 200)).Value;
        var check = Assurance(bored).Checks.Single(c => c.Code == Cross);
        Assert.Equal((CheckBasis.Proved, ""), (check.Basis, check.Note));
        // Slanted walls of one height: a box round one meets the next, and its plane doesn't
        Shape comb = Strip(10, [.. Enumerable.Range(0, 340).Select(i => i % 2 == 0 ? (i * 0.01, 0.0) : (10 + i * 0.01, 10.0))]);
        Assert.Equal((CheckOutcome.Passed, FigureBasis.Proved), (CrossingOf(comb).Outcome, CrossingOf(comb).Basis));
    }

    // ---- Checks not needed ----

    // What the skips are said of, and near what they are said of, at sizes and places from one end to the other
    private static IEnumerable<(string Name, Func<ModelShape> Make, double Holds)> PlainShapes()
    {
        // Not to the largest: an outline is measured by its length
        double[] sizes = [1e-3, 0.02, 1, 7.3, 250, 1e4];
        Placement[] places = [new Placement(), Placement.Translation(new Vector3D(1e6, -2e6, 3e5)) * Placement.Rotation(Angle.FromDegrees(10), Angle.FromDegrees(20), Angle.FromDegrees(30))];
        foreach (var place in places)
            foreach (double a in sizes)
                foreach (double b in sizes)
                {
                    yield return ($"box {a} {b}", () => new Box(a, b, 3, place), a * b * 3);
                    yield return ($"box {a} {b} {b}", () => new Box(a, b, b, place), a * b * b);
                    yield return ($"cylinder {a} {b}", () => new Cylinder(a, b, null, place), Math.PI * a * a * b);
                    if (a != b)
                    {
                        yield return ($"cone {a} {b}", () => new Cone(a, b, 5, null, place), Math.PI * 5 / 3 * (a * a + a * b + b * b));
                        yield return ($"cone {a} {b} {a}", () => new Cone(a, b, a, null, place), Math.PI * a / 3 * (a * a + a * b + b * b));
                    }
                    yield return ($"rectangle {a} {b}", () => place * new Rectangle(a, b, Angle.FromDegrees(17)), a * b);
                    yield return ($"ellipse {a} {b}", () => place * new Ellipse(a, b), Math.PI * a * b);
                    if (a > b)
                        yield return ($"torus {a} {b}", () => new Torus(a, b, placement: place), 2 * Math.PI * Math.PI * a * b * b);
                    foreach (double h in new[] { 1e-3, 40, -1e5 })
                    {
                        yield return ($"extruded rectangle {a} {b} {h}", () => Extrude(place * new Rectangle(a, b), h).Value, a * b * Math.Abs(h));
                        yield return ($"extruded ellipse {a} {b} {h}", () => Extrude(place * new Ellipse(a, b), h, new ModelExtrudeOptions { Clean = false }).Value, Math.PI * a * b * Math.Abs(h));
                    }
                }
        // Parts of turns, balls cut off level, pointed cones, and wedges with a flat top, a ridge or a point, leaning either way
        foreach (var place in places)
            foreach (double r in new[] { 0.1, 1, 7.3, 250, 1e4 })
            {
                foreach (double turn in new[] { 1, 17, 90, 179.5, 180, 181, 270, 359 })
                {
                    if (r * Math.Min(turn, 360 - turn) < 0.2)
                        continue;
                    var sweep = Angle.FromDegrees(turn);
                    double share = turn / 360;
                    yield return ($"part of a cylinder {r} {turn}", () => new Cylinder(r, 3, sweep, place), share * Math.PI * r * r * 3);
                    yield return ($"part of a cone {r} {turn}", () => new Cone(r, 0.4 * r, 5, sweep, place), share * Math.PI * 5 / 3 * r * r * 1.56);
                    yield return ($"part of a pointed cone {r} {turn}", () => new Cone(0, r, 2 * r, sweep, place), share * Math.PI * 2 / 3 * r * r * r);
                    yield return ($"part of a ball {r} {turn}", () => new Sphere(r, sweepAngle: sweep, placement: place), share * 4 * Math.PI / 3 * r * r * r);
                    yield return ($"part of a ring {r} {turn}", () => new Torus(r, 0.3 * r, majorAngle: sweep, placement: place), share * 2 * Math.PI * Math.PI * r * 0.09 * r * r);
                }
                yield return ($"pointed cone {r}", () => new Cone(r, 0, Math.Min(100 * r, 1e5), null, place), Math.PI * Math.Min(100 * r, 1e5) / 3 * r * r);
                foreach ((double low, double high) in new[] { (-90.0, 0.0), (-30, 90), (0, 70), (-60, -40), (-80, 85), (20, 45) })
                    foreach (double turn in new[] { 360.0, 60, 200 })
                    {
                        (double z0, double z1) = (Math.Sin(low * Math.PI / 180), Math.Sin(high * Math.PI / 180));
                        yield return ($"part of a ball {r} {low} {high} {turn}", () => new Sphere(r, Angle.FromDegrees(low), Angle.FromDegrees(high), Angle.FromDegrees(turn), place),
                                      turn / 360 * Math.PI * r * r * r * (z1 - z0 - (z1 * z1 * z1 - z0 * z0 * z0) / 3));
                    }
                foreach (double deep in new[] { 0.3 * r, 4, Math.Min(90 * r, 1e5) })
                    foreach ((double x0, double x1, double z0, double z1) in new[] { (0.0, 1.0, 0.0, 1.0), (.2, .5, .2, .5), (0, 0, 0, 1), (.5, .5, 0, 1), (0, 1, 1, 1), (.4, .4, .7, .7), (-1, 3, -.5, .1), (1.5, 1.8, 0, 1), (-2, -2, .3, 2) })
                    {
                        (double w, double d) = (x1 - x0, z1 - z0);
                        // None leans past ten to one
                        if (r * Math.Max(Math.Max(Math.Abs(x0), Math.Abs(1 - x1)), Math.Max(Math.Abs(z0), Math.Abs(1 - z1))) > 10 * deep || r < 0.01 * deep)
                            continue;
                        yield return ($"wedge {r} {deep} {x0} {x1} {z0} {z1}", () => new Wedge(r, deep, r, (x0 * r, z0 * r), (x1 * r, z1 * r), place),
                                      r * r * deep * (1 + (w - 1 + (d - 1)) / 2 + (w - 1) * (d - 1) / 3));
                    }
            }
        yield return ("the largest box", () => new Box(1e5, 1e5, 1e5), 1e15);
        yield return ("the largest ball", () => new Sphere(1e5), 4e15 * Math.PI / 3);
        yield return ("the largest cylinder", () => new Cylinder(1e5, 1e5), 1e15 * Math.PI);
        foreach (double r in sizes)
        {
            yield return ($"sphere {r}", () => new Sphere(r), 4 * Math.PI / 3 * r * r * r);
            yield return ($"circle {r}", () => new Circle(r), Math.PI * r * r);
            yield return ($"torus {r + 1e-3} {r}", () => new Torus(r + 1.001e-3, r), 2 * Math.PI * Math.PI * (r + 1.001e-3) * r * r);
            yield return ($"extruded circle {r}", () => Extrude(new Circle(r), 3).Value, 3 * Math.PI * r * r);
            yield return ($"extruded circle, moved {r}", () => Extrude(new Circle(r).Moved(Placement.Translation(new Vector3D(5, 6, 7))), 3).Value, 3 * Math.PI * r * r);
        }
    }

    [Fact]
    public void A_check_said_not_to_be_needed_finds_nothing_when_made_all_the_same()
    {
        var wrong = new List<string>();
        int skipped = 0;
        foreach (var (name, make, holds) in PlainShapes())
        {
            var plain = make();
            if (GeneralChecks.ByConstruction(plain.Assurance) is null)
            {
                wrong.Add($"{name}: checked");
                continue;
            }
            skipped++;
            // Most have no two faces the check of crossings asks of each other: that they hold what the formula says shows it another way
            double held = plain is Part part ? part.Volume : plain.Shape.Area;
            if (!(Math.Abs(held - holds) <= 1e-6 * holds))
                wrong.Add($"{name}: holds {held:R}, not {holds:R}");
            Assert.All(plain.Assurance.NotChecked, c => Assert.Equal(c.Code == "mesh.volume-mismatch" ? NotCheckedKind.NotRun : NotCheckedKind.NotNeeded, c.Kind));
            Assert.Empty(plain.Assurance.Checks.Where(c => GeneralChecks.IsGeneral(c.Code)));
            using (GeneralChecks.WithoutSkips())
            {
                var asked = Failures.Try(make);
                if (asked.IsFailure || asked.Diagnostics.Length > 0
                    || asked.Value.Assurance.Checks.Count(c => GeneralChecks.IsGeneral(c.Code)) != plain.Assurance.NotChecked.Length - 1)
                    wrong.Add($"{name}: {string.Join("; ", asked.Diagnostics.Select(d => d.Message))}");
            }
        }
        Assert.True(wrong.Count == 0, string.Join('\n', wrong));
        Assert.True(skipped > 600, $"{skipped}");
    }

    [Fact]
    public void Only_a_shape_right_by_construction_is_said_to_need_no_check()
    {
        var plate = new Rectangle(10, 20);
        (string Name, ModelShape Made)[] asked =
        [
            ("a Boolean", new Box(1, 2, 3).Subtract(new Cylinder(0.2, 5)).Value),
            ("a tiny box", new Box(1e-4, 1, 1)), ("a huge ball", new Sphere(2e5)),
            ("a sliver of a cylinder", new Cylinder(5, 10, Angle.FromDegrees(0.5))), ("a cylinder almost closed", new Cylinder(5, 10, Angle.FromDegrees(359.5))),
            ("a small cylinder's thin slice", new Cylinder(0.01, 10, Angle.FromDegrees(2))),
            ("a needle", new Cone(0.005, 0, 10)), ("a ball cut near its pole", new Sphere(5, Angle.FromDegrees(-89.5))),
            ("a slice of a ball", new Sphere(0.01, Angle.FromDegrees(10), Angle.FromDegrees(11))),
            ("part of a ring's tube", new Torus(5, 1, Angle.FromDegrees(0), Angle.FromDegrees(90))),
            ("a wedge almost a ridge", new Wedge(5, 5, 5, (2, 0), (2.0001, 5))), ("a wedge lying over", new Wedge(5, 1, 5, (20, 0), (25, 5))),
            ("a blade", new Wedge(0.05, 10, 5, (0.02, 0), (0.02, 5))),
            ("a ring almost closed", new Torus(5, 4.9999)),
            ("a taper", Extrude(plate, 5, new ModelExtrudeOptions { Taper = Angle.FromDegrees(5) }).Value),
            ("both ways", Extrude(plate, 5, new ModelExtrudeOptions { BothDirections = true }).Value),
            ("aslant", Extrude(plate, 5, new ModelExtrudeOptions { Direction = new Direction3D(1, 0, 1) }).Value),
            ("a thin one", Extrude(plate, 1e-4).Value),
            // Of a profile that isn't known to be right: a kernel shape's, a Boolean's, one scaled down
            ("a kernel face's", Extrude(new Sketch(plate.Shape), 5).Value),
            ("a cut profile's", Extrude(plate.Subtract(new Circle(2)).Value, 5).Value),
            ("a tiny profile's", Extrude(plate.Scaled(1e-6), 5).Value),
            ("a kernel box", new Part(new Box(1, 2, 3).Shape)),
        ];
        Assert.All(asked, a => Assert.True(GeneralChecks.ByConstruction(a.Made.Assurance) is null, a.Name));
    }

    [Fact]
    public void Of_a_shape_made_plainly_and_then_worked_on_only_the_first_needs_no_check()
    {
        var made = Failures.Try(() => new Box(1, 2, 3));
        Assert.NotNull(GeneralChecks.ByConstruction(made.Value.Assurance));
        Assert.NotNull(GeneralChecks.ByConstruction(Kerf.Modeling.Box.Make(1, 2, 3).Value.Assurance));
        // Made inside a step that gives something else, it says nothing of what that gives
        var wrong = Failures.Try(() => new Part(WrongShapes.WithOpenOutline(new Box(10, 20, 30).Shape)));
        Assert.True(wrong.IsFailure);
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

    // A step that asks of the solid it chooses whether its faces cross isn't asked again of that one, but is of any other (kernel decision 88806)
    [Fact]
    public void A_crossing_the_step_asked_of_itself_isnt_asked_again_of_the_same_solid()
    {
        Shape mine = Box(), other = new Box(5, 5, 5).Shape;
        var passed = ResultChecks.CheckResult(mine, []).Single(c => c.Code == DiagnosticCode.FacesCross) with { Reason = "asked by the step" };
        Assert.Equal(CheckOutcome.Passed, passed.Outcome);
        using var log = WarningLog.Open();
        WarningLog.AskedCrossing(mine, passed);
        string Said(Shape shape) => GeneralChecks.Of(shape, log).Passed.Single(c => c.Code == passed.Code.Value).Note;
        Assert.Equal("asked by the step", Said(mine));
        Assert.Equal("asked by the step", Said(Compound.Create([mine])));
        Assert.NotEqual("asked by the step", Said(other));
        Assert.NotEqual("asked by the step", Said(Compound.Create([mine, other])));
        Assert.NotEqual("asked by the step", Said(mine.Moved(Placement.Translation(1, 0, 0))));
    }

    // Cleaned with nothing to merge, a solid keeps its very faces, or the sheet Thicken asked of would be asked again
    [Fact]
    public void A_solid_with_nothing_to_clean_keeps_its_faces()
    {
        // A can without its lid
        var walls = new Cylinder(10, 20).Faces().Where(f => f.Center().Z < 9).ToArray();
        Shape solid = Thicken(Kerf.Topology.Shell.Create(walls), 1, new() { Clean = false }).Value.Shape.Solids()[0];
        Assert.True(new HashSet<Face>(solid.SubShapes<Face>(), ShapeComparer<Face>.Same).SetEquals(ShapeTransforms.Clean(solid).Shape.SubShapes<Face>()));
    }

    // ---- The kernel's own ----

    [Fact]
    public void The_kernels_callers_get_the_same_checks()
    {
        Shape box = Box(), wrong = WrongShapes.WithOpenOutline(box);
        Assert.All(ResultChecks.CheckResult(box, []), c => Assert.Null(c.Diagnostic));
        Assert.True(ResultChecks.CheckResult(wrong, [box]).Single(c => c.Code == DiagnosticCode.OutlineOpen).Diagnostic!.IsError);
        Assert.False(ResultChecks.CheckResult(wrong, [wrong]).Single(c => c.Code == DiagnosticCode.OutlineOpen).Diagnostic!.IsError);
        Assert.Equal(CheckOutcome.Failed, ResultChecks.CheckResult(WrongShapes.Loosened(box, 0.5), [box]).Single(c => c.Code == DiagnosticCode.ToleranceGrown).Outcome);
        Assert.Empty(ResultChecks.CheckResult(box.Edges()[0], []));
    }
}
