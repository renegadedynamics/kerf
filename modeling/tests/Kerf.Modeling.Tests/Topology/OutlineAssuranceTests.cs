// How sure faces made from curves are (decision 84501), a wrapper's class (84502) and Verify saying what is missing (84503):
// issue 195, and the near misses that must not read Exact.
using Kerf.Construction;
using Xunit.Abstractions;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Topology;

public class OutlineAssuranceTests(ITestOutputHelper output)
{
    private static Point3D P(double x, double y, double z = 0) => new(x, y, z);

    private static Line L(double x0, double y0, double x1, double y1) => new(P(x0, y0), P(x1, y1));

    private static IShape[] Box(double w, double h) => [L(0, 0, w, 0), L(w, 0, w, h), L(w, h, 0, h), L(0, h, 0, 0)];

    private static Part Drilled() => (Part)(new Box(10, 10, 10) - new Cylinder(2, 20));

    // The class as made and after Verify, both said
    private (AssuranceClass Made, AssuranceClass Verified, string Why) Classes(string what, ModelShape shape)
    {
        var audit = shape.Verify().Value;
        output.WriteLine($"{what}: {shape.Assurance}; Verify {audit}");
        return (shape.Assurance.Class, audit.Class, audit.Reason);
    }

    private void IsExact(string what, Sketch made) => Assert.Equal((AssuranceClass.Exact, AssuranceClass.Exact), (Classes(what, made).Made, made.Verify().Value.Class));

    private void IsNotExact(string what, Sketch made)
    {
        var (as_made, verified, why) = Classes(what, made);
        Assert.Equal(AssuranceClass.Unverified, as_made);
        Assert.NotEqual(AssuranceClass.Exact, verified);
        Assert.False(string.IsNullOrEmpty(why));
    }

    private static IEnumerable<(string Name, Result<Sketch> Made)> Both(IShape[] curves) =>
        [("FindRegions", FindRegions(curves)), ("FillOutline", FillOutline(curves))];

    // ---- Exact ----

    public static TheoryData<string> ExactOutlines() => new(Outlines.Keys);

    private static readonly Dictionary<string, IShape[]> Outlines = new()
    {
        ["rectangle"] = Box(10, 5),
        ["circle"] = [new CenterArc(P(1, 2), 5, Angle.Zero, Angle.FromDegrees(360))],
        ["slot"] = [L(0, 0, 10, 0), new ThreePointArc(P(10, 0), P(12, 2), P(10, 4)), L(10, 4, 0, 4), new ThreePointArc(P(0, 4), P(-2, 2), P(0, 0))],
        ["thirds"] = [L(0, 0, 10.0 / 3, 1.0 / 7), L(10.0 / 3, 1.0 / 7, 2.1, 5.7), L(2.1, 5.7, 0, 0)],
        ["polyline"] = [new Polyline([P(0, 0), P(7.3, 1.1), P(5.5, 6.2), P(-1.7, 3.3)], close: true)],
        ["far"] = [L(1e4, 1e4, 1e4 + 10, 1e4), L(1e4 + 10, 1e4, 1e4 + 3, 1e4 + 7), L(1e4 + 3, 1e4 + 7, 1e4, 1e4)],
        ["small"] = Box(0.01, 0.02),
        ["wide arc"] = [new ThreePointArc(P(0, 0), P(5, 0.001), P(10, 0)), L(10, 0, 5, 6), L(5, 6, 0, 0)],
    };

    [Theory]
    [MemberData(nameof(ExactOutlines))]
    public void A_flat_face_of_lines_and_arcs_that_meet_is_exact(string name)
    {
        foreach (var (step, made) in Both(Outlines[name]))
        {
            IsExact($"{name}, {step}", made.Value);
            Assert.Equal(AssuranceClass.Exact, Extrude(made.Value, 3).Value.Assurance.Class);
        }
    }

    [Fact]
    public void Curves_that_cross_are_exact_only_as_far_as_their_crossings_are()
    {
        // Overrunning lines, a line across a circle, two circles, a grid: the crossings are the general fuse's
        foreach (var (name, curves) in new (string, IShape[])[]
                 {
                     ("overrun", [L(-1, 0, 11, 0), L(10, -1, 10, 6), L(11, 5, -1, 5), L(0, 6, 0, -1)]),
                     ("slanted", [L(-1, -0.3, 11, 1.1), L(10, -1, 9, 7), L(11, 5.5, -1, 4.9), L(0.3, 6, -0.4, -1)]),
                     ("divided", [.. Box(10, 5), L(3, 0, 4, 5)]),
                     ("circle and line", [new CenterArc(P(0, 0), 5, Angle.Zero, Angle.FromDegrees(360)), L(-7, 1, 7, 2)]),
                     ("two circles", [new CenterArc(P(0, 0), 5, Angle.Zero, Angle.FromDegrees(360)), new CenterArc(P(4, 1), 5, Angle.Zero, Angle.FromDegrees(360))]),
                 })
        {
            var made = FindRegions(curves).Value;
            var (asMade, verified, _) = Classes(name, made);
            Assert.True(asMade is AssuranceClass.Exact or AssuranceClass.Unverified);
            Assert.True(verified <= AssuranceClass.Proved, name);
        }
    }

    [Fact]
    public void The_edges_of_an_object_carry_its_class_as_a_list_and_none_one_by_one()
    {
        var circle = new Circle(5);
        IsExact("FindRegions of the list", FindRegions(circle.Edges()).Value);
        IsExact("FillOutline of the list", FillOutline(circle.Edges()).Value);
        // Boxed one by one, they are kernel edges, which carry no class: Verify says so
        foreach (var made in new[] { FindRegions(circle.Edges().Cast<IShape>()).Value, FillOutline(circle.Edges().ToList()).Value })
        {
            var (asMade, verified, why) = Classes("kernel edges", made);
            Assert.Equal((AssuranceClass.Unverified, AssuranceClass.Unverified), (asMade, verified));
            Assert.Contains("kernel shape carries no class", why);
        }
    }

    [Fact]
    public void Tags_on_the_curves_given_change_no_class()
    {
        var side = L(0, 0, 10, 0);
        var tagged = side.WithTag("base", side.Edges()[0]);
        foreach (var (step, made) in Both([tagged, L(10, 0, 10, 5), L(10, 5, 0, 5), L(0, 5, 0, 0)]))
            IsExact($"tagged, {step}", made.Value);
    }

    // ---- Not exact ----

    [Theory]
    [InlineData(5e-8)]
    [InlineData(1e-9)]
    [InlineData(2e-11)]
    [InlineData(2e-12)]
    public void Edges_that_only_nearly_meet_are_not_exact(double gap)
    {
        foreach (var (name, curves) in new (string, IShape[])[]
                 {
                     ("short", [L(0, 0, 10 - gap, 0), L(10, 0, 10, 5), L(10, 5, 0, 5), L(0, 5, 0, 0)]),
                     ("beside", [L(0, 0, 10, 0), L(10, gap, 10, 5), L(10, 5, 0, 5), L(0, 5, 0, 0)]),
                     ("gap in a side", [L(0, 0, 4, 0), L(4 + gap, 0, 10, 0), L(10, 0, 10, 5), L(10, 5, 0, 5), L(0, 5, 0, 0)]),
                     ("step in a side", [L(0, 0, 4, 0), L(4, gap, 10, 0), L(10, 0, 10, 5), L(10, 5, 0, 5), L(0, 5, 0, 0)]),
                     ("arc", [L(0, 0, 10, 0), new ThreePointArc(P(10, gap), P(12, 2), P(10, 4)), L(10, 4, 0, 4), L(0, 4, 0, 0)]),
                     ("off the plane", [new Line(P(0, 0, 0), P(10, 0, gap)), new Line(P(10, 0, gap), P(10, 5, 0)), new Line(P(10, 5, 0), P(0, 5, 0)), new Line(P(0, 5, 0), P(0, 0, 0))]),
                 })
            foreach (var (step, made) in Both(curves))
                if (made.IsSuccess)
                    IsNotExact($"{name} by {gap:G2}, {step}", made.Value);
                else
                    output.WriteLine($"{name} by {gap:G2}, {step}: {made.Error}");
    }

    [Theory]
    [InlineData(5e-8, 0)]
    [InlineData(1e-9, 0)]
    [InlineData(0, 1e-8)]
    [InlineData(0, 1e-10)]
    public void Curves_a_little_off_the_plane_given_are_not_exact(double up, double tilt)
    {
        var plane = new Frame3D(P(0, 0, up), new Direction3D(0, tilt, 1), new Direction3D(1, 0, 0));
        var made = FindRegions(Box(10, 5), plane);
        if (made.IsSuccess)
            IsNotExact($"up {up:G2}, tilt {tilt:G2}", made.Value);
        else
            output.WriteLine($"up {up:G2}, tilt {tilt:G2}: {made.Error}");
        IsExact("on it", FindRegions(Box(10, 5), new Frame3D(P(0, 0, 0), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0))).Value);
    }

    [Fact]
    public void A_divider_or_a_copy_a_little_off_is_not_exact()
    {
        const double off = 5e-8;
        foreach (var (name, curves) in new (string, IShape[])[]
                 {
                     ("divider short", [.. Box(10, 5), L(3, off, 4, 5)]),
                     ("two rectangles", [.. Box(10, 5), L(2, 5 + off, 6, 5 + off), L(6, 5 + off, 6, 8), L(6, 8, 2, 8), L(2, 8, 2, 5 + off)]),
                     ("side again", [.. Box(10, 5), L(0, off, 10, off)]),
                     ("circle again", [new CenterArc(P(0, 0), 5, Angle.Zero, Angle.FromDegrees(360)), new CenterArc(P(off, 0), 5, Angle.Zero, Angle.FromDegrees(360))]),
                 })
        {
            var made = FindRegions(curves);
            if (made.IsSuccess)
                IsNotExact(name, made.Value);
            else
                output.WriteLine($"{name}: {made.Error}");
        }
    }

    [Fact]
    public void Splines_and_curves_fitted_to_arcs_are_not_exact_and_verify_proves_or_says_what_is_missing()
    {
        // A spline, an ellipse, and an arc as a rational B-spline: none a line or an arc
        var arc = new ThreePointArc(P(10, 0), P(12, 2), P(10, 4));
        foreach (var (name, side) in new (string, IShape)[]
                 {
                     ("spline", new Bezier(P(10, 0), P(12, 1), P(12, 3), P(10, 4))),
                     ("wavy", new Bezier(P(10, 0), P(16, 2), P(4, 2), P(10, 4))),
                     ("fitted", (Curve)arc.ToSplines()),
                     ("fitted, exact form", (Curve)arc.ToSplines(nurbs: true)),
                 })
            foreach (var (step, made) in Both([L(0, 0, 10, 0), side, L(10, 4, 0, 4), L(0, 4, 0, 0)]))
                IsNotExact($"{name}, {step}", made.Value);
        // A spline straight as a line is still no line
        IsNotExact("straight spline", FindRegions([new Bezier(P(0, 0), P(5, 0), P(10, 0)), L(10, 0, 5, 5), L(5, 5, 0, 0)]).Value);
        // Nothing the outline does raises a class given: a curve that states none
        IsNotExact("unstated", FindRegions([.. Box(10, 5), new Curve(ShapeFactory.Line(P(2, 0), P(2, 5)).Value)]).Value);
    }

    [Fact]
    public void A_tolerance_above_the_default_is_not_exact()
    {
        // Sides read back from BRep text with a tolerance of 1e-5, their class taken as exact so only the tolerance speaks
        var box = Box(10, 5);
        using var stream = new MemoryStream();
        Assert.True(Exporters3D.ExportBrep((Line)box[0], stream).IsSuccess);
        var text = System.Text.Encoding.ASCII.GetString(stream.ToArray()).Replace("1e-07", "1e-05").Replace("1E-07", "1e-05");
        var loose = Importers.ImportBrep(new MemoryStream(System.Text.Encoding.ASCII.GetBytes(text))).Value;
        Assert.Contains(loose.Edges(), e => e.Tolerance > 1e-6);
        box[0] = loose.WithAssurance(new Line(P(0, 0), P(1, 0)).Assurance);
        foreach (var (step, made) in Both(box))
            IsNotExact($"loose, {step}", made.Value);
    }

    [Fact]
    public void An_outline_changed_after_it_was_made_is_judged_as_it_is()
    {
        var made = FindRegions(Box(10, 5)).Value;
        var stretched = made.Scaled(new Vector3D(2, 1, 1));
        Assert.Equal(AssuranceClass.Unverified, stretched.Assurance.Class);
        var again = FindRegions(stretched.Edges()).Value;
        Assert.Equal(AssuranceClass.Unverified, again.Assurance.StepClass);   // the stretch made its lines B-splines
        Assert.Equal(AssuranceClass.Unverified, Classes("of a stretched outline", again).Verified);
    }

    // ---- Wrappers ----

    [Fact]
    public void A_wrapper_keeps_the_least_sure_of_its_shapes_classes()
    {
        var box = new Box(10, 10, 10);
        var drilled = Drilled();
        var filleted = Fillet(box, box.Edges().Take(1), 1).Value;
        Assert.Equal(AssuranceClass.Exact, new Part(box.Solids()).Assurance.Class);
        Assert.Equal((AssuranceClass.Measured, AssuranceClass.Proved), (new Part(drilled.Solids()).Assurance.Class, Classes("drilled", new Part(drilled.Solids())).Verified));
        Assert.Equal(AssuranceClass.Exact, new Sketch(FindRegions(Box(10, 5)).Value.Faces()).Verify().Value.Class);
        Assert.Equal(AssuranceClass.Exact, new Curve(new Rectangle(3, 4).Edges().Where(e => e.Length > 3.5)).Assurance.Class);
        // Several: the least sure, whichever comes first
        Assert.Equal(AssuranceClass.Measured, new Part(box.Solids().AddRange(drilled.Solids())).Assurance.Class);
        Assert.Equal(AssuranceClass.Measured, new Part(drilled.Solids().AddRange(box.Solids())).Assurance.Class);
        Assert.Equal(AssuranceClass.Unverified, new Part(box.Solids().AddRange(filleted.Solids())).Assurance.Class);
        Assert.Equal(AssuranceClass.Measured, new Assembly([box, drilled]).Assurance.Class);
        Assert.Equal(AssuranceClass.Exact, new Assembly([box, new Part()]).Assurance.Class);
        Assert.Equal(AssuranceClass.Unverified, new Assembly([box, filleted]).Assurance.Class);
        Assert.Equal(AssuranceClass.Measured, new Assembly([box]).WithChildren([drilled]).Assurance.Class);
    }

    [Fact]
    public void A_wrapper_claims_nothing_for_a_shape_it_does_not_know()
    {
        var box = new Box(10, 10, 10);
        var stranger = global::Kerf.Construction.Primitives.Box(1, 2, 3).Value.Shape;
        Solid other = ((Shape)stranger).Solids()[0];
        // The list keeps the box as its origin, though a solid from elsewhere is in it, or its own solid moved or stretched
        Assert.Same(box, box.Solids().Add(other).Origin);
        Assert.Same(ShapeAssurance.Unstated, new Part(box.Solids().Add(other)).Assurance);
        Assert.Same(ShapeAssurance.Unstated, new Part(box.Solids().Add(Drilled().Solids()[0])).Assurance);
        Assert.Same(ShapeAssurance.Unstated, new Part(box.Solids().AddRange([other])).Assurance);
        Assert.Same(ShapeAssurance.Unstated, new Part(box.Shape).Assurance);
        Assert.Same(ShapeAssurance.Unstated, new Part([box.Solids()[0]]).Assurance);
        Assert.Same(ShapeAssurance.Unstated, new Part(new List<Solid>()).Assurance);
        var (_, verified, why) = Classes("a kernel solid", new Part([other]));
        Assert.Equal(AssuranceClass.Unverified, verified);
        Assert.Contains("no step stated how it was made", why);
        // Changed after wrapping
        var wrapped = new Part(box.Solids());
        Assert.Equal(AssuranceClass.Exact, wrapped.Moved(Placement.Translation(new Vector3D(1, 2, 3))).Assurance.Class);
        Assert.Equal(AssuranceClass.Unverified, wrapped.Scaled(new Vector3D(1, 2, 1)).Assurance.Class);
        Assert.Equal(AssuranceClass.Unverified, wrapped.ToSplines().Assurance.Class);
        Assert.Equal(AssuranceClass.Unverified, Fillet(wrapped, wrapped.Edges().Take(1), 1).Value.Assurance.Class);
    }

    [Fact]
    public void Verify_says_which_input_holds_the_class_down()
    {
        var box = new Box(10, 10, 10);
        var extruded = Extrude(box.Faces()[0], 5).Value;
        Assert.Contains("kernel shape carries no class", Classes("a face extruded", extruded).Why);
        var cut = Fillet(box, box.Edges().Take(1), 1).Value - new Cylinder(1, 20);
        Assert.Contains("no surer than what it was made from: states no figures", Classes("a rounded box drilled", cut).Why);
    }
}
