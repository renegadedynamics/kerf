// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Classification;
using Kerf.Geometry;
using Kerf.Healing;
using Kerf.Measurement;
using Kerf.Topology;
using EngineCut = Kerf.Engine.Booleans.Api.Cut;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// Booleans of several tools that touch each other face to face, or along an edge, where they cross the object (decision
/// 3424). The filler makes the section of the tools' touching faces with the object once, a piece it shares between the two
/// sections, its range on the curve it was made on; the section-edge check read that range on the other curve, at the middle of
/// a piece the result has, and failed a right cut with <c>boolean.section-edge-lost</c> (0.12.0; 0.11.0 made them). Each is
/// right, its volume worked out by hand, valid, and silent; a cut whose result as made really lacks a section edge is still
/// loud.
/// </summary>
public class TouchingToolsTests
{
    private static Shape Block(double x0, double y0, double z0, double x1, double y1, double z1) =>
        Primitives.Box(new Point3D(x0, y0, z0), new Point3D(x1, y1, z1)).Value.Shape;

    private static Shape Moved(Shape shape, Transform3D how) => shape.Moved(new Placement(how));

    // The object: a slab 40 x 20, 5 thick, its top at z = 0: 4000
    private static Shape Body => Block(0, 0, -5, 40, 20, 0);

    // A groove 30 x 4, 1 deep in the slab: 120
    private static Shape Wide => Block(5, 6, -1, 35, 10, 1);

    // A frame round the groove's middle, 1 wide: 30 x 4 less 28 x 2, 1 deep in the slab: 64
    private static Shape Frame => Made(BooleanOperations.Cut([Wide], [Block(6, 7, -2, 34, 9, 2)]));

    // Made, valid, with no word of a lost edge
    private static Shape Made(Result<ShapeWithHistory<Shape>> made)
    {
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.DoesNotContain(made.Diagnostics, d => d.Code == BooleanDiagnostics.SectionEdgeLost);
        Assert.True(made.Value.Shape.Validate().IsValid);
        return made.Value.Shape;
    }

    private static double Volume(Shape shape) => shape.IntegrateVolume().Value;

    // The cut checked, and unchecked and unsimplified (the check runs either way), each right
    private static void CutsTo(Shape body, IReadOnlyList<Shape> tools, double want)
    {
        Assert.Equal(want, Volume(Made(BooleanOperations.Cut([body], tools))), 1e-9 * want);
        Assert.Equal(want, Volume(Made(BooleanOperations.Cut([body], tools, new BooleanOptions { CheckResult = false, Simplify = false }))), 1e-9 * want);
    }

    public static TheoryData<string, double> Touching => new()
    {
        // A narrow groove from the wide one's side at y = 10, its faces x = 19 and 21 splitting the wide one's wall: 10
        { "narrow on the side", 4000 - 120 - 10 },
        // The same on the other side, y = 6: 2 x 4 x 1
        { "narrow on the other side", 4000 - 120 - 8 },
        // On the end, x = 35: 3 x 2 x 1
        { "on the end", 4000 - 120 - 6 },
        // Sharing only the edge x = 35, y = 10: 3 x 4 x 1
        { "sharing an edge", 4000 - 120 - 12 },
        // Inside it, its wall y = 10 the wide one's: nothing more
        { "inside, a wall shared", 4000 - 120 },
        // Over its wall y = 10, from y = 8 to 12: 2 x 2 x 1 more
        { "over a wall", 4000 - 120 - 4 },
        // A chain of three: the narrow groove, and one 10 x 3 touching its end at y = 15
        { "a chain of three", 4000 - 120 - 10 - 30 },
    };

    private static Shape[] Tools(string kind, Shape wide) => kind switch
    {
        "narrow on the side" => [wide, Block(19, 10, -1, 21, 15, 1)],
        "narrow on the other side" => [wide, Block(19, 2, -1, 21, 6, 1)],
        "on the end" => [wide, Block(35, 7, -1, 38, 9, 1)],
        "sharing an edge" => [wide, Block(35, 10, -1, 38, 14, 1)],
        "inside, a wall shared" => [wide, Block(19, 8, -1, 21, 10, 1)],
        "over a wall" => [wide, Block(19, 8, -1, 21, 12, 1)],
        _ => [wide, Block(19, 10, -1, 21, 15, 1), Block(15, 15, -1, 25, 18, 1)],
    };

    [Theory]
    [MemberData(nameof(Touching))]
    public void A_cut_by_tools_that_touch_where_they_cross_the_object_is_right(string kind, double want)
    {
        Shape[] tools = Tools(kind, Wide);
        CutsTo(Body, tools, want);
        // Either way round
        CutsTo(Body, [.. tools.Reverse()], want);
    }

    // The report's two: the groove and the frame, a narrow groove touching each along y = 10
    [Fact]
    public void A_cut_by_a_groove_or_a_frame_and_a_narrow_groove_touching_it_is_right()
    {
        Shape narrow = Block(19, 10, -1, 21, 15, 1);
        CutsTo(Body, [Wide, narrow], 3870);
        CutsTo(Body, [Frame, narrow], 3926);
        // As the tools fused, and one after the other
        CutsTo(Body, [Made(BooleanOperations.Fuse([Wide], [narrow]))], 3870);
        CutsTo(Made(BooleanOperations.Cut([Body], [Wide])), [narrow], 3870);
    }

    // The same turned and tilted, so no face is on an axis plane: the touching faces cross the object's top at an angle
    [Theory]
    [InlineData(30.0, 0.0)]
    [InlineData(17.0, 23.0)]
    public void Touching_tools_turned_and_tilted_cut_right(double aboutZ, double aboutX)
    {
        var how = new Transform3D().WithRotation(new Axis3D(new Point3D(20, 10, 0), Direction3D.UnitZ), Angle.FromDegrees(aboutZ));
        var tilt = new Transform3D().WithRotation(new Axis3D(new Point3D(20, 10, 0), Direction3D.UnitX), Angle.FromDegrees(aboutX));
        Shape Turn(Shape s) => Moved(Moved(s, how), tilt);
        CutsTo(Turn(Body), [Turn(Wide), Turn(Block(19, 10, -1, 21, 15, 1))], 3870);
        CutsTo(Turn(Body), [Turn(Frame), Turn(Block(19, 10, -1, 21, 15, 1))], 3926);
    }

    // The fascia's groove (a frame 0.4 wide, 0.3 deep) and a joint running up from its edge at y = 14.2, by where the joint
    // stands (boxes.cs of the report): the slab 260 x 30.65 x 1.6, less the frame's 117.6 x 3.2 less 116.8 x 2.4, and the
    // joint's 2 gw x 8.45, each 0.3 deep
    [Theory]
    [InlineData(0.2, -122.541)]
    [InlineData(0.2, -120.374)]
    [InlineData(0.3, -100.0)]
    public void A_fascias_groove_and_a_joint_touching_it_cut_right(double gw, double x)
    {
        Shape body = Block(-130, -8, -1.6, 130, 22.65, 0);
        Shape groove = Made(BooleanOperations.Cut([Block(-124.9, 11, -0.3, -7.3, 14.2, 5)], [Block(-124.5, 11.4, -1, -7.7, 13.8, 6)]));
        Shape joint = Block(x - gw, 14.2, -0.3, x + gw, 24, 5);
        double want = 260 * 30.65 * 1.6 - 0.3 * (117.6 * 3.2 - 116.8 * 2.4) - 0.3 * 2 * gw * 8.45;
        CutsTo(body, [groove, joint], want);
    }

    // A common and a fuse of the slab with the touching tools: what of the tools is in the slab, and the slab with what of
    // them stands above it
    [Fact]
    public void A_common_and_a_fuse_with_touching_tools_are_right()
    {
        Shape[] tools = [Wide, Block(19, 10, -1, 21, 15, 1)];
        Assert.Equal(130, Volume(Made(BooleanOperations.Intersect([Body], tools))), 1e-9);
        Assert.Equal(4130, Volume(Made(BooleanOperations.Fuse([Body], tools))), 1e-9);
    }

    // The check still sees section edges lost where tools touch. Judged against the slab less the wide groove alone, made by
    // another Boolean, so that none of its edges is one of this cut's, every piece of the sections is lost but one: the piece
    // the two grooves share by their touching faces, which lies on the narrow groove, where the result may rightly have no
    // edge. Of the nine pieces (the wide groove's four walls, its wall y = 10 in two, the narrow groove's three walls and the
    // shared one), eight
    [Fact]
    public void A_section_edge_lost_where_tools_touch_is_still_found()
    {
        Shape body = Body, wide = Wide, narrow = Block(19, 10, -1, 21, 15, 1);
        Shape wrong = Made(BooleanOperations.Cut([body], [wide], new BooleanOptions { CheckResult = false, Simplify = false }));

        var operation = new EngineCut();
        operation.SetArguments(List(body));
        operation.SetTools(List(wide, narrow));
        operation.SetNonDestructive(true);
        operation.Build();
        Assert.True(operation.IsDone && !operation.HasErrors);

        Assert.Null(SectionEdgesLost.Find(operation, operation.Shape(), 0, out _));
        Diagnostic? lost = SectionEdgesLost.Find(operation, wrong, 0, out _);
        Assert.NotNull(lost);
        Assert.Equal(BooleanDiagnostics.SectionEdgeLost, lost.Code);
        Assert.True(lost.TryGetValue("edges", out double edges));
        Assert.Equal(8, edges);
    }

    // A ball of B-spline faces, which the classifier can't decide a point in the box of once no face has patches (a test switch)
    private static Shape SplineBall(double radius, double x, double y, double z) =>
        new Kerf.Engine.Construction.Api.NurbsConvert(Primitives.Sphere(radius, new Frame3D(new Point3D(x, y, z), Direction3D.UnitZ)).Value.Shape).Shape();

    private static T WithoutPatches<T>(Func<T> ask)
    {
        SolidExplorer.s_noPatches = true;
        try
        {
            return ask();
        }
        finally
        {
            SolidExplorer.s_noPatches = false;
        }
    }

    // A crossing that may lie in another of the inputs, a ball whose box holds it, as the classifier can't say: whether its
    // edge is lost is undecided, which is said, and neither a refusal nor silence (decision 84802)
    [Fact]
    public void A_section_edge_lost_that_may_be_in_an_undecided_solid_is_said_to_be_undecided()
    {
        Shape body = Body, wide = Wide, ball = SplineBall(100, 90, 78, 70);
        Shape wrong = body;
        var operation = new EngineCut();
        operation.SetArguments(List(body));
        operation.SetTools(List(wide, ball));
        operation.SetNonDestructive(true);
        operation.Build();
        Assert.True(operation.IsDone && !operation.HasErrors);

        Assert.Equal(BooleanDiagnostics.SectionEdgeLost, SectionEdgesLost.Find(operation, wrong, 0, out _)?.Code);
        (Diagnostic? said, bool suspect) = WithoutPatches(() => (SectionEdgesLost.Find(operation, wrong, 0, out bool open), open));
        Assert.Equal(BooleanDiagnostics.SectionEdgeUndecided, said?.Code);
        Assert.True(suspect);
    }

    // Three balls apart whose boxes overlap: points the classifier can't decide prove nothing wrong, so the fuse stands
    // (decision 84804)
    [Fact]
    public void A_sound_fuse_of_solids_with_undecided_points_is_not_refused()
    {
        Shape a = SplineBall(10, 0, 0, 0), b = SplineBall(10, 12, 12, 12), c = SplineBall(10, -12, -12, -12);
        Right(WithoutPatches(() => BooleanOperations.Fuse([a], [b, c])), 3 * 4000 * Math.PI / 3);
    }

    // Right, with no word of a lost edge, to 1e-7 of the volume
    private static void Right(Result<ShapeWithHistory<Shape>> made, double want)
    {
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.DoesNotContain(made.Diagnostics, d => d.Code == BooleanDiagnostics.SectionEdgeLost);
        Assert.Equal(want, Volume(made.Value.Shape), 1e-7 * want);
    }

    // A cylinder of radius r on the axis through (cx, cy) along Z from z0, h high, its seam turned by turn degrees, or its
    // axis down from z0 + h
    private static Shape Cylinder(double r, double cx, double cy, double z0, double h, double turn = 0, bool down = false)
    {
        var frame = down ? new Frame3D(new Point3D(cx, cy, z0 + h), -Direction3D.UnitZ) : new Frame3D(new Point3D(cx, cy, z0), Direction3D.UnitZ);
        Shape c = Primitives.Cylinder(r, h, frame).Value.Shape;
        return turn == 0 ? c : Moved(c, new Transform3D().WithRotation(new Axis3D(new Point3D(cx, cy, 0), Direction3D.UnitZ), Angle.FromDegrees(turn)));
    }

    // A half-space among the tools, below z = -2: its box is no finite solid's, so the check classifies it, as the
    // classifier itself does, and doesn't take a crossing outside its box for outside it (review 1 of lane SEL; the box
    // prefilter's first form failed this right cut). The slab above z = -2, 1600, less the groove there, 30 x 4 x 2
    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void A_cut_by_a_tool_and_a_half_space_is_right(bool checkInsideOut)
    {
        Face plane = ShapeFactory.FromPlane(new Plane3D(new Point3D(0, 0, -2), Direction3D.UnitZ)).Value;
        Shape half = Primitives.HalfSpace(plane, new Point3D(0, 0, -100)).Value.Shape;
        Right(BooleanOperations.Cut([Body], [Block(5, -1, -4, 35, 10, 1), half], new BooleanOptions { CheckInsideOutInputs = checkInsideOut }), 1000);
    }

    // Touching tools whose shared sections are circles: a pin and a tube round it, touching on r = 5, the tube's seam turned
    // from the pin's or its axis reversed; a cut, either way round, a common and a fuse (the disc of radius 8, 1 deep)
    [Theory]
    [InlineData(0.0, false)]
    [InlineData(77.0, false)]
    [InlineData(180.0, false)]
    [InlineData(77.0, true)]
    [InlineData(200.0, true)]
    public void A_pin_and_a_tube_touching_it_are_right(double turn, bool down)
    {
        Shape pin = Cylinder(5, 20, 10, -1, 2);
        Shape tube = Made(BooleanOperations.Cut([Cylinder(8, 20, 10, -1, 2, turn, down)], [Cylinder(5, 20, 10, -2, 4, turn, down)]));
        Right(BooleanOperations.Cut([Body], [pin, tube]), 4000 - Math.PI * 64);
        Right(BooleanOperations.Cut([Body], [tube, pin]), 4000 - Math.PI * 64);
        Right(BooleanOperations.Intersect([Body], [pin, tube]), Math.PI * 64);
        Right(BooleanOperations.Fuse([Body], [pin, tube]), 4000 + Math.PI * 64);
    }

    // The tube in two halves, touching each other and the pin
    [Theory]
    [InlineData(0.0)]
    [InlineData(33.0)]
    public void A_pin_and_two_half_tubes_are_right(double turn)
    {
        Shape pin = Cylinder(5, 20, 10, -1, 2, turn);
        Shape tube = Made(BooleanOperations.Cut([Cylinder(8, 20, 10, -1, 2, turn)], [Cylinder(5, 20, 10, -2, 4, turn)]));
        Shape half = Moved(Block(10, 10, -2, 30, 20, 2), new Transform3D().WithRotation(new Axis3D(new Point3D(20, 10, 0), Direction3D.UnitZ), Angle.FromDegrees(turn)));
        Shape a = Made(BooleanOperations.Intersect([tube], [half]));
        Shape b = Made(BooleanOperations.Cut([tube], [half]));
        Right(BooleanOperations.Cut([Body], [pin, a, b]), 4000 - Math.PI * 64);
    }

    // Two objects touching face to face at y = 10, a tool across their joint: 30 x 8 x 1
    [Fact]
    public void Touching_objects_cut_across_their_joint_are_right()
    {
        Shape a1 = Block(0, 0, -5, 40, 10, 0), a2 = Block(0, 10, -5, 40, 20, 0), tool = Block(5, 6, -1, 35, 14, 1);
        Right(BooleanOperations.Cut([a1, a2], [tool]), 4000 - 240);
        Right(BooleanOperations.Intersect([a1, a2], [tool]), 240);
    }

    // Two slabs touching at z = 20 across a rod of radius 10, from y = 5: each cuts the segment beyond the chord at 5,
    // 100 acos(1/2) - 5 sqrt(75), 10 long
    [Fact]
    public void Touching_slabs_across_a_rod_are_right()
    {
        Shape rod = Cylinder(10, 0, 0, 0, 40);
        Shape t1 = Block(-20, 5, 10, 20, 20, 20), t2 = Block(-20, 5, 20, 20, 20, 30);
        double segment = 100 * Math.Acos(0.5) - 5 * Math.Sqrt(75);
        Right(BooleanOperations.Cut([rod], [t1, t2]), Math.PI * 100 * 40 - 20 * segment);
        Right(BooleanOperations.Cut([rod], [t2, t1]), Math.PI * 100 * 40 - 20 * segment);
    }

    private static Kerf.Engine.NCollection_List<Shape> List(params Shape[] shapes)
    {
        var list = new Kerf.Engine.NCollection_List<Shape>();
        foreach (Shape shape in shapes)
        {
            list.Append(shape);
        }
        return list;
    }
}
