// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Healing;
using Kerf.Measurement;
using Kerf.Topology;
using EngineCut = Kerf.Engine.Booleans.Api.Cut;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// Booleans of several tools that touch each other face to face, or along an edge, where they cross the object (decision
/// 92051). The filler makes the section of the tools' touching faces with the object once, a piece it shares between the two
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

        Assert.Null(SectionEdgesLost.Find(operation, operation.Shape(), 0));
        Diagnostic? lost = SectionEdgesLost.Find(operation, wrong, 0);
        Assert.NotNull(lost);
        Assert.Equal(BooleanDiagnostics.SectionEdgeLost, lost.Code);
        Assert.True(lost.TryGetValue("edges", out double edges));
        Assert.Equal(8, edges);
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
