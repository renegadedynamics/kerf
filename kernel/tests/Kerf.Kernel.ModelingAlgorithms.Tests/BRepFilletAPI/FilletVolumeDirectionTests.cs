// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepFilletAPI;

/// <summary>
/// The check by volume knows which way a round can move the volume (lane RH1; decision 89404): one on a concave edge only
/// adds material, one on a convex edge only takes it. SolidCore's rig found a boss lost in silence where the round of a
/// pocket's floor and the round of the boss's foot touch (its repro S1): every edge rounded was concave, the volume fell
/// by 242, and the check let it by, as its bound was 2,900 either way. A chamfer's edge has a way only between two
/// planes: between curved faces its flat cut can take material on a concave edge (the lane's review).
/// </summary>
public class FilletVolumeDirectionTests
{
    // A plate 90 x 90 x 8 with a pocket 40 x 24, 5 deep, and on the pocket's floor (z = 3) a boss of radius 5 and height 3
    private static Shape Plate() =>
        Primitives.Box(new Point3D(-45, -45, 0), new Point3D(45, 45, 8)).Value.Shape
                  .Cut(Primitives.Box(new Point3D(-20, -12, 3), new Point3D(20, 12, 11)).Value.Shape).Value.Shape;

    private static Shape WithBoss(Shape plate, double cx) =>
        BooleanOperations.Fuse([plate], [Primitives.Cylinder(5, 3, new Frame3D(new Point3D(cx, 0, 3), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0))).Value.Shape]).Value.Shape;

    private static Point3D Middle(Edge e)
    {
        var curve = new EdgeCurveAdaptor(e);
        return curve.Value(0.5 * (curve.FirstParameter() + curve.LastParameter()));
    }

    private static Edge At(Shape shape, double x, double y, double z) => shape.AllEdges().MinBy(e => Middle(e).DistanceTo(new Point3D(x, y, z)))!;

    private static Edge[] Floor(Shape shape) => [At(shape, 0, 12, 3), At(shape, 0, -12, 3), At(shape, 20, 0, 3), At(shape, -20, 0, 3)];

    // The boss's foot and its top rim: whole circles, told apart by their height
    private static Edge Circle(Shape shape, double z) =>
        shape.AllEdges().Single(e => new EdgeCurveAdaptor(e).GetType() == CurveKind.Circle && Math.Abs(Middle(e).Z - z) < 1e-9);

    private static double Volume(Shape shape) => shape.IntegrateVolume(new MassOptions { Tolerance = 1e-12 }).Value;

    private static Diagnostic? FilletCheck(Shape solid, Shape made, Edge[] edges, double radius) =>
        FilletLimits.VolumeChangeProblem(solid, made, FilletLimits.FilletReaches(solid, [.. edges.Select(e => new EdgeFillet(e, radius))], FilletOptions.Default),
                                         "The fillet's result", "a fillet of these radii");

    private static Diagnostic? ChamferCheck(Shape solid, Shape made, Edge[] edges, double distance) =>
        FilletLimits.VolumeChangeProblem(solid, made, FilletLimits.ChamferReaches(solid, [.. edges.Select(e => EdgeChamfer.Symmetric(e, distance))], ChamferOptions.Default),
                                         "The chamfer's result", "a chamfer of these lengths", flatFacesOnly: true);

    [Fact]
    public void An_edge_turns_one_way_the_other_or_neither()
    {
        Shape part = WithBoss(Plate(), 0);
        var neighbours = new FilletLimits.Neighbours(part);
        foreach (Edge e in Floor(part))
        {
            Assert.Equal(1, FilletLimits.Turn(neighbours, e));
        }
        Assert.Equal(1, FilletLimits.Turn(neighbours, Circle(part, 3)));   // the boss's foot
        Assert.Equal(-1, FilletLimits.Turn(neighbours, Circle(part, 6)));  // its top rim
        Assert.Equal(-1, FilletLimits.Turn(neighbours, At(part, 45, 0, 8)));
        Assert.Equal(-1, FilletLimits.Turn(neighbours, At(part, 20, 0, 8)));  // the pocket's mouth
        Assert.Equal(1, FilletLimits.Turn(neighbours, At(part, 20, 12, 5.5))); // a corner of the pocket, upright

        // Smooth across the edge: where a round meets the face it runs out on, neither
        Shape rounded = part.Fillet([Circle(part, 6)], 1).Value.Shape;
        var after = new FilletLimits.Neighbours(rounded);
        Edge contact = rounded.AllEdges().Single(e => new EdgeCurveAdaptor(e).GetType() == CurveKind.Circle && Math.Abs(Middle(e).Z - 6) < 1e-9);
        Assert.Equal(0, FilletLimits.Turn(after, contact));
    }

    // The rig's wrong result, made here by leaving the boss out: all five edges concave, and the boss's 235.6 gone less
    // the rounds' 7. The one bound for both ways, the edges' tubes, is far more than that, and let it by
    [Theory]
    [InlineData(-13.0)]
    [InlineData(0.0)]
    public void A_boss_lost_under_rounds_that_only_add_is_refused(double cx)
    {
        Shape plate = Plate(), part = WithBoss(plate, cx);
        Edge[] edges = [.. Floor(part), Circle(part, 3)];
        Shape lost = plate.Fillet(Floor(plate), 1).Value.Shape;
        double fell = Volume(part) - Volume(lost);
        Assert.InRange(fell, 200, 235.7);
        double tubes = FilletLimits.FilletReaches(part, [.. edges.Select(e => new EdgeFillet(e, 1))], FilletOptions.Default)
                                   .Sum(r => Math.PI * r.Reach * r.Reach * r.Edge.IntegrateLength().Value);
        Assert.True(tubes > 10 * fell, $"the tubes hold {tubes:G4}");

        Diagnostic? problem = FilletCheck(part, lost, edges, 1);
        Assert.NotNull(problem);
        Assert.Equal(DiagnosticCode.InvalidResult, problem!.Code);
        Assert.Contains("a loss of ", problem.Message, StringComparison.Ordinal);
        Assert.EndsWith("a fillet of these radii on these edges can only add to it.", problem.Message, StringComparison.Ordinal);

        // A chamfer of the floor's loop, whose edges lie between planes, the same
        Diagnostic? cut = ChamferCheck(part, lost, Floor(part), 1);
        Assert.NotNull(cut);
        Assert.EndsWith("a chamfer of these lengths on these edges can only add to it.", cut!.Message, StringComparison.Ordinal);
        // With the boss's foot among them, an edge between the floor and the boss's cylinder, the foot's tube bounds a
        // loss as it did before the decision, and the boss's 235 is within it: a known limit of the check for chamfers
        // (what lost the boss, decision 89403's cause, is fixed where it was)
        Assert.Null(ChamferCheck(part, lost, edges, 1));
    }

    // Two cylinders of radius 10 and height 20, their axes 2 apart, fused: the crease between them
    private static (Shape Part, Edge Crease) TwoCylinders()
    {
        Shape Cylinder(double x) => Primitives.Cylinder(10, 20, new Frame3D(new Point3D(x, 0, 0), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0))).Value.Shape;
        Shape part = BooleanOperations.Fuse([Cylinder(-1)], [Cylinder(1)]).Value.Shape;
        return (part, At(part, 0, Math.Sqrt(99), 10));
    }

    // The review's case. The crease is concave, and a chamfer of 2 on it takes 2.67471 (the closed form: the area
    // between the chord and the two arcs, by the height): the cylinders curve away under the flat cut. That is a right
    // result, and the first form of the check refused it ("can only add to it"). A chamfer's edge between curved faces
    // bounds both ways by its tube
    [Fact]
    public void A_chamfer_between_curved_faces_may_take_material_on_a_concave_edge()
    {
        (Shape part, Edge crease) = TwoCylinders();
        Assert.Equal(1, FilletLimits.Turn(new FilletLimits.Neighbours(part), crease));

        Result<ShapeWithHistory<Shape>> made = part.Chamfer([crease], 2);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(-2.67471, Volume(made.Value.Shape) - Volume(part), 1e-4);
        Assert.Null(ChamferCheck(part, made.Value.Shape, [crease], 2));

        // A round of the crease adds, and the same loss under a round is still refused
        Shape rounded = part.Fillet([crease], 2).Value.Shape;
        Assert.True(Volume(rounded) > Volume(part));
        Assert.Null(FilletCheck(part, rounded, [crease], 2));
        Diagnostic? problem = FilletCheck(part, made.Value.Shape, [crease], 2);
        Assert.NotNull(problem);
        Assert.EndsWith("a fillet of these radii on these edges can only add to it.", problem!.Message, StringComparison.Ordinal);
    }

    // Between two planes a chamfer's cut is a prism on the edge: it adds on a concave edge and takes on a convex one,
    // whatever its two lengths. An L's inner edge and an outer one
    [Fact]
    public void A_chamfer_between_planes_moves_the_volume_the_way_of_its_edge()
    {
        Shape block = Primitives.Box(new Point3D(0, 0, 0), new Point3D(10, 10, 10)).Value.Shape
                                .Cut(Primitives.Box(new Point3D(5, -1, 5), new Point3D(11, 11, 11)).Value.Shape).Value.Shape;
        Edge inner = At(block, 5, 5, 5), outer = At(block, 0, 5, 10);
        Shape filled = block.Chamfer([inner], 1).Value.Shape, cut = block.Chamfer([outer], 1).Value.Shape;
        Assert.Equal(5, Volume(filled) - Volume(block), 1e-9);
        Assert.Equal(-5, Volume(cut) - Volume(block), 1e-9);
        Assert.Null(ChamferCheck(block, filled, [inner], 1));
        Assert.Null(ChamferCheck(block, cut, [outer], 1));
        // Each given as the other's result: the wrong way, and past the margin of 0.075
        Diagnostic? lost = ChamferCheck(block, cut, [inner], 1);
        Assert.NotNull(lost);
        Assert.EndsWith("a chamfer of these lengths on these edges can only add to it.", lost!.Message, StringComparison.Ordinal);
        Diagnostic? gained = ChamferCheck(block, filled, [outer], 1);
        Assert.NotNull(gained);
        Assert.EndsWith("a chamfer of these lengths on these edges can only take from it.", gained!.Message, StringComparison.Ordinal);
    }

    // The right results pass: the rounds apart, each alone, and chamfers; and a loss within the margin (1e-4 of the volume, 6
    // here, the measure's own doubt on fitted faces) passes as it did
    [Fact]
    public void Right_results_on_concave_edges_pass()
    {
        Shape part = WithBoss(Plate(), 0);
        Edge[] edges = [.. Floor(part), Circle(part, 3)];
        Shape made = part.Fillet(edges, 1).Value.Shape;
        double q = 1 - Math.PI / 4;
        Assert.Equal(Volume(part) + 128 * q - 4 * (5.0 / 3 - Math.PI / 2) + 2 * Math.PI * (5 * q + 5.0 / 6 - Math.PI / 4), Volume(made), 1e-6);
        Assert.Null(FilletCheck(part, made, edges, 1));
        Assert.Null(FilletCheck(part, part.Fillet(Floor(part), 1).Value.Shape, Floor(part), 1));
        Assert.Null(FilletCheck(part, part.Fillet([Circle(part, 3)], 1).Value.Shape, [Circle(part, 3)], 1));
        Assert.Null(ChamferCheck(part, part.Chamfer(edges, 1).Value.Shape, edges, 1));

        // Unchanged, or less by a block of 4: within the margin
        Assert.Null(FilletCheck(part, part, edges, 1));
        Shape nicked = part.Cut(Primitives.Box(new Point3D(40, 40, 6), new Point3D(42, 42, 7)).Value.Shape).Value.Shape;
        Assert.Null(FilletCheck(part, nicked, edges, 1));
        // And less by 8, past it
        Shape notched = part.Cut(Primitives.Box(new Point3D(40, 40, 6), new Point3D(42, 42, 8)).Value.Shape).Value.Shape;
        Assert.NotNull(FilletCheck(part, notched, edges, 1));
    }

    // The other way: convex edges only take, so a result with more than the part had is wrong, however little
    [Fact]
    public void A_gain_under_rounds_that_only_take_is_refused()
    {
        Shape part = WithBoss(Plate(), 0);
        Edge[] edges = [Circle(part, 6), At(part, 45, 0, 8), At(part, 0, 45, 8)];
        Shape made = part.Fillet(edges, 1).Value.Shape;
        Assert.True(Volume(made) < Volume(part));
        Assert.Null(FilletCheck(part, made, edges, 1));
        Assert.Null(ChamferCheck(part, part.Chamfer(edges, 1).Value.Shape, edges, 1));

        // A block of 2 x 2 x 2 more is past the margin of 6; of 2 x 2 x 1, within it
        Shape more = BooleanOperations.Fuse([part], [Primitives.Box(new Point3D(40, 40, 8), new Point3D(42, 42, 10)).Value.Shape]).Value.Shape;
        Diagnostic? problem = FilletCheck(part, more, edges, 1);
        Assert.NotNull(problem);
        Assert.Contains("a gain of 8", problem!.Message, StringComparison.Ordinal);
        Assert.EndsWith("a fillet of these radii on these edges can only take from it.", problem.Message, StringComparison.Ordinal);
        Shape little = BooleanOperations.Fuse([part], [Primitives.Box(new Point3D(40, 40, 8), new Point3D(42, 42, 9)).Value.Shape]).Value.Shape;
        Assert.Null(FilletCheck(part, little, edges, 1));

        // And what they take is held to their tubes, as before: the boss gone with its top rim's round is not (a known limit:
        // the boss's 235.6 is within the tubes of the two long edges)
        Shape plate = Plate();
        Assert.Null(FilletCheck(part, plate, edges, 1));
        // With the top rim alone at a radius of 0.1 its own tube bounds it, about 12, and the loss is refused
        Diagnostic? gone = FilletCheck(part, plate, [Circle(part, 6)], 0.1);
        Assert.NotNull(gone);
        Assert.Contains("can take at most ", gone!.Message, StringComparison.Ordinal);
    }

    // Edges of both kinds: each way is held to the tubes of its own kind
    [Fact]
    public void With_edges_of_both_kinds_each_way_has_its_own_bound()
    {
        Shape part = WithBoss(Plate(), 0);
        Edge foot = Circle(part, 3), rim = Circle(part, 6), side = At(part, 45, 0, 8);
        Shape made = part.Fillet([foot, rim], 1).Value.Shape;
        Assert.Null(FilletCheck(part, made, [foot, rim], 1));

        // The foot, concave, and a side of the plate, convex, at a radius of 0.1: the foot's tube is about 12 and the
        // side's about 33, and the margin is 6. A block of 20 more is past what the foot can add; 20 less is within what
        // the side can take, and 80 less is past it
        Edge[] both = [foot, side];
        Shape more = BooleanOperations.Fuse([part], [Primitives.Box(new Point3D(40, 40, 8), new Point3D(42, 42, 13)).Value.Shape]).Value.Shape;
        Shape less = part.Cut(Primitives.Box(new Point3D(40, 40, 3), new Point3D(42, 42, 8)).Value.Shape).Value.Shape;
        Shape least = part.Cut(Primitives.Box(new Point3D(38, 38, 3), new Point3D(42, 42, 8)).Value.Shape).Value.Shape;
        Diagnostic? gained = FilletCheck(part, more, both, 0.1);
        Assert.NotNull(gained);
        Assert.Contains("a gain of 20, and a fillet of these radii on these edges can add at most ", gained!.Message, StringComparison.Ordinal);
        Assert.Null(FilletCheck(part, less, both, 0.1));
        Diagnostic? lost = FilletCheck(part, least, both, 0.1);
        Assert.NotNull(lost);
        Assert.Contains("a loss of 80, and a fillet of these radii on these edges can take at most ", lost!.Message, StringComparison.Ordinal);
    }
}
