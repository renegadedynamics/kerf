// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Collections.Immutable;
using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Construction.Api;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepFilletAPI;

/// <summary>
/// The check that a fillet's or chamfer's edges don't cross (decision 2123; OCCT #1570), and what it costs: the pairs it
/// asks of the intersector are counted (<c>EdgeCrossings.Counting</c>), on the test's own thread, so the counts are its own.
/// </summary>
public class EdgeCrossingsTests
{
    private static Shape Read(string name)
    {
        using Stream stream = typeof(EdgeCrossingsTests).Assembly.GetManifestResourceStream($"BRepFilletAPI.Issues.{name}.brep")
                              ?? throw new InvalidOperationException(name);
        BrepTools.Read(out Shape shape, new StreamReader(stream));
        return shape;
    }

    // What the checks made by act asked, counted on this thread alone, so the counts are the test's own however the tests are run
    private static (int Checks, int Pairs, int Settled, int Intersections) Counting(Action act)
    {
        EdgeCrossings.Counts counts = EdgeCrossings.Counting(act);
        return (counts.Checks, counts.BoxPairs, counts.Settled, counts.Intersections);
    }

    [Fact]
    public void Issue_1570s_fillet_has_two_pairs_of_edges_that_run_along_each_other_and_its_input_none()
    {
        Shape solid = Read("1570");
        ImmutableArray<Edge> edges = solid.AllEdges();
        // Fitted to OCCT's 1e-4: fitted to Kerf's 1e-5 (decision 3427) the fillet has no sliver, and no crossing
        Assert.Empty(EdgeCrossings.All(solid, solid.Fillet([edges[0], edges[7]], 5.5).Value.Shape));
        var occt = new FilletOptions { CheckResult = false, Tolerances = new FilletTolerances { Approximation3D = 1e-4 } };
        Shape result = solid.Fillet([edges[0], edges[7]], 5.5, occt).Value.Shape;
        IReadOnlyList<EdgeCrossings.Crossing> crossings = EdgeCrossings.All(solid, result);
        // one pair on the ball (decision 2160), where the off-ball fillet had two
        Assert.Single(crossings);
        Assert.All(crossings, c => Assert.True(c.Along));
        Assert.All(crossings, c => Assert.False(c.Edge1.IsSame(c.Edge2)));
        // bopcheck's E/E x33 x34 and x37 x38: each pair is the two sides of a sliver where the fillets' ends meet, 4.26 long
        Assert.All(crossings, c => Assert.Equal(4.26, c.Edge1.AllVertices().Select(v => v.Point).Max(p => p.DistanceTo(c.Point)), 1));

        // The same result, asked about itself, has nothing new to check
        Assert.Null(EdgeCrossings.Problem(result, result, "The fillet's result", FilletDiagnostics.SelfIntersecting));
        Assert.Empty(EdgeCrossings.All(solid, solid));
    }

    [Fact]
    public void A_box_with_every_edge_rounded_is_settled_by_boxes_alone()
    {
        Shape box = new MakeBox(20, 20, 20).Shape();
        Shape rounded = box.Fillet(box.AllEdges(), 2.0, new FilletOptions { CheckResult = false }).Value.Shape;
        (int checks, int pairs, int settled, int intersections) = Counting(() =>
            Assert.Null(EdgeCrossings.Problem(box, rounded, "The fillet's result", FilletDiagnostics.SelfIntersecting)));
        Assert.Equal(1, checks);
        // 56 edges, all of faces the fillet made or trimmed; the pairs whose boxes meet all share a vertex, where the
        // fillets' lines meet the corners' arcs tangentially or the arcs meet at right angles: cut back and boxed apart
        Assert.True(pairs > 100, $"{pairs} pairs");
        Assert.True(settled > pairs / 2, $"{settled} of {pairs} pairs settled");
        Assert.Equal(0, intersections);

        Shape chamfered = box.Chamfer(box.AllEdges(), 2.0, new ChamferOptions { CheckResult = false }).Value.Shape;
        (_, _, _, intersections) = Counting(() =>
            Assert.Null(EdgeCrossings.Problem(box, chamfered, "The chamfer's result", FilletDiagnostics.SelfIntersecting)));
        Assert.Equal(0, intersections);
    }

    [Fact]
    public void Only_the_edges_of_faces_the_fillet_touched_are_checked()
    {
        // OCCT #1430's part, 35 faces: a fillet of four edges at 1 leaves most faces as they were, and their edges are
        // asked about only against the new ones' boxes
        Shape solid = Read("1430");
        ImmutableArray<Edge> edges = solid.AllEdges();
        Shape result = solid.Fillet([edges[91], edges[94], edges[97], edges[98]], 1.0, new FilletOptions { CheckResult = false }).Value.Shape;
        (int checks, int pairs, _, int intersections) = Counting(() =>
            Assert.Null(EdgeCrossings.Problem(solid, result, "The fillet's result", FilletDiagnostics.SelfIntersecting)));
        Assert.Equal(1, checks);
        Assert.True(pairs < 100, $"{pairs} pairs of {result.AllEdges().Length} edges");
        Assert.Equal(0, intersections);
    }

    [Fact]
    public void A_null_or_untouched_result_is_no_problem()
    {
        Shape box = new MakeBox(10, 10, 10).Shape();
        Assert.Null(EdgeCrossings.Problem(box, new Shape(), "x", FilletDiagnostics.SelfIntersecting));
        Assert.Null(EdgeCrossings.Problem(new Shape(), box, "x", FilletDiagnostics.SelfIntersecting));
        Assert.Null(EdgeCrossings.Problem(box, box, "x", FilletDiagnostics.SelfIntersecting));
    }
    // A box 104 x 64 x 42 shelled 2 thick, open at the bottom (lane FF's shell), and its outer top edges
    private static Shape Shell() =>
        Solid.Box(new Point3D(-52, -32, 0), new Point3D(52, 32, 42)).Value.Shape
            .Cut(Solid.Box(new Point3D(-50, -30, -1), new Point3D(50, 30, 40)).Value.Shape).Value.Shape;

    private static Edge[] TopEdges(Shape shell, bool loop) =>
        [.. shell.AllEdges().Where(e => e.AllVertices() is { Length: 2 } v && v.All(p => Math.Abs(p.Point.Z - 42) < 1e-9)
                                       && v.All(p => Math.Abs(Math.Abs(p.Point.Y) - 32) < 1e-9 || Math.Abs(Math.Abs(p.Point.X) - 52) < 1e-9)
                                       && (loop || v.All(p => Math.Abs(p.Point.Y - 32) < 1e-9)))];

    [Fact]
    public void A_shells_top_loop_is_settled_without_the_intersector()
    {
        // Decision 3198: each round's contact line touches the next round's cylinder at their shared corner, inside
        // it all the way there, which the exact test of a line against a cylinder settles; the cavity's edges are apart. And
        // the edge's alone
        Shape shell = Shell();
        foreach (bool loop in new[] { true, false })
        {
            Edge[] edges = TopEdges(shell, loop);
            Assert.Equal(loop ? 4 : 1, edges.Length);
            Shape rounded = shell.Fillet(edges, 5, new FilletOptions { CheckResult = false }).Value.Shape;
            EdgeCrossings.Counts counts = EdgeCrossings.Counting(() =>
                Assert.Null(EdgeCrossings.Problem(shell, rounded, "The fillet's result", FilletDiagnostics.SelfIntersecting)));
            Assert.Equal(0, counts.FaceIntersections);
        }
    }

    [Theory]
    [InlineData(7.0)]
    [InlineData(9.0)]
    public void A_round_through_the_shells_wall_is_still_found_crossing(double r)
    {
        // ChFi3d's round wider than (2 + √2) 2 runs through the cavity: the cavity's edges pass through it, lines through a
        // cylinder, which the exact test leaves to the intersector
        Shape shell = Shell();
        Shape rounded = shell.Fillet(TopEdges(shell, false), r, new FilletOptions { CheckResult = false }).Value.Shape;
        Diagnostic? found = EdgeCrossings.Problem(shell, rounded, "The fillet's result", FilletDiagnostics.SelfIntersecting);
        Assert.NotNull(found);
        Assert.Equal(FilletDiagnostics.SelfIntersecting, found!.Code);
        Assert.Contains("a face it made passes through", found.Message);
    }

    // A ring of a flange holds its holes, its hub and its bore in its box, and none is near a round of it: settled by the boxes of its pieces, with
    // no face asked of the intersector nor measured, which took 45 ms an edge (decision 88711)
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void A_flanges_round_edges_are_settled_without_asking_a_face(bool chamfer)
    {
        Shape flange = new ApiMakeCylinder(40, 8).Shape().Fuse(new ApiMakeCylinder(20, 30).Shape()).Value.Shape.Cut(new ApiMakeCylinder(12, 40).Shape()).Value.Shape;
        for (int i = 0; i < 6; i++)
        {
            Shape bolt = new ApiMakeCylinder(new Frame3D(new Point3D(30 * Math.Cos(i * Math.PI / 3), 30 * Math.Sin(i * Math.PI / 3), -1), Direction3D.UnitZ), 4, 12).Shape();
            flange = flange.Cut(bolt).Value.Shape;
        }
        Edge[] rounds = [.. flange.AllEdges().Where(static e => e.AllVertices().Select(static v => v.Point).Distinct().Count() == 1)];
        Assert.True(rounds.Length >= 16, $"{rounds.Length} round edges");
        foreach (Edge edge in rounds)
        {
            EdgeCrossings.Counts counts = EdgeCrossings.Counting(() =>
                Assert.True(chamfer ? flange.Chamfer([edge], 0.5).IsSuccess : flange.Fillet([edge], 0.5).IsSuccess));
            Assert.Equal(0, counts.FacePairs);
        }
    }

    // The box of a surface offset from a spline's is that of all of it however small the piece asked about, as in a shelled vase: halving never tells it
    // from what is inside that box. It stops at a depth and leaves the two to the intersector, where it went 2,000 calls deep and could end the program
    [Fact]
    public void Faces_whose_boxes_never_close_in_are_not_known_apart_and_need_little_stack()
    {
        BSplineCurve3D side = BSplineCurve3D.Interpolate([new Point3D(12, 0, 0), new Point3D(22, 0, 20), new Point3D(16, 0, 45), new Point3D(24, 0, 60)]).Value;
        var turned = new RevolutionSurface(side, new Axis3D(Point3D.Origin, Direction3D.UnitZ));
        turned.ParameterBounds(out double u0, out double u1, out double v0, out double v1);
        Face inner = ShapeFactory.FromSurface(new OffsetSurface(turned, 1), (new Interval(u0, u1), new Interval(v0, v1)), boundary: null).Value;
        Face outer = ShapeFactory.FromSurface(turned, (new Interval(u0, u1), new Interval(v0, v1)), boundary: null).Value;
        bool may = false;
        int deep = 0;
        var small = new Thread(() => deep = EdgeCrossings.Counting(() => may = EdgeCrossings.MayMeet(inner, outer)).TooDeep, 256 * 1024);
        small.Start();
        small.Join();
        Assert.True(may);
        Assert.Equal(1, deep);
    }
}
