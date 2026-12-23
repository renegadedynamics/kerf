// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Approximation;
using Kerf.Engine.Geometry.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;
using Xunit.Abstractions;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// Decision 98601: the public figure of an edge's distance from its faces. Both sides: a Boolean's fitted section edges are
/// proved within their tolerances (never under an independent dense measure); an edge whose tolerance is lowered under its
/// distance is refuted (at least, the tolerance understated); a surface of revolution's edges are proved (lane BPE2); an
/// edge the proof doesn't model is measured densely; a
/// degenerated edge and an edge with no face give none.
/// </summary>
public class EdgeFiguresTests(ITestOutputHelper output)
{
    private static Frame3D At(double x, double y, double z, double dx, double dy, double dz) =>
        new(new Point3D(x, y, z), new Direction3D(dx, dy, dz));

    private static Shape Crossed()
    {
        Shape a = Solid.Cylinder(5, 20, At(0, 0, -10, 0, 0, 1)).Value.Shape;
        Shape b = Solid.Cylinder(3, 20, At(1.3, -10, 0.4, 0, 1, 0)).Value.Shape;
        return BooleanOperations.Fuse([a], [b]).Value.Shape;
    }

    private static List<(Edge Edge, List<Face> Faces)> EdgesAndFaces(Shape shape)
    {
        var all = new List<(Edge, List<Face>)>();
        foreach (Edge edge in shape.SubShapes<Edge>())
        {
            if (all.Any(x => x.Item1.IsSame(edge)))
            {
                continue;
            }

            all.Add((edge, shape.SubShapes<Face>().Where(f => f.SubShapes<Edge>().Any(e => e.IsSame(edge))).ToList()));
        }

        return all;
    }

    // The independent dense measure of the largest |C(t) − S(c(t))|, every knot span, peaks refined (decision 97001)
    private static double Dense(Edge edge, Face face)
    {
        Curve3D curve = Tool.Curve(edge, out double first, out double last)!;
        Curve2D onFace = Tool.CurveOnSurface(edge, face, out double f2, out double l2)!;
        return SameParameterDeviation.Of(new CurveAdaptor(curve, first, last), new CurveAdaptor2D(onFace, f2, l2),
                                         new SurfaceAdaptor(Tool.Surface(face)!), first, last);
    }

    [Fact]
    public void A_Booleans_edges_are_proved_within_their_tolerances_and_never_under_a_dense_measure()
    {
        int proved = 0;
        foreach (var (edge, faces) in EdgesAndFaces(Crossed()))
        {
            EdgeFigure figure = EdgeFigures.Of(edge, faces).Value;
            if (Tool.Degenerated(edge))
            {
                Assert.False(figure.Distance.IsStated);
                Assert.NotNull(figure.Reason);
                continue;
            }

            output.WriteLine($"{figure.Distance} tol {figure.Tolerance:G6} {figure.Reason}");
            Assert.False(figure.IsUnderstated);
            if (figure.Distance.Basis != FigureBasis.Proved)
            {
                continue;
            }

            proved++;
            Assert.True(figure.Distance.Value <= figure.Tolerance);
            foreach (Face face in faces)
            {
                Assert.True(Dense(edge, face) <= figure.Distance.Value);
            }
        }

        Assert.True(proved > 0);
    }

    [Fact]
    public void An_edge_whose_tolerance_is_lowered_under_its_distance_is_refuted_loudly_and_one_left_alone_is_not()
    {
        Shape shape = Crossed();
        var (edge, faces) = EdgesAndFaces(shape)
            .Where(x => Tool.Curve(x.Edge, out _, out _) is BSplineCurve3D)
            .MaxBy(x => x.Faces.Max(f => Dense(x.Edge, f)));
        double measured = faces.Max(f => Dense(edge, f));
        Assert.True(measured > 1e-10, $"a fitted section edge lies {measured:G3} from its faces");
        Assert.False(EdgeFigures.Of(edge, faces).Value.IsUnderstated);
        // The same curves made again into a new edge whose stated tolerance is a thousandth of its distance, as a producer
        // that understated would leave it (the public factory refuses that: construction.curves-apart)
        Curve3D curve = Tool.Curve(edge, out double first, out double last)!;
        var builder = new BrepBuilder();
        Edge lying = default;
        builder.MakeEdge(ref lying, curve, measured / 1000);
        foreach (Face face in faces)
        {
            builder.UpdateEdge(lying, Tool.CurveOnSurface(edge, face, out _, out _), face, measured / 1000);
        }

        builder.Range(lying, first, last);
        builder.SameParameter(lying, true);
        builder.SameRange(lying, true);
        edge = lying;
        EdgeFigure refuted = EdgeFigures.Of(edge, faces).Value;
        output.WriteLine($"{refuted.Distance} tol {refuted.Tolerance:G6}");
        Assert.True(refuted.IsUnderstated);
        Assert.Equal(FigureBasis.AtLeast, refuted.Distance.Basis);
        // The witness is a distance proved reached: never more than the true largest
        Assert.True(refuted.Distance.Value <= measured * (1 + 1e-6));
    }

    [Fact]
    public void A_surface_of_revolutions_edges_are_proved()
    {
        // A surface of revolution (a revolved Bézier), Unsupported before lane BPE2 (decision 98901), now modelled: every
        // edge with a stated figure is Proved within its tolerance, or Unproved at rounding (Measured, its reason saying so)
        Edge bow = ShapeFactory.FromCurve(new BezierCurve3D([new Point3D(5, 0, 0), new Point3D(7, 0, 2), new Point3D(5, 0, 4)])).Value;
        Shape revolved = bow.Revolve(new Axis3D(Point3D.Origin, Direction3D.UnitZ)).Value.Shape;
        int proved = 0;
        foreach (var (edge, faces) in EdgesAndFaces(revolved))
        {
            EdgeFigure figure = EdgeFigures.Of(edge, faces).Value;
            if (!figure.Distance.IsStated)
            {
                continue;
            }

            output.WriteLine($"{figure.Distance} tol {figure.Tolerance:G6} {figure.Reason}");
            Assert.False(figure.IsUnderstated);
            Assert.DoesNotContain("not modelled", figure.Reason ?? "", StringComparison.Ordinal);
            if (figure.Distance.Basis == FigureBasis.Proved)
            {
                proved++;
                Assert.True(figure.Distance.Value <= figure.Tolerance);
            }
            else
            {
                Assert.Equal(FigureBasis.Measured, figure.Distance.Basis);
                Assert.Contains("rounding", figure.Reason ?? "", StringComparison.Ordinal);
            }
        }

        Assert.True(proved > 0);
    }

    [Fact]
    public void An_edge_the_proof_doesnt_model_is_measured_densely_and_no_face_gives_none()
    {
        // An offset of an extrusion of an offset curve would need the curve's second derivative: not modelled (decision
        // 98903), so its edges are measured densely, with the reason
        var profile = new OffsetCurve3D(new BezierCurve3D([new Point3D(0, 0, 0), new Point3D(2, 1, 0), new Point3D(4, -1, 0), new Point3D(6, 0, 0)]),
                                        0.3, Direction3D.UnitZ);
        var surface = new OffsetSurface(new ExtrusionSurface(profile, Direction3D.UnitZ), 0.2);
        Shape face = new Kerf.Engine.Construction.Api.MakeFace(surface, 0.1, 0.9, 0, 3, 1e-7).Face();
        int measured = 0;
        foreach (var (edge, faces) in EdgesAndFaces(face))
        {
            EdgeFigure figure = EdgeFigures.Of(edge, faces).Value;
            if (!figure.Distance.IsStated)
            {
                continue;
            }

            output.WriteLine($"{figure.Distance} tol {figure.Tolerance:G6} {figure.Reason}");
            Assert.False(figure.IsUnderstated);
            if (figure.Distance.Basis == FigureBasis.Measured)
            {
                measured++;
                Assert.NotNull(figure.Reason);
            }
        }

        Assert.True(measured > 0);
        Edge line = ShapeFactory.Line(Point3D.Origin, new Point3D(1, 0, 0)).Value;
        EdgeFigure none = EdgeFigures.Of(line, []).Value;
        Assert.False(none.Distance.IsStated);
        Assert.False(none.IsUnderstated);
        Assert.Equal("no face", none.Reason);
        Assert.ThrowsAny<ArgumentOutOfRangeException>(() => EdgeFigures.Of(line, [], 0));
    }

    // Decision 99304: a cancel that falls while a figure is made is heard, never a figure returned: every call either throws
    // or gives the figure an uncancelled call gives
    [Fact]
    public void A_cancel_while_a_figure_is_made_throws_and_never_leaves_another_figure()
    {
        Shape shape = Crossed();
        var all = EdgesAndFaces(shape);
        var whole = all.Select(x => EdgeFigures.Of(x.Edge, x.Faces).Value.Distance).ToList();
        using (var cancelled = new CancellationTokenSource())
        {
            cancelled.Cancel();
            using (Cancellation.Use(cancelled.Token))
            {
                Assert.ThrowsAny<OperationCanceledException>(() => EdgeFigures.Of(all[0].Edge, all[0].Faces));
            }
        }

        int thrown = 0, returned = 0;
        for (int round = 0; round < 60; round++)
        {
            for (int i = 0; i < all.Count; i++)
            {
                using var source = new CancellationTokenSource();
                // The source's own timer: one of ours could fire after the source was disposed, and took the test host down
                source.CancelAfter((round * 7 + i) % 5);
                try
                {
                    using (Cancellation.Use(source.Token))
                    {
                        Figure figure = EdgeFigures.Of(all[i].Edge, all[i].Faces).Value.Distance;
                        Assert.Equal(whole[i], figure);
                        returned++;
                    }
                }
                catch (OperationCanceledException)
                {
                    thrown++;
                }
            }
        }

        output.WriteLine($"{thrown} calls cancelled, {returned} finished");
        Assert.True(thrown > 0, "no cancel fell while a figure was made");
    }

    // Lane HMV (decision 99802): many edges at once, side by side, give each edge's figure exactly as one at a time does, in
    // the edges' order, on one thread or many; a cancel stops it loud; the lists are checked
    [Fact]
    public void Many_edges_side_by_side_give_the_same_figures_on_any_number_of_threads()
    {
        var all = EdgesAndFaces(Crossed());
        // twice over, so the loop runs side by side (from eight edges) and an edge met twice gives the same figure twice
        var pairs = all.Concat(all).ToList();
        Edge[] edges = [.. pairs.Select(p => p.Edge)];
        IReadOnlyList<Face>[] faces = [.. pairs.Select(p => (IReadOnlyList<Face>)p.Faces)];
        EdgeFigure[] one = [.. pairs.Select(p => EdgeFigures.Of(p.Edge, p.Faces).Value)];
        System.Collections.Immutable.ImmutableArray<Result<EdgeFigure>> serial, parallel, two;
        using (Kerf.Engine.Foundation.OsdParallel.ForceSerialScope())
        {
            serial = EdgeFigures.Of(edges, faces);
        }
        using (Kerf.Engine.Foundation.OsdParallel.MaxDegreeOfParallelismScope(2))
        {
            two = EdgeFigures.Of(edges, faces);
        }
        parallel = EdgeFigures.Of(edges, faces);
        Assert.Equal(edges.Length, parallel.Length);
        for (int i = 0; i < edges.Length; i++)
        {
            foreach (var made in new[] { serial[i], two[i], parallel[i] })
            {
                EdgeFigure figure = made.Value;
                Assert.True(figure.Edge.IsSame(edges[i]));
                Assert.Equal(one[i].Distance.Basis, figure.Distance.Basis);
                Assert.Equal(one[i].Distance.Value, figure.Distance.Value);
                Assert.Equal(one[i].Tolerance, figure.Tolerance);
                Assert.Equal(one[i].Reason, figure.Reason);
            }
        }
        output.WriteLine($"{edges.Length} figures, {one.Count(f => f.Distance.Basis == FigureBasis.Proved)} proved");

        using (var cancel = new CancellationTokenSource())
        {
            cancel.Cancel();
            using (Cancellation.Use(cancel.Token))
            {
                Assert.ThrowsAny<OperationCanceledException>(() => EdgeFigures.Of(edges, faces));
            }
        }
        Assert.ThrowsAny<ArgumentException>(() => EdgeFigures.Of(edges, faces[1..]));
        Assert.ThrowsAny<ArgumentNullException>(() => EdgeFigures.Of(edges, [.. faces[..^1], null!]));
        Assert.ThrowsAny<ArgumentOutOfRangeException>(() => EdgeFigures.Of(edges, faces, 0));
        Assert.Empty(EdgeFigures.Of([], []));
    }

    // Many callers at once, from inside a caller's own Parallel.For (so the pool is busy with the callers themselves): each
    // gets the figures one edge at a time gives, a cancelled caller stops, and its cancel stops no other
    [Fact]
    public void Many_edges_side_by_side_inside_a_parallel_loop_keep_their_figures_and_each_callers_own_cancel()
    {
        var pairs = EdgesAndFaces(Crossed());
        pairs = [.. pairs, .. pairs];
        Edge[] edges = [.. pairs.Select(p => p.Edge)];
        IReadOnlyList<Face>[] faces = [.. pairs.Select(p => (IReadOnlyList<Face>)p.Faces)];
        EdgeFigure[] one = [.. pairs.Select(p => EdgeFigures.Of(p.Edge, p.Faces).Value)];
        int callers = 4 * Environment.ProcessorCount;
        var made = new System.Collections.Immutable.ImmutableArray<Result<EdgeFigure>>[callers];
        var stopped = new bool[callers];
        System.Threading.Tasks.Parallel.For(0, callers, c =>
        {
            using var cancel = new CancellationTokenSource();
            if (c % 3 == 1)
            {
                cancel.Cancel();
            }
            using (Cancellation.Use(cancel.Token))
            {
                try
                {
                    made[c] = EdgeFigures.Of(edges, faces);
                }
                catch (OperationCanceledException)
                {
                    stopped[c] = true;
                }
            }
        });
        for (int c = 0; c < callers; c++)
        {
            Assert.Equal(c % 3 == 1, stopped[c]);
            if (stopped[c])
            {
                Assert.True(made[c].IsDefault);
                continue;
            }
            for (int i = 0; i < edges.Length; i++)
            {
                EdgeFigure figure = made[c][i].Value;
                Assert.Equal(one[i].Distance.Basis, figure.Distance.Basis);
                Assert.Equal(one[i].Distance.Value, figure.Distance.Value);
                Assert.Equal(one[i].Reason, figure.Reason);
            }
        }
    }

    // Cancelled part way (by the reading of one edge's faces, so on whichever thread took it), the loop stops: the cancel
    // comes out as itself, not wrapped, and the edges not yet taken are left. A time limit comes out as its own exception
    [Fact]
    public void A_cancel_part_way_through_many_edges_comes_out_as_itself()
    {
        var some = EdgesAndFaces(Crossed());
        var pairs = Enumerable.Repeat(some, 1 + 2000 / some.Count).SelectMany(p => p).ToList();
        Edge[] edges = [.. pairs.Select(p => p.Edge)];
        using var cancel = new CancellationTokenSource();
        int read = 0;
        IReadOnlyList<Face>[] faces = [.. pairs.Select((p, i) => new HeardFaces(p.Faces, () =>
        {
            Interlocked.Increment(ref read);
            if (i == 5)
            {
                cancel.Cancel();
            }
        }))];
        using (Cancellation.Use(cancel.Token))
        {
            Assert.ThrowsAny<OperationCanceledException>(() => EdgeFigures.Of(edges, faces));
        }
        output.WriteLine($"{read} of {edges.Length} edges begun");
        Assert.InRange(read, 1, edges.Length - 1);
        using (Cancellation.Within(TimeSpan.FromTicks(1)))
        {
            Assert.Throws<TimeLimitExceededException>(() => EdgeFigures.Of(edges, faces));
        }
    }

    // A list of faces that says when it is read
    private sealed class HeardFaces(IReadOnlyList<Face> faces, Action heard) : IReadOnlyList<Face>
    {
        public int Count => faces.Count;

        public Face this[int index] => faces[index];

        public IEnumerator<Face> GetEnumerator()
        {
            heard();
            return faces.GetEnumerator();
        }

        System.Collections.IEnumerator System.Collections.IEnumerable.GetEnumerator() => GetEnumerator();
    }
}
