// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Reflection;
using Kerf.Engine.Healing.Analysis;
using Kerf.Engine.Healing.Extend;
using Kerf.Engine.Healing.Fixes;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;
using Xunit.Abstractions;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// Decision 88501: the distances between an edge's 3D curve and its curves on surfaces kept during a healing are, to the bit,
/// those worked out afresh, whatever is changed in place on the edge or the face between two questions, and a healing that
/// keeps them gives what one keeping none gives.
/// </summary>
public class KeptDeviationsTests(ITestOutputHelper output)
{
    private static NCollection_Array1<T> A<T>(params T[] values) => NCollection_Array1<T>.From(values);

    // A curve on the plane z = 0 from (0, 0) to (2, 0) with a hump of the height given
    private static BSplineCurve2D Humped(double height)
        => new(A(new Point2D(0, 0), new Point2D(1, height), new Point2D(2, 0)), A(0.0, 2.0), A(3, 3), 2);

    // A straight edge on two planes, its curve on each with a hump
    private static (Edge Edge, Face Face, Face Other) Humps()
    {
        var builder = new BrepBuilder();
        Face face = new(), other = new();
        builder.MakeFace(ref face, new PlaneSurface(CoordinateSystem.World), 1e-7);
        builder.MakeFace(ref other, new PlaneSurface(new CoordinateSystem(new Point3D(0, 0, 0), new Direction3D(0, 1, 0), new Direction3D(1, 0, 0))), 1e-7);
        Edge edge = new();
        builder.MakeEdge(ref edge, new LineCurve3D(new Point3D(0, 0, 0), new Direction3D(1, 0, 0)), 1e-7);
        Vertex v1 = new(), v2 = new();
        builder.MakeVertex(ref v1, new Point3D(0, 0, 0), 1e-7);
        builder.MakeVertex(ref v2, new Point3D(2, 0, 0), 1e-7);
        builder.Add(edge, v1.Oriented(Orientation.Forward));
        builder.Add(edge, v2.Oriented(Orientation.Reversed));
        builder.UpdateEdge(edge, Humped(0.01), face, 1e-7);
        builder.UpdateEdge(edge, Humped(0.03), other, 1e-7);
        builder.Range(edge, 0, 2);
        return (edge, face, other);
    }

    private static long Bits(double value) => BitConverter.DoubleToInt64Bits(value);

    // Everything the two figures say of the edge: on the face, on the other and on all
    private static List<string> Figures(Edge edge, Face face, Face other)
    {
        var said = new List<string>();
        foreach (Face f in new[] { face, other, new Face() })
        {
            said.Add($"{Bits(EdgeAnalysis.MeasuredSameParameterDeviation(edge, f, out bool past)):x} {past}");
            foreach (int points in new[] { 23, 7 })
            {
                var analysis = new EdgeAnalysis();
                double most = 0;
                bool isOver = analysis.CheckSameParameter(edge, f, ref most, points);
                said.Add($"{Bits(most):x} {isOver} {string.Join(' ', Enum.GetValues<ExtendStatus>().Select(analysis.Status))}");
            }
        }
        return said;
    }

    // Asked twice, the second time read back; and the same as with no scope open
    private static void AssertFresh(Edge edge, Face face, Face other, string after)
    {
        List<string> kept = Figures(edge, face, other);
        KeptDeviations.Table table = KeptDeviations.Current!;
        long read = table.Read;
        List<string> again = Figures(edge, face, other);
        Assert.True(table.Read > read, after);
        List<string>? afresh = null;
        using (ExecutionContext.SuppressFlow())
        {
            var thread = new Thread(() =>
            {
                Assert.Null(KeptDeviations.Current);
                afresh = Figures(edge, face, other);
            });
            thread.Start();
            thread.Join();
        }
        Assert.Equal(afresh, kept);
        Assert.Equal(afresh, again);
    }

    [Fact]
    public void A_figure_is_never_stale_after_a_change_in_place()
    {
        (Edge edge, Face face, Face other) = Humps();
        var builder = new BrepBuilder();
        using KeptDeviations.Scope scope = KeptDeviations.Keep();
        AssertFresh(edge, face, other, "as made");
        double before = EdgeAnalysis.MeasuredSameParameterDeviation(edge, new Face());

        builder.UpdateEdge(edge, Humped(0.05), face, 1e-7);
        AssertFresh(edge, face, other, "another curve on a face");
        Assert.True(EdgeAnalysis.MeasuredSameParameterDeviation(edge, new Face()) > before);
        builder.Range(edge, 0, 1.25);
        AssertFresh(edge, face, other, "another range");
        builder.Range(edge, face, 0, 1.5);
        AssertFresh(edge, face, other, "another range on a face");
        builder.SameParameter(edge, false);
        AssertFresh(edge, face, other, "not SameParameter");
        builder.SameParameter(edge, true);
        builder.UpdateEdge(edge, 0.5);
        AssertFresh(edge, face, other, "another tolerance");
        builder.UpdateEdge(edge, new LineCurve3D(new Point3D(0, 0.001, 0), new Direction3D(1, 0, 0)), 1e-7);
        builder.Range(edge, 0, 2);
        AssertFresh(edge, face, other, "another 3D curve");
        builder.UpdateEdge(edge, new LineCurve3D(new Point3D(0, 0, 0), new Direction3D(1, 0, 0)),
                           new Placement(new Transform3D().WithTranslation(new Vector3D(0, 0, 0.002))), 1e-7);
        AssertFresh(edge, face, other, "the 3D curve placed");
        var away = new Placement(new Transform3D().WithTranslation(new Vector3D(0, 3, 0)));
        AssertFresh(ShapeCasts.Edge(edge.Located(away)), ShapeCasts.Face(face.Located(away)), other, "both placed");
        AssertFresh(edge, ShapeCasts.Face(face.Located(away)), other, "the face placed: the edge's projection on it");
        // Another surface on the face, which then holds no curve of the edge: its projection
        builder.UpdateFace(face, new PlaneSurface(new CoordinateSystem(new Point3D(0, 0, 0.25), new Direction3D(0, 0, 1))), new Placement(), 1e-7);
        AssertFresh(edge, face, other, "another surface");
    }

    // An assembly's part placed thousands of times (OCCT's corpus has such BREP files): one measure for them all, scaled as
    // each placement scales; and keys that differ by their placements alone, the sampled figure's, spread by their hash
    [Fact]
    public void An_edge_placed_many_times_is_measured_once()
    {
        (Edge edge, Face face, Face other) = Humps();
        using KeptDeviations.Scope scope = KeptDeviations.Keep();
        KeptDeviations.Table table = KeptDeviations.Current!;
        double measured = EdgeAnalysis.MeasuredSameParameterDeviation(edge, face);
        Assert.Equal(1, table.Count);
        var hashes = new HashSet<int>();
        Curve3D line = Tool.Curve(edge, out _, out _)!;
        for (int i = 1; i <= 2000; i++)
        {
            var away = new Placement(new Transform3D().WithTranslation(new Vector3D(i, 0, 0)));
            Assert.Equal(Bits(measured), Bits(EdgeAnalysis.MeasuredSameParameterDeviation(ShapeCasts.Edge(edge.Located(away)), ShapeCasts.Face(face.Located(away)))));
            hashes.Add(new KeptDeviations.Key(0, line, away, 0, 2, null, 0, 2, Tool.Surface(face)!, away).GetHashCode());
        }
        Assert.Equal(1, table.Count);
        Assert.Equal(2000, table.Read);
        Assert.True(hashes.Count > 1990);

        var twice = new Placement(new Transform3D().WithScale(new Point3D(0, 0, 0), 2));
        Shape scaledEdge = edge, scaledFace = face;
        scaledEdge.Location(twice, false);
        scaledFace.Location(twice, false);
        Assert.Equal(Bits(2 * measured), Bits(EdgeAnalysis.MeasuredSameParameterDeviation(ShapeCasts.Edge(scaledEdge), ShapeCasts.Face(scaledFace))));
        AssertFresh(ShapeCasts.Edge(scaledEdge), ShapeCasts.Face(scaledFace), other, "scaled");
    }

    [Fact]
    public void Nothing_is_kept_of_geometry_that_can_change()
    {
        var line = new LineCurve3D(new Point3D(0, 0, 0), new Direction3D(1, 0, 0));
        Curve2D onPlane = Humped(0.01);
        var plane = new PlaneSurface(CoordinateSystem.World);
        var table = new KeptDeviations.Table(2);
        KeptDeviations.Key Key(double last) => new(KeptDeviations.Key.Measure, line, default, 0, last, onPlane, 0, 2, plane, default);
        foreach (Action freeze in new Action[] { line.Freeze, onPlane.Freeze, plane.Freeze })
        {
            table.Add(Key(2), 1, false);
            Assert.Equal(0, table.Count);
            Assert.False(table.TryGet(Key(2), out _, out _));
            freeze();
        }
        table.Add(Key(2), 1, true);
        Assert.True(table.TryGet(Key(2), out double value, out bool flag) && value == 1 && flag);
        // Only the same numbers to the bit, and no more than the table holds
        Assert.False(table.TryGet(Key(Math.BitIncrement(2.0)), out _, out _));
        table.Add(Key(3), 3, false);
        table.Add(Key(4), 4, false);
        Assert.Equal(2, table.Count);
        Assert.False(table.TryGet(Key(4), out _, out _));
        table.Add(new(KeptDeviations.Key.Measure, line, default, 0, 5, null, 0, 5, plane, default), 5, false);
        Assert.Equal(2, table.Count);
    }

    [Fact]
    public void A_scope_inside_another_uses_its_table_and_the_table_goes_with_the_scope()
    {
        Assert.Null(KeptDeviations.Current);
        using (KeptDeviations.Scope outer = KeptDeviations.Keep())
        {
            KeptDeviations.Table table = KeptDeviations.Current!;
            using (KeptDeviations.Scope inner = KeptDeviations.Keep())
            {
                Assert.Same(table, KeptDeviations.Current);
            }
            Assert.Same(table, KeptDeviations.Current);
        }
        Assert.Null(KeptDeviations.Current);
    }

    // Work started inside a healing or a read (a timer or a task a progress callback starts) captures its execution context
    // and can outlive it: the geometry the figures are kept by mustn't live as long as that work (KeptDistances empties its
    // table for this; review of HSP)
    [Fact]
    public void A_context_captured_inside_a_scope_does_not_hold_the_geometry_after_it()
    {
        ExecutionContext context = CapturedInScope(out WeakReference curve);
        GC.Collect();
        GC.WaitForPendingFinalizers();
        GC.Collect();
        bool isHeld = curve.IsAlive;
        GC.KeepAlive(context);
        Assert.False(isHeld, "the kept distances hold the edge's curve after their scope ended");
    }

    [System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.NoInlining)]
    private static ExecutionContext CapturedInScope(out WeakReference curve)
    {
        (Edge edge, Face face, _) = Humps();
        using KeptDeviations.Scope scope = KeptDeviations.Keep();
        EdgeAnalysis.MeasuredSameParameterDeviation(edge, face);
        Assert.Equal(1, KeptDeviations.Current!.Count);
        curve = new WeakReference(Tool.Curve(edge, out _, out _));
        return ExecutionContext.Capture()!;
    }

    [Fact]
    public void Threads_asking_at_once_read_the_same_bits()
    {
        (Edge edge, Face face, Face other) = Humps();
        List<string> afresh = Figures(edge, face, other);
        for (int round = 0; round < 20; round++)
        {
            using KeptDeviations.Scope scope = KeptDeviations.Keep();
            var said = new List<string>[16];
            Parallel.For(0, said.Length, i => said[i] = Figures(edge, face, other));
            Assert.All(said, s => Assert.Equal(afresh, s));
            Assert.True(KeptDeviations.Current!.Read > 0);
        }
    }

    // The healing with its figures kept against the healing keeping none, on shapes of OCCT's healing corpus
    [Theory]
    [InlineData("BoxAndConeFS.rle")]
    [InlineData("aaa.rle")]
    public void A_healing_gives_what_one_that_keeps_nothing_gives(string name)
    {
        string data = typeof(KeptDeviationsTests).Assembly.GetCustomAttributes<AssemblyMetadataAttribute>()
                                                 .Single(a => a.Key == "OcctTestDataDir").Value.InThisCheckout()!;
        string path = Path.Combine(data, "brep", name);
        Assert.True(BrepTools.Read(out Shape shape, path), path);
        shape.TShape()!.FreezeGraph();
        string none = Healed(shape, 0, out long readOfNone), kept = Healed(shape, KeptDeviations.Most, out long read);
        output.WriteLine($"{name}: {read} figures read back");
        Assert.Equal(0, readOfNone);
        Assert.True(read > 0);
        Assert.Equal(none, kept);
    }

    private static string Healed(Shape shape, int most, out long read)
    {
        using KeptDeviations.Scope scope = KeptDeviations.Keep(most);
        var fixer = new ShapeFixer(shape);
        bool isDone = fixer.Perform();
        read = KeptDeviations.Current!.Read;
        Shape healed = fixer.Shape();
        var text = new StringWriter();
        text.WriteLine($"{isDone} {string.Join(' ', Enum.GetValues<ExtendStatus>().Select(fixer.Status))}");
        BrepTools.Write(healed, text);
        for (var it = new Explorer(healed, ShapeKind.Edge); it.More(); it.Next())
        {
            Edge edge = ShapeCasts.Edge(it.Current());
            text.WriteLine($"{Bits(Tool.Tolerance(edge)):x} {Tool.SameParameter(edge)}");
        }
        for (var it = new Explorer(healed, ShapeKind.Vertex); it.More(); it.Next())
        {
            text.WriteLine($"{Bits(Tool.Tolerance(ShapeCasts.Vertex(it.Current()))):x}");
        }
        return text.ToString();
    }
}
