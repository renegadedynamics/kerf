// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Features;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Kernel.ModelingData.Tests;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// The Boolean check's distances from points to frozen shells, kept while a scope is open (decision 3046, placeholder): what
/// is read back must be the bits a fresh search gives; nothing is kept outside a scope or for a shell that isn't frozen; and
/// a search that reported isn't kept; an ended scope empties its table; and the draft prism's tries after a refused first one
/// keep them, so the hollow sphere's pockets made right again read most of them back, and a right first try keeps none.
/// </summary>
public class BooleanDistancesKeptTests
{
    private static long Bits(double value) => BitConverter.DoubleToInt64Bits(value);

    private static Shape Cut(Shape a, Shape b) => BooleanOperations.Cut([a], [b]).Value.Shape;

    // The hollow sphere of lane volchk, its window cut through both walls: one shell of spherical and planar faces
    private static Shape HollowSphere() =>
        Cut(Cut(Primitives.Sphere(10).Value.Shape, Primitives.Sphere(7).Value.Shape), Primitives.Box(new Point3D(0, -25, -3), new Point3D(25, 0, 3)).Value.Shape);

    // Points through the body's box and beyond it
    private static IEnumerable<Point3D> Grid()
    {
        for (int i = -2; i <= 2; i++)
        {
            for (int j = -2; j <= 2; j++)
            {
                for (int k = -2; k <= 2; k++)
                {
                    yield return new Point3D(5.3 * i + 0.1, 5.7 * j - 0.2, 6.1 * k + 0.3);
                }
            }
        }
    }

    // Searched for now, never read from a table
    private static double Fresh(Shell shell, Point3D point) => shell.Distance(Vertex.VertexAt(point)).Value.Value;

    [Fact]
    public void Distances_kept_in_a_scope_are_the_bits_a_fresh_search_gives()
    {
        Shell[] shells = [.. HollowSphere().SubShapes<Shell>()];
        Assert.NotEmpty(shells);
        Point3D[] points = [.. Grid()];
        using KeptDistances.Scope scope = KeptDistances.Keep();
        int searched = KeptDistances.s_searched, read = KeptDistances.s_read;
        foreach (Shell shell in shells)
        {
            foreach (Point3D point in points)
            {
                long fresh = Bits(Fresh(shell, point));
                // The first searches and keeps it, the second reads it back; the least it is proved to be too (decision 3030)
                long least = Bits(KeptDistances.Reach.Of(shell.Distance(Vertex.VertexAt(point)))!.Value.Least);
                KeptDistances.Reach searchedNow = KeptDistances.From(point, shell)!.Value, readBack = KeptDistances.From(point, shell)!.Value;
                Assert.Equal((fresh, least), (Bits(searchedNow.Found), Bits(searchedNow.Least)));
                Assert.Equal((fresh, least), (Bits(readBack.Found), Bits(readBack.Least)));
            }
        }
        Assert.Equal(shells.Length * points.Length, KeptDistances.s_searched - searched);
        Assert.Equal(shells.Length * points.Length, KeptDistances.s_read - read);
    }

    [Fact]
    public void Nothing_is_kept_outside_a_scope_nor_for_a_shell_not_frozen()
    {
        Shell shell = HollowSphere().SubShapes<Shell>().First();
        var point = new Point3D(1, 2, 3);
        long fresh = Bits(Fresh(shell, point));
        int searched = KeptDistances.s_searched, read = KeptDistances.s_read;
        Assert.Equal(fresh, Bits(KeptDistances.From(point, shell)!.Value.Found));
        Assert.Equal(fresh, Bits(KeptDistances.From(point, shell)!.Value.Found));

        // One not frozen, which an algorithm may still change, is searched for each time
        Shape open = TestCopies.ExactCopyForWrite(shell.AsShape(), out _);
        Assert.False(TestCopies.HoldsFrozen(open));
        Shell copy = open.SubShapes<Shell>().First();
        using (KeptDistances.Keep())
        {
            Assert.Equal(fresh, Bits(KeptDistances.From(point, copy)!.Value.Found));
            Assert.Equal(fresh, Bits(KeptDistances.From(point, copy)!.Value.Found));
        }
        Assert.Equal(searched, KeptDistances.s_searched);
        Assert.Equal(read, KeptDistances.s_read);
    }

    [Fact]
    public void A_scope_inside_another_keeps_in_the_outer_ones_table_and_a_moved_or_turned_shell_is_its_own()
    {
        Shell shell = HollowSphere().SubShapes<Shell>().First();
        var point = new Point3D(-4, 3, 1);
        int searched = KeptDistances.s_searched, read = KeptDistances.s_read;
        using (KeptDistances.Keep())
        {
            using (KeptDistances.Keep())
            {
                _ = KeptDistances.From(point, shell);
            }
            Assert.Equal(Bits(Fresh(shell, point)), Bits(KeptDistances.From(point, shell)!.Value.Found));
            Assert.Equal(1, KeptDistances.s_searched - searched);
            Assert.Equal(1, KeptDistances.s_read - read);

            // The same TShape moved, or reversed, is another key, searched for itself
            Shell moved = (Shell)shell.Moved(new Placement(new Transform3D().WithTranslation(new Vector3D(0.5, 0, 0))));
            Assert.Equal(Bits(Fresh(moved, point)), Bits(KeptDistances.From(point, moved)!.Value.Found));
            Shell reversed = (Shell)shell.Reversed();
            Assert.Equal(Bits(Fresh(reversed, point)), Bits(KeptDistances.From(point, reversed)!.Value.Found));
            Assert.Equal(3, KeptDistances.s_searched - searched);
        }
        // Once the scope is gone, nothing is read
        _ = KeptDistances.From(point, shell);
        Assert.Equal(3, KeptDistances.s_searched - searched);
        Assert.Equal(1, KeptDistances.s_read - read);
    }

    [Fact]
    public void A_search_that_reports_is_searched_and_reported_each_time()
    {
        // A face of a surface the box can only sample, with a hole in the middle of its range, has no finite box: the distance
        // search falls back and reports it (measurement.box-fallback), so the figure isn't kept and each ask searches again and
        // reports again, as it did before the scope (decision 3010's rule; lane fallback's review 1, from the reviewer's test)
        Face face = ValidFaceBoxSweepTests.Make(new BoxFallbackTests.HoledSurface(), (0.1, 0.9, 0.1, 0.9), -1, 0);
        Shell shell = Kerf.Engine.Topology.Builder.MakeShell([face.AsShape()]);
        var point = new Point3D(0.3, 0.2, 1.7);
        using (BoxFallbacks.Scope alone = BoxFallbacks.Watch())
        {
            _ = shell.Distance(Vertex.VertexAt(point));
            Assert.True(alone.Recorded.Count > 0, "the fixture's search reports no box fallback: the test would be vacuous");
        }

        using BoxFallbacks.Scope watch = BoxFallbacks.Watch();
        using InexactFits.Scope fits = InexactFits.Watch();
        int searched = KeptDistances.s_searched, read = KeptDistances.s_read;
        KeptDistances.Reach? first, second;
        int heardFirst, heardSecond;
        using (KeptDistances.Keep())
        {
            first = KeptDistances.From(point, shell);
            heardFirst = watch.Recorded.Count;
            // A watch counts a face once, so the second ask is heard by one of its own
            using BoxFallbacks.Scope again = BoxFallbacks.Watch();
            second = KeptDistances.From(point, shell);
            heardSecond = again.Recorded.Count;
        }
        Assert.True(heardFirst > 0, "the outer watch didn't hear the first search's report");
        Assert.True(heardSecond > 0, "the second ask wasn't reported");
        Assert.Equal(first, second);
        Assert.Equal(2, KeptDistances.s_searched - searched);
        Assert.Equal(0, KeptDistances.s_read - read);
    }

    [Fact]
    public void A_scope_ended_empties_its_own_table_and_an_inner_one_leaves_the_outers()
    {
        // An ended scope keeps its value, so a context captured inside it would keep the table; it is emptied as the scope ends
        Shell shell = HollowSphere().SubShapes<Shell>().First();
        var point = new Point3D(-4, 3, 1);
        KeptDistances.Scope outer = KeptDistances.Keep();
        using (KeptDistances.Scope inner = KeptDistances.Keep())
        {
            _ = KeptDistances.From(point, shell);
            Assert.Equal(1, inner.Count);
        }
        Assert.Equal(1, outer.Count);
        int read = KeptDistances.s_read;
        _ = KeptDistances.From(point, shell);
        Assert.Equal(1, KeptDistances.s_read - read);
        outer.Dispose();
        Assert.Equal(0, outer.Count);
    }

    [Fact]
    public void A_draft_prism_right_at_its_first_try_keeps_nothing()
    {
        // The engine's tapered boss on the cylinder's top is right, and its Boolean check measures how deep points lie: inside a
        // scope opened round it, those distances are searched for and kept. The extrusion opens its own only once the first try
        // is refused, so on its own the right first try keeps and reads none, and pays nothing for the fallback's table
        Shape body = Primitives.Cylinder(10, 20).Value.Shape;
        Face disc = ShapeFactory.FromWire(ShapeFactory.FromEdges([ShapeFactory.Circle(new Circle3D(new Frame3D(new Point3D(-6, 0, 23),
            new Direction3D(0, 0, -1)), 0.5)).Value]).Value).Value;
        Result<ShapeWithHistory<Shape>> Boss() => body.ExtrudeUntil(disc, new Face(), Angle.FromDegrees(4),
            new ExtrudeUntilOptions { Until = ExtrudeExtent.Height, AddMaterial = true, Height = 4 });

        int searched = KeptDistances.s_searched, read = KeptDistances.s_read;
        Result<ShapeWithHistory<Shape>> scoped;
        using (KeptDistances.Keep())
        {
            scoped = Boss();
        }
        Assert.True(scoped.IsSuccess, scoped.Error?.Message);
        Assert.True(KeptDistances.s_searched - searched > 0, "the first try's check measures no distance: the test would be vacuous");

        searched = KeptDistances.s_searched;
        read = KeptDistances.s_read;
        Result<ShapeWithHistory<Shape>> made = Boss();
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.False(made.Diagnostics.Any(d => d.Code == FeatureDiagnostics.HistoryIncomplete));
        Assert.Equal(Bits(scoped.Value.Shape.IntegrateVolume().Value), Bits(made.Value.Shape.IntegrateVolume().Value));
        Assert.Equal(searched, KeptDistances.s_searched);
        Assert.Equal(read, KeptDistances.s_read);
    }

    [Theory]
    [InlineData(-6.0, 6.0, false)]
    [InlineData(6.0, 6.0, true)]
    public void The_hollow_spheres_pockets_made_right_again_read_their_distances_back(double x, double y, bool up)
    {
        // The engine's cut there is refused, Kerf's own Boolean is refused, and the prism run further is right (decision 3139).
        // Kerf's Boolean and each way it is made again now fail boolean.section-edge-lost (decision 89101, placeholder) before
        // their volume checks measure a distance, so the extrusion keeps and reads none. The checks those ways made before, of
        // Kerf's Boolean as made and made again, ask the same points of the sphere and the prism, which inside the scope are
        // read back, the check saying the same as unscoped
        Shape body = HollowSphere();
        Face disc = ShapeFactory.FromWire(ShapeFactory.FromEdges([ShapeFactory.Circle(new Circle3D(new Frame3D(new Point3D(x, y, 0),
            up ? Direction3D.UnitZ : new Direction3D(0, 0, -1)), 2)).Value]).Value).Value;
        int read = KeptDistances.s_read;
        var made = body.ExtrudeUntil(disc, new Face(), Angle.FromRadians(0), new ExtrudeUntilOptions { Until = ExtrudeExtent.ThroughAll, AddMaterial = false });
        Assert.True(made.IsSuccess, made.Error?.Message);
        double expected = Cut(body, Primitives.Cylinder(2, 100, new Frame3D(new Point3D(x, y, -50), Direction3D.UnitZ)).Value.Shape).IntegrateVolume().Value;
        Assert.Equal(expected, made.Value.Shape.IntegrateVolume().Value, 1e-6 * expected);
        Assert.Equal(read, KeptDistances.s_read);

        var prism = new Kerf.Engine.Features.MakeDraftPrism(body, disc, new Face(), 0, 0, false) { ReachPastShape = true, ReachMargin = 0.1 };
        prism.PerformThruAll();
        Shape tool = prism.Prism;
        Result<ShapeWithHistory<Shape>> cut = BooleanOperations.Cut([body], [tool], new BooleanOptions { CheckResult = false });
        Assert.Equal(BooleanDiagnostics.SectionEdgeLost, cut.Error?.Code);
        Assert.True(cut.TryGetInvalid(out ShapeWithHistory<Shape>? asMade));
        string? fresh = BooleanVolumes.CheckAgain(BooleanKind.Cut, [body], [tool], asMade.Shape, 0)?.Message;
        string? kept;
        read = KeptDistances.s_read;
        using (KeptDistances.Keep())
        {
            _ = BooleanVolumes.Check(BooleanKind.Cut, [body], [tool], asMade.Shape);
            kept = BooleanVolumes.CheckAgain(BooleanKind.Cut, [body], [tool], asMade.Shape, 0)?.Message;
        }
        Assert.NotNull(fresh);
        Assert.Equal(fresh, kept);
        Assert.True(KeptDistances.s_read - read > 500, $"{KeptDistances.s_read - read} distances read back");
    }
}
