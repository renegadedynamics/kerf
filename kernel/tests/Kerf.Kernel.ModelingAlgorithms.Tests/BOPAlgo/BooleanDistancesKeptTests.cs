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
/// The Boolean check's distances from points to frozen shells, kept while a scope is open (decision 58001, placeholder): what
/// is read back must be the bits a fresh search gives; nothing is kept outside a scope or for a shell that isn't frozen; and
/// the draft prism's tries after a refused first one keep them, so the hollow sphere's pockets made right again read most of
/// them back, and a right first try keeps none.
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
                // The first searches and keeps it, the second reads it back
                Assert.Equal(fresh, Bits(KeptDistances.From(point, shell)!.Value));
                Assert.Equal(fresh, Bits(KeptDistances.From(point, shell)!.Value));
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
        Assert.Equal(fresh, Bits(KeptDistances.From(point, shell)!.Value));
        Assert.Equal(fresh, Bits(KeptDistances.From(point, shell)!.Value));

        // One not frozen, which an algorithm may still change, is searched for each time
        Shape open = TestCopies.ExactCopyForWrite(shell.AsShape(), out _);
        Assert.False(TestCopies.HoldsFrozen(open));
        Shell copy = open.SubShapes<Shell>().First();
        using (KeptDistances.Keep())
        {
            Assert.Equal(fresh, Bits(KeptDistances.From(point, copy)!.Value));
            Assert.Equal(fresh, Bits(KeptDistances.From(point, copy)!.Value));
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
            Assert.Equal(Bits(Fresh(shell, point)), Bits(KeptDistances.From(point, shell)!.Value));
            Assert.Equal(1, KeptDistances.s_searched - searched);
            Assert.Equal(1, KeptDistances.s_read - read);

            // The same TShape moved, or reversed, is another key, searched for itself
            Shell moved = (Shell)shell.Moved(new Placement(new Transform3D().WithTranslation(new Vector3D(0.5, 0, 0))));
            Assert.Equal(Bits(Fresh(moved, point)), Bits(KeptDistances.From(point, moved)!.Value));
            Shell reversed = (Shell)shell.Reversed();
            Assert.Equal(Bits(Fresh(reversed, point)), Bits(KeptDistances.From(point, reversed)!.Value));
            Assert.Equal(3, KeptDistances.s_searched - searched);
        }
        // Once the scope is gone, nothing is read
        _ = KeptDistances.From(point, shell);
        Assert.Equal(3, KeptDistances.s_searched - searched);
        Assert.Equal(1, KeptDistances.s_read - read);
    }

    [Fact]
    public void A_draft_prism_right_at_its_first_try_keeps_nothing()
    {
        // The engine's pocket through the hollow sphere at (5, 0, 12) is right: its one check searches as before, and no
        // distance is kept or read, so the right first try pays nothing for the fallback's table
        Shape body = HollowSphere();
        Face disc = ShapeFactory.FromWire(ShapeFactory.FromEdges([ShapeFactory.Circle(new Circle3D(new Frame3D(new Point3D(5, 0, 12),
            new Direction3D(0, 0, -1)), 1.5)).Value]).Value).Value;
        int searched = KeptDistances.s_searched, read = KeptDistances.s_read;
        var made = body.ExtrudeUntil(disc, new Face(), Angle.FromRadians(0), new ExtrudeUntilOptions { Until = ExtrudeExtent.ThroughAll, AddMaterial = false });
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.False(made.Diagnostics.Any(d => d.Code == FeatureDiagnostics.HistoryIncomplete));
        Assert.Equal(searched, KeptDistances.s_searched);
        Assert.Equal(read, KeptDistances.s_read);
    }

    [Theory]
    [InlineData(-6.0, 6.0, false)]
    [InlineData(6.0, 6.0, true)]
    public void The_hollow_spheres_pockets_made_right_again_read_their_distances_back(double x, double y, bool up)
    {
        // The engine's cut there is refused, Kerf's own Boolean is made seven ways and refused each, and the prism run further
        // is right (decision 43002): every check asks the same points of the sphere and the prism, which are read back
        Shape body = HollowSphere();
        Face disc = ShapeFactory.FromWire(ShapeFactory.FromEdges([ShapeFactory.Circle(new Circle3D(new Frame3D(new Point3D(x, y, 0),
            up ? Direction3D.UnitZ : new Direction3D(0, 0, -1)), 2)).Value]).Value).Value;
        int read = KeptDistances.s_read;
        var made = body.ExtrudeUntil(disc, new Face(), Angle.FromRadians(0), new ExtrudeUntilOptions { Until = ExtrudeExtent.ThroughAll, AddMaterial = false });
        Assert.True(made.IsSuccess, made.Error?.Message);
        double expected = Cut(body, Primitives.Cylinder(2, 100, new Frame3D(new Point3D(x, y, -50), Direction3D.UnitZ)).Value.Shape).IntegrateVolume().Value;
        Assert.Equal(expected, made.Value.Shape.IntegrateVolume().Value, 1e-6 * expected);
        Assert.True(KeptDistances.s_read - read > 1000, $"{KeptDistances.s_read - read} distances read back");
    }
}
