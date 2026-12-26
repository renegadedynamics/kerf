// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Drawing;
using Kerf.Geometry;
using Kerf.Healing;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary><see cref="HealingOperations.MarkSmoothEdges{TShape}"/> (lane LCN of 0.14.0, decision 86406).</summary>
public class MarkSmoothEdgesTests
{
    // Two walls in one plane and a third square to them, sharing the uprights at x = 1 and x = 2, unmarked
    private static Shell Walls()
    {
        Point3D[] points = [.. new[] { 0.0, 1 }.SelectMany(z => new Point3D[] { new(0, 0, z), new(1, 0, z), new(2, 0, z), new(2, 1, z) })];
        (Plane3D, int[]) Wall(int i, Direction3D normal) => (new Plane3D(points[i], normal), [i, i + 1, i + 5, i + 4]);
        return Shell.FromPolygons(points, [Wall(0, -Direction3D.UnitY), Wall(1, -Direction3D.UnitY), Wall(2, Direction3D.UnitX)]).Value;
    }

    private static LineKind[] KindsAt(Shape shape, double x) =>
        [.. DrawingOperations.ProjectLines([shape], Camera.Along(new Direction3D(1, 3, -1))).Value.Edges
            .Where(e => e.Source.AllVertices().All(v => Math.Abs(v.Point.X - x) < 1e-9 && Math.Abs(v.Point.Y) < 1e-9)).Select(e => e.Kind).Distinct()];

    [Fact]
    public void Only_an_edge_its_faces_run_smoothly_over_is_marked_and_the_input_is_left()
    {
        Shell walls = Walls();
        Assert.Equal([LineKind.Sharp], KindsAt(walls, 1));

        ShapeWithHistory<Shape> marked = walls.MarkSmoothEdges().Value;

        // Drawn as Seam: the two walls are pieces of one plane, continuous without limit
        Assert.Equal([LineKind.Seam], KindsAt(marked.Shape, 1));
        Assert.Equal([LineKind.Sharp], KindsAt(marked.Shape, 2));
        Assert.Equal([LineKind.Sharp], KindsAt(walls, 1));
        // One edge changed, and the history says to what
        Edge changed = Assert.Single(walls.AllEdges(), e => marked.History.Modified(e).Count > 0);
        Edge now = Assert.Single(marked.History.Modified(changed)).As<Edge>();
        Assert.Contains(marked.Shape.AllEdges(), e => e.IsSame(now));
        Assert.Equal(walls.AllEdges().Length, marked.Shape.AllEdges().Length);
    }

    [Fact]
    public void Nothing_to_mark_gives_the_shape_itself()
    {
        Solid box = Fixtures.Box();
        ShapeWithHistory<Shape> marked = box.MarkSmoothEdges().Value;
        Assert.True(marked.Shape.IsSame(box));
        Assert.False(marked.History.HasModified);
    }

    [Theory]
    [InlineData(0)]
    [InlineData(-1)]
    [InlineData(90)]
    [InlineData(double.NaN)]
    public void An_angle_that_isnt_between_none_and_square_is_refused(double degrees) =>
        Assert.ThrowsAny<ArgumentException>(() => Fixtures.Box().MarkSmoothEdges(Angle.FromDegrees(degrees)));
}
