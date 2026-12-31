// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Collections;
using Kerf.Engine.Topology;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Offsets;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// The checks of a hollow that few parts come to, each with a part or a planted result that it alone stops (decisions 189301, 89302, 89305 and 89307).
/// </summary>
public class OffsetGuardsTests
{
    private static Shape Box(double x0, double y0, double z0, double x1, double y1, double z1) =>
        Solid.Box(new Point3D(x0, y0, z0), new Point3D(x1, y1, z1)).Value.Shape;

    private static Face Top(Shape part, double z) => part.AllFaces().Single(f => f.BoundsOrThrow(optimal: true) is var b && Math.Abs(b.Minimum.Z - z) < 1e-4 && Math.Abs(b.Maximum.Z - z) < 1e-4);

    // A block open round a blind pocket: its wall is a box and the pocket's lining, a cup joined to nothing
    private static (Shape Part, Face Open, ShapeWithHistory<Shape> Made) Cup()
    {
        Shape part = Box(0, 0, 0, 60, 50, 40).Cut(Box(20, 15, 25, 42, 33, 41)).Value.Shape.AllSolids().Single().AsShape();
        Face top = Top(part, 40);
        return (part, top, part.ThickSolid([top], -3, new OffsetOptions { Tolerance = 3e-6, IntersectAllFaces = true, RemoveInternalEdges = true, Join = JoinKind.Intersection }).Value);
    }

    [Fact]
    public void A_wall_of_two_solids_that_were_asked_for_is_let_through()
    {
        (Shape part, Face open, ShapeWithHistory<Shape> made) = Cup();
        Assert.Null(OffsetSlabs.Unfounded(part, [open], made.Shape, made.History, -3, "The wall"));
    }

    [Fact]
    public void A_wall_that_lacks_one_of_its_solids_is_told()
    {
        (Shape part, Face open, ShapeWithHistory<Shape> made) = Cup();
        foreach (Solid kept in made.Shape.AllSolids())
        {
            Shape other = Builder.MakeCompound(kept, Box(100, 0, 0, 101, 1, 1));
            Diagnostic? said = OffsetSlabs.Unfounded(part, [open], other, made.History, -3, "The wall");
            Assert.Contains("one that was asked for isn't among them", said?.Message, StringComparison.Ordinal);
        }
    }

    [Fact]
    public void A_solid_of_no_kept_face_is_told()
    {
        (Shape part, Face open, ShapeWithHistory<Shape> made) = Cup();
        Shape more = Builder.MakeCompound([.. made.Shape.AllSolids().Select(static s => (Shape)s), Box(100, 0, 0, 101, 1, 1)]);
        Assert.Contains("a sliver and no wall", OffsetSlabs.Unfounded(part, [open], more, made.History, -3, "The wall")?.Message, StringComparison.Ordinal);
    }

    // The faces kept meet at their edges, so their wall is one solid; here it is cut through
    [Fact]
    public void A_wall_cut_through_is_told()
    {
        Shape part = Box(0, 0, 0, 60, 50, 40);
        ShapeWithHistory<Shape> cut = part.Cut(Box(29, -1, -1, 31, 51, 41)).Value;
        Assert.Equal(2, cut.Shape.AllSolids().Length);
        Assert.Contains("came out in pieces", OffsetSlabs.Unfounded(part, [Top(part, 40)], cut.Shape, cut.History, -3, "The wall")?.Message, StringComparison.Ordinal);
    }

    // The side of a step lower than the wall, opened: the walls of the top and the foot fill all behind it, so the room never comes to it. The slabs make the wall
    // as if nothing were open, 13,687.8 for 0.3 high, and the opening stays shut; it is refused instead (decision 89302)
    [Theory]
    [InlineData(0.3, JoinKind.Arc)]
    [InlineData(0.3, JoinKind.Intersection)]
    [InlineData(1.5, JoinKind.Arc)]
    [InlineData(1.5, JoinKind.Intersection)]
    public void An_opening_the_room_never_comes_to_is_refused(double rise, JoinKind join)
    {
        Shape part = Box(0, 0, 0, 44, 30, 20).Fuse(Box(0, 0, 10, 19, 30, 20 + rise)).Value.Shape.AllSolids().Single().AsShape();
        Face riser = part.AllFaces().Single(f => f.BoundsOrThrow(optimal: true) is var b && Math.Abs(b.Minimum.X - 19) < 1e-4 && Math.Abs(b.Maximum.X - 19) < 1e-4);
        Assert.False(part.ThickSolid([riser], -3, new OffsetOptions { Tolerance = 3e-6, IntersectAllFaces = true, RemoveInternalEdges = true, Join = join }).IsSuccess);
    }

    // A log lying in a block, the block's top opened: the log's wall would stand on a wedge at the opening's plane
    [Theory]
    [InlineData(8, 1.5)]
    [InlineData(12, 1.5)]
    [InlineData(8, 3)]
    [InlineData(12, 3)]
    public void A_mitred_wall_with_a_knife_edge_at_the_opening_is_refused(double height, double t)
    {
        Shape log = Solid.Cylinder(8, 20, new Frame3D(new Point3D(20, 10, height), Direction3D.UnitY, Direction3D.UnitX)).Value.Shape;
        Shape part = Box(0, 0, 0, 40, 40, 10).Fuse(log).Value.Shape.AllSolids().Single().AsShape();
        Result<ShapeWithHistory<Shape>> made = part.ThickSolid([Top(part, 10)], -t, new OffsetOptions { Tolerance = 3e-6, IntersectAllFaces = true, RemoveInternalEdges = true, Join = JoinKind.Intersection });
        Assert.False(made.IsSuccess);
        Assert.Contains(made.Diagnostics, static d => d.Message.Contains("not square to it", StringComparison.Ordinal));
    }

    // Refused for another reason before a strip was looked for (decision 89308): the strip is said first, and the code stays the refusal's own, as callers go by it. A boss lower
    // than the wall, whose wall is joined to nothing, and a bore with a wider one beneath, opened at its floor. Neither carries what was made
    [Theory]
    [InlineData(false, 2)]
    [InlineData(true, 6.5)]
    public void A_strip_said_first_leaves_the_refusals_own_code(bool bored, double t)
    {
        Shape part = bored
            ? Box(-23.25, -23.25, 0, 23.25, 23.25, 23).Cut(Rod(17, 19.5, 8)).Value.Shape.Cut(Rod(19, 24, 4)).Value.Shape
            : Box(0, 0, 0, 80, 60, 30).Fuse(Box(35, 25, 29, 45, 35, 30.5)).Value.Shape;
        part = part.AllSolids().Single().AsShape();
        Result<ShapeWithHistory<Shape>> made = part.ThickSolid([Top(part, bored ? 17 : 30)], -t, new OffsetOptions { Tolerance = 3e-6, IntersectAllFaces = true, RemoveInternalEdges = true });
        Assert.False(made.IsSuccess);
        Assert.Contains("wall is left beneath the opened face", made.Error!.Message, StringComparison.Ordinal);
        Assert.Equal(bored ? OffsetDiagnostics.FaceLeftOut : OffsetDiagnostics.NotConnectedShell, made.Error.Code);
        Assert.False(made.TryGetInvalid(out _));

        static Shape Rod(double from, double to, double r) => Solid.Cylinder(r, to - from, new Frame3D(new Point3D(0, 0, from), Direction3D.UnitZ, Direction3D.UnitX)).Value.Shape;
    }

    // The same where two faces meet as well, and what was made is carried: a step whose top falls away at 45 degrees from a ledge 3.5 wide, with a rib beneath. The right hollow, 10,467.1397, is open by
    // a gap 0.13 wide, which 0.13.1 closed. The first error has the two faces, as it had without the strip
    [Fact]
    public void A_strip_said_first_leaves_what_the_refusal_carries()
    {
        Point3D[] corners = [new(14, 0, 19.5), new(18.5, 0, 24), new(18.5, 0, 40), new(14, 0, 40)];
        Face side = Face.FromWire(Wire.FromEdges([.. Enumerable.Range(0, 4).Select(i => Edge.Line(corners[i], corners[(i + 1) % 4]).Value)]).Value).Value;
        Shape part = Box(0, 0, 0, 21.5, 30, 20).Fuse(Box(0, 0, 19, 18, 30, 31)).Value.Shape.Cut(((Shape)side).Extrude(new Vector3D(0, 30, 0)).Value.Shape).Value.Shape
            .Fuse(Box(8, 6, -5, 10, 24, 1)).Value.Shape.AllSolids().Single().AsShape();
        Result<ShapeWithHistory<Shape>> made = part.ThickSolid([Top(part, 20)], -3, new OffsetOptions { IntersectAllFaces = true, RemoveInternalEdges = true });
        Assert.False(made.IsSuccess);
        Assert.Contains("wall is left beneath the opened face", made.Error!.Message, StringComparison.Ordinal);
        Assert.Equal(OffsetDiagnostics.FacesMeet, made.Error.Code);
        Assert.Equal(2, made.Error.Shapes.Length);
        Assert.True(made.TryGetInvalid(out _));
    }

    // Two quadratic spans that meet at a double knot, so C0 by the count: one pair runs on smoothly there, the other turns by 0.057 degrees, or 45
    [Theory]
    [InlineData(0, true)]
    [InlineData(0.005, false)]
    [InlineData(5, false)]
    public void A_crease_in_a_spline_face_is_told_from_a_double_knot(double rise, bool smooth)
    {
        Point3D[] poles = [new(0, 0, 0), new(5, 0, 0), new(10, 0, 0), new(15, rise, 0), new(20, rise + 5, 0)];
        double[] knots = [0, 1, 2];
        int[] mults = [3, 2, 3];
        var profile = new BSplineCurve3D(new NCollection_Array1<Point3D>(poles, 0, 1, 5), new NCollection_Array1<double>(knots, 0, 1, 3), new NCollection_Array1<int>(mults, 0, 1, 3), 2);
        Assert.Equal(smooth, global::Kerf.Engine.Offsets.BRepOffset.SmoothAcross(new ExtrusionSurface(profile, Direction3D.UnitZ), 0, 2, 0, 10, -3));

        var grid = new NCollection_Array2<Point3D>(1, 5, 1, 2);
        for (int i = 0; i < poles.Length; i++)
        {
            grid[i + 1, 1] = poles[i];
            grid[i + 1, 2] = poles[i] + new Vector3D(0, 0, 10);
        }
        double[] ends = [0, 1];
        int[] two = [2, 2];
        var surface = new BSplineSurface(grid, new NCollection_Array1<double>(knots, 0, 1, 3), new NCollection_Array1<double>(ends, 0, 1, 2), new NCollection_Array1<int>(mults, 0, 1, 3), new NCollection_Array1<int>(two, 0, 1, 2), 2, 1);
        Assert.Equal(smooth, global::Kerf.Engine.Offsets.BRepOffset.SmoothAcross(surface, 0, 2, 0, 1, -3));
        // Where the face stops short of the crease there is none in it
        Assert.True(global::Kerf.Engine.Offsets.BRepOffset.SmoothAcross(surface, 0, 1, 0, 1, -3));
    }
}
