// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Offsets;
using Kerf.Topology;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary>
/// The records of a thick solid, a thickening and a sweep name what they keep of their input, which the kernel writes into
/// and so holds as new shapes (Swarf's request 27(a); decision 2763): each of the input's vertices, edges and faces is
/// still in the result, or modified, generated or removed, and none of the result is called new that came from the input.
/// </summary>
public class KeptInTheRecordTests
{
    // The result's sub-shapes of a kind the record ties to none of the input's (kept as they are, or modified into)
    private static int New(ShapeHistory history, Shape input, Shape result, Func<Shape, Shape[]> of)
    {
        var inputs = of(input);
        return of(result).Count(r => !inputs.Any(i => i.IsSame(r) || history.Modified(i).Any(m => m.IsSame(r))));
    }

    // The input's sub-shapes of a kind the record says nothing of: not in the result, not rebuilt or made into anything there,
    // and not removed
    private static int Unsaid(ShapeHistory history, Shape input, Shape result, Func<Shape, Shape[]> of)
    {
        var present = of(result);
        return of(input).Count(i => !present.Any(p => p.IsSame(i)) && !history.IsRemoved(i)
                                    && !history.Modified(i).Concat(history.Generated(i)).Any(m => present.Any(p => p.IsSame(m))));
    }

    private static Shape[] Faces(Shape s) => [.. s.AllFaces().Select(f => (Shape)f)];

    private static Shape[] Edges(Shape s) => [.. s.AllEdges().Select(e => (Shape)e)];

    private static Shape[] Vertices(Shape s) => [.. s.AllVertices().Select(v => (Shape)v)];

    [Theory]
    [InlineData(-2.0, 5, 12, 8)]
    [InlineData(2.0, 17, 36, 20)]
    public void A_hollow_box_names_the_walls_it_keeps(double thickness, int newFaces, int newEdges, int newVertices)
    {
        Solid box = Solid.Box(20, 20, 20).Value;
        Face top = box.AllFaces().MaxBy(f => f.AllVertices().Min(v => v.Point.Z));
        ShapeWithHistory<Solid> hollow = box.Hollow([top], thickness).Value;
        Shape input = box, result = hollow.Shape;
        foreach (var of in new Func<Shape, Shape[]>[] { Faces, Edges, Vertices })
            Assert.Equal(0, Unsaid(hollow.History, input, result, of));
        // Inwards: the five walls and the floor offset inside; outwards: five walls outside and twelve rounds between them
        Assert.Equal(newFaces, New(hollow.History, input, result, Faces));
        Assert.Equal(newEdges, New(hollow.History, input, result, Edges));
        Assert.Equal(newVertices, New(hollow.History, input, result, Vertices));
        // Each side kept as a wall is named, modified into what stands for it
        foreach (Face side in box.AllFaces().Where(f => !f.IsSame(top) && !result.AllFaces().Any(r => r.IsSame(f))))
            Assert.Single(hollow.History.Modified(side));
    }

    [Fact]
    public void A_hollow_box_names_the_pieces_of_an_edge_between_two_openings()
    {
        // The top and the +X side open: the edge between them is cut where the walls at y = -10 and y = 10 meet it, and its
        // two 2 mm pieces under those walls are it, modified, not new
        Solid box = Solid.Box(20, 20, 20).Value;
        Face top = box.AllFaces().MaxBy(f => f.AllVertices().Min(v => v.Point.Z));
        Face side = box.AllFaces().MaxBy(f => f.AllVertices().Min(v => v.Point.X));
        ShapeWithHistory<Solid> hollow = box.Hollow([top, side], -2).Value;
        Shape input = box, result = hollow.Shape;
        foreach (var of in new Func<Shape, Shape[]>[] { Faces, Edges, Vertices })
            Assert.Equal(0, Unsaid(hollow.History, input, result, of));
        Edge between = box.AllEdges().Single(e => top.AllEdges().Any(t => t.IsSame(e)) && side.AllEdges().Any(s => s.IsSame(e)));
        Assert.False(hollow.History.IsRemoved(between));
        var pieces = hollow.History.Modified(between);
        Assert.Equal(2, pieces.Count);
        Assert.All(pieces, p => Assert.Contains(result.AllEdges(), r => r.IsSame(p)));
        // Each 2 mm long, one at each end of the edge
        Assert.All(pieces, p => Assert.Equal(2, p.AllVertices().Max(v => v.Point.Y) - p.AllVertices().Min(v => v.Point.Y), 9));
        Assert.Equal(2, pieces.SelectMany(p => p.AllVertices()).Select(v => Math.Round(v.Point.Y, 6)).Distinct().Count(y => between.AllVertices().Any(b => Math.Abs(b.Point.Y - y) < 1e-6)));
        // The four walls offset inside, their eleven new edges and eight new corners
        Assert.Equal(4, New(hollow.History, input, result, Faces));
        Assert.Equal(11, New(hollow.History, input, result, Edges));
        Assert.Equal(8, New(hollow.History, input, result, Vertices));
    }

    [Fact]
    public void A_thickened_face_names_the_side_it_keeps()
    {
        Face square = Face.FromWire(ConstructionTests.Square(10)).Value;
        ShapeWithHistory<Solid> slab = square.Thicken(2).Value;
        Shape input = square, result = slab.Shape;
        foreach (var of in new Func<Shape, Shape[]>[] { Faces, Edges, Vertices })
            Assert.Equal(0, Unsaid(slab.History, input, result, of));
        // The far side and the four walls, their eight new edges and four new corners
        Assert.Equal(5, New(slab.History, input, result, Faces));
        Assert.Equal(8, New(slab.History, input, result, Edges));
        Assert.Equal(4, New(slab.History, input, result, Vertices));
    }

    [Fact]
    public void A_sweep_names_its_profile_at_both_ends()
    {
        Wire square = ConstructionTests.Square(10);
        Wire path = Wire.FromEdges([Edge.Line(Point3D.Origin, new Point3D(0, 0, 30)).Value]).Value;
        ShapeWithHistory<Shape> swept = Sweeps.Sweep(square, path, new SweepOptions { MakeSolid = true }).Value;
        Shape input = square, result = swept.Shape;
        foreach (var of in new Func<Shape, Shape[]>[] { Edges, Vertices })
            Assert.Equal(0, Unsaid(swept.History, input, result, of));
        // The profile's four edges and corners are the start's, modified into their copies there; each generates its wall
        // and its copy at the far end
        foreach (Edge edge in square.AllEdges())
        {
            var start = Assert.Single(swept.History.Modified(edge));
            Assert.All(start.AllVertices(), v => Assert.Equal(0, v.Point.Z, 9));
            Assert.Single(swept.History.Generated(edge), g => g.Type == ShapeKind.Face);
            Assert.Single(swept.History.Generated(edge), g => g.Type == ShapeKind.Edge && g.AllVertices().All(v => Math.Abs(v.Point.Z - 30) < 1e-9));
        }
        Assert.Equal(8, New(swept.History, input, result, Edges));
        Assert.Equal(4, New(swept.History, input, result, Vertices));
    }
}
