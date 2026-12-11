// Tagged points part of the way along an edge, marks (decision 84006): carried by moves and by FindRegions, found by
// TaggedPoint and TaggedPoints, and refused by the tag lookups that answer with sub-shapes
using Kerf.Geometry;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;

public class TagMarkTests
{
    private static Point3D P(double x, double y, double z = 0) => new(x, y, z);

    private static Edge L(double x0, double y0, double x1, double y1) => new Line(P(x0, y0), P(x1, y1)).Edges()[0];

    private static Curve Frame() => new([L(0, 0, 40, 0), L(40, 0, 40, 20), L(40, 20, 0, 20), L(0, 20, 0, 0)]);

    private static Edge At(ModelShape curve, double x, double y) => curve.Edges().Single(e => e.Center().DistanceTo(P(x, y)) < 1e-9);

    [Fact]
    public void A_mark_is_the_point_at_its_fraction_and_names_its_edge()
    {
        var frame = Frame();
        var bottom = At(frame, 20, 0);
        var marked = frame.WithTag("M", bottom, 0.25);
        Assert.Equal<string>(["M"], marked.Tags);
        var point = marked.TaggedPoint("M").Value;
        Assert.Equal(0, point.Point.DistanceTo(P(10, 0)), 12);
        Assert.Null(point.Vertex);
        Assert.True(point.Edge!.Value.IsSame(bottom));
        Assert.Equal(0.25, point.Fraction);
        // The untagged frame is as it was
        Assert.Empty(frame.Tags);
    }

    [Fact]
    public void Tagged_points_are_vertices_first_then_marks()
    {
        var frame = Frame();
        var bottom = At(frame, 20, 0);
        var both = frame.WithTag("T", bottom.Vertices()[0]).WithTag("T", bottom, 0.5);
        var points = both.TaggedPoints("T").Value;
        Assert.Equal(2, points.Length);
        Assert.NotNull(points[0].Vertex);
        Assert.Null(points[1].Vertex);
        Assert.Equal(0, points[1].Point.DistanceTo(P(20, 0)), 12);
        Assert.Equal(ModelingDiagnostics.TagAmbiguous, both.TaggedPoint("T").Error!.Code);
    }

    [Fact]
    public void Lookups_by_sub_shape_say_a_mark_only_tag_is_found_by_TaggedPoints()
    {
        var frame = Frame();
        var marked = frame.WithTag("M", At(frame, 20, 0), 0.5);
        var missing = marked.Tagged("M");
        Assert.Equal(ModelingDiagnostics.TagNotFound, missing.Error!.Code);
        Assert.Contains("TaggedPoints", missing.Error.Message, StringComparison.Ordinal);
        Assert.Equal(ModelingDiagnostics.TagNotFound, marked.TaggedPoint("nothing").Error!.Code);
    }

    [Fact]
    public void A_moved_shape_s_mark_moves_with_it()
    {
        var frame = Frame();
        var marked = frame.WithTag("M", At(frame, 40, 10), 0.75);
        var moved = marked.Moved(Placement.Translation(5, 5, 3));
        var point = moved.TaggedPoint("M").Value;
        Assert.Equal(0, point.Point.DistanceTo(P(45, 20, 3)), 12);
        Assert.Contains(moved.Edges(), e => e.IsSame(point.Edge!.Value));
    }

    [Fact]
    public void FindRegions_puts_a_mark_on_the_piece_that_holds_its_point()
    {
        var frame = Frame();
        var tagged = frame.WithTag("near", At(frame, 20, 0), 0.25).WithTag("far", At(frame, 20, 0), 0.9);
        Curve divider = new Line(P(25, 0), P(25, 20));
        var regions = FindRegions([tagged, divider]).Value;
        var near = regions.TaggedPoint("near").Value;
        var far = regions.TaggedPoint("far").Value;
        Assert.Equal(0, near.Point.DistanceTo(P(10, 0)), 9);
        Assert.Equal(0, far.Point.DistanceTo(P(36, 0)), 9);
        Assert.Equal(25, near.Edge!.Value.Length, 9);
        Assert.Equal(15, far.Edge!.Value.Length, 9);
        Assert.Equal(0.4, near.Fraction!.Value, 9);
        Assert.Equal(11.0 / 15, far.Fraction!.Value, 9);
        Assert.Contains(regions.Edges(), e => e.IsSame(near.Edge!.Value));
        // Where a crossing falls on the mark, it is on the piece it ends or starts
        var atCrossing = FindRegions([frame.WithTag("X", At(frame, 20, 0), 25.0 / 40), divider]).Value.TaggedPoint("X").Value;
        Assert.Equal(0, atCrossing.Point.DistanceTo(P(25, 0)), 9);
    }

    [Fact]
    public void Arguments_wrong_on_their_own_are_the_caller_s_mistake()
    {
        var frame = Frame();
        Assert.ThrowsAny<ArgumentException>(() => frame.WithTag("M", At(frame, 20, 0), 1.5));
        Assert.ThrowsAny<ArgumentException>(() => frame.WithTag("M", L(100, 0, 110, 0), 0.5));
    }
}
