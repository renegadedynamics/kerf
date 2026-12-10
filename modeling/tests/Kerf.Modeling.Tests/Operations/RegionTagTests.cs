// Tags carried by FindRegions and FillOutline from the curves they are given to the faces' edges and vertices (decision
// 83005)
using Kerf.Geometry;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Operations;

using Kerf.Modeling;

public class RegionTagTests
{
    private static Point3D P(double x, double y) => new(x, y, 0);

    private static Edge L(double x0, double y0, double x1, double y1) => new Line(P(x0, y0), P(x1, y1)).Edges()[0];

    // A 40 x 20 frame of four lines, each its own edge with its own ends, as a sketch's curves are
    private static Curve Frame() => new([L(0, 0, 40, 0), L(40, 0, 40, 20), L(40, 20, 0, 20), L(0, 20, 0, 0)]);

    private static Edge At(ModelShape curve, double x, double y) => curve.Edges().Single(e => e.Center().DistanceTo(P(x, y)) < 1e-9);

    private static Vertex[] VerticesAt(ModelShape shape, double x, double y) => [.. shape.Vertices().Where(v => v.Point.DistanceTo(P(x, y)) < 1e-7)];

    private static Sketch Regions(IShape curves, int warnings = 0)
    {
        var result = FindRegions(curves);
        Assert.True(result.IsSuccess, result.Error?.ToString());
        Assert.Equal(warnings, result.Diagnostics.Length);
        return result.Value;
    }

    [Fact]
    public void An_edge_s_tag_is_on_the_face_s_edge_made_from_it()
    {
        var frame = Frame();
        var tagged = frame.WithTag("bottom", At(frame, 20, 0));
        var regions = Regions(tagged);
        var edge = regions.TaggedEdge("bottom").Value;
        Assert.Equal(20, edge.Center().X, 9);
        Assert.Equal(0, edge.Center().Y, 9);
        Assert.Contains(regions.Edges(), e => e.IsSame(edge));
        Assert.Equal<string>(["bottom"], regions.Tags);
    }

    [Fact]
    public void Where_tagged_ends_meet_the_face_s_vertex_carries_both_tags()
    {
        var frame = Frame();
        var bottom = At(frame, 20, 0);
        var right = At(frame, 40, 10);
        var tagged = frame.WithTag("P", VerticesAt(bottom, 40, 0)).WithTag("Q", VerticesAt(right, 40, 0));
        Assert.Equal(2, VerticesAt(tagged, 40, 0).Length);   // two vertices given, one at each edge's end
        var regions = Regions(tagged);
        var corner = regions.TaggedVertex("P").Value;
        Assert.True(corner.IsSame(regions.TaggedVertex("Q").Value));
        Assert.Equal<string>(["P", "Q"], regions.TagsOf(corner));
        Assert.Equal(0, corner.Point.DistanceTo(P(40, 0)), 7);
    }

    [Fact]
    public void Every_piece_of_an_edge_a_crossing_splits_carries_its_tag_and_the_crossing_vertex_none()
    {
        var frame = Frame();
        var tagged = frame.WithTag("bottom", At(frame, 20, 0));
        Curve divider = new Line(P(25, 0), P(25, 20));
        Curve crossing = new Line(P(-5, 10), P(45, 10));
        var dividerTagged = divider.WithTag("D", divider.Edges()[0]);
        var regions = FindRegions([tagged, dividerTagged, crossing]).Value;
        var pieces = regions.Tagged("bottom").Value;
        Assert.Equal(2, pieces.Count);
        Assert.Equal(40, pieces.Sum(p => ((Edge)p).Length), 9);
        var ambiguous = regions.TaggedEdge("bottom");
        Assert.Equal(ModelingDiagnostics.TagAmbiguous, ambiguous.Error!.Code);
        Assert.Equal(2, regions.Tagged("D").Value.Count);   // the divider, crossed at y = 10
        var crossingVertex = VerticesAt(regions, 25, 10).Single();
        Assert.Empty(regions.TagsOf(crossingVertex));
    }

    [Fact]
    public void A_tagged_vertex_where_two_lines_run_on_in_one_line_stays_a_vertex()
    {
        // The bottom as two lines meeting at (15, 0): joined into one edge, unless that vertex is tagged
        Curve split = new([L(0, 0, 15, 0), L(15, 0, 40, 0), L(40, 0, 40, 20), L(40, 20, 0, 20), L(0, 20, 0, 0)]);
        var plain = Regions(split);
        Assert.Equal(4, plain.Edges().Count);
        var tagged = split.WithTag("mid", VerticesAt(split, 15, 0)[0]);
        var regions = Regions(tagged);
        Assert.Equal(5, regions.Edges().Count);
        Assert.Equal(0, regions.TaggedVertex("mid").Value.Point.DistanceTo(P(15, 0)), 7);
        // The same areas either way
        Assert.Equal(plain.Area, regions.Area, 9);
    }

    [Fact]
    public void A_tag_on_a_tail_is_lost_warned_and_then_not_found_saying_why()
    {
        var frame = Frame();
        Curve tail = new Line(P(40, 10), P(50, 10));
        var tailTagged = tail.WithTag("tail", tail.Edges()[0]);
        var result = FindRegions([frame, tailTagged]);
        Assert.True(result.IsSuccess);
        var lost = Assert.Single(result.Diagnostics, d => d.Code == ModelingDiagnostics.TagLost);
        Assert.Equal<string>(["tail"], lost.Ids);
        var error = result.Value.Tagged("tail").Error!;
        Assert.Equal(ModelingDiagnostics.TagNotFound, error.Code);
        Assert.Contains("encloses nothing", error.Message, StringComparison.Ordinal);
        Assert.Equal<string>(["tail"], result.Value.WarningHistory.Own.Where(d => d.Code == ModelingDiagnostics.TagLost).Single().Ids);
    }

    [Fact]
    public void A_free_form_curve_cut_where_it_turns_keeps_its_tag_on_the_edge_it_is_joined_back_into()
    {
        var circleLike = new Spline([P(0, 0), P(20, -10), P(40, 0), P(20, 10), P(0, 0)]);
        Curve closed = circleLike;
        var tagged = closed.WithTag("S", closed.Edges()[0]);
        var regions = Regions(tagged);
        Assert.Equal(regions.Edges().Count, regions.Tagged("S").Value.Count);
    }

    [Fact]
    public void FillOutline_carries_tags_to_its_face_s_edges_and_vertices()
    {
        var frame = Frame();
        var tagged = frame.WithTag("top", At(frame, 20, 20)).WithTag("corner", VerticesAt(At(frame, 20, 20), 0, 20));
        var result = FillOutline(tagged);
        Assert.True(result.IsSuccess, result.Error?.ToString());
        var face = result.Value;
        Assert.Equal(20, face.TaggedEdge("top").Value.Center().Y, 9);
        Assert.Equal(0, face.TaggedVertex("corner").Value.Point.DistanceTo(P(0, 20)), 7);
        Assert.Contains(face.Edges(), e => e.IsSame(face.TaggedEdge("top").Value));
    }

    [Fact]
    public void What_regions_are_made_into_refuses_their_tags_and_untagged_curves_give_what_they_gave()
    {
        var frame = Frame();
        var regions = Regions(frame.WithTag("bottom", At(frame, 20, 0)));
        var extruded = Extrude(regions, 5).Value;
        Assert.Equal(ModelingDiagnostics.TagNotCarried, extruded.Tagged("bottom").Error!.Code);
        var plain = Regions(frame);
        Assert.Empty(plain.Tags);
        Assert.Equal(plain.Area, regions.Area, 12);
        Assert.Equal(plain.Edges().Count, regions.Edges().Count);
    }
}
