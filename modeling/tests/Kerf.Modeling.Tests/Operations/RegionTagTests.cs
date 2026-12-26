// Tags carried by FindRegions and FillOutline from the curves they are given to the faces' edges and vertices (decision
// 3404)
using Kerf.Exchange;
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

    // The shape as BRep text: two results the same to the last bit, topology and geometry
    private static byte[] Brep(ModelShape shape)
    {
        using var stream = new MemoryStream();
        Kerf.Exchange.Brep.Write(shape.Shape, stream, new BrepWriteOptions());
        return stream.ToArray();
    }

    // The vertices, rounded, in order: what a result is, read without its bits
    private static string Corners(ModelShape shape) =>
        string.Join(" ", shape.Vertices().Select(v => $"({Math.Round(v.Point.X, 6) + 0:R},{Math.Round(v.Point.Y, 6) + 0:R})").Order(StringComparer.Ordinal));

    [Theory]
    [InlineData(40, 10, 50, 10)]   // outside the frame, its foot on the right side
    [InlineData(20, 0, 20, 10)]    // inside, its foot on the bottom
    public void A_tag_on_a_tail_is_lost_warned_then_not_found_saying_why_and_changes_nothing_of_the_faces(double x0, double y0, double x1, double y1)
    {
        var frame = Frame();
        Curve tail = new Line(P(x0, y0), P(x1, y1));
        var untagged = FindRegions([frame, tail]);
        var result = FindRegions([frame, tail.WithTag("tail", tail.Edges()[0])]);
        Assert.True(result.IsSuccess);
        var lost = Assert.Single(result.Diagnostics, d => d.Code == ModelingDiagnostics.TagLost);
        Assert.Equal<string>(["tail"], lost.Ids);
        Assert.Contains(result.Diagnostics, d => d.Code == ModelingDiagnostics.CurvesEncloseNothing);
        var error = result.Value.Tagged("tail").Error!;
        Assert.Equal(ModelingDiagnostics.TagNotFound, error.Code);
        Assert.Contains("encloses nothing", error.Message, StringComparison.Ordinal);
        // The faces are those of the untagged curves, to the bit: the tag on nothing keeps no vertex
        Assert.Equal(4, result.Value.Edges().Count);
        Assert.Equal(Brep(untagged.Value), Brep(result.Value));
    }

    [Fact]
    public void A_tag_removed_from_a_region_result_is_not_found_saying_so_not_refused_as_not_carried()
    {
        var frame = Frame();
        var regions = Regions(frame.WithTag("bottom", At(frame, 20, 0)).WithTag("top", At(frame, 20, 20)));
        var removed = regions.WithoutTag("bottom");
        var error = removed.Tagged("bottom").Error!;
        Assert.Equal(ModelingDiagnostics.TagNotFound, error.Code);
        Assert.Contains("removed", error.Message, StringComparison.Ordinal);
        Assert.True(removed.TaggedEdge("top").IsSuccess);
        Assert.Equal<string>(["top"], removed.Tags);
        // Tagged again, it is found
        Assert.True(removed.WithTag("bottom", At(removed, 20, 0)).TaggedEdge("bottom").IsSuccess);
    }

    [Fact]
    public void Faces_made_from_a_tagged_curve_s_edges_have_no_tags_and_asked_for_one_say_to_give_the_curve()
    {
        var frame = Frame();
        var tagged = frame.WithTag("bottom", At(frame, 20, 0));
        foreach (var made in new[] { FindRegions(tagged.Edges()), FindRegions(tagged.Edges().Select(e => (IShape)e)), FillOutline(tagged.Edges()) })
        {
            Assert.True(made.IsSuccess);
            Assert.Empty(made.Value.Tags);
            var error = made.Value.Tagged("bottom").Error!;
            Assert.Equal(ModelingDiagnostics.TagNotFound, error.Code);
            Assert.Contains("ToCurve", error.Message, StringComparison.Ordinal);
            Assert.Contains("carry no tags", error.Message, StringComparison.Ordinal);
            // and placed, still says so
            Assert.Contains("ToCurve", made.Value.Moved(Placement.Translation(new Vector3D(0, 0, 1))).Tagged("bottom").Error!.Message, StringComparison.Ordinal);
        }
        // Given the object, untagged, it just has none
        Assert.DoesNotContain("ToCurve", Regions(frame).Tagged("bottom").Error!.Message, StringComparison.Ordinal);
    }

    public static TheoryData<string> UntaggedCases => ["frame", "collinear", "tail", "overlap", "hole", "fill", "fill-arc"];

    private static Result<Sketch> Untagged(string name) => name switch
    {
        "frame" => FindRegions(Frame()),
        "collinear" => FindRegions(new Curve([L(0, 0, 15, 0), L(15, 0, 40, 0), L(40, 0, 40, 20), L(40, 20, 0, 20), L(0, 20, 0, 0)])),
        "tail" => FindRegions([Frame(), new Curve([L(40, 10, 50, 10)]), new Curve([L(20, 10, 30, 10)])]),
        "overlap" => FindRegions([Frame(), new Curve([L(20, 10, 60, 10), L(60, 10, 60, 30), L(60, 30, 20, 30), L(20, 30, 20, 10)])]),
        "hole" => FindRegions([Frame(), new CenterArc(P(20, 10), 5, Angle.FromDegrees(0), Angle.FromDegrees(360))]),
        "fill" => FillOutline(Frame()),
        _ => FillOutline([new CenterArc(P(0, 0), 10, Angle.FromDegrees(0), Angle.FromDegrees(180)), new Curve([L(-10, 0, 10, 0)])]),
    };

    // Untagged curves give what they gave before tags (the faces' vertices, edges and faces, the same in every case the
    // review compared to the bit), and tagged at corners that stay, the very same shape
    [Theory]
    [MemberData(nameof(UntaggedCases))]
    public void Untagged_curves_give_the_faces_they_gave_and_corner_tags_change_nothing_of_them(string name)
    {
        var made = Untagged(name);
        Assert.True(made.IsSuccess);
        Assert.Empty(made.Value.Tags);
        var (faces, edges, corners) = name switch
        {
            "frame" or "collinear" or "tail" or "fill" => (1, 4, "(0,0) (0,20) (40,0) (40,20)"),
            "overlap" => (3, 12, "(0,0) (0,20) (20,10) (20,20) (20,30) (40,0) (40,10) (40,20) (60,10) (60,30)"),
            "hole" => (2, 5, "(0,0) (0,20) (25,10) (40,0) (40,20)"),
            _ => (1, 2, "(-10,0) (10,0)"),
        };
        Assert.Equal(faces, made.Value.Faces().Count);
        Assert.Equal(edges, made.Value.Edges().Count);
        Assert.Equal(corners, Corners(made.Value));
        if (name is "frame" or "fill")
        {
            var frame = Frame();
            var tagged = frame.WithTag("corner", VerticesAt(frame, 0, 0)).WithTag("side", At(frame, 40, 10));
            var withTags = name == "frame" ? FindRegions(tagged) : FillOutline(tagged);
            Assert.Equal(Brep(made.Value), Brep(withTags.Value));
            Assert.Equal<string>(["corner", "side"], withTags.Value.Tags);
        }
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
    public void What_regions_are_made_into_has_their_tags_and_untagged_curves_give_what_they_gave()
    {
        var frame = Frame();
        var regions = Regions(frame.WithTag("bottom", At(frame, 20, 0)));
        var extruded = Extrude(regions, 5).Value;
        Assert.Equal(0, extruded.TaggedFace("bottom").Value.Center().Y, 9);
        Assert.Equal(0, extruded.TaggedEdge("bottom").Value.Center().Z, 9);
        var plain = Regions(frame);
        Assert.Empty(plain.Tags);
        Assert.Equal(plain.Area, regions.Area, 12);
        Assert.Equal(plain.Edges().Count, regions.Edges().Count);
    }
}
