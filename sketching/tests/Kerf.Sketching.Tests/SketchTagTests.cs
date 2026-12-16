using Kerf.Geometry;
using Kerf.Modeling;
using Kerf.Topology;
using static Kerf.Modeling.Operations;
using static Kerf.Sketching.Tests.TestSupport;

namespace Kerf.Sketching.Tests;

/// <summary>
/// A sketch's tags (decision 83006): held by the sketch through every change, carried by a solution's <c>ToCurve</c> to the
/// curve's edges and vertices (spread through <c>Coincident</c> constraints), and from there by <c>FindRegions</c> to the
/// faces; a tag with nothing to be on is a <c>sketching.tag-not-on-curve</c> warning.
/// </summary>
public class SketchTagTests
{
    // A 40 x 20 rectangle of four lines joined corner to corner, with one free corner tagged
    private static ConstrainedSketch Rectangle() => new ConstrainedSketch()
        .Line("bottom", new(0, 0), new(40, 0)).Line("right", new(40, 0), new(40, 20))
        .Line("top", new(40, 20), new(0, 20)).Line("left", new(0, 20), new(0, 0))
        .Coincident("c1", "bottom.end", "right.start").Coincident("c2", "right.end", "top.start")
        .Coincident("c3", "top.end", "left.start").Coincident("c4", "left.end", "bottom.start");

    private static Curve CurveOf(ConstrainedSketch sketch, int warnings = 0)
    {
        var result = Solved(sketch).ToCurve();
        Assert.True(result.IsSuccess, result.Error?.ToString());
        Assert.Equal(warnings, result.Diagnostics.Length);
        return result.Value;
    }

    private static bool Near(Point3D p, double x, double y) => p.DistanceTo(new Point3D(x, y, 0)) < 1e-7;

    [Fact]
    public void Tags_are_held_by_point_and_curve_survive_solving_and_other_changes_and_go_with_what_is_removed()
    {
        var sketch = Rectangle().Tag("datum", "bottom.start").Tag("edge", "bottom", "top").Tag("datum", "top");
        Assert.Equal<string>(["bottom", "bottom.start", "top"], sketch.Tags.Keys);
        Assert.Equal<string>(["datum", "edge"], sketch.Tags["top"]);
        Assert.Same(sketch, sketch.Untag("nothing"));
        Assert.Equal(sketch.Tags, sketch.Tag("edge", "top").Tags);   // again: no change
        var moved = sketch.Horizontal("h", "bottom").Line("extra", new(50, 0), new(60, 0));
        Assert.Equal(sketch.Tags, moved.Tags);
        Assert.Equal(sketch.Tags, Solved(moved).Sketch.Tags);
        Assert.Equal<string>(["bottom.start"], moved.Remove("c2").Remove("c3").Remove("top").Tags.Keys.Where(k => k != "bottom"));
        Assert.Equal<string>(["bottom", "top"], sketch.Untag("datum").Tags.Keys);
        Assert.Equal<string>(["datum"], sketch.Untag("edge", "top").Tags["top"]);
    }

    [Fact]
    public void Tagging_what_isn_t_there_or_text_that_isn_t_a_tag_is_refused()
    {
        var sketch = Rectangle();
        KerfAssert.Throws<ArgumentException>(() => sketch.Tag("A", "nowhere"));
        KerfAssert.Throws<ArgumentException>(() => sketch.Tag("A", "bottom.middle"));
        KerfAssert.Throws<ArgumentException>(() => sketch.Tag("A", "c1"));   // a constraint
        KerfAssert.Throws<ArgumentException>(() => sketch.Tag("A"));
        KerfAssert.Throws<ArgumentException>(() => sketch.Tag("1A", "bottom"));
        KerfAssert.Throws<ArgumentException>(() => sketch.Tag("a b", "bottom"));
        KerfAssert.Throws<ArgumentException>(() => sketch.Tag(new string('a', 33), "bottom"));
        KerfAssert.Throws<ArgumentNullException>(() => sketch.Tag(null!, "bottom"));
        KerfAssert.Throws<ArgumentException>(() => sketch.Untag("A", "nowhere"));
    }

    [Fact]
    public void A_curve_s_tag_is_on_its_edge_and_a_point_s_on_the_vertex_of_every_end_joined_to_it()
    {
        var curve = CurveOf(Rectangle().Tag("datum", "bottom.start").Tag("base", "bottom"));
        var edge = curve.TaggedEdge("base").Value;
        Assert.True(Near(edge.Center(), 20, 0));
        var corners = curve.Tagged("datum").Value;
        // bottom.start and left.end, joined by c4: each line has its own vertex there
        Assert.Equal(2, corners.Count);
        Assert.All(corners, v => Assert.True(Near(((Vertex)v).Point, 0, 0)));
        Assert.Equal<string>(["base"], Solved(Rectangle().Tag("base", "bottom")).Edges().Single(e => e.Id == "bottom").Tags);
    }

    [Fact]
    public void Regions_found_from_the_curve_carry_a_corner_s_tag_on_their_one_vertex_and_an_edge_s_on_their_edge()
    {
        var curve = CurveOf(Rectangle().Tag("datum", "bottom.start").Tag("base", "bottom"));
        var regions = FindRegions(curve);
        Assert.True(regions.IsSuccess);
        Assert.Empty(regions.Diagnostics);
        var corner = regions.Value.TaggedVertex("datum").Value;
        Assert.True(Near(corner.Point, 0, 0));
        Assert.True(Near(regions.Value.TaggedEdge("base").Value.Center(), 20, 0));
        // And on into what is placed from them
        var placed = regions.Value.Moved(Placement.Translation(new Vector3D(0, 0, 5)));
        Assert.True(Near(placed.TaggedVertex("datum").Value.Point - new Vector3D(0, 0, 5), 0, 0));
    }

    [Fact]
    public void Points_with_no_end_to_be_on_are_warned_of_with_their_tag_and_path()
    {
        var sketch = new ConstrainedSketch()
            .Circle("hole", new(0, 0), 5).Tag("axis", "hole.center")
            .Ellipse("oval", new(20, 0), new(26, 0), 3).Tag("major", "oval.major")
            .Spline("s", [new(0, 20), new(10, 30), new(20, 20), new(30, 30)]).Tag("ends", "s.start", "s.end").Tag("inner", "s.p1")
            .Point("lonely", new(50, 50)).Tag("lonely", "lonely")
            .Arc("a", new(0, -20), new(5, -20), new(-5, -20)).Tag("pivot", "a.center").Tag("tip", "a.end");
        var result = Solved(sketch).ToCurve();
        Assert.True(result.IsSuccess);
        var warned = result.Diagnostics.Select(d => (d.Code, Tag: d.Ids[0], Path: d.Ids[1])).ToList();
        Assert.All(warned, w => Assert.Equal(SketchingDiagnostics.TagNotOnCurve, w.Code));
        Assert.Equal<(string, string)>([("axis", "hole.center"), ("inner", "s.p1"), ("lonely", "lonely"), ("major", "oval.major"), ("pivot", "a.center")],
                                       warned.Select(w => (w.Tag, w.Path)).Order());
        var curve = result.Value;
        Assert.Equal(2, curve.Tagged("ends").Value.Count);
        Assert.True(Near(curve.TaggedVertex("tip").Value.Point, -5, -20));
        Assert.Equal<string>(["ends", "tip"], curve.Tags);
    }

    [Fact]
    public void Every_kind_of_curve_carries_its_tag_and_a_point_many_tags_and_a_point_entity_joined_to_an_end_its_own()
    {
        var sketch = new ConstrainedSketch()
            .Circle("hole", new(0, 0), 5).Ellipse("oval", new(20, 0), new(26, 0), 3)
            .Spline("s", [new(0, 20), new(10, 30), new(20, 20), new(30, 30)]).Arc("a", new(0, -20), new(5, -20), new(-5, -20))
            .Line("l", new(40, 0), new(50, 0)).Point("pin", new(40, 0)).Coincident("on", "pin", "l.start")
            .Tag("round", "hole").Tag("oval", "oval").Tag("free", "s").Tag("bend", "a").Tag("straight", "l")
            .Tag("first", "l.end").Tag("second", "l.end").Tag("pinned", "pin");
        var curve = CurveOf(sketch);
        Assert.True(Near(curve.TaggedEdge("straight").Value.Center(), 45, 0));
        Assert.Equal(GeometryKind.Circle, curve.TaggedEdge("round").Value.GeometryKind);
        Assert.Equal(GeometryKind.Ellipse, curve.TaggedEdge("oval").Value.GeometryKind);
        Assert.Equal(GeometryKind.BSpline, curve.TaggedEdge("free").Value.GeometryKind);
        Assert.Equal(GeometryKind.Circle, curve.TaggedEdge("bend").Value.GeometryKind);
        var end = curve.TaggedVertex("first").Value;
        Assert.True(end.IsSame(curve.TaggedVertex("second").Value));
        Assert.Equal<string>(["first", "second"], curve.TagsOf(end));
        Assert.True(Near(curve.TaggedVertex("pinned").Value.Point, 40, 0));
    }

    [Fact]
    public void A_curve_left_out_is_warned_of_and_one_asked_for_by_id_carries_its_tag()
    {
        var sketch = Rectangle().Line("guide", new(-10, 10), new(50, 10)).Reference("guide").Tag("g", "guide");
        var solution = Solved(sketch);
        var plain = solution.ToCurve();
        var warning = Assert.Single(plain.Diagnostics);
        Assert.Equal(SketchingDiagnostics.TagNotOnCurve, warning.Code);
        Assert.Contains("reference geometry", warning.Message, StringComparison.Ordinal);
        Assert.Empty(solution.ToCurve(includeReferences: true).Diagnostics);
        Assert.Single(solution.ToCurve(["guide", "top"]).Value.Tagged("g").Value);
        Assert.Single(solution.ToCurve(["top"]).Diagnostics);
        KerfAssert.Throws<ArgumentException>(() => solution.ToCurve(["nowhere"]));
    }

    [Fact]
    public void A_sketch_edge_is_equal_by_its_tags_values_and_its_edge_carries_none_into_regions()
    {
        var solution = Solved(Rectangle().Tag("base", "bottom"));
        var edge = solution.Edges().Single(e => e.Id == "bottom");
        var copy = new SketchEdge("bottom", edge.Edge) { Tags = ["base"] };
        Assert.Equal(edge, copy);
        Assert.Equal(edge.GetHashCode(), copy.GetHashCode());
        Assert.NotEqual(edge, copy with { Tags = [] });
        // The edges carry no tags: the regions made of them have none, and asked for one, say to give ToCurve
        var regions = FindRegions(solution.Edges().Select(e => (IShape)e.Edge)).Value;
        Assert.Empty(regions.Tags);
        Assert.Contains("ToCurve", regions.Tagged("base").Error!.Message, StringComparison.Ordinal);
        Assert.True(FindRegions(solution.ToCurve(["bottom", "right", "top", "left"]).Value).Value.TaggedEdge("base").IsSuccess);
    }

    [Fact]
    public void Asked_again_the_curve_is_the_same_object_so_its_sub_shapes_are_the_same_too()
    {
        var solution = Solved(Rectangle().Tag("base", "bottom"));
        Assert.Same(solution.ToCurve().Value, solution.ToCurve().Value);
        Assert.Same(solution.ToCurve(["top", "bottom"]).Value, solution.ToCurve(["bottom", "top"]).Value);
        var curves = new Curve[16];
        Parallel.For(0, curves.Length, i => curves[i] = Solved(Rectangle()).ToCurve().Value);
        var shared = Solved(Rectangle().Tag("base", "bottom"));
        Parallel.For(0, curves.Length, i => curves[i] = shared.ToCurve().Value);
        Assert.All(curves, c => Assert.Same(curves[0], c));
        Assert.True(curves[0].TaggedEdge("base").IsSuccess);
    }

    [Fact]
    public void The_same_tag_on_a_point_of_each_of_two_sketches_names_the_corresponding_corner_in_each()
    {
        var low = CurveOf(Rectangle().Tag("seam", "bottom.start"));
        var high = CurveOf(new ConstrainedSketch(Frame3D.XY.Offset(30)).Line("a", new(0, 0), new(10, 0)).Line("b", new(10, 0), new(5, 8))
            .Line("c", new(5, 8), new(0, 0)).Coincident("j1", "a.end", "b.start").Coincident("j2", "b.end", "c.start")
            .Coincident("j3", "c.end", "a.start").Tag("seam", "a.start"));
        var lowFace = FindRegions(low).Value;
        var highFace = FindRegions(high).Value;
        Assert.Equal(0, lowFace.TaggedVertex("seam").Value.Point.DistanceTo(new Point3D(0, 0, 0)), 7);
        Assert.Equal(0, highFace.TaggedVertex("seam").Value.Point.DistanceTo(new Point3D(0, 0, 30)), 7);
    }

    [Fact]
    public void A_tangent_join_and_a_closing_point_keep_the_tag_where_the_ends_meet()
    {
        // A slot: two lines and two half-circle arcs, tangent at their joins; the tagged join between the bottom line and the
        // right arc is a vertex of the face FindRegions makes, as the untagged ones are
        var sketch = new ConstrainedSketch()
            .Line("lo", new(0, 0), new(20, 0)).Arc("r", new(20, 5), new(20, 0), new(20, 10))
            .Line("hi", new(20, 10), new(0, 10)).Arc("l", new(0, 5), new(0, 10), new(0, 0))
            .Coincident("j1", "lo.end", "r.start").Coincident("j2", "r.end", "hi.start")
            .Coincident("j3", "hi.end", "l.start").Coincident("j4", "l.end", "lo.start")
            .Tangent("t1", "lo", "r").Tag("join", "r.start");
        var face = FindRegions(CurveOf(sketch)).Value;
        Assert.True(Near(face.TaggedVertex("join").Value.Point, 20, 0));
        Assert.Equal(4, face.Edges().Count);
    }
}
