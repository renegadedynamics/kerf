// Tags on vertices, edges and faces put on directly, the Tagged selector, and what keeps or refuses them (decisions 3400 to
// 3403)
using Kerf.Geometry;
using Microsoft.CodeAnalysis;
using Microsoft.CodeAnalysis.CSharp;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;

public class TagTests
{
    private static Part Cube() => new Box(10, 10, 10);

    // The top face of a box (the furthest along z)
    private static Face Top(ModelShape part) => part.Faces().GroupBy(Axis3D.ZAxis).Last()[0];

    private static Diagnostic Error<T>(Result<T> result)
    {
        Assert.False(result.IsSuccess);
        return result.Error!;
    }

    // ---- the text ----

    [Theory]
    [InlineData("A")]
    [InlineData("top-left")]
    [InlineData("guide_2")]
    [InlineData("abcdefghijklmnopqrstuvwxyz012345")]   // 32
    public void A_tag_is_letters_digits_hyphens_and_underscores_starting_with_a_letter(string tag)
    {
        var cube = Cube();
        Assert.Equal<string>([tag], cube.WithTag(tag, Top(cube)).Tags);
    }

    [Theory]
    [InlineData("")]
    [InlineData("1a")]
    [InlineData("-a")]
    [InlineData("a.b")]
    [InlineData("a b")]
    [InlineData("é")]
    [InlineData("abcdefghijklmnopqrstuvwxyz0123456")]   // 33
    public void Any_other_text_is_the_caller_s_mistake(string tag)
    {
        var cube = Cube();
        KerfAssert.Throws<ArgumentException>(() => cube.WithTag(tag, Top(cube)));
        KerfAssert.Throws<ArgumentException>(() => cube.Tagged(tag));
        KerfAssert.Throws<ArgumentException>(() => new Selector.Tagged(tag));
    }

    [Fact]
    public void Tags_are_compared_with_case()
    {
        var cube = Cube();
        var tagged = cube.WithTag("A", Top(cube));
        Assert.True(tagged.Tagged("A").IsSuccess);
        Assert.Equal(ModelingDiagnostics.TagNotFound, Error(tagged.Tagged("a")).Code);
    }

    // ---- direct tags ----

    [Fact]
    public void A_face_an_edge_and_a_vertex_of_a_part_are_found_by_their_tags()
    {
        var cube = Cube();
        var face = Top(cube);
        var edge = face.Edges()[0];
        var vertex = edge.Vertices()[0];
        var tagged = cube.WithTag("F", face).WithTag("E", edge).WithTag("V", vertex);
        Assert.IsType<Box>(tagged);
        Assert.True(face.IsSame(tagged.TaggedFace("F").Value));
        Assert.True(edge.IsSame(tagged.TaggedEdge("E").Value));
        Assert.True(vertex.IsSame(tagged.TaggedVertex("V").Value));
        Assert.Equal<string>(["E", "F", "V"], tagged.Tags);
        Assert.Equal<string>(["V"], tagged.TagsOf(vertex));
        Assert.Empty(cube.Tags);   // the original is as it was
    }

    [Fact]
    public void A_sketch_a_curve_and_a_part_of_two_solids_take_tags_too()
    {
        var rectangle = new Rectangle(20, 10);
        var corner = rectangle.Vertices()[0];
        Assert.True(corner.IsSame(rectangle.WithTag("C", corner).TaggedVertex("C").Value));

        Curve line = new Line(new Point3D(0, 0, 0), new Point3D(5, 0, 0));
        Assert.True(line.Edges()[0].IsSame(line.WithTag("L", line.Edges()[0]).TaggedEdge("L").Value));

        var two = new Part(Compound.Create([Cube().Shape, Cube().Moved(Placement.Translation(new Vector3D(20, 0, 0))).Shape]));
        var faces = two.Faces().GroupBy(Axis3D.ZAxis).Last();
        Assert.Equal(2, faces.Count);
        var tagged = two.WithTag("T", faces);
        Assert.Equal(2, tagged.Tagged("T").Value.Count);
        Assert.Equal(ModelingDiagnostics.TagAmbiguous, Error(tagged.TaggedFace("T")).Code);
    }

    [Fact]
    public void A_sub_shape_not_of_the_object_is_the_caller_s_mistake()
    {
        var cube = Cube();
        var other = new Box(3, 3, 3);
        KerfAssert.Throws<ArgumentException>(() => cube.WithTag("A", Top(other)));
        KerfAssert.Throws<ArgumentException>(() => cube.WithTag("A", cube.Solids()[0]));
        KerfAssert.Throws<ArgumentException>(() => cube.WithTag("A"));
        KerfAssert.Throws<ArgumentException>(() => cube.TagsOf(Top(other)));
        // The same face, but where a moved copy has it: not the original's
        var moved = cube.Moved(Placement.Translation(new Vector3D(0, 0, 5)));
        KerfAssert.Throws<ArgumentException>(() => cube.WithTag("A", Top(moved)));
    }

    [Fact]
    public void Tagging_again_changes_nothing_one_sub_shape_carries_many_and_a_tag_can_be_removed()
    {
        var cube = Cube();
        var face = Top(cube);
        var once = cube.WithTag("A", face);
        var twice = once.WithTag("A", face).WithTag("B", face);
        Assert.Single(twice.Tagged("A").Value);
        Assert.Equal<string>(["A", "B"], twice.TagsOf(face));
        var without = twice.WithoutTag("A");
        Assert.Equal<string>(["B"], without.Tags);
        Assert.Equal(ModelingDiagnostics.TagNotFound, Error(without.Tagged("A")).Code);
        Assert.Same(without, without.WithoutTag("Z"));
        var both = cube.WithTags([("X", face), ("Y", face.Edges()[0])]);
        Assert.Equal<string>(["X", "Y"], both.Tags);
    }

    [Fact]
    public void Tags_change_neither_equality_nor_what_a_selection_of_the_untagged_object_gives()
    {
        var cube = Cube();
        var tagged = cube.WithTag("A", Top(cube));
        Assert.Equal(cube, tagged);
        Assert.Equal(cube.GetHashCode(), tagged.GetHashCode());
        Assert.Empty(cube.Tags);
        // An untagged copy equal to the tagged one gives none of its tags, by object or by selector
        Assert.Equal(ModelingDiagnostics.TagNotFound, Error(cube.Tagged("A")).Code);
        Assert.Equal(ModelingDiagnostics.TagNotFound, Error(new Selector(ShapeKind.Face, [new Selector.Tagged("A")]).Apply(cube)).Code);
        Assert.DoesNotContain(Selector.For(cube, Top(cube)), s => s.Steps.Any(st => st is Selector.Tagged));
    }

    // ---- what keeps them ----

    public static TheoryData<string> Placements => ["Moved", "Located", "Rotated", "Translated", "Times", "WithPosition", "Label"];

    private static Part Placed(Part part, string how) => how switch
    {
        "Moved" => part.Moved(Placement.Translation(new Vector3D(1, 2, 3))),
        "Located" => part.Located(Placement.Translation(new Vector3D(-4, 0, 7))),
        "Rotated" => part.Rotated(Axis3D.ZAxis, Angle.FromDegrees(30)),
        "Translated" => part.Translated(new Vector3D(0, 5, 0)),
        "Times" => Placement.Translation(new Vector3D(3, 3, 3)) * part,
        "WithPosition" => part.WithPosition(new Point3D(9, 9, 9)),
        _ => part.WithLabel("bracket").WithColor(new Color(1, 0, 0)).WithForConstruction(),
    };

    [Theory]
    [MemberData(nameof(Placements))]
    public void A_placed_copy_keeps_its_tags_on_its_own_sub_shapes(string how)
    {
        var cube = Cube();
        var tagged = cube.WithTag("T", Top(cube)).WithTag("V", Top(cube).Vertices()[0]);
        var placed = Placed(tagged, how);
        var top = Top(placed);
        Assert.True(top.IsSame(placed.TaggedFace("T").Value));
        Assert.Contains(placed.Vertices(), v => v.IsSame(placed.TaggedVertex("V").Value));
        Assert.Equal<string>(["T"], placed.TagsOf(top));
        // and the original's are the original's
        Assert.True(Top(tagged).IsSame(tagged.TaggedFace("T").Value));
    }

    public static TheoryData<string> LaterShapes =>
        ["Cut", "Join", "Fillet", "Extrude", "Mirrored", "OperationsMirror", "Scaled", "TranslatedGeometry", "Clean"];

    private static ModelShape Later(Part tagged, Sketch sketch, string how) => how switch
    {
        "Cut" => tagged - new Box(2, 2, 20),
        "Join" => tagged + new Box(2, 2, 20, Placement.Translation(new Vector3D(20, 0, 0))),
        "Fillet" => tagged.Fillet(tagged.Edges().GroupBy(Axis3D.ZAxis).Last(), 1),
        "Extrude" => Extrude(sketch, 5).Value,
        "Mirrored" => tagged.Mirrored(Frame3D.XY),
        "OperationsMirror" => Mirror(tagged, Frame3D.YZ),
        "Scaled" => tagged.Scaled(2),
        "TranslatedGeometry" => tagged.Translated(new Vector3D(1, 0, 0), transformGeometry: true),
        _ => Unclean().WithTag("T", Unclean().Faces().GroupBy(Axis3D.ZAxis).Last()).Clean(),
    };

    [Theory]
    [MemberData(nameof(LaterShapes))]
    public void A_shape_an_operation_builds_from_a_tagged_one_has_its_tags_where_the_operation_put_them(string how)
    {
        var cube = Cube();
        var tagged = cube.WithTag("T", Top(cube));
        var rectangle = new Rectangle(4, 4);
        var sketch = rectangle.WithTag("T", rectangle.Edges()[0]);
        var later = Later(tagged, sketch, how);
        // The box's top; and the side drawn out of the rectangle's edge, at y -2
        var face = later.TaggedFace("T").Value;
        var center = face.Center();
        var expected = how switch
        {
            "Cut" => 10.0,
            "Join" => 10,
            "Fillet" => 10,
            "Extrude" => 2.5,
            "Mirrored" => -10,
            "Scaled" => 20,
            _ => 10,
        };
        Assert.Equal(expected - (how == "Extrude" ? 0 : how == "Mirrored" ? -5 : how == "Scaled" ? 10 : 5), center.Z, 9);
        Assert.Equal(["T"], later.Tags.AsEnumerable());
        Assert.Contains(later.Faces(), f => f.IsSame(face));
        Assert.Equal([face], new Selector(ShapeKind.Face, [new Selector.Tagged("T")]).Apply(later).Value.Select(f => (Face)f), ShapeComparer<Face>.Same);
        Assert.Empty(later.Warnings.Where(w => w.Code == ModelingDiagnostics.TagLost || w.Code == ModelingDiagnostics.TagUnknown));
        Assert.Equal(ModelingDiagnostics.TagNotFound, Error(later.Tagged("Other")).Code);
    }

    [Fact]
    public void An_assembly_of_tagged_parts_says_it_cannot_tell_and_each_part_still_can()
    {
        var cube = Cube();
        var assembly = new Assembly([cube.WithTag("T", Top(cube)), new Box(1, 1, 1)]);
        var error = Error(assembly.Tagged("T"));
        Assert.Equal(ModelingDiagnostics.TagUnknown, error.Code);
        Assert.Equal("T", error.Ids[0]);
        Assert.Equal(ModelingDiagnostics.TagUnknown, Error(new Selector(ShapeKind.Face, [new Selector.Tagged("T")]).Apply(assembly)).Code);
        Assert.Equal(ModelingDiagnostics.TagUnknown, Assert.Throws<ModelingException>(() => assembly.Faces().Tagged("T")).Diagnostics[0].Code);
        Assert.True(assembly.Children[0].TaggedFace("T").IsSuccess);
    }

    // Two boxes side by side fused without unifying: their tops are two faces in one plane, which a clean merges. Made once,
    // so a tag put on it and the clean of it are of the same object
    private static readonly Part UncleanPart = new(Kerf.Booleans.BooleanOperations.Fuse([Cube().Shape],
        [new Box(10, 10, 10, Placement.Translation(new Vector3D(10, 0, 0))).Shape], new Kerf.Booleans.BooleanOptions { Simplify = false }).Value.Shape);

    private static Part Unclean() => UncleanPart;

    [Fact]
    public void A_clean_that_changes_nothing_gives_back_the_object_tags_and_all_and_one_that_changes_it_carries_them()
    {
        var cube = Cube();
        var tagged = cube.WithTag("T", Top(cube));
        var unchanged = tagged.Clean();
        Assert.True(Top(unchanged).IsSame(unchanged.TaggedFace("T").Value));
        Assert.Equal(2, Unclean().Faces().GroupBy(Axis3D.ZAxis).Last().Count);
        var tops = Unclean().Faces().GroupBy(Axis3D.ZAxis).Last();
        var cleaned = Unclean().WithTag("J", tops).Clean();
        Assert.True(Assert.Single(cleaned.Faces().GroupBy(Axis3D.ZAxis).Last()).IsSame(cleaned.TaggedFace("J").Value));
        // One of the two tagged: they stay two, and nothing else does; merging them is asked for (decision 77003)
        var one = Unclean().WithTag("J", tops[0]);
        var kept = one.Clean();
        Assert.Equal(7, kept.Faces().Count);
        Assert.Equal(100, kept.TaggedFace("J").Value.Area, 6);
        var merged = one.Clean(mergeTagged: true);
        Assert.Equal(6, merged.Faces().Count);
        Assert.Equal(200, merged.TaggedFace("J").Value.Area, 6);
        // Different tags on each: both on the merged one
        var both = one.WithTag("K", tops[1]).Clean(mergeTagged: true);
        Assert.Equal<string>(["J", "K"], both.TagsOf(both.TaggedFace("J").Value));
        // The edge between them, tagged, stays; merged away, it is lost, with a warning
        var between = Unclean().Edges().Single(e => tops.All(t => ((Face)t).Edges().Any(x => x.IsSame(e))));
        var edged = Unclean().WithTag("E", between);
        Assert.True(edged.Clean().TaggedEdge("E").IsSuccess);
        var gone = edged.Clean(mergeTagged: true);
        Assert.Contains("The clean-up left nothing of the edge", Error(gone.Tagged("E")).Message, StringComparison.Ordinal);
        Assert.Equal<string>(["E"], Assert.Single(gone.Warnings, w => w.Code == ModelingDiagnostics.TagLost).Ids);
    }

    [Fact]
    public void A_later_shape_tagged_again_has_the_tag_on_both_and_one_unknown_is_settled_by_it()
    {
        var cube = Cube();
        var tagged = cube.WithTag("T", Top(cube));
        var cut = tagged - new Box(2, 2, 20);
        var bottom = cut.Faces().GroupBy(Axis3D.ZAxis).First()[0];
        Assert.Equal(2, cut.WithTag("T", bottom).Tagged("T").Value.Count);
        // A split says nothing of what it made (its record is milestone 2's), until the tag is put on again
        var split = Split(tagged.WithTag("U", Top(tagged)), Frame3D.YZ, Keep.Top).Value;
        Assert.Equal(ModelingDiagnostics.TagUnknown, Error(split.Tagged("T")).Code);
        var again = split.WithTag("T", Top(split));
        Assert.True(Top(split).IsSame(again.TaggedFace("T").Value));
        Assert.Equal(ModelingDiagnostics.TagUnknown, Error(again.Tagged("U")).Code);
        Assert.Equal(ModelingDiagnostics.TagNotFound, Error(again.WithoutTag("U").Tagged("U")).Code);
    }

    // ---- Tagged and the selector ----

    [Fact]
    public void The_tagged_step_keeps_the_order_it_is_given_and_combines_with_the_other_steps()
    {
        var cube = Cube();
        var verticals = cube.Edges().ParallelTo(Axis3D.ZAxis);
        var tagged = cube.WithTag("S", verticals).WithTag("R", verticals.Where(e => e.Center().X > 0));
        var byX = new Selector(ShapeKind.Edge, [new Selector.OrderByAxis(Axis3D.XAxis), new Selector.Tagged("S")]).Apply(tagged).Value;
        Assert.Equal(4, byX.Count);
        Assert.Equal(byX.Select(e => e.Center().X), byX.Select(e => e.Center().X).Order());
        var both = new Selector(ShapeKind.Edge, [new Selector.Tagged("S"), new Selector.Tagged("R")]).Apply(tagged).Value;
        Assert.Equal(2, both.Count);
        Assert.All(both, e => Assert.Equal(5, e.Center().X, 9));
        var grouped = new Selector(ShapeKind.Edge, [new Selector.GroupByAxis(Axis3D.XAxis, -1), new Selector.Tagged("S")]).Apply(tagged).Value;
        Assert.Equal(2, grouped.Count);
        Assert.Equal(2, tagged.Edges().Tagged("R").Count);
    }

    [Fact]
    public void Narrowed_to_none_by_an_earlier_step_is_empty_but_a_tag_on_no_sub_shape_of_the_kind_fails()
    {
        var cube = Cube();
        var tagged = cube.WithTag("V", Top(cube).Vertices()).WithTag("E", cube.Edges().ParallelTo(Axis3D.ZAxis));
        var empty = new Selector(ShapeKind.Edge, [new Selector.ParallelTo(Axis3D.XAxis), new Selector.Tagged("E")]).Apply(tagged);
        Assert.True(empty.IsSuccess);
        Assert.Empty(empty.Value);
        var faces = Error(new Selector(ShapeKind.Face, [new Selector.OfGeometryKind(GeometryKind.Plane), new Selector.Tagged("V")]).Apply(tagged));
        Assert.Equal(ModelingDiagnostics.TagNotFound, faces.Code);
        Assert.Contains("4 vertices", faces.Message, StringComparison.Ordinal);
        Assert.True(faces.TryGetValue(DiagnosticValue.Step, out double step));
        Assert.Equal(1, step);
        // A kernel shape carries no tags: not found, and saying so
        var kernel = Error(new Selector(ShapeKind.Vertex, [new Selector.Tagged("V")]).Apply(tagged.Shape));
        Assert.Equal(ModelingDiagnostics.TagNotFound, kernel.Code);
        Assert.Contains("kernel", kernel.Message, StringComparison.Ordinal);
        Assert.Throws<InvalidOperationException>(() => new ShapeList<Face>(tagged.Faces().ToList()).Tagged("V"));
    }

    [Fact]
    public void The_step_is_written_as_the_call_that_compiles_and_is_equal_by_its_tag()
    {
        var step = new Selector.Tagged("top-left");
        Assert.Equal("Tagged(\"top-left\")", step.ToString());
        Assert.Equal(step, new Selector.Tagged("top-left"));
        Assert.NotEqual(step, new Selector.Tagged("top-right"));
        var selector = new Selector(ShapeKind.Vertex, [new Selector.OrderByAxis(Axis3D.XAxis), step]);
        Assert.Equal("Vertices().OrderBy(Axis3D.XAxis).Tagged(\"top-left\")", selector.ToString());
        // The text compiles as a consumer writes it, and binds to the fluent Tagged
        var code = "using Kerf.Geometry; using Kerf.Modeling; using Kerf.Topology;\nvar box = new Box(1, 1, 1);\nShapeList<Vertex> picked = box." + selector + ";\n";
        var tree = CSharpSyntaxTree.ParseText(code, new CSharpParseOptions(LanguageVersion.Preview));
        var compilation = CSharpCompilation.Create("Consumer", [tree], References(), new CSharpCompilationOptions(OutputKind.ConsoleApplication));
        Assert.Empty(compilation.GetDiagnostics().Where(d => d.Severity == DiagnosticSeverity.Error));
    }

    [Fact]
    public void For_offers_a_tag_on_exactly_the_picks_first_and_none_that_would_fail()
    {
        var cube = Cube();
        var top = Top(cube);
        var tagged = cube.WithTag("lid", top).WithTag("most", cube.Faces().Take(3));
        var found = Selector.For(tagged, top);
        Assert.Equal("Faces().Tagged(\"lid\")", found[0].ToString());
        Assert.Equal([top], found[0].Apply(tagged).Value.Select(f => (Face)f), ShapeComparer<Face>.Same);
        Assert.DoesNotContain(found.Skip(1), s => s.Steps.Any(st => st is Selector.Tagged));
        // On the kernel shape no tag is offered; on a later one the tag that came with it is
        Assert.DoesNotContain(Selector.For(tagged.Shape, top), s => s.Steps.Any(st => st is Selector.Tagged));
        var later = tagged - new Box(1, 1, 1);
        Assert.Equal("Faces().Tagged(\"lid\")", Selector.For(later, Top(later))[0].ToString());
    }

    [Fact]
    public void An_assembly_s_own_tags_are_found_by_a_selector_and_offered_by_For()
    {
        var assembly = new Assembly([Cube(), Placement.Translation(new Vector3D(20, 0, 0)) * new Box(2, 2, 2)]);
        var top = assembly.Faces().OrderBy(Axis3D.ZAxis).Last();
        var tagged = assembly.WithTag("Q", top);
        var selected = new Selector(ShapeKind.Face, [new Selector.Tagged("Q")]).Apply(tagged).Value;
        Assert.True(((Face)Assert.Single(selected)).IsSame(top));
        Assert.True(tagged.TaggedFace("Q").Value.IsSame(top));
        Assert.Equal("Faces().Tagged(\"Q\")", Selector.For(tagged, top)[0].ToString());
    }

    [Fact]
    public void One_of_a_kind_is_one_or_says_how_many()
    {
        var cube = Cube();
        var tagged = cube.WithTag("C", Top(cube).Vertices());
        var error = Error(tagged.TaggedVertex("C"));
        Assert.Equal(ModelingDiagnostics.TagAmbiguous, error.Code);
        Assert.True(error.TryGetValue("matches", out double matches));
        Assert.Equal(4, matches);
        Assert.Equal(4, error.Shapes.Length);
        Assert.Equal(ModelingDiagnostics.TagNotFound, Error(tagged.TaggedEdge("C")).Code);
    }

    // ---- threads ----

    [Fact]
    public void Parallel_reads_of_one_tagged_object_all_give_the_same()
    {
        var cube = Cube();
        var tagged = cube.WithTag("T", Top(cube)).Moved(Placement.Translation(new Vector3D(1, 1, 1)));
        var expected = Top(tagged);
        var selector = new Selector(ShapeKind.Face, [new Selector.Tagged("T")]);
        var bad = 0;
        Parallel.For(0, 64, _ =>
        {
            if (!tagged.TaggedFace("T").Value.IsSame(expected) || !selector.Apply(tagged).Value[0].IsSame(expected)
                || tagged.Faces().Tagged("T").Count != 1)
                Interlocked.Increment(ref bad);
        });
        Assert.Equal(0, bad);
    }

    // The platform's assemblies and Kerf's own, never the test assembly (as ConsumerCompileTests)
    private static List<MetadataReference> References()
    {
        var paths = ((string)AppContext.GetData("TRUSTED_PLATFORM_ASSEMBLIES")!).Split(Path.PathSeparator)
            .Where(p => !Path.GetFileName(p).StartsWith("Kerf.", StringComparison.Ordinal)).ToList();
        string here = Path.GetDirectoryName(typeof(Part).Assembly.Location)!;
        paths.AddRange(Directory.GetFiles(here, "Kerf.*.dll").Where(p => !Path.GetFileName(p).Contains("Tests", StringComparison.Ordinal)
                                                                         && !Path.GetFileName(p).StartsWith("Kerf.UserCases", StringComparison.Ordinal)));
        return [.. paths.Select(p => (MetadataReference)MetadataReference.CreateFromFile(p))];
    }
}
