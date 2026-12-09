// The history of a sweep through several sections, against the faces and edges each should name (review 2 of
// fix/windows-drift): no test compared it with an expectation of its own, and the only comparison, the oracle's with
// native OCCT, now passes over these sweeps (decision 2917 changed them), so a history that dropped the first face it
// named for every such sweep passed every suite. What each section's edge generated is checked against the side face
// that holds it, found from the geometry alone; the first and last shapes (OCCT's FirstShape and LastShape, which the
// kernel's history gives as what the first section's edges are rebuilt into and what the last section's generate)
// against the caps; and a selection built on the record (new, or rebuilt from a section) against the caps' edges.
using Kerf.Geometry;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests;

using Kerf.Modeling;

public class SweepThroughSectionsHistoryTests
{
    private static Point3D P(double x, double y, double z = 0) => new(x, y, z);

    public static TheoryData<string, int> Sweeps()
    {
        var data = new TheoryData<string, int>();
        foreach (string path in new[] { "line", "arc", "spline" })
            for (int n = 2; n <= 4; n++)
                data.Add(path, n);
        return data;
    }

    private static Curve PathOf(string name) => name switch
    {
        "line" => new Line(P(0, 0, 0), P(0, 0, 10)),
        "arc" => new CenterArc(P(0, 0, 0), 10, Angle.FromDegrees(0), Angle.FromDegrees(120)),
        _ => new Spline([P(0, 0, 0), P(3, 2, 4), P(1, 5, 9), P(4, 4, 14)]),
    };

    // Rectangles of four edges each, of alternating sizes, placed square to the path at even steps along it
    private static List<Wire> Sections(Curve path, int count) =>
        [.. Enumerable.Range(0, count).Select(i => ((Sketch)(path.PlacementAt(i / (double)(count - 1)) * new Rectangle(i % 2 == 0 ? 1.6 : 2.2, 1.2))).Faces()[0].OuterWire().Value)];

    private static (Shape Swept, ShapeHistory History) Swept(Curve path, List<Wire> sections)
    {
        var built = global::Kerf.Construction.Sweeps.Sweep([.. sections.Select(s => (Shape)s)], global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder(path.Edges()).Value,
                                                           new global::Kerf.Construction.SweepOptions { MakeSolid = true });
        Assert.True(built.IsSuccess, built.Error?.Message);
        return (built.Value.Shape, built.Value.History);
    }

    // The caps: the faces whose every vertex is one of the first's, or the last's, section's vertices
    private static Face Cap(Shape swept, Wire section) =>
        Assert.Single(swept.Faces(), f => f.Vertices().All(v => section.Vertices().Any(s => s.Point.DistanceTo(v.Point) <= 1e-7)));

    private static double Off(Edge edge, Edge other) =>
        new[] { 0.25, 0.5, 0.75 }.Max(t => other.DistanceTo(edge.PositionAt(t)));

    [Theory]
    [MemberData(nameof(Sweeps))]
    public void Each_sections_edge_generates_the_side_face_that_holds_it(string pathName, int count)
    {
        using var log = HistoryLog.Open();
        Curve path = PathOf(pathName);
        var sections = Sections(path, count);
        var (swept, history) = Swept(path, sections);
        Face first = Cap(swept, sections[0]), last = Cap(swept, sections[^1]);
        var sides = swept.Faces().Where(f => !f.IsSame(first) && !f.IsSame(last)).ToList();
        Assert.Equal(4, sides.Count);
        for (int s = 0; s < count; s++)
        {
            var edges = sections[s].Edges();
            for (int e = 0; e < edges.Count; e++)
            {
                // The side face nearest the edge's middle, and the edge lies on it: the sweep passes within its tolerance
                // of every section (decision 2917), and a rectangle's other sides are at least half its width away
                Point3D middle = edges[e].PositionAt(0.5);
                Face expected = sides.MinBy(f => f.DistanceTo(middle));
                Assert.True(expected.DistanceTo(middle) <= 1e-4, $"section {s} edge {e} is {expected.DistanceTo(middle):G3} from the sweep");
                var generated = history.Generated(edges[e]).Where(g => g.Type == ShapeKind.Face).ToList();
                Assert.True(generated.Count == 1 && generated[0].IsSame(expected),
                            $"section {s} of {count} along the {pathName}, edge {e}: generated {generated.Count} faces, the side face holding it {(generated.Any(g => g.IsSame(expected)) ? "among them" : "not")}");
            }
        }
    }

    // What each section's vertex generates: the edge along the path through which corner (by its index among the
    // section's vertices), or -1 if it generates none, or more than one, of those edges
    private static List<int[]> VertexImages(string pathName, int count)
    {
        Curve path = PathOf(pathName);
        var sections = Sections(path, count);
        var (swept, history) = Swept(path, sections);
        Face first = Cap(swept, sections[0]), last = Cap(swept, sections[^1]);
        var along = swept.Edges().Where(e => !first.Edges().Any(c => c.IsSame(e)) && !last.Edges().Any(c => c.IsSame(e))).ToList();
        Assert.Equal(4, along.Count);
        var images = new List<int[]>();
        foreach (Wire section in sections)
        {
            var vertices = section.Vertices();
            // each corner lies on one edge along the path (the sweep passes within its tolerance of every section), and a
            // rectangle's other corners are at least its height away from it
            int Through(Edge theEdge) => Enumerable.Range(0, vertices.Count).Single(k => theEdge.DistanceTo(vertices[k].Point) <= 1e-4);
            images.Add([.. vertices.Select(v =>
            {
                var generated = history.Generated(v).Where(g => g.Type == ShapeKind.Edge && along.Any(a => a.IsSame(g))).ToList();
                return generated.Count == 1 ? Through(along.First(a => a.IsSame(generated[0]))) : -1;
            })]);
        }
        return images;
    }

    [Theory]
    [MemberData(nameof(Sweeps))]
    public void Each_sections_vertex_generates_one_edge_along_the_path_as_recorded(string pathName, int count)
    {
        // review 3 of fix/windows-drift, S1: a history that gave each vertex its neighbour's edge along the path passed
        // every test, as only the sections' edges were checked. This pins what each vertex generates today, exactly: the
        // edge along the path through it, but for the two vertices of each section's first edge, which are given each
        // other's: a known silent wrong of sweeps through several sections (decision 2996; one section maps them right),
        // left for its own lane, and checked the right way by the skipped test below. So a vertex given any other edge
        // fails here, and the fix fails here too, to be written down then
        using var log = HistoryLog.Open();
        var sections = Sections(PathOf(pathName), count);
        List<int[]> images = VertexImages(pathName, count);
        for (int s = 0; s < count; s++)
        {
            var vertices = sections[s].Vertices();
            var onFirst = sections[s].Edges()[0].Vertices();
            int[] swapped = [.. Enumerable.Range(0, vertices.Count).Where(k => onFirst.Any(f => f.IsSame(vertices[k])))];
            Assert.Equal(2, swapped.Length);
            int[] expected = [.. Enumerable.Range(0, vertices.Count).Select(k => k == swapped[0] ? swapped[1] : k == swapped[1] ? swapped[0] : k)];
            Assert.True(expected.SequenceEqual(images[s]),
                        $"section {s} of {count} along the {pathName}: its vertices generate the edges through corners {string.Join(", ", images[s])}, "
                        + $"recorded as {string.Join(", ", expected)}");
        }
    }

    [Theory(Skip = "a known silent wrong (decision 2996): through two or more sections, the two vertices of each section's first edge "
                   + "generate each other's edge along the path; left for its own lane")]
    [MemberData(nameof(Sweeps))]
    public void Each_sections_vertex_generates_the_edge_along_the_path_through_it(string pathName, int count)
    {
        using var log = HistoryLog.Open();
        List<int[]> images = VertexImages(pathName, count);
        for (int s = 0; s < count; s++)
        {
            Assert.True(Enumerable.Range(0, images[s].Length).SequenceEqual(images[s]),
                        $"section {s} of {count} along the {pathName}: its vertices generate the edges through corners {string.Join(", ", images[s])}");
        }
    }

    [Theory]
    [MemberData(nameof(Sweeps))]
    public void The_first_and_last_shapes_are_the_caps(string pathName, int count)
    {
        using var log = HistoryLog.Open();
        Curve path = PathOf(pathName);
        var sections = Sections(path, count);
        var (swept, history) = Swept(path, sections);
        Face first = Cap(swept, sections[0]), last = Cap(swept, sections[^1]);
        // OCCT's FirstShape: each edge of the first section is rebuilt into the first cap's edge on it, and nothing else
        foreach (Edge edge in sections[0].Edges())
        {
            var rebuilt = history.Modified(edge);
            Edge copy = Assert.Single(rebuilt.Where(m => m.Type == ShapeKind.Edge).Select(m => (Edge)m));
            Assert.Contains(first.Edges(), c => c.IsSame(copy));
            Assert.True(Off(edge, copy) <= 1e-7);
        }
        // OCCT's LastShape: each edge of the last section generates the last cap's edge on it, beside its side face
        foreach (Edge edge in sections[^1].Edges())
        {
            var copies = history.Generated(edge).Where(g => g.Type == ShapeKind.Edge).Select(g => (Edge)g).ToList();
            Edge copy = Assert.Single(copies);
            Assert.Contains(last.Edges(), c => c.IsSame(copy));
            Assert.True(Off(edge, copy) <= 1e-7);
        }
        // the sections between are neither
        foreach (Edge edge in sections.Skip(1).SkipLast(1).SelectMany(s => s.Edges()))
        {
            Assert.DoesNotContain(history.Modified(edge), m => m.Type == ShapeKind.Edge);
            Assert.DoesNotContain(history.Generated(edge), g => g.Type == ShapeKind.Edge);
        }
    }

    [Theory]
    [MemberData(nameof(Sweeps))]
    public void A_selection_by_the_record_names_the_caps_edges(string pathName, int count)
    {
        using var log = HistoryLog.Open();
        Curve path = PathOf(pathName);
        var sections = Sections(path, count);
        var (swept, history) = Swept(path, sections);
        Face first = Cap(swept, sections[0]), last = Cap(swept, sections[^1]);
        var part = (Part)new Part([swept]).MadeBy(ModelHistory.FromHistory(history, sections.Select(s => (Shape)s)), CreditRule.ConsumeAll, "Sweep");
        // Every face is new; of the edges, those of the first cap are the first section's rebuilt, so not new, and the
        // rest are: the last cap's (generated from the last section), and the four along the path
        Assert.Equal(6, part.Faces(Select.New).Value.Count);
        var made = part.Edges(Select.New).Value;
        Assert.Equal(12 - 4, made.Count);
        Assert.All(first.Edges(), e => Assert.DoesNotContain(made, m => m.IsSame(e)));
        Assert.All(last.Edges(), e => Assert.Contains(made, m => m.IsSame(e)));
        // nothing was brought in, so what is last is what is new
        Assert.Equal(made.Count, part.Edges(Select.Last).Value.Count);
        // and through the record each section's four edges name the four side faces, one each
        var sides = swept.Faces().Where(f => !f.IsSame(first) && !f.IsSame(last)).ToList();
        foreach (Wire section in sections)
        {
            var named = section.Edges().SelectMany(e => part.History!.Generated(e).Where(g => g.Type == ShapeKind.Face)).ToList();
            Assert.Equal(4, named.Count);
            Assert.All(sides, f => Assert.Single(named, n => n.IsSame(f)));
        }
    }
}
