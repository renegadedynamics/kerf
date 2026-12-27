// The tags of random parts through every operation that takes them, judged by TagReferee: a tag on each face, edge and
// vertex, one step at a time (decisions 77001 to 77004)
using Kerf.Booleans;
using Kerf.Geometry;
using Xunit.Abstractions;
using Ops = Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;

public class TagCorpusTests(ITestOutputHelper output)
{
    /// <summary>A step: what it was given, first what it works on, with a tag on everything; what it made; and where it puts things.</summary>
    internal sealed record TagStep(string Name, IReadOnlyList<ModelShape> Given, ModelShape Made, TagMoves Moves);

    // KERF_TAG_SEEDS=1000-1400 runs that many instead, and reports what each operation did
    private static (int From, int To) Seeds => Environment.GetEnvironmentVariable("KERF_TAG_SEEDS")?.Split('-') is [var a, var b]
        ? (int.Parse(a, System.Globalization.CultureInfo.InvariantCulture), int.Parse(b, System.Globalization.CultureInfo.InvariantCulture)) : (0, 12);

    public static TheoryData<int> Quarters => [0, 1, 2, 3];

    [Theory]
    [MemberData(nameof(Quarters))]
    public void Every_tag_is_where_its_geometry_went_or_is_said_to_be_lost_or_unknown(int quarter)
    {
        var (from, to) = Seeds;
        var tallies = new SortedDictionary<string, TagTally>(StringComparer.Ordinal);
        var faults = new List<string>();
        for (int seed = from + quarter; seed < to; seed += 4)
            foreach (var step in Steps(new Random(seed)))
            {
                if (!tallies.TryGetValue(step.Name, out var tally))
                    tallies[step.Name] = tally = new();
                faults.AddRange(TagReferee.Faults(step.Given, step.Made, step.Moves, tally).Select(f => $"seed {seed}, {step.Name}: {f}"));
            }
        foreach (var (name, tally) in tallies)
            output.WriteLine($"{name}: {tally}");
        output.WriteLine($"{faults.Count} faults");
        Assert.True(faults.Count == 0, string.Join("\n", faults.Take(60)));
        Assert.True(tallies.Values.Sum(t => t.Pieces.Values.Sum(p => p.Has)) > 1000);
    }

    /// <summary>
    /// Seeds of longer runs on which a record was believed that shouldn't have been: a fillet's of a run of edges, a shell's edge,
    /// a solid's offset, an offset of faces, a tool's face that shares a sliver with the part's; or on which the referee was wrong:
    /// slivers of a revolved edge (3007), rounds that swallow an edge (3011), solids that touch (3016), a run's one long round.
    /// </summary>
    [Theory]
    [InlineData(1087)]
    [InlineData(2002)]
    [InlineData(2031)]
    [InlineData(2075)]
    [InlineData(2080)]
    [InlineData(2111)]
    [InlineData(2145)]
    [InlineData(3007)]
    [InlineData(3011)]
    [InlineData(3016)]
    [InlineData(3150)]
    [InlineData(5004)]
    [InlineData(5052)]
    [InlineData(5071)]
    [InlineData(5100)]
    [InlineData(6051)]
    [InlineData(6058)]
    [InlineData(6065)]
    [InlineData(3004)]
    [InlineData(8005)]
    [InlineData(8053)]
    public void Seeds_that_once_misled_a_tag_no_longer_do(int seed) =>
        Assert.Equal("", string.Join("\n", Steps(new Random(seed)).SelectMany(step => TagReferee.Faults(step.Given, step.Made, step.Moves).Select(f => $"seed {seed}, {step.Name}: {f}"))));

    /// <summary>
    /// The referee sees a tag moved to another piece, one put on a piece as well, and one taken off one of the pieces that have it,
    /// in every operation, of each kind of thing tagged and on each kind of piece; without which its silence would say nothing.
    /// KERF_TAG_PLANTS=20-25 plants in those seeds instead, and reports what is missed for each.
    /// </summary>
    [Fact]
    public void Tags_moved_added_and_dropped_are_each_caught()
    {
        var (from, to) = Environment.GetEnvironmentVariable("KERF_TAG_PLANTS")?.Split('-') is [var x, var y]
            ? (int.Parse(x, System.Globalization.CultureInfo.InvariantCulture), int.Parse(y, System.Globalization.CultureInfo.InvariantCulture)) : (20, 22);
        const int most = 4;
        var counts = new SortedDictionary<string, (int Planted, int Missed)>(StringComparer.Ordinal);
        var missed = new List<string>();
        int known = 0;
        for (int seed = from; seed < to; seed++)
        {
            var random = new Random(seed);
            foreach (var step in Steps(new Random(seed)))
            {
                var referee = new TagReferee(step.Given, step.Made, step.Moves);
                var kinds = step.Moves.Kinds.ToList();
                var pieces = kinds.SelectMany(k => Things(step.Made, k)).ToList();
                // Only a tag that is told can be told wrongly
                var told = step.Given.SelectMany(g => g.Tags.Select(t => (Tag: t, Of: g.Tagged(t).Value[0].Type)))
                    .Where(t => step.Made.Tagged(t.Tag).IsSuccess).ToList();
                foreach (var of in kinds)
                    foreach (var on in kinds)
                    {
                        var tags = told.Where(t => t.Of == of).Select(t => t.Tag).OrderBy(_ => random.Next()).ToList();
                        int added = 0, moved = 0, dropped = 0;
                        foreach (var tag in tags)
                        {
                            var has = step.Made.Tagged(tag).Value.Select(s => (IShape)s.AsShape()).ToList();
                            var others = pieces.Where(p => p.AsShape().Type == on && !has.Any(h => h.AsShape().IsSame(p.AsShape()))).ToList();
                            if (others.Count > 0 && added++ < most)
                                Plant("added", tag, [.. has, others[random.Next(others.Count)]], others.Count);
                            // And to the one of its kind nearest to one it is on, the likeliest mistake
                            if (others.Count > 0 && added <= most && has.FirstOrDefault(h => h.AsShape().Type == on) is { } was)
                            {
                                var near = others.MinBy(o => Middle(o).DistanceTo(Middle(was)))!;
                                Plant("added beside", tag, [.. has, near], others.Count);
                                Plant("moved beside", tag, [near], others.Count);
                            }
                            if (others.Count > 0 && moved++ < most)
                                Plant("moved", tag, [others[random.Next(others.Count)]], others.Count);
                            // A corner with no round of its own in a rounded offset may have its tag on any of what is round it, one or
                            // several, so one of them dropped is no fault
                            bool free = step.Moves.Faces is { Rounded: true } && of == ShapeKind.Vertex && has.Count > 1 && has.All(h => h.AsShape().Type != ShapeKind.Face);
                            if (!free && has.FirstOrDefault(h => h.AsShape().Type == on) is { } one && dropped++ < most)
                                Plant("dropped", tag, [.. has.Where(h => h != one)], 0, one);
                        }
                    }

                static Point3D Middle(IShape shape) => TagReferee.Samples(shape.AsShape()) is { Count: > 0 } at ? new(at.Average(p => p.X), at.Average(p => p.Y), at.Average(p => p.Z)) : default;

                void Plant(string how, string tag, List<IShape> to, int of, IShape? off = null)
                {
                    var made = step.Made.WithoutTagCore(tag);
                    if (to.Count > 0)
                        made = made.WithTagsCore(to.Select(t => (tag, t)).ToList(), "tags");
                    bool caught = referee.Faults(made).Count > 0;
                    var on = off ?? to[^1];
                    string kind = $"{step.Name}, {step.Given.First(g => g.Tags.Contains(tag)).Tagged(tag).Value[0].Type} {how} {on.AsShape().Type}";
                    var (planted, lost) = counts.GetValueOrDefault(kind);
                    counts[kind] = (planted + 1, lost + (caught ? 0 : 1));
                    // Which of a few corners near one a rounded offset put it to isn't shown by where it is (TagReferee.Closest)
                    bool cannot = step.Moves.Faces is { Rounded: true } && kind.Contains(", Vertex ", StringComparison.Ordinal) && on.AsShape().Type != ShapeKind.Face;
                    if (!caught && cannot)
                        known++;
                    if (!caught && !cannot)
                        missed.Add($"seed {seed}, {kind}: {tag} of {TagReferee.Name(step.Given.First(g => g.Tags.Contains(tag)).Tagged(tag).Value[0].AsShape())}, {TagReferee.Name(on.AsShape())}");
                }
            }
        }
        foreach (var (kind, (planted, lost)) in counts.Where(c => c.Value.Missed > 0))
            output.WriteLine($"{kind}: {lost} of {planted} missed");
        output.WriteLine($"{counts.Values.Sum(c => c.Planted)} planted, {missed.Count} missed, and {known} on the corners of rounded offsets");
        Assert.True(known * 200 < counts.Values.Sum(c => c.Planted), $"{known} on the corners of rounded offsets");
        Assert.True(missed.Count == 0, string.Join("\n", missed.Take(200)));
        Assert.True(counts.Values.Sum(c => c.Planted) > 1000);
    }

    /// <summary>A chain of cuts, joins, fillets and moves, each step judged: a tag lasts through all of them.</summary>
    [Theory]
    [InlineData(1)]
    [InlineData(2)]
    [InlineData(3)]
    public void Tags_last_through_a_chain_of_steps(int seed)
    {
        var r = new Random(seed);
        Part part = Tagged("p", HistoryPart(r, true));
        string[] first = [.. part.Tags];
        var ended = new HashSet<string>();
        for (int i = 0; i < 8; i++)
        {
            var other = Tagged($"t{i}", HistoryPart(r, false));
            var (given, made, moves) = r.Next(5) switch
            {
                0 => ((ModelShape[])[part, other], part.Add(other), TagMoves.None),
                1 or 2 => ([part, other], part.Subtract(other), TagMoves.Cut),
                3 when part.Edges() is var edges => ([part], Ops.Fillet(part, [edges[r.Next(edges.Count)]], 0.5), Rounds(6)),
                _ => ([part], Ops.Chamfer(part, [part.Edges()[r.Next(part.Edges().Count)]], 0.4), Rounds(6)),
            };
            if (made is not { IsSuccess: true, Value: { IsEmpty: false } next })
                continue;
            var faults = TagReferee.Faults(given, next, moves);
            Assert.True(faults.Count == 0, $"seed {seed}, step {i}: " + string.Join("\n", faults));
            part = Placement.Rotation(z: Angle.FromDegrees(11 * i)) * Placement.Translation(1, 0, 0) * next;
            // Everything given first is found, or was said to be lost or unknown on the way, then or before
            foreach (var w in next.WarningHistory.All().Where(w => w.Code == ModelingDiagnostics.TagLost || w.Code == ModelingDiagnostics.TagUnknown))
                ended.UnionWith(w.Ids);
            Assert.All(first, tag => Assert.True(part.Tagged(tag).IsSuccess || ended.Contains(tag), tag));
        }
        Assert.Contains(first, tag => part.Tagged(tag).IsSuccess);
    }

    // ---- the parts ----

    private static Part HistoryPart(Random r, bool box)
    {
        double Grid(int low, int high) => 2.5 * r.Next(low, high);
        Part part = (box ? 0 : r.Next(7)) switch
        {
            0 or 1 or 2 => new Box(Grid(3, 8), Grid(3, 8), Grid(2, 6)),
            3 or 4 => new Cylinder(Grid(1, 4), Grid(2, 7)),
            5 => new Cone(Grid(2, 4), Grid(0, 2), Grid(2, 6)),
            _ => new Sphere(Grid(1, 4)),
        };
        if (!box && r.Next(4) == 0)
            part = Placement.Rotation(x: Angle.FromDegrees(90 * r.Next(4)), y: Angle.FromDegrees(r.Next(3) == 0 ? 30 : 90)) * part;
        return Placement.Translation(Grid(-2, 3), Grid(-2, 3), Grid(-2, 3)) * part;
    }

    private static Sketch Flat(Random r)
    {
        double Grid(int low, int high) => 2.5 * r.Next(low, high);
        Sketch sketch = r.Next(3) == 0 ? new Circle(Grid(2, 5)) : new Rectangle(Grid(3, 9), Grid(3, 9));
        return Placement.Translation(Grid(-1, 2), Grid(-1, 2), 0) * sketch;
    }

    private static IEnumerable<IShape> Things(ModelShape shape, ShapeKind kind) => kind switch
    {
        ShapeKind.Vertex => shape.Vertices().Select(s => (IShape)s),
        ShapeKind.Edge => shape.Edges().Select(s => (IShape)s),
        _ => shape.Faces().Select(s => (IShape)s),
    };

    /// <summary>The object with no tag but one of its own on each vertex, edge and face, starting with a prefix.</summary>
    internal static T Tagged<T>(string prefix, T shape) where T : ModelShape
    {
        ModelShape bare = shape;
        foreach (var tag in shape.Tags)
            bare = bare.WithoutTagCore(tag);
        return (T)bare.WithTagsCore(new[] { ShapeKind.Face, ShapeKind.Edge, ShapeKind.Vertex }
            .SelectMany(k => Things(bare, k).Select((s, i) => ($"{prefix}-{k.ToString()[0]}{i}", s))).ToList(), "tags");
    }

    private static TagMoves Rounds(double reach) => new() { Rounds = reach };

    private static TagMoves Moved(FaceMoves faces) => new() { Faces = faces };

    private static TagMoves Up(double low, double high, params double[] ends) => new() { Sweep = TagSweep.Up(low, high, ends) };

    private static TagMoves Through { get; } = new() { Sections = true };

    public static TheoryData<string, double> Crossings
    {
        get
        {
            var all = new TheoryData<string, double>();
            foreach (var name in (string[])["plus", "tee", "U", "plus pocket", "slotted"])
                foreach (double size in (double[])[0.25, 0.5, 1, 1.5])
                    all.Add(name, size);
            return all;
        }
    }

    /// <summary>
    /// Edges in one line with others have rounds on the surfaces of theirs: each round has the tag of its own edge and of no
    /// other (review 1 of 77006), with all of a level's edges rounded or chamfered, or the long ones alone.
    /// </summary>
    [Theory]
    [MemberData(nameof(Crossings))]
    public void Rounds_on_edges_in_one_line_have_their_own_edges_tags(string shape, double size)
    {
        static Part Plus(double length, double width, double height) => (Part)(new Box(length, width, height) + new Box(width, length, height));
        Part part = shape switch
        {
            "plus" => Plus(24, 6, 6),
            "tee" => (Part)(new Box(24, 6, 6) + Placement.Translation(0, 6, 0) * new Box(6, 12, 6)),
            "U" => (Part)(new Box(24, 24, 6) - Placement.Translation(0, 6, 0) * new Box(8, 24, 20)),
            "slotted" => (Part)(new Box(24, 24, 6) - new[] { -6.0, 6 }.Select(x => Placement.Translation(x, 0, 3) * new Box(4, 30, 6)).ToArray()),
            _ => (Part)(new Box(30, 30, 6) - Plus(20, 5, 20)),
        };
        part = Tagged("p", part);
        var level = part.Edges().Where(e => Math.Abs(e.PositionAt(0).Z - 3) < 1e-6 && Math.Abs(e.PositionAt(1).Z - 3) < 1e-6
                                            && (shape != "plus pocket" || Math.Abs(e.Center().X) < 11 && Math.Abs(e.Center().Y) < 11)).ToList();
        int told = 0;
        foreach (var edges in (List<Edge>[])[level, [.. level.Where(e => e.Length > 7)]])
            foreach (var made in (Result<Part>[])[Ops.Fillet(part, edges, size), Ops.Chamfer(part, edges, size)])
                if (made.TryGetValue(out var rounded))
                {
                    Assert.Empty(TagReferee.Faults([part], rounded, Rounds(12 * size)));
                    // Without which that would say nothing: another edge's round given a tag as well is seen
                    var own = part.TagsOf(edges[0])[0];
                    var others = edges.Skip(1).SelectMany(e => rounded.Tagged(part.TagsOf(e)[0]) is { IsSuccess: true, Value: var on } ? on.Where(s => s.Type == ShapeKind.Face) : [])
                        .Where(f => !rounded.TagsOf(f).Contains(own)).ToList();
                    Assert.NotEmpty(TagReferee.Faults([part], rounded.WithTag(own, others[^1]), Rounds(12 * size)));
                    told += edges.Count(e => rounded.Tagged(part.TagsOf(e)[0]).IsSuccess);
                }
        output.WriteLine($"{told} told");
        Assert.True(told > 0);
    }

    /// <summary>The middle section of a loft isn't its seam, and its tag isn't on it (review 1).</summary>
    [Fact]
    public void A_tag_on_a_lofts_closed_middle_section_is_not_on_its_seam()
    {
        Sketch low = new Circle(5), waist = Placement.Translation(0, 0, 10) * new Circle(3), high = Placement.Translation(0, 0, 20) * new Circle(5);
        waist = waist.WithTag("waist", waist.Edges());
        var part = Ops.Loft(new List<IShape> { low, waist, high }).Value.Part;
        // The side is made from all three sections' edges
        Assert.All(part.Tagged("waist").Value, s => Assert.Equal(ShapeKind.Face, s.Type));
        Assert.Equal(part.Faces().Count - 2, part.Tagged("waist").Value.Count);
    }

    /// <summary>A tool standing on a part takes nothing away and gives the part's face none of its tags.</summary>
    [Fact]
    public void A_tool_that_only_touches_gives_the_part_no_tag()
    {
        Part part = new Box(20, 20, 10), tool = Placement.Translation(0, 0, 8) * new Box(6, 6, 6);
        part = part.WithTag("top", part.Faces().Where(f => f.Center().Z > 4.9));
        // A point on an edge of the tool that lies along the part's own goes no more to the part's edge
        Part flush = Placement.Translation(0, -20, 0) * new Box(20, 20, 10);
        flush = flush.WithTag("mark", flush.Edges().Single(e => e.Center().Y > -10.1 && e.Center().Z > 4.9), 0.25);
        Assert.Equal(ModelingDiagnostics.TagNotFound, (part - flush).TaggedPoints("mark").Error!.Code);
        tool = tool.WithTag("bottom", tool.Faces().Where(f => f.Center().Z < 5.1));
        Part cut = part - tool;
        Assert.Equal("top", Assert.Single(cut.TagsOf(cut.TaggedFace("top").Value)));
        Assert.Equal(ModelingDiagnostics.TagNotFound, cut.Tagged("bottom").Error!.Code);
        Assert.Contains("was there before", cut.Tagged("bottom").Error!.Message, StringComparison.Ordinal);
        // The same tool let in makes the pocket's floor, which has its tag
        Assert.Equal(3, (part - Placement.Translation(0, 0, -2) * tool).TaggedFace("bottom").Value.Center().Z, 9);
    }

    /// <summary>The sides of a thickened sketch have its edges' tags, one way and both.</summary>
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void A_thickened_sketchs_sides_have_its_edges_tags(bool both)
    {
        foreach (Sketch bare in (Sketch[])[new Rectangle(10, 6), new SlotOverall(20, 8), new Circle(4), new RectangleRounded(16, 16, 3), new Circle(8) - new Circle(4)])
        {
            var sketch = Tagged("s", bare);
            var part = Ops.Thicken(sketch, 2, new() { BothDirections = both }).Value;
            Assert.Empty(TagReferee.Faults([sketch], part, both ? Up(-2, 2, -2, 2) : Up(0, 2, 0)));
            Assert.All(sketch.Edges(), e => Assert.Contains(part.Tagged(sketch.TagsOf(e)[0]).Value, s => s.Type == ShapeKind.Face));
        }
    }

    /// <summary>
    /// A slot's straight sides are each two lines, which a taper makes one side: all but the two corners between them are told
    /// (decision 77010).
    /// </summary>
    [Theory]
    [InlineData(5)]
    [InlineData(-5)]
    public void A_tapered_slot_keeps_its_tags(double degrees)
    {
        foreach (Sketch bare in (Sketch[])[new SlotOverall(20, 8), new Rectangle(30, 20) - new SlotOverall(20, 8), Placement.Rotation(x: Angle.FromDegrees(30)) * new SlotOverall(20, 8)])
        {
            var sketch = Tagged("s", bare);
            var part = Ops.Extrude(sketch, 3, new() { Taper = Angle.FromDegrees(degrees) }).Value;
            var untold = sketch.Tags.Where(t => part.Tagged(t).IsFailure).ToList();
            output.WriteLine($"{sketch.Tags.Count} tags, not found: {string.Join(" ", untold)}");
            Assert.All(sketch.Edges(), e => Assert.Single(part.Tagged(sketch.TagsOf(e)[0]).Value, s => s.Type == ShapeKind.Face));
            // Each on what lies against its edge
            foreach (var edge in sketch.Edges())
                Assert.All(part.Tagged(sketch.TagsOf(edge)[0]).Value, s => Assert.True(((IShape)s).AsShape().DistanceTo(edge.PositionAt(0.5)) < 1e-5));
            Assert.Equal(sketch.Faces()[0].InnerWires().Any() ? 0 : 2, untold.Count);
            Assert.All(untold, t => Assert.Equal(ShapeKind.Vertex, sketch.Tagged(t).Value[0].Type));
            if (sketch.Faces()[0].NormalAt().Z > 0.999)
                Assert.Empty(TagReferee.Faults([sketch], part, new() { Sweep = TagSweep.Up(0, 3, 0) with { Lean = Math.Tan(Angle.FromDegrees(degrees).Radians) } }));
        }
    }

    /// <summary>A cone's tip offset with rounded joins is a small sphere, which has the tip's tag (decision 77011).</summary>
    [Fact]
    public void A_cones_tip_has_its_tag_on_its_round()
    {
        Part cone = new Cone(5, 0, 8);
        cone = cone.WithTag("tip", cone.Vertices().Where(v => v.Point.Z > 3.9));
        var on = Ops.Offset(cone, 0.4).Value.Tagged("tip").Value;
        Assert.Single(on, s => s.Type == ShapeKind.Face && ((Face)s.AsShape()).GeometryKind == GeometryKind.Sphere);
    }

    /// <summary>
    /// A round made before lies on the surface of a new one of its size on an edge in one line with it, and isn't of that edge
    /// (decision 77012).
    /// </summary>
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void A_round_made_before_is_not_of_an_edge_rounded_after(bool tee)
    {
        Part part = (Part)(tee ? new Box(6, 24, 6) + Placement.Translation(6, 0, 0) * new Box(12, 6, 6) : new Box(24, 6, 6) + new Box(6, 24, 6));
        Edge At(Part p, double x, double y) => p.Edges().OrderBy(e => ((Shape)e).DistanceTo(new Point3D(x, y, 3))).First();
        part = Ops.Fillet(part, [At(part, 3, -7)], 0.8).Value;
        part = Tagged("p", part);
        Edge[] next = [At(part, 3, 7), At(part, 7, 3)];
        var made = Ops.Fillet(part, next, 0.8).Value;
        Assert.Empty(TagReferee.Faults([part], made, Rounds(9.6) with { Picked = next }));
        Assert.All(made.Tagged(part.TagsOf(next[0])[0]).Value, s => Assert.True(s.Center().Y > 0));
    }

    /// <summary>
    /// Solids that share an edge and corners come apart where one's face is moved: the copy still in place isn't all of what the
    /// tag was on (decision 77013).
    /// </summary>
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void A_shared_edge_that_comes_apart_is_not_told_by_the_copy_in_place(bool halves)
    {
        Part part = halves ? Ops.Split((Part)new Box(6, 6, 6), Frame3D.At(new Point3D(0, 0, 0), zDirection: new Vector3D(1, 0, 0)), Keep.Both).Value
            : (Part)(new Box(6, 6, 6) + Placement.Translation(6, 6, 0) * new Box(6, 6, 6));
        part = Tagged("p", part);
        foreach (var face in part.Faces())
            if (Ops.OffsetFaces(part, [face], 0.5).TryGetValue(out var made))
                Assert.Empty(TagReferee.Faults([part], made, Moved(new(f => ((Shape)f).IsSame((Shape)face) ? 0.5 : 0))));
        if (halves)
            return;
        var shared = part.Edges().Single(e => e.Center().DistanceTo(new Point3D(3, 3, 0)) < 1e-6);
        var moved = Ops.OffsetFaces(part, [part.Faces().First(f => Math.Abs(f.Center().Y - 3) < 1e-6 && f.Center().X < 1)], 0.5).Value;
        // The faces moved in place, the record names the moved box's edge (decision 86601) and the other's is still there: each box's
        // has the tag. It was unknown when the record named neither
        var on = moved.Tagged(part.TagsOf(shared)[0]).Value;
        Assert.Equal([3, 3.5], on.Select(s => Math.Round(((Edge)s.AsShape()).Center().Y, 6)).Order());
        Assert.All(TopoUtil.Unique(moved.Shape, ShapeKind.Solid), box => Assert.Single(on, s => TopoUtil.Unique(box, ShapeKind.Edge).Any(x => x.IsSame(s.AsShape()))));
        Assert.Equal(part.Volume + 18, moved.Volume, 1e-6);
    }

    /// <summary>Two separate squares thickened together keep their tags, one way as both.</summary>
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void Separate_faces_thickened_together_keep_their_tags(bool both)
    {
        var two = Tagged("s", (Sketch)(Placement.Translation(-8, 0, 0) * new Rectangle(8, 8) + Placement.Translation(8, 0, 0) * new Rectangle(8, 8)));
        var part = Ops.Thicken(two, 2, new() { BothDirections = both }).Value;
        Assert.All(two.Tags, t => Assert.True(part.Tagged(t).IsSuccess, t));
        Assert.Empty(TagReferee.Faults([two], part, both ? Up(-2, 2, -2, 2) : Up(0, 2, 0)));
    }

    /// <summary>Every operation that could be made of random parts, each on objects tagged afresh, or with no tags.</summary>
    internal static IEnumerable<TagStep> Steps(Random r, bool tagged = true)
    {
        T Tagged<T>(string prefix, T shape) where T : ModelShape => tagged ? TagCorpusTests.Tagged(prefix, shape) : shape;
        // An operation that fails, or throws as ToSplines and a draft that leaves nothing do, is no step to judge
        static TagStep? Step<T>(string name, ModelShape[] given, Func<Result<T>> make, TagMoves? moves = null) where T : ModelShape
        {
            try
            {
                return make().TryGetValue(out var value) && !value.IsEmpty ? new(name, given, value, moves ?? TagMoves.None) : null;
            }
            catch (InvalidOperationException)
            {
                return null;
            }
        }
        var steps = new List<TagStep?>();
        Part a = Tagged("a", HistoryPart(r, r.Next(3) > 0)), b = Tagged("b", HistoryPart(r, false)), c = Tagged("c", HistoryPart(r, false));
        steps.Add(Step("join", [a, b], () => a.Add(b)));
        steps.Add(Step("cut", [a, b], () => a.Subtract(b), TagMoves.Cut));
        steps.Add(Step("cut by two", [a, b, c], () => a.Subtract(b, c), TagMoves.Cut));
        steps.Add(Step("intersect", [a, b], () => a.Intersect(b)));
        Part part = Pick(a.Add(b)) ?? a;
        part = Tagged("p", Pick(Tagged("p", part).Subtract(c)) ?? part);
        if (r.Next(3) == 0)
            part = Placement.Rotation(z: Angle.FromDegrees(17), x: Angle.FromDegrees(5)) * part;
        ModelShape[] one = [part];

        var edges = part.Edges();
        var some = Enumerable.Range(0, 1 + r.Next(3)).Select(_ => edges[r.Next(edges.Count)]).Distinct().ToList();
        double size = r.Next(2) == 0 ? 0.5 : 1;
        steps.Add(Step("fillet", one, () => Ops.Fillet(part, some, size), Rounds(12 * size) with { Picked = some }));
        steps.Add(Step("chamfer", one, () => Ops.Chamfer(part, some, size), Rounds(12 * size) with { Picked = some }));
        var planes = part.Faces().Where(f => f.GeometryKind == GeometryKind.Plane).ToList();
        if (planes.Count > 0)
        {
            var open = planes[r.Next(planes.Count)];
            Shape opened = open;
            foreach (double wall in (double[])[-0.4, 0.4])
            {
                var options = new ModelOffsetOptions { Openings = [open], Join = wall > 0 ? JoinKind.Intersection : JoinKind.Arc };
                var shelled = Moved(new(f => ((Shape)f).IsSame(opened) ? 0 : wall, Rounded: wall < 0, Keeps: true));
                steps.Add(Step($"shell {wall}", one, () => Ops.Offset(part, wall, options), shelled));
                steps.Add(Step($"hollow {wall}", one, () => Ops.Hollow(part, wall, options), shelled));
            }
            steps.Add(Step("offset faces", one, () => Ops.OffsetFaces(part, [open], 0.5), Moved(new(f => ((Shape)f).IsSame(opened) ? 0.5 : 0))));
            var pull = open.NormalAt();
            if (part.Solids().Count == 1 && planes.FirstOrDefault(f => Math.Abs(f.NormalAt().Dot(pull)) < 1e-9) is { IsDefault: false } side)
                steps.Add(Step("draft", one, () => Ops.Draft(part, side, Frame3D.At(open.Center(), zDirection: pull), Angle.FromDegrees(3)), Moved(HistoryRefereeParts.Drafted(side, open.Center(), pull, Angle.FromDegrees(3)))));
            if (r.Next(2) == 0)
                steps.Add(Step("cut hole", one, () => Ops.CutHole(part, [Placement.FromFrame(Frame3D.At(open.Center(), zDirection: pull))], 0.7)));
        }
        steps.Add(Step("offset, round", one, () => Ops.Offset(part, 0.4), Moved(new(_ => 0.4, Rounded: true))));
        steps.Add(Step("offset, mitred", one, () => Ops.Offset(part, 0.4, new ModelOffsetOptions { Join = JoinKind.Intersection }), Moved(new(_ => 0.4))));
        var frame = Frame3D.At(Kerf.Measurement.MeasureOperations.Bounds(part.Shape, optimal: false).Value.Center + new Vector3D(0.1, 0, 0), zDirection: new Vector3D(1, r.Next(2) == 0 ? 0 : 0.3, 0));
        steps.Add(Step("split", one, () => Ops.Split(part, frame, r.Next(2) == 0 ? Keep.Both : Keep.Top)));
        var plane = Frame3D.At(new Point3D(12, 0, 0), zDirection: new Vector3D(1, 1, 0));
        var mirror = new TagMoves(Transform3D.Mirror(plane));
        steps.Add(Step("Mirrored", one, () => Made(part.Mirrored(plane)), mirror));
        steps.Add(Step("mirror", one, () => Made(Ops.Mirror(part, plane)), mirror));
        var about = new Point3D(1, 2, 3);
        steps.Add(Step("Scaled", one, () => Made(part.Scaled(1.5, about)), new(Transform3D.Scale(about, 1.5))));
        steps.Add(Step("scale", one, () => Made(Ops.Scale(part, 1.5, about)), new(Transform3D.Scale(about, 1.5))));
        steps.Add(Step("Scaled, uneven", one, () => Made(part.Scaled(new Vector3D(1, 1, 1.5), about))));
        steps.Add(Step("ToSplines", one, () => Made(part.ToSplines())));
        // A join that wasn't cleaned: faces to merge
        if (BooleanOperations.Fuse(a.Shape, b.Shape, new BooleanOptions { Simplify = false }).TryGetValue(out var raw))
        {
            var joined = Tagged("j", new Part(raw.Shape));
            steps.Add(Step("clean", [joined], () => Made(joined.Clean())));
            steps.Add(Step("clean, merging", [joined], () => Made(joined.Clean(mergeTagged: true))));
        }

        Sketch u = Tagged("u", Flat(r)), v = Tagged("v", Flat(r));
        steps.Add(Step("sketch join", [u, v], () => u.Add(v)));
        steps.Add(Step("sketch cut", [u, v], () => u.Subtract(v), TagMoves.Cut));
        steps.Add(Step("sketch intersect", [u, v], () => u.Intersect(v)));
        Sketch flat = Tagged("s", Pick(u.Add(v)) ?? u);
        ModelShape[] profile = [flat];
        var corners = flat.Vertices();
        steps.Add(Step("sketch fillet", profile, () => Ops.Fillet(flat, [corners[r.Next(corners.Count)]], 0.5), Rounds(2)));
        steps.Add(Step("sketch chamfer", profile, () => Ops.Chamfer(flat, [corners[r.Next(corners.Count)]], 0.5), Rounds(2)));
        steps.Add(Step("sketch offset", profile, () => Ops.Offset(flat, 0.5)));
        steps.Add(Step("extrude", profile, () => Ops.Extrude(flat, 5), Up(0, 5, 0)));
        steps.Add(Step("extrude, both ways", profile, () => Ops.Extrude(flat, 5, new() { BothDirections = true }), Up(-5, 5, -5, 5)));
        steps.Add(Step("extrude, taper", profile, () => Ops.Extrude(flat, 3, new() { Taper = Angle.FromDegrees(5) }), new() { Sweep = TagSweep.Up(0, 3, 0) with { Lean = Math.Tan(Angle.FromDegrees(5).Radians) } }));
        Part target = Placement.Translation(z: 12) * new Box(80, 80, 4);
        steps.Add(Step("extrude, until next", profile, () => Ops.Extrude(flat, Until.Next, target), Up(0, 10, 0)));
        Sketch away = Tagged("s", Placement.Translation(40, 0, 0) * flat);
        steps.Add(Step("revolve a quarter", [away], () => Ops.Revolve(away, Axis3D.YAxis, Angle.FromDegrees(90)), new() { Sweep = TagSweep.AboutY(Math.PI / 2) }));
        steps.Add(Step("revolve", [away], () => Ops.Revolve(away, Axis3D.YAxis), new() { Sweep = TagSweep.AboutY(2 * Math.PI) }));
        if (Ops.Sweep(flat, new Line(new Point3D(0, 0, 0), new Point3D(0, 0, 10))).TryGetValue(out var swept))
            steps.Add(new("sweep", profile, swept.Shape, Up(0, 10, 0)));
        steps.Add(Step("thicken", profile, () => Ops.Thicken(flat, 2), Up(0, 2, 0)));
        steps.Add(Step("thicken, both ways", profile, () => Ops.Thicken(flat, 2, new() { BothDirections = true }), Up(-2, 2, -2, 2)));
        Sketch top = Tagged("t", Placement.Translation(z: 8) * u.Scaled(0.8));
        if (Ops.Loft(new List<IShape> { u, top }).TryGetValue(out var loft))
            steps.Add(new("loft", [u, top], loft.Part, Through));
        // Through three sections: the middle one's edges are inside the sides, or edges of the loft where it is ruled
        Sketch middle = Tagged("m", Placement.Translation(z: 4) * u.Scaled(0.6));
        foreach (var how in (LoftInterpolation[])[LoftInterpolation.Smooth, LoftInterpolation.Straight])
            if (Ops.Loft(new List<IShape> { u, middle, top }, new() { Interpolation = how }).TryGetValue(out var through))
                steps.Add(new($"loft of three, {how}", [u, middle, top], through.Part, Through));
        Curve[] lines = [.. new[] { 0.0, 4, 8 }.Select((z, i) => Tagged($"l{i}", (Curve)new Polyline([new(0, 0, z), new(6 + i, 0, z), new(6 + i, 5, z)])))];
        if (Ops.SurfaceLoft(lines).TryGetValue(out var sheet))
            steps.Add(new("surface loft of three", lines, sheet.Surface, Through));
        steps.Add(Step("sweep of three", [u, middle, top], () => Ops.Sweep(new List<IShape> { u, middle, top }, new Line(new Point3D(0, 0, 0), new Point3D(0, 0, 8)), new() { Multisection = true }).Map(s => s.Shape), Through));
        // A tool that only touches the part, standing on its top
        var floor = Kerf.Measurement.MeasureOperations.Bounds(a.Shape, optimal: false).Value;
        Part touching = Tagged("q", Placement.Translation(floor.Center.X, floor.Center.Y, floor.Maximum.Z + 2.5) * new Box(5, 5, 5));
        steps.Add(Step("cut by one that touches", [a, touching], () => a.Subtract(touching), TagMoves.Cut));

        // Rounds one after another, of one size, on edges in one line with those rounded before
        double arm = 6 + 2 * r.Next(3), across = 2.5 * r.Next(3, 6);
        Part crossed = (Part)(new Box(4 * arm, arm, arm) + Placement.Translation(0, r.Next(2) == 0 ? 0 : across, 0) * new Box(arm, 2 * across + arm, arm));
        double again = r.Next(2) == 0 ? 0.8 : 0.5;
        for (int i = 0; i < 3; i++)
        {
            Part before = Tagged("x", crossed);
            // Those still sharp at the top, all along it
            var unrounded = before.Edges().Where(e => e.GeometryKind == GeometryKind.Line && e.Length > 1 && ((double[])[0.1, 0.9]).All(t => Math.Abs(e.PositionAt(t).Z - arm / 2) < 1e-6)
                                                && before.Faces().Where(f => TopoUtil.Unique(f, ShapeKind.Edge).Any(x => x.IsSame(e))).All(f => f.GeometryKind == GeometryKind.Plane)).ToList();
            if (unrounded.Count == 0)
                break;
            var next = Enumerable.Range(0, 1 + i % 2).Select(_ => unrounded[r.Next(unrounded.Count)]).Distinct().ToList();
            steps.Add(Step("fillet again", [before], () => Ops.Fillet(before, next, again), Rounds(12 * again) with { Picked = next }));
            steps.Add(Step("chamfer again", [before], () => Ops.Chamfer(before, next, again), Rounds(12 * again) with { Picked = next }));
            crossed = (r.Next(3) == 0 ? Pick(Ops.Chamfer(before, next, again)) : Pick(Ops.Fillet(before, next, again))) ?? before;
        }

        // Solids that share an edge or a corner, and the halves of one, of which one alone is changed. Their sizes are such that no
        // move of one by 0.4 or 0.5 puts a corner just where the other has one: shapes alone don't tell two in one place apart
        double side1 = 5 + r.Next(3), side2 = 5.3 + r.Next(3);
        Part first = new Box(side1, side1, side1), other = Placement.Translation((side1 + side2) / 2, (side1 + side2) / 2, r.Next(2) == 0 ? 0 : (side1 + side2) / 2) * new Box(side2, side2, side2);
        Apart("touching", Pick(first.Add(other)));
        Apart("halves", Pick(Ops.Split(first, Frame3D.At(new Point3D(0.5, 0, 0), zDirection: new Vector3D(1, r.Next(2) == 0 ? 0 : 0.3, 0)), Keep.Both)));
        return steps.OfType<TagStep>();

        void Apart(string what, Part? made)
        {
            if (made is null)
                return;
            Part two = Tagged("w", made);
            ModelShape[] both = [two];
            var flats = two.Faces();
            var wall = flats[r.Next(flats.Count)];
            Shape walled = wall;
            foreach (double by in (double[])[0.5, -0.5])
                steps.Add(Step($"{what}, offset faces {by}", both, () => Ops.OffsetFaces(two, [wall], by), Moved(new(f => ((Shape)f).IsSame(walled) ? by : 0))));
            steps.Add(Step($"{what}, offset, round", both, () => Ops.Offset(two, 0.4), Moved(new(_ => 0.4, Rounded: true))));
            steps.Add(Step($"{what}, offset, mitred", both, () => Ops.Offset(two, 0.4, new ModelOffsetOptions { Join = JoinKind.Intersection }), Moved(new(_ => 0.4))));
            steps.Add(Step($"{what}, offset inwards", both, () => Ops.Offset(two, -0.4, new ModelOffsetOptions { Join = JoinKind.Intersection }), Moved(new(_ => -0.4))));
            steps.Add(Step($"{what}, shell", both, () => Ops.Offset(two, 0.4, new ModelOffsetOptions { Openings = [wall], Join = JoinKind.Intersection }), Moved(new(f => ((Shape)f).IsSame(walled) ? 0 : 0.4, Keeps: true))));
            var sharp = two.Edges();
            List<Edge> one1 = [sharp[r.Next(sharp.Count)]];
            steps.Add(Step($"{what}, fillet", both, () => Ops.Fillet(two, one1, 0.5), Rounds(6) with { Picked = one1 }));
            steps.Add(Step($"{what}, chamfer", both, () => Ops.Chamfer(two, one1, 0.5), Rounds(6) with { Picked = one1 }));
            steps.Add(Step($"{what}, cut", [two, c], () => two.Subtract(c), TagMoves.Cut));
        }

        static Result<T> Made<T>(T value) where T : ModelShape => Result<T>.Success(value);

        static T? Pick<T>(Result<T> made) where T : ModelShape => made.TryGetValue(out var value) && !value.IsEmpty ? value : null;
    }
}
