// The record of what an operation made from what, held against the geometry (kernel decisions 74001 to 74004): the referee of
// HistoryReferee.cs over random parts, faults planted to show that it sees them, and the cases the faults were traced on.
using Kerf.Geometry;
using Ops = Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;

public class HistoryTruthTests
{
    // 1118 and 1286 are fillets a limit's own builder makes, which said nothing of the edges it dropped; 1311 is a draft that splits
    // a face's edges at a seam, whose pieces were lost on the way to the record
    public static TheoryData<int> Seeds => [.. Enumerable.Range(1000, 16), 1118, 1286, 1311];

    [Theory]
    [MemberData(nameof(Seeds))]
    public void TheRecordAgreesWithTheGeometry(int seed)
    {
        var random = new Random(seed);
        var part = HistoryRefereeParts.Make(random);
        // An edge a round offset can't tell from another between the same two faces is said to be unknown: that is right. A shell
        // whose record doesn't name everything it kept has none, and says so when asked (decision 2763)
        var faults = HistoryRefereeParts.Operate(part, random).Where(o => o.Made.History is not null || !o.Name.StartsWith("shell", StringComparison.Ordinal))
            .SelectMany(o => HistoryReferee.Faults(o.Made.History!, part, o.Made, o.Moves).Select(f => $"{o.Name}: {f}")).ToList();
        Assert.True(faults.Count == 0, string.Join("\n", faults));
    }

    // A box 20 x 14 x 10 drafted, filleted and offset, for the planted faults
    private static readonly Box Block = new(20, 14, 10);

    private static Face At(Part part, Func<Point3D, bool> where) => part.Faces().Single(f => where(f.Center()));

    private static (ModelShape Made, FaceMoves Moves) Operated(string operation)
    {
        switch (operation)
        {
            case "draft":
                var side = At(Block, c => c.X > 9.9);
                return (Ops.Draft(Block, side, Frame3D.At(new Point3D(0, 0, -5), zDirection: new Vector3D(0, 0, -1)), Angle.FromDegrees(3)).Value,
                        HistoryRefereeParts.Drafted(side, new Point3D(0, 0, -5), new Vector3D(0, 0, -1), Angle.FromDegrees(3)));
            case "offset":
                return (Ops.Offset(Block, 0.4, new ModelOffsetOptions { Join = JoinKind.Intersection }).Value, new FaceMoves(_ => 0.4));
            default:
                return (Ops.Fillet(Block, [Block.Edges()[0]], 1).Value, FaceMoves.None);
        }
    }

    public static TheoryData<string, ShapeKind> Planted
    {
        get
        {
            var data = new TheoryData<string, ShapeKind>();
            foreach (var operation in (string[])["draft", "offset", "fillet"])
                foreach (var kind in (ShapeKind[])[ShapeKind.Vertex, ShapeKind.Edge, ShapeKind.Face])
                    // A fillet leaves the vertices it keeps as they are: nothing moved to plant a fault in
                    if (operation != "fillet" || kind != ShapeKind.Vertex)
                        data.Add(operation, kind);
            return data;
        }
    }

    [Theory]
    [MemberData(nameof(Planted))]
    public void ASwappedADroppedAndANeighboursRecordAreEachCaught(string operation, ShapeKind kind)
    {
        var (made, moves) = Operated(operation);
        var record = made.History!;
        Assert.Empty(HistoryReferee.Faults(record, Block, made, moves));
        // Where each went, whether the record calls it modified or, as an offset does, generated
        IReadOnlyList<Shape> Went(Shape s) => [.. record.Modified(s).Concat(record.Generated(s).Where(g => g.Type == kind))];
        ModelHistory With(Func<Shape, IReadOnlyList<Shape>> went) => ModelHistory.FromAlgorithm(
            s => s.Type == kind ? went(s) : record.Modified(s), s => s.Type == kind ? record.Generated(s).Where(g => g.Type != kind) : record.Generated(s),
            _ => true, [Block], made);
        var moved = TopoUtil.Unique(Block, kind).Where(s => Went(s).Count == 1).ToList();
        Assert.True(moved.Count >= 2, $"{moved.Count} moved");
        Assert.Empty(HistoryReferee.Faults(With(Went), Block, made, moves));
        var (a, b) = (moved[0], moved[1]);
        Assert.NotEmpty(HistoryReferee.Faults(With(s => s.IsSame(a) ? Went(b) : s.IsSame(b) ? Went(a) : Went(s)), Block, made, moves));
        Assert.NotEmpty(HistoryReferee.Faults(With(s => s.IsSame(a) ? [] : Went(s)), Block, made, moves));
        Assert.NotEmpty(HistoryReferee.Faults(With(s => s.IsSame(a) ? [.. Went(a), .. Went(b)] : Went(s)), Block, made, moves));
    }

    /// <summary>Every edge and corner of a drafted box is in the result, and was called removed (decision 74002).</summary>
    [Fact]
    public void ADraftSaysWhereEveryEdgeAndCornerWent()
    {
        var (made, _) = Operated("draft");
        var record = made.History!;
        Assert.All(ModelHistory.TrackedSubshapes([Block]).Where(s => s.Type is ShapeKind.Edge or ShapeKind.Vertex), s => Assert.False(record.IsRemoved(s)));
        // The drafted face alone is gone: the one on the tilted surface takes its place, generated from it
        var side = Assert.Single(Block.Faces(), f => record.IsRemoved(f));
        Assert.Single(record.Generated(side));
        var there = new HashSet<Shape>(ModelHistory.TrackedSubshapes([made]), ShapeComparer.Same);
        Assert.All(Block.Edges(), e => Assert.True(there.Contains(e) || record.Modified(e).Length == 1));
        Assert.All(Block.Vertices(), v => Assert.True(there.Contains(v) || record.Modified(v).Length == 1));
    }

    /// <summary>
    /// A cylinder's corners are the two ends of its seam. An offset's seam is in the kernel's list twice, so the far end could be
    /// taken for the near one (decision 74003).
    /// </summary>
    [Theory]
    [InlineData(JoinKind.Arc)]
    [InlineData(JoinKind.Intersection)]
    public void AnOffsetTiesASeamsEndsToTheirOwnEnds(JoinKind join)
    {
        foreach (var turn in (double[])[0, 90, 180])
        {
            var cylinder = Placement.Rotation(x: Angle.FromDegrees(turn)) * new Cylinder(3, 12);
            var made = Ops.Offset(cylinder, 0.4, new ModelOffsetOptions { Join = join }).Value;
            foreach (var corner in cylinder.Vertices())
                Assert.All(made.History!.Generated(corner).Concat(made.History.Modified(corner)).Where(g => g.Type == ShapeKind.Vertex),
                    g => Assert.True(((Vertex)g).Point.DistanceTo(corner.Point) < 1, $"{corner.Point} to {((Vertex)g).Point}"));
        }
    }

    /// <summary>
    /// A round offset binds nothing to an edge its faces' offsets meet in, and called it gone: every edge and corner of a box
    /// offset inwards (decision 74003). Each is told by its faces, so the edge keeps its maker.
    /// </summary>
    [Fact]
    public void ABoxOffsetInwardsKeepsItsEdgesAndCorners()
    {
        var made = Ops.Offset(Block, -1).Value;
        var record = made.History!;
        Assert.Equal(12, Block.Edges().Select(e => Assert.Single(record.Generated(e))).Distinct(ShapeComparer.Same).Count());
        Assert.Equal(8, Block.Vertices().Select(v => Assert.Single(record.Generated(v))).Distinct(ShapeComparer.Same).Count());
        Assert.Empty(HistoryReferee.Faults(record, Block, made, new FaceMoves(_ => -1, Rounded: true)));
        Assert.Equal(12, made.EdgesMadeBy(Block).Value.Count);
        Assert.Equal(6, made.FacesMadeBy(Block).Value.Count);
    }

    /// <summary>The corner where a cylinder's seam meets its opening has the rim's corner for its image (decision 74003).</summary>
    [Theory]
    [InlineData(-1)]
    [InlineData(1)]
    public void AShellTiesTheSeamsEndAtTheOpening(double wall)
    {
        var cylinder = new Cylinder(5, 12);
        var made = Ops.Offset(cylinder, wall, new ModelOffsetOptions { Join = JoinKind.Intersection, Openings = [cylinder.Faces().OrderBy(f => f.Center().Z).Last()] }).Value;
        var top = cylinder.Vertices().OrderBy(v => v.Point.Z).Last();
        var rim = (Vertex)Assert.Single(made.History!.Generated(top), g => g.Type == ShapeKind.Vertex);
        Assert.True(rim.Point.DistanceTo(new Point3D(5 + wall, 0, 6)) < 1e-6, $"{rim.Point}");
    }

    /// <summary>
    /// Corners chamfered at an angle, one group after another: each is gone, and what the step made is known. A corner that made
    /// its chamfer lost its removal where the groups' histories were merged (decision 74001).
    /// </summary>
    [Theory]
    [InlineData(20)]
    [InlineData(35)]
    [InlineData(50)]
    public void ASketchChamferedAtAnAngleSaysItsCornersAreGone(double angle)
    {
        Sketch sketch = Polygon.Make([new(0, 0, 0), new(12, 0, 0), new(9, 8, 0), new(1, 6, 0)]).Value;
        var made = Ops.Chamfer(sketch, sketch.Vertices(), 1, Angle.FromDegrees(angle)).Value;
        Assert.All(sketch.Vertices(), v => Assert.True(made.History!.IsRemoved(v)));
        Assert.Empty(made.History!.Unaccounted([sketch], made));
        Assert.Equal(4, made.EdgesMadeBy(made).Value.Count);
        Assert.Equal(4, made.EdgesMadeBy(sketch).Value.Count);
        Assert.Single(made.FacesMadeBy(sketch).Value);
    }

    /// <summary>
    /// The ends a 2D fillet or chamfer makes are its own, though it makes them from the corner it cuts away (decision 74004).
    /// </summary>
    [Theory]
    [InlineData(true, true)]
    [InlineData(true, false)]
    [InlineData(false, true)]
    [InlineData(false, false)]
    public void ACornerCutAwayLeavesItsEndsToTheStep(bool sketch, bool fillet)
    {
        Sketch face = Polygon.Make([new(0, 0, 0), new(12, 0, 0), new(9, 8, 0), new(1, 6, 0)]).Value;
        ModelShape given = sketch ? face : new Polyline([new(0, 0, 0), new(12, 0, 0), new(9, 8, 0), new(1, 6, 0)], close: true);
        var corners = given.Vertices().Take(3).ToList();
        var made = (fillet ? Ops.Fillet(given, corners, 0.5) : Ops.Chamfer(given, corners, 0.5)).Value;
        Assert.Equal(6, made.VerticesMadeBy(made).Value.Count);
        Assert.Single(made.VerticesMadeBy(given).Value);
        Assert.Equal(3, made.EdgesMadeBy(made).Value.Count);
        Assert.Equal(4, made.EdgesMadeBy(given).Value.Count);
    }

    /// <summary>Every edge of a box with a hole, filleted, is gone, though each made its fillet (decision 74001).</summary>
    [Fact]
    public void EveryEdgeFilletedIsRemoved()
    {
        var holed = ((Part)Block).Subtract(new Cylinder(3, 40)).Value;
        var made = Ops.Fillet(holed, holed.Edges(), 2).Value;
        // All but the hole's seam, which is cut short
        Assert.Equal(14, holed.Edges().Count(e => made.History!.IsRemoved(e)));
        Assert.Single(holed.Edges(), e => made.History!.Modified(e).Length > 0);
        Assert.All(holed.Vertices(), v => Assert.True(made.History!.IsRemoved(v)));
    }

    /// <summary>A draft's record followed by an offset's names nothing the last result hasn't (decision 74004).</summary>
    [Fact]
    public void ADraftThenAnOffsetMergedNamesOnlyWhatIsThere()
    {
        var (drafted, moves) = Operated("draft");
        var made = Ops.Offset(drafted, 1, new ModelOffsetOptions { Join = JoinKind.Intersection }).Value;
        var merged = drafted.History!.Merge(made.History);
        Assert.Empty(HistoryReferee.Faults(merged, Block, made, moves with { Offsets = _ => 1 }));
        Assert.Equal(12, Block.Edges().Select(e => Assert.Single(merged.Generated(e))).Distinct(ShapeComparer.Same).Count());
        Assert.All(Block.Edges(), e => Assert.True(merged.IsRemoved(e)));
    }

    /// <summary>What an algorithm says nothing of is unknown, not removed (decision 74004).</summary>
    [Fact]
    public void SilenceIsNotRemoval()
    {
        var other = new Box(1, 1, 1);
        var gone = Block.Edges()[0];
        var record = ModelHistory.FromAlgorithm(_ => [], _ => [], s => s.IsSame(gone), [Block], other);
        Assert.True(record.IsRemoved(gone));
        Assert.All(Block.Edges().Skip(1), e => Assert.False(record.IsRemoved(e)));
        Assert.All(Block.Faces(), f => Assert.False(record.IsRemoved(f)));
        Assert.Contains(record.Unaccounted([Block], other), s => s.IsSame(Block.Edges()[1]));
        Assert.DoesNotContain(record.Unaccounted([Block], other), s => s.IsSame(gone));
    }
}
