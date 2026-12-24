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
    public static TheoryData<int> Seeds => [.. Enumerable.Range(1000, 24), 1118, 1286, 1311];

    [Theory]
    [MemberData(nameof(Seeds))]
    public void TheRecordAgreesWithTheGeometry(int seed)
    {
        var random = new Random(seed);
        var part = HistoryRefereeParts.Make(random);
        var faults = HistoryRefereeParts.Operate(part, random)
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
