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

    // How many edges and corners of the round offsets are said to be unknown, though the referee could place them: what they met
    // at one end isn't what they meet now, so by the faces round them they could be others (decision 74003). None anywhere else
    private static readonly Dictionary<int, int> Unknown = new() { [1000] = 2, [1009] = 4, [1011] = 1, [1118] = 5, [1286] = 2 };

    [Theory]
    [MemberData(nameof(Seeds))]
    public void TheRecordAgreesWithTheGeometry(int seed)
    {
        var random = new Random(seed);
        var part = HistoryRefereeParts.Make(random);
        // An edge a round offset can't tell from another between the same two faces is said to be unknown: that is right. A shell
        // whose record doesn't name everything it kept has none, and says so when asked (decision 2763)
        var unknown = new List<string>();
        var faults = HistoryRefereeParts.Operate(part, random).Where(o => o.Made.History is not null || !o.Name.StartsWith("shell", StringComparison.Ordinal))
            .SelectMany(o => HistoryReferee.Faults(o.Made.History!, part, o.Made, o.Moves, unknown).Select(f => $"{o.Name}: {f}")).ToList();
        Assert.True(faults.Count == 0, string.Join("\n", faults));
        Assert.True(unknown.Count == Unknown.GetValueOrDefault(seed), $"{unknown.Count} unknown\n{string.Join("\n", unknown)}");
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

    /// <summary>
    /// A cylinder cut flat has two lines between the same two faces. With one chamfered the faces share one edge, and an offset that
    /// swallows the chamfer and the other line's corner leaves them sharing one again: the wrong one, along the wall the other
    /// way round (decision 74003). What became of the line and its ends is unknown.
    /// </summary>
    [Theory]
    [InlineData(0.3, -1.2, true)]
    [InlineData(0.1, -0.8, true)]
    [InlineData(0.3, -0.8, false)]
    public void AnEdgeIsntTiedToAnotherCornerOfItsFaces(double chamfer, double offset, bool swallowed)
    {
        var cut = ((Part)new Cylinder(8, 10)).Subtract(Placement.Translation(10, 0, 0) * new Box(12, 30, 30)).Value;
        var chamfered = Ops.Chamfer(cut, [cut.Edges().Single(e => e.GeometryKind == GeometryKind.Line && Math.Abs(e.Center().X - 4) < 1e-9 && e.Center().Y < -1)], chamfer).Value;
        var part = (Part)chamfered.Subtract(Placement.Translation(2.8, 5.43, 0) * new Cylinder(0.6, 40)).Value;
        var made = Ops.Offset(part, offset).Value;
        var line = part.Edges().Single(e => e.GeometryKind == GeometryKind.Line && e.Center().DistanceTo(new Point3D(4, Math.Sqrt(48), 0)) < 1e-6);
        foreach (var gone in (IEnumerable<Shape>)[line, .. line.Vertices().Select(v => (Shape)v)])
        {
            Assert.Empty(made.History!.Generated(gone));
            Assert.Empty(made.History.Modified(gone));
        }
        // The hole has taken the line's place. Where the chamfer is swallowed the two faces meet along the other line's place alone,
        // where it is still there they meet nowhere and the line is gone
        var meet = made.Edges().Where(e => ((double[])[0.1, 0.5, 0.9]).All(t => e.PositionAt(t) is var p
            && Math.Abs(p.X - 4 - offset) < 1e-6 && Math.Abs(Math.Sqrt(p.X * p.X + p.Y * p.Y) - 8 - offset) < 1e-6)).ToList();
        Assert.Equal(swallowed ? 1 : 0, meet.Count);
        Assert.All(meet, e => Assert.True(e.Center().Y < 0));
        Assert.Equal(!swallowed, made.History!.IsRemoved(line));
        if (swallowed)
            Assert.False(made.EdgesMadeBy(made).IsSuccess);
    }

    /// <summary>The same between two planes of a pocketed part (a reviewer's random part, 90259), offset outwards.</summary>
    [Fact]
    public void AnEdgeOfAPocketIsntTiedToOneAcrossIt()
    {
        var part = Pocketed();
        var made = Ops.Offset(part, 0.9).Value;
        var edge = part.Edges().OrderBy(e => e.Center().DistanceTo(new Point3D(2.9658, 2.814, 7.8948))).First();
        Assert.True(edge.Center().DistanceTo(new Point3D(2.9658, 2.814, 7.8948)) < 1e-3);
        Assert.DoesNotContain(made.History!.Generated(edge), g => g.Type == ShapeKind.Edge);
        Assert.Empty(made.History.Modified(edge));
    }

    internal static Part Pocketed()
    {
        var turned = Placement.Rotation(x: Angle.FromDegrees(90));
        var part = Ops.Extrude(Polygon.Make([new(0, 0, 0), new(15.525496849569258, 0, 0), new(15.525496849569258, 8.899208192877689, 0),
            new(9.98238923554298, 8.899208192877689, 0), new(9.98238923554298, 15.33269612832586, 0), new(0, 15.33269612832586, 0)]).Value, 8.394973787197365).Value;
        foreach (var tool in (Part[])[Placement.Translation(8.123132873382303, 5.81149888784499, 7.157787650174982) * turned * new Box(2.9492997829566243, 5.71389768026485, 6.633618798401961),
            Placement.Translation(0.3599201513736562, 0.6144217257595758, 4.859156020613276) * new Box(5.211736540874344, 4.988172591658389, 6.071379386853138),
            Placement.Translation(3.9686499465485774, 0.49689682523260503, 8.394973787197365) * turned * new Cone(2.75692625937840275, 0.5561, 4.0450316448905665)])
            part = (Part)part.Subtract(tool).Value;
        return part;
    }

    /// <summary>
    /// An offset the kernel makes invalid is repaired, which rebuilds some of its faces: the record named those from before the
    /// repair, which aren't in the result (decision 74004).
    /// </summary>
    [Theory]
    [InlineData(1232, JoinKind.Arc)]
    [InlineData(1038, JoinKind.Intersection)]
    public void ARepairedOffsetNamesOnlyWhatIsInTheResult(int seed, JoinKind join)
    {
        var part = HistoryRefereeParts.Make(new Random(seed));
        var offset = Ops.Offset(part, -0.4, new ModelOffsetOptions { Join = join });
        if (join == JoinKind.Intersection && offset.IsFailure)
        {
            // The one repaired here kept 4.1 mm³ within the distance of the part's faces, as near as 0.05, by a grid of points (kernel decision 89303)
            Assert.Equal("offset.face-left-out", offset.Error!.Code.Value);
            return;
        }
        var made = offset.Value;
        var present = new HashSet<Shape>(ModelHistory.TrackedSubshapes([made]), ShapeComparer.Same);
        foreach (var kind in (ShapeKind[])[ShapeKind.Face, ShapeKind.Edge, ShapeKind.Vertex])
            foreach (var source in TopoUtil.Unique(part, kind))
                Assert.All(made.History!.Modified(source).Concat(made.History.Generated(source)).Where(i => i.Type is ShapeKind.Face or ShapeKind.Edge or ShapeKind.Vertex),
                    i => Assert.Contains(i, present));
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

    /// <summary>
    /// Merged with a fillet's, chamfer's, offset's or draft's record, what made others and is gone is said to be both; a
    /// Boolean's record merges as OCCT's does, which keeps one of the two (decision 74001).
    /// </summary>
    [Fact]
    public void MergedRecordsKeepThatAMakerIsGone()
    {
        Shape a = Block.Edges()[0], b = Block.Edges()[1], c = Block.Edges()[2], d = Block.Edges()[3], e = Block.Edges()[4];
        static ModelHistory Record(params ShapeHistoryEntry[] entries) => ModelHistory.FromHistory(ShapeHistory.Create(entries));
        var first = Record(new(a, ShapeHistoryKind.Generated, [b]), new(c, ShapeHistoryKind.Modified, [d]));
        var gone = Record(new(a, ShapeHistoryKind.Removed, []), new(d, ShapeHistoryKind.Removed, []), new(d, ShapeHistoryKind.Generated, [e]));

        var merged = first.Merge(gone.KeepingMakers());
        Assert.True(merged.IsRemoved(a));
        Assert.True(Assert.Single(merged.Generated(a)).IsSame(b));
        Assert.True(merged.IsRemoved(c));
        Assert.Empty(merged.Modified(c));
        Assert.True(Assert.Single(merged.Generated(c)).IsSame(e));

        var asOcct = first.Merge(gone);
        Assert.False(asOcct.IsRemoved(a));
        Assert.True(asOcct.IsRemoved(c));
        Assert.Empty(asOcct.Generated(c));
    }

    /// <summary>
    /// A box hollowed and its cavity filled again: its bottom, sides, edges and corners are where they were, and none is called
    /// removed for the cavity's having gone (decision 74001).
    /// </summary>
    [Theory]
    [InlineData(JoinKind.Intersection)]
    [InlineData(JoinKind.Arc)]
    public void WhatStandsIsNotRemovedWhenWhatItMadeIs(JoinKind join)
    {
        var box = (Part)new Box(20, 20, 10);
        var top = box.Faces().Single(f => f.NormalAt().Z > 0.9);
        var shell = (Part)Ops.Offset(box, -2, new ModelOffsetOptions { Join = join, Openings = [top] }).Value;
        var filled = (Part)shell.Add(Placement.Translation(0, 0, 1) * new Box(16, 16, 8)).Value;

        var merged = shell.History!.Merge(filled.History);

        var present = new HashSet<Shape>(ModelHistory.TrackedSubshapes([filled.Shape]), ShapeComparer.Same);
        var parts = ModelHistory.TrackedSubshapes([box.Shape]).Where(s => s.Type != ShapeKind.Solid).ToList();
        Assert.All([.. parts.Where(present.Contains), .. parts.Where(s => merged.Modified(s).Any(present.Contains))], s => Assert.False(merged.IsRemoved(s)));
        Shape bottom = box.Faces().Single(f => f.NormalAt().Z < -0.9);
        Assert.Contains(bottom, present);
        Assert.Equal(4, TopoUtil.Unique(bottom, ShapeKind.Edge).Count(present.Contains));
        Assert.Equal(4, TopoUtil.Unique(bottom, ShapeKind.Vertex).Count(present.Contains));
        // The cavity's own floor, gone, is said to be
        Assert.All(shell.History!.Generated(bottom), floor => Assert.True(filled.History!.IsRemoved(floor)));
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
