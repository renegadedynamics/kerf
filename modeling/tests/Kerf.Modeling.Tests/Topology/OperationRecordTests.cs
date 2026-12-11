// What each operation records of what it made, for Select.New and Select.Last (Swarf's "made by this operation" rule).
using Kerf.Geometry;
using Ops = Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;

public class OperationRecordTests
{
    private static readonly Rectangle Profile = new(10, 20);

    // ---- the objects: everything in them is new ----

    [Fact]
    public void AnObjectIsAllNew()
    {
        var box = new Box(1, 2, 3);
        Assert.NotNull(box.History);
        Assert.Empty(box.History!.ExistingInputs);
        Assert.Equal(6, box.Faces(Select.New).Value.Count);
        Assert.Equal(12, box.Edges(Select.Last).Value.Count);
        Assert.Equal(4, Profile.Edges(Select.New).Value.Count);
        Assert.Equal(2, new Line(new Point3D(0, 0, 0), new Point3D(1, 0, 0)).Vertices(Select.New).Value.Count);
        // Moved, it still is
        Assert.Equal(8, (Placement.Translation(5, 5, 5) * new Box(1, 2, 3)).Vertices(Select.New).Value.Count);
    }

    // ---- extrusions ----

    [Fact]
    public void AnExtrusionsSidesAndFarEndAreNew()
    {
        foreach (var clean in new[] { true, false })
        {
            var block = Ops.Extrude(Profile, 5, new ModelExtrudeOptions { Clean = clean }).Value;
            var made = block.Faces(Select.New).Value;
            // the four sides and the top; the bottom is the profile itself
            Assert.Equal(5, made.Count);
            Assert.DoesNotContain(made, f => f.Center().Z < 1e-9);
            // the sides' edges and the top's, not the profile's
            var rim = block.Edges(Select.New).Value;
            Assert.Equal(8, rim.Count);
            Assert.All(rim, e => Assert.True(e.Center().Z > 1e-9));
            Assert.Equal(4, block.Vertices(Select.New).Value.Count);
            // what the profile's edges made: the sides
            Assert.All(Profile.Edges(), e => Assert.Single(block.History!.Generated(e), s => s.IsFace()));
        }
    }

    /// <summary>The kernel copies a profile it has to write into, and names the copy: it isn't new.</summary>
    [Fact]
    public void AnExtrusionOfACopiedProfileIsRecordedToo()
    {
        var holed = Ops.Extrude(Profile - new Circle(2), 5).Value;
        Assert.Equal(7, holed.Faces().Count);
        Assert.Equal(6, holed.Faces(Select.New).Value.Count);
        Assert.DoesNotContain(holed.Faces(Select.New).Value, f => f.Center().Z < 1e-9);
        Assert.Equal(10, holed.Edges(Select.New).Value.Count);
    }

    [Fact]
    public void AnExtrusionBothWaysIsAllNew()
    {
        // the profile is inside, gone
        var both = Ops.Extrude(Profile, 5, new ModelExtrudeOptions { BothDirections = true }).Value;
        Assert.Equal(6, both.Faces(Select.New).Value.Count);
        Assert.Equal(12, both.Edges(Select.New).Value.Count);
    }

    [Fact]
    public void AnExtrusionUpToAFaceMakesItsCap()
    {
        var target = Placement.Translation(z: 10) * new Box(30, 30, 2);
        var block = Ops.Extrude(Profile, Until.Next, target).Value;
        var made = block.Faces(Select.New).Value;
        Assert.Equal(5, made.Count);
        Assert.Contains(made, f => Math.Abs(f.Center().Z - 9) < 1e-6);
        Assert.DoesNotContain(made, f => f.Center().Z < 1e-9);
    }

    [Fact]
    public void ARelocatedExtrusionAnswersWhereItIs()
    {
        var block = Placement.Translation(100, 0, 0) * Ops.Extrude(Profile, 5).Value;
        Assert.Equal(5, block.Faces(Select.New).Value.Count);
        Assert.All(block.Faces(Select.New).Value, f => Assert.True(f.Center().X > 90));
    }

    // ---- revolutions ----

    [Fact]
    public void ARevolutionsSidesAndEndAreNew()
    {
        var quarter = Ops.Revolve(Placement.Translation(20) * Profile, Axis3D.YAxis, Angle.FromDegrees(90)).Value;
        // the four sides and the end; the start is the profile's copy
        Assert.Equal(5, quarter.Faces(Select.New).Value.Count);
        Assert.Equal(8, quarter.Edges(Select.New).Value.Count);
        var whole = Ops.Revolve(Placement.Translation(20) * Profile, Axis3D.YAxis).Value;
        Assert.Equal(4, whole.Faces(Select.New).Value.Count);
        // its seams are the profile's edges, copied
        Assert.Equal(4, whole.Edges(Select.New).Value.Count);
        Assert.Empty(whole.Vertices(Select.New).Value);
    }

    // ---- offsets and mirrors ----

    [Fact]
    public void ASolidsOffsetIsAllNew()
    {
        var grown = Ops.Offset(new Box(10, 10, 10), 1).Value;
        Assert.Equal(26, grown.Faces().Count);
        Assert.Equal(26, grown.Faces(Select.New).Value.Count);
        Assert.Equal(26, grown.Faces(Select.Last).Value.Count);
    }

    /// <summary>A mirror's copy is its input's faces mirrored, each modified from one: nothing is new.</summary>
    [Fact]
    public void AMirrorMakesNothingNew()
    {
        var box = new Box(10, 10, 10);
        var mirrored = Ops.Mirror(box, Frame3D.YZ.Offset(10));
        Assert.NotNull(mirrored.History);
        Assert.Empty(mirrored.Faces(Select.New).Value);
        Assert.Empty(mirrored.Faces(Select.Last).Value);
        Assert.All(box.Faces(), f =>
        {
            var image = Assert.Single(mirrored.History!.Modified(f));
            Assert.Contains(mirrored.Faces(), g => g.IsSame(image));
        });
    }

    // ---- the operations whose kernel record is incomplete: no record, and a failure, not a wrong list ----

    // A shell, a thickening, a sweep of a face and a taper keep records now (HistoryRecordsTests); these still don't
    // A loft, clean or not, keeps a record of its own (decision 2762): no longer among these
    public static TheoryData<string> Unrecorded => ["thicken both", "multisection sweep", "sketch offset", "given"];

    private static ModelShape Make(string name)
    {
        var path = new Line(new Point3D(0, 0, 0), new Point3D(0, 0, 10));
        var box = new Box(10, 10, 10);
        return name switch
        {
            "thicken both" => Ops.Thicken(Profile, 2, new ModelThickenOptions { BothDirections = true }).Value,
            "multisection sweep" => Ops.Sweep([Profile, Placement.Translation(z: 10) * new Rectangle(6, 12)], path, new ModelSweepOptions { Multisection = true }).Value.Shape,
            "sketch offset" => Ops.Offset((Sketch)Profile, 1).Value,
            _ => new Part(global::Kerf.Construction.Primitives.Box(1, 1, 1).Value.Shape),
        };
    }

    [Theory]
    [MemberData(nameof(Unrecorded))]
    public void WithoutARecordTheAnswerIsAFailureThatSaysWhy(string name)
    {
        var made = Make(name);
        Assert.Null(made.History);
        using var warnings = WarningLog.Open();
        var faces = made.Faces(Select.New);
        var edges = made.Edges(Select.Last);
        // Unknown is a failure, never an empty list that would read as "none"
        Assert.False(faces.IsSuccess);
        Assert.False(edges.IsSuccess);
        Assert.Equal(ModelingDiagnostics.NoHistory, faces.Error!.Code);
        Assert.Equal(ModelingDiagnostics.NoHistory, edges.Error!.Code);
        Assert.Contains("has no record of the operation that made it", faces.Error.Message);
        Assert.StartsWith("Select.New", faces.Error.Message);
        Assert.StartsWith("Select.Last", edges.Error.Message);
        Assert.NotEmpty(made.Faces());
        // Said once, in the result, not into a scope as well
        Assert.Empty(warnings.Raised);
    }

    [Fact]
    public void TheNoHistoryCodeIsStable() => Assert.Equal("modeling.no-history", ModelingDiagnostics.NoHistory.Value);

    // ---- the operations that already recorded give the same answers ----

    [Fact]
    public void TheOperationsThatRecordedBeforeAnswerAsTheyDid()
    {
        var box = new Box(10, 10, 10);
        var top = box.Edges().GroupBy(Axis3D.ZAxis).Last();
        Assert.Equal(4, Ops.Fillet(box, top, 1).Value.Faces(Select.New).Value.Count);
        Assert.Equal(12, Ops.Fillet(box, top, 1).Value.Edges(Select.New).Value.Count);
        Assert.Equal(4, Ops.Chamfer(box, top, 1).Value.Faces(Select.New).Value.Count);
        var cut = box - new Cylinder(2, 20);
        Assert.Empty(cut.Faces(Select.New).Value);
        Assert.Single(cut.Faces(Select.Last).Value);
        Assert.Equal(2, cut.Edges(Select.New).Value.Count);
        var sides = box.Faces().Where(f => Math.Abs(f.NormalAt().Z) < 0.5);
        Assert.Equal(4, Ops.Draft(box, sides, Frame3D.XY, Angle.FromDegrees(5)).Value.Faces(Select.New).Value.Count);
        // A loft's record names its sections kept, as the caps (decision 2762): its sides are new, its ends aren't, clean or not
        foreach (var clean in new[] { true, false })
        {
            var loft = Ops.Loft([Profile, Placement.Translation(z: 10) * new Circle(3)], clean: clean).Value;
            Assert.NotNull(loft.History);
            Assert.Equal(loft.Faces().Count - 2, loft.Faces(Select.New).Value.Count);
        }
    }
}
