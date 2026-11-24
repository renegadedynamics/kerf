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
        Assert.Empty(box.History!.Before);
        Assert.Equal(6, box.Faces(Select.New).Count);
        Assert.Equal(12, box.Edges(Select.Last).Count);
        Assert.Equal(4, Profile.Edges(Select.New).Count);
        Assert.Equal(2, new Line(new Point3D(0, 0, 0), new Point3D(1, 0, 0)).Vertices(Select.New).Count);
        // Moved, it still is
        Assert.Equal(8, (new Pos(5, 5, 5) * new Box(1, 2, 3)).Vertices(Select.New).Count);
    }

    // ---- extrusions ----

    [Fact]
    public void AnExtrusionsSidesAndFarEndAreNew()
    {
        foreach (var clean in new[] { true, false })
        {
            var block = Ops.Extrude(Profile, 5, new Ops.ExtrudeOptions { Clean = clean }).Value;
            var made = block.Faces(Select.New);
            // the four sides and the top; the bottom is the profile itself
            Assert.Equal(5, made.Count);
            Assert.DoesNotContain(made, f => f.Center().Z < 1e-9);
            // the sides' edges and the top's, not the profile's
            var rim = block.Edges(Select.New);
            Assert.Equal(8, rim.Count);
            Assert.All(rim, e => Assert.True(e.Center().Z > 1e-9));
            Assert.Equal(4, block.Vertices(Select.New).Count);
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
        Assert.Equal(6, holed.Faces(Select.New).Count);
        Assert.DoesNotContain(holed.Faces(Select.New), f => f.Center().Z < 1e-9);
        Assert.Equal(10, holed.Edges(Select.New).Count);
    }

    [Fact]
    public void AnExtrusionBothWaysIsAllNew()
    {
        // the profile is inside, gone
        var both = Ops.Extrude(Profile, 5, new Ops.ExtrudeOptions { Both = true }).Value;
        Assert.Equal(6, both.Faces(Select.New).Count);
        Assert.Equal(12, both.Edges(Select.New).Count);
    }

    [Fact]
    public void AnExtrusionUpToAFaceMakesItsCap()
    {
        var target = new Pos(z: 10) * new Box(30, 30, 2);
        var block = Ops.Extrude(Profile, Until.Next, target).Value;
        var made = block.Faces(Select.New);
        Assert.Equal(5, made.Count);
        Assert.Contains(made, f => Math.Abs(f.Center().Z - 9) < 1e-6);
        Assert.DoesNotContain(made, f => f.Center().Z < 1e-9);
    }

    [Fact]
    public void ARelocatedExtrusionAnswersWhereItIs()
    {
        var block = new Pos(100, 0, 0) * Ops.Extrude(Profile, 5).Value;
        Assert.Equal(5, block.Faces(Select.New).Count);
        Assert.All(block.Faces(Select.New), f => Assert.True(f.Center().X > 90));
    }

    // ---- revolutions ----

    [Fact]
    public void ARevolutionsSidesAndEndAreNew()
    {
        var quarter = Ops.Revolve(new Pos(x: 20) * Profile, Axis.Y, 90).Value;
        // the four sides and the end; the start is the profile's copy
        Assert.Equal(5, quarter.Faces(Select.New).Count);
        Assert.Equal(8, quarter.Edges(Select.New).Count);
        var whole = Ops.Revolve(new Pos(x: 20) * Profile, Axis.Y).Value;
        Assert.Equal(4, whole.Faces(Select.New).Count);
        // its seams are the profile's edges, copied
        Assert.Equal(4, whole.Edges(Select.New).Count);
        Assert.Empty(whole.Vertices(Select.New));
    }

    // ---- offsets and mirrors ----

    [Fact]
    public void ASolidsOffsetIsAllNew()
    {
        var grown = Ops.Offset(new Box(10, 10, 10), 1).Value;
        Assert.Equal(26, grown.Faces().Count);
        Assert.Equal(26, grown.Faces(Select.New).Count);
        Assert.Equal(26, grown.Faces(Select.Last).Count);
    }

    /// <summary>A mirror's copy is its input's faces mirrored, each modified from one: nothing is new.</summary>
    [Fact]
    public void AMirrorMakesNothingNew()
    {
        var box = new Box(10, 10, 10);
        var mirrored = Ops.Mirror(box, Plane.YZ.Offset(10));
        Assert.NotNull(mirrored.History);
        Assert.Empty(mirrored.Faces(Select.New));
        Assert.Empty(mirrored.Faces(Select.Last));
        Assert.All(box.Faces(), f =>
        {
            var image = Assert.Single(mirrored.History!.Modified(f));
            Assert.Contains(mirrored.Faces(), g => g.IsSame(image));
        });
    }

    // ---- the operations whose kernel record is incomplete: no record, and a warning, not a wrong list ----

    public static TheoryData<string> Unrecorded => ["taper", "sweep", "thicken", "shell", "sketch offset", "unclean loft", "given"];

    private static ModelShape Make(string name)
    {
        var path = new Line(new Point3D(0, 0, 0), new Point3D(0, 0, 10));
        var box = new Box(10, 10, 10);
        return name switch
        {
            "taper" => Ops.Extrude(Profile, 5, new Ops.ExtrudeOptions { Taper = 5 }).Value,
            "sweep" => Ops.Sweep(new Circle(2), path).Value,
            "thicken" => Ops.Thicken(Profile, 2).Value,
            "shell" => Ops.Offset(box, -1, new Ops.OffsetOptions { Openings = [box.Faces().OrderBy(Axis.Z).Last()] }).Value,
            "sketch offset" => Ops.Offset((Sketch)Profile, 1).Value,
            "unclean loft" => Ops.Loft([Profile, new Pos(z: 10) * new Circle(3)], clean: false).Value,
            _ => new Part(Solid.MakeBox(1, 1, 1)),
        };
    }

    [Theory]
    [MemberData(nameof(Unrecorded))]
    public void WithoutARecordTheAnswerIsEmptyAndSaysWhy(string name)
    {
        var made = Make(name);
        Assert.Null(made.History);
        using var warnings = Warnings.Capture();
        Assert.Empty(made.Faces(Select.New));
        Assert.Empty(made.Edges(Select.Last));
        Assert.NotEmpty(made.Faces(Select.All));
        Assert.Equal(2, warnings.Raised.Count);
        Assert.All(warnings.Raised, w => Assert.Equal(ModelingDiagnostics.NoHistory, w.Code));
        Assert.Contains("has no record of the operation that made it", warnings.Messages[0]);
        Assert.StartsWith("Select.New", warnings.Messages[0]);
        Assert.StartsWith("Select.Last", warnings.Messages[1]);
    }

    [Fact]
    public void TheNoHistoryCodeIsStable() => Assert.Equal("modeling.no-history", ModelingDiagnostics.NoHistory.Value);

    // ---- the operations that already recorded give the same answers ----

    [Fact]
    public void TheOperationsThatRecordedBeforeAnswerAsTheyDid()
    {
        var box = new Box(10, 10, 10);
        var top = box.Edges().GroupBy(Axis.Z).Last();
        Assert.Equal(4, Ops.Fillet(box, top, 1).Value.Faces(Select.New).Count);
        Assert.Equal(12, Ops.Fillet(box, top, 1).Value.Edges(Select.New).Count);
        Assert.Equal(4, Ops.Chamfer(box, top, 1).Value.Faces(Select.New).Count);
        var cut = box - new Cylinder(2, 20);
        Assert.Empty(cut.Faces(Select.New));
        Assert.Single(cut.Faces(Select.Last));
        Assert.Equal(2, cut.Edges(Select.New).Count);
        var sides = box.Faces().Where(f => Math.Abs(f.NormalAt().Z) < 0.5);
        Assert.Equal(4, Ops.Draft(box, sides, Plane.XY, 5).Value.Faces(Select.New).Count);
        var loft = Ops.Loft([Profile, new Pos(z: 10) * new Circle(3)]).Value;
        Assert.Equal(loft.Faces().Count, loft.Faces(Select.New).Count);
    }
}
