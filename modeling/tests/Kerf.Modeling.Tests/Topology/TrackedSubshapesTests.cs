// The record's helpers that every operation's lineage reads (lane PRF, decision 92202): one shape's tracked sub-shapes are
// gathered without the set that several shapes need, and a record that starts from the inputs themselves answers for them
// without gathering their sub-shapes. Each shortcut must give what the general way gives
using Ops = Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;

public class TrackedSubshapesTests
{
    public static TheoryData<string> Shapes => ["box", "filleted", "cut", "two-solids", "same-solid-twice", "face", "wire", "vertex"];

    private static Shape Make(string name)
    {
        var box = new Box(20, 20, 20);
        return name switch
        {
            "box" => box.Shape,
            "filleted" => Ops.Fillet(box, box.Edges().Take(3), 2).Value.Shape,
            "cut" => box.Subtract(new Cylinder(4, 40)).Value.Shape,
            "two-solids" => new Part([box.Shape, (Placement.Translation(30, 0, 0) * box).Shape]).Shape,
            // the same solid twice, once reversed: one of each sub-shape by IsSame
            "same-solid-twice" => Compound.Create([box.Shape, box.Shape.Reversed()]),
            "face" => (Shape)box.Faces()[0],
            "wire" => (Shape)box.Faces()[0].OuterWire().Value,
            "vertex" => (Shape)box.Vertices()[0],
            _ => throw new ArgumentException(name),
        };
    }

    [Theory]
    [MemberData(nameof(Shapes))]
    public void OneShapesSubshapesAreWhatTheSetKeeps(string name)
    {
        var shape = Make(name);
        var alone = ModelHistory.TrackedSubshapes([shape]);
        // With a null shape beside it, the general way: the set over every kind in turn, the null skipped
        var general = ModelHistory.TrackedSubshapes([shape, default]);
        Assert.Equal(general.Length, alone.Length);
        for (int i = 0; i < alone.Length; i++)
            Assert.True(alone[i].IsSameAndOriented(general[i]), $"{name}: sub-shape {i} differs");
        // Each distinct by IsSame, vertices first, then edges, faces and solids
        Assert.Equal(alone.Length, alone.Distinct(ShapeComparer.Same).Count());
        var kinds = alone.Select(s => s.Type).ToList();
        Assert.Equal(kinds.OrderBy(k => Array.IndexOf(ModelHistory.TrackedTypes, k)), kinds);
    }

    [Fact]
    public void ANullShapeAloneHasNoSubshapes() => Assert.Empty(ModelHistory.TrackedSubshapes([default]));

    [Fact]
    public void ARecordStartingFromTheInputsAnswersForThem()
    {
        var box = new Box(20, 20, 20).Shape;
        var tool = new Cylinder(4, 40).Shape;
        Assert.True(new ModelHistory([box], [tool]).AnswersFor([box, tool]));
        // Reversed inputs are the same shapes
        Assert.True(new ModelHistory([box.Reversed()], [tool]).AnswersFor([tool, box]));
    }

    [Fact]
    public void ARecordStartingFromAnInputsSubshapeAnswersForIt()
    {
        var box = new Box(20, 20, 20);
        Assert.True(new ModelHistory([box.Faces()[2]], [box.Edges()[5]]).AnswersFor([box.Shape]));
    }

    [Fact]
    public void ARecordStartingFromSomethingElseDoesnt()
    {
        var box = new Box(20, 20, 20).Shape;
        var tool = new Cylinder(4, 40).Shape;
        Assert.False(new ModelHistory([box], [tool]).AnswersFor([box]));
        Assert.False(new ModelHistory([box, new Box(1, 1, 1).Shape], []).AnswersFor([box, tool]));
        Assert.False(new ModelHistory([], []).AnswersFor([box]));
        Assert.False(new ModelHistory([box], []).AnswersFor([default(Shape)]));
    }
}
