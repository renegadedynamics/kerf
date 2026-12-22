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

    // Lane PRF3 (decision 94102): one step's lineage reads each shape's tracked sub-shapes from a memo, made once. What it
    // gives, for one shape and for several (the same twice, reversed, a null among them), is what the general way gives,
    // in the same order, and a shape asked again is given the same array
    public static TheoryData<string, string> Pairs => new()
    {
        { "box", "cut" }, { "cut", "box" }, { "filleted", "two-solids" }, { "same-solid-twice", "box" },
        { "face", "box" }, { "wire", "vertex" }, { "cut", "cut" },
    };

    [Theory]
    [MemberData(nameof(Pairs))]
    public void The_memo_gives_what_the_general_way_gives(string first, string second)
    {
        var (a, b) = (Make(first), Make(second));
        var memo = new ModelHistory.TrackedMemo();
        Shape[][] asks = [[a], [b], [a, b], [b, a], [a, default, b], [a, a.Reversed()], [a, b, a], [], [default]];
        foreach (var shapes in asks.Concat(asks))
        {
            var plain = ModelHistory.TrackedSubshapes(shapes);
            var memoed = ModelHistory.TrackedSubshapes(shapes, memo);
            // Several shapes come as a list that isn't one, as the lineage gives them (a Select over the inputs)
            var listed = ModelHistory.TrackedSubshapes(shapes.Select(s => s), memo);
            Assert.Equal(plain.Length, memoed.Length);
            Assert.Equal(plain.Length, listed.Length);
            for (int i = 0; i < plain.Length; i++)
            {
                Assert.True(plain[i].IsSameAndOriented(memoed[i]), $"{first}, {second}: sub-shape {i} differs");
                Assert.True(plain[i].IsSameAndOriented(listed[i]), $"{first}, {second}: sub-shape {i} differs (listed)");
            }
        }
        Assert.Same(memo.Of(a), ModelHistory.TrackedSubshapes([a], memo));
        // A reversed shape is another key: its sub-shapes are explored through its orientation
        var reversed = memo.Of(a.Reversed());
        var plainReversed = ModelHistory.TrackedSubshapes([a.Reversed()]);
        Assert.Equal(plainReversed.Length, reversed.Length);
        for (int i = 0; i < reversed.Length; i++)
            Assert.True(plainReversed[i].IsSameAndOriented(reversed[i]));
    }

    [Fact]
    public void Unaccounted_is_the_same_with_the_memo()
    {
        var box = new Box(20, 20, 20);
        var tool = new Cylinder(4, 40);
        var cut = box.Subtract(tool).Value.Shape;
        var record = new ModelHistory([box.Shape], [tool.Shape]);
        var plain = record.Unaccounted([box.Shape, tool.Shape], cut);
        var memoed = record.Unaccounted([box.Shape, tool.Shape], cut, new ModelHistory.TrackedMemo());
        Assert.Equal(plain.Count, memoed.Count);
        for (int i = 0; i < plain.Count; i++)
            Assert.True(plain[i].IsSameAndOriented(memoed[i]));
        Assert.NotEmpty(plain);
    }
}
