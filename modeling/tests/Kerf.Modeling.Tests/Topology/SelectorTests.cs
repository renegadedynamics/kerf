using Ops = Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;

/// <summary>Selectors written as plain values, and found for a face, edge or vertex picked in a viewer.</summary>
public class SelectorTests
{
    private static readonly Part Holed = new Box(20, 10, 4) - new Cylinder(2, 10);

    private static readonly Shape Part =
        Ops.Fillet(Holed, Holed.Edges().GroupBy(Axis3D.ZAxis).Last().Where(GeometryKind.Line), 1).Value;

    [Fact]
    public void ASelectorIsTheSelectionItDescribes()
    {
        var selector = new Selector(ShapeKind.Face, [new Selector.OfGeometryKind(GeometryKind.Plane), new Selector.GroupByAxis(Axis3D.ZAxis, -1)]);
        Assert.Equal(Part.Faces().Where(GeometryKind.Plane).GroupBy(Axis3D.ZAxis).Last().AsShapes().ToList(), selector.Apply(Part).Value.ToList());
        Assert.Equal("Faces().Where(GeometryKind.Plane).GroupBy(Axis3D.ZAxis).Last()", selector.ToString());
        Assert.Equal(Part.Faces().Where(GeometryKind.Plane).GroupBy(Axis3D.ZAxis)[^1].AsShapes().ToList(), selector.Apply(Part).Value.ToList());
    }

    [Fact]
    public void GroupsAreIndexedFromEitherEnd()
    {
        var byX = Part.Faces().GroupBy(Axis3D.XAxis);
        Selector Group(int index) => new(ShapeKind.Face, [new Selector.GroupByAxis(Axis3D.XAxis, index)]);
        Assert.Equal(byX[2].AsShapes().ToList(), Group(2).Apply(Part).Value.ToList());
        Assert.Equal(byX[byX.Count - 2].AsShapes().ToList(), Group(-2).Apply(Part).Value.ToList());
        Assert.Equal("Faces().GroupBy(Axis3D.XAxis)[2]", Group(2).ToString());
        Assert.Equal("Faces().GroupBy(Axis3D.XAxis)[^2]", Group(-2).ToString());
        Assert.Equal("Faces().GroupBy(Axis3D.XAxis).First()", Group(0).ToString());
        // Past the groups of a changed model: nothing
        Assert.Empty(Group(99).Apply(Part).Value);
    }

    [Fact]
    public void AnInnerHoleOfAGridIsPickedByItsPlace()
    {
        var holes = Enumerable.Range(0, 16).Select(k => (Shape)new Cylinder(1, 20).Moved(Placement.At(new Point3D(-15.0 + 10 * (k % 4), -15.0 + 10 * (k / 4), 0.0))));
        var plate = new Box(40, 40, 2).Cut(holes);
        var inner = plate.Faces().Where(GeometryKind.Cylinder).GroupBy(Axis3D.XAxis)[1].GroupBy(Axis3D.YAxis)[2].Single();
        var found = Selector.For(plate, inner);
        Assert.NotEmpty(found);
        // Among all the faces, the sides and the top and bottom also group along X, ahead of the second column
        Assert.Equal("Faces().GroupBy(Axis3D.XAxis)[2].GroupBy(Axis3D.YAxis)[^2]", found[0].ToString());
    }

    [Fact]
    public void NoSelectorHoldsASimplerOne()
    {
        var box = new Box(3, 2, 1);
        var top = box.Faces().GroupBy(Axis3D.ZAxis).Last().Single();
        var found = Selector.For(box, top, count: 10);
        Assert.Single(found, s => s.Steps.Count == 1 && s.Steps[0] is Selector.GroupByAxis);
        Assert.DoesNotContain(found, s => s.Steps.Count > 1 && s.Steps[^1].Equals(new Selector.GroupByAxis(Axis3D.ZAxis, -1)));
    }

    [Fact]
    public void SelectorsAreValues()
    {
        Selector Make() => new(ShapeKind.Edge, [new Selector.ParallelTo(Axis3D.ZAxis), new Selector.GroupByKey(ShapeKey.Length, 0)]);
        Assert.Equal(Make(), Make());
        Assert.Equal(Make().GetHashCode(), Make().GetHashCode());
        Assert.NotEqual(Make(), new Selector(ShapeKind.Edge, [new Selector.ParallelTo(Axis3D.ZAxis)]));
        Assert.Equal("Edges().ParallelTo(Axis3D.ZAxis).GroupBy(ShapeKey.Length).First()", Make().ToString());
        Assert.Equal(Part.Edges().ParallelTo(Axis3D.ZAxis).GroupBy(ShapeKey.Length).First().AsShapes().ToList(), Make().Apply(Part).Value.ToList());
        KerfAssert.Throws<ArgumentException>(() => new Selector(ShapeKind.Solid, []));
    }

    [Fact]
    public void EveryFaceOfAPartHasASelector()
    {
        var faces = Part.Faces();
        foreach (var face in faces)
        {
            var found = Selector.For(Part, face);
            Assert.NotEmpty(found);
            foreach (var selector in found)
            {
                var picked = Assert.Single(selector.Apply(Part).Value);
                Assert.True(picked.IsSame(face), $"{selector} picks another face");
            }
        }
    }

    [Fact]
    public void EveryEdgeAndVertexOfABoxHasASelector()
    {
        var box = new Box(3, 2, 1);
        foreach (var edge in box.Edges())
            Assert.True(Assert.Single(Selector.For(box, edge, count: 1)[0].Apply(box).Value).IsSame(edge));
        foreach (var vertex in box.Vertices())
            Assert.True(Assert.Single(Selector.For(box, vertex, count: 1)[0].Apply(box).Value).IsSame(vertex));
    }

    [Fact]
    public void TheSimplestComesFirst()
    {
        var box = new Box(3, 2, 1);
        var top = box.Faces().GroupBy(Axis3D.ZAxis).Last().Single();
        Assert.Equal("Faces().GroupBy(Axis3D.ZAxis).Last()", Selector.For(box, top)[0].ToString());
        // A top edge along X: two steps, along the model's axes
        var edge = box.Edges().GroupBy(Axis3D.ZAxis).Last().GroupBy(Axis3D.YAxis).Last().Single();
        var simplest = Selector.For(box, edge)[0];
        Assert.Equal(2, simplest.Steps.Count);
        Assert.All(simplest.Steps, s => Assert.IsType<Selector.GroupByAxis>(s));
    }

    [Fact]
    public void AHoleIsPickedByWhatSetsItApart()
    {
        // The hole spans the part in Z, among the fillets' cylinders: told apart by a measure or a place
        var hole = Part.Faces().Where(GeometryKind.Cylinder).WithValue(ShapeKey.Radius, 2).Single();
        var found = Selector.For(Part, hole);
        Assert.NotEmpty(found);
        Assert.All(found, s => Assert.True(Assert.Single(s.Apply(Part).Value).IsSame(hole)));
    }

    [Fact]
    public void ASelectorSurvivesAChangeToTheModel()
    {
        // Found on one model, applied to a bigger one, it picks the corresponding face
        var top = Part.Faces().Where(GeometryKind.Plane).GroupBy(Axis3D.ZAxis).Last().Single();
        var selector = Selector.For(Part, top)[0];
        Part biggerHoled = new Box(30, 15, 6) - new Cylinder(3, 10);
        var bigger = Ops.Fillet(biggerHoled, biggerHoled.Edges().GroupBy(Axis3D.ZAxis).Last().Where(GeometryKind.Line), 1).Value;
        var picked = Assert.Single(selector.Apply(bigger).Value);
        Assert.Equal(3, picked.Center().Z, 6);
    }

    [Fact]
    public void ThePickMustBelongToTheShape()
    {
        KerfAssert.Throws<ArgumentException>(() => Selector.For(Part, new Box(1, 1, 1).Faces()[0]));
        KerfAssert.Throws<ArgumentException>(() => Selector.For(Part, Part));
    }

    [Fact]
    public void IndistinguishableFacesHaveNoSelector()
    {
        // Two coincident boxes side by side in a compound: either top face can't be told from the other by place alone
        var box = new Box(1, 1, 1);
        var twins = Compound.Create(((IEnumerable<Box>)[box, box.Moved(Placement.At(new Point3D(0.0, 0.0, 0.0)))]).Select(shape => ((IShape)shape).AsShape()));
        Assert.Empty(Selector.For(twins, twins.Faces().GroupBy(Axis3D.ZAxis).Last()[0]));
    }

    // ---- Ranking by total cost ----

    // Swarf's bracket: a plate with rounded corners, a bored boss with its top edges rounded, and a slot
    private static readonly Shape Bracket = MakeBracket();

    private static Shape MakeBracket()
    {
        Part plate = new Box(80, 50, 8);
        plate = Ops.Fillet(plate, plate.Edges().ParallelTo(Axis3D.ZAxis), 6).Value;
        Part body = plate + Placement.Translation(0, 0, 7) * new Cylinder(13, 14) - new Cylinder(7, 60);
        body = Ops.Fillet(body, body.Edges().GroupBy(Axis3D.ZAxis).Last(), 1.5).Value;
        return (body - Placement.Translation(0, -18, 0) * new Box(40, 6, 20)).Shape;
    }

    // A 40 x 30 x 10 plate with a boss of diameter 10 and height 10 on top
    private static readonly Shape BossPlate = (new Box(40, 30, 10) + Placement.Translation(0, 0, 10) * new Cylinder(5, 10)).Shape;

    private static void AllPickExactly(Shape shape, IEnumerable<Shape> picked, IReadOnlyList<Selector> found)
    {
        var wanted = picked.ToHashSet(ShapeComparer.Same);
        foreach (var selector in found)
        {
            var result = selector.Apply(shape).Value;
            Assert.True(result.Count == wanted.Count && wanted.SetEquals(result), $"{selector} picks something else");
        }
    }

    [Fact]
    public void TwoEndGroupsComeBeforeAnInnerGroup()
    {
        // The outer circle where the boss's rounded top meets its top face: 0.6.0 offered GroupBy(Axis3D.XAxis)[5] first
        var circle = Bracket.Edges().GroupBy(Axis3D.ZAxis).Last().GroupBy(Axis3D.XAxis).First().Single();
        var found = Selector.For(Bracket, circle);
        Assert.Equal("Edges().GroupBy(Axis3D.ZAxis).Last().GroupBy(Axis3D.XAxis).First()", found[0].ToString());
        Assert.DoesNotContain(found, s => s.ToString() == "Edges().GroupBy(Axis3D.XAxis)[5]");
        AllPickExactly(Bracket, [circle], found);
    }

    [Fact]
    public void DistanceFromTheOriginComesAfterTheAxes()
    {
        // The circle at the boss's foot: 0.6.0 offered Edges().GroupBy(ShapeKey.Distance).First() first
        var foot = BossPlate.Edges().Where(GeometryKind.Circle).GroupBy(Axis3D.ZAxis).First().Single();
        var found = Selector.For(BossPlate, foot);
        Assert.Equal(
            ["Edges().Where(GeometryKind.Circle).GroupBy(Axis3D.ZAxis).First()", "Edges().GroupBy(ShapeKey.Distance).First()", "Edges().GroupBy(Axis3D.ZAxis)[2].Where(GeometryKind.Circle)"],
            found.Select(s => s.ToString()));
        AllPickExactly(BossPlate, [foot], found);
    }

    [Fact]
    public void SinglePicksOfEveryKindArePickedExactly()
    {
        foreach (var picks in new[] { Bracket.Faces().AsShapes(), Bracket.Edges().AsShapes(), Bracket.Vertices().AsShapes() })
            foreach (var pick in picks)
            {
                var found = Selector.For(Bracket, pick);
                Assert.True(found.Count > 0, $"No selector for the {pick.Type} at {pick.Center()}");
                AllPickExactly(Bracket, [pick], found);
                Assert.All(found, s => Assert.InRange(s.Steps.Count, 0, 3));
                // A set of one is the same search
                Assert.Equal(found, Selector.For(Bracket, [pick]));
            }
    }

    // ---- Sets of picks ----

    [Fact]
    public void ABoxsTopEdgesAreItsTopGroup()
    {
        var box = new Box(20, 10, 5);
        var top = box.Edges().GroupBy(Axis3D.ZAxis).Last().AsShapes();
        var found = Selector.For(box.Shape, top);
        Assert.Equal("Edges().GroupBy(Axis3D.ZAxis).Last()", found[0].ToString());
        AllPickExactly(box, top, found);
    }

    [Fact]
    public void ABoxsVerticalEdgesAreTheOnesParallelToZ()
    {
        var box = new Box(20, 10, 5);
        var vertical = box.Edges().ParallelTo(Axis3D.ZAxis).AsShapes();
        Assert.Equal(4, vertical.Count);
        var found = Selector.For(box, vertical);
        Assert.Equal("Edges().ParallelTo(Axis3D.ZAxis)", found[0].ToString());
        AllPickExactly(box, vertical, found);
        // Every edge, in any order and with one given twice: no steps at all
        Assert.Equal("Edges()", Selector.For(box, box.Edges().Reverse().Append(box.Edges()[0]).Select(e => (Shape)e))[0].ToString());
    }

    [Fact]
    public void ASetMayNeedAFilter()
    {
        // The four holes' walls, not the boss's: cylinders, and the lower ones
        Part plate = new Box(40, 30, 10) + Placement.Translation(0, 0, 10) * new Cylinder(5, 10);
        foreach (var (x, y) in new[] { (-15.0, -10.0), (15.0, -10.0), (-15.0, 10.0), (15.0, 10.0) })
            plate -= Placement.Translation(x, y, 0) * new Cylinder(2, 20);
        var holes = plate.Faces().Where(GeometryKind.Cylinder).WithValue(ShapeKey.Radius, 2).AsShapes();
        Assert.Equal(4, holes.Count);
        var found = Selector.For(plate, holes);
        Assert.NotEmpty(found);
        Assert.All(found, s => Assert.Contains(s.Steps, step => step is Selector.OfGeometryKind or Selector.GroupByKey));
        AllPickExactly(plate, holes, found);
    }

    [Fact]
    public void ASetNothingTellsApartHasNoSelector()
    {
        // Two opposite edges along X, top front and bottom back: whatever holds both holds the other two as well
        var box = new Box(20, 10, 5);
        var alongX = box.Edges().ParallelTo(Axis3D.XAxis);
        Shape[] opposite = [alongX.GroupBy(Axis3D.ZAxis).Last().GroupBy(Axis3D.YAxis).First().Single(), alongX.GroupBy(Axis3D.ZAxis).First().GroupBy(Axis3D.YAxis).Last().Single()];
        Assert.Empty(Selector.For(box, opposite));
        Assert.Empty(Selector.For(box, opposite, maxSteps: 5));
        // Within one step, a box's top edge along X has none either
        Assert.Empty(Selector.For(box, [opposite[0]], maxSteps: 1));
    }

    [Fact]
    public void ASetMustBeOfOneKindAndOfTheShape()
    {
        var box = new Box(20, 10, 5);
        KerfAssert.Throws<ArgumentNullException>(() => Selector.For(box, (IEnumerable<Shape>)null!));
        KerfAssert.Throws<ArgumentException>(() => Selector.For(box, Array.Empty<Shape>()));
        KerfAssert.Throws<ArgumentException>(() => Selector.For(box, [box.Edges()[0], box.Faces()[0]]));
        KerfAssert.Throws<ArgumentException>(() => Selector.For(box, [box.Edges()[0], new Box(1, 1, 1).Edges()[0]]));
        KerfAssert.Throws<ArgumentException>(() => Selector.For(box, [box.Shape]));
        KerfAssert.Throws<ArgumentException>(() => Selector.For(box, [default(Shape)]));
        KerfAssert.Throws<ArgumentOutOfRangeException>(() => Selector.For(box, box.Edges()[0], count: 0));
        KerfAssert.Throws<ArgumentOutOfRangeException>(() => Selector.For(box, [box.Edges()[0]], maxSteps: -1));
    }
}
