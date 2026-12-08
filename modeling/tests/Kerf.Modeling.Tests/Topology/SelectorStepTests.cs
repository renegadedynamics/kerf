namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;

/// <summary>
/// A selector step for each of ShapeSelection's selections that takes plain values (API review row 28): each selects what
/// the selection does, writes itself as that call's C#, and is equal to another with the same values.
/// </summary>
public class SelectorStepTests
{
    // A plate with a pocket and a hole, its pocket's floor edges rounded: planes, cylinders, concave and convex edges
    private static readonly Part Plate = MakePlate();

    private static Part MakePlate()
    {
        var pocketed = new Box(40, 30, 10) - Placement.Translation(-8, 0, 3) * new Box(14, 12, 6) - Placement.Translation(12, 0, 0) * new Cylinder(3, 20);
        return pocketed;
    }

    public static TheoryData<string, Selector.Stage> Faces => new()
    {
        { "WhereNot(GeometryKind.Plane)", new Selector.NotOfGeometryKind(GeometryKind.Plane) },
        { "ParallelTo(Axis3D.XAxis, tolerance: Angle.FromDegrees(0.001))", new Selector.ParallelTo(Axis3D.XAxis, Angle.FromDegrees(0.001)) },
        { "NotParallelTo(Axis3D.ZAxis)", new Selector.NotParallelTo(Axis3D.ZAxis) },
        { "ParallelTo(Frame3D.XY)", new Selector.ParallelToPlane(Frame3D.XY) },
        { "NotParallelTo(Frame3D.XY)", new Selector.NotParallelToPlane(Frame3D.XY) },
        { "Between(Axis3D.ZAxis, 0, 5)", new Selector.Between(Axis3D.ZAxis, 0, 5) },
        { "Between(Axis3D.ZAxis, -5, 5, includeMinimum: false, includeMaximum: false)", new Selector.Between(Axis3D.ZAxis, -5, 5, false, false) },
        { "WithValue(ShapeKey.Area, 168)", new Selector.WithValue(ShapeKey.Area, 168) },
        { "WithValue(ShapeKey.Radius, 3, tolerance: 0.01)", new Selector.WithValue(ShapeKey.Radius, 3, 0.01) },
        { "WithoutValue(ShapeKey.Radius, 3)", new Selector.WithoutValue(ShapeKey.Radius, 3) },
        { "OrderBy(Axis3D.XAxis)", new Selector.OrderByAxis(Axis3D.XAxis) },
        { "OrderByDescending(Axis3D.XAxis)", new Selector.OrderByAxis(Axis3D.XAxis, Descending: true) },
        { "OrderBy(ShapeKey.Area)", new Selector.OrderByKey(ShapeKey.Area) },
        { "OrderByDescending(ShapeKey.Area)", new Selector.OrderByKey(ShapeKey.Area, Descending: true) },
        { "OrderByDistanceTo(new Point3D(0, 0, 10))", new Selector.OrderByDistanceTo(new Point3D(0, 0, 10)) },
        { "OrderByDescendingDistanceTo(new Point3D(0, 0, 10))", new Selector.OrderByDistanceTo(new Point3D(0, 0, 10), Descending: true) },
        { "GroupBy(Axis3D.ZAxis, digits: 2).Last()", new Selector.GroupByAxis(Axis3D.ZAxis, -1, 2) },
        { "GroupBy(ShapeKey.Area, digits: 3)[1]", new Selector.GroupByKey(ShapeKey.Area, 1, 3) },
    };

    // What each step's C# does, run as LINQ on the plate's faces
    private static ShapeList<Face> Expected(string call) => call switch
    {
        "WhereNot(GeometryKind.Plane)" => Plate.Faces().WhereNot(GeometryKind.Plane),
        "ParallelTo(Axis3D.XAxis, tolerance: Angle.FromDegrees(0.001))" => Plate.Faces().ParallelTo(Axis3D.XAxis, tolerance: Angle.FromDegrees(0.001)),
        "NotParallelTo(Axis3D.ZAxis)" => Plate.Faces().NotParallelTo(Axis3D.ZAxis),
        "ParallelTo(Frame3D.XY)" => Plate.Faces().ParallelTo(Frame3D.XY),
        "NotParallelTo(Frame3D.XY)" => Plate.Faces().NotParallelTo(Frame3D.XY),
        "Between(Axis3D.ZAxis, 0, 5)" => Plate.Faces().Between(Axis3D.ZAxis, 0, 5),
        "Between(Axis3D.ZAxis, -5, 5, includeMinimum: false, includeMaximum: false)" => Plate.Faces().Between(Axis3D.ZAxis, -5, 5, includeMinimum: false, includeMaximum: false),
        "WithValue(ShapeKey.Area, 168)" => Plate.Faces().WithValue(ShapeKey.Area, 168),
        "WithValue(ShapeKey.Radius, 3, tolerance: 0.01)" => Plate.Faces().WithValue(ShapeKey.Radius, 3, tolerance: 0.01),
        "WithoutValue(ShapeKey.Radius, 3)" => Plate.Faces().WithoutValue(ShapeKey.Radius, 3),
        "OrderBy(Axis3D.XAxis)" => Plate.Faces().OrderBy(Axis3D.XAxis),
        "OrderByDescending(Axis3D.XAxis)" => Plate.Faces().OrderByDescending(Axis3D.XAxis),
        "OrderBy(ShapeKey.Area)" => Plate.Faces().OrderBy(ShapeKey.Area),
        "OrderByDescending(ShapeKey.Area)" => Plate.Faces().OrderByDescending(ShapeKey.Area),
        "OrderByDistanceTo(new Point3D(0, 0, 10))" => Plate.Faces().OrderByDistanceTo(new Point3D(0, 0, 10)),
        "OrderByDescendingDistanceTo(new Point3D(0, 0, 10))" => Plate.Faces().OrderByDescendingDistanceTo(new Point3D(0, 0, 10)),
        "GroupBy(Axis3D.ZAxis, digits: 2).Last()" => Plate.Faces().GroupBy(Axis3D.ZAxis, digits: 2).Last(),
        "GroupBy(ShapeKey.Area, digits: 3)[1]" => Plate.Faces().GroupBy(ShapeKey.Area, digits: 3)[1],
        _ => throw new ArgumentException(call),
    };

    [Theory]
    [MemberData(nameof(Faces))]
    public void EachStepSelectsWhatItsCallDoesAndWritesItself(string call, Selector.Stage step)
    {
        var selector = new Selector(ShapeKind.Face, [step]);
        Assert.Equal("Faces()." + call, selector.ToString());
        var expected = Expected(call);
        var selected = selector.Apply(Plate).Value;
        // The same faces in the same order: a sort is a step too
        Assert.Equal(expected.Count, selected.Count);
        for (int i = 0; i < expected.Count; i++)
            Assert.True(expected[i].IsSame(selected[i]), $"{call}: face {i}");
        Assert.NotEmpty(selected);
    }

    [Fact]
    public void ConvexityStepsJudgeAgainstTheShapeSelectedFrom()
    {
        var concave = new Selector(ShapeKind.Edge, [new Selector.OfConvexity(Convexity.Concave)]);
        Assert.Equal("Edges().Where(Convexity.Concave)", concave.ToString());
        var expected = Plate.Edges().Where(Convexity.Concave);
        // The pocket's floor and its walls meet in concave edges: its four upright corners and the floor's four sides
        Assert.Equal(8, expected.Count);
        Assert.Equal(expected.Select(e => (Shape)e), concave.Apply(Plate).Value, ShapeComparer.Same);

        var notConvex = new Selector(ShapeKind.Edge, [new Selector.NotOfConvexity(Convexity.Convex)]);
        Assert.Equal("Edges().WhereNot(Convexity.Convex)", notConvex.ToString());
        Assert.Equal(Plate.Edges().WhereNot(Convexity.Convex).Select(e => (Shape)e), notConvex.Apply(Plate).Value, ShapeComparer.Same);

        var first = new Selector(ShapeKind.Edge, [new Selector.GroupByConvexity(0)]);
        Assert.Equal("Edges().GroupByConvexity().First()", first.ToString());
        Assert.Equal(Plate.Edges().GroupByConvexity().First().Select(e => (Shape)e), first.Apply(Plate).Value, ShapeComparer.Same);
    }

    [Fact]
    public void StepsChainAsTheirCallsDo()
    {
        var steps = new Selector(ShapeKind.Edge, [
            new Selector.OfGeometryKind(GeometryKind.Line),
            new Selector.NotParallelTo(Axis3D.ZAxis),
            new Selector.Between(Axis3D.ZAxis, 4.5, 5.5),
            new Selector.OrderByKey(ShapeKey.Length, Descending: true),
        ]);
        Assert.Equal("Edges().Where(GeometryKind.Line).NotParallelTo(Axis3D.ZAxis).Between(Axis3D.ZAxis, 4.5, 5.5).OrderByDescending(ShapeKey.Length)", steps.ToString());
        var expected = Plate.Edges().Where(GeometryKind.Line).NotParallelTo(Axis3D.ZAxis).Between(Axis3D.ZAxis, 4.5, 5.5).OrderByDescending(ShapeKey.Length);
        Assert.Equal(8, expected.Count);
        Assert.Equal(expected.Select(e => (Shape)e), steps.Apply(Plate).Value, ShapeComparer.Same);
    }

    [Fact]
    public void StepsAreEqualByTheirValues()
    {
        Assert.Equal(new Selector.Between(Axis3D.ZAxis, 0, 5), new Selector.Between(Axis3D.ZAxis, 0, 5));
        Assert.NotEqual(new Selector.Between(Axis3D.ZAxis, 0, 5), new Selector.Between(Axis3D.ZAxis, 0, 5, IncludeMaximum: false));
        Assert.Equal(new Selector.ParallelToPlane(Frame3D.At(new Point3D(0, 0, 3))), new Selector.ParallelToPlane(Frame3D.At(new Point3D(0, 0, 3))));
        Assert.NotEqual<Selector.Stage>(new Selector.OfGeometryKind(GeometryKind.Plane), new Selector.NotOfGeometryKind(GeometryKind.Plane));
        Assert.Equal(new Selector.OrderByDistanceTo(new Point3D(1, 2, 3)), new Selector.OrderByDistanceTo(new Point3D(1, 2, 3)));
        Assert.Equal(new Selector(ShapeKind.Face, [new Selector.WithValue(ShapeKey.Radius, 3)]),
                     new Selector(ShapeKind.Face, [new Selector.WithValue(ShapeKey.Radius, 3)]));
        // The defaults are ShapeSelection's own, so a step made without them is the call made without them
        Assert.Equal(new Selector.ParallelTo(Axis3D.ZAxis), new Selector.ParallelTo(Axis3D.ZAxis, Angle.FromDegrees(1e-5)));
        Assert.Equal(new Selector.GroupByAxis(Axis3D.ZAxis, -1), new Selector.GroupByAxis(Axis3D.ZAxis, -1, 6));
    }

    [Fact]
    public void AnyAxisPlaneOrPointIsWrittenAsCSharp()
    {
        Axis3D axis = Axis3D.Through(new Point3D(1, 2, 3), new Vector3D(0, 0, 1));
        Assert.Equal("Faces().GroupBy(Axis3D.Through(new Point3D(1, 2, 3), new Vector3D(0, 0, 1))).Last()",
                     new Selector(ShapeKind.Face, [new Selector.GroupByAxis(axis, -1)]).ToString());
        Frame3D plane = Frame3D.At(new Point3D(0, 0, 2.5));
        Assert.Equal("Faces().ParallelTo(Frame3D.At(new Point3D(0, 0, 2.5), zDirection: new Vector3D(0, 0, 1)))",
                     new Selector(ShapeKind.Face, [new Selector.ParallelToPlane(plane)]).ToString());
        Assert.Equal("Faces().ParallelTo(Frame3D.XZ)", new Selector(ShapeKind.Face, [new Selector.ParallelToPlane(Frame3D.XZ)]).ToString());
        Assert.Equal("Faces().OrderByDistanceTo(new Point3D(-1.5, 0.1, 1E-07))",
                     new Selector(ShapeKind.Face, [new Selector.OrderByDistanceTo(new Point3D(-1.5, 0.1, 1e-7))]).ToString());
    }

    [Fact]
    public void AStepByAMeasureNotYetWrittenForAShapeIsNotApplicable()
    {
        // A cylindrical face's length needs Face.UvFace, not yet ported: the step can't be applied, said as the selector's
        // failure naming the hole's wall (it threw a bare NotImplementedException)
        foreach (var step in new Selector.Stage[] { new Selector.OrderByKey(ShapeKey.Length), new Selector.GroupByKey(ShapeKey.Length, 0),
                                                   new Selector.WithValue(ShapeKey.Length, 5) })
        {
            var e = new Selector(ShapeKind.Face, [step]).Apply(Plate);
            Assert.False(e.IsSuccess);
            Assert.Equal(ModelingDiagnostics.SelectorNotApplicable, e.Error!.Code);
            // The shapes it names are the hole's wall (a sort of one shape measures nothing, so a sort may name none)
            Assert.All(e.Error.Shapes, f => Assert.Equal(GeometryKind.Cylinder, f.GeomType));
            if (step is Selector.WithValue)
                Assert.NotEmpty(e.Error.Shapes);
        }
        // Over the planar faces alone it applies
        Assert.Equal(Plate.Faces().Where(GeometryKind.Plane).Count,
                     new Selector(ShapeKind.Face, [new Selector.OfGeometryKind(GeometryKind.Plane), new Selector.OrderByKey(ShapeKey.Length)]).Apply(Plate).Value.Count);
    }

    [Fact]
    public void AGroupPastTheGroupsSelectsNothingWhereItsTextWouldThrow()
    {
        // The one place the text and the step differ (Selector.Step's remarks): the model a step is kept for may have fewer
        // groups now, and the step selects nothing, where the C# indexer it is written as throws
        var past = new Selector(ShapeKind.Face, [new Selector.GroupByAxis(Axis3D.YAxis, 40)]);
        Assert.Equal("Faces().GroupBy(Axis3D.YAxis)[40]", past.ToString());
        Assert.Empty(past.Apply(Plate).Value);
        Assert.ThrowsAny<ArgumentOutOfRangeException>(() => Plate.Faces().GroupBy(Axis3D.YAxis)[40]);
    }
}
