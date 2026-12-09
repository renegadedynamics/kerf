// Ported from build123d tests/test_direct_api/test_group_by.py. Omitted:
// - test_str, test_pp: pretty-printing (repr, as ToString, is ported).
namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;

public class GroupByTests
{
    readonly ShapeGroups<Vertex, double> _v = global::Kerf.Construction.Primitives.Box(1, 1, 1).Value.Shape.Vertices().GroupBy(Axis3D.ZAxis);

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void FirstLast(bool reverse)
    {
        var groups = global::Kerf.Construction.Primitives.Box(1, 1, 2).Value.Shape.Vertices().GroupBy(Axis3D.ZAxis);
        IReadOnlyList<ShapeList<Vertex>> grouped = reverse ? [.. groups.Reverse()] : groups;
        Assert.Same(grouped[0], grouped.First());
        Assert.Same(grouped[^1], grouped.Last());
        Assert.Equal(reverse ? 2 : 0, grouped.First().OrderBy(Axis3D.XAxis).First().Z);
        Assert.Equal(reverse ? 0 : 2, grouped.Last().OrderBy(Axis3D.XAxis).Last().Z);
    }

    [Fact]
    public void FirstLastSingleGroup()
    {
        var grouped = global::Kerf.Construction.Primitives.Box(1, 1, 1).Value.Shape.Edges().GroupByValue(e => e.Length);
        Assert.Same(grouped.First(), grouped.Last());
        Assert.Equal(12, grouped.First().Count);
    }

    [Fact]
    public void FirstLastEmpty()
    {
        var grouped = ShapeList<Shape>.Empty.GroupBy(Axis3D.ZAxis);
        Assert.Throws<InvalidOperationException>(() => grouped.First());
        Assert.Throws<InvalidOperationException>(() => grouped.Last());
    }

    [Fact]
    public void Repr() =>
        Assert.Equal(
            "[[Vertex(0, 0, 0), Vertex(0, 1, 0), Vertex(1, 0, 0), Vertex(1, 1, 0)], "
            + "[Vertex(0, 0, 1), Vertex(0, 1, 1), Vertex(1, 0, 1), Vertex(1, 1, 1)]]",
            _v.ToString());

    [Fact]
    public void NonRoundableProperty()
    {
        var cyl = global::Kerf.Construction.Primitives.Cylinder(1, 2, Frame3D.At(new Point3D(0, 0, -1))).Value.Shape;
        var grouped = cyl.Faces().GroupByValue(f => f.MatrixOfInertia);
        Assert.Equal(2, grouped.Count);
    }

    private static ShapeList<Edge> TangentLines() =>
        new ConstrainedLines(new CenterArc(new Point3D(-5, 0, 0), 2, Angle.FromDegrees(0), Angle.FromDegrees(360)), new CenterArc(new Point3D(5, 0, 0), 4, Angle.FromDegrees(0), Angle.FromDegrees(360))).Edges();

    [Fact]
    public void Properties()
    {
        var longestLines = TangentLines().GroupByValue(e => e.Length).Last();
        Assert.Equal(2, longestLines.Count);
    }

    [Fact]
    public void Callable()
    {
        static double EdgeLength(Edge e) => e.Length;
        var longestLines = TangentLines().GroupByValue(EdgeLength).Last();
        Assert.Equal(2, longestLines.Count);
    }
}
