// FillOutline's check for edges left out takes an edge on the very curve of a loop's edge, over part of its range, as
// lying along it without measuring (lane PRF, decision 92201). These pin the edge of that shortcut: over part of the range
// it holds, past the range it must still measure, and finds the edge left out, as before the shortcut
using Kerf.Construction;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Operations;

using Kerf.Modeling;

public class OutlineSameCurveTests
{
    private static Point3D P(double x, double y) => new(x, y, 0);

    private static List<Shape> Frame() => [.. new Polyline([P(0, 0), P(40, 0), P(40, 20), P(0, 20)], close: true).Edges().Select(e => (Shape)e)];

    // An edge on the same curve object as the frame's bottom edge, over [from, to] of that edge's range as fractions
    private static Edge OnBottomsCurve(Edge bottom, double from, double to)
    {
        Assert.True(bottom.TryGetLocalCurve(out var curve, out var range, out var placement));
        Assert.True(placement.IsIdentity);
        var edge = Edge.FromCurve(curve, new Interval(range.At(from), range.At(to))).Value;
        // The shortcut's precondition: the same curve object
        Assert.True(edge.TryGetLocalCurve(out var shared, out _, out _));
        Assert.Same(curve, shared);
        return edge;
    }

    private static Edge Bottom(List<Shape> frame) => frame.Select(s => (Edge)s).Single(e => e.PositionAt(0.5).IsNear(P(20, 0)));

    [Fact]
    public void AnEdgeOnTheLoopsOwnCurveOverPartOfItIsntLeftOut()
    {
        var frame = Frame();
        var made = FillOutline([.. frame, OnBottomsCurve(Bottom(frame), 0.25, 0.75)]);
        Assert.True(made.IsSuccess);
        Assert.Equal(800, made.Value.Area, 9);
        Assert.Single(made.Value.Faces());
    }

    [Fact]
    public void AnEdgeOnTheLoopsOwnCurvePastItsEndIsLeftOut()
    {
        // From x = 30 to x = 60: the same curve, but its range runs past the loop's corner at x = 40
        var frame = Frame();
        var extra = OnBottomsCurve(Bottom(frame), 0.75, 1.5);
        var made = FillOutline([.. frame, extra]);
        Assert.True(made.IsFailure);
        Assert.Equal(ModelingDiagnostics.CurvesLeftOut, made.Error!.Code);
        Assert.Single(made.Error.Shapes);
        Assert.True(made.Error.Shapes[0].IsSame(extra));
    }

    [Fact]
    public void APlainOutlineMeasuresNoDistances()
    {
        // Pins the gain: each edge given is found on the face's own curve, so none is measured by distance searches
        // (before the shortcut, all four were, at nine searches each)
        Kerf.Modeling.Operations.s_edgesMeasured = 0;
        Assert.True(FillOutline(Frame()).IsSuccess);
        Assert.Equal(0, Kerf.Modeling.Operations.s_edgesMeasured);
        // An edge past the loop's end is still measured
        var frame = Frame();
        Assert.True(FillOutline([.. frame, OnBottomsCurve(Bottom(frame), 0.75, 1.5)]).IsFailure);
        Assert.True(Kerf.Modeling.Operations.s_edgesMeasured > 0);
    }

    [Fact]
    public void TheWholeLoopEdgeOnItsOwnCurveIsntLeftOut()
    {
        // The given edges themselves: their curves are the face's (the common case the shortcut serves)
        var frame = Frame();
        var made = FillOutline(frame);
        Assert.True(made.IsSuccess);
        Assert.Equal(4, made.Value.Edges().Count);
        foreach (var edge in made.Value.Edges())
        {
            Assert.True(edge.TryGetLocalCurve(out var curve, out _, out _));
            Assert.Contains(frame, s => ((Edge)s).TryGetLocalCurve(out var given, out _, out _) && ReferenceEquals(given, curve));
        }
    }
}
