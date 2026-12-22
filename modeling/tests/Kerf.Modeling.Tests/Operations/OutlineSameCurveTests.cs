// FillOutline's check for edges left out takes an edge on the very curve of a loop's edge, with its range within that
// edge's, as lying along it without measuring (lane PRF, decision 92201). The shortcut is reached only through Coincident,
// which requires matching ends, so it takes the whole edge; an edge over part of the range is measured against the outer
// wire. These pin both, and that past the range the edge is still measured and found left out, as before the shortcut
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
        // Pins the gain: each edge given is the face's own edge or on the very curve of one of them, so the shortcut takes
        // it and none is measured by distance searches (before the shortcut, all four were, at nine searches each)
        var frame = Frame();
        var made = FillOutline(frame);
        Assert.True(made.IsSuccess);
        var boundary = made.Value.Faces().Single().Edges();
        foreach (var edge in frame.Select(s => (Edge)s))
            Assert.Contains(boundary, b => b.IsSame(edge) || Kerf.Modeling.Operations.OnSameCurve(edge, b));
        // An edge over part of a loop edge's range takes it too; one past the loop's end doesn't, so is still measured
        var bottom = Bottom(frame);
        Assert.True(Kerf.Modeling.Operations.OnSameCurve(OnBottomsCurve(bottom, 0.25, 0.75), bottom));
        Assert.False(Kerf.Modeling.Operations.OnSameCurve(OnBottomsCurve(bottom, 0.75, 1.5), bottom));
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
