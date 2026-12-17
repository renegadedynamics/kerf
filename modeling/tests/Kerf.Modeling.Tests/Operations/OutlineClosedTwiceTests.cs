// FillOutline with a closed curve given twice made a disc of twice the area, valid, with no diagnostic: the wire builder
// chained the two circles at their seams into one "closed" wire of two edges (decision 92204). A closed edge chained with
// others is now no loop by itself: the duplicate is dropped as a line given twice is (with no diagnostic), and two
// different closed curves meeting at their seams leave one out, as two concentric circles do. Also the loop among an arc,
// its diameter and a third edge between the same ends, which said "not closed" (decision 92204)
using Kerf.Construction;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Operations;

using Kerf.Modeling;

public class OutlineClosedTwiceTests
{
    private static Point3D P(double x, double y) => new(x, y, 0);

    private static CenterArc Circle(double x, double radius) =>
        new(new Point3D(x, 0, 0), radius, Angle.FromDegrees(0), Angle.FromDegrees(360));

    // A disc of radius 10, its area checked against pi r^2, with the one circle as its only edge
    private static void IsTheDisc(Result<Sketch> made)
    {
        Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : null);
        Assert.Empty(made.Diagnostics);
        Assert.Single(made.Value.Faces());
        Assert.Equal(Math.PI * 100, made.Value.Area, 9);
        Assert.Single(made.Value.Edges());
    }

    [Fact]
    public void TheSameCircleTwiceIsOneDisc() => IsTheDisc(FillOutline([Circle(0, 10), Circle(0, 10)]));

    [Fact]
    public void TheSameCircleThreeTimesIsOneDisc() => IsTheDisc(FillOutline([Circle(0, 10), Circle(0, 10), Circle(0, 10)]));

    [Fact]
    public void TheSameCircleTwiceTheOtherWayIsOneDisc() =>
        IsTheDisc(FillOutline([Circle(0, 10), new CenterArc(new Point3D(0, 0, 0), 10, Angle.FromDegrees(360), Angle.FromDegrees(-360))]));

    [Fact]
    public void AnEdgeOnTheSameCurveAndRangeTwiceIsOneDisc()
    {
        Assert.True(Circle(0, 10).Edges().Single().TryGetLocalCurve(out var curve, out var range, out _));
        IsTheDisc(FillOutline([Edge.FromCurve(curve!, range).Value, Edge.FromCurve(curve!, range).Value]));
    }

    [Fact]
    public void TheVerySameClosedEdgeTwiceIsOneDisc()
    {
        // Said "touches itself" before
        var edge = Circle(0, 10).Edges().Single();
        IsTheDisc(FillOutline([edge, edge]));
    }

    [Fact]
    public void TwoConcentricCirclesStillLeaveTheInnerOneOut()
    {
        // The near miss: two different closed curves, not one twice. FillOutline makes one face from one loop, so the
        // second circle is left out, as before (FindRegions makes the annulus)
        var inner = Circle(0, 5);
        var made = FillOutline([Circle(0, 10), inner]);
        Assert.True(made.IsFailure);
        Assert.Equal(ModelingDiagnostics.CurvesLeftOut, made.Error!.Code);
        Assert.True(Assert.Single(made.Error.Shapes).IsSame(inner.Edges().Single()));
        var regions = FindRegions([Circle(0, 10), inner]);
        Assert.True(regions.IsSuccess);
        Assert.Contains(regions.Value.Faces(), f => Math.Abs(f.Area - Math.PI * 75) < 1e-7);
    }

    [Fact]
    public void TwoCirclesMeetingAtTheirSeamsLeaveOneOut()
    {
        // Radius 10 about the origin and radius 5 about (5, 0) both start at (10, 0): chained, they made one face of area
        // pi (100 + 25), the two discs summed. Now the second is left out, as a concentric one is
        var small = Circle(5, 5);
        var made = FillOutline([Circle(0, 10), small]);
        Assert.True(made.IsFailure);
        Assert.Equal(ModelingDiagnostics.CurvesLeftOut, made.Error!.Code);
        Assert.True(Assert.Single(made.Error.Shapes).IsSame(small.Edges().Single()));
    }

    [Fact]
    public void ADifferentCircleObjectWithItsSeamElsewhereIsntLeftOut()
    {
        // The same circle, starting at 90 degrees: it lies along the loop, so it isn't left out (as a line along one isn't)
        IsTheDisc(FillOutline([Circle(0, 10), new CenterArc(new Point3D(0, 0, 0), 10, Angle.FromDegrees(90), Angle.FromDegrees(360))]));
    }

    // The round-1 review's pins: an arc and its diameter close, and a third edge between the same ends is left out
    private static (Edge Arc, Edge Diameter, Edge Lower, Edge Turned) HalfDisc()
    {
        var arc = new CenterArc(P(0, 0), 10, Angle.FromDegrees(0), Angle.FromDegrees(180)).Edges().Single();
        Assert.True(arc.TryGetLocalCurve(out var curve, out var range, out _));
        var diameter = (Edge)ShapeFactory.Line(P(-10, 0), P(10, 0)).Value;
        var lower = Edge.FromCurve(curve!, new Interval(range.Maximum, 2 * range.Maximum - range.Minimum)).Value;
        var turned = (Edge)arc.AsShape().Moved(Placement.Rotation(z: Angle.FromDegrees(180)));
        return (arc, diameter, lower, turned);
    }

    [Fact]
    public void AnArcItsDiameterAndTheLowerArcOnItsCurveLeaveTheLowerOut()
    {
        var (arc, diameter, lower, _) = HalfDisc();
        var made = FillOutline([arc, diameter, lower]);
        Assert.True(made.IsFailure);
        Assert.Equal(ModelingDiagnostics.CurvesLeftOut, made.Error!.Code);   // was LoopNotClosed
        Assert.True(Assert.Single(made.Error.Shapes).IsSame(lower));
    }

    [Fact]
    public void AnArcItsDiameterAndTheArcTurnedLeaveTheTurnedOut()
    {
        var (arc, diameter, _, turned) = HalfDisc();
        var made = FillOutline([arc, diameter, turned]);
        Assert.True(made.IsFailure);
        Assert.Equal(ModelingDiagnostics.CurvesLeftOut, made.Error!.Code);
        Assert.True(Assert.Single(made.Error.Shapes).IsSame(turned));
    }

    [Fact]
    public void AnArcAndItsDiameterAloneAreTheHalfDisc()
    {
        var (arc, diameter, lower, _) = HalfDisc();
        Assert.Equal(Math.PI * 50, FillOutline([arc, diameter]).Value.Area, 9);
        Assert.Equal(Math.PI * 100, FillOutline([arc, lower]).Value.Area, 9);
    }
}
