// FillOutline drops an edge that lies on the loop without a word, so "lies on" is decided exactly (decision 92206): the
// same line, circle or ellipse, or the same spline definition (or the same curve object), with its range covered. Sampling
// (nine points, then 65 and a search) was beaten twice: a circle on a closed spline's nodes, then a spike 0.1 wide on a
// top otherwise straight. A duplicate defined another way is now said to be left out, with a word on why
using Kerf.Construction;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Operations;

using Kerf.Modeling;

public class OutlineLiesOnExactTests
{
    private static Point3D P(double x, double y) => new(x, y, 0);

    private static IShape L(double x0, double y0, double x1, double y1) => (Edge)ShapeFactory.Line(P(x0, y0), P(x1, y1)).Value;

    // The top of a 64 by 10 rectangle, from (0, 10) to (64, 10), with a spike 0.1 wide and h high at x = 10.5
    private static Edge BumpedTop(double h) => ShapeFactory.FromCurve(new BSplineCurve3D(
        [P(0, 10), P(10.45, 10), P(10.5, 10 + h), P(10.55, 10), P(64, 10)], [0, 10.45, 10.5, 10.55, 64], [2, 1, 1, 1, 2], 1)).Value;

    private static void IsLeftOut(Result<Sketch> made)
    {
        Assert.True(made.IsFailure, made.IsSuccess ? $"made a face of area {made.Value.Area}" : null);
        Assert.Equal(ModelingDiagnostics.CurvesLeftOut, made.Error!.Code);
    }

    private static void IsArea(Result<Sketch> made, double area)
    {
        Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : null);
        Assert.Single(made.Value.Faces());
        Assert.Equal(area, made.Value.Area, 6);
    }

    [Theory]
    [InlineData(0.01, true)]
    [InlineData(0.01, false)]
    [InlineData(1.0, true)]
    [InlineData(1.0, false)]
    public void ATopWithANarrowBumpIsNotTheStraightTop(double h, bool bumpFirst)
    {
        // With the line first FillOutline made 640.0005 (h 0.01) or 640.05 (h 1), the line dropped silently
        IShape[] sides = [L(0, 0, 64, 0), L(64, 0, 64, 10), L(0, 10, 0, 0)];
        var bump = BumpedTop(h);
        var line = L(64, 10, 0, 10);
        IsLeftOut(FillOutline(bumpFirst ? [.. sides, bump, line] : [.. sides, line, bump]));
    }

    [Fact]
    public void ATopAsASplineOfTwoPolesIsTheStraightTop()
    {
        // A spline of degree 1 with two poles is a segment, so it is the line (the one spline taken as a line)
        IShape[] sides = [L(0, 0, 64, 0), L(64, 0, 64, 10), L(0, 10, 0, 0)];
        var segment = ShapeFactory.FromCurve(new BSplineCurve3D([P(0, 10), P(64, 10)], [0, 64], [2, 2], 1)).Value;
        IsArea(FillOutline([.. sides, L(64, 10, 0, 10), segment]), 640);
    }

    [Fact]
    public void ALineAlongPartOfTheLoopOrAcrossTwoEdgesInLineIsntLeftOut()
    {
        // Along part of the bottom; and the bottom in two halves with a line across both
        IsArea(FillOutline([L(0, 0, 40, 0), L(40, 0, 40, 20), L(40, 20, 0, 20), L(0, 20, 0, 0), L(5, 0, 30, 0)]), 800);
        IsArea(FillOutline([L(0, 0, 20, 0), L(20, 0, 40, 0), L(40, 0, 40, 20), L(40, 20, 0, 20), L(0, 20, 0, 0), L(5, 0, 30, 0)]), 800);
        // Off the line by twice the tolerance: left out
        IsLeftOut(FillOutline([L(0, 0, 40, 0), L(40, 0, 40, 20), L(40, 20, 0, 20), L(0, 20, 0, 0), L(5, 2e-6, 30, 2e-6)]));
    }

    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void ACircleAndItsTwoHalvesAreTheDisc(bool circleFirst)
    {
        var circle = new CenterArc(P(0, 0), 10, Angle.FromDegrees(0), Angle.FromDegrees(360));
        var upper = new CenterArc(P(0, 0), 10, Angle.FromDegrees(0), Angle.FromDegrees(180));
        var lower = new CenterArc(P(0, 0), 10, Angle.FromDegrees(180), Angle.FromDegrees(180));
        IsArea(FillOutline(circleFirst ? [circle, upper, lower] : [upper, lower, circle]), Math.PI * 100);
    }

    [Fact]
    public void AnEllipticalArcTwiceOrTurnedRoundIsTheHalfEllipse()
    {
        static EllipticalCenterArc Arc() => new(P(0, 0), 10, 5, Angle.FromDegrees(0), Angle.FromDegrees(180));
        var chord = L(-10, 0, 10, 0);
        IsArea(FillOutline([Arc(), Arc(), chord]), Math.PI * 25);
        var reversed = new EllipticalCenterArc(P(0, 0), 10, 5, Angle.FromDegrees(180), Angle.FromDegrees(-180));
        IsArea(FillOutline([Arc(), reversed, chord]), Math.PI * 25);
        // The other half of the ellipse, from the same ends, isn't on this arc
        IsLeftOut(FillOutline([Arc(), new EllipticalCenterArc(P(0, 0), 10, 5, Angle.FromDegrees(180), Angle.FromDegrees(180)), chord]));
    }

    private static Point3D[] Through => [P(0, 0), P(3, 4), P(7, 6), P(12, 5), P(16, 0)];

    [Fact]
    public void AnOpenSplineTwiceOrReversedIsItsFace()
    {
        // Two objects with the same poles: the same definition, either way round
        var chord = L(16, 0, 0, 0);
        double area = FillOutline([new Spline(Through), chord]).Value.Area;
        Assert.True(area > 50);
        IsArea(FillOutline([new Spline(Through), new Spline(Through), chord]), area);
        Assert.True(new Spline(Through).Edges().Single().TryGetCurve(out var curve, out var range));
        var spline = (BSplineCurve3D)curve!;
        var turned = new BSplineCurve3D([.. spline.ControlPoints.Reverse()], [.. spline.Knots.Reverse().Select(k => -k)], [.. spline.Multiplicities.Reverse()], spline.Degree);
        IsArea(FillOutline([new Spline(Through), ShapeFactory.FromCurve(turned).Value, chord]), area);
    }

    [Fact]
    public void ASplineAndItsReversedRefitAreTheSameDefinitionOrSaidLeftOut()
    {
        // Fitted again through the points in reverse: the same definition only if the fit gives the same poles reversed;
        // either way it isn't dropped unless it is that, and a refusal says why
        var chord = L(16, 0, 0, 0);
        double area = FillOutline([new Spline(Through), chord]).Value.Area;
        var made = FillOutline([new Spline(Through), new Spline(Through.Reverse()), chord]);
        if (made.IsSuccess)
            Assert.Equal(area, made.Value.Area, 6);
        else
        {
            Assert.Equal(ModelingDiagnostics.CurvesLeftOut, made.Error!.Code);
            Assert.Contains("can't be shown to be the same curve", made.Error.Message);
        }
    }

    [Fact]
    public void ASplineMovedByLessThanTheToleranceIsTheSame_MovedByMoreIsLeftOut()
    {
        var chord = L(16, 0, 0, 0);
        double area = FillOutline([new Spline(Through), chord]).Value.Area;
        IsArea(FillOutline([new Spline(Through), (Edge)new Spline(Through).Edges().Single().AsShape().Moved(Placement.Translation(0, 5e-7, 0)), chord]), area);
        IsLeftOut(FillOutline([new Spline(Through), (Edge)new Spline(Through).Edges().Single().AsShape().Moved(Placement.Translation(0, 3e-6, 0)), chord]));
    }

    [Fact]
    public void ALargeCircleFarOutTwiceIsTheDisc()
    {
        var circle = () => new CenterArc(P(1e5, 1e5), 5e4, Angle.FromDegrees(0), Angle.FromDegrees(360));
        IsArea(FillOutline([circle(), circle()]), Math.PI * 25e8);
    }

    [Fact]
    public void ACircleAndACopyTurned30DegreesIsTheDisc()
    {
        var circle = new CenterArc(P(0, 0), 10, Angle.FromDegrees(0), Angle.FromDegrees(360));
        var turned = (Edge)circle.Edges().Single().AsShape().Moved(Placement.Rotation(z: Angle.FromDegrees(30)));
        IsArea(FillOutline([circle, turned]), Math.PI * 100);
        // Turned about another point, it is another circle
        IsLeftOut(FillOutline([circle, (Edge)circle.Edges().Single().AsShape().Moved(Placement.Translation(1e-3, 0, 0))]));
    }

    [Fact]
    public void ACircleWithTheSameCenterAndRadiusInATiltedPlaneIsLeftOut()
    {
        var circle = new CenterArc(P(0, 0), 10, Angle.FromDegrees(0), Angle.FromDegrees(360));
        IsLeftOut(FillOutline([circle, (Edge)circle.Edges().Single().AsShape().Moved(Placement.Rotation(x: Angle.FromDegrees(1e-3)))]));
    }

    [Fact]
    public void ARefusedDuplicateSaysWhy()
    {
        var made = FillOutline([L(0, 0, 64, 0), L(64, 0, 64, 10), L(0, 10, 0, 0), L(64, 10, 0, 10), BumpedTop(0.01)]);
        IsLeftOut(made);
        Assert.Contains("can't be shown to be the same curve: if the two are meant to be one, give only one of them", made.Error!.Message);
    }

    [Fact]
    public void ASegmentOnTheSameDegreeOneSplineBeyondTheLoopIsLeftOut()
    {
        // A spline of degree 1 taken as a line: its span is measured along the line, not by its knots' parameter, which
        // the same-curve shortcut gave (the segment past the loop was dropped silently)
        var seg = new BSplineCurve3D([P(0, 0), P(64, 0)], [0, 1000], [2, 2], 1);
        var sub = ShapeFactory.FromCurve(seg, new Interval(0, 64)).Value;
        double w = sub.PositionAt(1).X;
        IShape[] box = [sub, L(w, 0, w, 5), L(w, 5, 0, 5), L(0, 5, 0, 0)];
        foreach (var extra in new[] { ShapeFactory.FromCurve(seg).Value, ShapeFactory.FromCurve(seg, new Interval(500, 1000)).Value })
            IsLeftOut(FillOutline([.. box, extra]));
    }

    [Fact]
    public void RationalTwinsWhoseWeightsDifferAtScaleAreLeftOut()
    {
        // A relative weight change of 0.9e-9 moves the middle by more than the tolerance at this size
        static BSplineCurve3D Rat(double w1) => new([P(0, 0), P(1e5, 1e5), P(2e5, 0)], [0, 1], [3, 3], 2, false, [1, w1, 1]);
        Assert.True(Rat(1).Evaluate(0.5).DistanceTo(Rat(1 + 0.9e-9).Evaluate(0.5)) > Constants.Tolerance);
        var made = FillOutline([ShapeFactory.FromCurve(Rat(1)).Value, ShapeFactory.FromCurve(Rat(1 + 0.9e-9)).Value, L(2e5, 0, 0, 0)]);
        Assert.True(made.IsFailure);
        // The same weights: the same definition
        Assert.True(FillOutline([ShapeFactory.FromCurve(Rat(1.5)).Value, ShapeFactory.FromCurve(Rat(1.5)).Value, L(2e5, 0, 0, 0)]).IsSuccess);
    }
}
