// Ported from build123d tests/test_direct_api/test_constrained_arcs.py and test_constrained_lines.py. Python's
// center_on keyword is ConstrainedArcs.CenteredOn (ConstrainedArcs.MakeCenteredOn as a result) when there are two tangencies, and
// the ValueError, RuntimeError and TypeError of build123d are ArgumentException, InvalidOperationException and
// ArgumentException.
// Omitted:
// - test_param_in_trim (None arguments), most of test_constrained_arcs_arg_processing (a Solid, a qualified Vector,
//   unknown keywords, no tangency, and radius with center together) and of test_make_constrained_lines_raises
//   (an unexpected keyword, one tangency, a ("three", 0) tangency): argument-type checks the overloads rule out.
// - test_higher_level_constrained_arcs/lines, the BuildLine parts: builder mode (phase 5); the selectors are
//   checked in algebra form instead.
using Kerf.Geometry;

namespace Kerf.Modeling.Tests.Objects;

using Kerf.Modeling;

public class ConstrainedArcsTests
{
    /// <summary>Whether every edge has a 3D curve (Python's <c>BRep_Tool.Curve_s(e.wrapped, ...)</c> check).</summary>
    internal static bool Have3DCurves(IEnumerable<Edge> edges) => edges.All(e =>
    {
        return e.TryGetCurve(out _, out _);
    });

    [Fact]
    public void EdgeToQualified2D()
    {
        var e = new Line(new Point3D(0, 0, 0), new Point3D(1, 0, 0)).Moved(Placement.At(new Point3D(1, 1, 1)));
        var arg = ConstrainedSolvers.EdgeToQualified2D(e.Edge, Tangency.Any);
        Assert.True(arg.First < arg.Last);
    }

    [Fact]
    public void TwoArcEdgesFromParams()
    {
        var p = new Point2D(0, 0);
        var d = new Direction2D(1.0, 0.0);
        var ax = new Axis2D(p, d);
        var circle = new Circle2D(ax, 1);
        Assert.Empty(ConstrainedSolvers.TwoArcEdgesFromParams(circle, 0, Constants.Tolerance / 10));
    }

    [Fact]
    public void AsGccArgEmptyEdge()
    {
        var e = KerfAssert.Throws<ArgumentException>(() => new ConstrainedArcs(default(Edge), new Point3D(1, 0, 0), radius: 0.5).Edges());
        Assert.Contains("Can't create a qualified curve from empty edge", e.Message);
    }

    [Fact]
    public void ArgProcessing()
    {
        KerfAssert.Throws<ArgumentException>(() => new ConstrainedArcs(new Point3D(0, 0, 0), new Point3D(0, 0.5, 0), radius: -0.5).Edges());
    }

    [Fact]
    public void Tan2RadArcs1()
    {
        // 2 edges & radius
        var e1 = new Line(new Point3D(-2, 0, 0), new Point3D(2, 0, 0));
        var e2 = new Line(new Point3D(0, -2, 0), new Point3D(0, 2, 0));
        Assert.Equal(8, new ConstrainedArcs(e1, e2, radius: 0.5, sagitta: Sagitta.Both).Edges().Count);
        Assert.Equal(4, new ConstrainedArcs(e1, e2, radius: 0.5).Edges().Count);
        var edges = new ConstrainedArcs(new Tangent(e1, Tangency.Any), new Tangent(e2, Tangency.Any), radius: 0.5).Edges();
        Assert.Equal(4, edges.Count);
        Assert.True(Have3DCurves(edges));
    }

    [Fact]
    public void Tan2RadArcs2()
    {
        var e1 = new CenterArc(new Point3D(0, 0, 0), 1, Angle.FromDegrees(0), Angle.FromDegrees(90));
        var e2 = new Line(new Point3D(1, 0, 0), new Point3D(2, 0, 0));
        var edges = new ConstrainedArcs(e1, e2, radius: 0.5).Edges();
        Assert.Single(edges);
        Assert.True(Have3DCurves(edges));
    }

    [Fact]
    public void Tan2RadArcs3()
    {
        // 2 points & radius
        Assert.Equal(2, new ConstrainedArcs(new Point3D(0, 0, 0), new Point3D(0, 0.5, 0), radius: 0.5).Edges().Count);
        Assert.Equal(2, new ConstrainedArcs(global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(0, 0, 0)), global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(0, 0.5, 0)), radius: 0.5).Edges().Count);
        var edges = new ConstrainedArcs(new Point3D(0, 0, 0), new Point3D(0, 0.5, 0), radius: 0.5).Edges();
        Assert.Equal(2, edges.Count);
        Assert.True(Have3DCurves(edges));
    }

    [Fact]
    public void Tan2RadArcs4()
    {
        // An edge, a point and a radius: the point is moved after the edge
        var e1 = new Line(new Point3D(0, 0, 0), new Point3D(1, 0, 0));
        var edges = new ConstrainedArcs(new Point3D(0, 0.5, 0), e1, radius: 0.5).Edges();
        Assert.Single(edges);
        Assert.True(Have3DCurves(edges));
    }

    [Fact]
    public void Tan2RadArcs5()
    {
        // No solution
        var e = Assert.Throws<ModelingException>(() => new ConstrainedArcs(new Point3D(0, 0, 0), new Point3D(10, 0, 0), radius: 2).Edges());
        Assert.Contains("Unable to find a tangent arc", e.Message);
    }

    [Fact]
    public void Tan2CenterOn1()
    {
        var c1 = new PolarLine(new Point3D(0, 0, 0), 4, Angle.FromDegrees(-20), lengthMode: LengthMode.Horizontal);
        var c2 = new Line(new Point3D(4, -2, 0), new Point3D(4, 2, 0));
        var c3CenterOn = new Line(new Point3D(3, -2, 0), new Point3D(3, 2, 0));
        var edges = ConstrainedArcs.CenteredOn(new Tangent(c1, Tangency.Any), new Tangent(c2, Tangency.Any), c3CenterOn).Edges();
        Assert.Single(edges);
        Assert.True(Have3DCurves(edges));
    }

    [Fact]
    public void Tan2CenterOn2()
    {
        var edges = ConstrainedArcs.CenteredOn(new Point3D(0, 3, 0), new Point3D(5, 0, 0), new Line(new Point3D(0, -5, 0), new Point3D(0, 5, 0))).Edges();
        Assert.Single(edges);
        Assert.True(Have3DCurves(edges));
    }

    [Fact]
    public void Tan2CenterOn3()
    {
        var edges = ConstrainedArcs.CenteredOn(new Line(new Point3D(-5, 3, 0), new Point3D(5, 3, 0)), new Point3D(5, 0, 0), new Line(new Point3D(0, -5, 0), new Point3D(0, 5, 0))).Edges();
        Assert.Single(edges);
        Assert.True(Have3DCurves(edges));
    }

    [Fact]
    public void Tan2CenterOn4()
    {
        var edges = ConstrainedArcs.CenteredOn(new Line(new Point3D(-5, 3, 0), new Point3D(5, 3, 0)), new Point3D(5, 0, 0), Axis3D.YAxis).Edges();
        Assert.Single(edges);
        Assert.True(Have3DCurves(edges));
    }

    [Fact]
    public void Tan2CenterOn5()
    {
        var e = Assert.Throws<ModelingException>(() => ConstrainedArcs.CenteredOn(new Line(new Point3D(-5, 3, 0), new Point3D(5, 3, 0)), new Line(new Point3D(-5, 0, 0), new Point3D(5, 0, 0)), new Line(new Point3D(-5, -1, 0), new Point3D(5, -1, 0))).Edges());
        Assert.Contains("Unable to find a tangent arc with center_on constraint", e.Message);
    }

    [Fact]
    public void Tan2CenterOn6()
    {
        var l1 = new Line(new Point3D(0, 0, 0), new Point3D(5, 0, 0));
        var l2 = new Line(new Point3D(0, 0, 0), new Point3D(0, 5, 0));
        var l3 = new Line(new Point3D(20, 20, 0), new Point3D(22, 22, 0));
        var e = Assert.Throws<ModelingException>(() => ConstrainedArcs.CenteredOn(l1, l2, l3).Edges());
        Assert.Contains("Unable to find a tangent arc with center_on constraint", e.Message);
    }

    [Fact]
    public void Tan2CenterOnSagittaBothReturnsTwoArcs()
    {
        // Two lines, centred on a line that crosses both angle bisectors: several circles, two arcs each with Both
        var c1 = new Line(new Point3D(-10, 0, 0), new Point3D(10, 0, 0));
        var c2 = new Line(new Point3D(0, -10, 0), new Point3D(0, 10, 0));
        var centerOn = new Line(new Point3D(-10, 1, 0), new Point3D(10, 1, 0));
        var arcs = ConstrainedArcs.CenteredOn(new Tangent(c1, Tangency.Any), new Tangent(c2, Tangency.Any), centerOn, Sagitta.Both).Edges();
        Assert.True(arcs.Count >= 2);
        Assert.True(Have3DCurves(arcs));
    }

    [Fact]
    public void Tan2CenterOnSagittaLongIsLongerThanShort()
    {
        var c1 = new Line(new Point3D(-10, 0, 0), new Point3D(10, 0, 0));
        var c2 = new Line(new Point3D(0, -10, 0), new Point3D(0, 10, 0));
        var centerOn = new Line(new Point3D(3, -10, 0), new Point3D(3, 10, 0));
        var shortArc = ConstrainedArcs.CenteredOn(new Tangent(c1, Tangency.Any), new Tangent(c2, Tangency.Any), centerOn, Sagitta.Short).Edges();
        var longArc = ConstrainedArcs.CenteredOn(new Tangent(c1, Tangency.Any), new Tangent(c2, Tangency.Any), centerOn, Sagitta.Long).Edges();
        Assert.Equal(2, shortArc.Count);
        Assert.Equal(2, longArc.Count);
        Assert.True(longArc[0].Length > shortArc[0].Length);
        Assert.True(Have3DCurves(shortArc.Concat(longArc)));
    }

    [Fact]
    public void Tan2CenterOnFiltersOutsideFirstTangentSegment()
    {
        // The tangency on the very short first segment would be near x = 5, outside it
        var tinyFirst = new Line(new Point3D(0.0, 0.0, 0), new Point3D(0.01, 0.0, 0));
        var c2 = new Line(new Point3D(10.0, -10.0, 0), new Point3D(10.0, 10.0, 0));
        var centerOn = new Line(new Point3D(5.0, -10.0, 0), new Point3D(5.0, 10.0, 0));
        // Edge.MakeConstrainedArcs gave no arcs; the object fails, saying none fit (modeling.no-solution)
        Assert.Equal(ModelingDiagnostics.NoSolution, Assert.Throws<ModelingException>(() => ConstrainedArcs.CenteredOn(new Tangent(tinyFirst, Tangency.Any), new Tangent(c2, Tangency.Any), centerOn, Sagitta.Short)).Error.Code);
    }

    [Fact]
    public void Tan2CenterOnFiltersOutsideSecondTangentSegment()
    {
        // Through (0, 2), tangent to x = 10 and centred on y = 2: the tangency at y = 2 is outside the tiny segment
        var tinySecond = new Line(new Point3D(10.0, -0.005, 0), new Point3D(10.0, 0.005, 0));
        var centerOn = new Line(new Point3D(-10.0, 2.0, 0), new Point3D(10.0, 2.0, 0));
        // Edge.MakeConstrainedArcs gave no arcs; the object fails, saying none fit (modeling.no-solution)
        Assert.Equal(ModelingDiagnostics.NoSolution, Assert.Throws<ModelingException>(() => ConstrainedArcs.CenteredOn(new Point3D(0.0, 2.0, 0), new Tangent(tinySecond, Tangency.Any), centerOn, Sagitta.Short)).Error.Code);
    }

    [Fact]
    public void Tan2CenterOnMultipleSolutionsBothCounts()
    {
        var c1 = new Line(new Point3D(-20, 0, 0), new Point3D(20, 0, 0));
        var c2 = new Line(new Point3D(0, -20, 0), new Point3D(0, 20, 0));
        var centerOn = new Line(new Point3D(-20, -2, 0), new Point3D(20, -2, 0));
        var arcs = ConstrainedArcs.CenteredOn(new Tangent(c1, Tangency.Any), new Tangent(c2, Tangency.Any), centerOn, Sagitta.Both).Edges();
        Assert.True(arcs.Count >= 2);
        Assert.True(Have3DCurves(arcs));
    }

    [Fact]
    public void TanCenterOn1()
    {
        var c5 = new PolarLine(new Point3D(0, 0, 0), 4, Angle.FromDegrees(60));
        var tanCenter = new ConstrainedArcs(new Tangent(c5, Tangency.Any), center: new Point3D(2, 1, 0)).Edges();
        Assert.Single(tanCenter);
        Assert.True(tanCenter[0].IsClosed);
        Assert.True(Have3DCurves(tanCenter));
    }

    [Fact]
    public void TanCenterOn2()
    {
        var tanCenter = new ConstrainedArcs(Axis3D.XAxis, center: new Point3D(2, 1, 5)).Edges();
        Assert.Single(tanCenter);
        Assert.True(tanCenter[0].IsClosed);
        Assert.True(Have3DCurves(tanCenter));
    }

    [Fact]
    public void TanCenterOn3()
    {
        var l1 = new CenterArc(new Point3D(0, 0, 0), 1, Angle.FromDegrees(180), Angle.FromDegrees(5));
        var tanCenter = new ConstrainedArcs(l1, center: new Point3D(2, 0, 0)).Edges();
        Assert.Single(tanCenter);
        Assert.True(tanCenter[0].IsClosed);
        Assert.True(Have3DCurves(tanCenter));
    }

    [Fact]
    public void PntCenter1()
    {
        var pntCenter = new ConstrainedArcs(new Point3D(-2.5, 1.5, 0), center: new Point3D(-2, 1, 0)).Edges();
        Assert.Single(pntCenter);
        Assert.True(pntCenter[0].IsClosed);
        Assert.True(Have3DCurves(pntCenter));

        pntCenter = new ConstrainedArcs(new Point3D(-2.5, 1.5, 0), center: global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(-2, 1, 0)).Point).Edges();
        Assert.Single(pntCenter);
        Assert.True(pntCenter[0].IsClosed);
    }

    [Fact]
    public void TanCenArcsCenterEqualsPointReturnsEmpty()
    {
        // The centre on the point: a zero radius, so no circle
        // Edge.MakeConstrainedArcs gave no arcs; the object fails, saying none fit (modeling.no-solution)
        Assert.Equal(ModelingDiagnostics.NoSolution, Assert.Throws<ModelingException>(() => new ConstrainedArcs(new Point3D(0, 0, 0), center: new Point3D(0, 0, 0))).Error.Code);
    }

    [Fact]
    public void TanRadCenterOn1()
    {
        var c1 = new PolarLine(new Point3D(0, 0, 0), 4, Angle.FromDegrees(-20), lengthMode: LengthMode.Horizontal);
        var c3CenterOn = new Line(new Point3D(3, -2, 0), new Point3D(3, 2, 0));
        var tanRadOn = new ConstrainedArcs(new Tangent(c1, Tangency.Any), radius: 1, centerOn: c3CenterOn).Edges();
        Assert.Single(tanRadOn);
        Assert.True(tanRadOn[0].IsClosed);
        Assert.True(Have3DCurves(tanRadOn));
    }

    [Fact]
    public void TanRadCenterOn2()
    {
        var c1 = new PolarLine(new Point3D(0, 0, 0), 4, Angle.FromDegrees(-20), lengthMode: LengthMode.Horizontal);
        var tanRadOn = new ConstrainedArcs(c1, radius: 1, centerOn: Axis3D.XAxis).Edges();
        Assert.Single(tanRadOn);
        Assert.True(tanRadOn[0].IsClosed);
        Assert.True(Have3DCurves(tanRadOn));
    }

    [Fact]
    public void TanRadCenterOn3()
    {
        // The centre on a point rather than a curve (Python passes a Face, a TypeError)
        var c1 = new PolarLine(new Point3D(0, 0, 0), 4, Angle.FromDegrees(-20), lengthMode: LengthMode.Horizontal);
        KerfAssert.Throws<ArgumentException>(() => new ConstrainedArcs(c1, radius: 1, centerOn: new Point3D(0, 0, 0)).Edges());
    }

    [Fact]
    public void TanRadCenterOn4()
    {
        var c1 = new Line(new Point3D(0, 10, 0), new Point3D(10, 10, 0));
        Assert.Throws<ModelingException>(() => new ConstrainedArcs(c1, radius: 1, centerOn: Axis3D.XAxis).Edges());
    }

    [Fact]
    public void Tan31()
    {
        // 3 tangents
        var c5 = new PolarLine(new Point3D(0, 0, 0), 4, Angle.FromDegrees(60));
        var c6 = new PolarLine(new Point3D(0, 0, 0), 4, Angle.FromDegrees(40));
        var c7 = new CenterArc(new Point3D(0, 0, 0), 4, Angle.FromDegrees(0), Angle.FromDegrees(90));
        var tan3 = new ConstrainedArcs(new Tangent(c5, Tangency.Any), new Tangent(c6, Tangency.Any), new Tangent(c7, Tangency.Any)).Edges();
        Assert.Single(tan3);
        Assert.False(tan3[0].IsClosed);

        var tan3b = new ConstrainedArcs(c5, c6, c7, sagitta: Sagitta.Both).Edges();
        Assert.Equal(2, tan3b.Count);
        Assert.True(Have3DCurves(tan3b));
    }

    [Fact]
    public void Tan32()
    {
        try
        {
            Assert.Empty(new ConstrainedArcs(new Line(new Point3D(0, 0, 0), new Point3D(0, 1, 0)), new Line(new Point3D(0, 0, 0), new Point3D(1, 0, 0)), new Line(new Point3D(0, 0, 0), new Point3D(0, -1, 0))).Edges());
        }
        catch (InvalidOperationException e)
        {
            Assert.Contains("Unable to find a circle tangent to all three objects", e.Message);
        }
    }

    [Fact]
    public void Tan33()
    {
        var l1 = new Line(new Point3D(0, 0, 0), new Point3D(10, 0, 0));
        var l2 = new Line(new Point3D(0, 2, 0), new Point3D(10, 2, 0));
        var l3 = new Line(new Point3D(0, 5, 0), new Point3D(10, 5, 0));
        var e = Assert.Throws<ModelingException>(() => new ConstrainedArcs(l1, l2, l3).Edges());
        Assert.Contains("Unable to find a circle tangent to all three objects", e.Message);
    }

    [Fact]
    public void Tan34()
    {
        var l1 = new Line(new Point3D(-1, 0, 0), new Point3D(-1, 2, 0));
        var l2 = new Line(new Point3D(1, 0, 0), new Point3D(1, 2, 0));
        var l3 = new Line(new Point3D(-1, 0, 0), new Point3D(-0.75, 0, 0));
        // Edge.MakeConstrainedArcs gave no arcs; the object fails, saying none fit (modeling.no-solution)
        Assert.Equal(ModelingDiagnostics.NoSolution, Assert.Throws<ModelingException>(() => new ConstrainedArcs(l1, l2, l3)).Error.Code);
    }

    [Fact]
    public void MakeConstrainedArcs3Tan()
    {
        // Correct trimming in _make_3tan_arcs
        var c1 = new CenterArc(new Point3D(0, 20, 0), 20, Angle.FromDegrees(-90), Angle.FromDegrees(90));
        var c2 = new CenterArc(new Point3D(5, 25, 0), 10, Angle.FromDegrees(-90), Angle.FromDegrees(90));
        var ln1 = new Line(c1.PositionAt(1), c2.PositionAt(1));
        var c3 = new RadiusArc(c1.PositionAt(1), c2.PositionAt(1), 10);
        foreach (Edge el in new Edge[] { ln1, c3 })
        {
            var tan3 = new ConstrainedArcs(new Tangent(c1, Tangency.Any), new Tangent(c2, Tangency.Any), new Tangent(el, Tangency.Any), Sagitta.Short).Edges();
            Assert.NotEmpty(el.Intersect(tan3[0]));
        }
    }

    [Fact]
    public void ConstrainedArcs2TanCenterOn()
    {
        // Correct trimming in _make_2tan_on_arcs
        var c1 = new CenterArc(new Point3D(0, 20, 0), 20, Angle.FromDegrees(-90), Angle.FromDegrees(90));
        var ln2 = new Line(c1.PositionAt(1), new Point3D(10, 20, 0));
        var ln3 = new Line(new Point3D(10, 10, 0), ln2.PositionAt(1));
        var ln4 = ConstrainedArcs.CenteredOn(first: c1, second: ln2, centerOn: ln3);
        Assert.NotEmpty(ln4.Vertices().OrderBy(Axis3D.YAxis)[0].Intersect(c1));
    }

    [Fact]
    public void Eggplant()
    {
        // A complex set of 4 arcs
        double rLeft = 0.75, rRight = 1.0, rBottom = 6, rTop = 8;
        var conCircleLeft = new CenterArc(new Point3D(-2, 0, 0), rLeft, Angle.FromDegrees(0), Angle.FromDegrees(360));
        var conCircleRight = new CenterArc(new Point3D(2, 0, 0), rRight, Angle.FromDegrees(0), Angle.FromDegrees(360));
        var eggBottom = new ConstrainedArcs(new Tangent(conCircleRight, Tangency.Outside), new Tangent(conCircleLeft, Tangency.Outside), radius: rBottom).Edges()
            .OrderBy(Axis3D.YAxis)[0];
        var eggTop = new ConstrainedArcs(new Tangent(conCircleRight, Tangency.Enclosing), new Tangent(conCircleLeft, Tangency.Enclosing), radius: rTop).Edges()
            .OrderBy(Axis3D.YAxis)[^1];
        var eggRight = new ThreePointArc(eggBottom.Vertices().OrderBy(Axis3D.XAxis)[^1].Point, conCircleRight.PositionAt(0),
                                         eggTop.Vertices().OrderBy(Axis3D.XAxis)[^1].Point);
        var eggLeft = new ThreePointArc(eggBottom.Vertices().OrderBy(Axis3D.XAxis)[0].Point, conCircleLeft.PositionAt(0.5),
                                        eggTop.Vertices().OrderBy(Axis3D.XAxis)[0].Point);

        var eggPlant = global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([eggLeft, eggTop, eggRight, eggBottom]).Value;
        Assert.True(eggPlant.IsClosed);
        var edges = eggPlant.Edges().OrderBy(eggPlant);
        Assert.Equal(4, Enumerable.Range(0, 4).Count(i => !(edges[i].FindCommonVertex(edges[(i + 1) % 4]) ?? default).IsEmpty));

        // C1 continuity
        Assert.All(Enumerable.Range(0, 4), i => Assert.True(((edges[i]).TangentAt(1) - (edges[(i + 1) % 4]).TangentAt(0)).Magnitude < Constants.Tolerance));
        Assert.True(Have3DCurves([eggBottom, eggTop, eggRight, eggLeft]));
    }

    [Fact]
    public void HigherLevelConstrainedArcs()
    {
        var unitCircle = global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 1.0)).Value;
        var lines = new ConstrainedArcs(unitCircle, Axis3D.YAxis, radius: 1);
        Assert.Equal(4, lines.Edges().Count);

        var axisCentered = new ConstrainedArcs(new Line(new Point3D(0, 0, 0), new Point3D(4, 0, 0)), radius: 1, centerOn: Axis3D.YAxis);
        Assert.Equal(2, axisCentered.Edges().Count);

        var selected = new ConstrainedArcs(unitCircle, Axis3D.YAxis, radius: 1, selector: a => a.GroupBy(Axis3D.YAxis)[^1]);
        Assert.Equal(2, selected.Edges().Count);

        KerfAssert.Throws<ArgumentException>(() => new ConstrainedArcs(unitCircle, Axis3D.YAxis, radius: 1, selector: l => l.Where(GeometryKind.Line)));
    }
}

public class ConstrainedLinesTests
{
    private static Edge UnitCircle() => global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 1.0)).Value;

    [Fact]
    public void EdgeFromLine()
    {
        var p0 = new Point2D(0, 0);
        var p1 = new Point2D(1, 0);
        Assert.Equal(1, ConstrainedSolvers.EdgeFromLine(p0, p1).Length);

        var e = Assert.Throws<ModelingException>(() => ConstrainedSolvers.EdgeFromLine(p0, p0));
        Assert.Contains("they are the same point", e.Message);
    }

    [Fact]
    public void TwoCirclesTangents()
    {
        // Tangent lines between two separated circles
        var c1 = UnitCircle();
        var c2 = UnitCircle().Translated(new Vector3D(3, 0, 0));
        var lines = ConstrainedSolvers.TwoTanLines(c1, c2);
        Assert.Contains(lines.Count, new[] { 4, 2 });
        // Tangent lines don't cut the circle
        Assert.All(lines, ln => Assert.True(c1.DistanceTo(ln) >= -1e-6));
    }

    [Fact]
    public void TwoConstrainedCirclesTangents1()
    {
        var c1 = UnitCircle();
        var c2 = UnitCircle().Translated(new Vector3D(3, 0, 0));
        var lines = ConstrainedSolvers.TwoTanLines(new Tangent(c1, Tangency.Enclosing), c2);
        Assert.Equal(2, lines.Count);
        Assert.All(lines, ln => Assert.True(c1.DistanceTo(ln) >= -1e-6));
        Assert.True(ConstrainedArcsTests.Have3DCurves(lines));
    }

    [Fact]
    public void TwoConstrainedCirclesTangents2()
    {
        var c1 = UnitCircle();
        var c2 = UnitCircle().Translated(new Vector3D(3, 0, 0));
        var lines = ConstrainedSolvers.TwoTanLines(new Tangent(c1, Tangency.Enclosing), new Tangent(c2, Tangency.Enclosing));
        Assert.Single(lines);
        Assert.All(lines, ln => Assert.True(c1.DistanceTo(ln) >= -1e-6));
        Assert.True(ConstrainedArcsTests.Have3DCurves(lines));
    }

    [Fact]
    public void CurveAndPointTangent()
    {
        // Lines tangent to a circle through a point
        var unitCircle = UnitCircle();
        var pt = new Point3D(2.0, 0.0, 0);
        var lines = ConstrainedSolvers.TwoTanLines(unitCircle, pt);
        Assert.Equal(2, lines.Count);
        foreach (var ln in lines)
        {
            Assert.True(Math.Abs(ln.DistanceTo(pt)) <= 1e-6);
            Assert.True(Math.Abs(unitCircle.DistanceTo(ln)) <= Constants.Tolerance);
        }
        Assert.True(ConstrainedArcsTests.Have3DCurves(lines));
    }

    [Fact]
    public void InvalidTangentRaises()
    {
        // Degenerate input: two identical circles have no common tangent the solver gives (OCCT returned degenerate
        // lines, which were skipped; Kerf decision 1544)
        var e0 = Assert.Throws<ModelingException>(() => ConstrainedSolvers.TwoTanLines(UnitCircle(), UnitCircle()));
        Assert.Contains("Unable to find common tangent line(s)", e0.Message);
        var e = Assert.Throws<ModelingException>(() => ConstrainedSolvers.TwoTanLines(UnitCircle(), new Point3D(0, 0, 0)));
        Assert.Contains("Unable to find common tangent line(s)", e.Message);
    }

    [Theory]
    [InlineData(30.0)]
    [InlineData(-30.0)]
    public void OrientedTangentsWithXAxis(double angleDeg)
    {
        // Lines tangent to a circle at ±30° from the X axis
        var lines = ConstrainedSolvers.TanOrientedLines(UnitCircle(), Axis3D.XAxis, angleDeg * Constants.DegToRad);
        Assert.All(lines, ln => Assert.True(Math.Abs(ln.PositionAt(0.5).Z) < 1e-9));

        Assert.Empty(ConstrainedSolvers.TanOrientedLines(UnitCircle(), Axis3D.XAxis, 0));
        Assert.Empty(ConstrainedSolvers.TanOrientedLines(UnitCircle(), Axis3D.Through(new Point3D(0, -2, 0), new Vector3D(1, 0, 0)), 0));
    }

    [Fact]
    public void OrientedTangentsWithYAxis()
    {
        var unitCircle = UnitCircle();
        var lines = ConstrainedSolvers.TanOrientedLines(unitCircle, Axis3D.YAxis, 30 * Constants.DegToRad);
        Assert.NotEmpty(lines);
        Assert.All(lines, ln => Assert.True(unitCircle.DistanceTo(ln) < 1e-6));
        Assert.True(ConstrainedArcsTests.Have3DCurves(lines));
    }

    [Fact]
    public void OrientedConstrainedTangentsWithYAxis()
    {
        var unitCircle = UnitCircle();
        var lines = ConstrainedSolvers.TanOrientedLines(new Tangent(unitCircle, Tangency.Enclosing), Axis3D.YAxis, 30 * Constants.DegToRad);
        Assert.Single(lines);
        Assert.All(lines, ln => Assert.True(unitCircle.DistanceTo(ln) < 1e-6));
        Assert.True(ConstrainedArcsTests.Have3DCurves(lines));
    }

    [Fact]
    public void InvalidOrientedTangentRaises()
    {
        var e = KerfAssert.Throws<ArgumentException>(() => ConstrainedSolvers.TanOrientedLines(UnitCircle(), Axis3D.ZAxis, 1));
        Assert.Contains("reference Axis can't be perpendicular to Frame3D.XY", e.Message);
        e = KerfAssert.Throws<ArgumentException>(() => ConstrainedSolvers.TanOrientedLines(UnitCircle(), Axis3D.Through(new Point3D(1, 2, 3), new Vector3D(0, 0, -1)), 1));
        Assert.Contains("reference Axis can't be perpendicular to Frame3D.XY", e.Message);
    }

    [Fact]
    public void InvalidOrientedTangent()
    {
        Assert.Empty(ConstrainedSolvers.TanOrientedLines(UnitCircle(), Axis3D.Through(new Point3D(1, 0, 0), new Vector3D(0, 1, 0)), 0));
        Assert.Empty(ConstrainedSolvers.TanOrientedLines(UnitCircle().Translated(new Vector3D(0, 1 + 1e-7, 0)), Axis3D.XAxis, 0));
    }

    [Fact]
    public void MakeConstrainedLines0()
    {
        var unitCircle = UnitCircle();
        var lines = new ConstrainedLines(unitCircle, unitCircle.Translated(new Vector3D(3, 0, 0))).Edges();
        Assert.Equal(4, lines.Count);
        Assert.All(lines, ln => Assert.True(unitCircle.DistanceTo(ln) < 1e-6));
        Assert.True(ConstrainedArcsTests.Have3DCurves(lines));
    }

    [Fact]
    public void MakeConstrainedLines1()
    {
        var unitCircle = UnitCircle();
        var lines = new ConstrainedLines(unitCircle, new Point3D(3, 0, 0)).Edges();
        Assert.Equal(2, lines.Count);
        Assert.All(lines, ln => Assert.True(unitCircle.DistanceTo(ln) < 1e-6));
        Assert.True(ConstrainedArcsTests.Have3DCurves(lines));
    }

    [Fact]
    public void MakeConstrainedLines3()
    {
        var unitCircle = UnitCircle();
        var lines = new ConstrainedLines(unitCircle, Axis3D.XAxis, angle: Angle.FromDegrees(30)).Edges();
        Assert.Equal(2, lines.Count);
        foreach (var ln in lines)
        {
            Assert.True(unitCircle.DistanceTo(ln) < 1e-6);
            Assert.True(Math.Abs(ln.PositionAt(1).Y) < 1e-6);
        }
        Assert.True(ConstrainedArcsTests.Have3DCurves(lines));
    }

    [Fact]
    public void MakeConstrainedLines4()
    {
        var unitCircle = UnitCircle();
        var lines = new ConstrainedLines(unitCircle, Axis3D.YAxis, angle: Angle.FromDegrees(30)).Edges();
        Assert.Equal(2, lines.Count);
        foreach (var ln in lines)
        {
            Assert.True(unitCircle.DistanceTo(ln) < 1e-6);
            Assert.True(Math.Abs(ln.PositionAt(1).X) < 1e-6);
        }
        Assert.True(ConstrainedArcsTests.Have3DCurves(lines));
    }

    [Fact]
    public void MakeConstrainedLines5()
    {
        var unitCircle = UnitCircle();
        var lines = new ConstrainedLines(new Tangent(unitCircle, Tangency.Enclosing), Axis3D.YAxis, angle: Angle.FromDegrees(30)).Edges();
        Assert.Single(lines);
        Assert.All(lines, ln => Assert.True(unitCircle.DistanceTo(ln) < 1e-6));
        Assert.True(ConstrainedArcsTests.Have3DCurves(lines));
    }

    [Fact]
    public void MakeConstrainedLines6()
    {
        var unitCircle = UnitCircle();
        var lines = new ConstrainedLines(new Tangent(unitCircle, Tangency.Enclosing), Axis3D.YAxis, direction: new Vector3D(1, 1, 0)).Edges();
        Assert.Single(lines);
        Assert.All(lines, ln => Assert.True(unitCircle.DistanceTo(ln) < 1e-6));
        Assert.True(ConstrainedArcsTests.Have3DCurves(lines));
    }

    [Fact]
    public void MakeConstrainedLinesRaises()
    {
        var e = Assert.Throws<ModelingException>(() => new ConstrainedLines(Axis3D.XAxis, Axis3D.YAxis).Edges());
        Assert.Contains("Unable to find common tangent line(s)", e.Message);
    }

    [Fact]
    public void HigherLevelConstrainedLines()
    {
        var unitCircle = UnitCircle();
        var lines = new ConstrainedLines(unitCircle, Axis3D.YAxis, direction: new Vector3D(1, 1, 0));
        Assert.Equal(2, lines.Edges().Count);

        var selected = new ConstrainedLines(unitCircle, Axis3D.YAxis, direction: new Vector3D(1, 1, 0), selector: l => [l.OrderBy(Axis3D.YAxis)[^1]]);
        Assert.Single(selected.Edges());

        KerfAssert.Throws<ArgumentException>(() => new ConstrainedLines(unitCircle, Axis3D.YAxis, direction: new Vector3D(1, 1, 0), selector: l => l.Where(GeometryKind.Circle)));
    }
}
