// FillOutline makes one face from one closed loop, and fails where an edge given isn't part of it (Swarf's request 8, unit
// 16F), where build123d's make_face, which Kerf 0.6.0 followed, kept the first wire and dropped the rest silently; and
// a 1D fillet or chamfer of a curve of several pieces keeps them all
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Operations;

using Kerf.Modeling;

public class CurvesLeftOutTests
{
    private static Point3D P(double x, double y) => new(x, y, 0);

    private static Curve Frame => new Polyline([P(0, 0), P(40, 0), P(40, 20), P(0, 20)], close: true);

    private static Curve Divider => new Line(P(25, 0), P(25, 20));

    private static Curve Tail => new Line(P(40, 10), P(50, 10));

    // A tail starting exactly on one of the frame's corners, which joins the frame's chain into one open wire
    private static Curve CornerTail => new Line(P(40, 20), P(50, 30));

    private static Curve Square => Placement.Translation(100, 0) * new Polyline([P(0, 0), P(10, 0), P(10, 10), P(0, 10)], close: true);

    private static Shape[] FrameEdges => [.. Frame.Edges().Select(e => (Shape)e)];

    // The error for curves left out, checked for the count and the first one's ends; its shapes are those edges
    private static Diagnostic LeftOut(IEnumerable<Shape> curves, int count, int given, string where)
    {
        var e = Failed(FillOutline(curves));
        Assert.Equal(ModelingDiagnostics.CurvesLeftOut, e.Code);
        Assert.Equal("modeling.curves-left-out", e.Code.ToString());
        var counted = count == 1 ? $"1 of the {given} edges given isn't part of it" : $"{count} of the {given} edges given aren't part of it";
        Assert.Contains($"FillOutline makes one face from one closed loop, and {counted} ({where})", e.Message);
        Assert.Contains("FindRegions", e.Message);
        Assert.Equal(count, e.Shapes.Length);
        Assert.All(e.Shapes, s => Assert.True(s.IsEdge()));
        return e;
    }

    // FillOutline's failure, a result (row 5 of the API review): its first error
    private static Diagnostic Failed(Result<Sketch> made)
    {
        Assert.True(made.IsFailure);
        return made.Error!;
    }

    [Fact]
    public void FrameAndDivider()
    {
        // Swarf's first example: 1 face of 800 mmÂ² and 4 edges in 0.6.0, the divider gone
        var e = LeftOut([Frame, Divider], 1, 5, "the first from (25, 0, 0) to (25, 20, 0)");
        Assert.True(e.Shapes[0].IsSame(Divider.Edges()[0]) || ((Edge)e.Shapes[0]).PositionAt(0.5).IsNear(P(25, 10)));
    }

    [Fact]
    public void FrameAndTail()
    {
        // Swarf's second example: 800 mmÂ² in 0.6.0, the tail gone
        LeftOut([Frame, Tail], 1, 5, "the first from (40, 10, 0) to (50, 10, 0)");
    }

    [Fact]
    public void TailBeforeFrameGivesTheSameError()
    {
        // 0.6.0 threw "Face can only be created with closed wires", the tail's wire coming first
        LeftOut([Tail, Frame], 1, 5, "the first from (40, 10, 0) to (50, 10, 0)");
    }

    [Fact]
    public void TwoOverlappingCircles()
    {
        // Swarf's third example: 314.159 mmÂ² in 0.6.0, the second circle gone
        LeftOut([new CenterArc(P(0, 0), 10, Angle.FromDegrees(0), Angle.FromDegrees(360)), new CenterArc(P(12, 0), 10, Angle.FromDegrees(0), Angle.FromDegrees(360))], 1, 2,
                "the first a closed curve through (22, 0, 0)");
    }

    [Fact]
    public void TwoSeparateLoopsFailWhicheverComesFirst()
    {
        // 0.6.0 gave the frame (800) for one order and the square (100) for the other
        LeftOut([Frame, Square], 4, 8, "the first from (100, 0, 0) to (110, 0, 0)");
        LeftOut([Square, Frame], 4, 8, "the first from (0, 0, 0) to (40, 0, 0)");
    }

    [Fact]
    public void TailEndingOnACornerIsCaught()
    {
        // The tail joins the frame's edges into one open wire: 0.6.0 said the wire wasn't closed; it's left out of the loop
        const string where = "the first from (40, 20, 0) to (50, 30, 0)";
        LeftOut([Frame, CornerTail], 1, 5, where);
        LeftOut([CornerTail, Frame], 1, 5, where);
        LeftOut([.. FrameEdges, CornerTail], 1, 5, where);
        LeftOut([CornerTail, .. FrameEdges], 1, 5, where);
        LeftOut([FrameEdges[0], FrameEdges[1], CornerTail, FrameEdges[2], FrameEdges[3]], 1, 5, where);
    }

    [Fact]
    public void TriangleWithATail()
    {
        // Swarf saw a triangle with a tail come out as the triangle; an outline that comes back to its start and carries on
        const string where = "the first from (0, 0, 0) to (-5, -5, 0)";
        Shape[] lines = [new Line(P(0, 0), P(10, 0)), new Line(P(10, 0), P(5, 8)), new Line(P(5, 8), P(0, 0)), new Line(P(0, 0), P(-5, -5))];
        LeftOut(lines, 1, 4, where);
        LeftOut([lines[3], lines[0], lines[1], lines[2]], 1, 4, where);
        LeftOut([new Polyline([P(0, 0), P(10, 0), P(5, 8), P(0, 0), P(-5, -5)])], 1, 4, where);
    }

    [Fact]
    public void ATailOfTwoEdgesIsLeftOut()
    {
        LeftOut([Frame, CornerTail, new Line(P(50, 30), P(60, 30))], 2, 6, "the first from (40, 20, 0) to (50, 30, 0)");
    }

    [Fact]
    public void AnOutAndBackHairIsLeftOut()
    {
        // The two lines make a closed wire of their own
        LeftOut([Frame, CornerTail, new Line(P(50, 30), P(40, 20))], 2, 6, "the first from (40, 20, 0) to (50, 30, 0)");
    }

    // Issue 185: every edge given was compared with every edge of the face, both edges' ends found along their lengths again
    // each time, so the time grew with the square of the edges
    [Theory]
    [InlineData(6)]
    [InlineData(17)]
    public void AnEdgesEndsAreWorkedOutOnceHoweverManyEdgesTheOutlineHas(int teeth)
    {
        static Point3D Polar(double r, double turn) => P(r * Math.Cos(2 * Math.PI * turn), r * Math.Sin(2 * Math.PI * turn));
        var curves = new List<Shape>();
        for (int i = 0; i < teeth; i++)
        {
            Point3D At(double r, double share) => Polar(r, (i + share) / teeth);
            curves.AddRange(new Spline(At(20, 0), At(21.1, 0.06), At(22, 0.2)).Edges().Select(e => (Shape)e));
            curves.AddRange(new Line(At(22, 0.2), At(22, 0.55)).Edges().Select(e => (Shape)e));
            curves.AddRange(new Spline(At(22, 0.55), At(21.1, 0.69), At(20, 0.75)).Edges().Select(e => (Shape)e));
            curves.AddRange(new Line(At(20, 0.75), At(20, 1)).Edges().Select(e => (Shape)e));
        }

        Kerf.Modeling.Operations.EdgeEnds.s_workedOut = 0;
        var made = FillOutline(curves).Value;

        Assert.Equal(4 * teeth, made.Edges().Count);
        // The edges given and the face's own, each at most once
        Assert.InRange(Kerf.Modeling.Operations.EdgeEnds.s_workedOut, 1, 8 * teeth);
    }

    [Fact]
    public void AnEdgeGivenTwiceIsntLeftOut()
    {
        // A duplicate adds nothing: the face is the frame (0.6.0 threw "Face can only be created with closed wires")
        var sketch = FillOutline([Frame, new Line(P(0, 0), P(40, 0))]).Value;
        Check.AlmostEqual(800, sketch.Area, 9);
        Assert.Equal(4, sketch.Edges().Count);
        // Reversed, and the very same edge twice
        Check.AlmostEqual(800, FillOutline([Frame, new Line(P(40, 0), P(0, 0))]).Value.Area, 9);
        Check.AlmostEqual(800, FillOutline([.. FrameEdges, FrameEdges[2]]).Value.Area, 9);
    }

    [Fact]
    public void TheLoopGivenTwiceIsOneFace()
    {
        // 0.6.0 threw "fix face failed: The fixed face isn't valid"
        var sketch = FillOutline([Frame, Frame]).Value;
        Assert.Single(sketch.Faces());
        Check.AlmostEqual(800, sketch.Area, 9);
    }

    [Fact]
    public void AnEdgeAlongPartOfTheLoopIsntLeftOut()
    {
        var sketch = FillOutline([Frame, new Line(P(10, 0), P(20, 0))]).Value;
        Check.AlmostEqual(800, sketch.Area, 9);
        Assert.Equal(4, sketch.Edges().Count);
    }

    [Fact]
    public void InputThatDoesntCloseFailsSayingWhereItsOpen()
    {
        // An open loop is a failure a caller should expect, not misuse: a result with its code, carrying the curves given
        var e = Failed(FillOutline([new Line(P(0, 0), P(10, 0)), new Line(P(10, 0), P(10, 10))]));
        Assert.Equal(ModelingDiagnostics.LoopNotClosed, e.Code);
        Assert.Equal("modeling.loop-not-closed", e.Code.ToString());
        Assert.Contains("the loop is open from (0, 0, 0) to (10, 10, 0)", e.Message);
        Assert.Equal(2, e.Shapes.Length);
        // Two open pieces, whichever order
        Assert.Equal(ModelingDiagnostics.LoopNotClosed, Failed(FillOutline([Divider, Tail])).Code);
        Assert.Equal(ModelingDiagnostics.LoopNotClosed, Failed(FillOutline([Tail, Divider])).Code);
    }

    [Fact]
    public void TheFailureIsAResultAndMisuseStillThrows()
    {
        Assert.Equal(ModelingDiagnostics.CurvesLeftOut, Failed(FillOutline([Frame, Tail])).Code);
        KerfAssert.Throws<ArgumentNullException>(() => FillOutline((IEnumerable<Shape>)null!));
        KerfAssert.Throws<ArgumentException>(() => FillOutline([global::Kerf.Construction.ShapeFactory.VertexAt(P(0, 0))]));
    }

    // Every use of FillOutline in the tests (the introductory examples, the revolve and offset tests): the same face as
    // 0.6.0's FillOutline, Face.Make of the first wire, flipped up
    public static TheoryData<string> ExistingUses => [.. Uses.Keys];

    private static readonly Dictionary<string, Func<Shape[]>> Uses = new()
    {
        ["frame"] = () => [Frame],
        ["frame edges"] = () => FrameEdges,
        ["introductory 4"] = () =>
        [
            new Curve().Add([
                new Line(P(0, 0), P(80, 0)), new Line(P(80, 0), P(80, 60)),
                new ThreePointArc(P(80, 60), P(60, 90), P(0, 60)), new Line(P(0, 60), P(0, 0)),
            ]).Value,
        ],
        ["introductory 8"] = () =>
        {
            double h = 20.0, w = 20.0, t = 1.0;
            Shape ln = new Polyline(P(0, h / 2), P(w / 2, h / 2), P(w / 2, h / 2 - t), P(t / 2, h / 2 - t),
                                    P(t / 2, t - h / 2), P(w / 2, t - h / 2), P(w / 2, -h / 2), P(0, -h / 2));
            ln += Mirror(ln, Frame3D.YZ);
            return [Frame3D.YZ * ln];
        },
        ["introductory 12"] = () =>
        {
            var l1 = new Spline(new Point3D(55, 30, 0), new Point3D(50, 35, 0), new Point3D(40, 30, 0), new Point3D(30, 20, 0),
                                new Point3D(20, 25, 0), new Point3D(10, 20, 0), new Point3D(0, 20, 0));
            var l2 = new Line(l1.PositionAt(0), P(60, 0));
            var l3 = new Line(l2.PositionAt(1), P(0, 0));
            var l4 = new Line(l3.PositionAt(1), l1.PositionAt(1));
            return [l1, l2, l3, l4];
        },
        ["introductory 15"] = () =>
        {
            var l1 = new Line(P(0, 0), P(80, 0));
            var l2 = new Line(l1.PositionAt(1), l1.PositionAt(1) + new Vector3D(0, 40, 0));
            var l3 = new Line(l2.PositionAt(1), l2.PositionAt(1) + new Vector3D(-20, 0, 0));
            var l4 = new Line(l3.PositionAt(1), l3.PositionAt(1) + new Vector3D(0, -20, 0));
            var l5 = new Line(l4.PositionAt(1), P(0, l4.PositionAt(1).Y));
            Shape ln = new Curve().Add([l1, l2, l3, l4, l5]).Value;
            ln += Mirror(ln, Frame3D.YZ);
            return [ln];
        },
        ["introductory 23"] = () =>
        {
            var l1 = new Polyline(P(-25, 35), P(-25, 0), P(-20, 0), P(-20, 5), P(-15, 10), P(-15, 35));
            return [l1, new Line(l1.PositionAt(1), l1.PositionAt(0))];
        },
        ["introductory 29"] = () =>
        {
            var l1 = new Line(P(0, 0), P(0, 9));
            var l2 = new ThreePointArc(l1.PositionAt(1), P(30, 18), P(60, 9));
            var l3 = new Line(l2.PositionAt(1), P(l2.PositionAt(1).X, 0));
            Shape ln = l1 + l2 + l3;
            ln += Mirror(ln, Frame3D.XZ);
            return [ln];
        },
        ["introductory 30"] = () =>
        {
            Point3D[] pts = [P(0, 0), P(20, 20), P(40, 0), P(0, -40), P(-60, 0), P(0, 100), P(100, 0)];
            return [new Polyline(pts) + new Bezier(pts, [1.0, 1.0, 2.0, 3.0, 4.0, 2.0, 1.0])];
        },
        ["revolve with axis"] = () =>
        {
            var l1 = new Line(P(0, 0), P(0, 12));
            var l2 = new RadiusArc(l1.PositionAt(1), P(20, 10), 50);
            var l3 = new Line(l2.PositionAt(1), P(20, 0));
            return [l1, l2, l3, new Line(l3.PositionAt(1), l1.PositionAt(0))];
        },
        ["line offset"] = () =>
        {
            var l1 = global::Kerf.Construction.ShapeFactory.Line(P(0, 0), P(1, 0)).Value;
            var l2 = global::Kerf.Construction.ShapeFactory.Line(l1.PositionAt(1), P(1, 1)).Value;
            return [Offset([l1, l2], 1).Value];
        },
        ["periodic spline"] = () => [new Spline([P(0, 0), P(10, -3), P(20, 2), P(15, 12), P(4, 10)], periodic: true)],
        ["arc and chord"] = () => [new RadiusArc(P(5, 0), P(-5, 0), 15) + new Line(P(5, 0), P(-5, 0))],
        ["upside-down triangle"] = () => [.. global::Kerf.Construction.ShapeFactory.Polygon([P(0, 0), P(1, 1), P(2, 0)], closed: true).Value.Edges().Select(e => (Shape)e)],
    };

    [Theory]
    [MemberData(nameof(ExistingUses))]
    public void ExistingUsesAreUnchanged(string use)
    {
        var curves = Uses[use]();
        var made = FillOutline(curves).Value;

        var old = global::Kerf.Construction.ShapeFactory.FromWire(Operations.ConnectEdges(curves.SelectMany(c => c.Edges())).Value[0]).Value;
        if (old.NormalAt().Z < 0)
            old = (Face)(-old);
        var face = Assert.Single(made.Faces());
        Assert.Equal(old.Area, face.Area);
        Assert.Equal(old.NormalAt(), face.NormalAt());
        Assert.Equal(old.Edges().Count, face.Edges().Count);
        // Where the curves' ends are separate vertices, the face is built of new edges each time: the same geometry
        Assert.All(face.Edges(), e => Assert.Contains(old.Edges(), o => o.IsSame(e) || o.IsGeometricallyEqual(e)));
    }

    [Fact]
    public void FilletingACurveOfSeveralPiecesKeepsThemAll()
    {
        // 0.6.0 filleted the curve's first wire and dropped the second (3 edges, 19.14 long, of 4 and 40), and failed for a
        // vertex on the second ("Could not find fillet vertex on wire"), the same first-wire pattern as FillOutline's
        var both = (Curve)(new Polyline(P(0, 0), P(10, 0), P(10, 10)) + new Polyline(P(20, 0), P(30, 0), P(30, 10)));
        Assert.Equal(2, both.Wires().Count);
        var arc = Math.PI;   // a quarter circle of radius 2

        var first = Fillet(both, both.Vertices().Where(v => v.Point.IsNear(P(10, 0))), 2).Value;
        Assert.Equal(2, first.Wires().Count);
        Assert.Equal(5, first.Edges().Count);
        Check.AlmostEqual(40 - 4 + arc, first.Edges().Sum(e => e.Length), 9);

        var second = Fillet(both, both.Vertices().Where(v => v.Point.IsNear(P(30, 0))), 2).Value;
        Assert.Equal(5, second.Edges().Count);
        Check.AlmostEqual(40 - 4 + arc, second.Edges().Sum(e => e.Length), 9);

        var each = Fillet(both, both.Vertices().Where(v => v.Point.IsNear(P(10, 0)) || v.Point.IsNear(P(30, 0))), 2).Value;
        Assert.Equal(6, each.Edges().Count);
        Check.AlmostEqual(40 - 8 + 2 * arc, each.Edges().Sum(e => e.Length), 9);

        var chamfered = Chamfer(both, both.Vertices().Where(v => v.Point.IsNear(P(30, 0))), 2).Value;
        Assert.Equal(2, chamfered.Wires().Count);
        Assert.Equal(5, chamfered.Edges().Count);
        Check.AlmostEqual(40 - 4 + 2 * Math.Sqrt(2), chamfered.Edges().Sum(e => e.Length), 9);
    }

    [Fact]
    public void CurvesWhoseEdgesTheFaceRebuildsArentLeftOut()
    {
        // Lines from the ends of a spline aren't joined to it by shared vertices, so the face's edges are new ones, which
        // are matched to those given by their geometry
        var curves = Uses["introductory 12"]();
        var face = FillOutline(curves).Value.Faces()[0];
        Assert.DoesNotContain(face.Edges(), e => curves.Any(c => c.Edges().Any(g => g.IsSame(e))));
        Assert.Equal(4, face.Edges().Count);
    }

    // A closed loop that touches itself bounds no single face (decision 2631): it fails saying where, where the fix's
    // "isn't valid: Bad orientation of subshape" said only that something was wrong; FindRegions gives each region
    [Theory]
    [InlineData("one polyline")]
    [InlineData("two triangles")]
    public void ABowTieTouchingAtACornerFailsSayingWhere(string given)
    {
        Shape[] curves = given == "one polyline"
            ? [new Polyline([P(0, 0), P(10, 5), P(10, -5), P(0, 0), P(-10, 5), P(-10, -5)], close: true)]
            : [new Polyline([P(0, 0), P(10, 5), P(10, -5)], close: true), new Polyline([P(0, 0), P(-10, 5), P(-10, -5)], close: true)];
        var e = Failed(FillOutline(curves));
        Assert.Equal(ModelingDiagnostics.LoopTouchesItself, e.Code);
        Assert.Equal("modeling.loop-touches-itself", e.Code.ToString());
        Assert.Contains("FillOutline makes one face from one closed loop, and this loop touches itself at (0, 0, 0)", e.Message);
        Assert.Contains("FindRegions", e.Message);
        Assert.Equal(6, e.Shapes.Length);
        var regions = FindRegions(curves).Value;
        Assert.Equal(2, regions.Faces().Count);
        Check.AlmostEqual(100, regions.Area, 9);
    }

    [Fact]
    public void ANotchReachingTheFarSideFailsSayingWhere()
    {
        // The notch's tip touches the bottom side in its middle, not at a corner
        var e = Failed(FillOutline([new Polyline([P(0, 0), P(10, 0), P(10, 10), P(6, 10), P(5, 0), P(4, 10), P(0, 10)], close: true)]));
        Assert.Equal(ModelingDiagnostics.LoopTouchesItself, e.Code);
        Assert.Contains("touches itself at (5, 0, 0)", e.Message);
    }

    [Fact]
    public void AHoleTouchingTheOutsideAtACornerIsStillOneFace()
    {
        // The loop runs round the square and the triangle inside it through their shared corner: a valid face, the square
        // less the triangle, as before
        var face = FillOutline([new Polyline([P(0, 0), P(10, 0), P(10, 10), P(0, 10)], close: true), new Polyline([P(0, 0), P(5, 2), P(2, 5)], close: true)]).Value;
        Assert.Single(face.Faces());
        Assert.True(face.IsValid);
        Check.AlmostEqual(89.5, face.Area, 9);
    }
}
