using Kerf.Construction;
using Kerf.Healing;

namespace Kerf.Modeling.Tests.Operations;

using Kerf.Modeling;

/// <summary>
/// Decision 3045: the public routes D3 added where deleting the topology factories left a capability without one: a
/// planar face with holes (<c>ShapeFactory.FromWires(…, fix: true)</c>), conic arcs either way round and an ellipse of either
/// radius larger (<c>ShapeFactory.Arc</c>, <c>Ellipse3D.FromRadii</c>), a taper whose holes lean the other way
/// (<c>ModelExtrudeOptions.ReverseHoleTaper</c>), a sheet sewn with its coplanar faces merged (<c>Operations.Sew</c>) and
/// the line between two edges (<c>Operations.Interpolate</c>).
/// </summary>
public class PublicRoutesTests
{
    private static Point3D P(double x, double y, double z = 0) => new(x, y, z);

    private static Wire Square(double size) =>
        ShapeFactory.Polygon([P(0, 0), P(size, 0), P(size, size), P(0, size)], closed: true).Value;

    private static Wire CircleWire(Point3D center, double radius) =>
        ShapeFactory.FromEdges([ShapeFactory.Circle(new Circle3D(Frame3D.At(center), radius)).Value]).Value;

    private static string Brep(Shape shape)
    {
        using var stream = new MemoryStream();
        Assert.True(Kerf.Exchange.Brep.Write(shape, stream).IsSuccess);
        return Convert.ToBase64String(stream.ToArray());
    }

    [Fact]
    public void A_face_with_a_hole_needs_the_fix()
    {
        var outer = Square(10);
        var hole = CircleWire(P(5, 5), 2);
        // Without it: the hole runs the same way round as the outline, and the face isn't valid
        var plain = ShapeFactory.FromWires(outer, [hole], planarOnly: true);
        Assert.True(plain.IsFailure);
        Assert.Equal(DiagnosticCode.InvalidResult, plain.Error!.Code);

        var face = ShapeFactory.FromWires(outer, [hole], planarOnly: true, fix: true).Value;
        Assert.True(face.IsValid);
        Assert.Equal(100 - 4 * Math.PI, face.Area, 9);
        Assert.Single(face.InnerWires());

        // The same face to the byte as the steps Kerf.Modeling took (and the deleted Face.Make): the wires fixed, the face
        // on them unchecked, then the face fixed
        var options = new FixOptions { CheckResult = false };
        var steps = (Face)HealingOperations.FixFace(ShapeFactory.FromWires((Wire)HealingOperations.Fix(outer, options).Value.Shape,
            [(Wire)HealingOperations.Fix(hole, options).Value.Shape], planarOnly: true, checkResult: false).Value).Value.Shape;
        Assert.Equal(Brep(steps), Brep(face));

        // One wire, fixed, as FromWire
        Assert.Equal(100, ShapeFactory.FromWire(outer, planarOnly: true, fix: true).Value.Area, 9);
    }

    // An edge-level arc and the curve-level arc it is the edge of: the same ends, the same length, the same direction
    private static void SameArc(Result<Edge> edge, Result<TrimmedCurve3D> curve)
    {
        Assert.Equal(curve.IsSuccess, edge.IsSuccess);
        if (!curve.IsSuccess)
            return;
        var expected = ShapeFactory.FromCurve(curve.Value).Value;
        Check.Near(expected.StartPoint(), edge.Value.StartPoint());
        Check.Near(expected.EndPoint(), edge.Value.EndPoint());
        Assert.Equal(expected.Length, edge.Value.Length, 9);
        Check.Near(expected.PositionAt(0.25), edge.Value.PositionAt(0.25));
    }

    [Theory]
    [InlineData(0, 90, true)]
    [InlineData(0, 90, false)]
    [InlineData(90, 0, true)]
    [InlineData(90, 0, false)]
    [InlineData(30, 200, false)]
    [InlineData(-90, 90, true)]
    public void A_circle_s_or_ellipse_s_arc_means_what_the_curve_level_arc_means(double start, double end, bool counterclockwise)
    {
        // Decision 3045, review 1: counterclockwise false is the arc from start to end, reversed, as TrimmedCurve3D.Arc has it
        var (a, b) = (Angle.FromDegrees(start), Angle.FromDegrees(end));
        var circle = new Circle3D(Frame3D.XY, 5);
        SameArc(ShapeFactory.Arc(circle, a, b, counterclockwise), TrimmedCurve3D.Arc(circle, a, b, counterclockwise));
        foreach (var ellipse in new[] { new Ellipse3D(Frame3D.XY, 5, 2), Ellipse3D.FromRadii(Frame3D.XY, 2, 5) })
            SameArc(ShapeFactory.Arc(ellipse, a, b, counterclockwise), TrimmedCurve3D.Arc(ellipse, a, b, counterclockwise));
    }

    [Theory]
    [InlineData(-0.5, 0.5, true)]
    [InlineData(-0.5, 0.5, false)]
    [InlineData(0.5, -0.5, true)]
    [InlineData(0.5, -0.5, false)]
    public void A_hyperbola_s_or_parabola_s_arc_means_what_the_curve_level_arc_means(double start, double end, bool counterclockwise)
    {
        // Start after end included: whatever the curve-level arc makes of it, the edge-level one makes too
        var hyperbola = new Hyperbola3D(Frame3D.XY, 3, 2);
        SameArc(ShapeFactory.Arc(hyperbola, start, end, counterclockwise), TrimmedCurve3D.Arc(hyperbola, start, end, counterclockwise));
        var parabola = new Parabola3D(Frame3D.XY, 2);
        SameArc(ShapeFactory.Arc(parabola, 8 * start, 8 * end, counterclockwise), TrimmedCurve3D.Arc(parabola, 8 * start, 8 * end, counterclockwise));
    }

    [Fact]
    public void A_clockwise_arc_from_a_to_b_and_a_tall_ellipse()
    {
        var circle = new Circle3D(Frame3D.XY, 5);
        // Counter-clockwise from 0 to 90: a quarter; the same reversed runs from 90 back to 0
        var quarter = ShapeFactory.Arc(circle, Angle.FromDegrees(0), Angle.FromDegrees(90)).Value;
        var back = ShapeFactory.Arc(circle, Angle.FromDegrees(0), Angle.FromDegrees(90), counterclockwise: false).Value;
        Assert.Equal(5 * Math.PI / 2, quarter.Length, 9);
        Assert.Equal(5 * Math.PI / 2, back.Length, 9);
        Check.Near(P(0, 5), back.StartPoint());
        Check.Near(P(5, 0), back.EndPoint());
        // Clockwise from 0 to 90, three quarters: Arc(circle, 90, 0, false)
        var clockwise = ShapeFactory.Arc(circle, Angle.FromDegrees(90), Angle.FromDegrees(0), counterclockwise: false).Value;
        Assert.Equal(5 * 3 * Math.PI / 2, clockwise.Length, 9);
        Check.Near(P(5, 0), clockwise.StartPoint());
        Check.Near(P(0, 5), clockwise.EndPoint());

        // The larger radius along Y: the major axis is the frame's Y
        var tall = Ellipse3D.FromRadii(Frame3D.XY, 2, 5);
        Assert.Equal(5, tall.MajorRadius);
        Assert.Equal(2, tall.MinorRadius);
        Check.Near(new Vector3D(0, 1, 0), tall.XAxis.Direction.ToVector());
        var wide = Ellipse3D.FromRadii(Frame3D.XY, 5, 2);
        Assert.Equal(new Ellipse3D(Frame3D.XY, 5, 2).MajorRadius, wide.MajorRadius);
        Check.Near(new Vector3D(1, 0, 0), wide.XAxis.Direction.ToVector());
        Assert.ThrowsAny<ArgumentException>(() => new Ellipse3D(Frame3D.XY, 2, 5));
        var whole = ShapeFactory.FromCurve(new EllipseCurve3D(tall)).Value;
        var tallQuarter = ShapeFactory.Arc(tall, Angle.FromDegrees(0), Angle.FromDegrees(90)).Value;
        var tallRest = ShapeFactory.Arc(tall, Angle.FromDegrees(90), Angle.FromDegrees(0), counterclockwise: false).Value;
        Assert.Equal(whole.Length, tallQuarter.Length + tallRest.Length, 9);
        Check.Near(P(0, 5), tallQuarter.StartPoint());
        Check.Near(P(0, 5), tallRest.StartPoint());   // parameter 0, the major axis
        Check.Near(P(-2, 0), tallRest.EndPoint());     // clockwise to parameter 90
    }

    [Fact]
    public void A_taper_s_holes_lean_the_other_way_when_asked()
    {
        var holed = ShapeFactory.FromWires(Square(20), [CircleWire(P(10, 10), 3)], planarOnly: true, fix: true).Value;
        var options = new ModelExtrudeOptions { Taper = Angle.FromDegrees(5), Clean = false };
        var plain = Kerf.Modeling.Operations.Extrude(holed, 5, options).Value;
        var reversed = Kerf.Modeling.Operations.Extrude(holed, 5, options with { ReverseHoleTaper = true }).Value;
        Assert.True(plain.IsValid && reversed.IsValid);
        // The hole's wall is a cone either way; its top circle is the other side of the bottom's
        var lean = 5 * Math.Tan(5 * Math.PI / 180);
        var plainTop = plain.Faces().OrderBy(Axis3D.ZAxis).Last().InnerWires().Single().Edges().Single().Radius!.Value;
        var reversedTop = reversed.Faces().OrderBy(Axis3D.ZAxis).Last().InnerWires().Single().Edges().Single().Radius!.Value;
        Assert.Equal(6, plainTop + reversedTop, 9);
        Assert.Equal(2 * lean, Math.Abs(plainTop - reversedTop), 9);
        Assert.NotEqual(plain.Volume, reversed.Volume, 6);
        var outlineTop = plain.Faces().OrderBy(Axis3D.ZAxis).Last().OuterWire().Value.Length;
        Assert.True(outlineTop < 80, $"outline top {outlineTop}");   // a positive taper narrows the outline
        Assert.True(plainTop > 3, $"hole top {plainTop}");          // and, by default, widens the hole: the walls lean one way

        // A face with no holes is the same either way
        var square = ShapeFactory.FromWire(Square(20), planarOnly: true).Value;
        Assert.Equal(Kerf.Modeling.Operations.Extrude(square, 5, options).Value.Volume,
                     Kerf.Modeling.Operations.Extrude(square, 5, options with { ReverseHoleTaper = true }).Value.Volume, 12);
    }

    [Fact]
    public void Faces_sew_into_a_sheet_merging_the_coplanar_ones_if_asked()
    {
        // Two squares side by side in one plane, and a third standing on the far edge of the second
        var a = ShapeFactory.FromWire(Square(10), planarOnly: true).Value;
        var b = ShapeFactory.FromWire(ShapeFactory.Polygon([P(10, 0), P(20, 0), P(20, 10), P(10, 10)], closed: true).Value, planarOnly: true).Value;
        var c = ShapeFactory.FromWire(ShapeFactory.Polygon([P(20, 0), P(20, 10), P(20, 10, 10), P(20, 0, 10)], closed: true).Value, planarOnly: true).Value;

        var sewn = Kerf.Modeling.Operations.Sew([a, b, c]).Value;
        Assert.Single(sewn.Shells());
        Assert.Equal(3, sewn.Faces().Count);
        Assert.Equal(300, sewn.Faces().Sum(f => f.Area), 9);

        var merged = Kerf.Modeling.Operations.Sew([a, b, c], new SheetOptions { MergeCoplanar = true }).Value;
        Assert.Single(merged.Shells());
        Assert.Equal(2, merged.Faces().Count);
        Assert.Equal(300, merged.Faces().Sum(f => f.Area), 9);

        KerfAssert.Throws<ArgumentNullException>(() => Kerf.Modeling.Operations.Sew(null!));

        // Refused as a failure, never thrown (review 1): faces that don't meet. A face neither planar nor cylindrical is
        // taken since 0.13.0 (decision 94504)
        var far = ShapeFactory.FromWire(ShapeFactory.Polygon([P(50, 0), P(60, 0), P(60, 10), P(50, 10)], closed: true).Value, planarOnly: true).Value;
        var apart = Kerf.Modeling.Operations.Sew([a, far]);
        Assert.Equal(ModelingDiagnostics.SheetFailed, apart.Error!.Code);
        Assert.Equal(2, apart.Error.Shapes.Length);
        var curved = Kerf.Modeling.Operations.Sew([Primitives.Sphere(1).Value.Shape.Faces()[0]]);
        Assert.True(curved.IsSuccess);
    }

    [Fact]
    public void The_line_between_two_edges_interpolates_their_ends()
    {
        var first = ShapeFactory.Line(P(0, 0), P(10, 0)).Value;
        var second = ShapeFactory.Line(P(0, 4), P(10, 8)).Value;
        var midway = Kerf.Modeling.Operations.Interpolate(first, second).Value;
        Check.Near(P(0, 2), midway.Edge.StartPoint());
        Check.Near(P(10, 4), midway.Edge.EndPoint());

        // Edges drawn opposite ways pair start with end; a quarter of the way is nearer the first
        var backward = ShapeFactory.Line(P(10, 8), P(0, 4)).Value;
        var quarter = Kerf.Modeling.Operations.Interpolate(first, backward, 0.25).Value;
        Check.Near(P(0, 1), quarter.Edge.StartPoint());
        Check.Near(P(10, 2), quarter.Edge.EndPoint());

        // A curved edge's ends, interpolated along straight lines: the result is a line
        var arc = ShapeFactory.Arc(new Circle3D(Frame3D.At(P(5, 10)), 5), Angle.FromDegrees(180), Angle.FromDegrees(360)).Value;
        Assert.Equal(GeometryKind.Line, Kerf.Modeling.Operations.Interpolate(first, arc).Value.Edge.GeometryKind);

        // Issue #1038: the ends are paired by the way each edge runs, whether that comes from how it was built or from a
        // reversed orientation
        var low = ShapeFactory.Line(P(0, 0), P(10, 0)).Value;
        var high = ShapeFactory.Line(P(1, 5), P(9, 5)).Value;
        var opposite = ShapeFactory.Line(P(9, 5), P(1, 5)).Value;
        foreach (var (x, y) in new[] { (low, high), (low, opposite), (low, high.Reversed()), (low, opposite.Reversed()), (low.Reversed(), high),
                                        (low.Reversed(), high.Reversed()) })
        {
            var mid = Kerf.Modeling.Operations.Interpolate(x, y).Value.Edge;
            Assert.Equal(9, mid.Length, 5);
            Check.Near(P(5, 2.5), mid.PositionAt(0.5));
            var ends = new[] { mid.PositionAt(0).X, mid.PositionAt(1).X }.Order().ToArray();
            Assert.Equal(0.5, ends[0], 5);
            Assert.Equal(9.5, ends[1], 5);
        }

        KerfAssert.Throws<ArgumentOutOfRangeException>(() => Kerf.Modeling.Operations.Interpolate(first, second, 1.5));
        KerfAssert.Throws<ArgumentException>(() => Kerf.Modeling.Operations.Interpolate(default, second));
    }
}
