using Kerf.Construction;
using Kerf.Healing;

namespace Kerf.Modeling.Tests.Operations;

using Kerf.Modeling;

/// <summary>
/// Decision 52009: the public routes D3 added where deleting the topology factories left a capability without one: a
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

    [Fact]
    public void A_circle_s_arc_runs_either_way_round()
    {
        var circle = new Circle3D(Frame3D.XY, 5);
        var counterclockwise = ShapeFactory.Arc(circle, Angle.FromDegrees(0), Angle.FromDegrees(90)).Value;
        var clockwise = ShapeFactory.Arc(circle, Angle.FromDegrees(0), Angle.FromDegrees(90), counterclockwise: false).Value;
        Assert.Equal(5 * Math.PI / 2, counterclockwise.Length, 9);
        Assert.Equal(5 * 3 * Math.PI / 2, clockwise.Length, 9);
        // Each runs from its start to its end
        Check.Near(P(5, 0), clockwise.StartPoint());
        Check.Near(P(0, 5), clockwise.EndPoint());
        Check.Near(P(5, 0), counterclockwise.StartPoint());
    }

    [Fact]
    public void An_ellipse_of_either_radius_larger_and_its_arcs()
    {
        // The larger radius along Y: the major axis is the frame's Y
        var tall = Ellipse3D.FromRadii(Frame3D.XY, 2, 5);
        Assert.Equal(5, tall.MajorRadius);
        Assert.Equal(2, tall.MinorRadius);
        Check.Near(new Vector3D(0, 1, 0), tall.XAxis.Direction.ToVector());
        var wide = Ellipse3D.FromRadii(Frame3D.XY, 5, 2);
        Assert.Equal(new Ellipse3D(Frame3D.XY, 5, 2).MajorRadius, wide.MajorRadius);
        Check.Near(new Vector3D(1, 0, 0), wide.XAxis.Direction.ToVector());
        Assert.ThrowsAny<ArgumentException>(() => new Ellipse3D(Frame3D.XY, 2, 5));

        // A quarter of each, measured from the major axis, either way round
        var quarter = ShapeFactory.Arc(tall, Angle.FromDegrees(0), Angle.FromDegrees(90)).Value;
        var rest = ShapeFactory.Arc(tall, Angle.FromDegrees(0), Angle.FromDegrees(90), counterclockwise: false).Value;
        var whole = ShapeFactory.FromCurve(new EllipseCurve3D(tall)).Value;
        Assert.Equal(whole.Length, quarter.Length + rest.Length, 9);
        Check.Near(P(0, 5), quarter.StartPoint());
        Check.Near(P(0, 5), rest.StartPoint());
    }

    [Fact]
    public void Hyperbola_and_parabola_arcs()
    {
        var hyperbola = ShapeFactory.Arc(new Hyperbola3D(Frame3D.XY, 3, 2), -0.5, 0.5).Value;
        Check.Near(P(3 * Math.Cosh(-0.5), 2 * Math.Sinh(-0.5)), hyperbola.StartPoint());
        Check.Near(P(3 * Math.Cosh(0.5), 2 * Math.Sinh(0.5)), hyperbola.EndPoint());
        var reversed = ShapeFactory.Arc(new Hyperbola3D(Frame3D.XY, 3, 2), -0.5, 0.5, counterclockwise: false).Value;
        Check.Near(hyperbola.EndPoint(), reversed.StartPoint());

        var parabola = ShapeFactory.Arc(new Parabola3D(Frame3D.XY, 2), 0, 4).Value;
        Check.Near(P(0, 0), parabola.StartPoint());
        Check.Near(P(16 / (4.0 * 2), 4), parabola.EndPoint());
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
        var bottomHole = Math.PI * 3 * 3;
        var lean = 5 * Math.Tan(5 * Math.PI / 180);
        var plainTop = plain.Faces().OrderBy(Axis3D.ZAxis).Last().InnerWires().Single().Edges().Single().Radius!.Value;
        var reversedTop = reversed.Faces().OrderBy(Axis3D.ZAxis).Last().InnerWires().Single().Edges().Single().Radius!.Value;
        Assert.Equal(6, plainTop + reversedTop, 9);
        Assert.Equal(2 * lean, Math.Abs(plainTop - reversedTop), 9);
        Assert.NotEqual(plain.Volume, reversed.Volume, 6);
        var outlineTop = plain.Faces().OrderBy(Axis3D.ZAxis).Last().OuterWire().Value.Length;
        Assert.True(outlineTop < 80, $"outline top {outlineTop}");   // a positive taper narrows the outline
        Assert.True(plainTop > 3, $"hole top {plainTop}");          // and, by default, widens the hole: the walls lean one way
        Assert.True(bottomHole > 0);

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

        var merged = Kerf.Modeling.Operations.Sew([a, b, c], mergeCoplanar: true).Value;
        Assert.Single(merged.Shells());
        Assert.Equal(2, merged.Faces().Count);
        Assert.Equal(300, merged.Faces().Sum(f => f.Area), 9);

        Assert.Throws<ArgumentNullException>(() => Kerf.Modeling.Operations.Sew(null!));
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
        Assert.Equal(GeometryKind.Line, Kerf.Modeling.Operations.Interpolate(first, arc).Value.Edge.GeomType);

        Assert.Throws<ArgumentOutOfRangeException>(() => Kerf.Modeling.Operations.Interpolate(first, second, 1.5));
        Assert.Throws<ArgumentException>(() => Kerf.Modeling.Operations.Interpolate(default, second));
    }
}
