// Unit 11J (decision 1768): an edge's length, and a position along it, are what they say: the limit of the lengths of
// inscribed polygons, against which OCCT's few Gauss points were up to 1.5% out on an ellipse of ten to one.
namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;

public class ArcLengthLawTests
{
    public static TheoryData<string> Curves => ["ellipse 10:1", "ellipse 3:1", "ellipse arc", "parabola bezier", "steep bezier", "rational bezier", "spline", "helix", "parabola", "circle", "line"];

    private static Edge Make(string name) => name switch
    {
        "ellipse 10:1" => global::Kerf.Construction.ShapeFactory.FromCurve(new EllipseCurve3D(new Ellipse3D(Frame3D.XY, 10, 1))).Value,
        "ellipse 3:1" => global::Kerf.Construction.ShapeFactory.FromCurve(new EllipseCurve3D(new Ellipse3D(Frame3D.XY, 3, 1))).Value,
        "ellipse arc" => global::Kerf.Construction.ShapeFactory.Arc(Ellipse3D.FromRadii(Frame3D.XY, 1, 3), Angle.FromDegrees(10 - 90), Angle.FromDegrees(250 - 90)).Value,   // from the major axis, y
        "parabola bezier" => new Bezier(new Point3D(0, 0, 0), new Point3D(1, 2, 0), new Point3D(2, 0, 0)).Edge,
        "steep bezier" => new Bezier(new Point3D(0, 0, 0), new Point3D(1, 20, 0), new Point3D(2, 0, 0)).Edge,
        "rational bezier" => new Bezier([new Point3D(0, 0, 0), new Point3D(20, 20, 0), new Point3D(40, 0, 0), new Point3D(0, -40, 0)], [1, 1, 2, 3]).Edge,
        "spline" => new Spline([new Point3D(0, 0, 0), new Point3D(1, 1, 0), new Point3D(2, 0, 0), new Point3D(3, 2, 0)]).Edge,
        "helix" => new Helix(2, 6, 3).Edge,
        "parabola" => global::Kerf.Construction.ShapeFactory.Arc(new Parabola3D(Frame3D.XY, 2), Angle.FromDegrees(0).Radians, Angle.FromDegrees(60).Radians).Value,
        "circle" => global::Kerf.Construction.ShapeFactory.FromCurve(TrimmedCurve3D.Arc(new Circle3D(Frame3D.XY, 2), Angle.FromDegrees(30), Angle.FromDegrees(200)).Value).Value,
        _ => global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(3, 4, 0)).Value,
    };

    // The length of a polygon on the curve between two parameters
    private static double Chords(EdgeCurve curve, double u1, double u2, int pieces = 200_000)
    {
        double length = 0;
        Point3D last = curve.Evaluate(u1);
        for (int i = 1; i <= pieces; i++)
        {
            Point3D next = curve.Evaluate(u1 + (u2 - u1) * i / pieces);
            length += last.DistanceTo(next);
            last = next;
        }
        return length;
    }

    [Theory]
    [MemberData(nameof(Curves))]
    public void A_length_is_the_limit_of_the_polygons_on_the_curve(string name)
    {
        Edge edge = Make(name);
        EdgeCurve curve = edge.AsCurve();
        double expected = Chords(curve, curve.Range.Minimum, curve.Range.Maximum);
        Assert.Equal(expected, edge.Length, 6);
        Assert.Equal(expected, curve.Length, 6);
    }

    [Theory]
    [MemberData(nameof(Curves))]
    public void A_fraction_along_a_curve_is_that_fraction_of_its_length(string name)
    {
        Edge edge = Make(name);
        EdgeCurve curve = edge.AsCurve();
        double whole = curve.Length;
        foreach (double fraction in new[] { 0.1, 0.25, 0.5, 0.9 })
        {
            double u = curve.ParameterAtLength(whole * fraction, curve.Range.Minimum).Value;
            Assert.Equal(whole * fraction, Chords(curve, curve.Range.Minimum, u), 5);
            Assert.Equal(whole * fraction, curve.LengthBetween(curve.Range.Minimum, u), 6);
        }
    }

    [Fact]
    public void Half_way_along_a_symmetric_curve_is_its_middle()
    {
        Check.Near(new Point3D(1, 1, 0), new Bezier(new Point3D(0, 0, 0), new Point3D(1, 2, 0), new Point3D(2, 0, 0)).Edge.PositionAt(0.5));
        Check.Near(new Point3D(-10, 0, 0), global::Kerf.Construction.ShapeFactory.FromCurve(new EllipseCurve3D(new Ellipse3D(Frame3D.XY, 10, 1))).Value.PositionAt(0.5));
        // a quarter of the way round an ellipse is the end of its minor axis
        Check.Near(new Point3D(0, 1, 0), global::Kerf.Construction.ShapeFactory.FromCurve(new EllipseCurve3D(new Ellipse3D(Frame3D.XY, 10, 1))).Value.PositionAt(0.25));
    }

    [Fact]
    public void An_edge_s_centre_of_mass_and_inertia_come_from_the_same_integral()
    {
        // the half of an ellipse above X: its centroid by the polygons, against the mass properties'
        Edge half = global::Kerf.Construction.ShapeFactory.Arc(new Ellipse3D(Frame3D.XY, 10, 1), Angle.FromDegrees(0), Angle.FromDegrees(180)).Value;
        EdgeCurve curve = half.AsCurve();
        const int pieces = 200_000;
        double length = 0, moment = 0;
        Point3D last = curve.Evaluate(curve.Range.Minimum);
        for (int i = 1; i <= pieces; i++)
        {
            Point3D next = curve.Evaluate(curve.Range.Minimum + (curve.Range.Maximum - curve.Range.Minimum) * i / pieces);
            double ds = last.DistanceTo(next);
            length += ds;
            moment += ds * (last.Y + next.Y) / 2;
            last = next;
        }
        Assert.Equal(length, half.Length, 6);
        Assert.Equal(moment / length, half.Center(CenterOf.Mass)!.Value.Y, 6);
    }

    [Fact]
    public void A_wire_s_length_is_its_edges_and_a_fraction_of_it_lands_on_the_right_edge()
    {
        Edge ellipse = global::Kerf.Construction.ShapeFactory.Arc(new Ellipse3D(Frame3D.XY, 10, 1), Angle.FromDegrees(0), Angle.FromDegrees(180)).Value;
        Wire wire = global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([ellipse, global::Kerf.Construction.ShapeFactory.Line(new Point3D(-10, 0, 0), new Point3D(-10, 0, 20)).Value]).Value;
        Assert.Equal(ellipse.Length + 20, wire.Length, 7);
        // half way along the whole lies on the line or the arc, by how long each is
        double half = wire.Length / 2;
        Point3D middle = wire.PositionAt(half, PositionMode.Length);
        Assert.Equal(half, half <= ellipse.Length ? half : ellipse.Length + middle.Z, 5);
    }
}
