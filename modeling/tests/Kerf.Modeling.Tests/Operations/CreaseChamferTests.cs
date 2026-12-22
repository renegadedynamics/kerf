// Lane RH1 (0.13.0), from its review: a chamfer between curved faces can move the volume either way. Two cylinders of
// radius 10 and height 20 with their axes 2c apart, fused: the upright creases between them are concave, and shallow. A
// chamfer of d on a crease is a flat cut between the two lines d from it, one on each cylinder; where the cylinders
// curve away under that cut faster than the crease opens, the cut takes material, on a concave edge (c = 1, d = 2:
// 2.67471 less). The check by volume of kernel decision 89404 first took every concave edge to add and every convex
// edge to take, and refused 20 of these 48 right results. It now reads a chamfer's edge that way only between two
// planes. The grooves are the same creases from the other side: a block less the two cylinders, the cusps convex.
//
// Every change of volume is held against the closed form: the area between the chord and the two arcs, by the height.
using Kerf.Geometry;

namespace Kerf.Modeling.Tests.Operations;

using Kerf.Modeling;
using static Kerf.Modeling.Operations;

public class CreaseChamferTests
{
    private const double R = 10, H = 20;
    private static readonly Alignment Low = new(Align.Minimum, Align.Minimum, Align.Minimum), Standing = new(Align.Center, Align.Center, Align.Minimum);

    private static Part Cyl(double x) => Placement.Translation(new Vector3D(x, 0, 0)) * (Part)new Cylinder(R, H, align: Standing);

    private static Part Bosses(double c) => Cyl(-c) + Cyl(c);

    private static Part Grooves(double c) => Placement.Translation(new Vector3D(-15, 0, 0)) * (Part)new Box(30, 15, H, align: Low) - Bosses(c);

    // The crease on the side y > 0: upright, at x = 0, y = sqrt(R² − c²)
    private static List<Edge> Crease(Part part, double c)
    {
        double y0 = Math.Sqrt(R * R - c * c);
        return [.. part.Edges().Where(e => Math.Abs(e.PositionAt(0.5).X) < 1e-6 && Math.Abs(e.PositionAt(0.5).Y - y0) < 1e-6
                                           && Math.Abs(e.PositionAt(0).Z - e.PositionAt(1).Z) > 1)];
    }

    // What a chamfer of d adds to the bosses (and so takes from the grooves). The cut meets each circle at the chord d
    // from the crease; on the right circle, centre (c, 0), the crease is at the angle −asin(c/R) from +y and the contact
    // 2 asin(d/2R) further round. The cut is level by symmetry, at the contact's height y1 from −x1 to x1, and the
    // material under it is the area under the two arcs
    private static double Adds(double c, double d)
    {
        double from = -Math.Asin(c / R), to = from + 2 * Math.Asin(d / (2 * R));
        double x1 = c + R * Math.Sin(to), y1 = R * Math.Cos(to);
        // The area under the right circle's arc from x = 0 to x1
        double Under(double x) { double u = x - c; return 0.5 * (u * Math.Sqrt(R * R - u * u) + R * R * Math.Asin(u / R)); }
        return 2 * (y1 * x1 - (Under(x1) - Under(0))) * H;
    }

    public static TheoryData<double, double> Cases()
    {
        var data = new TheoryData<double, double>();
        foreach (double c in new[] { 0.1, 0.25, 0.5, 1, 2, 4 })
        {
            foreach (double d in new[] { 0.5, 1.0, 2.0, 3.0 })
            {
                data.Add(c, d);
            }
        }
        return data;
    }

    // The review's case: axes 2 apart, a chamfer of 2. It takes material on a concave edge
    [Fact]
    public void A_chamfer_of_a_shallow_concave_crease_takes_material()
    {
        Assert.Equal(-2.67471, Adds(1, 2), 5e-6);
        Part part = Bosses(1);
        Result<Part> made = Chamfer(part, Crease(part, 1), 2);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(made.Value.IsValid);
        Assert.Equal(-2.67471, made.Value.Volume - part.Volume, 1e-4);
    }

    [Theory]
    [MemberData(nameof(Cases))]
    public void A_chamfer_of_a_crease_between_two_cylinders_is_right_whichever_way_it_moves_the_volume(double c, double d)
    {
        double adds = Adds(c, d);
        foreach (bool grooves in new[] { false, true })
        {
            Part part = grooves ? Grooves(c) : Bosses(c);
            List<Edge> crease = Crease(part, c);
            Assert.Single(crease);
            Result<Part> made = Chamfer(part, crease, d);
            Assert.True(made.IsSuccess, $"{(grooves ? "grooves" : "bosses")}: {made.Error?.Message}");
            Assert.True(made.Value.IsValid);
            double want = grooves ? -adds : adds;
            Assert.Equal(want, made.Value.Volume - part.Volume, 1e-4 * Math.Abs(want) + 1e-5);
        }
    }

    // A round of the same creases only adds to the bosses and only takes from the grooves, however the faces curve: the
    // ball lies wholly outside the material on a concave edge, and wholly inside it on a convex one
    [Theory]
    [MemberData(nameof(Cases))]
    public void A_round_of_the_same_crease_moves_the_volume_the_way_of_its_edge(double c, double d)
    {
        foreach (bool grooves in new[] { false, true })
        {
            Part part = grooves ? Grooves(c) : Bosses(c);
            Result<Part> made = Fillet(part, Crease(part, c), d);
            if (made.IsFailure)
            {
                // A round that can't be built is refused for its own reasons, never by the volume's way
                Assert.DoesNotContain("can only", made.Error!.Message, StringComparison.Ordinal);
                continue;
            }
            double change = made.Value.Volume - part.Volume;
            Assert.True(grooves ? change < 1e-6 : change > -1e-6, $"{(grooves ? "grooves" : "bosses")} c={c} d={d}: {change:G6}");
        }
    }
}
