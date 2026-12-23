// A sketch's offset that lost sides, or had a gap between two of them half its distance wide, and was called valid (issue 119).
// Three causes in the kernel, all at a corner of a curve that isn't a circle (decision 83306), and none of its checks looked for
// a side or a gap (decision 83307). Here each profile is given with its sides in every order, both ways round, as one order was
// wrong where another was right, and held to the same profile with its curves as many short lines.
using Kerf.Construction;
using Kerf.Offsets;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Operations;

using Kerf.Modeling;

public class OffsetWholeTests
{
    private static Point3D P(double x, double y) => new(x, y, 0);

    // The issue's two: a Bézier curve closed by five lines, a corner outside the shape where it starts; and a band between two
    // curves of degree 9
    private static readonly Point3D[][] Hump =
        [[P(0.5, 0.3), P(1.2, 0.6), P(2, 1.1), P(3, 1.8)], [P(3, 1.8), P(3, 5)], [P(3, 5), P(-3, 5)], [P(-3, 5), P(-3, 0)], [P(-3, 0), P(0, 0)], [P(0, 0), P(0.5, 0.3)]];

    private static readonly Point3D[] Top = [P(-0.196116, 0.980581), P(3.200075, 1.659819), P(6.591128, 2.083316), P(9.97494, 2.287915), P(13.350217, 2.311054),
        P(16.716805, 2.190103), P(20.074875, 1.961784), P(23.424627, 1.662525), P(26.76617, 1.32837), P(30.099504, 0.995037)];

    private static readonly Point3D[] Bottom = [P(0.196116, -0.980581), P(3.466592, -0.326486), P(6.742205, 0.083351), P(10.02506, 0.283514), P(13.31645, 0.307994),
        P(16.616528, 0.190849), P(19.925125, -0.033213), P(23.24204, -0.329192), P(26.567163, -0.661704), P(29.900496, -0.995037)];

    private static readonly Point3D[][] Band = [Top, [Top[^1], Bottom[^1]], [.. Bottom.Reverse()], [Bottom[0], Top[0]]];

    // Two curves meeting at a notch, the corner outside the shape between them
    private static readonly Point3D[][] Notch =
        [[P(0, 0), P(12, 0)], [P(12, 0), P(12, 6)], [P(12, 6), P(9, 6.5), P(7, 5), P(6, 3)], [P(6, 3), P(5, 5), P(3, 6.5), P(0, 6)], [P(0, 6), P(0, 0)]];

    private static Point3D At(Point3D[] poles, double t)
    {
        var p = poles.ToArray();
        for (int k = p.Length - 1; k > 0; k--)
            for (int i = 0; i < k; i++)
                p[i] += t * (p[i + 1] - p[i]);
        return p[0];
    }

    private static Edge Side(Point3D[] poles, bool reversed)
    {
        Point3D[] p = reversed ? [.. poles.Reverse()] : poles;
        return p.Length == 2 ? ShapeFactory.Line(p[0], p[1]).Value : ShapeFactory.FromCurve(new BezierCurve3D(p)).Value;
    }

    private static Sketch Region(IEnumerable<Edge> sides) => new([(Shape)ShapeFactory.FromWire(ShapeFactory.FromEdgesInAnyOrder([.. sides]).Value, true, true).Value]);

    private static IEnumerable<Sketch> EveryOrder(Point3D[][] sides)
    {
        var n = sides.Length;
        foreach (var reversed in new[] { false, true })
            for (int start = 0; start < n; start++)
                yield return Region(Enumerable.Range(0, n).Select(i => Side(sides[((reversed ? start - i : start + i) + n) % n], reversed)));
    }

    private static double AsLines(Point3D[][] sides, double distance, JoinKind join)
    {
        // With mitres the first and last pieces are short, along the curve's tangents, as a mitre runs on along them (with round
        // corners pieces so short beside the others are refused, and aren't needed)
        const int Pieces = 200;
        double[] ends = join == JoinKind.Intersection ? [1e-4, 1 - 1e-4] : [];
        double[] at = [.. Enumerable.Range(0, Pieces + 1).Select(i => i / (double)Pieces).Concat(ends).Order()];
        var lines = sides.SelectMany(s => s.Length == 2 ? [Side(s, false)]
            : at.Zip(at.Skip(1), (a, b) => Side([At(s, a), At(s, b)], false)));
        return Offset(Region(lines), distance, new ModelOffsetOptions { Join = join }).Value.Area;
    }

    // The furthest the ends of two sides that follow one another are apart, by their curves alone
    private static double Gap(Sketch offset)
    {
        var sides = offset.Faces()[0].OuterWire().Value.OrderEdges();
        Point3D[] Ends(Edge e) => [e.StartPoint(), e.EndPoint()];
        return Enumerable.Range(0, sides.Count).Max(i => Ends(sides[i]).Min(p => Ends(sides[(i + 1) % sides.Count]).Min(q => p.DistanceTo(q))));
    }

    [Theory]
    [InlineData("hump", JoinKind.Intersection, 2)]
    [InlineData("hump", JoinKind.Arc, 2)]
    [InlineData("band", JoinKind.Arc, 2)]
    [InlineData("band", JoinKind.Intersection, 2)]
    [InlineData("notch", JoinKind.Intersection, 4)]
    [InlineData("notch", JoinKind.Arc, 4)]
    public void A_profile_of_curves_is_offset_whole_whatever_the_order_of_its_sides(string name, JoinKind join, int curves)
    {
        var sides = name switch { "hump" => Hump, "band" => Band, _ => Notch };
        foreach (var distance in new[] { -0.1, -0.2, -0.5 })
        {
            var lines = AsLines(sides, distance, join);
            foreach (var region in EveryOrder(sides))
            {
                var offset = Offset(region, distance, new ModelOffsetOptions { Join = join });
                Assert.True(offset.IsSuccess, offset.Error?.Message);
                Assert.True(offset.Value.IsValid);
                Assert.Equal(lines, offset.Value.Area, 1e-3);
                Assert.InRange(Gap(offset.Value), 0, 1e-6);
                // The notch's two curves are each cut at their inflection
                Assert.Equal(name == "hump" ? 1 : curves, offset.Value.Edges().Count(e => e.GeometryKind == GeometryKind.BSpline));
            }
        }
    }

    [Fact]
    public void Sides_that_rightly_go_are_not_missed()
    {
        // A step 1 deep offset inwards by 3: its short side goes, an arc round the corner inside in its place
        Point3D[] step = [P(0, 0), P(10, 0), P(10, 10), P(5, 10), P(5, 9), P(0, 9)];
        var made = Offset(Region(Enumerable.Range(0, 6).Select(i => Side([step[i], step[(i + 1) % 6]], false))), -3);
        Assert.Equal(4 * 3 + 6 - Math.Sqrt(5) - 4.5 * Math.Asin(2 / 3.0), made.Value.Area, 1e-6);
        // A rounded corner past its radius, and a waist that parts in two
        Assert.Equal(14 * 14, Offset(new RectangleRounded(20, 20, 2), -3).Value.Area, 1e-6);
        var dumbbell = Offset(new Rectangle(20, 4) + new Circle(6).Moved(Placement.Translation(-10, 0, 0)) + new Circle(6).Moved(Placement.Translation(10, 0, 0)), -2.5);
        Assert.Equal(2, dumbbell.Value.Faces().Count);
        Assert.Equal(77.927, dumbbell.Value.Area, 0.002);      // by a grid of 0.002: past the disks of 3.5, out to 2.5 from the waist's corners
        // A waist exactly twice the distance wide
        var waist = Offset(new Rectangle(20, 4) + new Circle(6).Moved(Placement.Translation(-10, 0, 0)) + new Circle(6).Moved(Placement.Translation(10, 0, 0)), -2);
        Assert.True(waist.IsSuccess ? Math.Abs(waist.Value.Area - 102.436) < 0.002 : waist.Error!.Code != OffsetDiagnostics.Incomplete, "a waist closing up isn't a side left out");
    }
}
