using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Modeling;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Operations;

/// <summary>A convex edge and a concave one of a face in one call, nearer than their blends reach together (kernel decision 88712).</summary>
public class FilletOverlapTests
{
    private static Part Block(double x0, double y0, double z0, double x1, double y1, double z1) =>
        Placement.Translation(x0, y0, z0) * new Box(x1 - x0, y1 - y0, z1 - z0, align: new Alignment(Align.Minimum, Align.Minimum, Align.Minimum));

    private static Part Boss(double x, double y, double z, double r, double h) =>
        Placement.Translation(x, y, z) * new Cylinder(r, h, align: new Alignment(Align.Center, Align.Center, Align.Minimum));

    private static Edge[] At(Part part, double z, Func<Point3D, bool> on) =>
        [.. part.Edges().Where(e => new[] { 0.0, 0.31, 0.5 }.All(t => Math.Abs(e.PositionAt(t).Z - z) < 1e-6 && on(e.PositionAt(t))))];

    private static double Fits(double r) => (1 - Math.PI / 4) * r * r;

    // The section a wall's foot of b and the flat's end of a, g apart, add by hand: the end rounded, and then a ball at rest on the wall and on the
    // end's round, whose centre is a + b from the round's
    private static double Section(double g, double a, double b)
    {
        double x = g - b;
        if (x >= a)
        {
            return Fits(b) - Fits(a);
        }
        double z = -a + Math.Sqrt((a + b) * (a + b) - (x - a) * (x - a)), from = a + (x - a) * a / (a + b);
        const int n = 200000;
        double sum = 0, width = Math.Sqrt(g - from);
        for (int i = 0; i < n; i++)
        {
            double s = (i + 0.5) / n * width, u = g - s * s; // the ball's side is upright at the wall
            double flat = u >= a ? 0 : -a + Math.Sqrt(a * a - (u - a) * (u - a));
            sum += (z - Math.Sqrt(Math.Max(0, b * b - (u - x) * (u - x))) - flat) * 2 * s * width / n;
        }
        return sum - Fits(a);
    }

    // A wall's foot and the edge of the flat it stands on
    [Theory]
    [InlineData(2.0, 1.0, 2.4)]
    [InlineData(2.0, 1.0, 2.85)]
    [InlineData(1.0, 2.0, 2.4)]
    [InlineData(3.0, 0.5, 3.3)]
    public void A_walls_foot_and_the_edge_beside_it_are_as_worked_out_by_hand(double edge, double foot, double gap)
    {
        Part part = Block(0, 0, 0, gap + 20, 30, 12) + Block(gap, 0, 12, gap + 20, 30, 30);
        Edge end = At(part, 12, p => Math.Abs(p.X) < 1e-6).Single(), root = At(part, 12, p => Math.Abs(p.X - gap) < 1e-6).Single();
        Part made = Fillet(part, [new EdgeFillet(end, edge), new EdgeFillet(root, foot)]).Value;
        Assert.True(made.IsValid);
        Assert.Equal(part.Volume + 30 * Section(gap, edge, foot), made.Volume, 1e-3);
    }

    // Just touching, a hair apart, a hair over and well over: the plate's edge and the foot of a boss on it, against the edge first and then the foot
    [Theory]
    [InlineData(1.5)]
    [InlineData(1.0 + 1e-6)]
    [InlineData(1.0)]
    [InlineData(1.0 - 1e-6)]
    [InlineData(1.0 - 1e-3)]
    [InlineData(0.95)]
    [InlineData(0.6)]
    public void A_boss_and_its_plates_edge_about_where_their_rounds_touch(double share)
    {
        const double r = 3;
        double gap = 2 * r * share;
        Part part = Block(0, -14, 0, gap + 40, 14, 12) + Boss(gap + 8, 0, 12, 8, 15);
        bool Foot(Point3D p) => Math.Abs(p.DistanceTo(new Point3D(gap + 8, 0, 12)) - 8) < 1e-6;
        Edge end = At(part, 12, p => Math.Abs(p.X) < 1e-6).Single();
        double both = Fillet(part, [end, .. At(part, 12, Foot)], r).Value.Volume;
        Part first = Fillet(part, [end], r).Value;
        double apart = first.Volume + Fillet(part, At(part, 12, Foot), r).Value.Volume - part.Volume;
        if (share > 0.99999)
        {
            Assert.Equal(apart, both, 1e-4);
        }
        else
        {
            Assert.Equal(Fillet(first, At(first, 12, Foot), r).Value.Volume, both, 1e-4);
            Assert.True(both < apart, $"{both} for less than {apart}");
        }
    }

    // Chamfers there give another solid in the one order than in the other, so are refused, with what builds. On 5.7 the first of 3 leaves too little
    // flat for the second; a hair under 6 the second fits
    [Theory]
    [InlineData(5.7, false)]
    [InlineData(5.997, true)]
    public void Chamfers_that_overlap_are_refused_and_what_the_message_says_builds(double gap, bool inTwo)
    {
        Part part = Block(0, -14, 0, gap + 40, 14, 12) + Boss(gap + 8, 0, 12, 8, 15);
        bool Foot(Point3D p) => Math.Abs(p.DistanceTo(new Point3D(gap + 8, 0, 12)) - 8) < 1e-6;
        Edge end = At(part, 12, static p => Math.Abs(p.X) < 1e-6).Single();
        Result<Part> made = Chamfer(part, [end, .. At(part, 12, Foot)], 3);
        Assert.True(made.IsFailure);
        Assert.Contains(inTwo ? "chamfer the convex edges first, and then the others" : "Try a smaller length", made.Error!.Message, StringComparison.Ordinal);
        Part first = Chamfer(part, [end], 3).Value;
        Assert.Equal(inTwo, Chamfer(first, At(first, 12, Foot), 3).IsSuccess);
        Assert.True(Chamfer(part, [end, .. At(part, 12, Foot)], 2.8).IsSuccess);
    }
}
