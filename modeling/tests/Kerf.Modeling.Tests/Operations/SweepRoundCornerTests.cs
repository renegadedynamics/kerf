// GitHub issues 197, 200, 203 and 204: sound sweeps round corners that were refused (kernel decisions 84601 to 84604).
// Judged by hand. Every point of a section, at the signed offset t from the path in the path's plane, runs along the path's
// parallel at t, so a sweep's volume is the parallels' lengths added up over the section: at a mitred corner turning by a
// the parallel loses t tan(a/2) from each leg (or gains it, outside), and at a rounded one it gains an arc of a |t| outside.
using Kerf.Construction;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests;

using Kerf.Modeling;

public class SweepRoundCornerTests
{
    private static Point3D P(double x, double y, double z = 0) => new(x, y, z);

    private static Angle Deg(double degrees) => Angle.FromDegrees(degrees);

    private static Sketch HalfDisc(double r) => FillOutline([new CenterArc(P(0, 0), r, Deg(180), Deg(180)), new Line(P(r, 0), P(-r, 0))]).Value;

    private static Sketch Gutter(double outer, double inner) => FillOutline([
        new CenterArc(P(0, 0), outer, Deg(180), Deg(180)), new Line(P(outer, 0), P(inner, 0)),
        new CenterArc(P(0, 0), inner, Deg(0), Deg(-180)), new Line(P(-inner, 0), P(-outer, 0))]).Value;

    // A path in a plane, set down at place; the section's x is to the left of the path, its z along it
    private static Result<Swept<Part>> Along(Sketch section, Point3D[] path, bool close, SweepCorners corners, Placement? place = null, double turn = 0)
    {
        var down = place ?? Placement.Translation(0, 0, 0);
        var way = new Polyline(path, close: close);
        var along = (path[1] - path[0]) / (path[1] - path[0]).Magnitude;
        var start = Placement.FromFrame(Frame3D.At(path[0], new Vector3D(-along.Y, along.X, 0), along));
        return Sweep(down * start * Placement.Rotation(Deg(0), Deg(0), Deg(turn)) * section, (Wire)(down * way).Wires()[0], new ModelSweepOptions { Corners = corners });
    }

    private static double Length(Point3D[] path, bool close) =>
        path.Zip(path.Skip(1)).Sum(p => (p.Second - p.First).Magnitude) + (close ? (path[0] - path[^1]).Magnitude : 0);

    private static void Made(Result<Swept<Part>> swept, double volume, double share = 1e-6)
    {
        Assert.True(swept.IsSuccess, swept.Error?.Message);
        Assert.True(swept.Value.Shape.IsValid);
        Assert.Equal(volume, swept.Value.Shape.Volume, share * volume);
    }

    private static readonly Point3D[] House = [P(0, 0), P(8, 0), P(8, -20), P(45, -20), P(45, 0), P(90, 0), P(90, 42), P(0, 42)];

    private static Sketch Eaves(string section) => section switch
    {
        "half disc" => HalfDisc(1.4),
        "gutter" => Gutter(1.4, 1),
        _ => new Rectangle(3, 1.5),
    };

    // ---- 200: a closed path begun at a corner, wherever it is set down ----

    // Refused at all but the first ("the profile's sides merged into one vertex"): round-off put the section on the path's
    // last side, along which it lies flat
    [Theory]
    [InlineData(0, 0)]
    [InlineData(-5.6, 0)]
    [InlineData(-5.6, -5.6)]
    [InlineData(0.1, 0.1)]
    [InlineData(0.3, 0.7)]
    [InlineData(0.001, 0.001)]
    public void A_mitred_loop_is_the_same_wherever_it_is_set_down(double x, double y)
    {
        Point3D[] path = [.. House.Select(p => P(p.X + x, p.Y + y))];
        foreach (string name in new[] { "half disc", "gutter", "oblong" })
        {
            var section = Eaves(name);
            Made(Along(section, path, true, SweepCorners.Mitered), section.Area * Length(path, true));
        }
    }

    [Fact]
    public void A_mitred_loop_is_the_same_at_any_place_and_turn()
    {
        var random = new Random(200);
        var section = new Rectangle(3, 1.5);
        for (int i = 0; i < 25; i++)
        {
            double At() => 300 * (random.NextDouble() - 0.5);
            var place = Placement.Translation(At(), At(), At()) * Placement.Rotation(Deg(360 * random.NextDouble()), Deg(360 * random.NextDouble()), Deg(360 * random.NextDouble()));
            Made(Along(section, House, true, SweepCorners.Mitered, place), 4.5 * Length(House, true));
        }
    }

    // The section square to the last side, not the first: it belongs to the last, where the path comes in
    [Theory]
    [InlineData(0, 0)]
    [InlineData(0.3, 0.7)]
    [InlineData(-5.6, -5.6)]
    public void A_section_square_to_the_loops_last_side_is_swept_from_it(double x, double y)
    {
        Point3D[] path = [.. House.Select(p => P(p.X + x, p.Y + y))];
        var section = Placement.FromFrame(Frame3D.At(path[0], new Vector3D(1, 0, 0), new Vector3D(0, -1, 0))) * new Rectangle(3, 1.5);
        Made(Sweep(section, new Polyline(path, close: true), new ModelSweepOptions { Corners = SweepCorners.Mitered }), 4.5 * Length(path, true));
    }

    // ---- 203: a closed path begun along a side ----

    [Theory]
    [InlineData(SweepCorners.Mitered)]
    [InlineData(SweepCorners.Round)]
    public void A_loop_begun_along_a_side_is_the_loop_begun_at_a_corner(SweepCorners corners)
    {
        Point3D[] cornered = [P(0, 0), P(25, 0), P(25, 18), P(0, 18)], begun = [P(10, 0), .. cornered.Skip(1), cornered[0]];
        foreach (Sketch section in new Sketch[] { new Rectangle(2, 2), new Rectangle(3, 1), new RectangleRounded(2, 2, 0.2), new Circle(1), new RegularPolygon(1, 6), HalfDisc(1) })
        {
            var one = Along(section, begun, true, corners);
            Made(one, Along(section, cornered, true, corners).Value.Shape.Volume);
            if (corners == SweepCorners.Mitered)
                Made(one, section.Area * 86);
        }

        // Rounded: the half of a 2 by 2 square inside each corner loses 2 tan 45° of its moment, 1, and the half outside
        // gains a quarter turn of its own
        if (corners == SweepCorners.Round)
            Made(Along(new Rectangle(2, 2), begun, true, corners), 344 + 4 * (Math.PI / 2 - 2));
    }

    // ---- 204: a gutter turned round a corner, both ways, both ways up ----

    [Theory]
    [InlineData(30)]
    [InlineData(60)]
    [InlineData(90)]
    [InlineData(120)]
    public void A_gutter_turned_round_a_corner_is_its_mirror_image(double degrees)
    {
        double a = degrees * Math.PI / 180;
        // Half the gutter's moment about the corner's axis is (R³ - r³) / 3
        double moment = (Math.Pow(1.4, 3) - 1) / 3;
        var gutter = Gutter(1.4, 1);
        foreach (int side in new[] { 1, -1 })
            foreach (double over in new[] { 0.0, 180 })
                Made(Along(gutter, [P(0, 0), P(20, 0), P(20 + 15 * Math.Cos(a), side * 15 * Math.Sin(a))], false, SweepCorners.Round, turn: over),
                     35 * gutter.Area + (a - 2 * Math.Tan(a / 2)) * moment);
    }

    // The flat side of a section on the corner's own axis, which sweeps nothing round it
    [Theory]
    [InlineData(60)]
    [InlineData(-60)]
    [InlineData(90)]
    [InlineData(-123)]
    public void A_flat_side_on_the_corners_axis_is_the_same_wherever_it_is_set_down(double degrees)
    {
        double a = degrees * Math.PI / 180;
        foreach (var (section, moment) in new[] { (HalfDisc(1.4), 2 * Math.Pow(1.4, 3) / 3), (Gutter(1.4, 1), 2 * (Math.Pow(1.4, 3) - 1) / 3) })
            foreach (double turn in new[] { 90.0, 270 })
                for (int i = 0; i < 4; i++)
                {
                    var place = Placement.Translation(17.3 * i, -9.1 * i, 3.7 * i) * Placement.Rotation(Deg(31 * i), Deg(12 * i), Deg(77 * i));
                    // The section hangs below its flat side: a quarter turn puts it to the left of the path, three to the right
                    bool left = turn < 180;
                    bool outside = left ? degrees < 0 : degrees > 0;
                    double corner = outside ? Math.Abs(a) * moment : -2 * Math.Tan(Math.Abs(a) / 2) * moment;
                    // Its middle is off the path, so the legs hold the area by the path's length, and the corner the rest
                    Made(Along(section, [P(0, 0), P(20, 0), P(20 + 15 * Math.Cos(a), 15 * Math.Sin(a))], false, SweepCorners.Round, place, turn), 35 * section.Area + corner);
                }
    }

    // ---- 197: a rounded corner between arcs ----

    // A disc of radius r along a flat path fills what lies within r of it: at the height z, the strip of half width
    // w = sqrt(r² - z²), whose parallels at t are as long as the legs' own, cut where they cross inside the corner
    private static double Disc(double r, Func<double, double> parallel)
    {
        // over z and t both: t = r cos p, 2 r sin p the section's height there
        const int n = 20000;
        double sum = 0;
        for (int i = 0; i < n; i++)
        {
            double p = Math.PI * (i + 0.5) / n, h = 2 * r * Math.Sin(p);
            sum += parallel(r * Math.Cos(p)) * h * r * Math.Sin(p) * Math.PI / n;
        }

        return sum;
    }

    // Two like arcs of radius R about (∓c, q), from the top of their hump outwards and mirrored in x = 0, meeting there:
    // the parallel at height t above one is an arc of radius R + t, ending on x = 0 where the two meet below the corner
    [Theory]
    [InlineData(0)]
    [InlineData(90)]
    [InlineData(135)]
    [InlineData(180)]
    [InlineData(270)]
    [InlineData(17)]
    public void Two_arcs_meeting_at_a_corner_are_rounded_wherever_the_circles_seam_is(double seam)
    {
        const double R = 20, c = 12, half = 16;
        Point3D top = P(0, half);
        Edge One(double s) => new ThreePointArc(P(s * 2 * c, half), P(s * c, R), top).Edges()[0];
        Edge a = One(-1), b = new ThreePointArc(top, P(c, R), P(2 * c, half)).Edges()[0];
        // The path dips to the corner: above it is inside, where the parallels at t cross x = 0 at the angle acos(-c/(R+t))
        double end = Math.Asin(c / R), turned = 2 * end;
        double Parallel(double t) => 2 * (R + t) * (end + (t > 0 ? Math.Asin(c / (R + t)) : end)) + (t < 0 ? turned * -t : 0);
        var swept = Sweep([a.PlacementAt(0.0) * Placement.Rotation(Deg(0), Deg(0), Deg(seam)) * new Circle(1)], ShapeFactory.FromEdges([a, b]).Value, new ModelSweepOptions { Corners = SweepCorners.Round });
        Made(swept, Disc(1, Parallel), 2e-6);
    }

    [Theory]
    [InlineData(0)]
    [InlineData(45)]
    [InlineData(135)]
    [InlineData(180)]
    public void A_line_and_an_arc_either_way_are_rounded_wherever_the_circles_seam_is(double seam)
    {
        Edge arc = new ThreePointArc(P(0, 5), P(10, 6), P(20, 0)).Edges()[0], line = new Line(P(-20, -8), P(0, 5)).Edges()[0];
        Edge back = new ThreePointArc(P(20, 0), P(10, 6), P(0, 5)).Edges()[0], on = new Line(P(0, 5), P(-20, -8)).Edges()[0];
        double[] volumes = [.. new[] { new[] { line, arc }, new[] { back, on } }.Select(path =>
        {
            var swept = Sweep([path[0].PlacementAt(0.0) * Placement.Rotation(Deg(0), Deg(0), Deg(seam)) * new Circle(1)], ShapeFactory.FromEdges(path).Value, new ModelSweepOptions { Corners = SweepCorners.Round });
            Assert.True(swept.IsSuccess, swept.Error?.Message);
            Assert.True(swept.Value.Shape.IsValid);
            return swept.Value.Shape.Volume;
        })];
        // The same path either way; a turn of 10.4° loses 2 tan(a/2) - a of the half disc's moment, 2/3, and a little more by the arc's bend
        Assert.Equal(volumes[0], volumes[1], 1e-5);
        Assert.Equal(Math.PI * (line.Length + arc.Length), volumes[0], 1e-3);
    }

    // ---- None that crosses itself gets through ----

    [Theory]
    [InlineData(SweepCorners.Mitered)]
    [InlineData(SweepCorners.Round)]
    public void A_loop_that_crosses_itself_is_refused_wherever_it_is_and_begins(SweepCorners corners)
    {
        // Two sides 2.5 apart under sections 3 wide, begun at each corner and along a side
        Point3D[] narrow = [P(0, 0), P(30, 0), P(30, 2.5), P(0, 2.5)];
        foreach (Sketch section in new Sketch[] { new Rectangle(3, 1), new Circle(1.5), Gutter(1.5, 1.1) })
            for (int first = 0; first < 5; first++)
            {
                Point3D[] path = first < 4 ? [.. narrow.Skip(first), .. narrow.Take(first)] : [P(10, 0), .. narrow.Skip(1), narrow[0]];
                foreach (double at in new[] { 0, 0.3, -5.6 })
                    Assert.False(Along(section, path, true, corners, Placement.Translation(at, 2 * at, 0)).IsSuccess);
            }
    }
}
