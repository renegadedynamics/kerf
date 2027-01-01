// GitHub issues 197, 200, 203 and 204: sound sweeps round corners that were refused (kernel decisions 4137 to 4146).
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

    // A path in a plane, set down at place (its corners themselves, not a shape moved there); the section's x is to the left of
    // the path, its z along it
    private static Result<Swept<Part>> Along(Sketch section, Point3D[] path, bool close, SweepCorners corners, Placement? place = null, double turn = 0)
    {
        var down = place ?? Placement.Translation(0, 0, 0);
        Point3D[] at = [.. path.Select(p => (down * Placement.Translation(p.X, p.Y, p.Z)).Origin)];
        var (along, up) = ((at[1] - at[0]) / (at[1] - at[0]).Magnitude, (down * Placement.Translation(0, 0, 1)).Origin - (down * Placement.Translation(0, 0, 0)).Origin);
        // The path's own start, a last digit off its corner, as a part drawn at it is
        var way = new Polyline(at, close: close);
        var start = Placement.FromFrame(Frame3D.At(way.PositionAt(0), up.Cross(along), along));
        return Sweep(start * Placement.Rotation(Deg(0), Deg(0), Deg(turn)) * section, way, new ModelSweepOptions { Corners = corners });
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

    // A section as nearly square to one of the sides as a direction typed or read back gives it belongs to that side. Held to square
    // within 1e-7, it was left to the side the round-off of the search took: rounded, refused at some placings
    // of these 6; mitred, made with half its volume, valid and with nothing said
    [Theory]
    [InlineData(3, true, SweepCorners.Round)]
    [InlineData(3, false, SweepCorners.Round)]
    [InlineData(6, true, SweepCorners.Round)]
    [InlineData(6, false, SweepCorners.Round)]
    [InlineData(3, true, SweepCorners.Mitered)]
    [InlineData(3, false, SweepCorners.Mitered)]
    [InlineData(6, true, SweepCorners.Mitered)]
    [InlineData(6, false, SweepCorners.Mitered)]
    public void A_section_nearly_square_to_a_side_where_a_loop_begins_is_swept_from_it(int sides, bool first, SweepCorners corners)
    {
        const double Side = 12, Radius = 0.8;
        double turn = 2 * Math.PI / sides;
        // Rounded, half the circle is turned about each corner on its outside, and the parallels are cut at the mitre on its inside
        bool round = corners == SweepCorners.Round;
        double volume = round ? Math.PI * Radius * Radius * Side * sides + sides * (turn - 2 * Math.Tan(turn / 2)) * 2 * Radius * Radius * Radius / 3
            : 1.6 * 0.9 * Side * sides;
        for (int placing = 0; placing < 6; placing++)
        {
            var random = new Random(placing);
            var axis = Ball(random);
            double angle = placing == 0 ? 0 : 6.28 * random.NextDouble();
            var shift = placing == 0 ? new Vector3D(0, 0, 0) : Ball(random) * (placing < 3 ? 10 : 200);
            Vector3D Turned(double x, double y, double z)
            {
                var v = new Vector3D(x, y, z);
                return v * Math.Cos(angle) + axis.Cross(v) * Math.Sin(angle) + axis * (axis.Dot(v) * (1 - Math.Cos(angle)));
            }
            var path = new Point3D[sides];
            double atX = 0, atY = 0;
            for (int i = 0; i < sides; i++)
            {
                path[i] = P(0, 0) + Turned(atX, atY, 0) + shift;
                atX += Side * Math.Cos(i * turn);
                atY += Side * Math.Sin(i * turn);
            }
            foreach (double off in new[] { 0, 2e-7, -2e-7, 1e-6, -1e-6, 1e-5, -1e-5, 1e-4, -1e-4, 1e-3, -1e-3 })
            {
                double heading = (first ? 0 : -turn) + off;
                var normal = Turned(Math.Cos(heading), Math.Sin(heading), 0);
                var section = Placement.FromFrame(Frame3D.At(path[0], normal.Cross(Turned(0, 0, 1)) * -1, normal)) * (round ? (Sketch)new Circle(Radius) : new Rectangle(1.6, 0.9));
                Made(Sweep(section, new Polyline(path, close: true), new ModelSweepOptions { Corners = corners }), volume, 1e-5);
            }
        }

        static Vector3D Ball(Random random)
        {
            while (true)
            {
                var at = new Vector3D(random.NextDouble() * 2 - 1, random.NextDouble() * 2 - 1, random.NextDouble() * 2 - 1);
                if (at.Magnitude is > .1 and < 1)
                    return at / at.Magnitude;
            }
        }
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

    // The same at one corner that turns a little, where the legs meet at a small angle and the cut's ends stray furthest
    [Theory]
    [InlineData(3)]
    [InlineData(5)]
    [InlineData(8.3)]
    [InlineData(11.6)]
    [InlineData(20.27)]
    [InlineData(35)]
    public void A_slight_corner_is_rounded_wherever_it_is_set_down(double degrees)
    {
        double a = degrees * Math.PI / 180, half = 2.0 / 3;
        var random = new Random(8);
        for (int i = 0; i < 5; i++)
        {
            double At() => 300 * (random.NextDouble() - 0.5);
            var place = Placement.Translation(At(), At(), At()) * Placement.Rotation(Deg(360 * random.NextDouble()), Deg(360 * random.NextDouble()), Deg(360 * random.NextDouble()));
            foreach (int side in new[] { 1, -1 })
                foreach (var (section, turn) in new (Sketch, double)[] { (HalfDisc(1), 90), (HalfDisc(1), 270), (Gutter(1, 0.7), 90), (new Circle(1), 90), (new Circle(1), 217) })
                {
                    double moment = section.Area < 1 ? half * (1 - 0.343) : half;
                    double inside = -2 * Math.Tan(a / 2) * moment, outside = a * moment;
                    double corner = section is Circle ? inside + outside : turn == 90 == side > 0 ? inside : outside;
                    Made(Along(section, [P(0, 0), P(9, 0), P(9 + 8 * Math.Cos(a), side * 8 * Math.Sin(a))], false, SweepCorners.Round, place, turn), 17 * section.Area + corner, 3e-6);
                }
        }
    }

    // Turns so slight that near the axis the legs lie within the cut's own allowance of each other: a sliver of up to some
    // 1e-4 is left there uncut. Right before 0.14.0 at these places, and refused by a first form of decision 4145
    [Theory]
    [InlineData(-0.2, 26)]
    [InlineData(0.4, 11)]
    [InlineData(0.5, 1)]
    [InlineData(0.64, 9)]
    [InlineData(-0.64, 9)]
    [InlineData(-0.8, 9)]
    [InlineData(0.9, 31)]
    [InlineData(-1, 27)]
    public void A_corner_that_hardly_turns_is_rounded_as_it_was(double degrees, int seed)
    {
        var random = new Random(seed);
        double At() => 300 * (random.NextDouble() - 0.5);
        var place = Placement.Translation(At(), At(), At()) * Placement.Rotation(Deg(360 * random.NextDouble()), Deg(360 * random.NextDouble()), Deg(360 * random.NextDouble()));
        double a = degrees * Math.PI / 180, turn = Math.Abs(a);
        var way = place * new Polyline([P(0, 0), P(9, 0), P(9 + 8 * Math.Cos(a), 8 * Math.Sin(a))]);
        var start = place * Placement.FromFrame(Frame3D.At(P(0, 0), new Direction3D(0, 1, 0), new Direction3D(1, 0, 0)));
        var swept = Sweep(start * Placement.Rotation(Deg(0), Deg(0), Deg(90)) * new Circle(1.5), way.Wires()[0], new ModelSweepOptions { Corners = SweepCorners.Round });
        // Linux and the Mac refuse these two: the legs' sides "weren't cut where they meet" at 0.4, and the sweep "crosses itself" at 0.5; for 0.15.0
        if (!OperatingSystem.IsWindows() && swept.IsFailure && (degrees, seed) is (0.4, 11) or (0.5, 1))
        {
            Assert.Equal(degrees == 0.4 ? ConstructionDiagnostics.SweepFailed : ConstructionDiagnostics.SweepFolds, swept.Error?.Code);
            return;
        }
        Made(swept, Math.PI * 2.25 * 17 + (turn - 2 * Math.Tan(turn / 2)) * 2 / 3 * 3.375, 3e-6);
    }

    // A section with an end of its edges on the corner's axis, on the inside of the turn, at places all over. The legs' cut
    // stopped some 2e-6 short of the axis at many of them, and the sweep was refused ("input vector has zero norm", ":U1==U2",
    // "Not closed"). A half ring's or half disc's moment about its flat side is two thirds of its radii's cubes
    [Theory]
    [InlineData("gutter", 90, SweepCorners.Round)]
    [InlineData("gutter", 270, SweepCorners.Round)]
    [InlineData("gutter", 90, SweepCorners.Mitered)]
    [InlineData("half disc", 90, SweepCorners.Round)]
    [InlineData("half disc", 270, SweepCorners.Round)]
    [InlineData("half disc", 90, SweepCorners.Mitered)]
    [InlineData("circle", 90, SweepCorners.Round)]
    [InlineData("circle", 270, SweepCorners.Round)]
    public void A_section_ending_on_the_corners_axis_is_turned_wherever_it_is_set_down(string name, double turn, SweepCorners corners)
    {
        double[] degrees = [80, 90, 110, 80];
        Sketch section = name switch { "gutter" => Gutter(0.8, 0.6), "half disc" => HalfDisc(0.8), _ => new Circle(0.8) };
        double moment = 2 * (Math.Pow(0.8, 3) - (name == "gutter" ? Math.Pow(0.6, 3) : 0)) / 3;
        double inside = degrees.Sum(d => 2 * Math.Tan(d * Math.PI / 360)), outside = corners == SweepCorners.Round ? 2 * Math.PI : inside;
        double along = name == "circle" ? outside - inside : turn == 90 ? -inside : outside; // The circle is half on each side
        // A four-sided loop turning by those angles
        List<Point3D> path = [P(0, 0), P(9, 0)];
        double way = degrees[1] * Math.PI / 180;
        path.Add(path[1] + new Vector3D(Math.Cos(way), Math.Sin(way), 0) * 12);
        double back = way + degrees[2] * Math.PI / 180, closing = -degrees[0] * Math.PI / 180;
        // The last two sides meet where the third, run from the second corner, crosses the one that comes back to the start
        Vector3D third = new(Math.Cos(back), Math.Sin(back), 0), last = new(Math.Cos(closing), Math.Sin(closing), 0);
        var gap = path[0] - path[2];
        double run = (gap.X * last.Y - gap.Y * last.X) / (third.X * last.Y - third.Y * last.X);
        path.Add(path[2] + third * run);
        double volume = section.Area * Length([.. path], true) + along * moment;
        var random = new Random(608);
        for (int i = 0; i < 20; i++)
        {
            double At() => 400 * (random.NextDouble() - 0.5);
            var place = Placement.Translation(At(), At(), At()) * Placement.Rotation(Deg(360 * random.NextDouble()), Deg(360 * random.NextDouble()), Deg(360 * random.NextDouble()));
            Made(Along(section, [.. path], true, corners, place, turn), volume, 2e-6);
        }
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
        Made(swept.Map(s => s.As<Part>()), Disc(1, Parallel), 2e-6);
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

    // ---- 197: a corner inside one edge ----

    // The edges joined into one spline, as a curve projected from several edges is
    private static Edge Joined(params Edge[] edges) => Edge.FromCurve(GeometryOperations.Join([.. edges.Select(e =>
    {
        e.TryGetCurve(out var curve, out var range);
        return (BoundedCurve3D)new TrimmedCurve3D(curve!, range.Minimum, range.Maximum);
    })], 1e-6).Value).Value;

    private static Edge Straight(Point3D from, Point3D to) => new Line(from, to).Edges()[0];

    private static Result<Swept<Part>> Pipe(double r, SweepCorners corners, params Edge[] path) =>
        Sweep(path[0].PlacementAt(0.0) * new Circle(r), ShapeFactory.FromEdges(path).Value, new ModelSweepOptions { Corners = corners });

    [Theory]
    [InlineData(1)]
    [InlineData(5)]
    [InlineData(30)]
    [InlineData(90)]
    [InlineData(135)]
    public void A_corner_inside_an_edge_is_turned_as_one_between_two_edges(double degrees)
    {
        double a = degrees * Math.PI / 180;
        Point3D from = P(-20, 0), at = P(0, 0), to = P(20 * Math.Cos(a), 20 * Math.Sin(a));
        // Each half of the disc has a moment of 2/3 about the path
        double rounded = 40 * Math.PI + (a - 2 * Math.Tan(a / 2)) * 2 / 3;
        foreach (var edge in new[] { Joined(Straight(from, at), Straight(at, to)), (Edge)Joined(Straight(to, at), Straight(at, from)).Reversed() })
        {
            var mitred = Pipe(1, SweepCorners.Mitered, edge);
            Made(mitred, 40 * Math.PI);
            var corner = Assert.Single(mitred.Value.Report.Corners);
            Assert.Equal(0, corner.Join);
            Assert.Equal(degrees, corner.Angle.Degrees, 1e-6);
            Assert.True((corner.Point - at).Magnitude < 1e-9);
            Made(Pipe(1, SweepCorners.Round, edge), rounded);
        }
    }

    [Fact]
    public void Corners_inside_edges_are_refused_and_said_by_the_edges_given()
    {
        Edge first = Straight(P(-40, 0), P(-20, 0)), bent = Joined(Straight(P(-20, 0), P(0, 0)), Straight(P(0, 0), P(0, 20))), last = Straight(P(0, 20), P(20, 20));
        var refused = Pipe(1, SweepCorners.Refuse, first, bent, last).Error!;
        Assert.Equal(ModelingDiagnostics.SweepCorner, refused.Code);
        Assert.Contains("the join inside edge 1, at (0, 0, 0)", refused.Message);
        Assert.True(refused.TryGetValue("join", out double join));
        Assert.Equal(1, join);
        var made = Pipe(1, SweepCorners.Mitered, first, bent, last);
        Made(made, 80 * Math.PI);
        Assert.Equal([1, 1], made.Value.Report.Corners.Select(c => c.Join));

        // Too large for the bent edge's second half: its own index, and the corner named
        var tight = Pipe(1, SweepCorners.Mitered, first, Joined(Straight(P(-20, 0), P(0, 0)), Straight(P(0, 0), P(0, 1.5))), Straight(P(0, 1.5), P(20, 1.5))).Error!;
        Assert.Contains("the path's edge 1", tight.Message);
        Assert.Contains("inside its edges, at (0, 0, 0)", tight.Message);
    }

    [Fact]
    public void A_smooth_knot_inside_an_edge_is_no_corner()
    {
        // A line running smoothly on into an arc, one edge
        Edge arc = new ThreePointArc(P(0, 0), P(10 * Math.Sin(0.6), 10 - 10 * Math.Cos(0.6)), P(10 * Math.Sin(1.2), 10 - 10 * Math.Cos(1.2))).Edges()[0];
        var smooth = Pipe(1, SweepCorners.Refuse, Joined(Straight(P(-20, 0), P(0, 0)), arc));
        Made(smooth, 32 * Math.PI, 1e-5);
        Assert.Empty(smooth.Value.Report.Corners);
        Assert.Equal(3, smooth.Value.Shape.Faces().Count);
    }

    // Two like arcs of radius 40.6 meeting at the origin, the second turning on from the first by an angle
    private static Edge[] Arcs(double degrees)
    {
        Edge first = new ThreePointArc(P(-20, -8), P(-10, -2), P(0, 0)).Edges()[0], second = new ThreePointArc(P(0, 0), P(10, 2), P(20, 0)).Edges()[0];
        Vector3D from = second.TangentAt(0.0), to = first.TangentAt(1.0);
        double turn = Math.Atan2(to.Y, to.X) - Math.Atan2(from.Y, from.X) + degrees * Math.PI / 180;
        return [first, (Edge)(Placement.Rotation(Deg(0), Deg(0), Angle.FromRadians(turn)) * (Shape)second)];
    }

    // Too slight to tell from the fit: swept through as before, and no corner
    [Fact]
    public void A_turn_too_slight_to_matter_inside_an_edge_is_swept_through()
    {
        Edge[] arcs = Arcs(3e-4);
        var made = Pipe(1, SweepCorners.Refuse, Joined(arcs));
        Made(made, Math.PI * arcs.Sum(e => e.Length));
        Assert.Empty(made.Value.Report.Corners);
        Assert.Equal(3, made.Value.Shape.Faces().Count);
        Assert.Empty(made.Diagnostics);
    }

    // Slight corners between two arcs joined into one edge, which can seldom be cut there: right before the lane that cut paths at
    // such corners, then refused. Swept through they stray from the mitre by about half the turn's square times the
    // section's reach, and say so: never more than that by much, and never less than a tenth of it once it shows
    [Theory]
    [InlineData("circle", 0.01)]
    [InlineData("circle", 0.1)]
    [InlineData("circle", 1)]
    [InlineData("rectangle", 0.03)]
    [InlineData("rectangle", 0.3)]
    [InlineData("rectangle", 1)]
    [InlineData("hexagon", 0.1)]
    [InlineData("hexagon", 1)]
    public void A_slight_corner_inside_an_edge_is_swept_through_and_what_that_smooths_is_said(string section, double degrees)
    {
        Edge[] arcs = Arcs(degrees);
        Edge path = Joined(arcs);
        Sketch drawn = section switch { "circle" => new Circle(1), "rectangle" => new Rectangle(2, 0.7), _ => new RegularPolygon(1, 6) };
        double turn = degrees * Math.PI / 180;
        foreach (SweepCorners corners in new[] { SweepCorners.Mitered, SweepCorners.Round, SweepCorners.Refuse })
        {
            var made = Sweep(path.PlacementAt(0.0) * drawn, ShapeFactory.FromEdges([path]).Value, new ModelSweepOptions { Corners = corners });
            Made(made, drawn.Area * arcs.Sum(e => e.Length), 3e-5);
            var said = made.Diagnostics.Where(d => d.Code.ToString() == "geometry.conversion-inexact").ToList();
            double off = said.Count > 0 && said[0].TryGetValue("largest", out double largest) ? largest : 0;
            Assert.InRange(off, degrees == 1 ? 0.1 * turn * turn : 0, turn * turn + 7e-5);
            if (off > 0)
                Assert.Contains("swept through, so smoothed over", said[0].Message);
        }
    }

    // Two straight legs joined into one edge, turning little, in any heading and of unequal lengths: the cut between them, tried
    // first, fails for some of these, and the sweep through the corner, right all along, was then not tried
    [Theory]
    [InlineData("ellipse", 30, 10, SweepCorners.Mitered)]
    [InlineData("ellipse", 45, 7, SweepCorners.Mitered)]
    [InlineData("ellipse", 0, 7, SweepCorners.Mitered)]
    [InlineData("circle", 30, 10, SweepCorners.Round)]
    [InlineData("circle", 45, 7, SweepCorners.Round)]
    [InlineData("rectangle", 0, 7, SweepCorners.Round)]
    public void Two_straight_legs_that_hardly_turn_are_swept_whatever_their_heading(string section, double heading, double second, SweepCorners corners)
    {
        Sketch drawn = section switch { "circle" => new Circle(1), "rectangle" => new Rectangle(2, 1), _ => new Ellipse(1, 0.5) };
        foreach (double turn in new[] { 0.001, 0.01, 0.1, 0.5, 1, 3 })
        {
            Vector3D Way(double degrees) => new(Math.Cos(degrees * Math.PI / 180), Math.Sin(degrees * Math.PI / 180), 0);
            Point3D middle = P(0, 0) + Way(heading) * 10;
            Edge path = Joined(Straight(P(0, 0), middle), Straight(middle, middle + Way(heading + turn) * second));
            Made(Sweep(path.PlacementAt(0.0) * drawn, ShapeFactory.FromEdges([path]).Value, new ModelSweepOptions { Corners = corners }), drawn.Area * (10 + second), 3e-5 + 0.2 * Math.Pow(turn * Math.PI / 180, 2));
        }
    }

    // What is said of a corner smoothed over is no less than what is smoothed: points of the two legs' sides, up to the
    // bisecting plane, are measured to the sweep's faces
    [Theory]
    [InlineData("off", 5, false)]
    [InlineData("off", -5, false)]
    [InlineData("L", 5, false)]
    [InlineData("circle", 5, false)]
    [InlineData("circle", 0.12, true)]
    [InlineData("L", 0.1, true)]
    [InlineData("wedge", -1, false)]
    [InlineData("wedge", 1, false)]
    [InlineData("diamond", -2.84, false)]
    [InlineData("diamond", 5, true)]
    public void What_is_said_of_a_corner_smoothed_over_is_no_less_than_it_is(string section, double degrees, bool arcs)
    {
        const double radius = 20, length = 10;
        double turn = degrees * Math.PI / 180;
        // The first leg ends at the origin going along x; the second turns left from there
        (Point3D, Vector3D) First(double back) => arcs ? (P(-radius * Math.Sin(back / radius), radius * (1 - Math.Cos(back / radius))), new Vector3D(Math.Cos(back / radius), -Math.Sin(back / radius), 0))
            : (P(-back, 0), new Vector3D(1, 0, 0));
        (Point3D, Vector3D) Second(double on) => (P(radius * (Math.Sin(turn + on / radius) - Math.Sin(turn)), radius * (Math.Cos(turn) - Math.Cos(turn + on / radius))),
            new Vector3D(Math.Cos(turn + on / radius), Math.Sin(turn + on / radius), 0));
        Edge second = new ThreePointArc(P(0, 0), Second(length / 2).Item1, Second(length).Item1).Edges()[0];
        Edge first = arcs ? new ThreePointArc(First(length).Item1, First(length / 2).Item1, P(0, 0)).Edges()[0] : Straight(First(length).Item1, P(0, 0));
        Edge path = Joined(first, second);
        (double X, double Y)[] corners = section switch
        {
            "off" => [(0.2, -0.5), (1, -0.5), (1, 0.5), (0.2, 0.5)],
            "L" => [(-1, -1), (1, -1), (1, -0.4), (-0.4, -0.4), (-0.4, 1), (-1, 1)],
            // Thin at a tip, which is drawn in and leaves what is made near the section's sides all the same
            "wedge" => [(0, -0.2565), (5.78, 0), (0, 0.2565)],
            "diamond" => [(-1.068, 0), (0.534, -0.1275), (5.34, 0), (0.534, 0.1275)],
            _ => [.. Enumerable.Range(0, 48).Select(i => (Math.Cos(i * Math.PI / 24), Math.Sin(i * Math.PI / 24)))],
        };
        Sketch drawn = section == "circle" ? new Circle(1)
            : FillOutline([.. corners.Select((c, i) => new Line(P(c.X, c.Y), P(corners[(i + 1) % corners.Length].X, corners[(i + 1) % corners.Length].Y)))]).Value;
        (Point3D start, Vector3D into) = First(length);
        var made = Sweep(Placement.FromFrame(Frame3D.At(start, new Vector3D(-into.Y, into.X, 0), into)) * drawn, ShapeFactory.FromEdges([path]).Value,
                         new ModelSweepOptions { Corners = SweepCorners.Refuse });
        Assert.True(made.IsSuccess, made.Error?.ToString());
        var said = made.Diagnostics.Where(d => d.Message.Contains("smoothed over")).ToList();
        Assert.Single(said);
        Assert.True(said[0].TryGetValue("largest", out double largest));

        var faces = made.Value.Shape.Faces().ToList();
        Vector3D bisecting = new Vector3D(1, 0, 0) + Second(0).Item2;
        double strays = 0;
        for (double from = 1e-3; from < 5; from *= 2)
        {
            foreach (int side in new[] { -1, 1 })
            {
                (Point3D at, Vector3D along) = side < 0 ? First(from) : Second(from);
                foreach (var ((x, y), i) in corners.Select((c, i) => (c, i)))
                {
                    var next = corners[(i + 1) % corners.Length];
                    foreach (double k in section == "circle" ? [0.0] : new[] { 0, 0.3, 0.7 })
                    {
                        Point3D point = at + new Vector3D(-along.Y, along.X, 0) * (x + k * (next.X - x)) + new Vector3D(0, 0, y + k * (next.Y - y));
                        if ((point - P(0, 0)).Dot(bisecting) * side > 0)
                            strays = Math.Max(strays, faces.Min(f => f.DistanceTo(point)));
                    }
                }
            }
        }

        Assert.True(strays > 1e-5, $"{strays}");
        Assert.InRange(largest, strays, 3 * strays);
    }

    // The kernel's own sweep and the modelling layer's fit the corner differently, and say the same of it: a pipe strays by 1 less
    // the cosine of the turn, seen from either leg
    [Theory]
    [InlineData(1)]
    [InlineData(5)]
    [InlineData(9)]
    public void The_kernel_and_the_layer_say_the_same_of_a_corner_smoothed_over(double degrees)
    {
        double turn = degrees * Math.PI / 180, strays = 1 - Math.Cos(turn);
        Vector3D Way(double angle) => new(Math.Cos(angle), Math.Sin(angle), 0);
        Point3D middle = P(0, 0) + Way(1.5) * 10;
        Edge path = Joined(Straight(P(0, 0), middle), Straight(middle, middle + Way(1.5 + turn) * 10));
        Wire along = ShapeFactory.FromEdges([path]).Value;
        Sketch circle = Placement.FromFrame(Frame3D.At(P(0, 0), new Vector3D(0, 0, 1), Way(1.5))) * new Circle(1);
        var made = Sweeps.Sweep(circle.Faces()[0].OuterWire().Value, along, new SweepOptions { Transition = TransitionMode.RightCorner });
        Assert.True(made.IsSuccess, made.Error?.ToString());
        Assert.InRange(Said(made.Diagnostics), strays, 1.3 * strays);
        if (degrees < 5.7)
            Assert.Equal(Said(made.Diagnostics), Said(Sweep(circle, along, new ModelSweepOptions { Corners = SweepCorners.Refuse }).Diagnostics), 0.03 * strays);

        static double Said(IEnumerable<Diagnostic> diagnostics) =>
            Assert.Single(diagnostics, d => d.Message.Contains("smoothed over")).TryGetValue("largest", out double largest) ? largest : 0;
    }

    // Under Mitered and Round it is swept through and said up to 10.3 degrees, and cut past that; under Refuse up to 5.7
    [Fact]
    public void A_corner_inside_an_edge_is_swept_through_only_where_it_turns_little()
    {
        Edge[] arcs = Arcs(3);
        foreach (SweepCorners corners in new[] { SweepCorners.Mitered, SweepCorners.Round })
        {
            var made = Pipe(1, corners, Joined(arcs));
            Made(made, Math.PI * arcs.Sum(e => e.Length), 2e-4);
            Assert.Empty(made.Value.Report.Corners);
            Assert.Contains(made.Diagnostics, d => d.Message.Contains("smoothed over"));
        }
        var sharper = Pipe(1, SweepCorners.Mitered, Joined(Arcs(12)));
        Assert.True(sharper.IsSuccess ? sharper.Value.Report.Corners.Length == 1 : sharper.Error!.Message.Contains("couldn't be cut where they meet"),
                    sharper.Error?.Message ?? "no corner is reported");
        var kept = Pipe(1, SweepCorners.Refuse, Joined(arcs));
        Made(kept, Math.PI * arcs.Sum(e => e.Length), 2e-4);
        Assert.Contains(kept.Diagnostics, d => d.Message.Contains("smoothed over"));
        Assert.Equal(ModelingDiagnostics.SweepCorner, Pipe(1, SweepCorners.Refuse, Joined(Arcs(6))).Error!.Code);
    }

    // The path's last leg comes back along its first, so the sweep's end lies in its start with their sides together: no face
    // crosses another at an angle. Where it stops short of the start, or against it, it is right
    [Theory]
    [InlineData("circle", 3)]
    [InlineData("circle", 0.5)]
    [InlineData("circle", 0.01)]
    [InlineData("circle", -0.01)]
    [InlineData("circle", -0.5)]
    [InlineData("ellipse", 3)]
    [InlineData("ellipse", 0.01)]
    [InlineData("ellipse", -0.01)]
    [InlineData("rectangle", 3)]
    [InlineData("rectangle", -0.01)]
    public void A_path_that_runs_back_along_its_own_start_is_refused(string section, double over)
    {
        Sketch drawn = section switch { "circle" => new Circle(1), "rectangle" => new Rectangle(2, 1), _ => new Ellipse(1, 0.5) };
        Point3D[] path = [P(0, 0), P(14, 0), P(14, 14), P(-14, 14), P(-14, 0), P(over, 0)];
        // An ellipse can seldom be mitred at 90 degrees
        foreach (SweepCorners corners in section == "ellipse" ? new[] { SweepCorners.Round } : [SweepCorners.Round, SweepCorners.Mitered])
        {
            var swept = Sweep(Placement.FromFrame(Frame3D.At(path[0], new Vector3D(0, 1, 0), new Vector3D(1, 0, 0))) * drawn, ShapeFactory.Polygon(path, closed: false).Value,
                              new ModelSweepOptions { Corners = corners });
            Assert.Equal(over < 0, swept.IsSuccess);
            if (over > 0)
                Assert.Contains("crosses itself", swept.Error!.Message);
        }
    }

    // Two arcs of one circle that overlap: no corner, and no face through another
    [Fact]
    public void Arcs_that_lap_over_each_other_are_refused()
    {
        Point3D On(double degrees) => P(10 * Math.Cos(degrees * Math.PI / 180), 10 * Math.Sin(degrees * Math.PI / 180));
        Edge Arc(double from, double to) => new ThreePointArc(On(from), On((from + to) / 2), On(to)).Edges()[0];
        var swept = Pipe(1, SweepCorners.Round, Arc(0, 200), Arc(200, 380));
        Assert.False(swept.IsSuccess);
        Assert.Contains("crosses itself", swept.Error!.Message);
        Assert.True(Pipe(1, SweepCorners.Round, Arc(0, 200), Arc(200, 340)).IsSuccess);
    }

    // Ellipses with their seam on the inside of a slight rounded corner, whose legs' seams end some thousandths apart there: right as
    // they were, and that is said
    private static readonly (double B, double[] At, double[] Into, double First, double[] On, double Second, double[] Major)[] SlightCorners =
    [
        (0.7784547298040692, [13.121322641671322, 4.654057139835347, 35.64486991876963], [0.3120483635763576, 0.7361768248731738, -0.6005576586048751], 6.360716915857381,
        [0.31615521972028443, 0.7245848503985314, -0.6123909467134183], 7.908159130210134, [0.8425565360298835, -0.5065238393836915, -0.18311767727155118]),
        (0.8204063463482072, [20.48580843046578, 25.651517219679203, 15.672563116845007], [0.13110611118115584, -0.5355123855121396, -0.8342887225499648], 8.369940690868507,
        [0.10991629977143685, -0.5413728936447442, -0.8335669121739852], 7.198147481399657, [-0.5923865780679138, -0.7171053702297892, 0.3672029821673358]),
        (0.8968214274212866, [45.0118752406034, 42.78306809383587, 10.382035193211415], [-0.811827951573844, -0.38904530749465405, -0.43540685084160863], 6.334124673779185,
        [-0.8368100677491656, -0.3655872577374669, -0.4075473806732616], 8.814447551879313, [-0.17570299287407085, -0.5483607443235661, 0.8175750438828225]),
        (0.7157679274255168, [3.967247905194409, 24.7720166224856, 44.06957409534118], [-0.8611134378466715, -0.40973873240461983, -0.30099471478307066], 6.311923177592421,
        [-0.8512473925353221, -0.41410276782525396, -0.32233022567125047], 9.772808821766084, [0.3854805577744203, -0.9121957657521216, 0.13893748422158161]),
    ];

    [Theory]
    [InlineData(0)]
    [InlineData(1)]
    [InlineData(2)]
    [InlineData(3)]
    public void An_ellipse_round_a_slight_corner_is_rounded_as_it_was(int which)
    {
        var (b, at, into, first, on, second, major) = SlightCorners[which];
        static Vector3D V(double[] v) => new(v[0], v[1], v[2]);
        Point3D start = P(at[0], at[1], at[2]), corner = start + V(into) * first;
        var made = Sweep(Placement.FromFrame(Frame3D.At(start, V(major), V(into))) * new Ellipse(1, b), new Polyline([start, corner, corner + V(on) * second]),
                         new ModelSweepOptions { Corners = SweepCorners.Round });
        Made(made, Math.PI * b * (first + second));
        Assert.Contains(made.Diagnostics, d => d.Code.ToString() == "geometry.conversion-inexact" && d.TryGetValue("largest", out double apart) && apart is > 1e-3 and < 1e-2);
    }

    // The two arcs as edges of their own, thin and turning by next to nothing: one end of the cut was taken for the other
    [Fact]
    public void Two_arcs_that_hardly_turn_are_mitred_as_they_were()
    {
        Edge[] arcs = Arcs(0.03);
        Made(Pipe(0.3, SweepCorners.Mitered, arcs), 0.09 * Math.PI * arcs.Sum(e => e.Length));
    }

    // A path that comes back over its first leg to a sharp corner, whose mitre's tip, reaching r / cos(a/2) from it, runs through that leg
    // where the depth is more than nothing. Given as right before, with what overlaps counted twice
    [Theory]
    [InlineData("circle", 120, 0.8)]
    [InlineData("circle", 120, 0.03)]
    [InlineData("circle", 150, 0.3)]
    [InlineData("circle", 90, 0.1)]
    [InlineData("circle", 60, -0.05)]
    [InlineData("circle", 120, -0.05)]
    [InlineData("rectangle", 120, 0.3)]
    [InlineData("rectangle", 90, 1e-3)]
    [InlineData("rectangle", 90, 0)]
    [InlineData("rectangle", 120, -0.05)]
    public void A_mitres_tip_through_another_leg_is_refused(string section, double degrees, double depth)
    {
        // The rectangle lies with its short side in the path's plane
        double half = degrees * Math.PI / 360, reach = section == "circle" ? 1 : 0.5, y = reach + reach / Math.Cos(half) - depth;
        Vector3D into = new(-Math.Cos(half), -Math.Sin(half), 0), on = new(-Math.Cos(half), Math.Sin(half), 0);
        Point3D corner = P(6, y), from = corner - into * 14;
        Point3D[] path = [P(0, 0), P(from.X + 8, 0), P(from.X + 8, from.Y), from, corner, corner + on * 12];
        Edge[] legs = [.. path.Zip(path.Skip(1), Straight)];
        foreach (Edge[] edges in new[] { legs, [Joined(legs)] })
        {
            Sketch drawn = section == "circle" ? new Circle(1) : new Rectangle(2, 1);
            var swept = Sweep(edges[0].PlacementAt(0.0) * drawn, ShapeFactory.FromEdges(edges).Value, new ModelSweepOptions { Corners = SweepCorners.Mitered });
            if (depth > 0)
                Assert.Contains("crosses itself", swept.Error!.Message);
            else
                Made(swept, drawn.Area * Length(path, false), 1e-5);
        }
    }

    // A pipe whose last corner, a ball of its radius, comes at its own start by the angle and gap given: where the gap is negative it
    // runs through the start's rim. Built before, valid, with what overlaps counted twice
    [Theory]
    [InlineData(45, -0.11)]
    [InlineData(20, -0.005)]
    [InlineData(70, -0.05)]
    [InlineData(70, 0.05)]
    [InlineData(80, 0.005)]
    public void A_rounded_corner_through_the_sweeps_own_start_is_refused(double degrees, double gap)
    {
        const double r = 1.5;
        var (sin, cos) = Math.SinCos(degrees * Math.PI / 180);
        double left = (r + gap) * cos, down = r + (r + gap) * sin;
        Point3D[] path = [P(0, 0), P(12, 0), P(12, -15), P(-left, -15), P(-left, -down), P(-left - 7, -down)];
        var swept = Along(new Circle(r), path, false, SweepCorners.Round);
        if (gap > 0)
        {
            Made(swept, Math.PI * r * r * Length(path, false) + 4 * (Math.PI / 2 - 2) * 2 / 3 * r * r * r);
            return;
        }
        Assert.Contains("crosses itself", swept.Error!.Message);
    }

    // Built before with nothing said, valid and up to 9% too small: the cut ran along the ellipse's sides, off the mitre's plane, and
    // its edge was given a tolerance as wide as that. Refused now, or right. A centered section round a mitre is its area times the path
    [Theory]
    [InlineData(0.42, 76, 40, 14, 16)]
    [InlineData(0.74, 69, 65, 6, 14)]
    [InlineData(0.55, 26, 115, 11, 12)]
    [InlineData(0.41, 59, 110, 14, 5)]
    public void An_ellipse_mitred_along_a_cut_gone_astray_is_never_given_as_right(double b, double turn, double degrees, double first, double second)
    {
        var (sin, cos) = Math.SinCos(degrees * Math.PI / 180);
        var swept = Along(new Ellipse(1, b), [P(0, 0), P(first, 0), P(first + second * cos, second * sin)], false, SweepCorners.Mitered, turn: turn);
        if (swept.IsSuccess)
        {
            Made(swept, Math.PI * b * (first + second));
            return;
        }
        // The cut comes out differently by processor. Windows x64 refuses all four as off the mitre's plane; an Apple M1 builds two of them right and
        // finds next to none of the cut in the others. Linux does as the Mac in three. So they may refuse for either reason; MACDIFF, for 0.15.0
        if (!OperatingSystem.IsWindows())
        {
            Assert.Equal(ConstructionDiagnostics.SweepFailed, swept.Error?.Code);
            Assert.Matches("the two legs' sides couldn't be cut where they meet|off the mitre's plane", swept.Error!.Message);
            return;
        }
        Assert.Contains("couldn't be cut where they meet", swept.Error!.Message);
        Assert.Contains("off the mitre's plane", swept.Error.Message);
    }

    // A disc of radius 4 round a corner of about 150°, whose legs the kernel cuts along 0.09 of the disc's 25: refused, with what
    // was made kept to look at, and said by a warning where the result isn't checked
    [Fact]
    public void A_corner_that_was_not_cut_is_said_and_what_was_made_is_kept()
    {
        Wire path = ShapeFactory.Polygon([P(0, 0), P(20, 0), P(2, 6, 3)], closed: false).Value;
        Wire disc = Wire.FromEdges([Edge.Circle(new Circle3D(new Frame3D(P(0, 0), new Direction3D(1, 0, 0)), 4)).Value]).Value;
        var swept = Kerf.Construction.Sweeps.Sweep(disc, path);
        Assert.Contains("couldn't be cut where they meet", swept.Error!.Message);
        Assert.Equal(Kerf.Construction.ConstructionDiagnostics.SweepFailed, swept.Error.Code);
        Assert.True(swept.TryGetInvalid(out var made));
        Assert.NotEmpty(made.Shape.Faces());
        var given = Kerf.Construction.Sweeps.Sweep(disc, path, new Kerf.Construction.SweepOptions { CheckResult = false });
        Assert.True(given.IsSuccess, given.Error?.Message);
        Assert.Contains(given.Diagnostics, d => d.Severity == Severity.Warning && d.Message.Contains("its shape and its volume are wrong at that corner"));
        Assert.Contains(given.Diagnostics, d => d.Severity == Severity.Warning && d.Message.Contains("couldn't be cut where they meet"));
    }

    // Two legs that turn too little to be cut where they meet: the check that followed ran on, taking all the memory there is. Joined
    // into one edge they are swept through instead, and that is said
    [Theory(Timeout = 60000)]
    [InlineData(true)]
    [InlineData(false)]
    public async Task Legs_that_cannot_be_cut_at_their_corner_are_refused_soon(bool joined)
    {
        Edge[] arcs = Arcs(1);
        Edge spline = Joined(arcs);
        var swept = await Task.Run(() => joined ? Pipe(0.1, SweepCorners.Mitered, spline) : Pipe(0.1, SweepCorners.Mitered, Cut(spline)));
        if (joined)
        {
            Made(swept, 0.01 * Math.PI * arcs.Sum(e => e.Length), 3e-5);
            Assert.Contains(swept.Diagnostics, d => d.Message.Contains("swept through, so smoothed over"));
        }
        else
            Assert.Contains("couldn't be cut where they meet", swept.Error!.Message);

        static Edge[] Cut(Edge edge)
        {
            edge.TryGetCurve(out var curve, out _);
            var spline = (BSplineCurve3D)curve!;
            double at = spline.Knots.Skip(1).SkipLast(1).First(k => (spline.Evaluate(k) - P(0, 0)).Magnitude < 1e-6);
            return [Edge.FromCurve(spline.Segmented(spline.FirstParameter, at)).Value, Edge.FromCurve(spline.Segmented(at, spline.LastParameter)).Value];
        }
    }

    [Fact]
    public void A_loop_joined_into_one_edge_is_mitred_as_its_sides()
    {
        Point3D[] at = [P(10, 0), P(25, 0), P(25, 18), P(0, 18), P(0, 0), P(10, 0)];
        Edge loop = Joined([.. at.Zip(at.Skip(1), Straight)]);
        var section = new Rectangle(2, 1);
        Made(Sweep(Placement.FromFrame(Frame3D.At(at[0], new Vector3D(0, 1, 0), new Vector3D(1, 0, 0))) * section, ShapeFactory.FromEdges([loop]).Value,
                   new ModelSweepOptions { Corners = SweepCorners.Mitered }), 2 * 86);
    }

    // The report's: two legs laid on a cylinder of radius 10 by ProjectedCurve, one edge with their corner inside it
    [Fact]
    public void Two_legs_laid_on_a_cylinder_are_rounded_at_their_corner()
    {
        var wall = new Cylinder(10, 40).Faces().OrderByDescending(f => f.Area).Take(1);
        var laid = ProjectedCurve.Make(ShapeFactory.FromEdges([Straight(P(-6, -20, 0), P(0, -20, 2)), Straight(P(0, -20, 2), P(6, -20, 0))]).Value, wall,
                                       new ProjectionOptions { Direction = new Vector3D(0, 1, 0), Near = P(0, -10, 2) }).Value;
        var edge = Assert.Single(laid.Edges());
        Assert.Equal(ModelingDiagnostics.SweepCorner, Pipe(1, SweepCorners.Refuse, edge).Error!.Code);
        var swept = Pipe(1, SweepCorners.Round, edge);
        Assert.True(swept.IsSuccess, swept.Error?.Message);
        double turn = Assert.Single(swept.Value.Report.Corners).Angle.Radians;
        Assert.Equal(2 * Math.Atan(1 / 3.0), turn, 1e-4);
        // As between two lines, to the legs' own bend (a tenth of the radius) in the little lost at the corner
        double lost = (2 * Math.Tan(turn / 2) - turn) * 2 / 3;
        Assert.Equal(Math.PI * edge.Length - lost, swept.Value.Shape.Volume, lost / 2);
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
