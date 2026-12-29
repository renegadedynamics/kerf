using System.Globalization;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Modeling;
using Kerf.Topology;
using static Kerf.Modeling.Operations;
using static Kerf.Modeling.Tests.Topology.FilletLimitSweepTests;

namespace Kerf.Modeling.Tests.Topology;

/// <summary>
/// A radius swept across each limit, at sizes from 0.01 to 10,000 (decisions 1898 to 1900): below it, within tolerance, just
/// above and far above. Volume and area come from the section of each shape, worked out here from its corners and not from how
/// the fillet is made, so that a result that merely agrees with its builder doesn't pass.
/// </summary>
public class FilletLimitSweepTests
{
    public static TheoryData<double> Sizes => new() { 0.01, 0.1, 1, 10, 1000, 10000 };

    private static Edge At(Shape shape, double x, double y, double z) =>
        shape.Edges().OrderBy(e => Math.Sqrt(Math.Pow(e.Center().X - x, 2) + Math.Pow(e.Center().Y - y, 2) + Math.Pow(e.Center().Z - z, 2))).First();

    /// <summary>A case: its true limit, worked out by hand, and its closed forms.</summary>
    internal sealed record Case(string Name, Shape Solid, Edge[] Edges, double Limit, Func<double, (double Volume, double? Area)> Answer, Func<double, double>? Past = null);

    // ∫ sqrt(r² − w²) dw
    private static double F(double w, double r) => (w * Math.Sqrt(Math.Max(0, r * r - w * w)) + r * r * Math.Asin(Math.Clamp(w / r, -1, 1))) / 2;

    // The section a right-angled corner's round of r takes where the part reaches a along one face and b along the other, as if
    // they went on and cut where the part is (kernel decision 3183): over u to a, the round's depth r − sqrt(r² − (r − u)²), at
    // most b. Exact: ∫ depth du = r u + F(r − u)
    private static double Clipped(double r, double a, double b)
    {
        double end = Math.Min(r, a), full = b < r ? Math.Min(end, r - Math.Sqrt(r * r - (r - b) * (r - b))) : 0;
        return b * full + r * (end - full) + F(r - end, r) - F(r - full, r);
    }

    // A box with all its edges rounded: the Steiner formula, on the box left inside
    private static (double Volume, double? Area) RoundedBox(double a, double b, double c, double r)
    {
        double x = a - 2 * r, y = b - 2 * r, z = c - 2 * r;
        double surface = 2 * (x * y + y * z + z * x), mean = Math.PI * (x + y + z);
        return (x * y * z + surface * r + mean * r * r + 4 * Math.PI * r * r * r / 3, surface + 2 * mean * r + 4 * Math.PI * r * r);
    }

    // The change to a prism's section from rounding a corner where the inward directions make the angle: its area and perimeter
    private static (double Area, double Perimeter) Corner(double r, double angle, bool convex = true)
    {
        double spandrel = r * r / Math.Tan(angle / 2) - r * r * (Math.PI - angle) / 2;
        return (convex ? -spandrel : spandrel, r * (Math.PI - angle) - 2 * r / Math.Tan(angle / 2));
    }

    private static (double Volume, double? Area) PrismAnswer(double sectionArea, double perimeter, double height, params (double Area, double Perimeter)[] corners)
    {
        double a = sectionArea + corners.Sum(c => c.Area), p = perimeter + corners.Sum(c => c.Perimeter);
        return (a * height, 2 * a + p * height);
    }

    private static Part Prism(double s, double height, params (double X, double Y)[] points) =>
        Extrude(new Polygon(points.Select(q => new Point3D(q.X * s, q.Y * s, 0))), height * s).Value;

    internal static IEnumerable<Case> Cases(double s)
    {
        double Half = Math.PI / 2;

        // Boxes: one edge, each way, and moved and turned
        var cube = new Box(s, s, s);
        yield return new("cube, one edge", cube, [At(cube, s / 2, s / 2, 0)], s, r => PrismAnswer(s * s, 4 * s, s, Corner(r, Half)));
        var wide = new Box(s, 2 * s, 3 * s);
        yield return new("box along Z", wide, [At(wide, s / 2, s, 0)], s, r => PrismAnswer(2 * s * s, 6 * s, 3 * s, Corner(r, Half)),
                         r => (2 * s * s - Clipped(r, s, 2 * s)) * 3 * s);
        yield return new("box along X", wide, [At(wide, 0, s, 1.5 * s)], 2 * s, r => PrismAnswer(6 * s * s, 10 * s, s, Corner(r, Half)),
                         r => (6 * s * s - Clipped(r, 2 * s, 3 * s)) * s);
        Part moved = (Part)(Placement.Translation(3 * s, 4 * s, 5 * s) * Placement.Rotation(Angle.FromDegrees(10), Angle.FromDegrees(20), Angle.FromDegrees(30)) * (Shape)cube);
        yield return new("cube, moved and turned", moved, [moved.Edges().First()], s, r => PrismAnswer(s * s, 4 * s, s, Corner(r, Half)));

        // Several edges apart: sharing a face, not sharing one, and four to a cylinder
        yield return new("two meeting on a face", cube, [At(cube, s / 2, 0, s / 2), At(cube, -s / 2, 0, s / 2)], s / 2, r => PrismAnswer(s * s, 4 * s, s, Corner(r, Half), Corner(r, Half)));
        yield return new("two across a diagonal", cube, [At(cube, s / 2, s / 2, 0), At(cube, -s / 2, -s / 2, 0)], s, r => PrismAnswer(s * s, 4 * s, s, Corner(r, Half), Corner(r, Half)));
        var bar = new Box(s, s, 4 * s);
        yield return new("four to a cylinder", bar, [.. bar.Edges().Where(e => Math.Abs(e.Center().Z) < 1e-6 * s)], s / 2,
                         r => PrismAnswer(s * s, 4 * s, 4 * s, Corner(r, Half), Corner(r, Half), Corner(r, Half), Corner(r, Half)));

        // Faces at other angles: acute, obtuse, a hexagon's and a triangle's
        var hexagon = Extrude(new RegularPolygon(s, 6), 3 * s).Value;
        Edge[] hexagonal = [.. hexagon.Edges().Where(e => e.Length > 2.5 * s)];
        double hexArea = 3 * Math.Sqrt(3) / 2 * s * s;
        yield return new("hexagon, one edge", hexagon, [hexagonal[0]], s * Math.Tan(Math.PI / 3), r => PrismAnswer(hexArea, 6 * s, 3 * s, Corner(r, 2 * Math.PI / 3)));
        yield return new("hexagon to a cylinder", hexagon, hexagonal, s * Math.Sqrt(3) / 2,
                         r => PrismAnswer(hexArea, 6 * s, 3 * s, [.. Enumerable.Repeat(Corner(r, 2 * Math.PI / 3), 6)]));
        var triangle = Extrude(new RegularPolygon(s, 3), 3 * s).Value;
        Edge[] triangular = [.. triangle.Edges().Where(e => e.Length > 2.5 * s)];
        double triArea = 3 * Math.Sqrt(3) / 4 * s * s;
        yield return new("triangle, one edge", triangle, [triangular[0]], s, r => PrismAnswer(triArea, 3 * Math.Sqrt(3) * s, 3 * s, Corner(r, Math.PI / 3)));
        yield return new("triangle to a cylinder", triangle, triangular, s / 2,
                         r => PrismAnswer(triArea, 3 * Math.Sqrt(3) * s, 3 * s, [.. Enumerable.Repeat(Corner(r, Math.PI / 3), 3)]));
        Part trapezoid = Prism(s, 2, (0, 0), (4, 0), (3, 1), (1, 1));
        double trapezoidEdges = 4 + 2 + 2 * Math.Sqrt(2);
        yield return new("trapezoid, 45 degrees", trapezoid, [At(trapezoid, 0, 0, s)], Math.Sqrt(2) * s * Math.Tan(Math.PI / 8),
                         r => PrismAnswer(3 * s * s, trapezoidEdges * s, 2 * s, Corner(r, Math.PI / 4)));

        // A concave edge: it adds. An L, with a wall one high and a ledge two wide
        Part l = Prism(s, 2, (0, 0), (3, 0), (3, 1), (1, 1), (1, 2), (0, 2));
        yield return new("concave", l, [At(l, s, s, s)], s, r => PrismAnswer(4 * s * s, 10 * s, 2 * s, Corner(r, Half, convex: false)));

        // Slanted end. The section in XY runs along Y, from y = 0 to a slant, so the edge at x = 0, z = 0 ends on the slant, and the
        // strip taken is longer the further it is from the edge across the end face: length L + k x. By integrals over the spandrel
        double k = Math.Tan(Math.PI / 6), along = (4 - k) * s;
        Part slanted = Prism(s, 1, (0, 0), (1, 0), (1, 4), (0, 4 - k));
        yield return new("slanted end", slanted, [At(slanted, 0, along / 2, 0)], s, r =>
        {
            double spandrel = r * r * (1 - Math.PI / 4);
            double firstMoment = r * r * r * (10 - 3 * Math.PI) / 12;
            double volume = (4 - k / 2) * s * s * s - (spandrel * along + k * firstMoment);
            double area = 2 * (4 - k / 2) * s * s + (1 + 4 + along / s + Math.Sqrt(1 + k * k)) * s * s;
            double arc = Half * r * along + k * r * r * (Half - 1);
            return (volume, area - (r * along + k * r * r / 2) - r * along + arc - spandrel - spandrel * Math.Sqrt(1 + k * k));
        });

        // A chain round a top: no cylinders' corners, as the upright edges stay sharp, so two cylinders meet at each. By layers
        var top = new Box(2 * s, 3 * s, s);
        yield return new("chain round a top", top, [.. top.Edges().Where(e => Math.Abs(e.Center().Z - s / 2) < 1e-6 * s)], s,
                         r => (6 * s * s * s - 2 * (2 * s + 3 * s) * r * r * (1 - Math.PI / 4) + 4 * r * r * r * (5.0 / 3 - Half), null));

        // All of a cube's edges: a rounded cube, with a sphere's corners, and at the limit a sphere
        yield return new("all of a cube", cube, [.. cube.Edges()], s / 2, r =>
        {
            double f = s - 2 * r;
            return (f * f * f + 6 * r * f * f + 3 * Math.PI * r * r * f + 4 * Math.PI * r * r * r / 3, 6 * f * f + 6 * Math.PI * r * f + 4 * Math.PI * r * r);
        });

        // All of a bar's and of a plate's: what's left inside is a line or a square, and the Steiner formula gives the rest
        var lengths = new Box(s, s, 4 * s);
        yield return new("all of a bar, to a capsule", lengths, [.. lengths.Edges()], s / 2, r => RoundedBox(s, s, 4 * s, r));
        var plateAll = new Box(5 * s, 5 * s, s);
        yield return new("all of a plate", plateAll, [.. plateAll.Edges()], s / 2, r => RoundedBox(5 * s, 5 * s, s, r));

        // All of a triangular bar's: corners that aren't square. What's inside is a triangle and a height
        var bar3 = Extrude(new RegularPolygon(s, 3), 6 * s).Value;
        double side3 = Math.Sqrt(3) * s;
        yield return new("all of a triangular bar", bar3, [.. bar3.Edges()], s / 2, r =>
        {
            double t = side3 - 2 * Math.Sqrt(3) * r, h = 6 * s - 2 * r, area3 = Math.Sqrt(3) / 4 * t * t;
            double mean = 3 * (Math.PI / 3) * h + 6 * (Math.PI / 4) * t;
            double surface = 2 * area3 + 3 * t * h;
            return (area3 * h + surface * r + mean * r * r + 4 * Math.PI * r * r * r / 3, surface + 2 * mean * r + 4 * Math.PI * r * r);
        });

        // Three edges at one corner of a cube: an eighth of a sphere at the limit
        var three = new Box(s, s, s);
        yield return new("three at a corner", three, [.. three.Edges().Where(e => e.Center().X + e.Center().Y + e.Center().Z > 0.49 * s)], s, r =>
        {
            // In the box r each way at the corner, all outside the eighth of a sphere; along each edge past that box, its strip
            double removed = 3 * r * r * (1 - Math.PI / 4) * (s - r) + r * r * r * (1 - Math.PI / 6);
            return (s * s * s - removed, null);
        });
    }

    internal static void Right(Part part, (double Volume, double? Area) answer, string what, double relative = 1e-6)
    {
        Assert.True(part.IsValid, what + ": not valid");
        Assert.True(Math.Abs(part.Volume - answer.Volume) <= relative * answer.Volume, $"{what}: volume {part.Volume}, by the geometry {answer.Volume}");
        if (answer.Area is { } area)
        {
            Assert.True(Math.Abs(part.Area - area) <= relative * area, $"{what}: area {part.Area}, by the geometry {area}");
        }
    }

    // Fillet on the shape, as a caller makes it
    internal static Result<Part> Round(Case c, double radius) => Fillet(c.Solid, c.Edges, radius);

    [Theory]
    [MemberData(nameof(Sizes))]
    public void Below_a_limit_the_answer_is_the_geometrys(double s)
    {
        foreach (Case c in Cases(s))
        {
            foreach (double radius in new[] { 0.5 * c.Limit, 0.9 * c.Limit, 0.99 * c.Limit, 0.999 * c.Limit, c.Limit - 1e-5, c.Limit - 1e-6 })
            {
                string what = $"{c.Name} at size {s}, radius {radius:R}";
                var made = Round(c, radius);
                Assert.True(made.IsSuccess, what + ": " + made.Error?.Message);
                // ChFi3d works to absolute tolerances (1e-4 on its spine), a hundredth of the smallest shape: its corners are less close there
                Right(made.Value, c.Answer(radius), what, s < 0.5 ? 1e-5 : 1e-6);
            }
        }
    }

    [Theory]
    [MemberData(nameof(Sizes))]
    public void Within_tolerance_of_a_limit_is_the_limit(double s)
    {
        foreach (Case c in Cases(s))
        {
            var atLimit = Round(c, c.Limit);
            // The tolerance is 1e-7 on where the contact line lies; these are within it with the sharpest corners here, two to a face
            foreach (double offset in new[] { -2.5e-8, -1e-8, -1e-10, 1e-10, 1e-8, 2.5e-8 })
            {
                string what = $"{c.Name} at size {s}, limit {offset:+0e0;-0e0}";
                var made = Round(c, c.Limit + offset);
                Assert.True(atLimit.IsSuccess == made.IsSuccess, $"{what}: at the limit {atLimit.IsSuccess} {atLimit.Error?.Message}; here {made.IsSuccess} {made.Error?.Message}");
                if (atLimit.IsSuccess)
                {
                    // The same in every figure: it's the same radius
                    Assert.True(atLimit.Value.Volume == made.Value.Volume, $"{what}: {atLimit.Value.Volume:R}, {made.Value.Volume:R}");
                    Assert.True(atLimit.Value.Area == made.Value.Area, $"{what}: {atLimit.Value.Area:R}, {made.Value.Area:R}");
                    Assert.Equal(atLimit.Value.Faces().Count, made.Value.Faces().Count);
                }
                else
                {
                    Assert.Equal(atLimit.Error!.Message, made.Error!.Message);
                }
            }
            string name = $"{c.Name} at size {s}, at the limit";
            Assert.True(atLimit.IsSuccess, name + ": " + atLimit.Error?.Message);
            Right(atLimit.Value, c.Answer(c.Limit), name, s < 0.5 ? 1e-5 : 1e-6);
        }
    }

    [Theory]
    [MemberData(nameof(Sizes))]
    public void Above_a_limit_it_is_refused_and_says_what_fits(double s)
    {
        foreach (Case c in Cases(s))
        {
            foreach (double radius in new[] { c.Limit + 2e-7, c.Limit + 1e-6, c.Limit + 1e-3, c.Limit * 1.001, c.Limit * 1.1, c.Limit * 1.5, c.Limit * 2, c.Limit * 10 })
            {
                string what = $"{c.Name} at size {s}, radius {radius:R}";
                var failed = Round(c, radius);
                if (failed.IsSuccess)
                {
                    PastTheEnd(failed, c.Limit, what, c.Past?.Invoke(radius));
                    continue;
                }
                Assert.Equal(ModelingDiagnostics.FilletFailed, failed.Error!.Code);
                string message = failed.Error.Message;
                const string Most = "the most that fits is ";
                Assert.Contains(Most, message, StringComparison.Ordinal);

                // Refused from the geometry: nothing of ChFi3d's in what it says
                Assert.DoesNotContain(failed.Diagnostics, d => d.Code != FilletDiagnostics.TooLarge && d.Code != ModelingDiagnostics.FilletFailed && d.Code != ModelingDiagnostics.ToleranceApplied && d.Code != ModelingDiagnostics.ToleranceLarge);

                // And what it says fits is the limit, to tolerance: asked for, it does what the limit does
                int start = message.IndexOf(Most, StringComparison.Ordinal) + Most.Length;
                string said = message[start..message.IndexOf(", where", start, StringComparison.Ordinal)];
                double most = double.Parse(said, CultureInfo.CurrentCulture);
                Assert.True(Math.Abs(most - c.Limit) <= 1e-7, $"{what}: says {said}");
            }
        }
    }

    [Theory]
    [MemberData(nameof(Sizes))]
    public void The_limit_claimed_is_the_one_worked_out_by_hand(double s)
    {
        foreach (Case c in Cases(s))
        {
            double? claimed = c.Solid.FilletRadiusBound(c.Edges).Value?.Value;
            Assert.NotNull(claimed);
            Assert.True(Math.Abs(claimed.Value - c.Limit) <= 1e-8, $"{c.Name} at size {s}: {claimed}, by hand {c.Limit}");
        }
    }

    [Theory]
    [InlineData(0.01)]
    [InlineData(1)]
    [InlineData(10)]
    [InlineData(10000)]
    public void A_fine_sweep_either_side_is_right_and_past_the_limit_refused_or_warned(double s)
    {
        // Worst case first: from well below to well above, in steps that bunch up at the limit. Past the limit's far side it is refused,
        // or the round past both faces with its warning (kernel decision 88714), never without. Each result is right on the way
        var cube = new Box(s, s, s);
        Edge edge = At(cube, s / 2, s / 2, 0);
        const double Loss = 1 - Math.PI / 4;
        bool seenRefused = false;
        foreach (int sign in new[] { -1, 1 })
        {
            for (int e = sign < 0 ? -3 : -12; sign < 0 ? e >= -12 : e <= -3; e += sign < 0 ? -1 : 1)
            {
                foreach (double m in new[] { 1, 2, 3, 5, 7 })
                {
                    double radius = s + sign * m * Math.Pow(10, e) * Math.Min(1, s);
                    var made = Fillet(cube, [edge], radius);
                    double past = radius - s;
                    if (past > 1.1e-7)
                    {
                        if (made.IsFailure)
                        {
                            seenRefused = true;
                            continue;
                        }
                        Assert.True(made.Diagnostics.Any(static d => d.Code == FilletDiagnostics.PastFaceEnd), $"radius {radius:R}, past by {past}");

                        // What is left: the square within the round's circle, less than the quarter disc by what lies past the square's sides
                        double height = Math.Sqrt(radius * radius - past * past), reach = Math.Asin(past / radius);
                        double left = radius * radius * (Math.PI / 4 - reach) - past * height + past * past;
                        Assert.Equal(left * s, made.Value.Volume, 1e-6 * s * s * s);
                    }
                    else if (Math.Abs(past) < 0.9e-7)
                    {
                        // Clear of the rounding of the band's edges: the limit
                        Assert.True(made.IsSuccess, $"radius {radius:R}");
                        Assert.Equal(5, made.Value.Faces().Count);
                        Assert.Equal(Math.PI / 4 * s * s * s, made.Value.Volume, 1e-6 * s * s * s);
                    }
                    else if (past < -1.1e-7)
                    {
                        Assert.True(made.IsSuccess, $"radius {radius:R}");
                        Assert.Equal(7, made.Value.Faces().Count);
                        double expected = s * s * s - Loss * radius * radius * s;
                        Assert.True(Math.Abs(made.Value.Volume - expected) <= 1e-6 * expected, $"radius {radius:R}: {made.Value.Volume}, {expected}");
                    }
                }
            }
        }
        Assert.True(seenRefused);
    }

    [Theory]
    [InlineData(0.1, true)] // Near-tangent: ChFi3d rolls on past it, and is right
    [InlineData(1, true)]
    [InlineData(5, true)]
    [InlineData(5.7, true)]
    [InlineData(5.74, false)] // Just past 0.1 radians, what it calls tangent
    [InlineData(10, false)]
    [InlineData(45, false)]
    public void A_far_edge_the_algorithm_calls_tangent_is_no_limit(double degrees, bool carriesOn)
    {
        // A prism whose top goes from (0,0) to (5,0), and then falls away by this angle
        double tilt = degrees * Math.PI / 180, fall = 20 * Math.Tan(tilt), bottom = -Math.Max(10, fall + 10);
        Part shape = Prism(1, 30, (0, 0), (0, bottom), (25, bottom), (25, -fall), (5, 0));
        Edge edge = At(shape, 0, 0, 15);
        double radius = 7.5;
        var made = Fillet(shape, [edge], radius);
        double? limit = ((Shape)shape).FilletRadiusBound([edge]).Value?.Value;
        if (!carriesOn)
        {
            // Past the top's end, where the next face turns away by more than ChFi3d calls tangent: built as if the top went on,
            // cut where the part is, saying what fits (kernel decision 3183). What's taken is the part of the section in the square
            // [0, r] x [-r, 0] outside the round about (r, -r), summed here at the midpoints of a fine grid
            Assert.Equal(5, limit!.Value, 1e-9);
            PastTheEnd(made, 5, $"{degrees} degrees");
            double slope = Math.Tan(tilt), cut = 0;
            const int N = 3000;
            double h = radius / N;
            for (int i = 0; i < N; i++)
            {
                double x = (i + 0.5) * h, top = x <= 5 ? 0 : -(x - 5) * slope;
                for (int j = 0; j < N; j++)
                {
                    double y = -(j + 0.5) * h;
                    if (y <= top && (x - radius) * (x - radius) + (y + radius) * (y + radius) > radius * radius)
                    {
                        cut += h * h;
                    }
                }
            }
            double whole = 25 * -bottom - (20 * fall / 2);
            Assert.Equal((whole - cut) * 30, made.Value.Volume, 1e-3 * 30);
            return;
        }

        // The other face beside the edge still limits it, at its 10 or more
        Assert.True(limit is null or >= 10);

        // A ball touching the side x = 0 and the next face, worked out from the section
        double nx = -Math.Sin(tilt), ny = -Math.Cos(tilt); // the next face's normal, inwards
        double yc = (radius - (radius - 5) * nx) / ny;
        double fx = radius - radius * nx, fy = yc - radius * ny;
        double swept = Math.Atan2(radius * Math.Abs(fy - yc), -radius * (fx - radius));
        double quad = Math.Abs(0 * 0 - 0 * yc + (0 * 0 - 5 * 0) + (5 * fy - fx * 0) + (fx * yc - radius * fy) + (radius * yc - 0 * yc)) / 2;
        double removed = quad - radius * radius * swept / 2;
        double section = 25 * -bottom - (20 * fall / 2);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(made.Value.IsValid);
        Assert.Equal((section - removed) * 30, made.Value.Volume, 1e-6 * section * 30);
    }

    [Theory]
    [MemberData(nameof(Sizes))]
    public void An_Ls_top_all_round_has_five_mitres_and_a_pivot(double s)
    {
        // A plan with a re-entrant corner has no width the limit can read, so this asks only that the most it can take is right. By layers:
        // at a depth, the plan inset by a width, with a mitre's corner at each convex one, and an arc round the re-entrant one
        Part ell = Prism(s, 3, (0, 0), (2, 0), (2, 0.5), (0.5, 0.5), (0.5, 2), (0, 2));
        Edge[] edges = [.. ell.Edges().Where(e => Math.Abs(e.Center().Z - 3 * s) < 1e-6 * s)];
        double r = s / 4;
        double planArea = 1.75 * s * s, perimeter = 8 * s, removed = 0;
        const int Steps = 2000;
        for (int i = 0; i < Steps; i++)
        {
            double angle = (i + 0.5) / Steps * Math.PI / 2;
            double w = r * (1 - Math.Sin(angle));
            removed += (perimeter * w - 5 * w * w + Math.PI / 4 * w * w) * r * Math.Sin(angle) * (Math.PI / 2) / Steps;
        }
        var made = Fillet(ell, edges, r);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Right(made.Value, (planArea * 3 * s - removed, null), $"at size {s}", s < 0.5 ? 1e-5 : 1e-6);
        Assert.Contains(made.Value.Faces(), f => f.GeometryKind == GeometryKind.Torus);
    }

    [Theory]
    [InlineData(0.5)]
    [InlineData(1)]
    [InlineData(3)]
    [InlineData(5)]
    public void What_the_algorithm_makes_invalid_just_below_a_near_tangent_edge_is_built_instead(double degrees)
    {
        // ChFi3d's band of invalid results (occt-issues.md), up to 1e-7 below the width of 5 here: now right all the way across it
        double tilt = degrees * Math.PI / 180, fall = 20 * Math.Tan(tilt), bottom = -Math.Max(10, fall + 10);
        Part shape = Prism(1, 30, (0, 0), (0, bottom), (25, bottom), (25, -fall), (5, 0));
        Edge edge = At(shape, 0, 0, 15);
        double section = 25 * -bottom - (20 * fall / 2);
        foreach (double off in new[] { 1e-5, 1e-6, 3e-7, 1e-7, 3e-8, 1e-8, 3e-9, 1e-9 })
        {
            double r = 5 - off;
            var made = Fillet(shape, [edge], r);
            Assert.True(made.IsSuccess, $"{off}: {made.Error?.Message}");
            Assert.True(made.Value.IsValid);
            Assert.Equal((section - r * r * (1 - Math.PI / 4)) * 30, made.Value.Volume, 1e-6 * section * 30);
        }
    }

    [Fact]
    public void MaxFillet_gives_what_the_full_window_gave_without_the_tries_that_cannot_fit()
    {
        // The search as it was, counting its tries, and with the limit's window: the same answers to the last bit, or the same throw
        (Part Shape, IEnumerable<Edge> Edges)[] cases =
        [
            (new Box(10, 10, 10), new Box(10, 10, 10).Edges()),
            (new Box(10, 8, 2), new Box(10, 8, 2).Edges()),
            (new Box(1, 1, 1), new Box(1, 1, 1).Edges()),
            (new Box(10, 10, 10), new Box(10, 10, 10).Edges().Where(e => Math.Abs(e.Center().Z - 5) < 1e-6)),
        ];
        foreach ((Part shape, IEnumerable<Edge> edges) in cases)
        {
            Edge[] list = [.. shape.Edges().Where(e => edges.Any(o => Math.Abs(o.Center().X - e.Center().X) + Math.Abs(o.Center().Y - e.Center().Y) + Math.Abs(o.Center().Z - e.Center().Z) < 1e-6))];
            double limit = ((Shape)shape).FilletRadiusBound(list).Value!.Value.Value;
            int before = 0, after = 0;
            double Search(double min, double max, int iteration, bool skip, ref int tries)
            {
                double mid = (min + max) / 2;
                if (iteration == 10)
                {
                    return min;
                }
                bool works = false;
                if (!skip || mid < limit)
                {
                    tries++;
                    works = ((Shape)shape).Fillet(list, mid).IsSuccess;
                }
                if (!works)
                {
                    return Search(min, mid, iteration + 1, skip, ref tries);
                }
                return mid - min <= 0.1 ? mid : Search(mid, max, iteration + 1, skip, ref tries);
            }
            double diagonal = shape.Bounds().Value.Diagonal;
            double all = Search(0, 2 * diagonal, 0, false, ref before);
            double fewer = Search(0, 2 * diagonal, 0, true, ref after);
            Assert.Equal(all, fewer);

            // And it's the limit that's the answer, as each of these is now built there (decision 1909)
            Assert.Equal(limit, shape.FindMaximumFilletRadius(list).Value);
            Assert.True(after < before, $"{after} tries, from {before}");
        }
    }

    // Past a face's end where the next face turns away it's built as if the face went on, with a warning that says what fits
    // (kernel decision 3183); its exact answers are in the kernel's FilletThroughRound2Tests
    internal static void PastTheEnd(Result<Part> made, double limit, string what, double? volume = null)
    {
        if (volume is { } v)
        {
            Assert.True(Math.Abs(made.Value.Volume - v) <= 1e-6 * v, $"{what}: volume {made.Value.Volume}, by the section {v}");
        }
        Assert.True(made.Value.IsValid, what);
        Diagnostic warning = Assert.Single(made.Diagnostics, d => d.Code == FilletDiagnostics.PastFaceEnd);
        Assert.True(warning.TryGetValue(DiagnosticValue.Limit, out double most), what);
        Assert.True(Math.Abs(most - limit) <= 1e-7 * Math.Max(1, limit), $"{what}: says {most}");
    }
}

/// <summary>The finest sweep, of every case, apart from <see cref="FilletLimitSweepTests"/> so that the two run side by side (decision 71002).</summary>
public class FilletLimitFineSweepTests
{
    [Theory]
    [InlineData(0.01)]
    [InlineData(1)]
    [InlineData(10)]
    [InlineData(10000)]
    public void Every_case_changes_outcome_once_on_a_fine_sweep(double s)
    {
        // Worst case first, as for the cube above, on all of them: built, with the right answer, then refused, and never back
        foreach (Case c in Cases(s))
        {
            double atLimit = Round(c, c.Limit).Value.Volume;
            bool refused = false;
            foreach (int sign in new[] { -1, 1 })
            {
                for (int e = sign < 0 ? -3 : -12; sign < 0 ? e >= -12 : e <= -3; e += sign < 0 ? -1 : 1)
                {
                    foreach (double m in new[] { 1, 2, 5 })
                    {
                        double radius = c.Limit + sign * m * Math.Pow(10, e) * Math.Min(1, s);
                        string what = $"{c.Name} at size {s}, radius {radius:R}, {radius - c.Limit:G3} from the limit";
                        var made = Round(c, radius);
                        if (made.IsSuccess)
                        {
                            if (made.Diagnostics.Any(d => d.Code == FilletDiagnostics.PastFaceEnd))
                            {
                                Assert.True(radius > c.Limit, what);
                                PastTheEnd(made, c.Limit, what, c.Past?.Invoke(radius));
                                continue;
                            }
                            Assert.False(refused, what + ": built after a refusal");
                            bool isLimit = Math.Abs(radius - c.Limit) <= 2e-6 && made.Value.Volume == atLimit;
                            Right(made.Value, c.Answer(isLimit ? c.Limit : radius), what, s < 0.5 ? 1e-5 : 1e-6);
                        }
                        else
                        {
                            refused = true;
                            Assert.True(radius > c.Limit, what + ": " + made.Error!.Message);
                        }
                    }
                }
            }
        }
    }
}
