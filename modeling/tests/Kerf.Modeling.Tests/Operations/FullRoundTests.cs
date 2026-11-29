using Xunit.Abstractions;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Operations;

using Kerf.Modeling;
using Kerf.Modeling.Tests.Examples.Build123d;

/// <summary>
/// FullRound's circle against closed-form references (decision 11701): it touches the edge and both neighbours exactly,
/// from inside the face, or the round is refused. Each reference is worked out here from the face's corners alone.
/// </summary>
public class FullRoundTests(ITestOutputHelper output)
{
    private static Point3D P(double x, double y) => new(x, y, 0);

    private static Edge RoundOf(Sketch rounded) => rounded.Edges().Where(GeomType.Circle).Single();

    // The round among arcs: the one not centred where the face's own arcs are
    private static Edge NewArc(Sketch rounded, params Point3D[] oldCentres) =>
        rounded.Edges().Where(GeomType.Circle).Where(e => oldCentres.All(c => e.ArcCenter!.Value.DistanceTo(c) > 1e-6)).Single();

    private static void AssertCircle(Sketch rounded, double x, double y, double r, double size, params Point3D[] oldCentres)
    {
        var round = NewArc(rounded, oldCentres);
        Assert.Equal(r, round.Radius!.Value, 1e-12 * size);
        Assert.Equal(x, round.ArcCenter!.Value.X, 1e-12 * size);
        Assert.Equal(y, round.ArcCenter!.Value.Y, 1e-12 * size);
        Assert.True(rounded.SingleFace().IsValid);
    }

    // Where two lines cross
    private static (double X, double Y) Cross((double X, double Y) p1, (double X, double Y) p2, (double X, double Y) q1, (double X, double Y) q2)
    {
        double d1x = p2.X - p1.X, d1y = p2.Y - p1.Y, d2x = q2.X - q1.X, d2y = q2.Y - q1.Y;
        double t = ((q1.X - p1.X) * d2y - (q1.Y - p1.Y) * d2x) / (d1x * d2y - d1y * d2x);
        return (p1.X + t * d1x, p1.Y + t * d1y);
    }

    private static double Dist((double X, double Y) a, (double X, double Y) b) => Math.Sqrt((a.X - b.X) * (a.X - b.X) + (a.Y - b.Y) * (a.Y - b.Y));

    /// <summary>
    /// The reference for a trapezoid's end rounded: the incircle or the excircle opposite the apex of the triangle the end
    /// and the sides' lines make, from the classical formulas, and whether its tangent points lie on the sides.
    /// </summary>
    private static (double X, double Y, double R, double Margin, bool OnSides) Reference((double X, double Y) q1, (double X, double Y) q2,
                                                                          (double X, double Y) far1, (double X, double Y) far2)
    {
        // q1, q2: the end's corners; far1, far2: the other ends of the sides from q1 and q2
        var apex = Cross(q1, far1, q2, far2);
        double a = Dist(q1, q2), b = Dist(apex, q2), c = Dist(apex, q1), s = (a + b + c) / 2;
        double area = Math.Sqrt(s * (s - a) * (s - b) * (s - c));
        // The apex inside the face (the sides meet beyond their far ends' side) gives the incircle; outside, the excircle
        bool apexInside = (apex.X - q1.X) * (far1.X - q1.X) + (apex.Y - q1.Y) * (far1.Y - q1.Y) > 0;
        double x, y, r, tangentFromApex;
        if (apexInside)
        {
            (x, y) = ((a * apex.X + b * q1.X + c * q2.X) / (a + b + c), (a * apex.Y + b * q1.Y + c * q2.Y) / (a + b + c));
            r = area / s;
            tangentFromApex = s - a;
        }
        else
        {
            (x, y) = ((-a * apex.X + b * q1.X + c * q2.X) / (-a + b + c), (-a * apex.Y + b * q1.Y + c * q2.Y) / (-a + b + c));
            r = area / (s - a);
            tangentFromApex = s;
        }
        // The tangent points are tangentFromApex from the apex along each side's line; each must lie between its ends
        double margin(double fromApexToQ, double fromApexToFar) =>
            Math.Min(tangentFromApex - Math.Min(fromApexToQ, fromApexToFar), Math.Max(fromApexToQ, fromApexToFar) - tangentFromApex);
        double least = Math.Min(margin(Dist(apex, q1), Dist(apex, far1)), margin(Dist(apex, q2), Dist(apex, far2)));
        return (x, y, r, least, least > 0);
    }

    private static IEnumerable<(double Width, double Height, double Left, double Right)> Trapezoids()
    {
        double[] aspects = [0.25, 0.5, 0.75, 1, 1.6, 2, 3, 5, 7, 10, 20, 50];
        double[] angles = [80, 82, 84, 85, 86, 88, 89, 89.5, 89.9];
        foreach (double width in new[] { 0.5, 2.5 })
            foreach (double aspect in aspects)
                foreach (double angle in angles)
                    if (width - 2 * aspect * width / Math.Tan(angle * Math.PI / 180) > 1e-3 * width)
                        yield return (width, aspect * width, angle, angle);
    }

    // The sweep the reviewer ran, and wider: symmetric trapezoids from a quarter of their width high to 50 times it, the
    // top rounded, against the closed form Independent.FullRound. Voronoi's circle was up to 2.8e-5 out (of the radius)
    // to 5 times the width, 5.7e-4 at 10 times (88 degrees), and 109% at 50 times (89.5 degrees)
    [Fact]
    public void A_trapezoids_top_round_is_the_circle_touching_its_sides()
    {
        int checkedCount = 0;
        double worst = 0;
        foreach (var (width, height, angle, _) in Trapezoids())
        {
            var exact = Independent.FullRound(width, 0, height, angle);
            Sketch trapezoid = new Trapezoid(width, height, angle, align: new Alignment(Align.Center, Align.Min));
            if (Math.Abs(exact.Tangent) < 1e-9 * height)
                continue;   // touching at the bottom corners: on the edge of taking a round
            if (exact.Tangent <= 0)
            {
                // The circle touches the sides' lines below the bottom: no round
                Assert.Equal(ModelingDiagnostics.NoSolution, FullRound(trapezoid.Edges().OrderBy(Axis.Y)[^1], trapezoid).Error!.Code);
                continue;
            }
            var rounded = FullRound(trapezoid.Edges().OrderBy(Axis.Y)[^1], trapezoid).Value;
            var round = RoundOf(rounded);
            double size = Math.Max(width, height);
            worst = Math.Max(worst, Math.Max(Math.Abs(round.Radius!.Value - exact.Radius), Math.Abs(round.ArcCenter!.Value.Y - exact.Centre)) / size);
            AssertCircle(rounded, 0, exact.Centre, exact.Radius, size);
            checkedCount++;
        }
        output.WriteLine($"{checkedCount} trapezoids, the worst error {worst:G3} of the size");
        Assert.True(checkedCount >= 85, $"only {checkedCount} trapezoids took a round");
    }

    // Asymmetric trapezoids, both ends: the top's round is an excircle of the triangle its line and the sides' make, the
    // bottom's an incircle, and where its tangent points would fall off the sides the round is refused
    [Fact]
    public void Either_end_of_a_trapezoid_rounds_to_its_in_or_excircle_or_is_refused()
    {
        int rounded = 0, refused = 0;
        double worst = 0;
        foreach (double left in new[] { 60.0, 75, 84, 89, 95, 110 })
            foreach (double right in new[] { 70.0, 80, 86, 100 })
                foreach (double height in new[] { 0.3, 1, 2.5, 6 })
                {
                    const double width = 2;
                    if (Math.Abs(left + right - 180) < 1e-9)
                        continue;   // parallel sides, a parallelogram: Parallel_neighbours_take_a_semicircle
                    var made = MakeTrapezoid(width, height, left, right, align: new Alignment(Align.Center, Align.Min));
                    if (made.IsFailure)
                        continue;
                    Sketch trapezoid = made.Value;
                    var bottom = trapezoid.Edges().OrderBy(Axis.Y)[0];
                    var top = trapezoid.Edges().OrderBy(Axis.Y)[^1];
                    foreach (var (end, other) in new[] { (top, bottom), (bottom, top) })
                    {
                        var (q1, q2) = (end.PositionAt(0), end.PositionAt(1));
                        var (o1, o2) = (other.PositionAt(0), other.PositionAt(1));
                        // far1 is the corner of the other end on q1's side
                        bool straight = o1.DistanceTo(q1) + o2.DistanceTo(q2) < o1.DistanceTo(q2) + o2.DistanceTo(q1);
                        var (f1, f2) = straight ? (o1, o2) : (o2, o1);
                        var reference = Reference((q1.X, q1.Y), (q2.X, q2.Y), (f1.X, f1.Y), (f2.X, f2.Y));
                        var result = FullRound(end, trapezoid);
                        if (Math.Abs(reference.Margin) < 1e-9)
                            continue;   // touching at a far corner: on the edge of taking a round
                        if (!reference.OnSides)
                        {
                            Assert.True(result.IsFailure, $"left {left}, right {right}, height {height}: a round the sides can't take was made");
                            Assert.Equal(ModelingDiagnostics.NoSolution, result.Error!.Code);
                            refused++;
                            continue;
                        }
                        double size = Math.Max(width, height);
                        var round = RoundOf(result.Value);
                        worst = Math.Max(worst, Math.Abs(round.Radius!.Value - reference.R) / size);
                        AssertCircle(result.Value, reference.X, reference.Y, reference.R, size);
                        rounded++;
                    }
                }
        output.WriteLine($"{rounded} rounded, {refused} refused, the worst error {worst:G3} of the size");
        Assert.True(rounded >= 40 && refused >= 10, $"{rounded} rounded, {refused} refused");
    }

    // The reviewer's fin: 2.5 wide, 125 high, sides at 89.5 degrees. Voronoi's circle had r = 0.3352, its centre 0.17 off
    [Fact]
    public void The_125_high_fin_is_rounded_by_the_touching_circle()
    {
        Sketch fin = new Trapezoid(2.5, 125, 89.5, align: new Alignment(Align.Center, Align.Min));
        var rounded = FullRound(fin.Edges().OrderBy(ShapeKey.Length)[0], fin).Value;
        var exact = Independent.FullRound(2.5, 0, 125, 89.5);
        Assert.Equal(0.1605, exact.Radius, 1e-4);
        AssertCircle(rounded, 0, exact.Centre, exact.Radius, 125);
        AssertMeetsSmoothly(rounded);
    }

    // The arc's ends meet the cut-back sides with one tangent: the round touches, not crosses
    private static void AssertMeetsSmoothly(Sketch rounded, params Point3D[] oldCentres)
    {
        var round = NewArc(rounded, oldCentres);
        int smooth = rounded.Edges().Count(e => !e.IsSame(round) && round.MeetsSmoothly(e));
        Assert.Equal(2, smooth);
    }

    // Parallel neighbours: the round is a semicircle of half the width, whichever way the face runs
    [Fact]
    public void Parallel_neighbours_take_a_semicircle()
    {
        Sketch rect = new Rectangle(34, 10);
        var end = rect.Edges().GroupBy(Axis.X).First()[0];
        var convex = FullRound(end, rect).Value;
        AssertCircle(convex, -12, 0, 5, 34);
        AssertMeetsSmoothly(convex);
        Assert.Equal(29 * 10 + Math.PI * 25 / 2, convex.Area, 1e-9);
        var concave = FullRound(end, rect, invert: true).Value;
        AssertCircle(concave, -12, 0, 5, 34);
        Assert.Equal(29 * 10 - Math.PI * 25 / 2, concave.Area, 1e-9);

        var flipped = (Face)(-Face.MakeRect(34, 10));
        var rounded = FullRound(flipped.Edges().GroupBy(Axis.X).First()[0], flipped).Value;
        AssertCircle(rounded, -12, 0, 5, 34);
        Assert.Equal(flipped.NormalAt(), rounded.SingleFace().NormalAt());
    }

    // The area of a trapezoid with its top rounded, worked out from the circle: the polygon below the tangent points and
    // the circle's segment above them
    [Fact]
    public void A_rounded_trapezoids_area_is_exact()
    {
        const double width = 0.5, height = 1, angle = 82;
        Sketch trapezoid = new Trapezoid(width, height, angle, align: new Alignment(Align.Center, Align.Min));
        var exact = Independent.FullRound(width, 0, height, angle);
        double cot = 1 / Math.Tan(angle * Math.PI / 180), halfAtTangent = width / 2 - exact.Tangent * cot;
        double polygon = (width / 2 + halfAtTangent) * exact.Tangent;
        // The segment above the chord at the tangent height, through the top: the tangent points are above the centre, so
        // it is the smaller one, spanning psi at the centre
        double psi = 2 * Math.Atan2(halfAtTangent, exact.Tangent - exact.Centre);
        double segment = exact.Radius * exact.Radius / 2 * (psi - Math.Sin(psi));
        var positive = FullRound(trapezoid.Edges().OrderBy(ShapeKey.Length)[0], trapezoid).Value;
        Assert.Equal(polygon + segment, positive.Area, 1e-12);
        var negative = FullRound(trapezoid.Edges().OrderBy(ShapeKey.Length)[0], trapezoid, invert: true).Value;
        // Hollowed: the polygon less the circle's part below the chord, the rest of the disc
        Assert.Equal(polygon - (Math.PI * exact.Radius * exact.Radius - segment), negative.Area, 1e-12);
        output.WriteLine($"areas {positive.Area:R} and {negative.Area:R}");
    }

    // An equilateral triangle's side rounded: the incircle, the sides cut back to their middles
    [Fact]
    public void A_triangles_side_rounds_to_its_incircle()
    {
        Sketch tri = new Triangle(sideA: 10, sideB: 10, sideC: 10);
        var corners = tri.Vertices().Select(v => v.Point).ToList();
        double cx = corners.Average(p => p.X), cy = corners.Average(p => p.Y);
        var rounded = FullRound(tri.Edges().OrderBy(Axis.X)[0], tri).Value;
        AssertCircle(rounded, cx, cy, 10 / (2 * Math.Sqrt(3)), 10);
    }

    // On a plane other than XY the round is the same circle, in that plane
    [Fact]
    public void A_round_on_another_plane_is_the_same_circle()
    {
        Sketch trapezoid = new Trapezoid(2.5, 4, 84, align: new Alignment(Align.Center, Align.Min));
        var exact = Independent.FullRound(2.5, 0, 4, 84);
        foreach (var plane in new[] { Plane.XZ, Plane.YZ, new Plane(new Point3D(1, 2, 3), new Vector3D(1, 1, 0), new Vector3D(1, -1, 1)) })
        {
            Sketch moved = plane * trapezoid;
            var rounded = FullRound(moved.Edges().OrderBy(ShapeKey.Length)[0], moved).Value;
            var round = RoundOf(rounded);
            Assert.Equal(exact.Radius, round.Radius!.Value, 1e-12 * 4);
            Assert.True(round.ArcCenter!.Value.DistanceTo(plane.FromLocalCoords(new Point3D(0, exact.Centre, 0))) <= 1e-12 * 4);
        }
    }

    // A slot's end with an arc for its end (convex, a larger radius than the half-width; or concave): the circle touching
    // the parallel sides has half the width for its radius, and touches the end's arc at its middle
    [Theory]
    [InlineData(1.6, false)]
    [InlineData(3.0, false)]
    [InlineData(1.6, true)]
    [InlineData(3.0, true)]
    public void An_arc_end_between_parallel_sides(double rho, bool concave)
    {
        const double half = 1, x0 = 5;
        double reach = Math.Sqrt(rho * rho - half * half);
        // Convex: the arc's centre to the left, bulging right; concave: to the right, bulging left into the face
        double ox = concave ? x0 + reach : x0 - reach, apex = concave ? ox - rho : ox + rho;
        var arc = Edge.MakeThreePointArc(P(x0, -half), P(apex, 0), P(x0, half));
        var face = MakeFace([arc, Edge.MakeLine(P(x0, half), P(0, half)), Edge.MakeLine(P(0, half), P(0, -half)), Edge.MakeLine(P(0, -half), P(x0, -half))]).Value;
        var rounded = FullRound(face.Edges().Where(GeomType.Circle)[0], face).Value;
        AssertCircle(rounded, apex - half, 0, half, 10);
    }

    // A lens (two discs' overlap) cut by a line, the line rounded: the circle inside both discs, touching the line, from
    // its closed form; and lenses whose discs differ, checked by the kernel's own distances, tangent where it meets them
    [Fact]
    public void A_line_between_two_arcs()
    {
        // Discs of radius R centred at (±d, 0), cut by y = −k: the circle centred at (0, yc) with radius yc + k, and
        // R − |c − (d, 0)| = yc + k
        const double radius = 3, d = 1, k = 1;
        var rounded = FullRound(LensEdge(radius, radius, d, d, k, out var lens), lens).Value;
        double yc = ((radius - k) * (radius - k) - d * d) / (2 * (radius - k));
        AssertCircle(rounded, 0, yc, yc + k, 6, P(d, 0), P(-d, 0));
        AssertMeetsSmoothly(rounded, P(d, 0), P(-d, 0));

        foreach (var (r1, r2, d1, d2) in new[] { (3.0, 2.5, 1.0, 0.6), (4.0, 3.0, 1.5, 0.5), (3.0, 3.5, 0.5, 1.2) })
        {
            var edge = LensEdge(r1, r2, d1, d2, k, out var face);
            var result = FullRound(edge, face).Value;
            var round = NewArc(result, P(d1, 0), P(-d2, 0));
            var centre = round.ArcCenter!.Value;
            foreach (var e in new[] { edge }.Concat(edge.ConnectedEdges(face)))
                Assert.Equal(round.Radius!.Value, e.DistanceTo(centre), 1e-12 * 6);
            AssertMeetsSmoothly(result, P(d1, 0), P(-d2, 0));
            Assert.True(result.SingleFace().IsValid);
        }
    }

    // The overlap of the discs centred at (d1, 0) with radius r1 and (−d2, 0) with radius r2, above y = −k; the edge on that line
    private static Edge LensEdge(double r1, double r2, double d1, double d2, double k, out Sketch face)
    {
        // The left side is the circle centred at (d1, 0), the right the one at (−d2, 0); they meet at the top
        double xl = d1 - Math.Sqrt(r1 * r1 - k * k), xr = -d2 + Math.Sqrt(r2 * r2 - k * k);
        double xt = (r2 * r2 - r1 * r1 + d1 * d1 - d2 * d2) / (2 * (d1 + d2)), yt = Math.Sqrt(r1 * r1 - (xt - d1) * (xt - d1));
        var left = Edge.MakeThreePointArc(P(xl, -k), P(d1 - r1, 0), P(xt, yt));
        var right = Edge.MakeThreePointArc(P(xt, yt), P(-d2 + r2, 0), P(xr, -k));
        var bottom = Edge.MakeLine(P(xr, -k), P(xl, -k));
        face = MakeFace([left, right, bottom]).Value;
        return face.Edges().Where(GeomType.Line)[0];
    }

    // An elliptical end between parallel sides, which takes Newton's method: the circle of half the width touching the
    // ellipse at its apex, where the ellipse bends less than the circle
    [Fact]
    public void An_elliptical_end_by_Newtons_method()
    {
        const double x0 = 2, a = 1, b = 2;
        var plane = new Plane(new Point3D(x0, 0, 0), new Vector3D(1, 0, 0), new Vector3D(0, 0, 1));
        var end = Edge.MakeEllipse(a, b, plane, -30, 30);
        var (p1, p2) = (end.PositionAt(0), end.PositionAt(1));
        var face = MakeFace([end, Edge.MakeLine(p2, P(0, p2.Y)), Edge.MakeLine(P(0, p2.Y), P(0, p1.Y)), Edge.MakeLine(P(0, p1.Y), p1)]).Value;
        var rounded = FullRound(face.Edges().Where(GeomType.Ellipse)[0], face).Value;
        var round = RoundOf(rounded);
        Assert.Equal(1, round.Radius!.Value, 1e-9);
        Assert.Equal(x0 + a - 1, round.ArcCenter!.Value.X, 1e-9);
        Assert.Equal(0, round.ArcCenter!.Value.Y, 1e-9);
        Assert.True(rounded.SingleFace().IsValid);
    }

    // Where no circle touches the three within their extents, the round is refused, saying why
    [Fact]
    public void A_round_the_edges_cant_take_is_refused()
    {
        // Sides opening away from a short bottom: the circle touching them is larger than the trapezoid is high
        Sketch opening = new Trapezoid(1, 0.2, 120);
        var result = FullRound(opening.Edges().OrderBy(Axis.Y)[0], opening);
        Assert.Equal(ModelingDiagnostics.NoSolution, result.Error!.Code);
        Assert.Contains("beyond its end", result.Error.Message);
        output.WriteLine(result.Error.Message);

        // A side of a trapezoid: the top and bottom are parallel, a circle of half the height, wider than the top
        Sketch trapezoid = new Trapezoid(0.5, 1, 82);
        var side = FullRound(trapezoid.Edges().OrderBy(Axis.X)[^1], trapezoid);
        Assert.Equal(ModelingDiagnostics.NoSolution, side.Error!.Code);
        Assert.Contains("beyond its end", side.Error.Message);

        // A notch down from the top: reaching past the arc (whose circle, centred at (2, 2) with radius 2, is 0.68 high at
        // x = 0.5), the round crosses it; reaching only into the circle above the arc, the round is made, as its arc keeps
        // clear, and hollowing (the arc the other way round) crosses it
        var deep = MakeFace(Wire.MakePolygon([P(0, 0), P(4, 0), P(4, 10), P(1, 10), P(0.5, 0.3), P(0.2, 10), P(0, 10)], close: true).Edges()).Value;
        var crossed = FullRound(deep.Edges().OrderBy(Axis.Y)[0], deep);
        Assert.Equal(ModelingDiagnostics.NoSolution, crossed.Error!.Code);
        Assert.Contains("crosses another edge", crossed.Error.Message);
        var shallow = MakeFace(Wire.MakePolygon([P(0, 0), P(4, 0), P(4, 10), P(3, 10), P(2, 3), P(1, 10), P(0, 10)], close: true).Edges()).Value;
        AssertCircle(FullRound(shallow.Edges().OrderBy(Axis.Y)[0], shallow).Value, 2, 2, 2, 10);
        var hollowed = FullRound(shallow.Edges().OrderBy(Axis.Y)[0], shallow, invert: true);
        Assert.Equal(ModelingDiagnostics.NoSolution, hollowed.Error!.Code);
        Assert.Contains("crosses another edge of the face, hollowed", hollowed.Error.Message);
        output.WriteLine(crossed.Error.Message);

        // An edge with a reflex corner at one end (a V cut into the top): the circle touching the three lines from the
        // face's side touches the far arm of the V beyond the corner
        var reflex = MakeFace(Wire.MakePolygon([P(0, 0), P(4, 0), P(4, 4), P(2, 1), P(0, 4)], close: true).Edges()).Value;
        var inner = FullRound(reflex.Edges().OrderBy(Axis.Y)[^1], reflex);
        Assert.Equal(ModelingDiagnostics.NoSolution, inner.Error!.Code);
        output.WriteLine(inner.Error.Message);
    }

    // Hollowing the top of a rectangle twice as wide as it is high: the circle's diameter is the height, so its arc the
    // other way runs below the bottom. It was given as a valid face wholly outside the rectangle; it is refused, and the
    // round, a semicircle whose arc ends at the bottom corners, is made
    [Fact]
    public void A_hollow_that_would_leave_the_face_is_refused()
    {
        Sketch rect = new Rectangle(10, 5);
        var top = rect.Edges().OrderBy(Axis.Y)[^1];
        var hollowed = FullRound(top, rect, invert: true);
        Assert.Equal(ModelingDiagnostics.NoSolution, hollowed.Error!.Code);
        Assert.Contains("hollowed, runs outside the face", hollowed.Error.Message);
        output.WriteLine(hollowed.Error.Message);
        var rounded = FullRound(top, rect).Value;
        AssertCircle(rounded, 0, -2.5, 5, 10);
        Assert.Equal(2, rounded.Edges().Count);
        Assert.Equal(Math.PI * 25 / 2, rounded.Area, 1e-9);
    }

    // The circle touching a neighbour near its far end, either side, by less and more than the modelling tolerance, at
    // three scales: within it the arc ends at the vertex and the neighbour goes; beyond the end by more, the round is
    // refused; short of it by more, the neighbour is cut back to a stub. Never a kernel exception, never a face outside
    // the rectangle (hollowing is always refused here)
    [Fact]
    public void Near_a_neighbours_far_end_the_arc_takes_the_vertex_or_is_refused()
    {
        foreach (double s in new[] { 1e-3, 1, 1e4 })
            foreach (double delta in new[] { 0, 5e-9, -5e-9, 5e-7, -5e-7, 9e-7, -9e-7, 2e-6, -2e-6, 1e-5, -1e-5, 1e-3, -1e-3 })
            {
                Sketch rect = new Rectangle(10 * s, 5 * s + delta);
                var top = rect.Edges().OrderBy(Axis.Y)[^1];
                var rounded = FullRound(top, rect);
                string what = $"s {s}, delta {delta}";
                if (delta < -Constants.Tolerance)
                {
                    Assert.True(rounded.IsFailure, what);
                    Assert.Equal(ModelingDiagnostics.NoSolution, rounded.Error!.Code);
                    Assert.Contains("beyond its end", rounded.Error.Message);
                }
                else
                {
                    Assert.True(rounded.IsSuccess, $"{what}: {rounded.Error?.Message}");
                    var face = rounded.Value.SingleFace();
                    Assert.True(face.IsValid, what);
                    Assert.Equal(Math.Abs(delta) <= Constants.Tolerance ? 2 : 4, rounded.Value.Edges().Count);
                    Assert.True(rounded.Value.Area <= rect.Area, what);
                    Assert.Equal(5 * s, RoundOf(rounded.Value).Radius!.Value, 1e-12 * s + 1e-9);
                }
                var hollowed = FullRound(top, rect, invert: true);
                Assert.True(hollowed.IsFailure, what);
                Assert.Equal(ModelingDiagnostics.NoSolution, hollowed.Error!.Code);
            }
    }

    // A neighbour reached at its far end where the hollow stays in the face: a block 2 wide and 1 high standing on a
    // wider one, its top hollowed by the circle of radius 1 centred at its foot, the arc running from the block's bottom
    // corners down into the wider part
    [Fact]
    public void A_far_end_touch_under_invert()
    {
        var face = MakeFace(Wire.MakePolygon([P(-1, 1), P(-3, 1), P(-3, -3), P(3, -3), P(3, 1), P(1, 1), P(1, 2), P(-1, 2)], close: true).Edges()).Value;
        var top = face.Edges().OrderBy(Axis.Y)[^1];
        var hollowed = FullRound(top, face, invert: true).Value;
        AssertCircle(hollowed, 0, 1, 1, 6);
        Assert.Equal(24 - Math.PI / 2, hollowed.Area, 1e-9);
        var rounded = FullRound(top, face).Value;
        Assert.Equal(24 + Math.PI / 2, rounded.Area, 1e-9);
    }

    // A spline neighbour whose end the circle passes through at an angle (the cosine of the radius and the spline's end
    // tangent is −0.48): not a touch, so beyond the spline's end, as for a line; it was taken as one, the spline dropped
    [Fact]
    public void A_curve_passed_through_at_its_end_isnt_touched()
    {
        var spline = Edge.MakeSpline([P(4, 0), P(4, 1), P(4, 2), P(3, 3)]);
        var face = MakeFace([Edge.MakeLine(P(0, 0), P(4, 0)), spline, Edge.MakeLine(P(3, 3), P(0, 3)), Edge.MakeLine(P(0, 3), P(0, 0))]).Value;
        var bottom = face.Edges().Where(GeomType.Line).Single(e => Math.Abs(e.Center().Y) < 1e-12);
        var result = FullRound(bottom, face);
        Assert.Equal(ModelingDiagnostics.NoSolution, result.Error!.Code);
        Assert.Contains("beyond its end", result.Error.Message);
        output.WriteLine(result.Error.Message);
    }

    // Holes: one in the corner the round cuts off, or in the scoop a hollow takes, would be cut away, and is refused
    // saying so; one in what is kept stays; one the arc crosses is refused as crossing
    [Fact]
    public void Holes_the_round_would_cut_away_are_refused()
    {
        var outer = Wire.MakePolygon([P(-17, -5), P(17, -5), P(17, 5), P(-17, 5)], close: true);
        Sketch With(Point3D centre, double radius) => new([Face.Make(outer, [Wire.MakeCircle(radius, new Plane(centre)).Reversed()])]);
        Edge End(Sketch f) => f.Edges().Where(GeomType.Line).Single(e => Math.Abs(e.Center().X + 17) < 1e-9);

        var corner = With(new Point3D(-16.5, 4.5, 0), 0.2);
        var cut = FullRound(End(corner), corner);
        Assert.Equal(ModelingDiagnostics.NoSolution, cut.Error!.Code);
        Assert.Contains("cut away a hole", cut.Error.Message);

        var middle = With(new Point3D(-12, 0, 0), 1);
        var scooped = FullRound(End(middle), middle, invert: true);
        Assert.Equal(ModelingDiagnostics.NoSolution, scooped.Error!.Code);
        Assert.Contains("cut away a hole", scooped.Error.Message);
        var kept = FullRound(End(middle), middle).Value;
        Assert.Equal(2, kept.SingleFace().Wires().Count);
        Assert.Equal(29 * 10 + Math.PI * 25 / 2 - Math.PI, kept.Area, 1e-9);

        var crossing = With(new Point3D(-15, 3.5, 0), 0.5);
        var crossed = FullRound(End(crossing), crossing);
        Assert.Equal(ModelingDiagnostics.NoSolution, crossed.Error!.Code);
        Assert.Contains("crosses another edge", crossed.Error.Message);
    }

    // Squaring the circle's equation lets in roots that are no circle (ρ + κr < 0); they are dropped, so the refusal says
    // there is no circle, not how far Newton's method got from one. A semicircle neighbour bulging 1.5 out of a 2 × 3 box
    [Fact]
    public void A_false_root_is_no_circle()
    {
        const double sag = 1.5;
        var arc = Edge.MakeThreePointArc(P(1, 3), P(1 + sag, 1.5), P(1, 0));
        var face = MakeFace([Edge.MakeLine(P(-1, 0), P(1, 0)), arc, Edge.MakeLine(P(1, 3), P(-1, 3)), Edge.MakeLine(P(-1, 3), P(-1, 0))]).Value;
        var bottom = face.Edges().Where(GeomType.Line).Single(e => Math.Abs(e.Center().Y) < 1e-12);
        var result = FullRound(bottom, face);
        output.WriteLine(result.IsFailure ? result.Error!.Message : $"rounded, radius {NewArc(result.Value, P(1 + sag - (sag * sag + 2.25) / (2 * sag), 1.5)).Radius}");
        if (result.IsFailure)
            Assert.DoesNotContain("Newton", result.Error!.Message);
    }

    // Where no circle passes, the reason given is the one of the circle that came nearest: a trapezoid at 70 degrees whose
    // top bulges by 1, whose touching circle's foot is past the side's top
    [Fact]
    public void The_refusal_quotes_the_nearest_circle()
    {
        double h = 3, half = 2 - h / Math.Tan(70 * Math.PI / 180);
        var top = Edge.MakeThreePointArc(P(half, h), P(0, h + 1), P(-half, h));
        var face = MakeFace([Edge.MakeLine(P(-2, 0), P(2, 0)), Edge.MakeLine(P(2, 0), P(half, h)), top, Edge.MakeLine(P(-half, h), P(-2, 0))]).Value;
        var result = FullRound(face.Edges().Where(GeomType.Circle).Single(), face);
        Assert.Equal(ModelingDiagnostics.NoSolution, result.Error!.Code);
        output.WriteLine(result.Error.Message);
        // The circle of radius 0.777 touching the top at its crown, past the sides' tops; not the larger one, of radius
        // 0.846, touching the top's circle below the face
        Assert.Contains("radius 0.777082555", result.Error.Message);
        Assert.Contains("its first neighbour beyond its end", result.Error.Message);
    }

    // A hollow that clears the face's far side by more than the tolerance is made, at any size: the check beside the
    // arc's middle sat a thousandth of the radius beyond it, so a 10 × 10.004 rectangle's top, hollowed, was refused with
    // 0.004 to spare, and at 1e4 times the size with 40
    [Fact]
    public void A_hollow_clearing_the_far_side_is_made()
    {
        foreach (double s in new[] { 1e-3, 1, 1e4 })
            foreach (double c in new[] { 2e-3, 4e-3, 6e-3, 1e-2 })
            {
                if (c * s <= 10 * Constants.Tolerance)
                    continue;
                double h = (10 + c) * s;
                Sketch rect = new Rectangle(10 * s, h);
                var hollowed = FullRound(rect.Edges().OrderBy(Axis.Y)[^1], rect, invert: true);
                Assert.True(hollowed.IsSuccess, $"s {s}, clearance {c * s}: {hollowed.Error?.Message}");
                double expected = 10 * s * (h - 5 * s) - Math.PI * 12.5 * s * s;
                Assert.Equal(expected, hollowed.Value.Area, 1e-9 * expected);
            }

        // An 85-degree trapezoid's bottom hollowed, its top 1e-4 clear of the circle
        double cot = 1 / Math.Tan(85 * Math.PI / 180);
        var probe = MakeFace(Wire.MakePolygon([P(-5, 0), P(5, 0), P(5 - 20 * cot, 20), P(-5 + 20 * cot, 20)], close: true).Edges()).Value;
        var round = RoundOf(FullRound(probe.Edges().OrderBy(Axis.Y)[0], probe).Value);
        double top = round.ArcCenter!.Value.Y + round.Radius!.Value + 1e-4, half = 5 - top * cot;
        var face = MakeFace(Wire.MakePolygon([P(-5, 0), P(5, 0), P(half, top), P(-half, top)], close: true).Edges()).Value;
        var deep = FullRound(face.Edges().OrderBy(Axis.Y)[0], face, invert: true);
        Assert.True(deep.IsSuccess, deep.Error?.Message);
        Assert.True(deep.Value.SingleFace().IsValid);
    }

    // Elliptical sides touched at their flattest points, near the ends, at 1 and 1e4 times the size: an ellipse centred
    // at (0, −2.5s), 5s across and 7s up, the top at 2.5s, the bottom at −2.5s + δ; the circle of radius 5s centred at
    // (0, −2.5s) touches the ellipse at (±5s, −2.5s). Within the tolerance of the ends the arc takes the vertices; with the
    // touch inside the edge by more, the sides are cut back; beyond the ends by more, refused, saying how far. At 1e4 the
    // touch inside the edge was refused, the tangent test being absolute on a figure that grows with the radius. The
    // tolerance is 1e-6, or at 1e4 the length the kernel resolves along the ellipse, 1e-8 of its parameter (5e-4 to 7e-4)
    [Fact]
    public void Elliptical_sides_touched_near_their_ends()
    {
        foreach (double s in new[] { 1.0, 1e4 })
            foreach (double delta in new[] { 0, 5e-7, -5e-7, 3e-6, -3e-6, 1e-3 * s, -1e-3 * s })
            {
                double a = 5 * s, b = 7 * s, yc = -2.5 * s, yt = 2.5 * s, yb = yc + delta;
                var plane = new Plane(new Point3D(0, yc, 0), new Vector3D(1, 0, 0), new Vector3D(0, 0, 1));
                double tt = Math.Asin((yt - yc) / b) * 180 / Math.PI, tb = Math.Asin((yb - yc) / b) * 180 / Math.PI;
                var right = Edge.MakeEllipse(a, b, plane, tb, tt);
                var left = Edge.MakeEllipse(a, b, plane, 180 - tt, 180 - tb);
                var face = MakeFace([Edge.MakeLine(left.PositionAt(1), right.PositionAt(0)), right, Edge.MakeLine(right.PositionAt(1), left.PositionAt(0)), left]).Value;
                var top = face.Edges().Where(GeomType.Line).OrderBy(Axis.Y)[^1];
                var rounded = FullRound(top, face);
                string what = $"s {s}, delta {delta}";
                double tolerance = s == 1 ? Constants.Tolerance : 5e-4;
                if (delta > tolerance)
                {
                    Assert.True(rounded.IsFailure, what);
                    Assert.Contains("beyond its end", rounded.Error!.Message);
                    output.WriteLine($"{what}: {rounded.Error.Message}");
                    continue;
                }
                Assert.True(rounded.IsSuccess, $"{what}: {rounded.Error?.Message}");
                Assert.True(rounded.Value.SingleFace().IsValid, what);
                var arc = rounded.Value.Edges().Where(GeomType.Circle).Single();
                Assert.Equal(5 * s, arc.Radius!.Value, 1e-9 * s);
                Assert.Equal(Math.Abs(delta) <= tolerance ? 2 : 4, rounded.Value.Edges().Count);
                Assert.Equal(ModelingDiagnostics.NoSolution, FullRound(top, face, invert: true).Error!.Code);
            }
    }

    // A peninsula of the face running into a hole, its tip rounded: the round on a hole's wire; with a second hole in the
    // corner the round cuts off, refused as cutting the hole away
    [Fact]
    public void A_round_on_a_holes_wire()
    {
        var outer = Wire.MakePolygon([P(-10, -10), P(10, -10), P(10, 10), P(-10, 10)], close: true);
        var holeWire = Wire.MakePolygon([P(-4, -4), P(-1, -4), P(-1, 0), P(1, 0), P(1, -4), P(4, -4), P(4, 4), P(-4, 4)], close: true).Reversed();
        Edge Tip(Sketch f) => f.Edges().Where(GeomType.Line).Single(e => Math.Abs(e.Center().Y) < 1e-12 && Math.Abs(e.Center().X) < 1e-12);
        var f = new Sketch([Face.Make(outer, [holeWire])]);
        var rounded = FullRound(Tip(f), f).Value;
        AssertCircle(rounded, 0, -1, 1, 20);
        Assert.Equal(f.Area - (2 - Math.PI / 2), rounded.Area, 1e-9);

        var second = Wire.MakeCircle(0.05, new Plane(new Point3D(0.9, -0.1, 0))).Reversed();
        var g = new Sketch([Face.Make(outer, [holeWire, second])]);
        var cut = FullRound(Tip(g), g);
        Assert.Equal(ModelingDiagnostics.NoSolution, cut.Error!.Code);
        Assert.Contains("cut away a hole", cut.Error.Message);
    }

    // An edge at a corner another face of the parent shares: its neighbours are its own face's, so the round is made and
    // the other face kept; it was refused as having 4 neighbours
    [Fact]
    public void An_edge_at_a_corner_another_face_shares()
    {
        Sketch d = new Pos(-5, -5) * new Rectangle(10, 10) + new Pos(5, 5) * new Rectangle(10, 10);
        var topOfLower = d.Edges().Where(GeomType.Line).Single(e => Math.Abs(e.Center().Y) < 1e-9 && e.Center().X < 0);
        var rounded = FullRound(topOfLower, d).Value;
        Assert.Equal(2, rounded.Faces().Count);
        Assert.Equal(50 + 25 * Math.PI / 2 + 100, rounded.Area, 1e-9);
    }

    // Circular sides touched near their far ends: circles of radius 10s centred at (∓5s, −2.5s), the top at 2.5s, the
    // bottom at −2.5s + δ, the round's circle of radius 5s centred at (0, −2.5s). At 1e4 times the size a touch 1.1e-6 or
    // 3e-6 inside the sides was refused, as the stub left (3e-11 radians of a circle of radius 1e5) couldn't be made into
    // a face; within the length the kernel resolves along the circle (1e-8 of a radian, 1e-3) the arc takes the vertex
    [Fact]
    public void Circular_sides_touched_near_their_ends()
    {
        foreach (double s in new[] { 1.0, 1e4 })
            foreach (double delta in new[] { 0, 5e-7, -5e-7, 1.1e-6, -1.1e-6, 3e-6, -3e-6, -2e-3, 2e-3, 1e-4 * s, -1e-4 * s })
            {
                double rho = 10 * s, yb = -2.5 * s + delta, yt = 2.5 * s;
                double X(double y) => -5 * s + Math.Sqrt(rho * rho - (y + 2.5 * s) * (y + 2.5 * s));
                double xt = X(yt), xb = X(yb);
                var right = Edge.MakeThreePointArc(P(xb, yb), P(X((yb + yt) / 2), (yb + yt) / 2), P(xt, yt));
                var left = Edge.MakeThreePointArc(P(-xt, yt), P(-X((yb + yt) / 2), (yb + yt) / 2), P(-xb, yb));
                var face = MakeFace([Edge.MakeLine(P(-xb, yb), P(xb, yb)), right, Edge.MakeLine(P(xt, yt), P(-xt, yt)), left]).Value;
                var top = face.Edges().Where(GeomType.Line).OrderBy(Axis.Y)[^1];
                var rounded = FullRound(top, face);
                string what = $"s {s}, delta {delta}";
                double tolerance = Math.Max(Constants.Tolerance, 1e-8 * rho);
                if (delta > tolerance)
                {
                    Assert.True(rounded.IsFailure, what);
                    Assert.Contains("beyond its end", rounded.Error!.Message);
                    continue;
                }
                Assert.True(rounded.IsSuccess, $"{what}: {rounded.Error?.Message}");
                Assert.True(rounded.Value.SingleFace().IsValid, what);
                Assert.Equal(Math.Abs(delta) <= tolerance ? 2 : 4, rounded.Value.Edges().Count);
                Assert.Equal(5 * s, NewArc(rounded.Value, P(-5 * s, -2.5 * s), P(5 * s, -2.5 * s)).Radius!.Value, 1e-9 * s);
            }
    }
}
