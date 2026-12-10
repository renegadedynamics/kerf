// K3e's fix round: a side a sharp corner needs carried on past its end is carried on round its end's circle of curvature
// (decision 2936, rule C), so a circle tapers alike however it is stored, a corner's run-on shrinks to nothing with its
// angle, and where two run-ons curve away from each other and part, the taper is refused as taper-corner-unmet. The
// K3e review's cases (its probe, scratchpad/k3erev-probe) are here too.
using Kerf.Modeling.Tests.Topology;
using Kerf.Measurement;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests;

public class TaperRunOnTests
{
    private static Point3D P(double x, double y) => new(x, y, 0);

    private static Result<Part> Tapered(Face face, double length, double taper) =>
        Extrude([face], length, new ModelExtrudeOptions { Taper = Angle.FromDegrees(taper) });

    private static Face Letter(string letter, double size = 10) => TaperProfiles.Letters(letter, size)[0];

    // The cubic Bézier the K3e review stood in for a quarter circle of radius 10: its inner poles 0.5522847498·r along
    // the end tangents, within 2.7e-4·r of the circle
    private const double Kappa = 0.5522847498;

    // The K3e review's quarter disc of radius 10: two lines from the centre and an arc from (10, 0) to (0, 10), the arc an
    // exact circle (0), a rational Bézier that is the same circle exactly (1), or the cubic Bézier (2)
    private static Face QuarterDisc(int how)
    {
        var r = 10.0;
        Edge arc = how switch
        {
            0 => new ThreePointArc(P(r, 0), P(r / Math.Sqrt(2), r / Math.Sqrt(2)), P(0, r)).Edge,
            1 => new Bezier([P(r, 0), P(r, r), P(0, r)], [1, Math.Sqrt(0.5), 1]).Edge,
            _ => new Bezier(P(r, 0), P(r, r * Kappa), P(r * Kappa, r), P(0, r)).Edge,
        };
        return global::Kerf.Construction.ShapeFactory.FromWire(global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Line(P(0, 0), P(r, 0)).Value, arc, global::Kerf.Construction.ShapeFactory.Line(P(0, r), P(0, 0)).Value]).Value).Value;
    }

    // The quarter disc's section moved out by s (in by −s), worked out by hand: the lines are y = −s and x = −s, meeting
    // at (−s, −s), and the arc is the circle of radius R = 10 + s, which each line meets at the angle α = asin(s / R)
    // beyond the quadrant. The area is the sector from −α to π/2 + α and the two triangles from the centre to each line's
    // piece: (π/2 + 2α)·R²/2 + s·(R·cos α + s), for either sign of s
    private static double QuarterDiscArea(double s)
    {
        var r = 10 + s;
        var alpha = Math.Asin(s / r);
        return (Math.PI / 2 + 2 * alpha) * r * r / 2 + s * (r * Math.Cos(alpha) + s);
    }

    // Its taper's volume over 4, by Simpson's rule in 2,000 pieces on the hand-worked area (smooth, so to 1e-12)
    private static double QuarterDiscVolume(double taper)
    {
        var slope = -Math.Tan(taper * Math.PI / 180);
        const int pieces = 2000;
        var h = 4.0 / pieces;
        double sum = 0;
        for (int k = 0; k <= pieces; k++)
            sum += (k == 0 || k == pieces ? 1 : k % 2 == 1 ? 4 : 2) * QuarterDiscArea(slope * k * h);
        return h / 3 * sum;
    }

    // The far cap's vertex nearest a point
    private static Point3D FarVertex(Part part, double length, double x, double y) =>
        part.Vertices().Select(v => v.Point).Where(p => Math.Abs(p.Z - length) < 1e-9).MinBy(p => Math.Abs(p.X - x) + Math.Abs(p.Y - y));

    [Theory]
    [InlineData(-20)]
    [InlineData(-5)]
    [InlineData(-45)]
    [InlineData(-1)]
    [InlineData(-0.1)]
    [InlineData(20)]
    public void A_quarter_disc_tapers_alike_whether_its_arc_is_a_circle_a_rational_or_a_cubic_bezier(double taper)
    {
        // The K3e review: carried on along their tangents (rule A), the three held 428.738, 428.830 and 428.925 widened
        // 20° over 4. Round their circles of curvature, the circle and the rational Bézier are the same solid, the
        // hand-worked one, and the cubic differs from them only by its own fit
        var expected = QuarterDiscVolume(taper);
        var d = -4 * Math.Tan(taper * Math.PI / 180);
        var made = new Part[3];
        for (int how = 0; how < 3; how++)
        {
            var result = Tapered(QuarterDisc(how), 4, taper);
            Assert.True(result.IsSuccess, result.Error?.Message);
            Assert.DoesNotContain(result.Diagnostics, x => x.Code == ModelingDiagnostics.TaperApproximate);
            Assert.True(result.Value.IsValid);
            made[how] = result.Value;
        }
        Assert.Equal(expected, made[0].Volume, 1e-8 * expected);
        Assert.Equal(expected, made[1].Volume, 1e-8 * expected);
        // Where the bottom meets the arc at the far end: on the circle of radius 10 + d about the centre, at y = −d
        var corner = new Point3D(Math.Sqrt((10 + d) * (10 + d) - d * d), -d, 4);
        Assert.True(FarVertex(made[0], 4, corner.X, corner.Y).DistanceTo(corner) < 1e-7);
        Assert.True(FarVertex(made[1], 4, corner.X, corner.Y).DistanceTo(corner) < 1e-7);
        // The cubic differs by its own fit. Its section moved by s holds A + P·s + O(s²), so over the length its taper
        // holds L·A + P·d·L/2 + O(d²): the straight extrusion's difference, then its arc's length's (2.2e-3 more than
        // the circle's quarter) times d·L/2, alike widening and narrowing, then the second order, which its end's
        // curvature, 2.1% under the circle's, sets. Carried on along its tangent (rule A), the second order was 0.099
        // widened 20°; round its circle of curvature it is under (0.1 − κ)·d²
        var cubic = QuarterDisc(2);
        var straight = Extrude([cubic], 4).Value.Volume - Extrude([QuarterDisc(0)], 4).Value.Volume;
        var longer = cubic.OuterWire().Value.Edges().Single(e => e.GeometryKind != GeometryKind.Line).Length - 5 * Math.PI;
        Assert.InRange(longer, 2.1e-3, 2.3e-3);
        // A cubic's curvature at its start is (2/3)·|P1 − P0 × P2 − P1| / |P1 − P0|³: here (2/3)·100k(1 − k) / (10k)³
        var curvature = 2.0 / 3 * 100 * Kappa * (1 - Kappa) / Math.Pow(10 * Kappa, 3);
        Assert.InRange(curvature, 0.0978, 0.0980);
        var second = made[2].Volume - made[0].Volume - straight - longer * d * 4 / 2;
        Assert.InRange(Math.Abs(second), 0, (0.1 - curvature) * d * d + 1e-6);
        if (d > 0)
        {
            // Widened, its corner is its own run-on's: its circle of curvature, centred 1/κ in from (10, 0) along −x,
            // moved out by d, meets y = −d there, within a hundredth of d of the circle's corner
            var radius = 1 / curvature;
            var own = new Point3D(10 - radius + Math.Sqrt((radius + d) * (radius + d) - d * d), -d, 4);
            Assert.True(FarVertex(made[2], 4, own.X, own.Y).DistanceTo(own) < 1e-7);
            Assert.True(own.DistanceTo(corner) < 0.01 * d);
        }
        TaperRuledTests.Ruled(QuarterDisc(1), 4, taper, 8e-8);
        TaperRuledTests.Ruled(QuarterDisc(2), 4, taper, 8e-8);
    }

    // ---- No jump at small angles ----

    [Theory]
    [InlineData(-5)]
    [InlineData(-15)]
    [InlineData(5)]
    public void A_corners_run_on_shrinks_to_nothing_as_the_corner_turns_to_tangent(double taper)
    {
        // A line along y = 0 meeting a Bézier that leaves (0, 0) at θ, the join smooth at θ = 0 (no run-on: decision 2927's
        // smooth corner). The far end's corner there is where the bottom's offset, y = −s (s the far end's move, out
        // positive), meets the Bézier's: s·tan(θ/2) from (0, −s), whichever way it moves, less the curve's sag over
        // the s·θ/2 it runs (κ·(s·θ/2)²/2, κ = 0.13 the Bézier's curvature there) over the corner's slope θ, about
        // κ·s²·θ/8. Both shrink with θ, so it runs continuously into the smooth join's point, (0, −s), as θ falls
        var s = -4 * Math.Tan(taper * Math.PI / 180);
        foreach (var theta in (ReadOnlySpan<double>)[1e-2, 1e-3, 1e-4, 1e-6, 0])
        {
            var face = global::Kerf.Construction.ShapeFactory.FromWire(global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Line(P(-10, 0), P(0, 0)).Value,
                                            new Bezier(P(0, 0), P(5 * Math.Cos(theta), 5 * Math.Sin(theta)), P(10, 5), P(10, 10)).Edge,
                                            global::Kerf.Construction.ShapeFactory.Line(P(10, 10), P(-10, 10)).Value, global::Kerf.Construction.ShapeFactory.Line(P(-10, 10), P(-10, 0)).Value]).Value).Value;
            var result = Tapered(face, 4, taper);
            Assert.True(result.IsSuccess, result.Error?.Message);
            var smooth = new Point3D(0, -s, 4);
            var vertex = FarVertex(result.Value, 4, smooth.X, smooth.Y);
            var off = vertex.DistanceTo(smooth);
            Assert.True(Math.Abs(off - Math.Abs(s) * Math.Tan(theta / 2)) <= 0.04 * s * s * theta + 1e-7,
                        $"θ = {theta}: the corner is {off} from the smooth join's");
            TaperRuledTests.Ruled(face, 4, taper, 8e-8);
        }
    }

    // ---- Where two run-ons curve away from each other and part: taper-corner-unmet (decision 2936) ----

    // A wire's corner at the vertex nearest `at`: its point, the unit direction the wire runs in along the side before
    // and the side after, and the signed curvature (positive turning left as the wire runs) of the side `curved` (the one
    // before or after) there, each edge read as the wire runs
    private static (Point3D P, (double X, double Y) In, (double X, double Y) Out, double Kappa) Corner(Wire wire, Point3D at, bool curvedAfter)
    {
        var edges = wire.OrderedEdges().Value.ToList();
        (double X, double Y, double Tx, double Ty, double K) End(Edge e, bool atEnd)
        {
            Assert.True(e.TryGetCurve(out var c, out var r));
            var forward = e.Orientation == Kerf.Topology.Orientation.Forward;
            var d = c!.Derivatives(atEnd == forward ? r.Maximum : r.Minimum, 2);
            var speed = Math.Sqrt(d.FirstDerivative.X * d.FirstDerivative.X + d.FirstDerivative.Y * d.FirstDerivative.Y);
            var sign = forward ? 1 : -1;
            return (d.Point.X, d.Point.Y, sign * d.FirstDerivative.X / speed, sign * d.FirstDerivative.Y / speed,
                    sign * (d.FirstDerivative.X * d.SecondDerivative.Y - d.FirstDerivative.Y * d.SecondDerivative.X) / (speed * speed * speed));
        }
        var k = Enumerable.Range(0, edges.Count).MinBy(j => End(edges[j], true) is var e ? Math.Abs(e.X - at.X) + Math.Abs(e.Y - at.Y) : 0);
        var (before, after) = (End(edges[k], true), End(edges[(k + 1) % edges.Count], false));
        Assert.True(Math.Abs(before.X - at.X) + Math.Abs(before.Y - at.Y) < 1e-5);
        return (new Point3D(before.X, before.Y, 0), (before.Tx, before.Ty), (after.Tx, after.Ty), curvedAfter ? after.K : before.K);
    }

    // How far a line and a circle meeting at a corner are moved to the left of the wire (into the face, as a narrowing
    // taper moves them) when they part, worked out by hand. The circle is the curved side's circle of curvature, its
    // centre C = P + n/κ (n the left normal of its direction there), its radius 1/κ − d moved by d; the line's offset lies
    // (C − P)·m − d from C (m the line's left normal), so they meet while |(C − P)·m − d| ≤ |1/κ − d|, and part where
    // d − (C − P)·m = 1/κ − d: d = (1/κ + (C − P)·m) / 2 = (1 + cos φ) / (2κ), φ the corner's turn
    private static double Parting((double X, double Y) line, (double X, double Y) curve, double kappa)
    {
        var cos = line.X * curve.X + line.Y * curve.Y;
        return (1 + cos) / (2 * kappa);
    }

    [Theory]
    [InlineData("4", 0.690918, 2.58545, true, false, "hole")]
    [InlineData("y", 0.0537109, -2.34619, false, true, "outline")]
    public void A_letter_whose_tight_curve_curves_away_from_a_line_at_a_sharp_corner_is_refused(
        string letter, double x, double y, bool hole, bool curvedAfter, string which)
    {
        // Liberation Sans's 4 (its hole) and y (its outline) narrowing 1° over 1, which K3e's first form built along the
        // run-ons' tangents: at each a line meets a Bézier within 18° to 33° of turning back, the Bézier's end curving
        // tightly (radius 0.04 and 0.14) away from the line. Drawn in, the corner opens and both are carried on, the line
        // along itself and the Bézier round its circle of curvature, and they part after a move of about a micron for
        // the 4 and 11 microns for the y, where the circle and the line's offset stop meeting (Parting). Past it rule C
        // has no corner, and Kerf doesn't fall back on the tangent
        var face = Letter(letter);
        var wire = hole ? face.InnerWires().Single() : face.OuterWire().Value;
        var corner = Corner(wire, P(x, y), curvedAfter);
        var (line, curve) = curvedAfter ? (corner.In, corner.Out) : (corner.Out, corner.In);
        var parts = Parting(line, curve, corner.Kappa);
        Assert.InRange(parts, 0, 0.012);
        var result = Tapered(face, 1, 1);
        Assert.False(result.IsSuccess, "the taper was built");
        var error = result.Error!;
        Assert.Equal(ModelingDiagnostics.TaperCornerGap, error.Code);
        Assert.True(error.TryGetValue(DiagnosticValue.Bound, out var bound));
        Assert.Equal(parts / Math.Tan(Math.PI / 180), bound, 1e-6 * bound);
        Assert.Contains($"at the corner at ({x.ToString(System.Globalization.CultureInfo.InvariantCulture)}, "
                        + $"{y.ToString(System.Globalization.CultureInfo.InvariantCulture)}, 0) of face 0's {which}", error.Message);
        Assert.Contains("they no longer meet", error.Message);
        Assert.True(error.TryGetValue(TaperOutline.FaceValue, out var index));
        Assert.Equal(0, index);
        // Short of it, it is ruled clean
        TaperRuledTests.Ruled(face, 0.98 * bound, 1, 8e-8);
    }

    [Fact]
    public void A_corner_that_parts_names_the_face_it_is_on()
    {
        // The 4 beside a square, each a face of one Extrude: the corner is the second face's, and said so
        var square = global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-4 * 0.5, 4 * 0.5), new Interval(-4 * 0.5, 4 * 0.5)), checkResult: true).Value.Moved(Placement.At(new Point3D(-10, 0, 0)));
        var result = Extrude([square, Letter("4")], 1, new ModelExtrudeOptions { Taper = Angle.FromDegrees(1) });
        Assert.False(result.IsSuccess);
        Assert.Equal(ModelingDiagnostics.TaperCornerGap, result.Error!.Code);
        Assert.Contains("of face 1's hole", result.Error.Message);
        Assert.True(result.Error.TryGetValue(TaperOutline.FaceValue, out var index));
        Assert.Equal(1, index);
    }

    // ---- The K3e review's cases (its probe, rerun under rule C) ----

    // A closed cubic B-spline through the points, its seam halfway between the last and the first (the review's)
    private static Face ClosedSpline(params (double X, double Y)[] points)
    {
        var (first, last) = (points[0], points[^1]);
        var middle = P((first.X + last.X) / 2, (first.Y + last.Y) / 2);
        var poles = new List<Point3D> { middle };
        poles.AddRange(points.Select(q => P(q.X, q.Y)));
        poles.Add(middle);
        var spans = poles.Count - 3;
        var knots = new List<double> { 0, 0, 0 };
        for (int k = 0; k <= spans; k++)
            knots.Add(k);
        knots.AddRange([spans, spans, spans]);
        return global::Kerf.Construction.ShapeFactory.FromWire(global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([new BSpline(poles, knots, 3).Edge]).Value).Value;
    }

    private static Face RoundHole(double cx, double cy, double r) => ClosedSpline((cx + r, cy), (cx, cy + r), (cx - r, cy), (cx, cy - r));

    // 120 cubic Béziers round a circle of radius 10, each bulging out (or in) a little, meeting at slight corners
    private static Face Scalloped(int n, double bulge)
    {
        var edges = new List<Edge>();
        for (int k = 0; k < n; k++)
        {
            double a0 = 2 * Math.PI * k / n, a1 = 2 * Math.PI * (k + 1) / n, am = (a0 + a1) / 2;
            var (p0, p3) = (P(10 * Math.Cos(a0), 10 * Math.Sin(a0)), P(10 * Math.Cos(a1), 10 * Math.Sin(a1)));
            var (ox, oy) = (bulge * Math.Cos(am), bulge * Math.Sin(am));
            var p1 = P(p0.X + (p3.X - p0.X) / 3 + ox, p0.Y + (p3.Y - p0.Y) / 3 + oy);
            var p2 = P(p0.X + 2 * (p3.X - p0.X) / 3 + ox, p0.Y + 2 * (p3.Y - p0.Y) / 3 + oy);
            edges.Add(new Bezier(p0, p1, p2, p3).Edge);
        }
        return global::Kerf.Construction.ShapeFactory.FromWire(global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder(edges).Value).Value;
    }

    private static Face ReviewProfile(string name) => name switch
    {
        // A sharp spike between two Béziers, its tip about 1°
        "spike" => global::Kerf.Construction.ShapeFactory.FromWire(global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([new Bezier(P(-5, 0), P(-2, 3), P(-0.05, 8), P(0, 10)).Edge,
                                        new Bezier(P(0, 10), P(0.05, 8), P(2, 3), P(5, 0)).Edge, global::Kerf.Construction.ShapeFactory.Line(P(5, 0), P(-5, 0)).Value]).Value).Value,
        "scallops" => Scalloped(120, 0.05),
        "scallops in" => Scalloped(120, -0.05),
        // Two free-form holes 1 apart, one 0.5 from the outer wall, a small one, and an o 0.3 from the wall
        "two holes" => global::Kerf.Construction.ShapeFactory.WithHoles(global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-40 * 0.5, 40 * 0.5), new Interval(-20 * 0.5, 20 * 0.5)), checkResult: true).Value, [RoundHole(-4, 0, 3).OuterWire().Value.Reversed(), RoundHole(4, 0, 3).OuterWire().Value.Reversed()]).Value,
        "hole by wall" => global::Kerf.Construction.ShapeFactory.WithHoles(global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-40 * 0.5, 40 * 0.5), new Interval(-20 * 0.5, 20 * 0.5)), checkResult: true).Value, [RoundHole(16, 0, 3).OuterWire().Value.Reversed()]).Value,
        "small hole" => global::Kerf.Construction.ShapeFactory.WithHoles(global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-40 * 0.5, 40 * 0.5), new Interval(-20 * 0.5, 20 * 0.5)), checkResult: true).Value, [RoundHole(0, 0, 0.5).OuterWire().Value.Reversed()]).Value,
        "letter hole by wall" => LetterHoleByWall(),
        // A line meeting, 1e-4 rad off tangent, a Bézier whose radius by the corner (0.1) is less than the move
        "tight near-tangent" => global::Kerf.Construction.ShapeFactory.FromWire(global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Line(P(-10, 0), P(0, 0)).Value,
                                                     new Bezier(P(0, 0), P(0.1, 0.1 * Math.Tan(1e-4)), P(0.2, 0.15), P(10, 10)).Edge,
                                                     global::Kerf.Construction.ShapeFactory.Line(P(10, 10), P(-10, 10)).Value, global::Kerf.Construction.ShapeFactory.Line(P(-10, 10), P(-10, 0)).Value]).Value).Value,
        // A Bézier meeting a line at a reflex corner, its run-on reaching across a notch 0.6 wide
        "notch" => global::Kerf.Construction.ShapeFactory.FromWire(global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Line(P(-10, -10), P(10, -10)).Value, global::Kerf.Construction.ShapeFactory.Line(P(10, -10), P(10, 10)).Value, global::Kerf.Construction.ShapeFactory.Line(P(10, 10), P(0.3, 10)).Value,
                                        new Bezier(P(0.3, 10), P(0.3, 5), P(0.2, 1), P(0, 0)).Edge, new Bezier(P(0, 0), P(-0.2, 1), P(-0.3, 5), P(-0.3, 10)).Edge,
                                        global::Kerf.Construction.ShapeFactory.Line(P(-0.3, 10), P(-10, 10)).Value, global::Kerf.Construction.ShapeFactory.Line(P(-10, 10), P(-10, -10)).Value]).Value).Value,
        // A letter at size 1000, for the outline's allowances relative to size
        "large e" => Letter("e", 1000),
        _ => Letter(name),
    };

    private static Face LetterHoleByWall()
    {
        var o = Letter("o").OuterWire().Value;
        var (c, box) = (o.Center(), o.Bounds().Value);
        return global::Kerf.Construction.ShapeFactory.WithHoles(global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-20 * 0.5, 20 * 0.5), new Interval(-20 * 0.5, 20 * 0.5)), checkResult: true).Value, [o.Moved(Placement.At(new Point3D(10 - 0.3 - box.Maximum.X, -c.Y, 0))).Reversed()]).Value;
    }

    [Theory]
    [InlineData("A", 20, 1)]
    [InlineData("B", -20, 1)]
    [InlineData("8", 30, 1)]
    [InlineData("k", -20, 1)]
    [InlineData("spike", 1, 1)]
    [InlineData("spike", 5, 1)]
    [InlineData("scallops in", 20, 4)]
    [InlineData("two holes", 10, 4)]
    [InlineData("two holes", -10, 4)]
    [InlineData("hole by wall", -10, 4)]
    [InlineData("small hole", 10, 4)]
    [InlineData("letter hole by wall", 10, 1)]
    [InlineData("letter hole by wall", -10, 1)]
    [InlineData("tight near-tangent", -5, 4)]
    [InlineData("notch", 10, 2)]
    [InlineData("notch", 30, 2)]
    [InlineData("large e", 1, 100)]
    public void The_reviews_cases_that_keep_their_shape_are_ruled_clean(string profile, double taper, double length)
    {
        // Each within 1e-7 mm of its taper by the referee, and its volume the taper's. The tight near-tangent one was
        // refused taper-inexact before the referee followed a corner from its vertex (its scan took a crossing of the
        // Bézier's run-on circle, radius 0.1, with the line's offset that no move reaches)
        TaperRuledTests.Ruled(ReviewProfile(profile), length, taper, 8e-8);
    }

    [Theory]
    [InlineData("B", 20, 1, 0.0420329)]
    [InlineData("&", -20, 1, 0.333424)]
    [InlineData("spike", -1, 1, 0.00102788)]
    [InlineData("spike", -5, 1, 0.00102788)]
    [InlineData("scallops", 20, 4, 0.77114)]
    public void The_reviews_cases_whose_run_ons_part_are_refused_at_the_same_move(string profile, double taper, double length, double moved)
    {
        // Where two run-ons part is a distance moved, whatever the taper and the length: the spike's tip (about 1°,
        // widened) parts at the same move at 1° and at 5°, and the scallops' corners, drawn in, open and part as the
        // peanut's neck does. (The moves are Kerf's own, held here; the letters' test above works one out by hand)
        var result = Tapered(ReviewProfile(profile), length, taper);
        Assert.False(result.IsSuccess, "the taper was built");
        Assert.Equal(ModelingDiagnostics.TaperCornerGap, result.Error!.Code);
        Assert.True(result.Error.TryGetValue(DiagnosticValue.Bound, out var bound));
        Assert.Equal(moved, bound * Math.Tan(Math.Abs(taper) * Math.PI / 180), 1e-5 * moved);
    }

    [Theory]
    [InlineData("A", 30, 1)]
    [InlineData("@", -20, 1)]
    [InlineData("small hole", -10, 4)]
    [InlineData("tight near-tangent", 5, 4)]
    [InlineData("notch", -10, 2)]
    public void The_reviews_cases_that_change_shape_are_refused_so(string profile, double taper, double length)
    {
        var result = Tapered(ReviewProfile(profile), length, taper);
        Assert.False(result.IsSuccess, "the taper was built");
        Assert.Equal(ModelingDiagnostics.TaperChangesShape, result.Error!.Code);
        Assert.True(result.Error.TryGetValue(DiagnosticValue.Bound, out var bound));
        Assert.InRange(bound, 0, length);
    }

    [Fact]
    public void A_q_whose_line_meets_a_tight_curve_is_measured_to_its_true_corner()
    {
        // Liberation Sans's q drawn in 1° over 1: at (1.29639, 2.04834) a line meets a Bézier whose end's radius is
        // 0.0094, which the referee's scan once measured to a crossing of that end's run-on circle with the line's offset,
        // reading the right solid 0.00351 mm off and warning taper-approximate; followed from the vertex, it is ruled clean
        TaperRuledTests.Ruled(Letter("q"), 1, 1, 8e-8);
        TaperRuledTests.Ruled(Letter("q"), 1, 0.5, 8e-8);
    }

    [Fact]
    public void A_letters_run_on_is_fitted_within_the_near_curves_tolerance()
    {
        // Liberation Sans's e at size 10 widened 20° over 1: the run-on of its free-form sides, a circle, was fitted in
        // spans 1.09e-9 mm off where the near curve is held to 1e-9 mm, refused taper-not-offset; the spans are now halved
        // until each is within a quarter of it
        TaperRuledTests.Ruled(Letter("e"), 1, -20, 8e-8);
    }

    // ---- A corner's solve that fails where its sides still meet, and neighbours meeting beside their corner ----

    [Fact]
    public void A_corner_whose_crossing_cant_be_solved_where_its_sides_still_meet_is_said_as_kerfs_failure()
    {
        // No outline probed makes the corner's solve fail where its offsets still meet (Newton's method, its step halved
        // thirty times, settles wherever a crossing lies near the one before), so the failure is forced, past halfway, at
        // the run-on square's first corner, which its sides' offsets go on meeting at. It must not be said as the corner's
        // sides parting (taper-corner-unmet, with an early bound) nor as a change of shape: Kerf couldn't follow the outline
        var face = global::Kerf.Construction.ShapeFactory.FromWire(global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Line(P(-10, 10), P(-10, 0)).Value, global::Kerf.Construction.ShapeFactory.Line(P(-10, 0), P(0, 0)).Value,
                                        new Bezier(P(0, 0), P(6, 2), P(10, 6), P(10, 10)).Edge, global::Kerf.Construction.ShapeFactory.Line(P(10, 10), P(-10, 10)).Value]).Value).Value;
        var far = 4 * Math.Tan(10 * Math.PI / 180);
        TaperOutline.UnsolvedForTests.Value = (k, s) => k == 1 && Math.Abs(s) > far / 2;
        Result<Part> result;
        try
        {
            result = Tapered(face, 4, -10);
        }
        finally
        {
            TaperOutline.UnsolvedForTests.Value = null;
        }
        Assert.False(result.IsSuccess, "the taper was built");
        Assert.Equal(ModelingDiagnostics.TaperNotOffset, result.Error!.Code);
        Assert.Matches(@"Kerf couldn't follow the outline at the corner at \((-?[0-9.E-]+), 0, 0\) of face 0's outline, 2 along", result.Error.Message);
        Assert.Contains("though they still meet there", result.Error.Message);
        Assert.False(result.Error.TryGetValue(DiagnosticValue.Bound, out _));
        // and unforced, the same taper is ruled clean
        TaperRuledTests.Ruled(face, 4, -10, 8e-8);
    }

    [Fact]
    public void Neighbours_meeting_beside_their_corner_on_a_large_part_are_a_change_of_shape()
    {
        // A strip a metre long and 0.02 thick, its right end a line meeting a Bézier that rises at 60° and turns back to
        // hover over the line, 0.00222 above it at its lowest, 0.049 from the corner, before rising to the strip's top.
        // Drawn in, the Bézier's offset comes down onto the line's: they meet where each has moved half the lowest
        // height, worked out here on the Bézier by golden sections, before its tightest turn (radius 0.0016) folds. The
        // neighbours' corner was once allowed a ten-thousandth of the part's size, 0.1 mm here, inside which this
        // meeting 0.049 from it fell
        var hover = new[] { P(0, 0), P(0.006, 0.0104), P(-0.02, 0.0005), P(-0.06, 0.0025) };
        var face = global::Kerf.Construction.ShapeFactory.FromWire(global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Line(P(-1000, 0), P(0, 0)).Value, new Bezier(hover[0], hover[1], hover[2], hover[3]).Edge,
                                        new Bezier(P(-0.06, 0.0025), P(-0.08, 0.003), P(-0.12, 0.02), P(-0.15, 0.02)).Edge,
                                        global::Kerf.Construction.ShapeFactory.Line(P(-0.15, 0.02), P(-1000, 0.02)).Value, global::Kerf.Construction.ShapeFactory.Line(P(-1000, 0.02), P(-1000, 0)).Value]).Value).Value;
        double Height(double t)
        {
            var m = 1 - t;
            return m * m * m * hover[0].Y + 3 * m * m * t * hover[1].Y + 3 * m * t * t * hover[2].Y + t * t * t * hover[3].Y;
        }
        double lo = 0.3, hi = 1;
        for (int k = 0; k < 200; k++)
        {
            var (m1, m2) = (lo + (hi - lo) * 0.381966, lo + (hi - lo) * 0.618034);
            if (Height(m1) < Height(m2)) hi = m2; else lo = m1;
        }
        var lowest = Height((lo + hi) / 2);
        Assert.InRange(lowest, 0.00222, 0.00223);
        var result = Tapered(face, 0.05, 10);
        Assert.False(result.IsSuccess, "the taper was built");
        Assert.Equal(ModelingDiagnostics.TaperChangesShape, result.Error!.Code);
        Assert.True(result.Error.Message.Contains("meets itself"), result.Error.Message);
        Assert.True(result.Error.TryGetValue(DiagnosticValue.Bound, out var bound));
        // (a meeting is the two within 1e-10 of the part's size, here 1e-7 mm, so it is found that much short, halved)
        var slope = Math.Tan(10 * Math.PI / 180);
        Assert.InRange(lowest / 2 / slope - bound, 0, 1e-10 * 1000.2 / (2 * slope) + 1e-12);
    }
}
