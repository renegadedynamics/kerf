// Thin extrusions (lane PFA, decisions 4021 and 4022): walls along open and closed profiles, against areas worked by hand. A curve's
// parallel band at t on one side has area t L - t^2 (turning) / 2 on the side it turns to, + on the other, with sharp corners' own terms
using static Kerf.Modeling.Operations;
using static Kerf.Modeling.Tests.Operations.PartFeatureWorlds;

namespace Kerf.Modeling.Tests.Operations;

using Kerf.Modeling;

public class ThinExtrudeTests
{
    private static Point3D P(double x, double y) => new(x, y, 0);

    private static ModelExtrudeOptions Thin(ThinWall wall) => new() { Thin = wall };

    [Theory, MemberData(nameof(Names), MemberType = typeof(PartFeatureWorlds))]
    public void A_rectangles_wall_lies_where_it_is_asked_for(string world)
    {
        var (s, at) = Of(world);
        var v = s * s * s;
        foreach (IShape profile in new IShape[]
                 {
                     at * new Rectangle(40 * s, 30 * s),
                     at * new Polyline([P(0, 0), P(40 * s, 0), P(40 * s, 30 * s), P(0, 30 * s)], close: true),
                     at * new Polyline([P(0, 0), P(0, 30 * s), P(40 * s, 30 * s), P(40 * s, 0)], close: true),   // the other way round
                 })
        {
            var inside = Made(Extrude(profile, 5 * s, Thin(ThinWall.Inside(2 * s))), 5 * (1200 - 36 * 26) * v);
            Assert.Equal(AssuranceClass.Exact, inside.Assurance.StepClass);
            Assert.Equal(10, inside.Faces().Count);
            Made(Extrude(profile, 5 * s, Thin(ThinWall.Outside(2 * s))), 5 * (44 * 34 - 1200) * v);
            Made(Extrude(profile, 5 * s, Thin(ThinWall.Centered(2 * s))), 5 * (42 * 32 - 38 * 28) * v);
            Made(Extrude(profile, 5 * s, Thin(ThinWall.TwoSided(3 * s, 1 * s))), 5 * (42 * 32 - 34 * 24) * v);
            Made(Extrude(profile, 5 * s, Thin(ThinWall.Outside(2 * s) with { Join = JoinKind.Arc })), 5 * (140 * 2 + 4 * Math.PI) * v);
        }
    }

    [Theory, MemberData(nameof(Names), MemberType = typeof(PartFeatureWorlds))]
    public void An_open_lines_wall_ends_square(string world)
    {
        var (s, at) = Of(world);
        var v = s * s * s;
        // 40 along, then 30 up: a left turn of 90 degrees, so inside is the left
        IShape line = at * new Polyline([P(0, 0), P(40 * s, 0), P(40 * s, 30 * s)]);
        Made(Extrude(line, 5 * s, Thin(ThinWall.Inside(2 * s))), 5 * (140 - 4) * v);
        Made(Extrude(line, 5 * s, Thin(ThinWall.Outside(2 * s))), 5 * (140 + 4) * v);
        var centered = Made(Extrude(line, 5 * s, Thin(ThinWall.Centered(2 * s))), 5 * 140 * v);
        Assert.Equal(8, centered.Faces().Count);
        Made(Extrude(line, 5 * s, Thin(ThinWall.TwoSided(1 * s, 3 * s))), 5 * (70 * 4 - 1 + 9) * v);
        Made(Extrude(line, 5 * s, Thin(ThinWall.Outside(2 * s) with { Join = JoinKind.Arc })), 5 * (140 + Math.PI) * v);
    }

    [Theory, MemberData(nameof(Names), MemberType = typeof(PartFeatureWorlds))]
    public void Circles_and_arcs(string world)
    {
        var (s, at) = Of(world);
        var v = s * s * s;
        Made(Extrude(at * new Circle(10 * s), 5 * s, Thin(ThinWall.TwoSided(2 * s, 1 * s))), 5 * Math.PI * (121 - 64) * v);
        Made(Extrude(at * new CenterArc(P(0, 0), 10 * s, Angle.Zero, Angle.FromDegrees(120)), 5 * s, Thin(ThinWall.Inside(2 * s))), 5 * Math.PI / 3 * (100 - 64) * v);
        Made(Extrude(at * new CenterArc(P(0, 0), 10 * s, Angle.Zero, Angle.FromDegrees(120)), 5 * s, Thin(ThinWall.Outside(2 * s))), 5 * Math.PI / 3 * (144 - 100) * v);
        Made(Extrude(at * new CenterArc(P(0, 0), 10 * s, Angle.FromDegrees(30), Angle.FromDegrees(300)), 5 * s, Thin(ThinWall.Centered(2 * s))), 5 * 5 * Math.PI / 6 * (121 - 81) * v);
    }

    [Theory, MemberData(nameof(Names), MemberType = typeof(PartFeatureWorlds))]
    public void A_sharp_corner_of_a_free_curve_carries_it_on_along_its_tangent(string world)
    {
        var (s, at) = Of(world);
        var spline = new Spline([P(0, 0), P(10 * s, 6 * s), P(22 * s, -3 * s), P(35 * s, 4 * s)]).Edges()[0];
        var (t0, t1) = (spline.TangentAt(0.0), spline.TangentAt(1.0));
        var bends = Math.Atan2(t0.Cross(t1).Z, t0.Dot(t1));
        foreach (var to in new[] { P(35 * s, 20 * s), P(35 * s, -20 * s), P(50 * s, 30 * s) })
        {
            var line = new Line(P(35 * s, 4 * s), to).Edges()[0];
            var way = line.TangentAt(0.5);
            var corner = Math.Tan(Math.Atan2(t1.Cross(way).Z, t1.Dot(way)) / 2);
            var length = spline.Length + line.Length;
            IShape run = at * new Curve(new Shape[] { spline, line });
            // To the left at d a curve of length L that turns by a sweeps L d - a d^2 / 2, and a corner that turns by c takes tan(c/2) d^2
            // exactly on the side it opens to; on the other the sides are cut where they cross, and the area is summed over chords
            double Band(double left) => Math.Sign(left) != Math.Sign(corner)
                ? length * Math.Abs(left) - Math.Sign(left) * (bends / 2 + corner) * left * left
                : Cut(spline, line, left);
            var near = s < 1 ? 1e-4 : 2e-6;   // a thousandth of the size is fitted no closer than the kernel's resolution
            Made(Extrude(run, 5 * s, Thin(ThinWall.Centered(1 * s))), 5 * s * (Band(0.5 * s) + Band(-0.5 * s)), near);
            Made(Extrude(run, 5 * s, Thin(ThinWall.Outside(1 * s))), 5 * s * Band(-1 * s), near);
            Made(Extrude(run, 5 * s, Thin(ThinWall.Inside(1 * s))), 5 * s * Band(1 * s), near);
        }
    }

    // The band from a curve and the line after it to their parallels at a distance to the left, cut where the parallels cross: its outline
    // in chords, 20000 along the curve
    private static double Cut(Edge curve, Edge line, double left)
    {
        var (corner, way) = (line.PositionAt(0), line.TangentAt(0.5));
        Assert.True(curve.TryGetCurve(out var geometry, out var range));
        double At(double t) => range.Minimum + (range.Maximum - range.Minimum) * t;
        Point3D Beside(double t) => geometry.Evaluate(At(t)) + new Vector3D(0, 0, 1).Cross(geometry.Derivatives(At(t), 1).FirstDerivative).Normalized() * left;
        // How far a point is to the line's left past its parallel
        double Past(double t) => way.Cross(Beside(t) - corner).Z - left;
        var (cut, end) = (1.0, 1.0);
        while (Math.Sign(Past(cut)) == Math.Sign(Past(1)))
            (cut, end) = (cut - 1e-4, cut);
        while (end - cut > 1e-14)
        {
            var middle = (cut + end) / 2;
            if (Math.Sign(Past(middle)) == Math.Sign(Past(1)))
                end = middle;
            else
                cut = middle;
        }
        const int n = 20000;
        List<Point3D> outline = [.. Enumerable.Range(0, n + 1).Select(i => geometry.Evaluate(At(i / (double)n))), line.PositionAt(1),
                                 line.PositionAt(1) + new Vector3D(0, 0, 1).Cross(way) * left, .. Enumerable.Range(0, n + 1).Select(i => Beside(cut * (n - i) / n))];
        var twice = 0.0;
        for (int i = 0; i < outline.Count; i++)
            twice += (outline[i] - corner).Cross(outline[(i + 1) % outline.Count] - corner).Z;
        return Math.Abs(twice) / 2;
    }

    [Fact]
    public void Letters_are_walled_on_either_side()
    {
        foreach (var letter in "KerfOB8&")
        {
            var text = new Text(letter.ToString(), 20);
            foreach (var (wall, side) in new[] { (ThinWall.Inside(0.25), 1), (ThinWall.Outside(0.25), -1) })
            {
                var (sharp, round) = (Extrude(text, 1, Thin(wall)), Extrude(text, 1, Thin(wall with { Join = JoinKind.Arc })));
                Assert.True(sharp.IsSuccess && round.IsSuccess, $"{letter}: {sharp.Error?.Message} {round.Error?.Message}");
                Assert.True(sharp.Value.IsValid && round.Value.IsValid);
                // Each corner opening to the wall's side, turning by a, takes tan(a / 2) d^2 sharp and a / 2 d^2 round
                var corners = 0.0;
                foreach (var face in text.Faces())
                    foreach (var wire in face.InnerWires().Prepend(face.OuterWire().Value))
                    {
                        var edges = wire.OrderedEdges().Value.ToList();
                        for (int k = 0; k < edges.Count; k++)
                            corners += Corner(edges[k], edges[(k + 1) % edges.Count], face, side);
                    }
                Assert.Equal(corners * 0.25 * 0.25, sharp.Value.Volume - round.Value.Volume, 1e-5);
            }
        }

        // tan(a / 2) - a / 2 at a corner of a face's outline that opens to the side (1 the face's own, -1 out of it)
        static double Corner(Edge a, Edge b, Face face, int side)
        {
            var ends = new[] { (a.PositionAt(0), a.TangentAt(0.0) * -1), (a.PositionAt(1), a.TangentAt(1.0)) };
            var starts = new[] { (b.PositionAt(0), b.TangentAt(0.0)), (b.PositionAt(1), b.TangentAt(1.0) * -1) };
            var (at, u, v) = (from e in ends from s in starts orderby e.Item1.DistanceTo(s.Item1) select (e.Item1, e.Item2.Normalized(), s.Item2.Normalized())).First();
            var turn = Math.Atan2(u.Cross(v).Magnitude, u.Dot(v));
            if (turn < 1e-6)
                return 0;
            // Straight on from the first side, a corner opening to the face's own side is still in the face
            var ahead = at + (u - v).Normalized() * 1e-3;
            var opens = ((Shape)face).DistanceTo(ahead) < 1e-9 ? 1 : -1;
            return opens == side ? Math.Tan(turn / 2) - turn / 2 : 0;
        }

        Assert.NotNull(Refused(Extrude(new Text("Kerf", 20), 1, Thin(ThinWall.Inside(3))), ModelingDiagnostics.ThinWallFailed, "builds"));
    }

    [Theory, MemberData(nameof(Names), MemberType = typeof(PartFeatureWorlds))]
    public void A_faces_holes_are_walled_within_the_face(string world)
    {
        var (s, at) = Of(world);
        var plate = at * new Rectangle(40 * s, 30 * s).Subtract(new Circle(5 * s)).Value;
        Made(Extrude(plate, 5 * s, Thin(ThinWall.Inside(2 * s))), 5 * (1200 - 36 * 26 + Math.PI * 24) * s * s * s, solids: 2);
        Made(Extrude(plate, 5 * s, Thin(ThinWall.Outside(2 * s))), 5 * (44 * 34 - 1200 + Math.PI * 16) * s * s * s, solids: 2);
        // 10 between the hole and the sides: walls of 4.9 stay apart, of 5.1 meet
        Made(Extrude(plate, 5 * s, Thin(ThinWall.Inside(4.9 * s))), 5 * (1200 - 30.2 * 20.2 + Math.PI * (9.9 * 9.9 - 25)) * s * s * s, solids: 2);
        var limit = Refused(Extrude(plate, 5 * s, Thin(ThinWall.Inside(5.1 * s))), ModelingDiagnostics.ThinWallFailed, "meet each other");
        Assert.InRange(limit!.Value, 4.98 * s, 5.0001 * s);
    }

    [Fact]
    public void A_wall_that_closes_up_or_meets_itself_is_refused_with_the_one_that_builds()
    {
        // 30 wide: 15 each side closes it
        Made(Extrude(new Rectangle(40, 30), 5, Thin(ThinWall.Inside(14.9))), 5 * (1200 - 10.2 * 0.2));
        Assert.InRange(Refused(Extrude(new Rectangle(40, 30), 5, Thin(ThinWall.Inside(15.1))), ModelingDiagnostics.ThinWallFailed, "builds")!.Value, 14.97, 15.0001);
        // A circle's own radius
        Made(Extrude(new Circle(10), 5, Thin(ThinWall.Inside(9.99))), 5 * Math.PI * (100 - 1e-4));
        Assert.InRange(Refused(Extrude(new Circle(10), 5, Thin(ThinWall.Inside(10))), ModelingDiagnostics.ThinWallFailed)!.Value, 9.98, 10);
        // A U 10 wide inside, its arms 30 long: 5 on the inside fills it, 4.9 doesn't
        IShape u = new Polyline([P(0, 30), P(0, 0), P(10, 0), P(10, 30)]);
        Made(Extrude(u, 1, Thin(ThinWall.Inside(4.9))), 70 * 4.9 - 2 * 4.9 * 4.9);
        Assert.InRange(Refused(Extrude(u, 1, Thin(ThinWall.Inside(5.1))), ModelingDiagnostics.ThinWallFailed, "builds")!.Value, 4.98, 5.0001);
        // Outside there's room for any
        Made(Extrude(u, 1, Thin(ThinWall.Outside(50))), 70 * 50 + 2 * 2500);
    }

    [Fact]
    public void A_hook_whose_end_comes_back_to_its_side_is_refused()
    {
        // The last leg ends 3 above the first: a wall 1.4 each side clears it, 1.6 doesn't, though neither offset crosses itself
        IShape hook = new Polyline([P(0, 0), P(40, 0), P(40, 30), P(20, 30), P(20, 3)]);
        Made(Extrude(hook, 1, Thin(ThinWall.TwoSided(1.4, 1.4))), 2.8 * 117);
        var limit = Refused(Extrude(hook, 1, Thin(ThinWall.TwoSided(3.2, 3.2))), ModelingDiagnostics.ThinWallFailed, "shared between its sides");
        Assert.InRange(limit!.Value, 5.98, 6.0001);
    }

    [Theory]
    [InlineData(300, 1, true)]    // ends 5 off the line
    [InlineData(300, 6.6, true)]     // its end, 5 - h / 2 up at a half thickness h, meets the line's side at h = 10 / 3
    [InlineData(300, 6.7, false)]
    [InlineData(355, 1, false)]   // ends on it
    public void A_loop_that_curls_back_to_its_own_line(double sweep, double thickness, bool builds)
    {
        // A line 20 long, then an arc of radius 10 tangent to it curling back over it
        var arc = new CenterArc(P(20, 10), 10, Angle.FromDegrees(-90), Angle.FromDegrees(sweep));
        IShape curl = new Curve([.. new Line(P(0, 0), P(20, 0)).Edges(), .. arc.Edges()]);
        var made = Extrude(curl, 1, Thin(ThinWall.Centered(thickness)));
        if (builds)
            Made(made, thickness * (20 + 10 * sweep * Math.PI / 180));
        else
            Assert.True(Refused(made, ModelingDiagnostics.ThinWallFailed, "meets itself") < thickness);
    }

    [Fact]
    public void Corners_between_lines_and_arcs()
    {
        // A half disc, radius 10: inside by 2 its straight side moves up 2 and the arc shrinks to 8, meeting where x^2 + 4 = 64
        IShape half = new Curve([.. new Line(P(-10, 0), P(10, 0)).Edges(), .. new CenterArc(P(0, 0), 10, Angle.Zero, Angle.FromDegrees(180)).Edges()]);
        // What a circle of radius r holds above the chord at height c
        static double Above(double r, double c) => r * r * Math.Acos(c / r) - c * Math.Sqrt(r * r - c * c);
        Made(Extrude(half, 5, Thin(ThinWall.Inside(2))), 5 * (50 * Math.PI - Above(8, 2)));
        Made(Extrude(half, 5, Thin(ThinWall.Outside(2))), 5 * (Above(12, -2) - 50 * Math.PI));
        // A rectangle rounded at 2: walled 3 inside, its arcs are used up and the inside is a sharp rectangle
        var rounded = new RectangleRounded(40, 30, 2);
        Made(Extrude(rounded, 5, Thin(ThinWall.Inside(3))), 5 * (1200 - (4 - Math.PI) * 4 - 34 * 24));
        Made(Extrude(rounded, 5, Thin(ThinWall.Inside(1))), 5 * (1200 - (4 - Math.PI) * 4 - (38 * 28 - (4 - Math.PI))));
        Made(Extrude(rounded, 5, Thin(ThinWall.Inside(2))), 5 * (1200 - (4 - Math.PI) * 4 - 36 * 26));
    }

    [Fact]
    public void A_step_shorter_than_the_wall_is_refused_or_right()
    {
        // A Z with a 1 long step: inside a corner the wall eats past the step
        IShape step = new Polyline([P(0, 0), P(20, 0), P(20, 1), P(40, 1)]);
        Made(Extrude(step, 1, Thin(ThinWall.Centered(0.9))), 41 * 0.9);
        var thick = Extrude(step, 1, Thin(ThinWall.Centered(4)));
        if (thick.IsSuccess)
            Assert.Equal(41 * 4, thick.Value.Volume, 6);
        else
            Assert.Equal(ModelingDiagnostics.ThinWallFailed, thick.Error!.Code);
    }

    [Theory, MemberData(nameof(Names), MemberType = typeof(PartFeatureWorlds))]
    public void Fitted_sides_say_how_far_they_stray(string world)
    {
        var (s, at) = Of(world);
        var ellipse = at * new Ellipse(20 * s, 10 * s);
        var length = ellipse.Edges()[0].Length;
        var v = s * s * s;
        // Steiner: a convex curve's band is t L + pi t^2 outside, t L - pi t^2 inside
        var outside = Made(Extrude(ellipse, 5 * s, Thin(ThinWall.Outside(2 * s))), 5 * s * (2 * s * length + 4 * Math.PI * s * s), 1e-5);
        Assert.Equal(AssuranceClass.Measured, outside.Assurance.StepClass);
        Made(Extrude(ellipse, 5 * s, Thin(ThinWall.Inside(2 * s))), 5 * s * (2 * s * length - 4 * Math.PI * s * s), 1e-5);
        // Its tightest radius is b^2/a = 5: at 4.9 the inside is smooth, at 6 it has crossed itself
        Made(Extrude(ellipse, 5 * s, Thin(ThinWall.Inside(4.5 * s))), 5 * s * (4.5 * s * length - 4.5 * 4.5 * Math.PI * s * s), 1e-4);
        var limit = Refused(Extrude(ellipse, 5 * s, Thin(ThinWall.Inside(6 * s))), ModelingDiagnostics.ThinWallFailed);
        Assert.InRange(limit!.Value, 4.5 * s, 5.05 * s);
    }

    [Fact]
    public void A_splines_wall_is_its_length_times_its_thickness()
    {
        // Centered, the turning's terms cancel
        var spline = new Spline([P(0, 0), P(10, 6), P(22, -3), P(35, 4)]);
        var made = Made(Extrude(spline, 5, Thin(ThinWall.Centered(1))), 5 * spline.Edges()[0].Length, 1e-6);
        Assert.Equal(AssuranceClass.Measured, made.Assurance.StepClass);
    }

    [Fact]
    public void Sides_offsets_tapers_and_targets_apply_to_a_wall()
    {
        IShape line = new Polyline([P(-20, 0), P(20, 0)]);
        var both = Made(Extrude(line, 5, Thin(ThinWall.Centered(2)) with { SecondAmount = 3, StartOffset = 1 }), 80 * 8);
        Assert.Equal(-2, both.Vertices().Min(v => v.Point.Z), 9);
        Made(Extrude(line, 5, Thin(ThinWall.Centered(2)) with { BothDirections = true }), 80 * 10);
        // Narrowing 40 x 2 by 0.05 a side at the top: L (wh - (w+h) d + 4 d^2 / 3)
        var d = 5 * Math.Tan(Math.PI / 180);
        Made(Extrude(line, 5, Thin(ThinWall.Centered(2)) with { Taper = Angle.FromDegrees(1) }), 5 * (80 - 42 * d + 4 * d * d / 3), 1e-6);
        Made(Extrude(line, Until.Next, Placement.Translation(0, 0, 20) * new Box(100, 100, 10), Thin(ThinWall.Centered(2)) with { EndOffset = 1 }), 80 * 16);
    }

    [Fact]
    public void Walls_given_together_are_joined_where_they_meet()
    {
        // A cross of two 40 long, 2 thick, given apart; as one shape its curves cross without a joint, so each is walled on its own
        IShape[] cross = [new Line(P(-20, 0), P(20, 0)), new Line(P(0, -20), P(0, 20))];
        Made(Extrude(cross, 5, Thin(ThinWall.Centered(2))), 5 * (160 - 4));
        // A T whose three legs share a joint: which two are one run isn't told
        var tee = Edges3();
        Refused(Extrude(tee, 5, Thin(ThinWall.Centered(2))), ModelingDiagnostics.ThinWallFailed, "3 curves meet");
        static IShape Edges3() => new Curve(new[] { new Line(P(0, 0), P(20, 0)), new Line(P(0, 0), P(-20, 0)), new Line(P(0, 0), P(0, 20)) }.SelectMany(l => l.Edges()).Select(e => (Shape)e));
    }

    // One sketch of faces and open curves: the curves were left out, with nothing said (GitHub issue 277, decision 4188)
    [Theory, MemberData(nameof(Names), MemberType = typeof(PartFeatureWorlds))]
    public void Curves_beside_a_sketchs_faces_are_walled_with_them(string world)
    {
        var (s, at) = Of(world);
        var v = s * s * s;
        Sketch Of2(bool turned, params Shape[] curves) => new([.. new Rectangle(10 * s, 10 * s).Faces().Select(f => turned ? (Shape)(-f) : f), .. curves]);
        Shape Line(double x0, double y0, double x1, double y1) => new Line(P(x0 * s, y0 * s), P(x1 * s, y1 * s)).Edges()[0];
        foreach (var turned in new[] { false, true })
            foreach (var wall in new[] { ThinWall.Inside(s), ThinWall.Outside(s), ThinWall.Centered(s) })
            {
                double ring = wall.InsideThickness == s ? 36 : wall.OutsideThickness == s ? 44 : 40;
                // Apart from the face: one, and two
                Made(Extrude(at * Of2(turned, Line(20, 0, 60, 0)), 10 * s, Thin(wall)), 10 * (ring + 40) * v, solids: 2);
                Made(Extrude(at * Of2(turned, Line(20, 0, 60, 0), Line(20, 9, 60, 9)), 10 * s, Thin(wall)), 10 * (ring + 80) * v, solids: 3);
                // On one side of the face with it, whichever way the face looks
                var box = Extrude(at * Of2(turned, Line(20, 0, 60, 0)), 10 * s, Thin(wall)).Value;
                Assert.Equal(2, box.Solids().Count);
                var up = at.Frame.ZDirection.ToVector() * (turned ? -1 : 1);
                Assert.All(box.Solids(), b => Assert.Equal(5 * s, (b.Center() - at.Frame.Origin).Dot(up), 1e-6 * s));
            }
        // From the middle of a side outwards: the walls are joined where they meet, 0.5 of the line's wall in the ring's
        var joined = Made(Extrude(at * Of2(false, Line(5, 0, 25, 0)), 10 * s, Thin(ThinWall.Centered(s))), 10 * (40 + 20 - 0.5) * v);
        Assert.Single(joined.Solids());
        // A face with a hole: its outlines aren't loose curves
        Made(Extrude(at * (new Rectangle(20 * s, 20 * s) - new Rectangle(8 * s, 8 * s)), 10 * s, Thin(ThinWall.Inside(s))), 10 * (76 + 36) * v, solids: 2);
    }

    [Fact]
    public void Which_way_is_up_must_be_told()
    {
        // A line in space off the plane of its placement, and an outline standing on XZ with no placement of its own
        IShape rising = new Line(new Point3D(0, 0, 0), new Point3D(10, 0, 10));
        Refused(Extrude(rising, 5, Thin(ThinWall.Centered(2))), ModelingDiagnostics.ThinWallFailed, "Direction");
        Made(Extrude(rising, 5, Thin(ThinWall.Centered(2)) with { Direction = new Vector3D(0, 1, 0) }), Math.Sqrt(200) * 10);
        IShape standing = new Polyline([new Point3D(0, 0, 0), new Point3D(10, 0, 0), new Point3D(10, 0, 10)]);
        Refused(Extrude(standing, 5, Thin(ThinWall.Centered(2))), ModelingDiagnostics.ThinWallFailed, "Direction");
        Made(Extrude(standing, 5, Thin(ThinWall.Centered(2)) with { Direction = new Vector3D(0, -1, 0) }), 200);
        Refused(Extrude(standing, 5, Thin(ThinWall.Centered(2)) with { Direction = new Vector3D(1, 0, 0) }), ModelingDiagnostics.ThinWallFailed, "no height");
        // Curves in no plane
        IShape bent = new Polyline([P(0, 0), P(10, 0), new Point3D(10, 10, 0), new Point3D(10, 10, 10)]);
        Refused(Extrude(bent, 5, Thin(ThinWall.Centered(2))), ModelingDiagnostics.NotPlanar);
    }

    [Fact]
    public void Thicknesses_are_positive()
    {
        Assert.ThrowsAny<ArgumentOutOfRangeException>(() => ThinWall.Inside(0));
        Assert.ThrowsAny<ArgumentOutOfRangeException>(() => ThinWall.TwoSided(1, -1));
        Assert.ThrowsAny<ArgumentOutOfRangeException>(() => ThinWall.Centered(double.NaN));
        Assert.Equal((1.5, 1.5, 3.0), (ThinWall.Centered(3).InsideThickness, ThinWall.Centered(3).OutsideThickness, ThinWall.Centered(3).Thickness));
    }

    [Theory, MemberData(nameof(Names), MemberType = typeof(PartFeatureWorlds))]
    public void A_short_tooth_on_a_long_line_is_in_its_plane(string world)
    {
        // 202 long with a tooth 1 high in the middle, which points spaced along it step over
        var (s, at) = Of(world);
        Point3D Q(double x, double y, double z = 0) => new(x * s, y * s, z * s);
        IShape toothed = at * new Polyline([Q(0, 0), Q(100, 0), Q(101, 1), Q(102, 0), Q(202, 0)]);
        var plane = ((Wire)toothed.AsShape().Wires()[0]).CommonPlane();
        Assert.NotNull(plane);
        Assert.Equal(1, Math.Abs(plane.Value.ZDirection.Dot(at.Frame.ZDirection)), 9);
        var length = 200 + 2 * Math.Sqrt(2);
        Made(Extrude(toothed, 5 * s, new ModelExtrudeOptions { Thin = ThinWall.Centered(0.4 * s) }), length * 0.4 * 5 * s * s * s, 1e-6);
        // Placements along it are turned in its plane, and a rib stands on it
        Assert.True(CurvePlacements.ByCount((Wire)toothed.AsShape().Wires()[0], 9).IsSuccess);
        var block = (Part)(at * (Placement.Translation(101 * s, 0, -5 * s) * new Box(220 * s, 20 * s, 4 * s)));
        Made(Rib(block, toothed, -at.Frame.ZDirection.ToVector(), 0.4 * s), (220 * 20 * 4 + length * 0.4 * 3) * s * s * s, 1e-6);
        // One corner out of the plane of the rest by a hundredth
        IShape bent = at * new Polyline([Q(0, 0), Q(100, 0), Q(101, 1, 0.01), Q(102, 0), Q(150, 1), Q(202, 0)]);
        Assert.Null(((Wire)bent.AsShape().Wires()[0]).CommonPlane());
    }

    [Fact]
    public void A_curve_without_a_thin_wall_still_has_nothing_to_extrude() =>
        Refused(Extrude(new Polyline([P(0, 0), P(10, 0), P(10, 10)]), 5), ModelingDiagnostics.NoFaces);
}
