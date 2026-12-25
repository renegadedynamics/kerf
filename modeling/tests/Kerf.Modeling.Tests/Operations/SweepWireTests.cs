// Sweeps along wires and curves, held to what they must be (kernel decisions 3381 to 3387): the section's area times the
// path's length (Pappus) where the section is constant, its centroid on the path and the path without corners or with
// mitered ones; a valid solid; the frame's twist as the report measures it; corners refused unless a rule is chosen, and
// refused where no rule can turn them.
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests;

using Kerf.Modeling;
using Kerf.Healing;

public class SweepWireTests
{
    private static Point3D P(double x, double y, double z = 0) => new(x, y, z);

    public static TheoryData<string, string> Variants()
    {
        var data = new TheoryData<string, string>();
        foreach (var path in new[] { "line", "spline", "helix", "loop", "runs" })
            foreach (var profile in new[] { "circle", "rectangle", "L", "tube" })
                data.Add(path, profile);
        // The L reaches past the centre of this one's tightest bend: refused, below
        foreach (var profile in new[] { "circle", "rectangle", "tube" })
            data.Add("even loop", profile);
        return data;
    }

    private static readonly Point3D[] LoopPoints = [P(20, 0, 0), P(0, 10, 8), P(-20, 0, 3), P(0, -10, -6), P(5, -3, 10)];

    internal static IShape1D Path(string name) => name switch
    {
        "line" => new Line(P(0, 0, 0), P(0, 0, 50)),
        // A 3D spline with an inflection; at half this size its tightest bend (radius 1.34) is too tight for the L, which
        // reaches 1.42 towards it, and is refused (modeling.sweep-too-tight)
        "spline" => new Spline(P(0, 0, 0), P(20, 20, 10), P(40, -20, 20), P(60, 20, 0), P(80, 0, 40)),
        "helix" => new Helix(5, 20, 8),
        // A closed spline loop, out of a plane: its rotation-minimizing frame comes back turned by 44.9°. The kernel's
        // interpolation, on which the figures below were recorded; and Kerf's own, even all round (decision 84507), which
        // bends tighter by its first point (radius 1.06) and comes back turned by 81.3°
        "loop" => KernelSpline.Closed(LoopPoints),
        "even loop" => new Spline(LoopPoints, periodic: true),
        // Straight runs between arcs
        "runs" => new FilletPolyline([P(0, 0), P(30, 0), P(30, 30, 10), P(0, 30, 20), P(0, 0, 30)], 5),
        _ => throw new ArgumentException(name),
    };

    // Each profile's centroid at its origin, so Pappus holds on any path
    internal static (Sketch Profile, double Area) Profile(string name) => name switch
    {
        "circle" => (new Circle(1), Math.PI),
        "rectangle" => (new Rectangle(2, 1), 2),
        "L" => (Placement.Translation(1.0 / 6, 1.0 / 6) * (new Rectangle(2, 2) - Placement.Translation(0.5, 0.5) * new Rectangle(1, 1)), 3),
        "tube" => (new Circle(1) - new Circle(0.6), Math.PI * (1 - 0.36)),
        _ => throw new ArgumentException(name),
    };

    private static double LengthOf(IShape1D path) => path.AsShape().Edges().Sum(e => e.Length);

    [Theory]
    [MemberData(nameof(Variants))]
    public void A_constant_section_holds_its_area_times_the_path_s_length(string pathName, string profileName)
    {
        var path = Path(pathName);
        var (profile, area) = Profile(profileName);
        var swept = Sweep(path.PlacementAt(0) * profile, path);
        Assert.True(swept.IsSuccess, swept.Error?.Message);
        var part = swept.Value.Shape;
        Assert.True(part.IsValid);
        double expected = area * LengthOf(path);
        Assert.True(Math.Abs(part.Volume - expected) <= 1e-4 * expected, $"{pathName} {profileName}: {part.Volume} against {expected}");
        var report = swept.Value.Report;
        Assert.True(report.TightestRatio < 1);
        Assert.Empty(report.Corners);
        if (pathName is "loop" or "even loop")
        {
            // The closing twist spread along the loop: the frame drifts from the rotation-minimizing one by its share
            double twist = pathName == "loop" ? 44.888 : 81.350;
            Assert.Equal(twist, report.ClosingTwist!.Value.Degrees, 0.01);
            Assert.True(report.LargestTwist.Degrees <= twist + 0.012);
        }
        else
        {
            Assert.Null(report.ClosingTwist);
            Assert.True(report.LargestTwist.Degrees < 1e-3, report.ToString());
        }
    }

    [Fact]
    public void An_up_direction_on_a_helix_is_its_frenet_frame()
    {
        var helix = new Helix(5, 20, 8);
        var profile = helix.PlacementAt(0) * new Rectangle(2, 1);
        var up = Sweep(profile, helix, new ModelSweepOptions { Frame = ModelSweepFrame.Up(new Vector3D(0, 0, 1)) }).Value;
        var twisting = Sweep(profile, helix).Value;
        Assert.Equal(2 * helix.Length, up.Shape.Volume, 1e-4 * 2 * helix.Length);
        Assert.Equal(2 * helix.Length, twisting.Shape.Volume, 1e-4 * 2 * helix.Length);
        // Two turns of a helix of pitch 5 and radius 8: the Frenet frame turns by the torsion's integral, 142.5°, against
        // the rotation-minimizing one
        Assert.Equal(142.536, up.Report.LargestTwist.Degrees, 0.05);
    }

    private static Polyline Corner(double degrees)
    {
        double a = degrees * Math.PI / 180;
        return new Polyline(P(0, 0), P(20, 0), P(20 + 20 * Math.Cos(a), 20 * Math.Sin(a)));
    }

    // Review 2 (F1): a miter onto an arc isn't on the bisecting plane, so its edges aren't measured against it (they stated
    // up to 0.074 from it while 1e-13 off their faces). Not R 10 at 1 rad: a long edge along the arc's tube states 1.9e-3
    // while 2e-13 off its faces, as before this lane (overstated, the safe way; a known limit)
    [Theory]
    [InlineData(1.0, 3.0)]
    [InlineData(0.5, 3.0)]
    public void A_miter_onto_an_arc_states_a_tolerance_near_the_fit(double turn, double radius)
    {
        var u = new Vector3D(Math.Sin(turn), Math.Cos(turn), 0);
        var line = new Line(P(20, 0) - 20 * u, P(20, 0));
        var arc = new CenterArc(P(20 - radius, 0), radius, Angle.FromDegrees(0), Angle.FromDegrees(90));
        var made = Sweep(line.PlacementAt(0) * new Rectangle(2, 1), line.Edges().Concat(arc.Edges()), new ModelSweepOptions { Corners = SweepCorners.Mitered });
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(made.Value.Shape.IsValid);
        double worst = ((Kerf.Topology.Shape)made.Value.Shape).SubShapes<Edge>().Max(e => e.Tolerance);
        Assert.True(worst < 1e-3, $"an edge states {worst:G3}");
    }

    [Theory]
    [InlineData(1e-6, 1.1, null)]
    [InlineData(7.5e-5, 1.1, null)]
    [InlineData(2.37e-4, 1.1, 1e-3)]
    // Review 2 (F2): a closed path whose closing join turns below the join tolerance is sewn there without a corner, yet OCCT
    // extended its ends past it as for one: valid by the kernel's check, too large by the section's area times twice the
    // extension, and unorientable once cleaned. Now not extended there, and a clean that would make it invalid isn't kept
    public void A_closed_path_nearly_straight_where_it_closes_is_right(double a, double reach, double? tolerance)
    {
        double w = reach / Math.Sqrt(1.25), h = w / 2;
        Point3D[] pts = [P(20, 0), P(20 + 20 * Math.Cos(a), 20 * Math.Sin(a)), P(20 + 20 * Math.Cos(a), -30), P(0, -30), P(0, 0)];
        double length = Enumerable.Range(0, pts.Length).Sum(i => (pts[(i + 1) % pts.Length] - pts[i]).Magnitude);
        var loop = new Polyline(pts, close: true);
        var made = Sweep(loop.PlacementAt(0) * new Rectangle(w, h), loop, new ModelSweepOptions { Corners = SweepCorners.Mitered, Tolerance = tolerance });
        Assert.True(made.IsSuccess, made.Error?.Message);
        {
            Assert.True(made.Value.Shape.IsValid, $"returned invalid, volume {made.Value.Shape.Volume:R} want {w * h * length:R}, {((Kerf.Topology.Shape)made.Value.Shape).AllSolids()[0].Validate().ToDiagnostic("the sweep").Message}");
            Assert.Equal(w * h * length, made.Value.Shape.Volume, w * h * length * 1e-9);
        }
    }

    [Theory]
    [InlineData(1.0e-4, 0.011)]
    [InlineData(1.02e-4, 0.011)]
    [InlineData(1.05e-4, 0.011)]
    [InlineData(1.1e-4, 0.011)]
    [InlineData(1.2e-4, 0.011)]
    [InlineData(1.5e-4, 0.011)]
    [InlineData(1.0e-4, 0.0011)]
    [InlineData(2e-4, 0.0011)]
    [InlineData(1e-3, 0.0011)]
    [InlineData(1e-2, 0.0011)]
    // Review 2 (F3), a known limit: a section reaching 0.011 or less round a turn just past the join tolerance can't be
    // mitered. The trimming needs the legs extended past the corner by enough that their faces part by well over the
    // intersector's 1e-7 (1e-2 at 1e-4 rad), which is the section's own size, so its sides merge into one vertex, and a
    // smaller extension leaves them "Not connected" (tried: a tenth of the reach). Right or refused loudly
    public void Small_sections_just_past_the_join_tolerance_are_right_or_refused(double a, double reach)
    {
        double w = reach / Math.Sqrt(1.25), h = w / 2;
        var path = new Polyline(P(0, 0), P(20, 0), P(20 + 20 * Math.Cos(a), 20 * Math.Sin(a)));
        var made = Sweep(path.PlacementAt(0) * new Rectangle(w, h), path, new ModelSweepOptions { Corners = SweepCorners.Mitered });
        if (!made.IsSuccess)
        {
            Assert.NotNull(made.Error!.Code.Value);
            return;
        }
        Assert.True(made.Value.Shape.IsValid);
        Assert.Equal(w * h * 40, made.Value.Shape.Volume, w * h * 40 * 1e-9);
    }

    // Review 3 (G1): a line swept round review 2's loop as a shell. The kernel's shell is valid (5 faces, the line's length
    // times the path's); the shell's own clean, unchecked, unified the faces at the near-straight closing join into one
    // invalid face, returned as made. Now cleaned only where that stays valid, else kept as swept, and refused if invalid
    [Theory]
    [InlineData(1e-6)]
    [InlineData(5e-5)]
    [InlineData(0.0)]
    public void A_shell_along_a_path_nearly_straight_where_it_closes_is_valid_and_honest(double a)
    {
        Point3D[] pts = [P(20, 0), P(20 + 20 * Math.Cos(a), 20 * Math.Sin(a)), P(20 + 20 * Math.Cos(a), -30), P(0, -30), P(0, 0)];
        double length = Enumerable.Range(0, pts.Length).Sum(i => (pts[(i + 1) % pts.Length] - pts[i]).Magnitude);
        var loop = new Polyline(pts, close: true);
        var made = Sweep(loop.PlacementAt(0) * new Line(P(-0.5, 0), P(0.5, 0)), loop, new ModelSweepOptions { Corners = SweepCorners.Mitered });
        Assert.True(made.IsSuccess, made.Error?.Message);
        Kerf.Topology.Shape shell = made.Value.Shape;
        Assert.True(shell.IsValid);
        Assert.Equal(length, shell.Area, length * 1e-9);
        var (ratio, where) = Honesty(shell);
        Assert.True(ratio <= 1, where);
    }

    // The kernel's own shell there, before Modeling cleans it: valid, five faces, area the line's length times the path's
    [Theory]
    [InlineData(1e-6)]
    [InlineData(0.0)]
    public void The_kernel_shell_along_that_path_is_valid(double a)
    {
        Point3D[] pts = [P(20, 0), P(20 + 20 * Math.Cos(a), 20 * Math.Sin(a)), P(20 + 20 * Math.Cos(a), -30), P(0, -30), P(0, 0)];
        double length = Enumerable.Range(0, pts.Length).Sum(i => (pts[(i + 1) % pts.Length] - pts[i]).Magnitude);
        var loop = new Polyline(pts, close: true);
        var section = (Kerf.Topology.Shape)(loop.PlacementAt(0) * new Line(P(-0.5, 0), P(0.5, 0)));
        var profile = global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder(section.Edges()).Value;
        var path = global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder(((Kerf.Topology.Shape)loop).Edges()).Value;
        var built = global::Kerf.Construction.Sweeps.Sweep(profile, path, new global::Kerf.Construction.SweepOptions { MakeSolid = false, Transition = global::Kerf.Construction.TransitionMode.RightCorner });
        Assert.True(built.IsSuccess, built.Error?.Message);
        Kerf.Topology.Shape raw = built.Value.Shape;
        Assert.True(raw.IsValid);
        Assert.Equal(5, raw.SubShapes<Face>().Count());
        Assert.Equal(length, raw.Area, length * 1e-9);
    }

    // The worst (distance / stated tolerance) over every edge against each face it bounds (41 samples) and every vertex
    // against each edge and face it bounds (review 2's helper)
    private static (double Ratio, string Where) Honesty(Kerf.Topology.Shape shape)
    {
        double worst = 0;
        string where = "";
        foreach (var face in shape.SubShapes<Face>())
        {
            foreach (var e in face.SubShapes<Edge>())
            {
                if (e.IsDegenerate)
                {
                    continue;
                }
                for (int i = 0; i <= 40; i++)
                {
                    double d = face.DistanceTo(e.PositionAt(i / 40.0));
                    if (d / e.Tolerance > worst)
                    {
                        (worst, where) = (d / e.Tolerance, $"edge tol {e.Tolerance:G3} at {d:G3} from its face");
                    }
                }
                foreach (var v in e.SubShapes<Vertex>())
                {
                    var vp = new Point3D(v.X, v.Y, v.Z);
                    double d = Math.Max(face.DistanceTo(vp), e.DistanceTo(vp));
                    if (d / v.Tolerance > worst)
                    {
                        (worst, where) = (d / v.Tolerance, $"vertex tol {v.Tolerance:G3} at {d:G3} from its edge or face");
                    }
                }
            }
        }
        return (worst, where);
    }

    [Theory]
    [InlineData(30.0)]
    [InlineData(90.0)]
    [InlineData(150.0)]
    [InlineData(0.5)]
    [InlineData(0.1)]
    [InlineData(0.001)]
    public void A_corner_is_refused_by_default_and_mitered_exactly(double degrees)
    {
        var path = Corner(degrees);
        var profile = path.PlacementAt(0) * new Rectangle(2, 1);
        var refused = Sweep(profile, path);
        Assert.Equal(ModelingDiagnostics.SweepCorner, refused.Error!.Code);
        Assert.True(refused.Error.TryGetValue("angle", out double angle));
        Assert.True(refused.Error.TryGetValue("join", out double join));
        Assert.Equal(degrees, angle, degrees * 1e-6);
        Assert.Equal(0, join);

        var mitered = Sweep(profile, path, new ModelSweepOptions { Corners = SweepCorners.Mitered }).Value;
        Assert.True(mitered.Shape.IsValid);
        Assert.Equal(2 * 40, mitered.Shape.Volume, 2 * 40 * 1e-6);
        var corner = Assert.Single(mitered.Report.Corners);
        Assert.Equal(degrees, corner.Angle.Degrees, degrees * 1e-6);
        Assert.Equal(SweepCorners.Mitered, corner.Treatment);
    }

    // A turn just above where the joins count as continuous (1e-4) is a corner to trim. The legs are extended past the
    // corner by a margin of 100 times the tolerance before they're trimmed; at the 1e-5 fit that margin times the angle
    // fell to the intersector's 1e-7, the legs' faces too close to cross, "Not connected", where OCCT's 1e-4 mitered it.
    [Theory]
    [InlineData(1e-4, 2.0, 1.0)]
    [InlineData(1.5e-4, 2.0, 1.0)]
    [InlineData(2e-4, 2.0, 1.0)]
    [InlineData(1e-4, 20.0, 10.0)]
    [InlineData(1.2e-4, 20.0, 10.0)]
    public void A_tiny_turn_between_continuous_and_trimmable_is_mitered(double radians, double w, double h)
    {
        var path = new Polyline(new Point3D(0, 0, 0), new Point3D(20, 0, 0),
            new Point3D(20 + 20 * Math.Cos(radians), 20 * Math.Sin(radians), 0));
        var made = Sweep(path.PlacementAt(0) * new Rectangle(w, h), path,
            new ModelSweepOptions { Corners = SweepCorners.Mitered });
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(made.Value.Shape.IsValid);
        Assert.Equal(w * h * 40, made.Value.Shape.Volume, w * h * 40 * 1e-9);
        AssertMiterEdgesHonest(made.Value.Shape, radians);
    }

    // Each edge on the miter (both ends on the bisecting plane through the corner) states at least its distance from that
    // plane, sampled along it (near 1e-4 rad the trimming's round-off, magnified by 1/angle, puts it 2.5e-7 off).
    private static void AssertMiterEdgesHonest(Shape shape, double radians)
    {
        var corner = new Point3D(20, 0, 0);
        var normal = new Vector3D(1 + Math.Cos(radians), Math.Sin(radians), 0);
        normal /= Math.Sqrt(normal.Dot(normal));
        double Off(Point3D p) => Math.Abs((p - corner).Dot(normal));
        int count = 0;
        foreach (var e in shape.Edges())
        {
            if (Off(e.PositionAt(0)) > 1e-3 || Off(e.PositionAt(1)) > 1e-3)
            {
                continue;
            }
            count++;
            double off = Enumerable.Range(0, 21).Max(i => Off(e.PositionAt(i / 20.0)));
            Assert.True(e.Tolerance >= off, $"A miter edge {off:G3} from the miter plane states {e.Tolerance:G3}");
        }
        Assert.True(count >= 2, $"{count} miter edges"); // the top and bottom faces, coplanar across the turn, are one face
    }

    // Turns from 2e-5 to 1e-3 rad along an open path, through where the joins stop counting as continuous, at sections
    // reaching 0.11, 1.1 and 11 from the path: no refusal band there (OCCT refused some of these), each valid, its volume
    // the section's area times the path's length, its miter edges honest. Smaller sections and closed paths: known limits
    // (Small_sections_just_past_the_join_tolerance_are_right_or_refused, decision 3427).
    [Theory]
    [InlineData(0.11)]
    [InlineData(1.1)]
    [InlineData(11.0)]
    public void Tiny_turns_through_the_join_tolerance_all_build(double reach)
    {
        var bad = new List<string>();
        double w = reach / Math.Sqrt(1.25), h = w / 2;
        for (double a = 2e-5; a <= 1e-3 * 1.0001; a *= 1.05)
        {
            var path = new Polyline(new Point3D(0, 0, 0), new Point3D(20, 0, 0),
                new Point3D(20 + 20 * Math.Cos(a), 20 * Math.Sin(a), 0));
            var made = Sweep(path.PlacementAt(0) * new Rectangle(w, h), path, new ModelSweepOptions { Corners = SweepCorners.Mitered });
            if (!made.IsSuccess || !made.Value.Shape.IsValid)
            {
                bad.Add($"{a:G4}: {made.Error?.Message ?? "invalid"}");
                continue;
            }
            if (Math.Abs(made.Value.Shape.Volume - w * h * 40) > w * h * 40 * 1e-9)
            {
                bad.Add($"{a:G4}: volume {made.Value.Shape.Volume:R}");
            }
            if (made.Value.Report.Corners.Length > 0)
            {
                try { AssertMiterEdgesHonest(made.Value.Shape, a); }
                catch (Exception e) { bad.Add($"{a:G4}: {e.Message}"); }
            }
        }
        Assert.True(bad.Count == 0, string.Join("\n", bad));
    }

    [Theory]
    [InlineData(30.0)]
    [InlineData(90.0)]
    [InlineData(150.0)]
    public void A_round_corner_is_valid_and_loses_only_the_inside_overlap(double degrees)
    {
        var path = Corner(degrees);
        var round = Sweep(path.PlacementAt(0) * new Rectangle(2, 1), path, new ModelSweepOptions { Corners = SweepCorners.Round }).Value;
        Assert.True(round.Shape.IsValid);
        Assert.InRange(round.Shape.Volume, 2 * 40 * 0.9, 2 * 40);
    }

    [Fact]
    public void A_near_reversal_is_too_tight_and_a_reversal_is_refused()
    {
        var near = Corner(179);
        var tight = Sweep(near.PlacementAt(0) * new Rectangle(2, 1), near, new ModelSweepOptions { Corners = SweepCorners.Mitered });
        Assert.Equal(ModelingDiagnostics.SweepCornerTooTight, tight.Error!.Code);
        var back = new Polyline(P(0, 0), P(20, 0), P(10, 0));
        var reversed = Sweep(back.PlacementAt(0) * new Rectangle(2, 1), back, new ModelSweepOptions { Corners = SweepCorners.Round });
        Assert.Equal(ModelingDiagnostics.SweepCorner, reversed.Error!.Code);
    }

    [Fact]
    public void A_closed_square_with_mitered_corners_holds_its_area_times_its_length()
    {
        var square = new Polyline([P(0, 0), P(20, 0), P(20, 20), P(0, 20)], close: true);
        var swept = Sweep(square.PlacementAt(0) * new Circle(1), square, new ModelSweepOptions { Corners = SweepCorners.Mitered }).Value;
        Assert.True(swept.Shape.IsValid);
        Assert.Equal(Math.PI * 80, swept.Shape.Volume, Math.PI * 80 * 1e-6);
        Assert.Equal(4, swept.Report.Corners.Length);
    }

    [Fact]
    public void A_reversed_path_sweeps_from_its_own_start()
    {
        // The path's start and direction are its edges' order as the wire runs (lane W1's note): a reversed edge sweeps
        // from what was its end
        Edge forward = new Spline(P(0, 0, 0), P(10, 10, 5), P(20, -10, 10), P(30, 10, 0)).Edge;
        var backward = (Edge)forward.AsShape().Reversed();
        var profile = Frame3D.At(backward.PositionAt(0), zDirection: backward.TangentAt(0)) * new Circle(1);
        var swept = Sweep(profile, backward).Value.Shape;
        Assert.True(swept.IsValid);
        Assert.Equal(Math.PI * forward.Length, swept.Volume, Math.PI * forward.Length * 1e-4);
    }

    [Theory]
    [InlineData(2.2, true)]
    [InlineData(1.8, false)]
    public void A_spring_whose_coils_cross_is_refused(double pitch, bool clear)
    {
        var helix = new Helix(pitch, 4 * pitch, 5);
        var swept = Sweep(helix.PlacementAt(0) * new Circle(1), helix, new ModelSweepOptions { Frame = ModelSweepFrame.Up(new Vector3D(0, 0, 1)) });
        if (clear)
            Assert.Equal(Math.PI * helix.Length, swept.Value.Shape.Volume, Math.PI * helix.Length * 1e-4);
        else
            Assert.Equal("construction.sweep-folds", swept.Error!.Code.Value);
    }

    // The sweep's surfaces are fitted to 1e-4 of the sections' reach (up to a reach of 1; review 1, M1), so the volume of a
    // section centred on the path, its area times the path's length, holds to 1e-4 of itself at every scale. Below a reach
    // of 1e-2 the fit is held at 1e-6, ten times the least tolerance a shape keeps, and that is said
    [Theory]
    [InlineData("spline", 1e-3)]
    [InlineData("spline", 1e-2)]
    [InlineData("spline", 1.0)]
    [InlineData("spline", 1e3)]
    [InlineData("helix", 1e-3)]
    [InlineData("helix", 1.0)]
    [InlineData("helix", 1e3)]
    public void Tiny_and_huge_sweeps_scale(string kind, double scale)
    {
        Curve path = kind == "spline"
            ? new Spline(P(0, 0, 0), P(10 * scale, 10 * scale, 5 * scale), P(20 * scale, -10 * scale, 10 * scale), P(30 * scale, 10 * scale, 0))
            : new Helix(40 * scale, 80 * scale, 8 * scale);
        Sketch section = kind == "spline" ? path.PlacementAt(0) * new Circle(scale) : path.PlacementAt(0) * new Rectangle(2 * scale, scale);
        double area = kind == "spline" ? Math.PI * scale * scale : 2 * scale * scale;
        var swept = Sweep(section, path);
        Assert.True(swept.IsSuccess, swept.Error?.Message);
        if (scale >= 1e-2)
        {
            // At ×1000 (45 m) the default is 4.5e-3, over the threshold, and said (decision 3700); nothing else
            Assert.Equal(scale >= 1e3, swept.Value.Shape.Warnings.Any(w => w.Code == ModelingDiagnostics.ToleranceLarge));
            Assert.Empty(swept.Value.Shape.Warnings.Where(w => w.Code != ModelingDiagnostics.ToleranceLarge));
        }
        else
            Assert.Equal("geometry.conversion-inexact", Assert.Single(swept.Value.Shape.Warnings).Code.Value);
        double expected = area * LengthOf(path);
        Assert.Equal(expected, swept.Value.Shape.Volume, expected * 1e-4);
    }

    // Below a reach of 1e-2 the fit can't be 1e-4 of it (it is never below 1e-6, ten times the least tolerance a shape keeps):
    // that is said, with the fit and the tolerance wanted
    [Fact]
    public void A_sweep_too_small_to_fit_closely_says_so()
    {
        double scale = 1e-4;
        var path = new Spline(P(0, 0, 0), P(10 * scale, 10 * scale, 5 * scale), P(20 * scale, -10 * scale, 10 * scale), P(30 * scale, 10 * scale, 0));
        var swept = Sweep(path.PlacementAt(0) * new Circle(scale), path);
        Assert.True(swept.IsSuccess, swept.Error?.Message);
        var warning = Assert.Single(swept.Value.Shape.Warnings, w => w.Code.Value == "geometry.conversion-inexact");
        Assert.Equal(1e-6, warning.Values.Single(v => v.Name == "largest").Value, 12);
        // The fit wanted: 1e-5 of the reach of 1e-4 (kernel decision 3427; 1e-4 of it, 1e-8, before), against
        // the least a sweep is fitted to, 1e-6
        Assert.Equal(1e-9, warning.Values.Single(v => v.Name == "tolerance").Value, 1e-11);
    }

    // Review 1, S1: a rib along a semicircle of radius 2 reaching within 0.002 to 0.01 of its centre; its planar and
    // cylindrical faces, made exactly, met at their shared boundary and were found crossing (kernel decision 3391)
    [Theory]
    [InlineData(1.99, 23.855998)]
    [InlineData(1.995, 23.856351)]
    [InlineData(1.998, 23.85645)]
    public void A_rib_reaching_nearly_to_its_arc_s_centre_builds(double reach, double volume)
    {
        var semicircle = new ThreePointArc(P(0, 0, 0), P(2, 2, 0), P(4, 0, 0));
        var rib = Placement.Translation((reach - 0.25) / 2, 0) * new Rectangle(reach + 0.25, 3);
        var swept = Sweep(semicircle.PlacementAt(0) * rib, semicircle);
        Assert.True(swept.IsSuccess, swept.Error?.Message);
        Assert.True(swept.Value.Shape.IsValid);
        Assert.Equal(volume, swept.Value.Shape.Volume, 2e-5);
    }

    // ...and a real crossing, between planar faces (a rectangle) and between cylindrical ones (a disc, and one climbing
    // over its own run 1.25 above it), is still found
    [Theory]
    [InlineData("rectangle")]
    [InlineData("disc")]
    [InlineData("pass-over")]
    public void A_path_crossing_itself_is_still_refused(string kind)
    {
        IShape1D path = kind == "pass-over"
            ? new FilletPolyline([P(0, 0, 0), P(20, 0, 0), P(20, 10, 0), P(10, 10, 0.75), P(10, -5, 1.5)], 2)
            : new FilletPolyline([P(0, 0, 0), P(20, 0, 0), P(20, 10, 0), P(5, 10, 0), P(5, -5, 0)], 2);
        Sketch section = kind switch { "rectangle" => new Rectangle(2, 1), "disc" => new Circle(0.8), _ => new Circle(0.95) };
        var swept = Sweep(path.PlacementAt(0) * section, path);
        Assert.Equal("construction.sweep-folds", swept.Error?.Code.Value);
    }

    // Review 1, S2: a square of 0.2 offset from the closed loop spline, which twists along it; the cells of neighbouring
    // faces crossed where the surfaces don't meet (kernel decision 3392)
    [Theory]
    [InlineData(0.3, 4.7159)]
    [InlineData(0.6, 4.6370)]
    [InlineData(0.9, 4.5579)]
    public void An_offset_square_along_the_loop_spline_builds(double offset, double volume)
    {
        var loop = Path("loop");
        var swept = Sweep(loop.PlacementAt(0) * (Placement.Translation(offset, 0) * new Rectangle(0.2, 0.2)), loop);
        Assert.True(swept.IsSuccess, swept.Error?.Message);
        Assert.True(swept.Value.Shape.IsValid);
        Assert.Equal(volume, swept.Value.Shape.Volume, 1e-3);
    }

    // Lane SWX (kernel decision 3688): at the tolerances whose knots made long cells, the square at 0.6 was
    // refused as its sides crossing, which nowhere happens: it builds, the same solid at every tolerance
    [Theory]
    [InlineData(1e-5)]
    [InlineData(7e-6)]
    [InlineData(5e-6)]
    [InlineData(3e-6)]
    [InlineData(2.5e-6)]
    [InlineData(2e-6)]
    [InlineData(1.5e-6)]
    [InlineData(1e-6)]
    [InlineData(1e-7)]
    public void An_offset_square_along_the_loop_spline_builds_at_any_tolerance(double tolerance)
    {
        var loop = Path("loop");
        var swept = Sweep(loop.PlacementAt(0) * (Placement.Translation(0.6, 0) * new Rectangle(0.2, 0.2)), loop, new ModelSweepOptions { Tolerance = tolerance });
        Assert.True(swept.IsSuccess, swept.Error?.Message);
        Assert.True(swept.Value.Shape.IsValid);
        Assert.Equal(4.636855, swept.Value.Shape.Volume, 1e-5);
    }

    // ...and faces that don't meet, whose coarse cells crossed (a tall rectangle's opposite sides 0.1 apart, a hexagon's
    // sides two apart), and a square at a thousandth of the size whose fitted sides cross 7e-8 beside their shared edge,
    // within its tolerance, which is their join
    [Theory]
    [InlineData("tall", 0.5, 1.0, 1e-4, 3.497397)]
    [InlineData("hexagon", 0.6, 1.0, 1e-4, 4.336885)]
    [InlineData("square", 0.5, 1e-3, null, 4.663197)]
    [InlineData("square", 0.55, 1e-3, null, 4.650026)]
    [InlineData("24-gon", 0.5, 1.0, 1e-4, 5.213913)]
    [InlineData("24-gon", 0.6, 1.0, 1e-4, 5.184460)]
    public void A_thin_offset_section_along_the_loop_spline_builds(string section, double offset, double scale, double? tolerance, double volume)
    {
        var loop = KernelSpline.Closed(LoopPoints.Select(p => P(p.X * scale, p.Y * scale, p.Z * scale)));
        Sketch profile = section switch
        {
            "tall" => new Rectangle(0.1 * scale, 0.3 * scale),
            "hexagon" => new RegularPolygon(0.12 * scale, 6),
            "24-gon" => new RegularPolygon(0.12 * scale, 24),
            _ => new Rectangle(0.2 * scale, 0.2 * scale),
        };
        var swept = Sweep(loop.PlacementAt(0) * (Placement.Translation(offset * scale, 0) * profile), loop, new ModelSweepOptions { Tolerance = tolerance * scale });
        Assert.True(swept.IsSuccess, swept.Error?.Message);
        Assert.True(swept.Value.Shape.IsValid);
        Assert.Equal(volume, swept.Value.Shape.Volume / (scale * scale * scale), 2e-4 * volume);
    }

    // ...while a tube along a helix whose coils (4.975 apart square to it) it reaches across still crosses itself, refused,
    // and one just clear of them builds, its area times its length
    [Theory]
    [InlineData(2.45, false)]
    [InlineData(2.55, true)]
    [InlineData(2.6, true)]
    public void A_tube_along_a_helix_crosses_its_coils_only_where_it_reaches_them(double radius, bool crosses)
    {
        var helix = new Helix(5, 20, 8);
        foreach (double? tolerance in new double?[] { null, 1e-6, 1e-4 })
        {
            var swept = Sweep(helix.PlacementAt(0) * new Circle(radius), helix, new ModelSweepOptions { Tolerance = tolerance });
            if (crosses)
            {
                Assert.Equal("construction.sweep-folds", swept.Error?.Code.Value);
                continue;
            }

            Assert.True(swept.IsSuccess, swept.Error?.Message);
            Assert.True(swept.Value.Shape.IsValid);
            double expected = Math.PI * radius * radius * LengthOf(helix);
            Assert.Equal(expected, swept.Value.Shape.Volume, 1e-6 * expected);
        }
    }

    // Lane SWX, review 2 (kernel decision 3688): a tube reaching just into its next coil, 2·(r − 2.48772)
    // deep (6e-5 at 2.48775), is found crossing on its own surface, not only by the path's clearance (SweepCrossing): the
    // projections between the coils stall halfway across the overlap, and the surface is followed to where it passes to
    // the other side
    [Theory]
    [InlineData(2.48775)]
    [InlineData(2.4878)]
    [InlineData(2.4885)]
    public void A_tube_just_reaching_its_next_coil_is_found_crossing_its_own_surface(double radius)
    {
        var helix = new Helix(5, 20, 8);
        foreach (double? tolerance in new double?[] { null, 1e-6, 1e-4 })
        {
            var swept = Sweep(helix.PlacementAt(0) * new Circle(radius), helix, new ModelSweepOptions { Tolerance = tolerance });
            Assert.Equal("construction.sweep-folds", swept.Error?.Code.Value);
            Assert.Contains("face 1 crosses itself", swept.Error!.Message, StringComparison.Ordinal);
        }
    }

    // ...and the kernel's loft through circles along the helix, which has no path to prove clear: 1.9e-3 into the next
    // coil is refused, as before the confirmation on the surfaces, while 2.45, clear by 0.075, builds. Review 3: between its
    // sections the loft bulges 2.4e-4 towards the next coil, so circles of 2.48762 and 2.4877, clear of it on the ideal
    // tube, overlap it by 3.9e-5 and 2.0e-4 (measured densely), where no grid triangles cross: found by following the band
    // of near contact from where they did; 2.4872 and 2.48758, clear by 8.0e-4 and 4.1e-5 (measured), build
    [Theory]
    [InlineData(2.4885, true)]
    [InlineData(2.4877, true)]
    [InlineData(2.48762, true)]
    [InlineData(2.48758, false)]
    [InlineData(2.4872, false)]
    [InlineData(2.45, false)]
    public void A_loft_through_circles_along_a_helix_reaching_its_next_coil_is_refused(double radius, bool crosses)
    {
        var helix = new Helix(5, 20, 8);
        var sections = Enumerable.Range(0, 33).Select(k =>
        {
            Frame3D frame = helix.PlacementAt(k / 32.0) * Frame3D.XY;
            return global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(frame, radius)).Value]).Value;
        }).ToList();
        var lofted = global::Kerf.Construction.Sweeps.Loft([.. sections], new global::Kerf.Construction.LoftOptions());
        if (crosses)
        {
            Assert.Equal("construction.loft-folds", lofted.Error?.Code.Value);
            return;
        }

        Assert.True(lofted.IsSuccess, lofted.Error?.Message);
        var solid = (Solid)lofted.Value.Shape;
        Assert.True(solid.IsValid);
        double tube = Math.PI * radius * radius * LengthOf(helix);
        Assert.Equal(tube, solid.Volume, 5e-4 * tube);
    }

    // Lane SCX (kernel decision 3610): the loft through 33 circles along the helix is checked alike at every
    // size and place. Its grid followed its knots, and the same loft came out with one, two or three spans around by its
    // place and size; 1e6 from the origin no foot on a surface settled within the coordinates' rounding; there its seam ran
    // along the top of the coils. 2.4885 overlaps the next coil by 1.9e-3 (measured, x1 and 1e6) and is refused
    // everywhere; 2.4872 is clear by 8.0e-4 (x1) and 6.6e-4 (1e6, where the loft is another surface) and builds everywhere
    private static Result<ShapeWithHistory<global::Kerf.Topology.Shape>> HelixLoft(int sections, double radius, double scale, Point3D centre, bool ruled = false)
    {
        var helix = new Helix(5 * scale, 20 * scale, 8 * scale, centre);
        return global::Kerf.Construction.Sweeps.Loft([.. Enumerable.Range(0, sections).Select(k =>
        {
            Frame3D frame = helix.PlacementAt(k / (sections - 1.0)) * Frame3D.XY;
            return global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(frame, radius * scale)).Value]).Value;
        })], new global::Kerf.Construction.LoftOptions { Ruled = ruled });
    }

    [Theory]
    [InlineData(1.0, 0.0, false)]
    [InlineData(1e-3, 0.0, false)]
    [InlineData(1e3, 0.0, false)]
    [InlineData(1.0, 1e4, false)]
    [InlineData(1.0, 1e4, true)]
    [InlineData(1.0, 1e6, false)]
    [InlineData(1.0, 1e6, true)]
    public void A_loft_reaching_its_next_coil_is_refused_at_every_size_and_place(double scale, double far, bool diagonal)
    {
        var centre = diagonal ? new Point3D(far, -far, far) : new Point3D(far, 0, 0);
        Assert.Equal("construction.loft-folds", HelixLoft(33, 2.4885, scale, centre).Error?.Code.Value);
        var clear = HelixLoft(33, 2.4872, scale, centre);
        Assert.True(clear.IsSuccess, clear.Error?.Message);
        Assert.True(((Solid)clear.Value.Shape).IsValid);
    }

    // ...and through 65 circles, where the grid's triangles never crossed: smooth at 2.4885 (overlapping by 1.4e-4 or
    // more), ruled at 2.4885 and 2.4872 (by 2.8e-3 and 2.3e-4, measured: the ruled loft's straight rulings stand out of the
    // tube between its sections), all refused; smooth at 2.4872 builds
    [Fact]
    public void A_loft_through_many_circles_reaching_its_next_coil_is_refused()
    {
        var origin = new Point3D(0, 0, 0);
        Assert.Equal("construction.loft-folds", HelixLoft(65, 2.4885, 1, origin).Error?.Code.Value);
        Assert.Equal("construction.loft-folds", HelixLoft(65, 2.4885, 1, origin, ruled: true).Error?.Code.Value);
        Assert.Equal("construction.loft-folds", HelixLoft(65, 2.4872, 1, origin, ruled: true).Error?.Code.Value);
        var clear = HelixLoft(65, 2.4872, 1, origin);
        Assert.True(clear.IsSuccess, clear.Error?.Message);
    }

    // Two strands of a loft crossing in plan at 30° (k = 0.27), 0.6 apart where they cross: circles 1e-3 wider than that
    // overlap and were built; now refused; 1e-3 narrower builds
    [Theory]
    [InlineData(0.27)]
    [InlineData(0.04)]
    public void A_loft_whose_strands_cross_by_a_thousandth_is_refused(double k)
    {
        Point3D P(double x, double y, double z) => new(x, y, z);
        var path = new Spline([P(-15, -15 * k, 0.3), P(-7.5, -7.5 * k, 0.3), P(0, 0, 0.3), P(7.5, 7.5 * k, 0.3), P(15, 15 * k, 0.3),
            P(24, 8, 0.15), P(28, 0, 0), P(24, -8, -0.15),
            P(15, -15 * k, -0.3), P(7.5, -7.5 * k, -0.3), P(0, 0, -0.3), P(-7.5, 7.5 * k, -0.3), P(-15, 15 * k, -0.3)]);
        Result<ShapeWithHistory<global::Kerf.Topology.Shape>> Loft(double radius) => global::Kerf.Construction.Sweeps.Loft([.. Enumerable.Range(0, 65).Select(i =>
            global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(path.PlacementAt(i / 64.0) * Frame3D.XY, radius)).Value]).Value)]);
        Assert.Equal("construction.loft-folds", Loft(0.3005).Error?.Code.Value);
        var clear = Loft(0.2995);
        Assert.True(clear.IsSuccess, clear.Error?.Message);
    }

    // Lane SFO (kernel decision 3622): a loft through 49 circles along a hairpin whose legs run side by side.
    // Each circle starts on the path's normal, which points from each leg at the other, so the loft's seam runs along the
    // line where its legs touch. The heights of one cell's surface above another's were taken within boxes of parameters
    // that stopped at the seam: no foot settled there, and legs overlapping by 4e-5 of the size (at x1) to 1.5e-4 (at x1e3)
    // built. `clear` is the legs' nominal gap as a share of the size; the loft bulges 5e-5 past its circles where the legs meet,
    // so 1e-5 overlaps by 2.9e-5 to 4.2e-5 (measured along rays across the legs) and 1e-4 is clear by 4.9e-5 to 6.1e-5
    private static Result<ShapeWithHistory<global::Kerf.Topology.Shape>> HairpinLoft(double clear, double scale, Point3D origin, double turn = 0)
    {
        Point3D P(double x, double y) => new(scale * x + origin.X, scale * y + origin.Y, origin.Z);
        var path = new Spline([P(-10, -1), P(-5, -1), P(0, -1), P(6, -5), P(10, 0), P(6, 5), P(0, 1), P(-5, 1), P(-10, 1)]);
        // The legs' least distance apart, over x from -9 to -1
        var along = Enumerable.Range(0, 4001).Select(i => path.PositionAt(i / 4000.0)).Where(p => (p.X - origin.X) / scale is < -1 and > -9).ToList();
        var lower = along.Where(p => p.Y < origin.Y).ToList();
        var upper = along.Where(p => p.Y > origin.Y).ToList();
        double gap = double.MaxValue;
        foreach (Point3D p in lower)
        {
            foreach (Point3D q in upper)
            {
                gap = Math.Min(gap, p.DistanceTo(q));
            }
        }

        double radius = 0.5 * (gap - clear * scale);
        return global::Kerf.Construction.Sweeps.Loft([.. Enumerable.Range(0, 49).Select(i =>
        {
            Frame3D frame = path.PlacementAt(i / 48.0) * Placement.Rotation(z: Angle.FromDegrees(turn)) * Frame3D.XY;
            return global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(frame, radius)).Value]).Value;
        })]);
    }

    [Theory]
    [InlineData(1.0, 0.0, false)]
    [InlineData(30.0, 0.0, false)]
    [InlineData(1e3, 0.0, false)]
    [InlineData(1.0, 1e4, false)]
    [InlineData(1.0, 1e6, true)]
    [InlineData(1e3, 1e6, true)]
    public void A_hairpin_loft_whose_legs_overlap_along_its_seam_is_refused_at_every_size_and_place(double scale, double far, bool diagonal)
    {
        var origin = diagonal ? new Point3D(far, -far, far) : new Point3D(far, 0, 0);
        Assert.Equal("construction.loft-folds", HairpinLoft(1e-5, scale, origin).Error?.Code.Value);
        Assert.Equal("construction.loft-folds", HairpinLoft(-1e-4, scale, origin).Error?.Code.Value);
        var clear = HairpinLoft(1e-4, scale, origin);
        Assert.True(clear.IsSuccess, clear.Error?.Message);
        Assert.True(((Solid)clear.Value.Shape).IsValid);
    }

    // ...and with the circles turned about the path, so the seam is off the line where the legs touch: 1e-5 overlaps by
    // 4.0e-5 to 4.5e-5 of the size and 1e-4 is clear by 4.5e-5 to 5.0e-5 (measured), as with the seam on it
    [Theory]
    [InlineData(1.0, 15.0)]
    [InlineData(1.0, 90.0)]
    [InlineData(1e3, 15.0)]
    [InlineData(1e3, 90.0)]
    public void A_hairpin_loft_whose_legs_overlap_off_its_seam_is_refused(double scale, double turn)
    {
        var origin = new Point3D(0, 0, 0);
        Assert.Equal("construction.loft-folds", HairpinLoft(1e-5, scale, origin, turn).Error?.Code.Value);
        var clear = HairpinLoft(1e-4, scale, origin, turn);
        Assert.True(clear.IsSuccess, clear.Error?.Message);
        Assert.True(((Solid)clear.Value.Shape).IsValid);
    }

    // ...and at a thousandth of the size, where the tolerance policy's 1e-7 is 1e-4 of the size: legs overlapping by
    // 1.05e-6 (nominally 1e-3 of the size) are refused; by 3.7e-8 (nominally clear by 1e-5), within the tolerance, it builds
    [Fact]
    public void A_small_hairpin_loft_is_refused_where_its_legs_overlap_by_more_than_the_tolerance()
    {
        var origin = new Point3D(0, 0, 0);
        Assert.Equal("construction.loft-folds", HairpinLoft(-1e-3, 1e-3, origin).Error?.Code.Value);
        foreach (double within in new[] { 1e-5, 1e-4 })
        {
            var clear = HairpinLoft(within, 1e-3, origin);
            Assert.True(clear.IsSuccess, clear.Error?.Message);
            Assert.True(((Solid)clear.Value.Shape).IsValid);
        }
    }

    // Lane SFO, review 1, F1 (kernel decision 3622): lofts whose last section is their first close in a
    // crease where the path comes round to its start at another angle. The faces meet there in position only, and heights
    // carried on round the crease, as if the surface ran on, told these valid lofts' thickness beside it as an overlap
    private static Result<ShapeWithHistory<global::Kerf.Topology.Shape>> ClosedLoft(IShape1D path, Point3D start, Frame3D first, int sections, double radius, double turn)
    {
        global::Kerf.Topology.Shape Ring(Frame3D frame) => global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(frame, radius)).Value]).Value;
        var rings = Enumerable.Range(0, sections - 1).Select(j => Ring(j == 0
            ? first
            : path.PlacementAt(j / (sections - 1.0)) * Placement.Rotation(z: Angle.FromDegrees(turn)) * Frame3D.XY)).ToList();
        return global::Kerf.Construction.Sweeps.Loft([.. rings, rings[0]]);
    }

    // A loop whose path turns by `corner` at its start, where the section stands across the corner; its faces turn by 163
    // to 180 degrees there. The mesh of each, 360 by 1800 a face, doesn't cross itself
    [Theory]
    [InlineData(1e3, 0.0, 7, 0.280, 0.0, 67.6)]
    [InlineData(1.0, 1e6, 9, 0.410, 0.0, 125.9)]
    [InlineData(1.0, 0.0, 7, 0.470, 0.0, 76.2)]
    public void A_loft_closing_in_a_crease_builds(double scale, double far, int sections, double radius, double turn, double corner)
    {
        Point3D P(double x, double y) => new(scale * x + far, scale * y - far, far);
        double wide = (180 - corner) / 2 * Math.PI / 180;
        var path = new Spline(Enumerable.Range(0, 17).Select(j =>
        {
            double angle = Math.PI - wide + 2 * wide * j / 16, reach = 6 * Math.Sin(Math.PI * j / 16);
            return j is 0 or 16 ? P(6, 0) : P(6 + reach * Math.Cos(angle), reach * Math.Sin(angle));
        }));
        var across = new Frame3D(path.PositionAt(0), new Direction3D(0, 1, 0), new Direction3D(Math.Cos(turn), 0, Math.Sin(turn)));
        var loft = ClosedLoft(path, P(6, 0), across, sections, radius * scale, turn);
        Assert.True(loft.IsSuccess, loft.Error?.Message);
        Assert.True(((Solid)loft.Value.Shape).IsValid);
    }

    // ...and round a longer closed path, two legs 2 apart, the seam across it between two bends
    [Fact]
    public void A_loft_round_a_closed_path_closing_in_a_crease_builds()
    {
        Point3D P(double x, double y) => new(1e3 * x, 1e3 * y, 0);
        var path = new Spline([P(-5, -1), P(0, -1), P(5, -1), P(9, -4), P(13, 0), P(9, 4), P(5, 1), P(0, 1), P(-5, 1), P(-9, 4), P(-13, 0), P(-9, -4)], periodic: true);
        var loft = ClosedLoft(path, P(-5, -1), path.PlacementAt(0) * Placement.Rotation(z: Angle.FromDegrees(135.1)) * Frame3D.XY, 26, 598, 135.1);
        Assert.True(loft.IsSuccess, loft.Error?.Message);
        Assert.True(((Solid)loft.Value.Shape).IsValid);
    }

    // ...while a crease along part of a seam leaves the rest of it as it was: round sections along the hairpin, the first
    // two notched at the seam (the faces turn by up to 110 degrees across it there, by next to nothing further on), whose
    // legs touch along the seam's smooth part, 8 sections on. Overlapping there by 2.5e-5 (measured) the loft is refused;
    // 1.4e-4 less across, clear by 1.1e-4, it builds. Taken as creased all along its seam, the overlapping one built
    [Fact]
    public void A_hairpin_loft_creased_at_one_end_of_its_seam_is_refused_where_its_legs_overlap()
    {
        var path = new Spline([new(-10, -1, 0), new(-5, -1, 0), new(0, -1, 0), new(6, -5, 0), new(10, 0, 0), new(6, 5, 0), new(0, 1, 0), new(-5, 1, 0), new(-10, 1, 0)]);
        Result<ShapeWithHistory<global::Kerf.Topology.Shape>> Notched(double radius) => global::Kerf.Construction.Sweeps.Loft([.. Enumerable.Range(0, 46).Select(j =>
        {
            double slope = j < 2 ? Math.Tan(-37 * Math.PI / 180) : 0, depth = 0.25 * slope / (1 - 0.25 * slope);
            var outline = new Spline(Enumerable.Range(0, 21).Select(i =>
            {
                double share = i % 20 / 20.0, t = 2 * Math.PI * share - 0.8 * Math.Sin(2 * Math.PI * share);
                double reach = radius * (1 + depth * Math.Exp(-4 * Math.Min(t, 2 * Math.PI - t))) / (1 + depth);
                return new Point3D(reach * Math.Cos(t), reach * Math.Sin(t), 0);
            }));
            return (global::Kerf.Topology.Shape)global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([.. ((IShape)(path.PlacementAt(j / 45.0) * outline)).AsShape().Edges()]).Value;
        })]);
        Assert.Equal("construction.loft-folds", Notched(0.664468).Error?.Code.Value);
        var clear = Notched(0.6644);
        Assert.True(clear.IsSuccess, clear.Error?.Message);
        Assert.True(((Solid)clear.Value.Shape).IsValid);
    }

    // Lane SCX, review 1: the loop's thin sweeps 1e6 from the origin, diagonally, where every foot now settles within the
    // coordinates' rounding and the seams' cells are tested: none is refused (five offsets, three tolerances)
    [Theory]
    [InlineData("square")]
    [InlineData("flat")]
    [InlineData("tall")]
    [InlineData("hexagon")]
    [InlineData("triangle")]
    [InlineData("circle")]
    [InlineData("ellipse")]
    public void Thin_sweeps_along_the_loop_far_from_the_origin_build(string profile)
    {
        Point3D F(double x, double y, double z) => new(x + 1e6, y - 1e6, z + 1e6);
        IShape1D loop = new Spline([F(20, 0, 0), F(0, 10, 8), F(-20, 0, 3), F(0, -10, -6), F(5, -3, 10)], periodic: true);
        Sketch section = profile switch
        {
            "square" => new Rectangle(0.2, 0.2),
            "flat" => new Rectangle(0.3, 0.1),
            "tall" => new Rectangle(0.1, 0.3),
            "hexagon" => new RegularPolygon(0.12, 6),
            "triangle" => new RegularPolygon(0.12, 3),
            "circle" => new Circle(0.1),
            _ => new Ellipse(0.15, 0.06),
        };
        foreach (double offset in new[] { 0.5, 0.55, 0.6, 0.65, 0.7 })
        {
            foreach (double? tolerance in new double?[] { null, 1e-6, 1e-4 })
            {
                var swept = Sweep(loop.PlacementAt(0) * (Placement.Translation(offset, 0) * section), loop, new ModelSweepOptions { Tolerance = tolerance });
                Assert.True(swept.IsSuccess, $"offset {offset} tolerance {tolerance}: {swept.Error?.Message}");
                Assert.True(swept.Value.Shape.IsValid);
            }
        }
    }

    // A thin many-sided section along the loop takes minutes to check for crossings; a limit stops it there, promptly
    [Fact]
    public void A_long_crossing_check_stops_at_a_time_limit()
    {
        var loop = Path("loop");
        var watch = System.Diagnostics.Stopwatch.StartNew();
        using (Kerf.Cancellation.Within(TimeSpan.FromSeconds(2)))
        {
            Assert.Throws<TimeLimitExceededException>(() =>
                Sweep(loop.PlacementAt(0) * (Placement.Translation(0.6, 0) * new RegularPolygon(0.05, 64)), loop));
        }

        Assert.True(watch.Elapsed < LoadFactor.Stretched(TimeSpan.FromSeconds(10)), $"took {watch.Elapsed.TotalSeconds:F1} s");
    }

    // The tolerance policy's default (lane TOL2; the review of TOL, F4) landed on a false refusal of the crossing check, which
    // lane SWX fixed (kernel decision 3688): the 0.6 square builds at the default, 4.636855
    [Fact]
    public void The_offset_square_along_the_loop_spline_builds_at_the_default()
    {
        var loop = Path("loop");
        var swept = Sweep(loop.PlacementAt(0) * (Placement.Translation(0.6, 0) * new Rectangle(0.2, 0.2)), loop);
        Assert.True(swept.IsSuccess, swept.Error?.Message);
        Assert.Equal(4.636855, swept.Value.Shape.Volume, 1e-5);
    }

    // Review 1, S3: round the closed 3D pentagon the frame comes back turned by 5.3864°, and its corners can't be cut where
    // the section turns: refused as that, under either rule (kernel decision 3390)
    [Theory]
    [InlineData(SweepCorners.Mitered)]
    [InlineData(SweepCorners.Round)]
    public void A_closed_3d_polygon_whose_frame_comes_back_turned_says_so(SweepCorners corners)
    {
        var pentagon = new Polyline([P(0, 0, 0), P(20, 0, 3), P(26, 15, -2), P(10, 25, 5), P(-6, 14, 0)], close: true);
        var swept = Sweep(pentagon.PlacementAt(0) * new Rectangle(2, 1), pentagon, new ModelSweepOptions { Corners = corners });
        Assert.Equal("construction.sweep-closed-corners-turned", swept.Error?.Code.Value);
        Assert.Equal(5.3864, swept.Error!.Values.Single(v => v.Name == "closing-turn").Value, 4);
    }

    // Review 1, S4: an up direction keeps the section's attitude where the path's slope changes, so on a climbing spline it
    // tilts 47.2° off square, which is reported and said; on a helix about the direction it doesn't tilt
    [Fact]
    public void An_up_direction_on_a_climbing_path_tilts_the_section_and_says_so()
    {
        var climb = new Spline(P(0, 0, 0), P(10, 5, 2), P(20, -5, 8), P(30, 5, 20), P(40, 0, 22));
        var up = new ModelSweepOptions { Frame = ModelSweepFrame.Up(new Vector3D(0, 0, 1)) };
        var swept = Sweep(climb.PlacementAt(0) * new Rectangle(2, 1), climb, up);
        Assert.True(swept.IsSuccess, swept.Error?.Message);
        Assert.Equal(47.187, swept.Value.Report.LargestTilt.Degrees, 0.01);
        var tilted = Assert.Single(swept.Value.Shape.Warnings, w => w.Code.Value == "modeling.sweep-tilted");
        Assert.Equal(swept.Value.Report.LargestTilt.Degrees, tilted.Values.Single(v => v.Name == "degrees").Value, 9);

        var helix = new Helix(5, 20, 8);
        var square = Sweep(helix.PlacementAt(0) * new Rectangle(2, 1), helix, up);
        Assert.True(square.IsSuccess, square.Error?.Message);
        Assert.InRange(square.Value.Report.LargestTilt.Degrees, 0, 1e-6);
        Assert.DoesNotContain(square.Value.Shape.Warnings, w => w.Code.Value == "modeling.sweep-tilted");
    }

    // ...and one the path's tangent reaches, between samples, is refused: an arc in a vertical plane is vertical where it
    // crosses its centre's height
    [Fact]
    public void An_up_direction_the_path_runs_along_between_samples_is_refused()
    {
        var arc = new ThreePointArc(P(0, 0, -3), P(5.3, 0, 0.7), P(1, 0, 4.9));
        var swept = Sweep(arc.PlacementAt(0) * new Circle(0.2), arc, new ModelSweepOptions { Frame = ModelSweepFrame.Up(new Vector3D(0, 0, 1)) });
        Assert.Equal("modeling.sweep-up-along-path", swept.Error?.Code.Value);
        Assert.DoesNotContain("within 0°", swept.Error!.Message, StringComparison.Ordinal);
    }

    // Review 1, S5: the twist is unwrapped as it accumulates, so an up direction on a steep helix reports all 448° of it
    [Fact]
    public void The_largest_twist_is_unwrapped()
    {
        var steep = new Helix(40, 80, 8);
        var swept = Sweep(steep.PlacementAt(0) * new Rectangle(2, 1), steep, new ModelSweepOptions { Frame = ModelSweepFrame.Up(new Vector3D(0, 0, 1)) });
        Assert.True(swept.IsSuccess, swept.Error?.Message);
        Assert.Equal(448.328, swept.Value.Report.LargestTwist.Degrees, 0.01);
    }

    // Review 1, S6: the tightest ratio doesn't depend on the size; the L along the straight runs turned 90° at one size and
    // not another, with the arbitrary normal of the first straight edge (kernel decision 3394)
    [Theory]
    [InlineData(1e-3)]
    [InlineData(1.0)]
    [InlineData(1e3)]
    public void The_tightest_ratio_is_the_same_at_every_size(double scale)
    {
        var runs = new FilletPolyline([P(0, 0), P(30 * scale, 0), P(30 * scale, 30 * scale, 10 * scale), P(0, 30 * scale, 20 * scale), P(0, 0, 30 * scale)], 5 * scale);
        var section = Placement.Translation(scale / 6, scale / 6) * (new Rectangle(2 * scale, 2 * scale) - Placement.Translation(0.5 * scale, 0.5 * scale) * new Rectangle(scale, scale));
        var swept = Sweep(runs.PlacementAt(0) * section, runs);
        Assert.True(swept.IsSuccess, swept.Error?.Message);
        Assert.Equal(0.274768, swept.Value.Report.TightestRatio, 6);
    }

    // A mitered corner where a line meets an arc: OCCT's miter of the curve's tube crosses itself, and the failure says to
    // use round corners or end the curve straight
    [Fact]
    public void A_mitered_corner_meeting_an_arc_says_what_to_do()
    {
        var line = new Line(P(0, 0, 0), P(10, 0, 0));
        var arc = new CenterArc(P(6, 0, 0), 4, Angle.FromDegrees(0), Angle.FromDegrees(90));
        var swept = Sweep(line.PlacementAt(0) * new Circle(1), line.Edges().Concat(arc.Edges()), new ModelSweepOptions { Corners = SweepCorners.Mitered });
        Assert.False(swept.IsSuccess);
        Assert.Contains("use SweepCorners.Round there", swept.Error!.Message, StringComparison.Ordinal);
        Assert.True(Sweep(line.PlacementAt(0) * new Circle(1), line.Edges().Concat(arc.Edges()), new ModelSweepOptions { Corners = SweepCorners.Round }).IsSuccess);
    }

    // Review 2, S1: an up direction on ordinary 3D splines, whose tangents keep 22° to 34° off it, builds: the bounds between
    // the points checked are refined where they are loose, where they had refused even a disc of radius 0.01
    [Theory]
    [InlineData("spline", 0.5)]
    [InlineData("spline", 0.01)]
    [InlineData("loop", 0.1)]
    public void An_up_direction_well_off_a_3d_path_builds(string pathName, double radius)
    {
        var path = Path(pathName);
        var swept = Sweep(path.PlacementAt(0) * new Circle(radius), path, new ModelSweepOptions { Frame = ModelSweepFrame.Up(new Vector3D(0, 0, 1)) });
        Assert.True(swept.IsSuccess, swept.Error?.Message);
        Assert.True(swept.Value.Shape.IsValid);
        Assert.Contains(swept.Value.Shape.Warnings, w => w.Code.Value == "modeling.sweep-tilted");
    }

    // Kerf's own closed spline through the loop's points (decision 84507) bends to a radius of 1.055 beside the first, where the
    // kernel's bends to 1.53 at its tightest: the L, reaching 1.18 towards it, is refused, and at 0.8 of its size builds
    [Fact]
    public void A_section_past_the_even_loops_tightest_bend_is_refused_and_a_smaller_one_builds()
    {
        var loop = Path("even loop");
        var curve = loop.Edges()[0].ToCurve();
        // The bend, measured here from the curve's derivatives
        double tightest = Enumerable.Range(0, 100_001).Min(i =>
        {
            double t = curve.Range.Minimum + (curve.Range.Maximum - curve.Range.Minimum) * i / 100_000;
            var (d1, d2) = (curve.Derivative(t, 1), curve.Derivative(t, 2));
            return Math.Pow(d1.Magnitude, 3) / d1.Cross(d2).Magnitude;
        });
        Assert.Equal(1.05524, tightest, 1e-5);
        var (profile, area) = Profile("L");
        var refused = Sweep(loop.PlacementAt(0) * profile, loop);
        Assert.Equal("modeling.sweep-too-tight", refused.Error?.Code.Value);
        Assert.Contains("of radius 1.05524", refused.Error!.Message, StringComparison.Ordinal);
        var built = Sweep(loop.PlacementAt(0) * profile.Scaled(0.8, P(0, 0, 0)), loop);
        Assert.True(built.IsSuccess, built.Error?.Message);
        double expected = 0.64 * area * LengthOf(loop);
        Assert.Equal(expected, built.Value.Shape.Volume, 1e-4 * expected);
    }

    // ...and it starts down a slope of 42° and climbs one of 68°, so an up direction would turn a section 110° from square to
    // it: refused, however small the section, as the next test's is
    [Fact]
    public void An_up_direction_along_the_even_loop_is_refused()
    {
        var loop = Path("even loop");
        var curve = loop.Edges()[0].ToCurve();
        double Slope(double s) => 90 - curve.Tangent(curve.Range.Minimum + (curve.Range.Maximum - curve.Range.Minimum) * s).AngleTo(new Vector3D(0, 0, 1)).Degrees;
        Assert.InRange(Enumerable.Range(0, 1001).Max(i => Slope(i / 1000.0)) - Slope(0), 110, 111);
        var swept = Sweep(loop.PlacementAt(0) * new Circle(0.1), loop, new ModelSweepOptions { Frame = ModelSweepFrame.Up(new Vector3D(0, 0, 1)) });
        Assert.Equal("modeling.sweep-too-tight", swept.Error?.Code.Value);
        Assert.Contains("couldn't be proved", swept.Error!.Message, StringComparison.Ordinal);
    }

    // ...and one that turns the section past square to the path (99.8° on this loop) is still refused, its bend unproved
    [Fact]
    public void An_up_direction_that_turns_the_section_past_square_is_refused()
    {
        var loop = new Spline([P(15, 0, 0), P(5, 12, 6), P(-10, 8, -4), P(-14, -6, 5), P(2, -13, -3)], periodic: true);
        var swept = Sweep(loop.PlacementAt(0) * new Circle(0.5), loop, new ModelSweepOptions { Frame = ModelSweepFrame.Up(new Vector3D(0.3, 0.2, 1)) });
        Assert.Equal("modeling.sweep-too-tight", swept.Error?.Code.Value);
        Assert.Contains("couldn't be proved", swept.Error!.Message, StringComparison.Ordinal);
    }

    // Review 2: a thin tube round a closed loop has no cap to orient it by; its shell's volume does, where OCCT's ray from
    // infinity turned it inside out
    [Fact]
    public void A_thin_tube_round_a_closed_loop_faces_out()
    {
        var loop = new Spline([P(15, 0, 0), P(5, 12, 6), P(-10, 8, -4), P(-14, -6, 5), P(2, -13, -3)], periodic: true);
        var up = new ModelSweepOptions { Frame = ModelSweepFrame.Up(new Vector3D(0, 0, 1)) };
        var thin = Sweep(loop.PlacementAt(0) * new Circle(0.01), loop, up);
        var thick = Sweep(loop.PlacementAt(0) * new Circle(0.1), loop, up);
        Assert.True(thin.IsSuccess, thin.Error?.Message);
        Assert.True(thick.IsSuccess, thick.Error?.Message);
        Assert.Equal(thick.Value.Shape.Volume / 100, thin.Value.Shape.Volume, 1e-6 * thin.Value.Shape.Volume);
        Assert.True(thin.Value.Shape.Volume > 0);
    }

    // Review 2: a tube along the loop at a thousandth of the size is built as the outer sweep with the hole's as a cavity,
    // without the Boolean that took 12 s there, and holds its area times its length
    [Theory]
    [InlineData(1.0)]
    [InlineData(1e-3)]
    public void A_tube_along_a_loop_is_its_area_times_its_length_at_any_size(double scale)
    {
        var loop = new Spline([P(20 * scale, 0, 0), P(0, 10 * scale, 8 * scale), P(-20 * scale, 0, 3 * scale), P(0, -10 * scale, -6 * scale), P(5 * scale, -3 * scale, 10 * scale)], periodic: true);
        var swept = Sweep(loop.PlacementAt(0) * (new Circle(scale) - new Circle(0.6 * scale)), loop);
        Assert.True(swept.IsSuccess, swept.Error?.Message);
        Assert.True(swept.Value.Shape.IsValid);
        double expected = Math.PI * 0.64 * scale * scale * LengthOf(loop);
        Assert.Equal(expected, swept.Value.Shape.Volume, 1e-4 * expected);
        // Its walls only: the hole's sweep is a cavity that touches nothing
        Assert.Equal(2, swept.Value.Shape.Faces().Count);
    }

    // Review 2: along an open path the holes' caps lie on the outer's, so the ends are rings, one face each
    [Theory]
    [InlineData(1.0)]
    [InlineData(1e-3)]
    public void A_tube_along_an_open_spline_has_ring_ends_at_any_size(double scale)
    {
        var spline = new Spline([P(0, 0, 0), P(20 * scale, 20 * scale, 10 * scale), P(40 * scale, -20 * scale, 20 * scale), P(60 * scale, 20 * scale, 0), P(80 * scale, 0, 40 * scale)]);
        var swept = Sweep(spline.PlacementAt(0) * (new Circle(scale) - new Circle(0.6 * scale)), spline);
        Assert.True(swept.IsSuccess, swept.Error?.Message);
        var shape = swept.Value.Shape;
        Assert.True(shape.IsValid);
        Assert.Equal(4, shape.Faces().Count);
        Assert.Single(shape.Shells());
        Assert.Equal(2, shape.Faces().Count(f => f.GeometryKind == GeometryKind.Plane && f.InnerWires().Count == 1));
        double expected = Math.PI * 0.64 * scale * scale * LengthOf(spline);
        Assert.Equal(expected, shape.Volume, 1e-4 * expected);
    }

    // Review 2: lines and arcs sweep out exact surfaces, so a small sweep of them isn't said to be fitted coarsely
    [Fact]
    public void A_small_sweep_of_exact_surfaces_says_nothing_of_its_fit()
    {
        double scale = 1e-3;
        var runs = new FilletPolyline([P(0, 0), P(30 * scale, 0), P(30 * scale, 30 * scale, 10 * scale), P(0, 30 * scale, 20 * scale), P(0, 0, 30 * scale)], 5 * scale);
        var swept = Sweep(runs.PlacementAt(0) * new Rectangle(2 * scale, scale), runs);
        Assert.True(swept.IsSuccess, swept.Error?.Message);
        Assert.DoesNotContain(swept.Value.Shape.Warnings, w => w.Code.Value == "geometry.conversion-inexact");
        double expected = 2 * scale * scale * runs.Length;
        Assert.Equal(expected, swept.Value.Shape.Volume, 1e-9 * expected);
    }
}
