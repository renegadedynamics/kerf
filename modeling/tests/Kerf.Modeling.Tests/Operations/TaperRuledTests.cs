// K3d: a tapered extrusion's sides ruled exactly, each edge's to its own offset at the far end (decisions 2927 to 2930).
// The figures are K3d's run of the K3c review's sweep: each taper here was warned (taper-approximate) or refused
// (taper-inexact) on 0631170c6, where its sides were lofted, and each is now clean, its sides measured by K3c's referee
// (TaperOutline.Measure) within the figure given, and its volume its taper's within 1e-7 of it.
using Kerf.Modeling.Tests.Topology;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests;

using Kerf.Modeling;

public class TaperRuledTests
{
    private static Point3D P(double x, double y) => new(x, y, 0);

    private static Result<Part> Tapered(Face face, double length, double taper, Vector3D? slant = null) => slant is { } s
        ? Extrude([face], s.Magnitude, new ModelExtrudeOptions { Taper = Angle.FromDegrees(taper), Direction = s })
        : Extrude([face], length, new ModelExtrudeOptions { Taper = Angle.FromDegrees(taper) });

    // The taper built clean, every wire's sides ruled, measured by the referee within `largest` (never past 1e-7), each
    // wire's solid holding its taper's volume within 1e-7 of it, relatively; the measured figures, by wire
    internal static double[] Ruled(Face face, double length, double taper, double largest, Vector3D? slant = null)
    {
        var result = Tapered(face, length, taper, slant);
        Assert.True(result.IsSuccess, result.Error?.Message);
        Assert.DoesNotContain(result.Diagnostics, d => d.Code == ModelingDiagnostics.TaperApproximate);
        Assert.True(result.Value.IsValid);
        var outline = new TaperOutline(face, slant ?? face.NormalAt() * length, taper, flipInner: true);
        var measured = new double[outline.Count];
        for (int i = 0; i < outline.Count; i++)
        {
            var pieces = outline.Ruled(i);
            var (deviation, why) = outline.Measure(i, pieces.Solid, trimmed: true);
            Assert.True(deviation is not null, why);
            measured[i] = deviation!.Value.Largest;
            var (expected, _) = outline.Expected(i);
            Assert.True(Math.Abs(pieces.Solid.Volume - expected) <= 1e-7 * Math.Abs(expected), $"wire {i}: {pieces.Solid.Volume} against {expected}");
        }
        Assert.True(largest < 1e-7);
        Assert.InRange(measured.Max(), 0, Math.Max(1.25 * largest, 1e-12));
        return measured;
    }

    private static Face Letter(string letter, double size = 10) => TaperProfiles.Letters(letter, size)[0];

    // ---- The sweep's named cases, warned on 0631170c6 ----

    [Theory]
    [InlineData("O", 1, 1, 5.97e-8)]
    [InlineData("o", 1, 1, 4.51e-8)]
    [InlineData("0", 1, 1, 4.03e-8)]
    [InlineData("c", 1, 1, 5.61e-8)]
    [InlineData("c", 2, 1, 4.78e-8)]
    [InlineData("J", 1, 1, 4.29e-8)]
    [InlineData("J", 2, 1, 5.1e-8)]
    [InlineData("D", 1, 1, 5.02e-8)]
    [InlineData("D", 0.001, 1, 7.77e-9)]
    [InlineData("D", 0.75, 1, 6.97e-8)]
    public void Letters_warned_as_lofted_are_ruled_clean(string letter, double taper, double length, double largest) =>
        Ruled(Letter(letter), length, taper, largest);

    [Theory]
    [InlineData(1, 5.02e-8)]
    [InlineData(2, 2.79e-8)]
    [InlineData(5, 4.1e-8)]
    public void The_D_at_size_50_is_ruled_clean(double taper, double largest)
    {
        // Its hole's loft was 1.07e-2 off at every taper on 0631170c6
        Ruled(Letter("D", 50), 1, taper, largest);
    }

    [Fact]
    public void Free_form_profiles_warned_as_lofted_are_ruled_clean()
    {
        // The arch at 20° over 4 (its loft 2.15e-2 off and 0.066% of its volume), the blob, the stretched spline, and the
        // spline loop at 5°, 10°, −10° and 15° over 4 (each its loft warned)
        Ruled(TaperProfiles.Arch(), 4, 20, 3.01e-8);
        Assert.Equal(1422.5128, Tapered(TaperProfiles.Arch(), 4, 20).Value.Volume, 4);
        Ruled(TaperProfiles.Blob(), 4, 10, 5.28e-8);
        Ruled(TaperProfiles.Stretched(), 4, 10, 3.67e-8);
        Assert.Equal(928.893, Tapered(TaperProfiles.Stretched(), 4, 10).Value.Volume, 3);
        var loop = TaperProfiles.ClosedSpline((10, 10), (-10, 10), (-10, -10), (10, -10));
        foreach (var (taper, largest) in new[] { (5.0, 5.22e-8), (10.0, 5.37e-8), (-10.0, 5.37e-8), (15.0, 2.78e-8) })
            Ruled(loop, 4, taper, largest);
    }

    // ---- Where a closed spline's seam is ----

    [Fact]
    public void A_closed_spline_tapers_the_same_wherever_its_seam_is()
    {
        // A Swarf review: the 8-point blob drawn by Swarf's sketch is Kerf's blob to 1.07e-14, of the same area, with its
        // seam at (−1.63, 15.84) where Kerf's is at (14.5, −5.5). At 10° over 4 on 0631170c6 one was warned at 2.25e-3 mm
        // and the other refused 9.87 mm off (82.7 against 1714 mm³), its loft twisted. Ruled, each point joins its own
        // offset whatever the parameter, so both, and the seam at the quarters round the curve, are clean and the same
        var blob = TaperProfiles.Blob();
        var reference = Tapered(blob, 4, 10).Value.Volume;
        var swarf = TaperProfiles.FractionAt(blob, P(-1.628084421157837, 15.83824356396993));
        var faces = new[] { swarf, 0.125, 0.25, 0.5, 0.75 }.Select(f => TaperProfiles.WithSeamAt(blob, f)).Prepend(TaperProfiles.SwarfBlob());
        foreach (var face in faces)
        {
            Assert.Equal(blob.Area, face.Area, 9);
            Ruled(face, 4, 10, 6e-8);
            Assert.Equal(reference, Tapered(face, 4, 10).Value.Volume, 1e-7 * reference);
        }
        Assert.Equal(1714.0325, reference, 4);
    }

    // ---- The 23 refused on 0631170c6 as inexact ----

    public static TheoryData<string, double, double, double> FormerRefusals => new()
    {
        { "t", 1, 1, 3.5e-8 }, { "f", 1, 1, 4.01e-8 }, { "P", 1, 1, 6.27e-8 },
        { "t", 0.5, 1, 1.95e-8 }, { "f", 0.5, 1, 4.58e-8 }, { "P", 0.5, 1, 3.39e-8 },
        { "t", 2, 1, 6.77e-8 }, { "f", 2, 1, 2.47e-8 }, { "P", 2, 1, 6.31e-8 },
        { "t", 1, 2, 6.77e-8 }, { "f", 1, 2, 2.47e-8 }, { "P", 1, 2, 6.31e-8 },
        { "P", -20, 1, 6.51e-8 }, { "P", -30, 1, 5.49e-8 }, { "P", -45, 1, 5.5e-8 },
        { "D", -30, 1, 4.29e-8 },
    };

    [Theory]
    [MemberData(nameof(FormerRefusals))]
    public void Letters_refused_as_lofted_are_ruled_clean(string letter, double taper, double length, double largest) =>
        Ruled(Letter(letter), length, taper, largest);

    [Theory]
    [InlineData(5)]
    [InlineData(5.2)]
    [InlineData(5.4)]
    [InlineData(5.5)]
    [InlineData(5.6)]
    [InlineData(5.8)]
    [InlineData(6)]
    public void The_half_disc_widening_60_is_a_cone_and_a_plane(double length)
    {
        // Its draft fails, and its loft was 0.38 to 0.49 mm off and 1% short. Ruled, its sides are the arc's cone and the
        // line's plane, trimmed where they cross in closed form: the referee measures them at 1e-13
        Ruled(TaperProfiles.HalfDisc(), length, -60, 1e-12);
        var part = Tapered(TaperProfiles.HalfDisc(), length, -60).Value;
        Assert.Equal(4, part.Faces().Count);
        Assert.Contains(part.Faces(), f => f.GeometryKind == GeometryKind.Cone);
        // The line's plane and the two caps
        Assert.Equal(3, part.Faces().Count(f => f.GeometryKind == GeometryKind.Plane));
    }

    // ---- Adversarial cases ----

    [Theory]
    [InlineData(1e-7, 4.5e-8)]
    [InlineData(1e-5, 4.5e-8)]
    [InlineData(1e-4, 4.5e-8)]
    [InlineData(1e-3, 1.7e-7)]
    [InlineData(1e-2, 4.6e-8)]
    [InlineData(0.1, 4e-8)]
    public void A_line_meeting_a_Bezier_at_a_nearly_tangent_corner_is_ruled(double theta, double largest)
    {
        // The crossing runs from the vertex as the root of the offset; the heights crowd towards it as the fit needs. At
        // 1e-3 rad the referee's own figure is 1.36e-7 (the spike's too), within the tolerance
        var face = global::Kerf.Construction.ShapeFactory.FromWire(global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Line(P(-10, 0), P(0, 0)).Value, new Bezier(P(0, 0), P(5, 5 * Math.Tan(theta)), P(10, 5), P(10, 10)).Edge,
                                        global::Kerf.Construction.ShapeFactory.Line(P(10, 10), P(-10, 10)).Value, global::Kerf.Construction.ShapeFactory.Line(P(-10, 10), P(-10, 0)).Value]).Value).Value;
        var result = Tapered(face, 4, 5);
        Assert.True(result.IsSuccess);
        Assert.DoesNotContain(result.Diagnostics, d => d.Code == ModelingDiagnostics.TaperApproximate);
        var outline = new TaperOutline(face, new Vector3D(0, 0, 4), 5, true);
        var (deviation, _) = outline.Measure(0, outline.Ruled(0).Solid, trimmed: true);
        Assert.InRange(deviation!.Value.Largest, 0, largest);
    }

    [Theory]
    [InlineData(1e-5, 5)]
    [InlineData(1e-5, -5)]
    [InlineData(1e-3, 5)]
    [InlineData(0.1, -5)]
    public void A_line_meeting_an_arc_at_a_nearly_tangent_corner_is_trimmed_in_closed_form(double theta, double taper)
    {
        Point3D On(double a) => P(-10 * Math.Sin(theta) + 10 * Math.Sin(a + theta), 10 * Math.Cos(theta) - 10 * Math.Cos(a + theta));
        var top = On(Math.PI / 2);
        var face = global::Kerf.Construction.ShapeFactory.FromWire(global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Line(P(-10, 0), P(0, 0)).Value, new ThreePointArc(On(0), On(Math.PI / 4), top).Edge,
                                        global::Kerf.Construction.ShapeFactory.Line(top, P(-10, top.Y)).Value, global::Kerf.Construction.ShapeFactory.Line(P(-10, top.Y), P(-10, 0)).Value]).Value).Value;
        Ruled(face, 4, taper, 6e-8);
    }

    [Theory]
    [InlineData(0.1, 2.73e-8)]
    [InlineData(1, 4.26e-8)]
    public void A_tiny_line_between_two_Beziers_is_ruled(double taper, double largest)
    {
        var face = global::Kerf.Construction.ShapeFactory.FromWire(global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([new Bezier(P(-10, 0), P(-6, 6), P(-3, 8), P(0, 8)).Edge, global::Kerf.Construction.ShapeFactory.Line(P(0, 8), P(0.01, 8)).Value,
                                        new Bezier(P(0.01, 8), P(3.01, 6), P(6.01, 3), P(10.01, 0)).Edge, global::Kerf.Construction.ShapeFactory.Line(P(10.01, 0), P(-10, 0)).Value]).Value).Value;
        Ruled(face, 1, taper, largest);
    }

    // A closed spline through n points round a circle of radius 50, one pushed out: the K3d spike's bumped circles, whose
    // whole offset the kernel's ToBSpline came back 0.2 mm (smooth) and 4.7 mm (sharp) off from, saying nothing
    private static Face Bumped(int n, double bump) =>
        TaperProfiles.ClosedSpline([.. Enumerable.Range(0, n).Select(k => (2 * Math.PI * (k + 0.5) / n, k == 0 ? 50 + bump : 50))
                                                 .Select(a => (a.Item2 * Math.Cos(a.Item1), a.Item2 * Math.Sin(a.Item1)))]);

    [Theory]
    [InlineData(32, 6, 10, 2.71e-8)]
    [InlineData(32, 6, -10, 2.71e-8)]
    [InlineData(64, 4, 5, 5.77e-8)]
    [InlineData(64, 4, -5, 5.77e-8)]
    [InlineData(64, 4, 10, 5.51e-8)]
    public void The_bumped_circles_are_ruled_one_face_to_the_edge(int points, double bump, double taper, double largest)
    {
        var face = Bumped(points, bump);
        Ruled(face, 4, taper, largest);
        // The one closed edge ruled in two halves, each of its spans in its half's one surface, so no face meets itself at
        // a seam (which the kernel's offset can't shell); and the volume Steiner's, which the kernel's offset missed by 2e-6
        // of the area for the sharp bump (decision 2929)
        Assert.Equal(4, Tapered(face, 4, taper).Value.Faces().Count);
    }

    [Theory]
    [InlineData("half disc", 5)]
    [InlineData("half disc", -5)]
    [InlineData("disc", 5)]
    [InlineData("plate with hole", -5)]
    [InlineData("slot", 5)]
    [InlineData("D", 5)]
    [InlineData("loop", -5)]
    public void A_slanted_taper_rules_its_arcs_as_oblique_cones(string name, double taper)
    {
        // Along (1, 0, 4): the draft works only along the profile's normal, so these were lofted (the half disc warned at
        // 1.7e-3 on 0631170c6); an arc's side is now the ruled surface between two circles, exactly
        var face = name switch
        {
            "half disc" => TaperProfiles.HalfDisc(),
            "disc" => global::Kerf.Construction.ShapeFactory.FromWire(global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 5)).Value]).Value).Value,
            "plate with hole" => global::Kerf.Construction.ShapeFactory.WithHoles(global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-20 * 0.5, 20 * 0.5), new Interval(-12 * 0.5, 12 * 0.5)), checkResult: true).Value, [global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 3)).Value]).Value.Reversed()]).Value,
            "slot" => global::Kerf.Construction.ShapeFactory.FromWire(global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Line(P(-10, -2), P(10, -2)).Value, new ThreePointArc(P(10, -2), P(12, 0), P(10, 2)).Edge,
                                           global::Kerf.Construction.ShapeFactory.Line(P(10, 2), P(-10, 2)).Value, new ThreePointArc(P(-10, 2), P(-12, 0), P(-10, -2)).Edge]).Value).Value,
            "D" => Letter("D"),
            _ => TaperProfiles.ClosedSpline((10, 10), (-10, 10), (-10, -10), (10, -10)),
        };
        Ruled(face, 4, taper, 5.5e-8, new Vector3D(1, 0, 4));
    }

    [Fact]
    public void A_free_form_side_carried_on_past_its_end_is_ruled_round_its_circle_of_curvature()
    {
        // Decision 2936, reversing 2928: Liberation Sans's B at 1° over 1 needs its outer outline's free-form sides carried
        // on past corners. They were refused for the ruled build and the kernel couldn't offset the outline for the loft,
        // so the taper failed as taper-not-offset on K3d; each is now carried on round its circle of curvature, and it is
        // ruled clean, narrowing and widening alike
        var b = Letter("B");
        Ruled(b, 1, 1, 6e-8);
        Ruled(b, 1, -1, 3.4e-8);
    }

    [Fact]
    public void A_wire_that_cant_be_ruled_is_lofted_and_the_words_say_why()
    {
        // A loft's figures name it as the loft and why the sides weren't ruled; a ruled wire's never say "loft"
        var outline = new TaperOutline(TaperProfiles.Arch(), new Vector3D(0, 0, 4), 20, true);
        var deviation = new TaperOutline.Deviation(2e-5, 1e-5, 0.5);
        var how = SolidExtensions.TaperHow(outline, 0, false, "a free-form side's offset folds at an end it's carried on past", true, true);
        var lofted = outline.Approximate(global::Kerf.Construction.Primitives.Box(1, 1, 1).Value.Shape, 0, deviation, 1e-6, 0.05, how, ruled: false);
        Assert.Contains("Its sides couldn't be ruled exactly, as a free-form side's offset folds at an end it's carried on past", lofted.Message);
        Assert.Contains("so Kerf lofted them to their outline offset at the far end, and a loft only approaches the taper's sides", lofted.Message);
        Assert.Contains("its loft strays", lofted.Message);
        var ruled = outline.Approximate(global::Kerf.Construction.Primitives.Box(1, 1, 1).Value.Shape, 0, deviation, 1e-6, 0.05,
                                        SolidExtensions.TaperHow(outline, 0, true, null, true, true), ruled: true);
        Assert.Contains("its ruled solid strays", ruled.Message);
        Assert.Contains("Kerf ruled its sides exactly", ruled.Message);
        Assert.DoesNotContain("loft", ruled.Message);
        // A profile of lines and arcs says why the draft wasn't used, too
        var slanted = SolidExtensions.TaperHow(new TaperOutline(TaperProfiles.HalfDisc(), new Vector3D(1, 0, 4), 5, true), 0, false, "a reason", false, false);
        Assert.StartsWith("Kerf drafts only along a profile's normal, and its sides couldn't be ruled exactly, as a reason", slanted);
    }

    // ---- What a maker does next (the K3d review) ----

    public static TheoryData<string> Shelled => ["stretched", "blob", "loop", "bumped sharp", "slanted half disc", "slanted disc", "slanted two holes", "slanted blob"];

    [Theory]
    [MemberData(nameof(Shelled))]
    public void A_ruled_taper_shells_as_its_loft_did(string name)
    {
        // Each of these shelled on 0631170c6, lofted, and failed modeling.offset-failed when first ruled: a closed edge's
        // one face met itself at a seam on a surface that isn't periodic, and an oblique cone's quadratic spans made a
        // surface only C0 as a B-spline. Each shells now, open at the top, inwards, with the default rounded joins (the
        // review's case); each other way it shelled as a loft it shells too, which K3d's probes check against 0631170c6
        var slant = new Vector3D(1, 0, 4);
        var (face, length, taper, direction) = name switch
        {
            "stretched" => (TaperProfiles.Stretched(), 4.0, 10.0, (Vector3D?)null),
            "blob" => (TaperProfiles.Blob(), 4, 10, null),
            "loop" => (TaperProfiles.ClosedSpline((10, 10), (-10, 10), (-10, -10), (10, -10)), 4, 10, null),
            "bumped sharp" => (Bumped(64, 4), 4, 5, null),
            "slanted half disc" => (TaperProfiles.HalfDisc(), 4, 5, slant),
            "slanted disc" => (global::Kerf.Construction.ShapeFactory.FromWire(global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 5)).Value]).Value).Value, 4, -5, slant),
            "slanted two holes" => (global::Kerf.Construction.ShapeFactory.WithHoles(global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-30 * 0.5, 30 * 0.5), new Interval(-14 * 0.5, 14 * 0.5)), checkResult: true).Value, [global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 3)).Value]).Value.Moved(Placement.At(new Point3D(-7, 0, 0))).Reversed(),
                                                                     global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 2)).Value]).Value.Moved(Placement.At(new Point3D(7, 1, 0))).Reversed()]).Value, 4, 5, slant),
            _ => (TaperProfiles.Blob(), 4, 5, slant),
        };
        var part = Tapered(face, length, taper, direction).Value;
        var height = (direction ?? new Vector3D(0, 0, length)).Z;
        var top = part.Faces().Where(f => f.GeometryKind == GeometryKind.Plane && Math.Abs(f.Center().Z - height) < 1e-6).ToList();
        Assert.Single(top);
        var shelled = Offset(part, -0.05, new ModelOffsetOptions { Openings = [.. top] });
        Assert.True(shelled.IsSuccess, shelled.Error?.Message);
        Assert.True(shelled.Value.IsValid);
        // Thin walls: about the sides' and the bottom's area times the thickness
        Assert.InRange(shelled.Value.Volume, 0, part.Volume / 2);
    }

    [Fact]
    public void A_crescent_slanted_is_measured_against_its_true_section()
    {
        // The K3d review: the kernel's offset with sharp corners puts a crescent's horn (a convex arc meeting a concave one
        // nearly tangent) 0.09 mm from where the two offset circles cross. Measured against it, the ruled crescent slanted
        // (1, 0, 4) at −0.1° and −1° was refused. The referee works its section out on its own (decision 2931): clean
        var crescent = global::Kerf.Construction.ShapeFactory.FromWire(global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([new ThreePointArc(P(0, -5), P(6, 0), P(0, 5)).Edge, new ThreePointArc(P(0, 5), P(3, 0), P(0, -5)).Edge]).Value).Value;
        foreach (var taper in new[] { -0.1, -1.0, 1.0 })
            Ruled(crescent, 4, taper, 1e-9, new Vector3D(1, 0, 4));
    }

    [Theory]
    [InlineData(1e-4, 2, 1)]
    [InlineData(1e-4, 2, 5)]
    [InlineData(1e-4, 2, 15)]
    [InlineData(1e-3, 2, 1)]
    [InlineData(1e-3, 2, 5)]
    [InlineData(1e-3, 2, 15)]
    [InlineData(1e-4, 0.3, 1)]
    [InlineData(1e-4, 0.3, 5)]
    [InlineData(1e-4, 0.3, 15)]
    public void A_line_meeting_a_dipping_Bezier_is_measured_at_its_true_corner(double theta, double dip, double taper)
    {
        // The K3d re-check: the Bézier's offset crosses the line's several times within 2.4e-3 to 2.4e-2 of the vertex,
        // closer than the referee's first scan's steps, so it measured against the wrong crossing and refused right tapers
        // as 0.123 mm off. The scan refines where the offsets come close and keeps the crossing nearest the vertex
        var face = global::Kerf.Construction.ShapeFactory.FromWire(global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Line(P(-10, 0), P(0, 0)).Value, new Bezier(P(0, 0), P(4, 4 * Math.Tan(theta)), P(8, -dip), P(10, 10)).Edge,
                                        global::Kerf.Construction.ShapeFactory.Line(P(10, 10), P(-10, 10)).Value, global::Kerf.Construction.ShapeFactory.Line(P(-10, 10), P(-10, 0)).Value]).Value).Value;
        Ruled(face, 2, taper, 8e-8);
    }

    [Fact]
    public void Two_Beziers_meeting_nearly_tangent_are_ruled_where_their_loft_failed()
    {
        // Two Béziers meeting at 1e-6 rad, 5° over 4: under K3d the ruled build couldn't find the corner's crossing, held
        // at the edge's end for a little way past it, and the loft it fell back on failed as well, saying both. Each side is
        // now carried on from its very end round its circle of curvature (decision 2936), and the corner's crossing is
        // found. (No taper of the K3e sweep falls back on the loft any more; its words are tested above, directly)
        var face = global::Kerf.Construction.ShapeFactory.FromWire(global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([new Bezier(P(-10, 0), P(-5, -3), P(-5 * Math.Cos(1e-6), -5 * Math.Sin(1e-6)), P(0, 0)).Edge,
                                        new Bezier(P(0, 0), P(5, 0), P(10, 5), P(10, 10)).Edge, global::Kerf.Construction.ShapeFactory.Line(P(10, 10), P(-10, 10)).Value, global::Kerf.Construction.ShapeFactory.Line(P(-10, 10), P(-10, 0)).Value]).Value).Value;
        Ruled(face, 4, 5, 8e-8);
    }

    // ---- Which face a diagnostic concerns (decision 2933) ----

    private static double FaceOf(Result<Part> result)
    {
        Assert.False(result.IsSuccess);
        Assert.Equal(ModelingDiagnostics.TaperInexact, result.Error!.Code);
        Assert.True(result.Error.TryGetValue(TaperOutline.FaceValue, out var face), "no face value");
        return face;
    }

    [Fact]
    public void A_refusal_names_the_face_it_concerns_among_those_extruded()
    {
        // Liberation Sans's tP: at a limit of 5e-8 the t's ruled sides (3.5e-8) are accepted and the P's (6.3e-8) refused,
        // whichever order the faces come in; the refusal says which of them it is
        var (t, p) = (TaperProfiles.Letters("tP")[0], TaperProfiles.Letters("tP")[1]);
        var options = new ModelExtrudeOptions { Taper = Angle.FromDegrees(1), MaxTaperDeviation = 5e-8 };
        Assert.Equal(1, FaceOf(Extrude([t, p], 1, options)));
        Assert.Equal(0, FaceOf(Extrude([p, t], 1, options)));
    }

    [Fact]
    public void A_refusal_names_the_face_whichever_order_the_plate_and_its_island_are_drawn()
    {
        // A plate with a square window, drafted, and the blob standing in the window as a face of its own, ruled: refused at
        // a limit of 1e-9, naming the blob by its place among the faces given
        var plate = global::Kerf.Construction.ShapeFactory.WithHoles(global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-60 * 0.5, 60 * 0.5), new Interval(-60 * 0.5, 60 * 0.5)), checkResult: true).Value, [global::Kerf.Construction.ShapeFactory.Polygon([Frame3D.XY.FromLocalCoordinates(new Point3D(40 / 2.0, 44 / 2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(40 / 2.0, 44 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(40 / -2.0, 44 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(40 / -2.0, 44 / 2.0, 0))], closed: true).Value]).Value;
        var blob = TaperProfiles.Blob();
        var options = new ModelExtrudeOptions { Taper = Angle.FromDegrees(10), MaxTaperDeviation = 1e-9 };
        Assert.Equal(1, FaceOf(Extrude([plate, blob], 4, options)));
        Assert.Equal(0, FaceOf(Extrude([blob, plate], 4, options)));
    }

    [Fact]
    public void The_warning_names_its_face_too()
    {
        var deviation = new TaperOutline.Deviation(2e-5, 1e-5, 0.5);
        var how = "Kerf lofted its sides";
        var given = new TaperOutline(TaperProfiles.Arch(), new Vector3D(0, 0, 4), 20, true, face: 2);
        Assert.True(given.Approximate(global::Kerf.Construction.Primitives.Box(1, 1, 1).Value.Shape, 0, deviation, 1e-6, 0.05, how, ruled: false).TryGetValue("face", out var face));
        Assert.Equal(2, face);
        var alone = new TaperOutline(TaperProfiles.Arch(), new Vector3D(0, 0, 4), 20, true);
        Assert.False(alone.Approximate(global::Kerf.Construction.Primitives.Box(1, 1, 1).Value.Shape, 0, deviation, 1e-6, 0.05, how, ruled: false).TryGetValue("face", out _));
        // The shorthand, Solid.ExtrudeTaper, which named no face, has no public route (decision 3039)
    }

    // ---- The record (decision 2930) ----

    [Fact]
    public void A_ruled_taper_names_what_each_part_of_the_profile_made()
    {
        // The half disc widening: its draft fails and it is ruled. Of its 4 faces 3 are new (the profile is the bottom), of
        // its 6 edges the 2 corners and the 2 at the top, of its 4 vertices the 2 at the top; each profile edge is the
        // bottom's, rebuilt, and made its side
        var profile = TaperProfiles.HalfDisc();
        var part = Tapered(profile, 5.5, -60).Value;
        Assert.NotNull(part.History);
        Assert.Equal(3, part.Faces(Select.New).Value.Count);
        Assert.DoesNotContain(part.Faces(Select.New).Value, f => Math.Abs(f.Center().Z) < 1e-6);
        Assert.Equal(4, part.Edges(Select.New).Value.Count);
        Assert.Equal(2, part.Vertices(Select.New).Value.Count);
        foreach (var edge in profile.Edges())
        {
            Assert.Single(part.History!.Modified(edge), e => Math.Abs(e.Center().Z) < 1e-6);
            Assert.Single(part.History!.Generated(edge), g => g.IsFace());
        }
    }

    [Fact]
    public void A_ruled_letter_with_a_hole_keeps_its_record_through_the_cut()
    {
        // The O: two wires ruled, the hole's solid cut from the outer one's; all faces but the bottom new
        var o = Letter("O");
        var part = Tapered(o, 1, 1).Value;
        Assert.NotNull(part.History);
        Assert.Equal(part.Faces().Count - 1, part.Faces(Select.New).Value.Count);
        Assert.All(o.Edges(), edge => Assert.Single(part.History!.Modified(edge), e => Math.Abs(e.Center().Z) < 1e-6));
    }

    [Fact]
    public void A_ruled_record_that_leaves_a_piece_unnamed_is_dropped()
    {
        // The record's guard (decision 2765): with one profile edge's rebuilt self taken out of the record, the bottom's
        // edge lies on the profile's and is named nowhere, so the record fails the check that keeps it
        var profile = TaperProfiles.HalfDisc();
        var outline = new TaperOutline(profile, new Vector3D(0, 0, 5.5), -60, true);
        var pieces = outline.Ruled(0);
        var wire = profile.OuterWire().Value;
        var whole = outline.RuledRecord(0, pieces, wire, profile)!;
        Assert.True(whole.KeepsAllOf([profile], pieces.Solid, everyPiece: true));
        var first = pieces.Modified.Keys.First(k => k.Type == ShapeKind.Edge);
        var lacking = pieces with { Modified = new(pieces.Modified.Where(p => !p.Key.IsSame(first)), ShapeComparer.Same) };
        var partial = outline.RuledRecord(0, lacking, wire, profile)!;
        Assert.False(partial.KeepsAllOf([profile], pieces.Solid, everyPiece: true));
    }

    // ---- Cost (decision 1829, the owner's 100% for a result made right) ----

    [Theory]
    // (the O and the D measure 104 and 73 MB, 12% and 6% more than K3e's 93 and 69, as their holes' sides are intersected
    // with the outline's so a hole meeting it is said, decision 2937 amended; the bounds leave about 6% headroom)
    [InlineData("O", 1, 1, 110)]
    [InlineData("D", 1, 1, 78)]
    [InlineData("half disc", -60, 5.5, 8)]
    public void A_ruled_taper_allocates_within_its_bound(string name, double taper, double length, long megabytes)
    {
        // Counted, not timed: on 0631170c6 the O's loft allocated 62 MB and the D's 77 MB (warned), the half disc's 4.1 MB
        // (refused); ruled, 49, 56 and 7.4 MB; with their outlines followed exactly rather than by the kernel's offsets
        // (decision 2937), 56, 47 and 6.9 MB. Those were the calling thread's share alone, which a parallel loop's
        // workers left uncounted, so the figure moved with the machine's load: the O 64 MB run alone, at f476fc251 and on
        // fix/loud-follow-ups alike, but 78 MB in a full run of the suite. Counted now with every loop run on the calling
        // thread, all of the work: 84.4, 62.2 and 7.1 MB at f476fc251 and on that branch alike, the same to a thousandth
        // each run; the bounds 1.1 times those
        var face = name == "half disc" ? TaperProfiles.HalfDisc() : Letter(name);
        Assert.True(Tapered(face, length, taper).IsSuccess);
        long before, allocated;
        Result<Part> made;
        // every parallel loop as a plain one on this thread, so that the count is of all the work, whatever the load
        using (global::Kerf.Engine.Foundation.OsdParallel.ForceSerialScope())
        {
            before = GC.GetAllocatedBytesForCurrentThread();
            made = Tapered(face, length, taper);
            allocated = GC.GetAllocatedBytesForCurrentThread() - before;
        }
        Assert.True(made.IsSuccess);
        Assert.InRange(allocated, 0, megabytes << 20);
    }
}
