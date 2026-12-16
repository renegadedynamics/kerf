// Swarf's requests 31 and 32 (Swarf's docs/kerf-requests.md): a tapered extrusion comes out right or fails with a code,
// never a valid solid of the wrong volume or one whose sides cross. Each fails on 17855d1ac, where these tapers were
// returned as valid solids (the chamfered rectangle, the slot, the half disc, the arch, the letter D) or threw a plain
// InvalidOperationException blaming collapse (the letter A, the peanut).
using Kerf.Modeling.Tests.Topology;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests;

using Kerf.Modeling;

public class TaperCheckTests
{
    private static Result<Part> Tapered(Face face, double length, double taper) =>
        Extrude([face], length, new ModelExtrudeOptions { Taper = Angle.FromDegrees(taper) });

    private static Diagnostic Failed(Result<Part> result, DiagnosticCode code)
    {
        Assert.False(result.IsSuccess, "the taper was built");
        var error = result.Error!;
        Assert.Equal(code, error.Code);
        return error;
    }

    private static double Bound(Diagnostic error)
    {
        Assert.True(error.TryGetValue(DiagnosticValue.Bound, out var bound), "no bound");
        return bound;
    }

    // The volume of a polygon's taper while it keeps its shape: its section s along is the polygon drawn in by s·tan θ,
    // whose area is A − P·d + K·d², K the sum of tan(φ/2) over the corners' turns φ (each side moved in by d)
    private static double PolygonTaper(double area, double perimeter, double k, double length, double taper)
    {
        var t = Math.Tan(taper * Math.PI / 180);
        return area * length - perimeter * t * length * length / 2 + k * t * t * length * length * length / 3;
    }

    [Fact]
    public void A_taper_past_where_a_side_shrinks_away_fails_saying_how_far_along()
    {
        // Request 32's smallest example: a 20 × 10 rectangle with its top corners cut off at 45°, leaving a 2 mm top and two
        // 1 mm sides, tapered 45° over 2. Each 1 mm side shrinks by d at its square corner and by d·tan 22.5° at the other,
        // so it vanishes at d = 1 / (1 + tan 22.5°) = 0.7071, as far along. Kerf gave a valid 149.5634 mm³ crossing itself
        var error = Failed(Tapered(TaperProfiles.ChamferedRectangle(), 2, 45), ModelingDiagnostics.TaperChangesShape);
        var vanishes = 1 / (1 + Math.Tan(22.5 * Math.PI / 180));
        Assert.Equal(vanishes, Bound(error), 5);
        Assert.Contains("changes shape 0.707107 along, where moved in by 0.707107 it loses a side, shrunk away", error.Message);
    }

    [Fact]
    public void A_taper_short_of_the_change_is_built_right()
    {
        // The same profile over 0.5 and just short of the bound: the sides 20, 1, 1, 2 and two of 9√2; the corners turn
        // 90° twice and 45° four times
        var (area, perimeter, k) = (119.0, 24 + 18 * Math.Sqrt(2), 2 + 4 * Math.Tan(22.5 * Math.PI / 180));
        foreach (var length in new[] { 0.5, 0.7 })
        {
            var part = Tapered(TaperProfiles.ChamferedRectangle(), length, 45).Value;
            Assert.True(part.IsValid);
            Assert.Equal(PolygonTaper(area, perimeter, k, length, 45), part.Volume, 6);
        }
    }

    [Fact]
    public void A_taper_past_where_a_slot_closes_fails_saying_how_far_along()
    {
        // Request 32: a 20 × 20 square with a slot 2 wide and 10 deep, widening 45° over 1.5: the slot's walls meet 1 along
        var error = Failed(Tapered(TaperProfiles.SlottedSquare(), 1.5, -45), ModelingDiagnostics.TaperChangesShape);
        Assert.Equal(1, Bound(error), 5);
        Assert.Contains("moved out by the taper", error.Message);
    }

    [Fact]
    public void A_cross_whose_arms_close_up_fails_saying_how_far_along()
    {
        // build123d's issue #567: arms 1 wide, drawn in by 0.5 at 2·tan 15° > 0.5, close up 0.5 / tan 15° along
        var cross = (global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-10 * 0.5, 10 * 0.5), new Interval(-1 * 0.5, 1 * 0.5)), checkResult: true).Value + global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-1 * 0.5, 1 * 0.5), new Interval(-10 * 0.5, 10 * 0.5)), checkResult: true).Value).SingleFace();
        var error = Failed(Tapered(cross, 2, 15), ModelingDiagnostics.TaperChangesShape);
        Assert.Equal(0.5 / Math.Tan(15 * Math.PI / 180), Bound(error), 5);
    }

    [Fact]
    public void A_half_disc_whose_draft_is_wrong_has_its_sides_ruled_right()
    {
        // Request 32's third example: the upper half of a disc of radius 10, widening 60° over 5.5, keeps its shape, but
        // its draft is wrong, and its loft held 2752.842 where the sides carried straight on hold 2781.636, 1% short (K3c
        // refused it, 0.43 mm off). Its sides ruled are the arc's cone and the line's plane (decision 2927): clean, and the
        // taper's volume
        var result = Tapered(TaperProfiles.HalfDisc(), 5.5, -60);
        Assert.Equal(HalfDiscTaper(5.5, 60), Clean(result).Volume, 6);
        Assert.Equal(2781.636, HalfDiscTaper(5.5, 60), 3);
    }

    [Fact]
    public void A_caller_s_limit_decides_how_far_the_sides_may_stray()
    {
        // The D's ruled sides measure 5e-8 (its hole's loft was 2.1e-3 off); a caller asking for 1e-9 has it refused, with
        // the figure and the limit, and a limit that isn't a distance is misuse
        var d = TaperProfiles.Letters("D")[0];
        var strict = Extrude([d], 1, new ModelExtrudeOptions { Taper = Angle.FromDegrees(1), MaxTaperDeviation = 1e-9 });
        var error = Failed(strict, ModelingDiagnostics.TaperInexact);
        Assert.Contains("further than the limit of 1E-09 mm", error.Message);
        Assert.Contains("A larger limit accepts the ruled solid as it is", error.Message);
        Assert.Contains("Kerf ruled its outer outline's sides exactly", error.Message);
        Assert.DoesNotContain("Drawn as lines and arcs", error.Message);
        // Its words name the ruled solid, never a loft it wasn't
        Assert.DoesNotContain("loft", error.Message, StringComparison.OrdinalIgnoreCase);
        // As it does
        Assert.True(Extrude([d], 1, new ModelExtrudeOptions { Taper = Angle.FromDegrees(1), MaxTaperDeviation = 1e-7 }).IsSuccess);
        Assert.True(error.TryGetValue("largest", out var largest));
        Assert.InRange(largest, 1e-9, 1e-7);
        Assert.Equal(0.05, ModelExtrudeOptions.Default.MaxTaperDeviation);
        KerfAssert.Throws<ArgumentOutOfRangeException>(() => new ModelExtrudeOptions { MaxTaperDeviation = -1 });
        KerfAssert.Throws<ArgumentOutOfRangeException>(() => new ModelExtrudeOptions { MaxTaperDeviation = double.NaN });
    }

    [Fact]
    public void A_hole_the_kernel_couldnt_offset_along_the_length_is_built()
    {
        // The review's: a plate 40 × 20 with the outline of Liberation Sans's P as a hole at (−10, 0) and the a's hole at
        // (10, 0), tapered atan(0.0001) over 1. Under K3c the P's loft (0.41 mm off) was refused and the a's loft failed
        // after it; under K3d the P's hole was ruled right and the a's, which the kernel offsets at the far end but not
        // along the length, failed as taper-not-offset. Its outline is now followed exactly with no kernel offset
        // (decision 2937), so every wire is ruled and the plate is built clean
        var (p, a) = (TaperProfiles.Letters("P")[0].OuterWire().Value, TaperProfiles.Letters("a")[0].InnerWires()[0]);
        var (pc, ac) = (p.Center(), a.Center());
        var plate = global::Kerf.Construction.ShapeFactory.WithHoles(global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-40 * 0.5, 40 * 0.5), new Interval(-20 * 0.5, 20 * 0.5)), checkResult: true).Value, [p.Moved(Placement.At(new Point3D(-10 - pc.X, -pc.Y, 0))).Reversed(),
                                                     a.Moved(Placement.At(new Point3D(10 - ac.X, -ac.Y, 0)))]).Value;
        TaperRuledTests.Ruled(plate, 1, Math.Atan(0.0001) * 180 / Math.PI, 8e-8);
    }

    // A taper built within the tolerance: no warning
    private static Part Clean(Result<Part> result)
    {
        Assert.DoesNotContain(result.Diagnostics, d => d.Code == ModelingDiagnostics.TaperApproximate);
        return result.Value;
    }

    [Fact]
    public void The_half_disc_over_8_is_built_right()
    {
        var part = Tapered(TaperProfiles.HalfDisc(), 8, -60).Value;
        Assert.Equal(HalfDiscTaper(8, 60), part.Volume, 5);
    }

    // The half disc moved out by d is the disc of radius 10 + d above the line y = −d: R²·acos(−d/R) + d·√(R² − d²);
    // its taper by Simpson's rule over 2000 slices
    private static double HalfDiscTaper(double length, double taper)
    {
        static double Area(double d)
        {
            var r = 10 + d;
            return r * r * Math.Acos(-d / r) + d * Math.Sqrt(r * r - d * d);
        }
        const int slices = 2000;
        var t = Math.Tan(taper * Math.PI / 180);
        double sum = 0;
        for (int k = 0; k <= slices; k++)
            sum += (k == 0 || k == slices ? 1 : k % 2 == 1 ? 4 : 2) * Area(length * k / slices * t);
        return length / (3 * slices) * sum;
    }

    [Fact]
    public void A_free_form_side_meeting_a_corner_is_ruled_right()
    {
        // Request 31(b): a cubic Bézier arch closed by a line, 20° over 4: Kerf built 1421.579 mm³ by its loft where the
        // outline drawn in holds 1422.513 (Swarf's figure, by its own offset, Simpson over 80 slices). Ruled, it holds
        // Swarf's figure, clean
        Assert.Equal(1422.513, Clean(Tapered(TaperProfiles.Arch(), 4, 20)).Volume, 3);
    }

    [Fact]
    public void A_smooth_spline_is_ruled_to_Steiner_s_figure()
    {
        // Request 31(b): control points (±20, ±5), smooth all round, 10° over 4: Kerf built 928.877 mm³ by its loft where
        // Steiner's figure is 928.893, its sides up to 8e-4 off
        var (volume, _) = Steiner(TaperProfiles.Stretched(), 4, 10);
        Assert.Equal(volume, Clean(Tapered(TaperProfiles.Stretched(), 4, 10)).Volume, 6);
        Assert.Equal(928.893, volume, 3);
    }

    [Fact]
    public void The_letter_D_is_ruled_right()
    {
        // Request 31(b): 16.71 against 16.709 at 1° over 1, which Kerf returned as right with no word; its hole's loft
        // was about 2e-3 off. Ruled, it is clean
        Assert.Equal(16.7094, Clean(Tapered(TaperProfiles.Letters("D")[0], 1, 1)).Volume, 4);
    }

    // Steiner's figure for a face of smooth closed wires tapered θ over h: each wire offset by d holds A + P·d + π·d², the
    // outer one drawn in and its holes moved out, integrated along the length; and the sides' area (h times the perimeters)
    // times the tolerance, within which a loft right to the tolerance holds it
    private static (double Volume, double Resolved) Steiner(Face face, double length, double taper)
    {
        var t = Math.Tan(taper * Math.PI / 180);
        double volume = 0, perimeters = 0;
        foreach (var (wire, sign) in new[] { (face.OuterWire().Value, -1.0) }.Concat(face.InnerWires().Select(w => (w, 1.0))))
        {
            var (area, perimeter, far) = (global::Kerf.Construction.ShapeFactory.FromWire(wire).Value.Area, wire.Length, sign * length * t);
            var held = length * (area + perimeter * far / 2 + Math.PI * far * far / 3);
            volume += sign < 0 ? held : -held;
            perimeters += perimeter;
        }
        return (volume, length * perimeters * Constants.Tolerance);
    }

    [Theory]
    [InlineData("O")]
    [InlineData("o")]
    [InlineData("0")]
    [InlineData("c")]
    public void Letters_are_ruled_to_their_taper_s_volume(string letter)
    {
        // The regression of K3's check, which refused these by their volume, and of K3c's, which warned that their lofts
        // strayed by up to 1e-4 (the c). Ruled, each is clean, and the O holds Steiner's figure
        var face = TaperProfiles.Letters(letter)[0];
        var part = Clean(Tapered(face, 1, letter == "c" ? 2 : 1));
        Assert.True(part.IsValid);
        if (letter == "O")
        {
            var (volume, resolved) = Steiner(face, 1, 1);
            Assert.True(Math.Abs(part.Volume - volume) <= resolved, $"{part.Volume} against {volume}, within {resolved}");
        }
    }

    [Theory]
    [InlineData(5)]
    [InlineData(10)]
    [InlineData(-10)]
    public void A_smooth_closed_spline_is_ruled_clean(double taper)
    {
        // Swarf's spline loop (10, 0), (10, 10), (−10, 10), (−10, −10), (10, −10), (10, 0) over 4: refused by K3's check at
        // 1000.3727 against 1000.3726 (5°), warned by K3c's (its loft 2e-6 to 8e-6 off). Ruled, it is clean
        var loop = TaperProfiles.ClosedSpline((10, 10), (-10, 10), (-10, -10), (10, -10));
        var part = Clean(Tapered(loop, 4, taper));
        Assert.True(part.IsValid);
        if (taper == 5)
            Assert.Equal(1000.3727, part.Volume, 4);
    }

    [Fact]
    public void A_letter_refused_as_lofted_is_ruled_clean()
    {
        // Liberation Sans's t, 1° over 1: its loft strayed about half a millimetre (0.54), past the limit, and was refused.
        // Ruled, it is clean
        Assert.True(Clean(Tapered(TaperProfiles.Letters("t")[0], 1, 1)).IsValid);
    }

    [Fact]
    public void A_taper_whose_loft_is_within_the_tolerance_is_built_with_no_warning()
    {
        // The same loop 1° over 1, its sides within 1e-7 of the taper's, and an ellipse, lofted
        var loop = TaperProfiles.ClosedSpline((10, 10), (-10, 10), (-10, -10), (10, -10));
        Assert.Equal(259.4998, Clean(Tapered(loop, 1, 1)).Volume, 4);
        Assert.Equal(421.3079, Clean(Tapered(global::Kerf.Construction.ShapeFactory.FromWire(global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.FromCurve(new EllipseCurve3D(new Ellipse3D(Frame3D.XY, 8, 4))).Value]).Value).Value, 5, 10)).Volume, 4);
    }

    [Fact]
    public void A_hole_reaching_through_the_wall_is_ruled_and_cut_clean()
    {
        // The review's: the stretched spline with a hole of radius 1 at (0, 3.2), 10° over 4, which the widening hole
        // breaks through the wall of. Each wire's sides are ruled and measured on their own, and the hole's solid cut from
        // the outer one's: clean (the outer one's loft was 8e-4 off)
        var face = global::Kerf.Construction.ShapeFactory.WithHoles(TaperProfiles.Stretched(), [global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 1)).Value]).Value.Moved(Placement.At(new Point3D(0, 3.2, 0))).Reversed()]).Value;
        Assert.True(Clean(Tapered(face, 4, 10)).IsValid);
    }

    [Fact]
    public void A_plate_whose_holes_were_lofted_and_failed_is_built()
    {
        // The review's: a plate 40 × 20 with the D's hole at (−10, 0) and the a's at (10, 0), tapered atan(0.013) over 1.
        // The D's loft was wrong and the a's then failed, and the failure gave the D hole's figures as if the profile's
        // (decision 2935); later the D's loft was measured and the a's failed as itself. With every wire's outline followed
        // exactly and ruled (decisions 2936, 2937), it is built clean
        var (d, a) = (TaperProfiles.Letters("D")[0].InnerWires()[0], TaperProfiles.Letters("a")[0].InnerWires()[0]);
        var (dc, ac) = (d.Center(), a.Center());
        var plate = global::Kerf.Construction.ShapeFactory.WithHoles(global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-40 * 0.5, 40 * 0.5), new Interval(-20 * 0.5, 20 * 0.5)), checkResult: true).Value, [d.Moved(Placement.At(new Point3D(-10 - dc.X, -dc.Y, 0))),
                                                     a.Moved(Placement.At(new Point3D(10 - ac.X, -ac.Y, 0)))]).Value;
        TaperRuledTests.Ruled(plate, 1, Math.Atan(0.013) * 180 / Math.PI, 8e-8);
    }


    [Fact]
    public void A_letter_whose_outline_the_kernel_cant_offset_is_built()
    {
        // Request 31(a): the letter A tapered 1° over 1 threw "could not be built. The taper may collapse the profile",
        // which wasn't why: its hole's offset fails at every distance, so K3 refused it as taper-not-offset, saying so. Its
        // outline is now followed exactly with no kernel offset and its sides ruled (decisions 2936, 2937), so it is built,
        // clean, and nothing of the kernel's offset is said
        var result = Tapered(TaperProfiles.Letters("A")[0], 1, 1);
        Assert.True(result.IsSuccess, result.Error?.Message);
        Assert.DoesNotContain(result.Diagnostics, d => d.Code == ModelingDiagnostics.TaperApproximate || d.Code == ModelingDiagnostics.OffsetFailed);
        Assert.True(result.Value.IsValid);
    }

    [Fact]
    public void A_peanut_drawn_in_fails_where_its_necks_arcs_part()
    {
        // Request 32's second example: two discs of radius 3, centres 5 apart, joined, drawn in 45° over 1.5. Drawn in,
        // the neck's corners open, so its two arcs are carried on round their circles to meet; drawn in by d they are
        // circles of radius 3 − d, which stop meeting when 2(3 − d) < 5, at d = 0.5, as far along. Kerf threw "may
        // collapse" (the kernel's offset of the outline leaves nothing at any distance); the outline is now worked out by
        // hand, and the corner said to part (decision 2936), not the shape to change: the true inward offset, rounding the
        // neck, would go on until the neck's width is gone, at d = 1.658
        var error = Failed(Tapered(TaperProfiles.Peanut(), 1.5, 45), ModelingDiagnostics.TaperCornerGap);
        Assert.Equal(0.5, Bound(error), 6);
        Assert.Contains("they no longer meet", error.Message);
        Assert.Matches(@"at the corner at \(2\.5, -?1\.65831, 0\) of face 0's outline", error.Message);
        // Short of it, and widening, it builds right
        Assert.True(Tapered(TaperProfiles.Peanut(), 0.45, 45).IsSuccess);
        Assert.True(Tapered(TaperProfiles.Peanut(), 1.5, -45).IsSuccess);
    }

    [Fact]
    public void A_side_split_in_two_is_one_side()
    {
        // A 20 × 10 rectangle whose bottom is two edges on one line, split 2 from a corner: the piece of 2 doesn't shrink
        // away on its own 2 along; the bottom is one side, and the rectangle drawn in by d is (20 − 2d)(10 − 2d), so 45° over
        // 3 holds 600 − 270 + 36 = 366, and the shape changes where the 10 sides vanish, 5 along
        var part = Tapered(TaperProfiles.SplitRectangle(), 3, 45).Value;
        Assert.True(part.IsValid);
        Assert.Equal(366, part.Volume, 6);
        var error = Failed(Tapered(TaperProfiles.SplitRectangle(), 6, 45), ModelingDiagnostics.TaperChangesShape);
        Assert.Equal(5, Bound(error), 6);
    }

    [Fact]
    public void A_corner_turned_by_a_ten_millionth_of_a_radian_is_merged_within_the_tolerance_and_builds_right()
    {
        // As an imported drawing has them: the 20 × 10 rectangle's bottom bent 2 from its corner by a vertex raised so the
        // sides turn there by 1e-7 rad. Merged by its turn alone it was a side short of the draft, which was refused, and the
        // loft then judged against the merged outline, 1e-8 out, and refused too (the review of 28e131b86). Its vertex lies
        // 1.8e-7 off the line from corner to corner, within Kerf.Modeling's tolerance (1e-6), so the two edges are one side,
        // in the outline and in the profile drafted alike: it builds, its shape changing only where the 10 sides vanish
        const double turn = 1e-7;
        var h = turn / (1.0 / 2 + 1.0 / 18);
        Point3D P(double x, double y) => new(x, y, 0);
        var face = global::Kerf.Construction.ShapeFactory.FromWire(global::Kerf.Construction.ShapeFactory.Polygon([P(-10, 0), P(-8, h), P(10, 0), P(10, 10), P(-10, 10)], closed: true).Value).Value;
        var part = Tapered(face, 3, 45).Value;
        Assert.True(part.IsValid);
        // The rectangle's 366, and the bent profile's own figure (Steiner's, from its corners), agree within the tolerance
        Point3D[] points = [P(-10, 0), P(-8, h), P(10, 0), P(10, 10), P(-10, 10)];
        double perimeter = 0, k = 0;
        for (int i = 0; i < points.Length; i++)
        {
            var (a, b, c) = (points[(i + points.Length - 1) % points.Length], points[i], points[(i + 1) % points.Length]);
            perimeter += (c - b).Magnitude;
            var (u, v) = (b - a, c - b);
            k += Math.Tan(Math.Atan2(u.X * v.Y - u.Y * v.X, u.X * v.X + u.Y * v.Y) / 2);
        }
        Assert.Equal(366, part.Volume, 4);
        Assert.Equal(PolygonTaper(face.Area, perimeter, k, 3, 45), part.Volume, 4);
        var error = Failed(Tapered(face, 6, 45), ModelingDiagnostics.TaperChangesShape);
        Assert.Equal(5, Bound(error), 5);
    }

    [Fact]
    public void A_corner_off_its_line_by_more_than_the_tolerance_stays_a_corner()
    {
        // The same bend 1e-4 high: a corner, its short side drawn in shrinking away 2 / (1 + tan(φ/2)) along, about 2, so
        // 45° over 1.5 builds and over 3 fails there
        Point3D P(double x, double y) => new(x, y, 0);
        var face = global::Kerf.Construction.ShapeFactory.FromWire(global::Kerf.Construction.ShapeFactory.Polygon([P(-10, 0), P(-8, 1e-4), P(10, 0), P(10, 10), P(-10, 10)], closed: true).Value).Value;
        Assert.True(Tapered(face, 1.5, 45).Value.IsValid);
        var error = Failed(Tapered(face, 3, 45), ModelingDiagnostics.TaperChangesShape);
        Assert.Equal(2, Bound(error), 3);
    }

    [Fact]
    public void Arcs_meeting_corners_are_worked_out_by_hand_and_built_as_before()
    {
        // A D-shaft's flat meets its arc at corners, an L's inner corner is rounded (a concave arc), a plate has a D-shaped
        // hole: each was right on 17855d1ac, and its figure is the outline's own, with no kernel offset (decision 2788)
        // The D-shaft at 5° over 10: the disc of 2.5 less the cap past y = 2, both drawn in by z tan 5°, integrated over z,
        // 126.45363952320493. Its arc meets its flat at edges of 1.6e-7, whose faces' figure (126.45363961458607 before the
        // edge strips, decision 90401, placeholder) moved by 1.8e-8 with the point it was taken about; closed, 126.45363952320494
        // at 1e-12, and at Volume's 1e-6 the figure below
        Assert.Equal(126.45363953616376, Tapered(TaperProfiles.DShaft(), 10, 5).Value.Volume, 8);
        Assert.Equal(53.43973032958844, Tapered(TaperProfiles.DShaft(), 3, 2).Value.Volume, 8);
        Assert.Equal(214.1422116408937, Tapered(TaperProfiles.RoundedL(), 5, 5).Value.Volume, 8);
        Assert.True(Tapered(TaperProfiles.PlateWithDHole(), 4, 3).Value.IsValid);
    }

    [Fact]
    public void Ordinary_tapers_are_built_as_before()
    {
        // A square, a plate with a hole, a disc, a rounded square and an ellipse, each against its own figure
        var square = Tapered(global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-10 * 0.5, 10 * 0.5), new Interval(-10 * 0.5, 10 * 0.5)), checkResult: true).Value, 5, 10).Value;
        Assert.Equal(PolygonTaper(100, 40, 4, 5, 10), square.Volume, 6);
        var t = Math.Tan(10 * Math.PI / 180);
        var disc = Tapered(global::Kerf.Construction.ShapeFactory.FromWire(global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 5)).Value]).Value).Value, 5, 10).Value;
        var top = 5 - 5 * t;
        Assert.Equal(Math.PI * 5 / 3 * (25 + 5 * top + top * top), disc.Volume, 6);
        var plate = Tapered(global::Kerf.Construction.ShapeFactory.WithHoles(global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-20 * 0.5, 20 * 0.5), new Interval(-12 * 0.5, 12 * 0.5)), checkResult: true).Value, [global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 3)).Value]).Value.Reversed()]).Value, 2, 10).Value;
        var hole = Math.PI * 2 / 3 * (9 + 3 * (3 + 2 * t) + (3 + 2 * t) * (3 + 2 * t));
        Assert.Equal(PolygonTaper(240, 64, 4, 2, 10) - hole, plate.Volume, 6);
        // Steiner's formula for a smooth convex outline drawn in by d: A − P·d + π·d²
        var ellipse = global::Kerf.Construction.ShapeFactory.FromWire(global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.FromCurve(new EllipseCurve3D(new Ellipse3D(Frame3D.XY, 8, 4))).Value]).Value).Value;
        var e = Tapered(ellipse, 5, 10).Value;
        var p = ellipse.OuterWire().Value.Length;
        Assert.Equal(ellipse.Area * 5 - p * t * 25 / 2 + Math.PI * t * t * 125 / 3, e.Volume, 5);
    }
}
