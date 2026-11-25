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
        Extrude([face], length, new ExtrudeOptions { Taper = taper });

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
        var cross = (Face.MakeRect(10, 1) + Face.MakeRect(1, 10)).SingleFace();
        var error = Failed(Tapered(cross, 2, 15), ModelingDiagnostics.TaperChangesShape);
        Assert.Equal(0.5 / Math.Tan(15 * Math.PI / 180), Bound(error), 5);
    }

    [Fact]
    public void A_draft_and_loft_that_came_out_wrong_fail_carrying_the_solid()
    {
        // Request 32's third example: the upper half of a disc of radius 10, widening 60° over 5.5, keeps its shape, but
        // Kerf's solid held 2752.842 where the sides carried straight on hold 2781.635
        var result = Tapered(TaperProfiles.HalfDisc(), 5.5, -60);
        var error = Failed(result, ModelingDiagnostics.TaperInexact);
        Assert.Contains("its solid holds 2752.84, where the profile's sides carried along the taper hold 2781.64", error.Message);
        Assert.True(result.TryGetInvalid(out var made));
        Assert.Equal(2752.842, made.Volume, 3);
        Assert.Equal(2781.636, HalfDiscTaper(5.5, 60), 3);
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
    public void A_free_form_side_lofted_inexactly_at_a_corner_fails()
    {
        // Request 31(b): a cubic Bézier arch closed by a line, 20° over 4: Kerf built a valid 1421.579 mm³ where the outline
        // drawn in holds 1422.513 (Swarf's figure, by its own offset, Simpson over 80 slices)
        var error = Failed(Tapered(TaperProfiles.Arch(), 4, 20), ModelingDiagnostics.TaperInexact);
        Assert.Contains("its solid holds 1421.58, where the profile's sides carried along the taper hold 1422.51", error.Message);
        Assert.Contains("at a corner where a curve meets another side", error.Message);
    }

    [Fact]
    public void A_smooth_spline_lofted_inexactly_fails_blaming_no_corner()
    {
        // Request 31(b): control points (±20, ±5), smooth all round, 10° over 4: Kerf built 928.877 mm³ where Steiner's
        // figure is 928.893
        var error = Failed(Tapered(TaperProfiles.Stretched(), 4, 10), ModelingDiagnostics.TaperInexact);
        Assert.Contains("its solid holds 928.877, where the profile's sides carried along the taper hold 928.893", error.Message);
        Assert.DoesNotContain("corner", error.Message);
    }

    [Fact]
    public void The_letter_D_lofted_inexactly_fails()
    {
        // Request 31(b): 16.71 against 16.709 at 1° over 1, which Kerf returned as right
        var error = Failed(Tapered(TaperProfiles.Letters("D")[0], 1, 1), ModelingDiagnostics.TaperInexact);
        Assert.Contains("hole", error.Message);
    }

    [Fact]
    public void The_letter_D_carries_its_whole_solid_naming_the_hole_whose_loft_was_wrong()
    {
        // The review of offline.4: the failure carried the hole's loft alone (19.43), which a caller read as the letter's
        // solid. It carries the whole solid tried, the outer loft cut by the hole's, with the profile's figures, and names
        // the hole's loft with its own (decision 3207)
        var result = Tapered(TaperProfiles.Letters("D")[0], 1, 1);
        var error = Failed(result, ModelingDiagnostics.TaperInexact);
        Assert.True(result.TryGetInvalid(out var made));
        Assert.True(error.TryGetValue("volume", out var volume));
        Assert.True(error.TryGetValue("expected", out var expected));
        Assert.Equal(made.Volume, volume, 9);
        Assert.Equal(16.7103, volume, 4);
        Assert.Equal(16.7094, expected, 4);
        Assert.Contains("its solid holds 16.7103, where the profile's sides carried along the taper hold 16.7094", error.Message);
        Assert.Contains("The loft of its hole holds 19.4319, where its sides carried along the taper hold 19.4328", error.Message);
        // One solid, the letter's: its outer outline's loft alone holds 36.14 and its hole's 19.43
        Assert.Single(made.Solids());
    }

    // Steiner's figure for a face of smooth closed wires tapered θ over h: each wire offset by d holds A + P·d + π·d², the
    // outer one drawn in and its holes moved out, integrated along the length; and what the kernel can resolve of it, the
    // sides' area (h times the perimeters) times the tolerance (decision 3206)
    private static (double Volume, double Resolved) Steiner(Face face, double length, double taper)
    {
        var t = Math.Tan(taper * Math.PI / 180);
        double volume = 0, perimeters = 0;
        foreach (var (wire, sign) in new[] { (face.OuterWire(), -1.0) }.Concat(face.InnerWires().Select(w => (w, 1.0))))
        {
            var (area, perimeter, far) = (Face.Make(wire).Area, wire.Length, sign * length * t);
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
    public void Letters_lofted_right_to_what_the_kernel_resolves_are_built(string letter)
    {
        // The regression of K3's check: at a part in 10⁹ of the volume plus a tenth of the tolerance over the sides, these
        // were refused as inexact, though their lofts are right to a few parts in 10⁷ (the O 16.62929 against Steiner's
        // 16.62928, as 0.10.0-offline.3 built it without a check)
        var face = TaperProfiles.Letters(letter)[0];
        var part = Tapered(face, 1, 1).Value;
        Assert.True(part.IsValid);
        var (volume, resolved) = Steiner(face, 1, 1);
        Assert.True(Math.Abs(part.Volume - volume) <= resolved, $"{part.Volume} against {volume}, within {resolved}");
        if (letter == "O")
            Assert.Equal(16.62929, part.Volume, 5);
    }

    [Theory]
    [InlineData(5)]
    [InlineData(10)]
    [InlineData(-10)]
    public void A_smooth_closed_spline_lofted_right_to_what_the_kernel_resolves_is_built(double taper)
    {
        // Swarf's spline loop (10, 0), (10, 10), (−10, 10), (−10, −10), (10, −10), (10, 0) over 4: refused by K3's check at
        // 1000.3727 against 1000.3726 (5°); its loft's sides are on average within the tolerance of the taper's, the 10°
        // loft at nine tenths of it
        var loop = TaperProfiles.ClosedSpline((10, 10), (-10, 10), (-10, -10), (10, -10));
        var part = Tapered(loop, 4, taper).Value;
        Assert.True(part.IsValid);
        var (volume, resolved) = Steiner(loop, 4, taper);
        Assert.True(Math.Abs(part.Volume - volume) <= resolved, $"{part.Volume} against {volume}, within {resolved}");
        if (taper == 5)
            Assert.Equal(1000.3727, part.Volume, 4);
    }

    [Fact]
    public void A_letter_whose_outline_the_kernel_cant_offset_is_a_failed_result_saying_so()
    {
        // Request 31(a): the letter A tapered 1° over 1 threw "could not be built. The taper may collapse the profile",
        // which isn't why: its hole's offset fails at every distance
        var result = Tapered(TaperProfiles.Letters("A")[0], 1, 1);
        var error = Failed(result, ModelingDiagnostics.TaperNotOffset);
        Assert.Contains("The profile's hole can't be offset in its plane", error.Message);
        Assert.False(error.TryGetValue(DiagnosticValue.Bound, out _));
        Assert.DoesNotContain("collapse", error.Message);
        // The kernel's own failure follows
        Assert.Contains(result.Diagnostics, d => d.Code == ModelingDiagnostics.OffsetFailed);
    }

    [Fact]
    public void A_peanut_drawn_in_fails_where_its_neck_closes()
    {
        // Request 32's second example: two discs of radius 3, centres 5 apart, joined, drawn in 45° over 1.5. Its two arcs
        // meet at the neck; drawn in by d they are circles of radius 3 − d, which stop meeting when 2(3 − d) < 5, at d = 0.5,
        // as far along. Kerf threw "may collapse" (the kernel's offset of the outline leaves nothing at any distance); the
        // outline is now worked out by hand
        var error = Failed(Tapered(TaperProfiles.Peanut(), 1.5, 45), ModelingDiagnostics.TaperChangesShape);
        Assert.Equal(0.5, Bound(error), 6);
        Assert.Contains("loses a corner", error.Message);
        // Short of it, and widening, it builds right
        Assert.True(Tapered(TaperProfiles.Peanut(), 0.45, 45).IsSuccess);
        Assert.True(Tapered(TaperProfiles.Peanut(), 1.5, -45).IsSuccess);
    }

    [Fact]
    public void The_shorthand_throws_the_same_failure()
    {
        var e = Assert.Throws<ModelingException>(() => Solid.ExtrudeTaper(TaperProfiles.ChamferedRectangle(), new Vector3D(0, 0, 2), 45));
        Assert.Equal(ModelingDiagnostics.TaperChangesShape, e.Error.Code);
        Assert.StartsWith("tapered extrude failed: ", e.Message);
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
        var face = Face.Make(Wire.MakePolygon([P(-10, 0), P(-8, h), P(10, 0), P(10, 10), P(-10, 10)]));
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
        var face = Face.Make(Wire.MakePolygon([P(-10, 0), P(-8, 1e-4), P(10, 0), P(10, 10), P(-10, 10)]));
        Assert.True(Tapered(face, 1.5, 45).Value.IsValid);
        var error = Failed(Tapered(face, 3, 45), ModelingDiagnostics.TaperChangesShape);
        Assert.Equal(2, Bound(error), 3);
    }

    [Fact]
    public void Arcs_meeting_corners_are_worked_out_by_hand_and_built_as_before()
    {
        // A D-shaft's flat meets its arc at corners, an L's inner corner is rounded (a concave arc), a plate has a D-shaped
        // hole: each was right on 17855d1ac, and its figure is the outline's own, with no kernel offset (decision 3204)
        Assert.Equal(126.45363961458607, Tapered(TaperProfiles.DShaft(), 10, 5).Value.Volume, 8);
        Assert.Equal(53.43973032958844, Tapered(TaperProfiles.DShaft(), 3, 2).Value.Volume, 8);
        Assert.Equal(214.1422116408937, Tapered(TaperProfiles.RoundedL(), 5, 5).Value.Volume, 8);
        Assert.True(Tapered(TaperProfiles.PlateWithDHole(), 4, 3).Value.IsValid);
    }

    [Fact]
    public void Ordinary_tapers_are_built_as_before()
    {
        // A square, a plate with a hole, a disc, a rounded square and an ellipse, each against its own figure
        var square = Tapered(Face.MakeRect(10, 10), 5, 10).Value;
        Assert.Equal(PolygonTaper(100, 40, 4, 5, 10), square.Volume, 6);
        var t = Math.Tan(10 * Math.PI / 180);
        var disc = Tapered(Face.Make(Wire.MakeCircle(5)), 5, 10).Value;
        var top = 5 - 5 * t;
        Assert.Equal(Math.PI * 5 / 3 * (25 + 5 * top + top * top), disc.Volume, 6);
        var plate = Tapered(Face.MakeRect(20, 12).MakeHoles([Wire.MakeCircle(3)]), 2, 10).Value;
        var hole = Math.PI * 2 / 3 * (9 + 3 * (3 + 2 * t) + (3 + 2 * t) * (3 + 2 * t));
        Assert.Equal(PolygonTaper(240, 64, 4, 2, 10) - hole, plate.Volume, 6);
        // Steiner's formula for a smooth convex outline drawn in by d: A − P·d + π·d²
        var ellipse = Face.Make(Wire.Make(Edge.MakeEllipse(8, 4)));
        var e = Tapered(ellipse, 5, 10).Value;
        var p = ellipse.OuterWire().Length;
        Assert.Equal(ellipse.Area * 5 - p * t * 25 / 2 + Math.PI * t * t * 125 / 3, e.Volume, 5);
    }
}
