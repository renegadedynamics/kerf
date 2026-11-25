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
    public void A_draft_and_loft_that_came_out_wrong_fail_saying_how_far_the_loft_strays()
    {
        // Request 32's third example: the upper half of a disc of radius 10, widening 60° over 5.5, keeps its shape, but
        // its draft is wrong and its loft holds 2752.842 where the sides carried straight on hold 2781.635, 1% short. The
        // loft's sides are measured against the taper's (decision 3206): about 0.43 mm off (the review's exact section, one
        // way, 0.421 at 0.41 of the length), past the limit of 0.05 mm, refused, saying so and why it was lofted
        var result = Tapered(TaperProfiles.HalfDisc(), 5.5, -60);
        var error = Failed(result, ModelingDiagnostics.TaperInexact);
        Assert.True(result.TryGetInvalid(out var made));
        Assert.Equal(2752.842, made.Volume, 3);
        Assert.Equal(2781.636, HalfDiscTaper(5.5, 60), 3);
        Assert.True(error.TryGetValue("largest", out var largest));
        Assert.InRange(largest, 0.42, 0.45);
        Assert.Contains("the draft of its sides failed, so Kerf lofted its lines and arcs", error.Message, StringComparison.OrdinalIgnoreCase);
        Assert.Contains("further than the limit of 0.05 mm", error.Message);
        Assert.Contains("That loft holds 1.04% less than its taper's volume, past the 0.1% Kerf accepts, so no limit would accept it", error.Message);
        Assert.DoesNotContain("a larger limit", error.Message);
        Assert.DoesNotContain("smaller taper", error.Message);
        // And indeed no limit does: at 10 mm it is refused by its volume
        var lenient = Extrude([TaperProfiles.HalfDisc()], 5.5, new ExtrudeOptions { Taper = -60, TaperDeviationLimit = 10 });
        var byVolume = Failed(lenient, ModelingDiagnostics.TaperInexact);
        Assert.Contains("past the 0.1% Kerf accepts", byVolume.Message);
    }

    [Fact]
    public void A_letter_lofted_the_same_at_any_taper_is_warned_at_a_tiny_one()
    {
        // The review's: the D's hole's loft is 2.1e-3 off whatever the taper, from 0.001° to 1°, so it's warned at each,
        // the figure its own and not the taper's
        foreach (var taper in new[] { 0.001, 0.25, 1.0 })
            Assert.InRange(Approximate(Tapered(TaperProfiles.Letters("D")[0], 1, taper)).Largest, 1.9e-3, 2.3e-3);
    }

    [Fact]
    public void A_caller_s_limit_decides_how_far_a_loft_may_stray()
    {
        // The D's 2.1e-3 within the default limit is warned; a caller asking for 1e-3 has it refused, with the figure and
        // the limit, and a limit that isn't a distance is misuse
        var d = TaperProfiles.Letters("D")[0];
        var strict = Extrude([d], 1, new ExtrudeOptions { Taper = 1, TaperDeviationLimit = 1e-3 });
        var error = Failed(strict, ModelingDiagnostics.TaperInexact);
        Assert.Contains("further than the limit of 0.001 mm", error.Message);
        Assert.Contains("a larger limit accepts the loft as it is", error.Message);
        // As it does: its volume is within the bound
        Assert.True(Extrude([d], 1, new ExtrudeOptions { Taper = 1, TaperDeviationLimit = 3e-3 }).IsSuccess);
        Assert.True(error.TryGetValue("largest", out var largest));
        Assert.InRange(largest, 1.9e-3, 2.3e-3);
        Assert.Equal(0.05, ExtrudeOptions.Default.TaperDeviationLimit);
        Assert.Throws<ArgumentOutOfRangeException>(() => new ExtrudeOptions { TaperDeviationLimit = -1 });
        Assert.Throws<ArgumentOutOfRangeException>(() => new ExtrudeOptions { TaperDeviationLimit = double.NaN });
    }

    [Fact]
    public void A_refused_loft_carried_alone_names_its_wire_and_the_failure_after_it()
    {
        // The review's: a plate 40 × 20 with the outline of Liberation Sans's P as a hole at (−10, 0), whose loft strays
        // 0.41 mm, and the a's hole at (10, 0), whose loft the kernel can't make, tapered atan(0.0001) over 1. The P's loft
        // is carried alone, its figures its own, marked by wire 1, and the a's failure follows with its own code
        var (p, a) = (TaperProfiles.Letters("P")[0].OuterWire(), TaperProfiles.Letters("a")[0].InnerWires()[0]);
        var (pc, ac) = (p.Center(), a.Center());
        var plate = Face.MakeRect(40, 20).MakeHoles([p.Moved(new Location(new Point3D(-10 - pc.X, -pc.Y, 0))),
                                                     a.Moved(new Location(new Point3D(10 - ac.X, -ac.Y, 0)))]);
        var result = Tapered(plate, 1, Math.Atan(0.0001) * 180 / Math.PI);
        var error = Failed(result, ModelingDiagnostics.TaperInexact);
        Assert.True(error.TryGetValue("wire", out var wire));
        Assert.Equal(1, wire);
        Assert.Contains("the loft of hole 1 of its 2, carried alone as the whole solid couldn't be made", error.Message);
        // Its volume is 0.66% off as well, so no limit would accept it, and none is offered
        Assert.Contains("so no limit would accept it", error.Message);
        Assert.DoesNotContain("a larger limit", error.Message);
        Assert.True(result.TryGetInvalid(out var made));
        Assert.True(error.TryGetValue("volume", out var volume));
        Assert.Equal(made.Volume, volume, 9);
        Assert.Single(made.Solids());
        Assert.Contains(result.Diagnostics.Skip(1), d => d.Code.ToString() == "construction.loft-sections-inconsistent");
    }

    // The warning a taper built approximately carries: its largest and mean deviation, and that it was judged by the tolerance
    private static (double Largest, double Mean) Approximate(Result<Part> result)
    {
        var warning = Assert.Single(result.Diagnostics, d => d.Code == ModelingDiagnostics.TaperApproximate);
        Assert.False(warning.IsError);
        Assert.True(warning.TryGetValue("largest", out var largest));
        Assert.True(warning.TryGetValue("mean", out var mean));
        Assert.True(warning.TryGetValue("tolerance", out var tolerance));
        Assert.Equal(Constants.Tolerance, tolerance);
        Assert.True(largest > tolerance, $"{largest} is within the tolerance, so there is no warning to give");
        Assert.Contains(largest.ToString("G3", System.Globalization.CultureInfo.InvariantCulture) + " mm", warning.Message);
        Assert.True(warning.TryGetValue("limit", out var limit));
        Assert.True(largest <= limit, $"{largest} is past the limit {limit}, so it should have been refused");
        Assert.True(warning.TryGetValue("volume-error", out var volumeError));
        Assert.True(Math.Abs(volumeError) <= 1e-3);
        Assert.DoesNotContain("smaller taper", warning.Message);
        return (largest, mean);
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
    public void A_free_form_side_lofted_inexactly_at_a_corner_is_built_saying_how_far_it_strays()
    {
        // Request 31(b): a cubic Bézier arch closed by a line, 20° over 4: Kerf builds 1421.579 mm³ where the outline drawn
        // in holds 1422.513 (Swarf's figure, by its own offset, Simpson over 80 slices), its loft straying by hundredths
        var result = Tapered(TaperProfiles.Arch(), 4, 20);
        Assert.Equal(1421.579, result.Value.Volume, 3);
        Assert.InRange(Approximate(result).Largest, 0.005, 0.1);
    }

    [Fact]
    public void A_smooth_spline_lofted_inexactly_is_built_saying_how_far_it_strays()
    {
        // Request 31(b): control points (±20, ±5), smooth all round, 10° over 4: Kerf builds 928.877 mm³ where Steiner's
        // figure is 928.893, its sides up to 8e-4 off
        var result = Tapered(TaperProfiles.Stretched(), 4, 10);
        Assert.Equal(928.877, result.Value.Volume, 3);
        Assert.InRange(Approximate(result).Largest, 2e-4, 3e-3);
    }

    [Fact]
    public void The_letter_D_lofted_inexactly_is_built_saying_its_hole_strays()
    {
        // Request 31(b): 16.71 against 16.709 at 1° over 1, which Kerf returned as right with no word; its hole's loft is
        // about 2e-3 off (an independent dense measure of the review found 2.05e-3 away from the corners)
        var result = Tapered(TaperProfiles.Letters("D")[0], 1, 1);
        Assert.Equal(16.7103, result.Value.Volume, 4);
        Assert.InRange(Approximate(result).Largest, 1e-3, 1e-2);
        Assert.True(Assert.Single(result.Diagnostics, d => d.Code == ModelingDiagnostics.TaperApproximate).TryGetValue("wire", out var wire));
        Assert.Equal(1, wire);
        Assert.Contains("the loft of its hole strays", result.Diagnostics.Single(d => d.Code == ModelingDiagnostics.TaperApproximate).Message);
        // The volume's error named as the hole's loft's, not the letter's (whose solid holds 0.0054% more)
        Assert.Contains("The hole's loft holds 0.00462% less than its taper's volume", result.Diagnostics.Single(d => d.Code == ModelingDiagnostics.TaperApproximate).Message);
    }

    // Steiner's figure for a face of smooth closed wires tapered θ over h: each wire offset by d holds A + P·d + π·d², the
    // outer one drawn in and its holes moved out, integrated along the length; and the sides' area (h times the perimeters)
    // times the tolerance, within which a loft right to the tolerance holds it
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
    [InlineData("O", 2.24e-5)]
    [InlineData("o", 2.46e-6)]
    [InlineData("0", 3.77e-6)]
    [InlineData("c", 1.0e-4)]
    public void Letters_are_built_saying_how_far_their_lofts_stray(string letter, double strays)
    {
        // The regression of K3's check, which refused these by their volume, though their lofts are right to a few parts
        // in 10⁷ (the O 16.62929 against Steiner's 16.62928, as 0.10.0-offline.3 built it without a check); and the review's
        // c, whose volume is right to 0.65 of that allowance while its sides stray by 1e-4, the errors cancelling a dozen to
        // one. Each is built, and says how far its sides stray, measured on them (decision 3206), within a fifth: the
        // review's independent dense measure found 2.22e-5, 2.43e-6, 3.73e-6 and 9.9e-5, and the kernel's own section of
        // the c at its middle against the exact offset there 1.003e-4
        var face = TaperProfiles.Letters(letter)[0];
        var result = Tapered(face, 1, letter == "c" ? 2 : 1);
        Assert.True(result.Value.IsValid);
        Assert.InRange(Approximate(result).Largest, strays * 0.8, strays * 1.2);
        if (letter == "O")
        {
            Assert.Equal(16.62929, result.Value.Volume, 5);
            var (volume, resolved) = Steiner(face, 1, 1);
            Assert.True(Math.Abs(result.Value.Volume - volume) <= resolved, $"{result.Value.Volume} against {volume}, within {resolved}");
        }
    }

    [Theory]
    [InlineData(5, 1.98e-6)]
    [InlineData(10, 8.45e-6)]
    [InlineData(-10, 6.97e-6)]
    public void A_smooth_closed_spline_is_built_saying_how_far_its_loft_strays(double taper, double strays)
    {
        // Swarf's spline loop (10, 0), (10, 10), (−10, 10), (−10, −10), (10, −10), (10, 0) over 4: refused by K3's check at
        // 1000.3727 against 1000.3726 (5°). Built, its sides measured: past the tolerance by 2 to 8 times, said so
        var loop = TaperProfiles.ClosedSpline((10, 10), (-10, 10), (-10, -10), (10, -10));
        var result = Tapered(loop, 4, taper);
        Assert.True(result.Value.IsValid);
        Assert.InRange(Approximate(result).Largest, strays * 0.8, strays * 1.2);
        if (taper == 5)
            Assert.Equal(1000.3727, result.Value.Volume, 4);
    }

    [Fact]
    public void A_loft_further_from_the_taper_than_the_limit_is_refused()
    {
        // Liberation Sans's t, 1° over 1: its loft strays about half a millimetre (0.54; the review's dense measure found
        // 0.54 too), past the limit of 0.05 mm: refused, carrying it, saying why it was lofted and what holds
        var result = Tapered(TaperProfiles.Letters("t")[0], 1, 1);
        var error = Failed(result, ModelingDiagnostics.TaperInexact);
        Assert.Contains("came out wrong", error.Message);
        Assert.Contains("Kerf lofts a profile with free-form sides", error.Message);
        Assert.Contains("Kerf can't loft this outline nearer the taper than that", error.Message);
        Assert.Contains("Drawn as lines and arcs its sides may be drafted exactly instead", error.Message);
        Assert.DoesNotContain("smaller taper", error.Message);
        Assert.True(error.TryGetValue("volume", out var volume));
        Assert.True(result.TryGetInvalid(out var made));
        Assert.Equal(made.Volume, volume, 9);
    }

    [Fact]
    public void A_taper_whose_loft_is_within_the_tolerance_is_built_with_no_warning()
    {
        // The same loop 1° over 1, its sides within 1e-7 of the taper's, and an ellipse, lofted
        var loop = TaperProfiles.ClosedSpline((10, 10), (-10, 10), (-10, -10), (10, -10));
        Assert.Equal(259.4998, Clean(Tapered(loop, 1, 1)).Volume, 4);
        Assert.Equal(421.3079, Clean(Tapered(Face.Make(Wire.Make(Edge.MakeEllipse(8, 4))), 5, 10)).Volume, 4);
    }

    [Fact]
    public void A_hole_reaching_through_the_wall_is_built_with_the_warning_of_the_loft_that_strays()
    {
        // The review's: the stretched spline with a hole of radius 1 at (0, 3.2), 10° over 4, which the widening hole
        // breaks through the wall of. Each wire's loft is measured on its own; the outer one's strays, and is named
        var face = TaperProfiles.Stretched().MakeHoles([Wire.MakeCircle(1).Moved(new Location(new Point3D(0, 3.2, 0)))]);
        var result = Tapered(face, 4, 10);
        Assert.True(result.IsSuccess);
        Assert.InRange(Approximate(result).Largest, 2e-4, 3e-3);
        Assert.True(result.Diagnostics.Single(d => d.Code == ModelingDiagnostics.TaperApproximate).TryGetValue("wire", out var wire));
        Assert.Equal(0, wire);
    }

    [Fact]
    public void A_hole_whose_loft_cant_be_made_fails_with_the_loft_s_own_code_and_no_figures()
    {
        // The review's: a plate 40 × 20 with the D's hole at (−10, 0) and the a's at (10, 0), tapered atan(0.013) over 1.
        // The D's loft was wrong and the a's then failed, and the failure gave the D hole's figures as if the profile's. Now
        // the D's loft is measured and is no failure, and the a's fails as itself
        var (d, a) = (TaperProfiles.Letters("D")[0].InnerWires()[0], TaperProfiles.Letters("a")[0].InnerWires()[0]);
        var (dc, ac) = (d.Center(), a.Center());
        var plate = Face.MakeRect(40, 20).MakeHoles([d.Moved(new Location(new Point3D(-10 - dc.X, -dc.Y, 0))),
                                                     a.Moved(new Location(new Point3D(10 - ac.X, -ac.Y, 0)))]);
        var result = Tapered(plate, 1, Math.Atan(0.013) * 180 / Math.PI);
        Assert.False(result.IsSuccess);
        Assert.NotEqual(ModelingDiagnostics.TaperInexact, result.Error!.Code);
        Assert.False(result.Error.TryGetValue("volume", out _));
        Assert.False(result.TryGetInvalid(out _));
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
