// K3e: tapers correct in every case (decisions 2936 to 2939). Each taper here was refused on K3d's merge into
// integration/offline (755bdfe38): as `taper-not-offset` where the kernel couldn't offset the outline, which the shape
// check, the volume and the far cap then needed, or lofted and warned where a free-form side's offset folded partway.
// The outline is now followed exactly with no kernel offset, a free-form side carried on past its end round its circle
// of curvature.
using System.Globalization;
using Kerf.Modeling.Tests.Topology;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests;

using Kerf.Modeling;

public class TaperExactTests
{
    private static Point3D P(double x, double y) => new(x, y, 0);

    private static Result<Part> Tapered(Face face, double length, double taper, Vector3D? slant = null) => slant is { } s
        ? Extrude([face], s.Magnitude, new ModelExtrudeOptions { Taper = Angle.FromDegrees(taper), Direction = s })
        : Extrude([face], length, new ModelExtrudeOptions { Taper = Angle.FromDegrees(taper) });

    private static Face Letter(string letter, double size = 10) => TaperProfiles.Letters(letter, size)[0];

    // ---- Refused as taper-not-offset on K3d, now ruled clean (decisions 2936, 2937) ----

    public static TheoryData<string, double, double> FormerlyNotOffset => new()
    {
        { "A", 1, 1 }, { "B", 1, 1 }, { "G", 1, 1 }, { "M", 1, 1 }, { "N", 1, 1 }, { "Q", 1, 1 }, { "R", 1, 1 }, { "S", 1, 1 },
        { "W", 1, 1 }, { "a", 1, 1 }, { "e", 1, 1 }, { "s", 1, 1 }, { "2", 1, 1 }, { "3", 1, 1 },
        { "8", 0.5, 1 }, { "g", 0.5, 1 }, { "&", 1, 1 }, { "b", 1, 1 }, { "h", 1, 1 },
    };

    [Theory]
    [MemberData(nameof(FormerlyNotOffset))]
    public void Letters_whose_outline_the_kernel_couldnt_offset_are_ruled_clean(string letter, double taper, double length)
    {
        // Their corners sit within a degree of tangent where a font's quadratic Béziers meet their lines, and the kernel's
        // offset of the outline failed at every distance; each corner now meets where its sides' offsets cross, a
        // free-form side carried on round its circle of curvature where it must be, and the referee measures every wire
        // within 1e-7
        TaperRuledTests.Ruled(Letter(letter), length, taper, 8e-8);
    }

    [Fact]
    public void The_A_whose_offset_failed_at_every_distance_is_built_to_its_taper()
    {
        // Request 31(a)'s letter: its hole's offset failed at every distance, so it was refused (TaperCheckTests' first
        // form). Ruled, its volume is its taper's: K3e's probe worked it out apart from Kerf's taper code, as Simpson's rule
        // over 32 pieces on the shoelace areas of its outline's sections, each made from polylines of 4,000 points an edge
        // offset by their own normals and met at their corners, which gave 13.9640379 (A_VOLUME_CHECK)
        var made = Tapered(Letter("A"), 1, 1);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.DoesNotContain(made.Diagnostics, d => d.Code == ModelingDiagnostics.TaperApproximate);
        Assert.True(made.Value.IsValid);
        Assert.Equal(13.9640379186, made.Value.Volume, 1e-7 * 14);
    }

    // ---- K3b: right tapers K3 refused ----

    public static TheoryData<string, double, double> RandomPolygons => new()
    {
        // The K3 review's random trials refused so (tapers-review4-arith.txt): each its corners, the length it was tapered
        // 30° over, and the review's own reference volume, worked out apart from Kerf
        { "3.769264922168427,-1.866498034364502;4.021364823527581,-5.739668714477634;-2.8005225822323663,-3.5047646485613364;-6.78856175980063,-2.3512638457259767;-1.8859576468604384,0.2890316962728306;-5.577614774849841,3.4232948872681246;-3.8653834934131384,2.7094282248429784;0.8319539570592445,4.266621051865349;1.448834888773626,2.72271296467819;2.0658996720292024,1.1788783495524422", 0.2655827904288675, 13.762086089420196 }, // trial 182
        { "3.2599274755938694,2.553531315338846;0.9239069033769418,2.5637901170858948;-0.3444643263694679,2.983809479590751;-1.6128770512793462,3.40370351457351;-2.384237383723931,2.587878157280092;-1.6528142143544569,1.1058848145030957;-4.205709747517472,0.8462309752306716;-2.3658062773498045,-1.2104152839244517;-3.941611212433968,-2.2720589230040615;-2.317972175195196,-4.703762802767721;1.5029766463609795,-4.8590437081923765;2.737793697472013,-2.4287697867053946;5.742249464924016,-0.6900004513260538", 0.7300078744301545, 31.75983468136216 }, // trial 997
        { "5.114800564898837,-1.5718289182912333;2.170533228922419,-6.025821310227036;-0.7742192098377664,-10.479492991832632;-3.936279732338591,7.735426305875309;1.2769654971632172,2.6203806437423607;5.771202039625617,9.250534308917443;6.286011686024188,4.666583104400508;9.705582119363422,2.425919103877036", 1.3345339555468814, 114.72049487293746 }, // trial 1527
        { "8.692331887861604,-5.192054650296811;-1.3610705867376145,-9.276262653240845;-3.855274289666722,-2.8537720838197442;-7.330669286149897,-0.14790582511483263;-6.165645330125835,2.559838444244132;-4.207760354098901,7.924382075761418;0.9741464107264699,5.758101582979752;5.40906622597455,7.2942612607937365;3.389873810904044,2.821929486345568;6.202807089528512,4.7973455702851435;9.01610742295483,6.772238875915482", 1.418773002170814, 226.8095079393487 }, // trial 1587
        { "4.696204383870788,-3.9897310386562808;-1.2080332345117097,-2.678379666989597;-3.0995620775073744,-3.6166288347829862;-3.6064432332720315,-3.8053991168969157;-2.891186069413039,-2.941270824179418;-2.175790270539291,-2.0772573013221303;-6.044429784364659,3.3425759898120124;-1.2889145431258058,1.610642581504277;1.9357475246544151,1.8464798326466114", 0.12361211856465584, 4.217327563319873 }, // trial 1752
        { "1.9491609627591677,3.6426339361328854;-0.15269653705959513,1.6015163731060695;-1.8406508585109222,0.9630655528163276;-3.528537933854125,0.3244369736529582;-5.21154499538068,-3.9600468612483777;1.2163838232158406,-1.1081180694892108;8.575036128451323,-2.086430174373532", 1.0789113164294484, 31.35423855315553 }, // trial 2307
        { "2.626547710937355,0.31652482267935345;-1.1633579925039859,7.793757359512014;-5.901093748742596,0.6874302217053294;-4.632463375221466,-0.0530919478718044;-3.3637339692865624,-0.7934444333620961;-7.501899885373711,-3.4810195290063324;-1.0990427358475037,-6.253356137774805;0.7842204322181999,-8.40582063708711;4.02436754227838,-2.571029322686444;2.254596221252083,-0.985304480740404", 0.2588206623969869, 21.52057325362914 }, // trial 2582
    };

    [Theory]
    [MemberData(nameof(RandomPolygons))]
    public void Random_polygons_K3_refused_are_built_to_the_reviews_volume(string corners, double length, double reference)
    {
        // K3b: K3 turned down their draft and lofted them to a far wire from the kernel's Offset2D, which failed
        // offset.not-planar, so they were refused as taper-not-offset. Each side is now a plane, ruled exactly, and the far
        // end worked out by hand (decision 2939)
        var points = corners.Split(';').Select(c => c.Split(',')).Select(xy => P(double.Parse(xy[0], CultureInfo.InvariantCulture), double.Parse(xy[1], CultureInfo.InvariantCulture)));
        var face = global::Kerf.Construction.ShapeFactory.FromWire(global::Kerf.Construction.ShapeFactory.Polygon([.. points], closed: true).Value).Value;
        var made = Tapered(face, length, 30);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.DoesNotContain(made.Diagnostics, d => d.Code == ModelingDiagnostics.TaperApproximate);
        Assert.True(made.Value.IsValid);
        Assert.Equal(reference, made.Value.Volume, 1e-10 * reference);
    }

    // ---- A free-form side carried on round its circle of curvature (decision 2936) ----

    [Fact]
    public void A_free_form_side_runs_on_round_its_circle_of_curvature_to_a_mitred_corner()
    {
        // A square whose lower right is a Bézier from (0, 0) to (10, 10), leaving (0, 0) along (6, 2) and arriving along
        // (0, 4), widened 10° over 4: both its corners turn left, so moved out the sides' offsets part, and each corner is
        // where the line's offset meets the Bézier's run-on round its end's circle of curvature (decision 2936, rule C),
        // that circle moved out by d. Worked out by hand from the poles: a cubic's curvature at its start is
        // (2/3)·|P1 − P0 × P2 − P1| / |P1 − P0|³, and at its end (2/3)·|P2 − P1 × P3 − P2| / |P3 − P2|³
        var face = global::Kerf.Construction.ShapeFactory.FromWire(global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Line(P(-10, 10), P(-10, 0)).Value, global::Kerf.Construction.ShapeFactory.Line(P(-10, 0), P(0, 0)).Value,
                                        new Bezier(P(0, 0), P(6, 2), P(10, 6), P(10, 10)).Edge, global::Kerf.Construction.ShapeFactory.Line(P(10, 10), P(-10, 10)).Value]).Value).Value;
        var part = Tapered(face, 4, -10);
        Assert.True(part.IsSuccess, part.Error?.Message);
        var d = 4 * Math.Tan(10 * Math.PI / 180);
        // At (0, 0): curvature (2/3)·16 / 40^1.5, the centre 1/κ along the left normal (−2, 6)/√40; moved out, the circle's
        // radius is 1/κ + d, and it meets the bottom's y = −d on the side nearer the start (going back from it, the
        // offset falls from −0.95·d towards the circle's lowest point)
        var r0 = 1 / (2.0 / 3 * 16 / Math.Pow(40, 1.5));
        var (cx, cy) = (-2 * r0 / Math.Sqrt(40), 6 * r0 / Math.Sqrt(40));
        var bottom = new Point3D(cx + Math.Sqrt((r0 + d) * (r0 + d) - (cy + d) * (cy + d)), -d, 4);
        // At (10, 10): curvature (2/3)·16 / 64 = 1/6, the centre (4, 10); moved out to radius 6 + d, it meets the top's
        // y = 10 + d at x = 4 + √((6 + d)² − d²), just short of the tangent rule's 10 + d
        var top = new Point3D(4 + Math.Sqrt((6 + d) * (6 + d) - d * d), 10 + d, 4);
        Assert.True(top.X < 10 + d - 1e-4);
        var far = part.Value.Vertices().Select(v => v.Point).Where(p => Math.Abs(p.Z - 4) < 1e-9).ToList();
        Assert.Contains(far, p => p.DistanceTo(bottom) < 1e-7);
        Assert.Contains(far, p => p.DistanceTo(top) < 1e-7);
        TaperRuledTests.Ruled(face, 4, -10, 8e-8);
    }

    // ---- K-7: a fold partway is a change of shape at its height, and a side that doesn't fold isn't said to (decision 2938) ----

    // The blob's tightest convex radius, worked out from its curve's own derivatives densely and refined by golden
    // sections, apart from TaperTrace: where a convex side moved in by its radius folds
    private static double BlobsTightestRadius()
    {
        var edge = TaperProfiles.Blob().OuterWire().Value.Edges().Single();
        Assert.True(edge.TryGetCurve(out var curve, out var range));
        double Curvature(double t)
        {
            var c = curve!.Derivatives(t, 2);
            var speed = Math.Sqrt(c.FirstDerivative.X * c.FirstDerivative.X + c.FirstDerivative.Y * c.FirstDerivative.Y);
            return (c.FirstDerivative.X * c.SecondDerivative.Y - c.FirstDerivative.Y * c.SecondDerivative.X) / (speed * speed * speed);
        }
        // The blob runs anticlockwise, so its convex stretches turn left: the most positive curvature
        var (lo, hi) = (range.Minimum, range.Maximum);
        var best = Enumerable.Range(0, 20001).Select(k => lo + (hi - lo) * k / 20000).MaxBy(Curvature);
        double a = Math.Max(lo, best - (hi - lo) / 20000), b = Math.Min(hi, best + (hi - lo) / 20000);
        for (int k = 0; k < 200; k++)
        {
            var (m1, m2) = (a + (b - a) * 0.381966, a + (b - a) * 0.618034);
            if (Curvature(m1) > Curvature(m2)) b = m2; else a = m1;
        }
        return 1 / Curvature((a + b) / 2);
    }

    [Theory]
    [InlineData(15, 0, 0)]
    [InlineData(15, -2, 3)]
    [InlineData(30, 0, 0)]
    public void A_convex_side_drawn_in_past_its_radius_changes_shape_where_it_folds(double taper, double sx, double sy)
    {
        // The blob narrowing: its tightest convex stretch, of radius r, folds once the taper has moved it in by r, which is
        // r / tan(taper) along, a cusp forming there and the outline crossing itself past it
        var radius = BlobsTightestRadius();
        Assert.InRange(radius, 1.2, 1.21);
        var blob = TaperProfiles.Blob();
        var slant = new Vector3D(sx, sy, 6);
        var result = Tapered(blob, 6, taper, slant);
        Assert.False(result.IsSuccess);
        Assert.Equal(ModelingDiagnostics.TaperChangesShape, result.Error!.Code);
        Assert.Contains("folds back on itself", result.Error.Message);
        Assert.True(result.Error.TryGetValue(DiagnosticValue.Bound, out var bound));
        Assert.Equal(radius / Math.Tan(taper * Math.PI / 180), bound, 1e-6 * bound);
        // Short of it, the same taper is ruled clean
        TaperRuledTests.Ruled(blob, 0.98 * bound, taper, 8e-8, slant.Normalized() * (0.98 * bound));
    }

    [Theory]
    [InlineData(-15, -2, 3)]
    [InlineData(-30, 0, 0)]
    public void A_convex_side_widened_doesnt_fold_and_is_ruled(double taper, double sx, double sy)
    {
        // K-7: the blob slanted (−2, 3, 4) widening 15° was lofted and warned 7.9e-3 mm off, K3d's fold guard taking its
        // tightest convex stretch (radius 1.207) for one that folds once moved out by its radius. Moved out, a convex side
        // grows and never folds (its concave stretches, of radius 33, would fold only 33 out), so it is ruled clean
        TaperRuledTests.Ruled(TaperProfiles.Blob(), 4, taper, 8e-8, new Vector3D(sx, sy, 4));
    }

    [Fact]
    public void A_fold_is_found_at_the_same_distance_whatever_the_taper()
    {
        // Liberation Sans's P widening: its hole is drawn in, and the tightest convex stretch of its counter folds once
        // moved in by its radius, whatever the taper and length; each refusal's bound times the taper's tangent is that
        // distance. The kernel's offset, which K3d judged the shape by, saw the cusp's corners at the same distance
        // (1.00754, "32 corners where the profile's has 2"); the first form of the trace, which asked for touching
        // pieces, read 1.0089 to 1.0163 (decision 2937)
        var moved = new List<double>();
        foreach (var (taper, length) in new[] { (-48.0, 1.0), (-55.0, 1.0), (-45.0, 1.5), (-30.0, 2.0) })
        {
            var result = Tapered(Letter("P"), length, taper);
            Assert.False(result.IsSuccess);
            Assert.Equal(ModelingDiagnostics.TaperChangesShape, result.Error!.Code);
            Assert.Contains("The profile's hole", result.Error.Message);
            Assert.True(result.Error.TryGetValue(DiagnosticValue.Bound, out var bound));
            moved.Add(bound * Math.Tan(-taper * Math.PI / 180));
        }
        Assert.InRange(moved.Max() - moved.Min(), 0, 1e-8);
        Assert.Equal(1.00754, moved[0], 5e-6);
    }

    [Theory]
    [InlineData(1e-7, -1)]
    [InlineData(1e-7, -15)]
    [InlineData(1e-6, -5)]
    [InlineData(1e-5, -5)]
    public void A_line_meeting_a_Bezier_nearly_tangent_widened_is_ruled(double theta, double taper)
    {
        // Widening, the corner's offsets part and both sides are carried on: the line as itself, the Bézier along its
        // tangent, to a crossing within a millionth of a radian. K3d's kernel offset failed at every distance, and the
        // first form of the trace read the corner as lost (a free-form side held at its end for a little way past it)
        var face = global::Kerf.Construction.ShapeFactory.FromWire(global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Line(P(-10, 0), P(0, 0)).Value, new Bezier(P(0, 0), P(5, 5 * Math.Tan(theta)), P(10, 5), P(10, 10)).Edge,
                                        global::Kerf.Construction.ShapeFactory.Line(P(10, 10), P(-10, 10)).Value, global::Kerf.Construction.ShapeFactory.Line(P(-10, 10), P(-10, 0)).Value]).Value).Value;
        TaperRuledTests.Ruled(face, 4, taper, 8e-8);
    }

    [Fact]
    public void A_rational_side_carried_on_past_its_end_is_ruled()
    {
        // A rational Bézier (weights 1, 3, 1) leaving the line's end at a corner of 27°, widened: its run-on, a line, isn't a
        // rational span of its weights, so it is approximated within 1e-7 as an ellipse is, and carried on (decision 2936)
        var face = global::Kerf.Construction.ShapeFactory.FromWire(global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Line(P(-10, 10), P(-10, 0)).Value, global::Kerf.Construction.ShapeFactory.Line(P(-10, 0), P(0, 0)).Value,
                                        new Bezier([P(0, 0), P(8, 4), P(10, 10)], [1, 3, 1]).Edge, global::Kerf.Construction.ShapeFactory.Line(P(10, 10), P(-10, 10)).Value]).Value).Value;
        TaperRuledTests.Ruled(face, 4, -10, 8e-8);
    }

    [Theory]
    [InlineData(5)]
    [InlineData(-5)]
    public void A_free_form_edge_that_stops_at_its_end_is_refused_in_words(double taper)
    {
        // A Bézier whose first control point is its start: its speed falls to nothing there, so it has no tangent and no
        // normal there to be moved along. K3d threw the kernel's "vector has zero norm" through the taper's words; it is
        // now refused as taper-not-offset, saying why and what helps, with no kernel text
        var face = global::Kerf.Construction.ShapeFactory.FromWire(global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Line(P(-10, 0), P(0, 0)).Value, new Bezier(P(0, 0), P(0, 0), P(10, 5), P(10, 10)).Edge,
                                        global::Kerf.Construction.ShapeFactory.Line(P(10, 10), P(-10, 10)).Value, global::Kerf.Construction.ShapeFactory.Line(P(-10, 10), P(-10, 0)).Value]).Value).Value;
        var result = Tapered(face, 4, taper);
        Assert.False(result.IsSuccess);
        Assert.Equal(ModelingDiagnostics.TaperNotOffset, result.Error!.Code);
        Assert.Contains("stops at a point, its speed falling to nothing", result.Error.Message);
        Assert.DoesNotContain("zero norm", result.Error.Message);
    }
}
