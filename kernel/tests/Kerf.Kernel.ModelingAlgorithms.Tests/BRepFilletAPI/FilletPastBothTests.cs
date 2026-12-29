// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Healing.Checks;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepFilletAPI;

/// <summary>
/// A round or chamfer past the ends of both faces beside its edge (lane SCP; decision 3607). Past both is decided where
/// the two sides' stretches past their faces' ends overlap along the edge, not "both somewhere" (FF round 12's N3). Where they do, the
/// algorithm's own result is returned with <c>fillet.past-face-end</c> only where it's proved the round as if both faces went on, cut
/// where the part is; else it's refused, as before. Every expected volume is worked here from the section, not read from the code.
/// </summary>
public class FilletPastBothTests
{
    // Told to go on past a face too narrow for it, which a chamfer is refused for otherwise (decision 89624)
    private static readonly ChamferOptions GoOn = new() { NarrowFaces = NarrowFaceChamfer.Continue };

    private static Shape Box(double x, double y, double z, double l, double w, double h) =>
        Solid.Box(new Point3D(x, y, z), new Point3D(x + l, y + w, z + h)).Value.Shape;

    private static Shape Cut(Shape a, Shape b) => a.Cut(b).Value.Shape;

    private static Edge[] AlongX(Shape s, double y, double z) =>
        [.. s.AllEdges().Where(e => e.AllVertices() is { Length: 2 } v && v.All(p => Math.Abs(p.Point.Y - y) < 1e-9 && Math.Abs(p.Point.Z - z) < 1e-9))];

    private static double Built(Result<ShapeWithHistory<Shape>> made)
    {
        Assert.True(made.IsSuccess, made.IsSuccess ? "" : made.Error!.Message);
        Assert.True(new Analyzer(made.Value.Shape).IsValid());
        return made.Value.Shape.IntegrateVolume().Value;
    }

    // ∫ √(r² − t²) dt
    private static double F(double t, double r) => (t * Math.Sqrt(Math.Max(0, r * r - t * t)) + r * r * Math.Asin(Math.Clamp(t / r, -1, 1))) / 2;

    // The round's depth below the top at y from the edge (y 0, z 10), in its section: r − √(r² − (r − y)²) within r, else nothing
    private static double Depth(double y, double r) => y >= r ? 0 : r - Math.Sqrt(Math.Max(0, r * r - (r - y) * (r - y)));

    // ∫ Depth from a to b (both within r): r(b − a) − ∫ √(r² − (r − y)²) dy, the latter F(r − a) − F(r − b)
    private static double DepthIntegral(double a, double b, double r) => r * (b - a) - (F(r - a, r) - F(r - b, r));

    // What the round takes from a square section w × w at the corner (the fin below, whose top is w wide and front w high): where
    // w ≥ r the whole corner, r²(1 − π/4); else the square less the disc about (r, r), its depth held to w: w up to y*, where the
    // depth falls to w, then the depth
    private static double SquareRemoved(double w, double r)
    {
        if (w >= r)
        {
            return r * r * (1 - Math.PI / 4);
        }
        double star = r - Math.Sqrt(r * r - (r - w) * (r - w));
        return star * w + DepthIntegral(star, w, r);
    }

    // Simpson's rule, n even
    private static double Simpson(Func<double, double> f, double a, double b, int n = 2000)
    {
        double h = (b - a) / n, s = f(a) + f(b);
        for (int i = 1; i < n; i++)
        {
            s += f(a + i * h) * (i % 2 == 1 ? 4 : 2);
        }
        return s * h / 3;
    }

    private static Shape Prism(double z0, double height, params (double X, double Y)[] corners)
    {
        Point3D[] points = [.. corners.Select(c => new Point3D(c.X, c.Y, z0))];
        return Face.FromWire(Wire.Polygon(points, closed: true).Value, planarOnly: true).Value.Extrude(new Vector3D(0, 0, height)).Value.Shape;
    }

    // FF review 4's double taper: its top 3 − x/20 wide (in plan 3 to 1) and its front 3 − x/20 high (its bottom rising 7 to 9) over x
    // 0 to 40, the edge (y 0, z 10) between them. A round of 2.5 runs past both faces' ends for x > 10
    private static Shape DoubleTaper()
    {
        Shape plan = Prism(0, 10, (0, 0), (40, 0), (40, 1), (0, 3));
        Point3D[] side = [new(0, -1, 7), new(40, -1, 9), new(40, -1, 10), new(0, -1, 10)];
        Shape elevation = Face.FromWire(Wire.Polygon(side, closed: true).Value, planarOnly: true).Value.Extrude(new Vector3D(0, 5, 0)).Value.Shape;
        return plan.Intersect(elevation).Value.Shape;
    }

    [Fact]
    public void A_round_past_both_faces_of_the_double_taper_is_its_round_with_the_warning()
    {
        // The section at x is the square of side w = 3 − x/20; along x, dx = −20 dw over w from 3 to 1. Its volume 20 ∫ w² dw, 520/3
        const double r = 2.5;
        Shape fin = DoubleTaper();
        Assert.Equal(520.0 / 3, fin.IntegrateVolume().Value, 1e-9);
        double removed = 20 * (Simpson(w => SquareRemoved(w, r), 1, r) + (3 - r) * SquareRemoved(3, r));
        double want = 520.0 / 3 - removed;
        Assert.Equal(123.1931, want, 1e-4); // FF round 9's table, ChFi3d's own build

        var made = fin.Fillet(AlongX(fin, 0, 10), r);
        Assert.Equal(want, Built(made), 1e-6);
        Diagnostic warned = Assert.Single(made.Diagnostics, d => d.Code == FilletDiagnostics.PastFaceEnd);
        Assert.Equal(Severity.Warning, warned.Severity);
        Assert.Contains("BOTH faces", warned.Message);
        // The faces' far edges aren't along the edge, so the least width found is said, not given as what fits (3197, round 8)
        Assert.False(warned.TryGetValue(DiagnosticValue.Limit, out _));
    }

    [Theory]
    [InlineData(0.9)]
    [InlineData(1.5)]
    public void Smaller_rounds_on_the_double_taper_are_unchanged(double r)
    {
        // At 0.9 it's on both faces everywhere. At 1.5 it's past both for x > 30, but ChFi3d deletes no face of the part there, so
        // nothing asks whether a contact left its face: built right, without the warning, as before (3193, round 7's "not reached")
        Shape fin = DoubleTaper();
        double removed = 20 * (Simpson(w => SquareRemoved(w, r), 1, Math.Max(1, r)) + (3 - Math.Max(1, r)) * SquareRemoved(3, r));
        var made = fin.Fillet(AlongX(fin, 0, 10), r);
        Assert.Equal(520.0 / 3 - removed, Built(made), 1e-6);
    }

    // What the chamfer of d takes from the square w × w: below the line from (0, d) to (d, 0); the whole square where 2w ≤ d
    private static double SquareChamfered(double w, double d) =>
        w >= d ? d * d / 2 : 2 * w <= d ? w * w : w * w - (2 * w - d) * (2 * w - d) / 2;

    [Fact]
    public void A_chamfer_past_both_faces_of_the_double_taper_that_takes_its_end_is_refused()
    {
        // C2.5 takes the whole square section where 2w ≤ 2.5, x ≥ 35: the cut ended the part at x 35 (70.625, warned only as past
        // both). No chamfer as if the faces went on removes the part's end: refused, saying so (SCP review 2's F1; ChFi3d's own result
        // there is invalid)
        Shape fin = DoubleTaper();
        var made = fin.Chamfer(AlongX(fin, 0, 10), 2.5, GoOn);
        Assert.False(made.IsSuccess);
        Assert.Equal(FilletDiagnostics.TooLarge, made.Error!.Code);
        Assert.Contains("removing the part's end", made.Error.Message);
    }

    // The double taper narrowing to `end` at x 40 (both its top's width and its front's height)
    private static Shape DoubleTaper(double end)
    {
        Shape plan = Prism(0, 10, (0, 0), (40, 0), (40, end), (0, 3));
        Point3D[] side = [new(0, -1, 7), new(40, -1, 10 - end), new(40, -1, 10), new(0, -1, 10)];
        Shape elevation = Face.FromWire(Wire.Polygon(side, closed: true).Value, planarOnly: true).Value.Extrude(new Vector3D(0, 5, 0)).Value.Shape;
        return plan.Intersect(elevation).Value.Shape;
    }

    // The reviewer's repro (SCP review 2's F1): past both, what's built keeps the part's whole length, or it's refused. A taper to 0.5
    // at C2.5 lost 12 of the 40, silent but for the past-both warning
    [Theory]
    [InlineData(1.0, 2.5, false)]
    [InlineData(1.0, 2.5, true)]
    [InlineData(0.5, 2.5, false)]
    [InlineData(0.5, 2.5, true)]
    [InlineData(0.5, 1.5, false)]
    [InlineData(0.5, 1.5, true)]
    public void A_cut_past_both_keeps_the_parts_end_or_is_refused(double end, double size, bool chamfer)
    {
        Shape fin = DoubleTaper(end);
        Edge[] edge = AlongX(fin, 0, 10);
        var made = chamfer ? fin.Chamfer(edge, size, GoOn) : fin.Fillet(edge, size);
        if (made.IsSuccess)
        {
            Point3D[] points = [.. made.Value.Shape.AllVertices().Select(static v => v.Point)];
            Assert.Equal(0, points.Min(static p => p.X), 1e-7);
            Assert.Equal(40, points.Max(static p => p.X), 1e-7);
        }
        else
        {
            Assert.Equal(Severity.Error, made.Error!.Severity);
        }
    }

    [Fact]
    public void A_round_past_both_whose_section_survives_is_still_built()
    {
        // R2.5 on the double taper to 1 leaves the corner of the 1 × 1 end (the round's depth at 1 is 0.5): built, as above
        Shape fin = DoubleTaper();
        var made = fin.Fillet(AlongX(fin, 0, 10), 2.5);
        Assert.True(made.IsSuccess);
        Assert.Equal(40, made.Value.Shape.AllVertices().Max(static v => v.Point.X), 1e-7);
    }

    // SCP review 3's R3-1: the end check is local. A rib behind and a foot below the double taper keep faces on the end plane x 40
    // away from the corner; the chamfer of 2.5 still takes the whole of the section beside the corner for x ≥ 35 (it built, warned
    // only as past both, the fin's material in x 30 to 41, y < 3, z > 6 down from 15.833 to 0.208): refused
    [Fact]
    public void Past_both_the_section_beside_the_corner_must_survive_however_much_else_is_on_the_end()
    {
        Shape fin = DoubleTaper().Fuse(Box(0, 1, 4, 2, 2, 4)).Value.Shape.Fuse(Box(0, 1, 0, 40, 2, 5)).Value.Shape;
        var made = fin.Chamfer(AlongX(fin, 0, 10), 2.5, GoOn);
        Assert.False(made.IsSuccess);
        Assert.Contains("removing the part's end", made.Error!.Message);
    }

    // R3-2 (on base too): past one face, 3183's cut took the tail too. The double taper with a block beside its start and a wall
    // behind it (y 6 to 9): the chamfer of 2.5 is past the front's end only, and took the whole section beside the corner for
    // x ≥ 35 (1333.738333, warned as past a face's end): refused, saying so
    [Fact]
    public void Past_one_face_the_section_beside_the_corner_must_survive_too()
    {
        Shape fin = DoubleTaper().Fuse(Box(0, 2.8, 0, 2, 3.2, 10)).Value.Shape.Fuse(Box(0, 6, 0, 40, 3, 10)).Value.Shape;
        var made = fin.Chamfer(AlongX(fin, 0, 10), 2.5, GoOn);
        Assert.False(made.IsSuccess);
        Assert.Contains("removing the part's end", made.Error!.Message);
    }

    // The plain taper's thresholds: the round of 2.5 takes the whole w × w end where its depth at w reaches w, w ≤ 0.7345 (to 0.73
    // refused, to 0.74 built); the chamfer of d on the taper to 1 where 2 ≤ d
    [Theory]
    [InlineData(0.73, 2.5, false, false)]
    [InlineData(0.74, 2.5, false, true)]
    [InlineData(1.0, 1.98, true, true)]
    [InlineData(1.0, 2.02, true, false)]
    public void The_plain_tapers_end_is_kept_or_refused_at_its_threshold(double end, double size, bool chamfer, bool builds)
    {
        Shape fin = DoubleTaper(end);
        Edge[] edge = AlongX(fin, 0, 10);
        var made = chamfer ? fin.Chamfer(edge, size, GoOn) : fin.Fillet(edge, size);
        Assert.Equal(builds, made.IsSuccess);
        if (builds)
        {
            Assert.Equal(40, made.Value.Shape.AllVertices().Max(static v => v.Point.X), 1e-7);
        }
        else
        {
            Assert.Equal(FilletDiagnostics.TooLarge, made.Error!.Code);
        }
    }

    // However it's asked, a chamfer past both faces is warned of once, and says both (merging decisions 88714 and 89621)
    [Theory]
    [InlineData("one length")]
    [InlineData("two lengths")]
    [InlineData("45 degrees")]
    [InlineData("44 degrees")]
    public void A_chamfer_past_both_faces_says_both_once(string how)
    {
        Shape fin = DoubleTaper(1.0);
        Edge edge = Assert.Single(AlongX(fin, 0, 10));
        Face top = fin.AllFaces().Single(static f => f.AllVertices().All(static v => Math.Abs(v.Point.Z - 10) < 1e-9));
        var made = fin.Chamfer([how switch
        {
            "one length" => EdgeChamfer.Symmetric(edge, 1.98),
            "two lengths" => EdgeChamfer.Distances(edge, 1.98, 1.95, top),
            "45 degrees" => EdgeChamfer.DistanceAngle(edge, 1.98, Angle.FromDegrees(45), top),
            _ => EdgeChamfer.DistanceAngle(edge, 1.98, Angle.FromDegrees(44), top),
        }], GoOn);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Diagnostic warned = Assert.Single(made.Diagnostics, static d => d.Code == FilletDiagnostics.PastFaceEnd);
        Assert.True(warned.Message.Contains("BOTH faces", StringComparison.Ordinal), warned.Message);
    }

    [Fact]
    public void The_double_tapers_round_is_unchanged()
    {
        Shape fin = DoubleTaper();
        Assert.Equal(123.1930829, Built(fin.Fillet(AlongX(fin, 0, 10), 2.5)), 1e-6);
    }

    // R3-3: past both on an edge whose end isn't square (the end face at x 40 slanted in plan): not the cut's, and not "a feature
    // such as a hole": built warned, or refused as past both
    [Fact]
    public void Past_both_with_a_slanted_end_isnt_called_a_lost_feature()
    {
        Shape plan = Prism(0, 10, (0, 0), (40, 0), (41, 1), (0, 3));
        Point3D[] side = [new(0, -1, 7), new(41, -1, 9), new(41, -1, 10), new(0, -1, 10)];
        Shape elevation = Face.FromWire(Wire.Polygon(side, closed: true).Value, planarOnly: true).Value.Extrude(new Vector3D(0, 5, 0)).Value.Shape;
        Shape fin = plan.Intersect(elevation).Value.Shape;
        var made = fin.Fillet(AlongX(fin, 0, 10), 2.5);
        if (made.IsSuccess)
        {
            Assert.Contains(made.Diagnostics, d => d.Code == FilletDiagnostics.PastFaceEnd);
        }
        else
        {
            Assert.DoesNotContain("such as a hole", made.Error!.Message);
        }
    }

    // SCP review 2's F3: an edge the cut can't take beside one past both gave a different answer by the edges' order. The double
    // taper's edge at R2.5 and its back bottom edge (slanted to the ends, so not the cut's) at 0.3: the same either way
    [Fact]
    public void Past_both_beside_an_edge_the_cut_cant_take_is_the_same_in_either_order()
    {
        Shape fin = DoubleTaper();
        Edge top = AlongX(fin, 0, 10)[0];
        Edge back = fin.AllEdges().Single(e => e.AllVertices() is { Length: 2 } v && v.Any(p => Math.Abs(p.Point.X) < 1e-9 && Math.Abs(p.Point.Y - 3) < 1e-9 && Math.Abs(p.Point.Z - 7) < 1e-9)
                                              && v.Any(p => Math.Abs(p.Point.X - 40) < 1e-9 && Math.Abs(p.Point.Y - 1) < 1e-9 && Math.Abs(p.Point.Z - 9) < 1e-9));
        var one = fin.Fillet([new EdgeFillet(top, 2.5), new EdgeFillet(back, 0.3)]);
        var two = fin.Fillet([new EdgeFillet(back, 0.3), new EdgeFillet(top, 2.5)]);
        Assert.Equal(one.IsSuccess, two.IsSuccess);
        if (one.IsSuccess)
        {
            Assert.Equal(one.Value.Shape.IntegrateVolume().Value, two.Value.Shape.IntegrateVolume().Value, 1e-6);
            Assert.Contains(one.Diagnostics, d => d.Code == FilletDiagnostics.PastFaceEnd);
            Assert.Contains(two.Diagnostics, d => d.Code == FilletDiagnostics.PastFaceEnd);
        }
        else
        {
            Assert.Equal(one.Error!.Code, two.Error!.Code);
        }
    }

    // FF review 8's N3: a block 40 × 4 × 10, its near top edge (y 0, z 10). A notch through it from the back (y from 1.5) over x a to
    // a + 2 leaves the top 1.5 wide there; a slot through it from below (z up to 8.5) over x b to b + 2 leaves the front 1.5 high there.
    // A round or chamfer of 2 runs past the top's end over the notch and past the front's over the slot
    private static Shape Notched(double a, double b) => Cut(Cut(Box(0, 0, 0, 40, 4, 10), Box(a, 1.5, -1, 2, 3, 12)), Box(b, -1, -1, 2, 6, 9.5));

    // The round of r on the plain block, less the notch and the slot, worked in the section: the block less the corner,
    // 40 (40 − r²(1 − π/4)); the notch takes 2 × 2.5 × 10 less the corner's part of it, y 1.5 to 2; the slot 2 × 4 × 8.5 less the
    // corner's part of it, where the round's depth passes 1.5: (depth − 1.5) for y up to where it's 1.5
    private static double NotchedRound(double r)
    {
        double block = 40 * (40 - r * r * (1 - Math.PI / 4));
        double notch = 2 * (2.5 * 10 - DepthIntegral(1.5, r, r));
        double y0 = r - Math.Sqrt(r * r - (r - 1.5) * (r - 1.5));
        double slot = 2 * (4 * 8.5 - (DepthIntegral(0, y0, r) - 1.5 * y0));
        return block - notch - slot;
    }

    // And the chamfer of d: its depth d − y; into the notch over y 1.5 to d, into the slot where it passes 1.5, y up to d − 1.5
    private static double NotchedChamfer(double d)
    {
        double block = 40 * (40 - d * d / 2);
        double notch = 2 * (2.5 * 10 - (d - 1.5) * (d - 1.5) / 2);
        double slot = 2 * (4 * 8.5 - (d - 1.5) * (d - 1.5) / 2);
        return block - notch - slot;
    }

    [Theory]
    [InlineData(2.0, 32.0)]
    [InlineData(10.0, 12.0)] // touching at x 12, past both nowhere over a length
    [InlineData(32.0, 2.0)]
    public void Past_each_face_on_its_own_stretch_is_built_with_the_warning(double notch, double slot)
    {
        Shape part = Notched(notch, slot);
        var round = part.Fillet(AlongX(part, 0, 10), 2);
        Assert.Equal(NotchedRound(2), Built(round), 1e-6);
        Diagnostic warned = Assert.Single(round.Diagnostics, d => d.Code == FilletDiagnostics.PastFaceEnd);
        Assert.DoesNotContain("BOTH", warned.Message);
        Assert.True(warned.TryGetValue(DiagnosticValue.Limit, out double limit));
        Assert.Equal(1.5, limit, 1e-9);

        var chamfer = part.Chamfer(AlongX(part, 0, 10), 2);
        Assert.Equal(NotchedChamfer(2), Built(chamfer), 1e-6);
        Assert.Single(chamfer.Diagnostics, d => d.Code == FilletDiagnostics.PastFaceEnd);
    }

    // SCP review 2's F4: past each face at the edge's two ends, the notch over x 0 to 2 and the slot over 38 to 40 (or the other way):
    // the chamfer was built without the warning (1402.5, on base too), where the round warns
    [Theory]
    [InlineData(0.0, 38.0)]
    [InlineData(38.0, 0.0)]
    public void Past_each_face_at_the_edges_ends_is_warned_for_a_chamfer_as_for_a_round(double notch, double slot)
    {
        Shape part = Notched(notch, slot);
        var round = part.Fillet(AlongX(part, 0, 10), 2);
        Assert.Equal(NotchedRound(2), Built(round), 1e-6);
        Assert.Single(round.Diagnostics, d => d.Code == FilletDiagnostics.PastFaceEnd);
        var chamfer = part.Chamfer(AlongX(part, 0, 10), 2, GoOn);
        Assert.Equal(NotchedChamfer(2), Built(chamfer), 1e-6);
        Assert.Single(chamfer.Diagnostics, d => d.Code == FilletDiagnostics.PastFaceEnd);
    }

    // SCP review 4's R4-1: Notched(0, 38) with its end slanted in plan (cut off where x > 40 − (y + 1) / 4): the end isn't square, so
    // the end check isn't asked (it refused this; base built it). The chamfer of 2 against the section integrated here: over y, the
    // part's x from 0 (2 over the notch, y ≥ 1.5) to 38 at the chamfer's top 10 − max(0, 2 − y), and from 38 to the slanted end above
    // the slot's ceiling 8.5. Piecewise linear in y, so Simpson is exact between its breaks
    private static Shape SlantedEnd(out Edge[] edge)
    {
        Shape part = Notched(0, 38).Cut(Prism(-1, 12, (40, -1), (38.5, 5), (45, 5), (45, -1))).Value.Shape;
        edge = [.. part.AllEdges().Where(e => e.AllVertices() is { Length: 2 } v && v.All(p => Math.Abs(p.Point.Y) < 1e-9 && Math.Abs(p.Point.Z - 10) < 1e-9))];
        return part;
    }

    // The section integrated over y, its pieces split where it kinks or jumps (y 0.5, 1.5, 2), each piece's notch fixed: the part's x
    // from 0 (2 over the notch, y ≥ 1.5) to 38 under the chamfer's top 10 − max(0, 2 − y), and from 38 to the slanted end, 39.75 −
    // y / 4, above the slot's ceiling 8.5. Quadratic on each piece, so Simpson is exact: 1398.796875 (SCP review 5's rational integral:
    // the part 1477.5, the chamfer 78.703125). Review 4's version took the notch's side at y = 1.5 for the piece below it (a jump of 19
    // at a Simpson end point), and was 0.0031667 low
    private static double SlantedEndChamfer()
    {
        static double Top(double y) => 10 - Math.Max(0, 2 - y);
        static Func<double, double> Section(bool notch) => y => Top(y) * (38 - (notch ? 2 : 0)) + Math.Max(0, Top(y) - 8.5) * (39.75 - y / 4 - 38);
        return Simpson(Section(false), 0, 0.5) + Simpson(Section(false), 0.5, 1.5) + Simpson(Section(true), 1.5, 2) + Simpson(Section(true), 2, 4);
    }

    [Fact]
    public void A_chamfer_past_its_faces_to_a_slanted_end_is_built_as_on_base()
    {
        // Built, as on base, warned as past a face's end (3609's F4); the end check, whose planes are square to the edge, isn't asked
        // at an end that isn't
        Shape part = SlantedEnd(out Edge[] edge);
        var made = part.Chamfer(edge, 2, GoOn);
        Assert.Equal(1398.796875, Built(made), 1e-6);
        Assert.Single(made.Diagnostics, d => d.Code == FilletDiagnostics.PastFaceEnd);
    }

    [Fact]
    public void A_chamfer_past_its_faces_to_a_slanted_end_is_the_chamfer_as_if_they_went_on()
    {
        Shape part = SlantedEnd(out Edge[] edge);
        Assert.Equal(1398.796875, SlantedEndChamfer(), 1e-9);
        Assert.Equal(SlantedEndChamfer(), Built(part.Chamfer(edge, 2, GoOn)), 1e-6);
    }

    [Theory]
    [InlineData(2.0, 2.0)]   // the same place
    [InlineData(2.0, 3.9)]   // overlapping by 0.1
    [InlineData(10.0, 11.95)] // overlapping by 0.05
    public void Past_both_faces_at_one_place_the_round_is_built_and_says_both_and_the_chamfer_is_refused(double notch, double slot)
    {
        // Refused before decision 88714. The round's section there is what is left of the square 1.5 x 1.5: what the notch and the slot
        // both take, y 1.5 to 4 and z 0 to 8.5, is counted once, and the round doesn't reach it
        Shape part = Notched(notch, slot);
        var round = part.Fillet(AlongX(part, 0, 10), 2);
        Assert.Equal(NotchedRound(2) + (2 - Math.Abs(notch - slot)) * 2.5 * 8.5, Built(round), 1e-6);
        Diagnostic warned = Assert.Single(round.Diagnostics, d => d.Code == FilletDiagnostics.PastFaceEnd);
        Assert.Contains("BOTH faces", warned.Message);
        Assert.True(warned.TryGetValue(DiagnosticValue.Limit, out double limit));
        Assert.Equal(1.5, limit, 1e-9);
        var chamfer = part.Chamfer(AlongX(part, 0, 10), 2, GoOn);
        Assert.False(chamfer.IsSuccess);
    }

    [Fact]
    public void Within_both_faces_the_notched_block_is_unchanged()
    {
        // 1.4 fits the top's 1.5 and the front's 1.5 everywhere: no warning
        Shape part = Notched(2, 32);
        var round = part.Fillet(AlongX(part, 0, 10), 1.4);
        Assert.Equal(NotchedRoundWithin(1.4), Built(round), 1e-6);
        Assert.DoesNotContain(round.Diagnostics, d => d.Code == FilletDiagnostics.PastFaceEnd);
    }

    // Within 1.5 the round's corner misses the notch (y ≥ 1.5 > r) and the slot (depth ≤ r < 1.5)
    private static double NotchedRoundWithin(double r) => 40 * (40 - r * r * (1 - Math.PI / 4)) - 2 * 2.5 * 10 - 2 * 4 * 8.5;
}
