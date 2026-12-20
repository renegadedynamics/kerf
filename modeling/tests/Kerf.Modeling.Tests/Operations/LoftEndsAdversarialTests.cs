using Kerf.Construction;
using static Kerf.Modeling.Operations;
using static Kerf.Modeling.Tests.LoftEndsTests;

namespace Kerf.Modeling.Tests;

using Kerf.Modeling;

/// <summary>
/// L5's adversarial cases: arrangements of faces that reviews 8 to 12 of feat/loft-ends-3 built to beat a Tangent or
/// Curvature end's choice of face, kept here once confirmed (built wrong, refused wrongly, or right only by a margin the
/// review probed) where <see cref="LoftEndsTests"/> doesn't already hold them, so every later round meets them. The PR
/// body's attack-class ledger names the test for each class.
/// </summary>
public class LoftEndsAdversarialTests
{
    private static readonly Vector3D X = new(1, 0, 0);
    private static readonly Vector3D Y = new(0, 1, 0);

    private static List<Face> Curved(IShape shape) => [.. shape.Faces().Where(f => !f.ToSurface().Value.TryGetPlane(out _))];

    private static Wire Ring(double r, Point3D center, Vector3D normal) =>
        ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Circle(new Circle3D(Frame3D.At(center, normal.Cross(Y).Magnitude > 1e-9 ? normal.Cross(Y).Normalized() : X, normal), r)).Value]).Value;

    private static SectionCondition End(bool curvature, IEnumerable<Face> faces) =>
        curvature ? new SectionCondition.Curvature(faces) : new SectionCondition.Tangent(faces);

    // Review 11's ring2: a sphere's lower half below the equator z = 0 (radius 10 s), a torus's upper half above it (tube
    // 0.4 R), both upright at the equator: G1 along it, bending differently across it
    private static (List<Face> Below, List<Face> Above) SphereAndTorus(double s)
    {
        var r = 10 * s;
        var level = Frame3D.At(P(0, 0, 0), X, Up);
        return (Curved(Split(new Sphere(r), level, Keep.Bottom).Value), Curved(Split(new Torus(0.6 * r, 0.4 * r), level, Keep.Top).Value));
    }

    [Theory]
    // Review 11's ring2 with both faces given, and round 11's backstop (decision 3278): the two hold every point of the
    // equator and meet G1, bending differently, which a Curvature end can follow on one side only. Each told by the side
    // test's steps, the loft bends as the one beyond, in either order, rising or falling; not refused as disagreeing
    [InlineData(true, true, 1.0)]
    [InlineData(false, false, 1e-3)]
    [InlineData(true, false, 1e4)]
    [InlineData(false, true, 1.0)]
    public void A_sphere_and_a_torus_meeting_G1_at_an_equator_follow_the_one_beyond(bool up, bool aboveFirst, double s)
    {
        var (below, above) = SphereAndTorus(s);
        List<Face> faces = aboveFirst ? [.. above, .. below] : [.. below, .. above];
        var made = Loft([Circle(10 * s, 0), Circle(8 * s, (up ? 8 : -8) * s)], new ModelLoftOptions { Start = new SectionCondition.Curvature(faces) });
        Assert.True(made.IsSuccess, made.Error?.Message);
        var (bending, angle) = Across(made.Value.Part, up ? below : above, Circle(10 * s, 0), Up, 10 * s);
        Assert.InRange(angle, 0, 1e-7);
        Assert.InRange(bending, 0, 1e-6);
        Assert.InRange(made.Value.Report.Start!.CurvatureFromRequested!.Value.Value, 0, 1e-6);
    }

    [Theory]
    // Review 11's S2: given only the face on the loft's own side (ring2 ONLY-UNDER), refused by decision 3275 though right
    // before it; followed again since round 10, with the warning
    [InlineData(true, true, 1.0)]
    [InlineData(false, true, 1e-3)]
    [InlineData(true, false, 1e4)]
    [InlineData(false, false, 1.0)]
    public void A_sphere_or_torus_given_alone_under_the_loft_is_followed_with_a_warning(bool up, bool curvature, double s)
    {
        var (below, above) = SphereAndTorus(s);
        var only = up ? above : below;
        var made = Loft([Circle(10 * s, 0), Circle(8 * s, (up ? 8 : -8) * s)], new ModelLoftOptions { Start = End(curvature, only) });
        Assert.True(made.IsSuccess, made.Error?.Message);
        var (bending, angle) = Across(made.Value.Part, only, Circle(10 * s, 0), Up, 10 * s);
        Assert.InRange(angle, 0, 1e-7);
        if (curvature)
            Assert.InRange(bending, 0, 1e-6);
        Assert.Contains(made.Diagnostics, d => d.Code == ModelingDiagnostics.LoftFaceUnderLoft);
    }

    [Theory]
    // Review 11's S2: a canopy leaving a cylinder deck (radius 40 s, axis y) along an arc of its edge, over the deck: no
    // face lies beyond the edge to give, so the deck is followed, with the warning
    [InlineData(true, 1.0)]
    [InlineData(true, 1e-3)]
    [InlineData(false, 1e4)]
    public void A_canopy_leaving_a_deck_from_its_edge_over_it_follows_the_deck(bool curvature, double s)
    {
        var cylinder = new Cylinder(40 * s, 20 * s, placement: Placement.FromFrame(Frame3D.At(P(0, 0, -40 * s), X, Y))).Shape;
        var deck = cylinder.Faces().Where(f => f.ToSurface().Value.TryGetCylinder(out _)).ToList();
        Wire Arc(double y, double zc)
        {
            var side = zc + Math.Sqrt(1600 - 36) * s - 40 * s;
            return ShapeFactory.FromEdgesInAnyOrder([new ThreePointArc(P(-6 * s, y, side), P(0, y, zc), P(6 * s, y, side)).Edges().First()]).Value;
        }
        var section = Arc(-10 * s, 0);
        var made = SurfaceLoft([section, Arc(0, 6 * s)], new ModelLoftOptions { Start = End(curvature, deck) });
        Assert.True(made.IsSuccess, made.Error?.Message);
        var (bending, angle) = Across(made.Value.Surface, deck, section, Y, 10 * s);
        Assert.InRange(angle, 0, 1e-7);
        if (curvature)
            Assert.InRange(bending, 0, 1e-6);
        Assert.Contains(made.Diagnostics, d => d.Code == ModelingDiagnostics.LoftFaceUnderLoft);
    }

    [Theory]
    // Review 11's S2 and decision 3278: a cylinder boss (radius 10 s, its top edge at z = 10 s filleted 2 s), the loft
    // rising from the fillet's lower edge (z = 8 s). Given the fillet face alone (under the loft), it is followed, with
    // the warning; given every face, the fillet (under) and the wall (beyond) meet G1 only, and the loft bends as the wall,
    // with no warning
    [InlineData(false, true, 1.0)]
    [InlineData(false, false, 1e4)]
    [InlineData(true, true, 1e-3)]
    [InlineData(true, true, 1e4)]
    [InlineData(true, false, 1.0)]
    public void A_loft_rising_from_a_fillet_s_edge_follows_the_fillet_alone_or_the_wall_beside_it(bool all, bool curvature, double s)
    {
        var boss = new Cylinder(10 * s, 10 * s, placement: Placement.FromFrame(Frame3D.At(P(0, 0, 5 * s), X, Up)));
        var top = boss.Edges().Where(e => Math.Abs(e.Center().Z - 10 * s) < 1e-6 * Math.Max(1, s)).ToList();
        var filleted = Fillet(boss, top, 2 * s).Value;
        var fillet = filleted.Faces().Where(f => f.ToSurface().Value.TryGetTorus(out _)).ToList();
        var wall = filleted.Faces().Where(f => f.ToSurface().Value.TryGetCylinder(out _)).ToList();
        var made = Loft([Circle(10 * s, 8 * s), Circle(9 * s, 20 * s)], new ModelLoftOptions { Start = End(curvature, all ? filleted.Faces() : fillet) });
        Assert.True(made.IsSuccess, made.Error?.Message);
        var (bending, angle) = Across(made.Value.Part, all ? wall : fillet, Circle(10 * s, 8 * s), Up, 10 * s);
        Assert.InRange(angle, 0, 1e-7);
        if (curvature)
            Assert.InRange(bending, 0, 1e-6);
        // The fillet named either way: followed alone, or passed over beside the wall (decision 3279: every face is read
        // along each run, where round 11 named it only where its order put it first)
        var warning = Assert.Single(made.Diagnostics, d => d.Code == ModelingDiagnostics.LoftFaceUnderLoft);
        Assert.Contains(all ? "passed over" : "continues", warning.Message);
        Assert.All(made.Value.Report.Start!.Runs, run => Assert.Equal(all ? LoftRunFound.Edge : LoftRunFound.UnderLoft, run.How));
    }

    [Theory]
    // Review 11's S2 (b): a tube's side given, the loft's next section a circle beside the tube and below its top, so the
    // loft leaves the top downward, over the tube: refused for its fold, as before decision 3275, and the warning says
    // which way the loft leaves and what to give
    [InlineData(true, 1.0)]
    [InlineData(false, 1e-3)]
    [InlineData(true, 1e4)]
    public void A_loft_turning_back_over_its_tube_is_refused_saying_which_way_it_leaves(bool curvature, double s)
    {
        var tube = Curved(new Cylinder(5 * s, 10 * s, placement: Placement.FromFrame(Frame3D.At(P(0, 0, -5 * s), X, Up))));
        var made = Loft([Circle(5 * s, 0), Ring(5 * s, P(25 * s, 0, -5 * s), Up)], new ModelLoftOptions { Start = End(curvature, tube) });
        Assert.False(made.IsSuccess);
        Assert.Equal(ModelingDiagnostics.LoftNotProved, made.Error!.Code);
        var warning = Assert.Single(made.Diagnostics, d => d.Code == ModelingDiagnostics.LoftFaceUnderLoft);
        Assert.Contains("along (0, 0, -1)", warning.Message);
    }

    [Theory]
    // Review 10's ring, slanted: a sphere's lower half cut by two planes tilted 30° about the radial, 0.01° apart about
    // 90°, so its piece B along the equator (radius 10 s) is 1.7e-6 mm wide at scale 1e-3, under two hold distances,
    // between the rest of a cylinder or a torus (tube 0.4 R) straddling the equator. B's cut edges cross the section at
    // 30°, and the other face meets them: read by them, round 11's first chooser judged B under the loft and the loft
    // bent as the cylinder, 1 (the torus 1.5) off B. Its edge along the equator decides: refused, as on 17d4162b5
    [InlineData(true)]
    [InlineData(false)]
    public void A_slanted_sliver_on_a_ring_is_judged_by_its_edge_along_the_section(bool cylinder)
    {
        const double s = 1e-3;
        var r = 10 * s;
        var level = Frame3D.At(P(0, 0, 0), X, Up);
        Frame3D Cut(double phi)
        {
            var (radial, t, beta) = (new Vector3D(Math.Cos(phi), Math.Sin(phi), 0), new Vector3D(-Math.Sin(phi), Math.Cos(phi), 0), Math.PI / 6);
            return Frame3D.At(P(r * Math.Cos(phi), r * Math.Sin(phi), 0), radial, t * Math.Cos(beta) + Up * Math.Sin(beta));
        }
        var (p1, p2) = ((90 - 0.005) * Math.PI / 180, (90 + 0.005) * Math.PI / 180);
        var b = Curved(Split(Split(Split(new Sphere(r), level, Keep.Bottom).Value, Cut(p1), Keep.Top).Value, Cut(p2), Keep.Bottom).Value);
        IShape neighbor = cylinder
            ? new Cylinder(r, 3 * s, placement: Placement.FromFrame(Frame3D.At(P(0, 0, -1.5 * s), X, Up)))
            : Split(new Torus(0.6 * r, 0.4 * r), level, Keep.Bottom).Value;
        List<Face> n = [.. Curved(Split(neighbor, Cut(p1), Keep.Bottom).Value), .. Curved(Split(neighbor, Cut(p2), Keep.Top).Value)];
        var made = Loft([Circle(r, 0), Circle(0.7 * r, 10 * s)], new ModelLoftOptions { Start = new SectionCondition.Curvature([.. n, .. b]) });
        Assert.False(made.IsSuccess, "built bending as the neighbor over B");
        Assert.Contains(made.Error!.Code, new[] { ModelingDiagnostics.LoftInexact, ModelingDiagnostics.LoftFacesDisagree });
    }

    // B beyond the section y = 0 (y in [0, 5 s]), tilted 1e-3 rad or bending 3e-6 of 1/size, as LoftEndsTests' Sliver
    private static Face Beyond(double s, bool tilted) => Sliver("under", 10, s, rel: tilted ? 0 : 3e-6, tilt: tilted ? 1e-3 : 0).B;

    private static Wire Line(double y, double s) => ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Line(P(0, y, 0), P(10 * s, y, 0)).Value]).Value;

    // Bending against B and against `under`, at points of the section y (each face within the independent measure's 1e-6
    // of the size of them, so at s >= 1 where the section is a hold distance off B)
    // The angle off B and off `under`, at points of the section y (each held within a millionth of 5 mm at least: B lies up
    // to a hold distance off the section)
    private static (double B, double Under) Turns(Shape loft, Face b, Face under, double y, double s)
    {
        var at = Enumerable.Range(0, 401).Select(i => (P(10 * s * i / 400, y, 0), X)).ToList();
        return (Across(loft, [b], Line(y, s), Y, Math.Max(5 * s, 5), at: at).Angle, Across(loft, [under], Line(y, s), Y, Math.Max(5 * s, 5), at: at).Angle);
    }

    private static (double B, double Under) Bends(Shape loft, Face b, Face under, double y, double s)
    {
        var at = Enumerable.Range(0, 401).Select(i => (P(10 * s * i / 400, y, 0), X)).ToList();
        return (Across(loft, [b], Line(y, s), Y, 5 * s, at: at).Curvature, Across(loft, [under], Line(y, s), Y, 5 * s, at: at).Curvature);
    }

    [Theory]
    // Review 12's narrow neck, by reading, confirmed on 17d4162b5: F, a plane under the loft (y in [-5 s, 0]) with a slot
    // whose near edge runs along the section `neck` hold distances in, the section `inside` hold distances in (deeper
    // than half the neck, B still holding it), B beyond. No step of the side test held, F's nearest edge was the slot's,
    // which said F lay beyond: F was taken and the loft bent as F, 3e-6 off B (16 lofts). Round 11 told F's side by its
    // edge B borders and refused the tilted ones. Now B's edge within the hold distance says B lies beyond, F's (with its
    // slot's edge within it too, a sliver, or alone, under the loft) that it is passed over: the loft carries on B,
    // bending or tilted (decision 3279)
    [InlineData(1.5, 0.9, 1.0, false, true)]
    [InlineData(1.0, 0.6, 1.0, false, false)]
    [InlineData(1.5, 0.9, 1e4, false, false)]
    [InlineData(1.5, 0.9, 1.0, true, true)]
    [InlineData(1.0, 0.6, 1e-3, true, false)]
    public void An_end_inside_a_neck_beside_a_slot_follows_the_face_beyond(double neck, double inside, double s, bool tilted, bool fFirst)
    {
        var holds = 1e-6 * Math.Max(1, 5 * s);
        var b = Beyond(s, tilted);
        Point3D Q(double x, double y) => P(x * s, y, 0);
        var outer = ShapeFactory.Polygon([Q(0, -5 * s), Q(10, -5 * s), Q(10, 0), Q(0, 0)], closed: true).Value;
        var slot = ShapeFactory.Polygon([Q(1, -neck * holds - 200 * holds), Q(1, -neck * holds), Q(9, -neck * holds), Q(9, -neck * holds - 200 * holds)], closed: true).Value;
        var f = ShapeFactory.FromWires(outer, [slot]).Value;
        var y = -inside * holds;
        var made = SurfaceLoft([Line(y, s), Line(-8 * s, s)], new ModelLoftOptions { Start = new SectionCondition.Curvature(fFirst ? [f, b] : [b, f]) });
        Assert.True(made.IsSuccess, made.Error?.Message);
        if (tilted)
        {
            var (toB, toF) = Turns(made.Value.Surface, b, f, y, s);
            Assert.InRange(toB, 0, 1e-7);
            Assert.True(toF > 0.9e-3, $"built as F ({toF:G3} rad off it)");
            return;
        }
        Assert.InRange(made.Value.Report.Start!.CurvatureFromRequested!.Value.Value, 0, 1e-6);
        var (onB, onF) = Bends(made.Value.Surface, b, f, y, s);
        Assert.InRange(onB, 0, 1e-6);
        Assert.True(onF > 2e-6, $"bent as F ({onF:G3} off it)");
    }

    [Theory]
    // Review 12's orientation check: the strip under the loft (a hold distance wide, the section 0.6 of one in) reversed,
    // wound clockwise, or both. Its edges' sides are read through the face's orientation and the edges': both within the
    // hold distance, it is narrower than the tolerance, passed over, and the loft carries on B, bending or tilted
    // (decision 3279; round 11 refused the tilted ones), whichever way the strip is made
    [InlineData("reversed", false)]
    [InlineData("clockwise", false)]
    [InlineData("both", false)]
    [InlineData("reversed", true)]
    [InlineData("clockwise", true)]
    [InlineData("both", true)]
    public void A_strip_under_the_loft_made_either_way_round_is_told_alike(string way, bool tilted)
    {
        const double s = 1;
        var holds = 1e-6 * 5;
        var b = Beyond(s, tilted);
        var plane = new Plane3D(P(0, 0, 0), new Direction3D(0, 0, 1));
        Face Outline(params Point3D[] corners) => ShapeFactory.FromPlane(plane, ShapeFactory.Polygon(corners, closed: true).Value).Value;
        var strip = way == "reversed"
            ? (Face)Outline(P(0, -holds, 0), P(10, -holds, 0), P(10, 0, 0), P(0, 0, 0)).Reversed()
            : Outline(P(0, 0, 0), P(10, 0, 0), P(10, -holds, 0), P(0, -holds, 0));
        if (way == "both")
            strip = (Face)strip.Reversed();
        var y = -0.6 * holds;
        var made = SurfaceLoft([Line(y, s), Line(-8, s)], new ModelLoftOptions { Start = new SectionCondition.Curvature([strip, b]) });
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(0, Value(Assert.Single(made.Diagnostics, d => d.Code == ModelingDiagnostics.LoftFaceSliver), "face"));
        if (tilted)
        {
            var (toB, toStrip) = Turns(made.Value.Surface, b, strip, y, s);
            Assert.InRange(toB, 0, 1e-7);
            Assert.True(toStrip > 0.9e-3, $"built as the strip ({toStrip:G3} rad off it)");
            return;
        }
        Assert.InRange(made.Value.Report.Start!.CurvatureFromRequested!.Value.Value, 0, 1e-6);
        var (onB, onStrip) = Bends(made.Value.Surface, b, strip, y, s);
        Assert.InRange(onB, 0, 1e-6);
        Assert.True(onStrip > 2e-6, $"bent as the strip ({onStrip:G3} off it)");
    }
}
