// Sewing (lane SEW of 0.13.0, decisions 94501 to 94505): Enclose's tolerance and its openings, the warning for a gap closed
// past the faces' own tolerances, Sew of any faces, Openings and TangentChain. Every volume, gap and length is checked
// against a closed form worked out here.
using Kerf.Construction;
using Kerf.Meshing;
using Xunit.Abstractions;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Operations;

public class SewingTests(ITestOutputHelper output)
{
    private static Point3D P(double x, double y, double z) => new(x, y, z);

    private static Edge Line(Point3D a, Point3D b) => ShapeFactory.Line(a, b).Value;

    private static Edge Circle(double r, double z) =>
        ShapeFactory.Circle(new Circle3D(Frame3D.At(P(0, 0, z), new Vector3D(1, 0, 0), new Vector3D(0, 0, 1)), r)).Value;

    private static Face Quad(params Point3D[] corners) =>
        ShapeFactory.FromWire(ShapeFactory.Polygon(corners, closed: true).Value, planarOnly: true).Value;

    private static double V(Diagnostic d, string name) => d.TryGetValue(name, out var value) ? value : double.NaN;

    // The box 20 × 20 × 10's six faces, the top first
    private static List<Face> BoxFaces()
    {
        Part box = new Box(20, 20, 10);
        return [.. box.Faces().OrderByDescending(f => f.Center().Z)];
    }

    private static Face Moved(Face face, Vector3D by) => face.Moved(Placement.Translation(by));

    private static IShape[] Shapes(IEnumerable<Face> faces) => [.. faces.Select(f => (IShape)f)];

    private void Say<T>(string what, Result<T> made)
    {
        output.WriteLine($"{what}: {(made.IsSuccess ? "made" : "failed")}");
        foreach (var d in made.Diagnostics)
            output.WriteLine($"  {d}");
    }

    // A tube of radius 5 from z = 0 to 10, a network of three circles and four lines
    private static NetworkSurface Tube()
    {
        var sections = new[] { 0.0, 4, 10 }.Select(z => (IShape)Circle(5, z)).ToList();
        var rails = Enumerable.Range(0, 4).Select(j => Math.PI / 2 * j)
            .Select(a => (IShape)Line(P(5 * Math.Cos(a), 5 * Math.Sin(a), 0), P(5 * Math.Cos(a), 5 * Math.Sin(a), 10))).ToList();
        return NetworkSurface.Make(sections, rails).Value;
    }

    // ---- Enclose: openings ----

    [Fact]
    public void A_missing_face_is_one_opening_whose_loop_patches_it()
    {
        var faces = BoxFaces();
        var made = Enclose(Shapes(faces.Skip(1)));
        Say("box without its top", made);
        Assert.Equal(ModelingDiagnostics.EncloseOpen, made.Error!.Code);
        Assert.Equal(4, V(made.Error, "count"));
        Assert.Equal(1, V(made.Error, "openings"));
        var opening = Assert.Single(made.Diagnostics, d => d.Code == ModelingDiagnostics.EncloseOpening);
        Assert.Equal(Severity.Info, opening.Severity);
        Assert.Equal(4, V(opening, "edges"));
        // The only opening: its gap is from its own other edges, at most 10 (a side's middle from the corners beside it)
        Assert.Equal(10, V(opening, "gap"), 1e-9);

        // The same from Openings, and its loop spans the top: the box again
        var found = Openings(Shapes(faces.Skip(1))).Value;
        var only = Assert.Single(found);
        Assert.Equal(4, only.Edges.Length);
        Assert.Equal(10, only.Gap!.Value.Value, 1e-9);
        // Every knot span, every peak refined, uncapped: measured (decisions 94507, 97601)
        Assert.Equal(FigureBasis.Measured, only.Gap!.Value.Basis);
        Assert.NotNull(only.Loop);
        Assert.Equal(80, only.Edges.Sum(e => e.Length), 9);
        var lid = Patch.Make([only.Loop!]).Value;
        var closed = Enclose([.. Shapes(faces.Skip(1)), lid]);
        Assert.True(closed.IsSuccess, string.Join("; ", closed.Diagnostics));
        Assert.Equal(4000, closed.Value.Volume, 9);
        // Only the info stating the sewing tolerance applied (decision 97803): 1e-6, the floor
        Assert.Equal(new AppliedTolerance(1e-6, ToleranceTerm.Floor), AppliedTolerance.From(Assert.Single(closed.Diagnostics, d => d.Code == ModelingDiagnostics.ToleranceApplied)));
        Assert.Empty(closed.Diagnostics.Where(d => d.Severity != Severity.Info));
        // An edge picked on the faces given finds its opening
        var picked = faces[1].Edges().MaxBy(e => e.Center().Z);
        Assert.Contains(found, o => o.Contains(picked));
    }

    [Fact]
    public void A_seam_left_open_is_two_openings_with_its_gap_and_closes_with_a_tolerance_past_it()
    {
        // The top lifted 0.03 off the walls: its rim and the walls' rim, two loops 0.03 apart all round
        var faces = BoxFaces();
        double g = 0.03;
        List<Face> given = [Moved(faces[0], new Vector3D(0, 0, g)), .. faces.Skip(1)];
        var made = Enclose(Shapes(given));
        Say("top lifted 0.03", made);
        Assert.Equal(ModelingDiagnostics.EncloseOpen, made.Error!.Code);
        Assert.Equal(8, V(made.Error, "count"));
        Assert.Equal(2, V(made.Error, "openings"));
        var openings = made.Diagnostics.Where(d => d.Code == ModelingDiagnostics.EncloseOpening).ToList();
        Assert.Equal(2, openings.Count);
        foreach (var o in openings)
        {
            Assert.Equal(4, V(o, "edges"));
            Assert.Equal(g, V(o, "gap"), 1e-9);
            Assert.True(Math.Abs(V(o, "z") - 5) < 1e-9 || Math.Abs(V(o, "z") - 5 - g) < 1e-9);   // the box runs from z = -5 to 5
        }
        Assert.Contains("0.03", made.Error.Message);

        // A tolerance past the gap sews it, saying so with the gap
        var sewn = Enclose(Shapes(given), new EncloseOptions { Tolerance = 0.05 });
        Say("sewn within 0.05", sewn);
        Assert.True(sewn.IsSuccess);
        Assert.True(sewn.Value.IsValid);
        var raised = Assert.Single(sewn.Diagnostics, d => d.Code == ModelingDiagnostics.SewToleranceRaised);
        Assert.Equal(Severity.Warning, raised.Severity);
        Assert.Equal(g, V(raised, "gap"), 1e-6);
        Assert.Equal(4, V(raised, "count"));
        // The part carries it too
        Assert.Contains(sewn.Value.Warnings, d => d.Code == ModelingDiagnostics.SewToleranceRaised);
        // Its volume lies between the walls' (4000) and the lifted top's (4000 + 400 · 0.03)
        Assert.InRange(sewn.Value.Volume, 4000 - 1e-6, 4000 + 400 * g + 1e-6);
        output.WriteLine(FormattableString.Invariant($"volume {sewn.Value.Volume:R}"));
    }

    [Theory]
    [InlineData(5e-7, true)]    // within the sewing tolerance, past the edges' own (1e-7 each): sewn, said
    [InlineData(1e-8, false)]   // within the edges' own: sewn, nothing to say
    public void A_sliver_gap_within_the_tolerance_is_sewn_and_said_where_past_the_edges_own(double g, bool said)
    {
        var faces = BoxFaces();
        List<Face> given = [Moved(faces[0], new Vector3D(0, 0, g)), .. faces.Skip(1)];
        var made = Enclose(Shapes(given));
        Say($"top lifted {g}", made);
        Assert.True(made.IsSuccess);
        Assert.True(made.Value.IsValid);
        Assert.Equal(4000, made.Value.Volume, 4000 * 1e-6);
        var raised = made.Diagnostics.Where(d => d.Code == ModelingDiagnostics.SewToleranceRaised).ToList();
        if (said)
        {
            var d = Assert.Single(raised);
            Assert.Equal(g, V(d, "gap"), g * 1e-3);
            Assert.True(V(d, "tolerance") < g);
        }
        else
            Assert.Empty(raised);
    }

    [Fact]
    public void A_gap_past_the_default_tolerance_is_left_open_with_its_figure()
    {
        var faces = BoxFaces();
        double g = 2e-6;
        var made = Enclose(Shapes([Moved(faces[0], new Vector3D(0, 0, g)), .. faces.Skip(1)]));
        Say("top lifted 2e-6", made);
        Assert.Equal(ModelingDiagnostics.EncloseOpen, made.Error!.Code);
        foreach (var o in made.Diagnostics.Where(d => d.Code == ModelingDiagnostics.EncloseOpening))
            Assert.Equal(g, V(o, "gap"), g * 1e-3);
    }

    [Fact]
    public void Flipped_faces_still_enclose_the_solid_outward()
    {
        var faces = BoxFaces();
        List<Face> given = [.. faces.Select((f, i) => i % 2 == 0 ? (Face)f.AsShape().Reversed() : f)];
        var made = Enclose(Shapes(given));
        Say("three faces flipped", made);
        Assert.True(made.IsSuccess);
        Assert.True(made.Value.IsValid);
        Assert.Equal(4000, made.Value.Volume, 9);
    }

    [Fact]
    public void A_face_given_twice_is_refused_naming_the_cause()
    {
        var faces = BoxFaces();
        var made = Enclose(Shapes([.. faces, faces[2]]));
        Say("a wall twice", made);
        // The kernel's sewing drops the copy without a word; it was refused as "1 shell and 0 faces on their own", blaming
        // a face closed on itself
        Assert.Equal(ModelingDiagnostics.EncloseInvalid, made.Error!.Code);
        Assert.Contains("left out face 7 ", made.Error.Message);
        Assert.Equal(1, V(made.Error, "count"));
        Assert.True(Assert.Single(made.Error.Shapes).IsSame(faces[2]));
    }

    [Fact]
    public void An_openings_gap_is_the_farthest_any_of_its_points_is_from_another_opening()
    {
        // The top missing and the wall at x = 10 moved out 0.01: the rim's three edges and the three the wall left are one
        // loop of 6, the moved wall's edges a loop of 4. From the wall's top edge's middle (10.01, 0, 5) the nearest of the
        // loop of 6 is a corner (10, ±10, 5), √(10² + 0.01²) away; from the loop of 6, the farthest is the corner
        // (-10, -10, 5), 20.01 from the moved wall's corner (10.01, -10, 5). The seam's 0.01 is inside the larger figures:
        // the gap is what sewing the whole opening would take
        var faces = BoxFaces();
        var wall = faces.Skip(1).First(f => Math.Abs(f.Center().X - 10) < 1e-9);
        List<Face> given = [.. faces.Skip(1).Where(f => !f.IsSame(wall)), Moved(wall, new Vector3D(0.01, 0, 0))];
        var found = Openings(Shapes(given)).Value;
        foreach (var o in found)
            output.WriteLine(FormattableString.Invariant($"{o.Edges.Length} edges, loop {o.Loop is not null}, gap {o.Gap:R} at {o.GapAt}"));
        Assert.Equal(2, found.Length);
        var six = Assert.Single(found, o => o.Edges.Length == 6);
        var four = Assert.Single(found, o => o.Edges.Length == 4);
        Assert.NotNull(six.Loop);
        Assert.NotNull(four.Loop);
        Assert.Equal(20.01, six.Gap!.Value.Value, 1e-9);
        Assert.Equal(Math.Sqrt(100 + 1e-4), four.Gap!.Value.Value, 1e-9);
    }

    [Fact]
    public void Openings_touching_at_a_corner_are_two_loops()
    {
        // Two squares of a 2 × 2 grid on the diagonal, meeting at (1, 1) only: each its own loop of 4, and the farthest of
        // one square's points from the other is its far corner, √2 from the other's near one
        var a = Quad(P(0, 0, 0), P(1, 0, 0), P(1, 1, 0), P(0, 1, 0));
        var b = Quad(P(1, 1, 0), P(2, 1, 0), P(2, 2, 0), P(1, 2, 0));
        var found = Openings([a, b]).Value;
        Assert.Equal(2, found.Length);
        foreach (var o in found)
        {
            Assert.Equal(4, o.Edges.Length);
            Assert.NotNull(o.Loop);
            Assert.Equal(Math.Sqrt(2), o.Gap!.Value.Value, 1e-9);
        }
    }

    // ---- Enclose: faces from network surfaces, patches and lofts ----

    [Fact]
    public void A_network_tube_has_two_openings_its_height_apart_and_capped_encloses_the_cylinder()
    {
        var tube = Tube();
        var found = Openings([tube]).Value;
        Assert.Equal(2, found.Length);
        foreach (var o in found)
        {
            Assert.NotNull(o.Loop);
            Assert.Equal(10, o.Gap!.Value.Value, 1e-6);
            Assert.Equal(2 * Math.PI * 5, o.Edges.Sum(e => e.Length), 6);
        }
        var caps = found.Select(o => Patch.Make([o.Loop!]).Value).ToList();
        var solid = Enclose([tube, .. caps]);
        Say("tube capped", solid);
        Assert.True(solid.IsSuccess);
        Assert.Equal(Math.PI * 25 * 10, solid.Value.Volume, 6);
    }

    [Fact]
    public void A_ruled_loft_between_circles_capped_encloses_the_frustum()
    {
        // Circles of radius 6 at z = 0 and 3 at z = 8: π h (R² + R r + r²) / 3
        Edge low = Circle(6, 0), high = Circle(3, 8);
        var loft = Sweeps.Loft([Wire.FromEdges([low]).Value, Wire.FromEdges([high]).Value], new LoftOptions { MakeSolid = false, Ruled = true }).Value.Shape;
        var found = Openings([loft]).Value;
        Assert.Equal(2, found.Length);
        // From the small circle, the farthest from the large one: the two circles' nearest points are √(3² + 8²) apart
        Assert.Contains(found, o => Math.Abs(o.Gap!.Value.Value - Math.Sqrt(9 + 64)) < 1e-6);
        var solid = Enclose([loft, .. found.Select(o => (IShape)Patch.Make([o.Loop!]).Value)]);
        Say("frustum", solid);
        Assert.True(solid.IsSuccess);
        Assert.Equal(Math.PI * 8 * (36 + 18 + 9) / 3, solid.Value.Volume, 1e-6 * solid.Value.Volume);
    }

    [Fact]
    public void A_filleted_cubes_corner_patched_tangent_encloses_the_rounded_cube()
    {
        // A cube of 20, every edge filleted 6, its corner sphere left out and patched tangent to the three fillets (the
        // variational fill, near the sphere). The rounded cube is an inner cube of a = 8 grown by r = 6:
        // a³ + 6 a² r + 3 π a r² + 4/3 π r³; the patch's own departure from the sphere, measured here, bounds the difference
        Part box = new Box(20, 20, 20);
        var faces = Fillet(box, box.Edges(), 6).Value.Faces().ToList();
        double a = 8, r = 6;
        double expected = a * a * a + 6 * a * a * r + 3 * Math.PI * a * r * r + 4.0 / 3 * Math.PI * r * r * r;
        // Its own faces enclose it: they were refused, the kernel's exact section of a fillet's cylinder and the corner
        // sphere it runs into tangent failing the crossing check (decision 94506)
        var whole = Enclose(Shapes(faces));
        Say("the rounded cube's faces", whole);
        Assert.True(whole.IsSuccess);
        Assert.Equal(expected, whole.Value.Volume, 1e-9 * expected);
        var corner = faces.Where(f => f.ToSurface().Value.TryGetSphere(out _)).MaxBy(f => { var q = f.Center(); return q.X + q.Y + q.Z; });
        var rest = faces.Where(f => !f.IsSame(corner)).ToList();
        var opening = Assert.Single(Openings(Shapes(rest)).Value);
        Assert.Equal(3, opening.Edges.Length);
        Assert.True(opening.Gap?.Value > 0);   // the only opening: from its own other edges
        var beside = rest.Where(f => f.Edges().Any(opening.Contains)).ToList();
        Assert.Equal(3, beside.Count);
        var made = Patch.Make([opening.Loop!], new PatchOptions { TangentTo = [.. beside] });
        Say("corner", made);
        Assert.True(made.IsSuccess);
        var patch = made.Value.Faces().Single();
        Assert.True(corner.ToSurface().Value.TryGetSphere(out var ball));
        // The patch's largest distance from the corner's sphere, over its mesh's points (on the face)
        var mesh = ((Shape)patch).Mesh(new MeshOptions { LinearDeflection = 0.01, AngularDeflection = Angle.FromRadians(0.1) }).Value;
        double off = mesh.ToPointArray().Max(p => Math.Abs(p.DistanceTo(ball.Origin) - ball.Radius));
        var solid = Enclose([.. Shapes(rest), made.Value]);
        Say("rounded cube", solid);
        Assert.True(solid.IsSuccess);
        Assert.True(solid.Value.IsValid);
        output.WriteLine(FormattableString.Invariant($"{made.Value.Report.Construction}: off the sphere by {off:G3}; volume {solid.Value.Volume:R}, rounded cube {expected:R}, corner area {corner.Area:G6}"));
        // The patch leaves the sphere inside its rim, so the solid differs from the rounded cube by the lens between the
        // two, which they enclose apart, and by no more than the departure over the corner's area
        Assert.True(off < 0.5);
        Assert.True(Math.Abs(expected - solid.Value.Volume) <= off * corner.Area);
        var lens = Enclose([corner, made.Value]);
        Say("lens", lens);
        if (lens.IsSuccess)
            Assert.Equal(Math.Abs(expected - solid.Value.Volume), lens.Value.Volume, 1e-6 * expected);
    }

    [Fact]
    public void A_curvature_continuous_patch_sews_with_its_neighbors_into_one_open_quilt()
    {
        // Patch's own G2 case (PatchCurvatureTests): a square hole in z = 0.05 x² + 0.02 y², a strip of it beyond each side,
        // the hole patched curvature continuous to all four. Sewn: one shell of five faces, its area theirs, and one
        // opening, the strips' twelve outer edges round it
        var (strips, hole) = Kerf.Modeling.Tests.Objects.PatchCurvatureTests.Holed(4, 0.05, 0.02);
        var made = Patch.Make([.. hole.Select(e => (IShape)e)], new PatchOptions { CurvatureTo = [.. strips] });
        Say("G2 patch", made);
        Assert.True(made.IsSuccess);
        Assert.Equal(PatchConstruction.Variational, made.Value.Report.Construction);
        var sewn = Sew([.. Shapes(strips), made.Value]);
        Say("quilt", sewn);
        Assert.True(sewn.IsSuccess);
        Assert.Single(sewn.Value.Shells());
        Assert.Equal(5, sewn.Value.Faces().Count);
        Assert.Equal(strips.Sum(f => f.Area) + made.Value.Faces().Single().Area, sewn.Value.Faces().Sum(f => f.Area), 1e-9);
        var opening = Assert.Single(Openings([sewn.Value]).Value);
        Assert.Equal(12, opening.Edges.Length);
        Assert.NotNull(opening.Loop);
        Assert.True(opening.Gap?.Value > 0);   // the only opening: from its own other edges
    }

    [Fact]
    public void Variational_patches_roof_a_box_and_the_solid_is_its_parts()
    {
        // A box's top replaced by a roof of two three-sided patches (the variational fill), each bounded by two of the rim's
        // edges and an arc raised to z = 9 across the diagonal. No closed form for the patches, so the solid must be the
        // box, 4000, plus the volume between the roof and the top, which the roof and the top enclose apart
        var faces = BoxFaces();
        var top = faces[0];
        Point3D a = P(-10, -10, 5), b = P(10, -10, 5), c = P(10, 10, 5), d = P(-10, 10, 5);
        var arc = new ThreePointArc(a, P(0, 0, 9), c).Edge;
        var one = Patch.Make([Line(a, b), Line(b, c), arc]).Value;
        var other = Patch.Make([Line(c, d), Line(d, a), arc]).Value;
        output.WriteLine($"roof: {one.Report.Construction}, {other.Report.Construction}");
        Assert.Equal(PatchConstruction.Variational, one.Report.Construction);
        var solid = Enclose([.. Shapes(faces.Skip(1)), one, other]);
        Say("box under its roof", solid);
        Assert.True(solid.IsSuccess);
        Assert.True(solid.Value.IsValid);
        var roof = Enclose([one, other, top]);
        Say("the roof alone", roof);
        Assert.True(roof.IsSuccess);
        output.WriteLine(FormattableString.Invariant($"solid {solid.Value.Volume:R}, roof {roof.Value.Volume:R}"));
        Assert.Equal(4000 + roof.Value.Volume, solid.Value.Volume, 1e-6 * solid.Value.Volume);
        // Under the tent of the four rim corners and the arc's top, over the top: between 0 and 400 · 4
        Assert.InRange(roof.Value.Volume, 1, 1600);
    }

    // ---- Sew ----

    [Fact]
    public void Sew_takes_faces_of_any_surface_into_an_open_quilt()
    {
        var tube = Tube();
        var bottom = Patch.Make([Circle(5, 0)]).Value;
        var made = Sew([tube, bottom]);
        Say("tube and bottom", made);
        Assert.True(made.IsSuccess);
        var sheet = made.Value;
        Assert.Single(sheet.Shells());
        Assert.Equal(2, sheet.Faces().Count);
        Assert.Equal(2 * Math.PI * 5 * 10 + Math.PI * 25, sheet.Faces().Sum(f => f.Area), 6);
        // One opening left, the top
        var left = Assert.Single(Openings([sheet]).Value);
        Assert.Null(left.Gap);   // one edge closed on itself, the only opening
        // A sphere's face alone is a sheet of one face (it was refused, neither planar nor cylindrical)
        Assert.True(Sew([new Sphere(1).Faces()[0]]).IsSuccess);
    }

    [Fact]
    public void Sew_says_a_gap_it_closed_past_the_edges_own_tolerances()
    {
        var a = Quad(P(0, 0, 0), P(10, 0, 0), P(10, 10, 0), P(0, 10, 0));
        var b = Quad(P(10, 0, 4e-7), P(20, 0, 4e-7), P(20, 10, 4e-7), P(10, 10, 4e-7));
        var made = Sew([a, b]);
        Say("squares 4e-7 apart", made);
        Assert.True(made.IsSuccess);
        Assert.Single(made.Value.Shells());
        var raised = Assert.Single(made.Diagnostics, d => d.Code == ModelingDiagnostics.SewToleranceRaised);
        Assert.Equal(4e-7, V(raised, "gap"), 1e-9);
        // A smaller tolerance leaves them apart, refused as no one shell
        Assert.Equal(ModelingDiagnostics.SheetFailed, Sew([a, b], new SheetOptions { Tolerance = 1e-7 }).Error!.Code);
    }

    [Fact]
    public void A_sewing_tolerance_not_finite_and_positive_is_refused()
    {
        foreach (var t in new[] { 0.0, -1, double.NaN, double.PositiveInfinity })
        {
            KerfAssert.Throws<ArgumentOutOfRangeException>(() => new EncloseOptions { Tolerance = t });
            KerfAssert.Throws<ArgumentOutOfRangeException>(() => new SheetOptions { Tolerance = t });
        }
        KerfAssert.Throws<ArgumentNullException>(() => Openings(null!));
        KerfAssert.Throws<ArgumentNullException>(() => Sew(null!));
        Assert.Equal(ModelingDiagnostics.NoFaces, Openings([Line(P(0, 0, 0), P(1, 0, 0))]).Error!.Code);
        Assert.Empty(Openings([new Box(1, 1, 1)]).Value);
    }

    // ---- TangentChain ----

    [Fact]
    public void A_tangent_chain_from_a_slots_edge_runs_round_its_rim()
    {
        // A slot 20 between centers, 6 wide, extruded 5: its top rim is two lines of 20 and two half circles of radius 3
        Part slot = Extrude(new SlotCenterToCenter(20, 6), 5).Value;
        var line = slot.Edges().Where(e => e.GeometryKind == GeometryKind.Line && e.Center().Z > 4.9).MaxBy(e => e.Length);
        var chain = TangentChain(slot, line).Value;
        Assert.Equal(4, chain.Edges().Count);
        Assert.True(chain.IsClosed);
        Assert.Equal(40 + 6 * Math.PI, chain.Edges().Sum(e => e.Length), 9);
        Assert.Contains(chain.Edges(), e => e.IsSame(line));

        // A vertical edge meets the rims square: a chain of itself
        var upright = slot.Edges().First(e => Math.Abs(e.Length - 5) < 1e-9);
        Assert.Single(TangentChain(slot, upright).Value.Edges());
        // A box's edge likewise
        Part box = new Box(1, 2, 3);
        Assert.Single(TangentChain(box, box.Edges()[0]).Value.Edges());
        // An edge not the shape's own
        Assert.Equal(ModelingDiagnostics.ForeignSelection, TangentChain(box, line).Error!.Code);
        KerfAssert.Throws<ArgumentOutOfRangeException>(() => TangentChain(box, box.Edges()[0], Angle.FromDegrees(0)));
    }

    [Fact]
    public void The_guides_examples_build()
    {
        // As modeling/docs/guide.md writes them (Sewing: openings, gaps and quilts)
        Part box = new Box(20, 20, 10);
        var top = box.Faces().MaxBy(f => f.Center().Z);
        var walls = box.Faces().Where(f => !f.IsSame(top)).Select(f => (IShape)f).ToList();
        Opening rim = Openings(walls).Value.Single();
        Assert.Equal(4, rim.Edges.Length);
        Assert.Equal(10, rim.Gap!.Value.Value, 1e-9);
        Part closed = Enclose([.. walls, new Patch([rim.Loop!])]).Value;
        Assert.Equal(4000, closed.Volume, 9);
        var lifted = top.Moved(Placement.Translation(new Vector3D(0, 0, 0.03)));
        Result<Part> open = Enclose([.. walls, lifted]);
        Assert.Equal(ModelingDiagnostics.EncloseOpen, open.Error!.Code);
        Assert.Contains("0.03 mm from another opening's edges at its widest (the largest measured", open.Error.Message);
        Result<Part> sewn = Enclose([.. walls, lifted], new EncloseOptions { Tolerance = 0.05 });
        Assert.Equal(0.03, V(sewn.Diagnostics.Single(d => d.Code == ModelingDiagnostics.SewToleranceRaised), "gap"), 1e-6);
        Sketch quilt = Sew([.. walls]).Value;
        Assert.Equal(5, quilt.Faces().Count);
        Part slot = Extrude(new SlotCenterToCenter(20, 6), 5).Value;
        Wire rimOfSlot = TangentChain(slot, slot.Edges().Where(e => e.GeometryKind == GeometryKind.Line).MaxBy(e => e.Center().Z)).Value;
        Assert.Equal(40 + 6 * Math.PI, rimOfSlot.Edges().Sum(e => e.Length), 9);
    }

    [Fact]
    public void What_sewing_costs()
    {
        // Measured, the least of five after a warm run; the bound is loose (a loaded machine, Debug), the figures are the
        // point: the note's target is under 200 ms for Enclose of 20 faces
        Part box = new Box(20, 20, 20);
        var rounded = Shapes(Fillet(box, box.Edges(), 6).Value.Faces());
        var six = Shapes(BoxFaces());
        var open = Shapes(BoxFaces().Skip(1));
        var lifted = Shapes([Moved(BoxFaces()[0], new Vector3D(0, 0, 5e-7)), .. BoxFaces().Skip(1)]);
        Part slot = Extrude(new SlotCenterToCenter(20, 6), 5).Value;
        var line = slot.Edges().Where(e => e.GeometryKind == GeometryKind.Line).MaxBy(e => e.Center().Z);
        double Least(Action run)
        {
            run();
            double least = double.PositiveInfinity;
            for (int i = 0; i < 5; i++)
            {
                var watch = System.Diagnostics.Stopwatch.StartNew();
                run();
                least = Math.Min(least, watch.Elapsed.TotalMilliseconds);
            }
            return least;
        }
        var figures = new (string, double)[]
        {
            ("Enclose, a box's 6 faces", Least(() => Enclose(six))),
            ("Enclose, a rounded cube's 26 faces", Least(() => Enclose(rounded))),
            ("Enclose, 6 faces, a 5e-7 gap warned", Least(() => Enclose(lifted))),
            ("Enclose refused, one opening", Least(() => Enclose(open))),
            ("Openings, one opening", Least(() => Openings(open))),
            ("TangentChain, a slot's rim", Least(() => TangentChain(slot, line))),
        };
        foreach (var (what, ms) in figures)
            output.WriteLine(FormattableString.Invariant($"{what}: {ms:F2} ms"));
        Assert.All(figures, f => Assert.True(f.Item2 < 5000, f.Item1));
    }
}
