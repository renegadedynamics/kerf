// Review 1 of lane SEW (decisions 94507, 94508): its probes, made tests. Stated gaps must never understate: each is
// checked against the truth measured here by dense sampling against a closed form (the edges' heights over a plane).
using Kerf.Construction;
using Xunit.Abstractions;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Operations;

public class SewingReviewTests(ITestOutputHelper output)
{
    private static Point3D P(double x, double y, double z) => new(x, y, z);
    private static Edge Line(Point3D a, Point3D b) => ShapeFactory.Line(a, b).Value;
    private static double V(Diagnostic d, string name) => d.TryGetValue(name, out var value) ? value : double.NaN;

    private static List<Face> BoxFaces()
    {
        Part box = new Box(20, 20, 10);
        return [.. box.Faces().OrderByDescending(f => f.Center().Z)];
    }

    private static IShape[] Shapes(IEnumerable<Face> faces) => [.. faces.Select(f => (IShape)f)];

    // The wall y = -10 with its top edge replaced by the given edge from (10,-10,5) to (-10,-10,5)
    private static Face Wall(Edge top)
    {
        var w = ShapeFactory.FromEdges([Line(P(-10, -10, -5), P(10, -10, -5)), Line(P(10, -10, -5), P(10, -10, 5)), top,
            Line(P(-10, -10, 5), P(-10, -10, -5))]).Value;
        return ShapeFactory.FromWire(w, planarOnly: true).Value;
    }

    private List<Face> WithWall(Face wall, bool wallFirst)
    {
        var faces = BoxFaces();
        var old = faces.Single(f => Math.Abs(f.Center().Y + 10) < 1e-9);
        var rest = faces.Where(f => !f.IsSame(old)).ToList();
        return wallFirst ? [wall, .. rest] : [.. rest, wall];
    }

    private void Say<T>(string what, Result<T> made)
    {
        output.WriteLine($"{what}: {(made.IsSuccess ? "made" : "failed")}");
        foreach (var d in made.Diagnostics)
            output.WriteLine($"  {d.Severity} {d.Code}: {d.Message} gap={V(d, "gap")} tol={V(d, "tolerance")}");
    }

    // F1: a mid-edge gap with the vertices coincident, the kept edge lying on both planes
    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void Rev_mid_edge_gap_closed_without_the_warning(bool wallFirst)
    {
        double s = 0.01;
        Edge arc = ThreePointArc.Make(P(10, -10, 5), P(0, -10, 5 + s), P(-10, -10, 5)).Value;
        var given = WithWall(Wall(arc), wallFirst);
        var open = Openings(Shapes(given));
        Say("openings default", open);
        foreach (var o in open.Value)
            output.WriteLine(FormattableString.Invariant($"  opening {o.Edges.Length} edges loop {o.Loop is not null} gap {o.Gap}"));
        var enc = Enclose(Shapes(given));
        Say("enclose default", enc);
        var made = Enclose(Shapes(given), new EncloseOptions { Tolerance = 0.05 });
        Say("enclose 0.05", made);
        if (made.IsSuccess)
        {
            output.WriteLine(FormattableString.Invariant($"volume {made.Value.Volume:R} valid {made.Value.IsValid}"));
            foreach (var e in made.Value.Edges())
                if (e.Tolerance > 1e-6) output.WriteLine(FormattableString.Invariant($"  edge tol {e.Tolerance:G3} at {e.Center()}"));
            foreach (var v in made.Value.Vertices())
                if (v.Tolerance > 1e-6) output.WriteLine(FormattableString.Invariant($"  vertex tol {v.Tolerance:G3} at {v.Point}"));
        }
        var sheet = Sew(Shapes(given.Skip(wallFirst ? 0 : 1).Take(5)), new SheetOptions { Tolerance = 0.05 });
        Say("sew 0.05", sheet);
        Assert.True(made.IsSuccess);
        Assert.Contains(made.Diagnostics, d => d.Code == ModelingDiagnostics.SewToleranceRaised);
        // Case (a) of decision 94509: every edge of the solid lies within its tolerance (or near a vertex, the vertex's) of
        // each face's plane, at 201 points: measured here against the planes, not the faces (whose own edges read 0)
        foreach (var face in made.Value.Faces())
        {
            Assert.True(face.TryGetPlane(out var plane));
            foreach (var edge in face.Edges().Where(e => !e.IsDegenerate))
                foreach (var p in Kerf.Modeling.Sewing.Samples(edge, 201))
                {
                    double allowed = edge.Vertices().Where(v => v.Point.DistanceTo(p) <= v.Tolerance).Select(v => v.Tolerance).Append(edge.Tolerance).Max();
                    var n = plane.Axis.Direction;
                    double d = Math.Abs((p - plane.Origin).Dot(new Vector3D(n.X, n.Y, n.Z)));
                    Assert.True(d <= allowed, FormattableString.Invariant($"{d} from its plane, allowed {allowed}"));
                }
        }
        // The slit is the only opening: its width, the arc's height s, is its gap (it was null, "the only one")
        var only = Assert.Single(open.Value);
        Assert.True(only.Gap?.Value >= s * 0.999 && only.Gap?.Value <= s * 1.001, $"{only.Gap?.Value}");
        Assert.Contains("past 0.01 mm closes", enc.Error!.Message);
        var raised = made.Diagnostics.Single(d => d.Code == ModelingDiagnostics.SewToleranceRaised);
        Assert.True(V(raised, "gap") >= s * 0.999);
    }

    // F2: a narrow bump between the samples, with the top lifted so the rims are two openings
    private static Edge Bumped(double h, double at, double width)
    {
        var xs = new SortedSet<double>();
        for (double x = 10; x >= -10 - 1e-9; x -= 0.25) xs.Add(Math.Round(x, 9));
        xs.Add(at);
        xs.RemoveWhere(x => x != at && Math.Abs(x - at) < width / 2);
        var pts = xs.Reverse().Select(x => P(x, -10, 5 + (x == at ? h : 0))).ToList();
        return new Spline(pts);
    }

    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void Rev_bump_between_samples_understates(bool wallFirst)
    {
        double lift = 0.002, h = 0.05, at = -9.375;
        var bumped = Bumped(h, at, 0.4);
        var given = WithWall(Wall(bumped), wallFirst);
        int top = given.FindIndex(f => f.Center().Z > 4.9);
        given[top] = given[top].Moved(Placement.Translation(new Vector3D(0, 0, lift)));
        // The true largest distance from the bump to the lifted top's edge (y = -10, z = 5.002)
        double truth = Kerf.Modeling.Sewing.Samples(bumped, 20001).Max(p => Math.Sqrt(Math.Pow(p.Z - 5 - lift, 2)));
        output.WriteLine(FormattableString.Invariant($"true peak gap {truth:R}"));
        var open = Openings(Shapes(given));
        Say("openings", open);
        foreach (var o in open.Value)
            output.WriteLine(FormattableString.Invariant($"  opening {o.Edges.Length} edges loop {o.Loop is not null} gap {o.Gap:R} at {o.GapAt}"));
        double stated = open.Value.Where(o => o.Gap?.Value is not null).Max(o => o.Gap!.Value.Value);
        var made = Enclose(Shapes(given), new EncloseOptions { Tolerance = 2 * stated });
        Say($"enclose at {2 * stated}", made);
        if (made.IsSuccess)
            output.WriteLine(FormattableString.Invariant($"volume {made.Value.Volume:R} valid {made.Value.IsValid}"));
        Assert.True(stated >= truth * 0.999, $"stated {stated} below the true {truth}");
        Assert.True(stated <= truth * 1.001, $"stated {stated} past the true {truth}");
        // Sewn at twice the gap stated, the sewing keeps the bumped edge, which lies the bump off the top's plane, past its
        // tolerance (decision 94509, case b; review 2 found the face distance it used read 0 on the face's own edge). Refused
        // until lane TRA; now its tolerance is raised to state it (decision 96002), the true gap and distance stated. Since
        // kernel decision 97003 every sewn edge lying past the tolerances of the edges sewn into it (2e-7 here) counts as
        // raised, not only those past what the kernel's sewing stated: the 4 edges sewn across gaps past those tolerances
        Assert.True(made.IsSuccess, made.Error?.Message);
        var said = made.Diagnostics.Single(d => d.Code == ModelingDiagnostics.SewToleranceRaised);
        Assert.True(V(said, "gap") >= truth * 0.999, $"stated {V(said, "gap")}");
        Assert.True(V(said, "distance") >= truth * 0.999, $"distance {V(said, "distance")}");
        Assert.Equal(V(said, "count"), V(said, "raised"));
    }

    // F3: a long curved seam whose gap waves between 17 samples
    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void Rev_tolerance_raised_figure_against_truth(bool wallFirst)
    {
        double h = 0.01, at = -9.375;
        var bumped = Bumped(h, at, 0.4);
        var given = WithWall(Wall(bumped), wallFirst);
        double truth = Kerf.Modeling.Sewing.Samples(bumped, 20001).Max(p => Math.Abs(p.Z - 5));
        output.WriteLine(FormattableString.Invariant($"true peak gap {truth:R}"));
        var made = Enclose(Shapes(given), new EncloseOptions { Tolerance = 0.05 });
        Say("enclose 0.05", made);
        if (made.IsSuccess)
        {
            output.WriteLine(FormattableString.Invariant($"volume {made.Value.Volume:R} valid {made.Value.IsValid}"));
            foreach (var e in made.Value.Edges())
                if (e.Tolerance > 1e-6) output.WriteLine(FormattableString.Invariant($"  edge tol {e.Tolerance:G3} at {e.Center()}"));
        }
        // Decision 94509, case (b): the sewing keeps the bumped spline as the top's edge; it lies the bump off the top's plane,
        // past the tolerance it states (0.00352). Review 1's run called this case (a), consistent: its check, and this
        // test's, used the kernel's distance to the face, which counts the face's own edge and so read 0 (review 2). Measured
        // against the plane, it was refused; since lane TRA its tolerance is raised to state it (decision 96002), the true gap
        // and distance stated
        Assert.True(made.IsSuccess, made.Error?.Message);
        var said = made.Diagnostics.Single(d => d.Code == ModelingDiagnostics.SewToleranceRaised);
        Assert.True(V(said, "gap") >= truth * 0.999, $"stated {V(said, "gap")} below the true {truth}");
        Assert.True(V(said, "distance") >= truth * 0.999 && V(said, "raised-tolerance") >= V(said, "distance"));
    }

    [Theory]
    [InlineData(10)]
    [InlineData(20)]
    [InlineData(30)]
    public void Rev_openings_cost(int n)
    {
        var faces = new List<Face>();
        for (int i = 0; i < n; i++)
            for (int j = 0; j < n; j++)
            {
                double x = i, y = j, e = 0.01;
                var w = ShapeFactory.Polygon([P(x + e, y + e, 0), P(x + 1 - e, y + e, 0), P(x + 1 - e, y + 1 - e, 0), P(x + e, y + 1 - e, 0)], closed: true).Value;
                faces.Add(ShapeFactory.FromWire(w, planarOnly: true).Value);
            }
        var sw = System.Diagnostics.Stopwatch.StartNew();
        var open = Openings(Shapes(faces));
        output.WriteLine($"{n * n} faces: Openings {sw.ElapsedMilliseconds} ms, {open.Value.Length} openings");
        sw.Restart();
        var enc = Enclose(Shapes(faces));
        output.WriteLine($"Enclose refused {sw.ElapsedMilliseconds} ms, {enc.Error?.Message.Length} chars");
        sw.Restart();
        var sewn = Sew(Shapes(faces), new SheetOptions { Tolerance = 0.05 });
        output.WriteLine($"Sew 0.05 {sw.ElapsedMilliseconds} ms ok {sewn.IsSuccess} diags {sewn.Diagnostics.Count()}");
        foreach (var d in sewn.Diagnostics) output.WriteLine($"  {d.Code} gap={V(d, "gap")} count={V(d, "count")}");
        // Each square is its own opening, 0.02 from its neighbors: every gap at least that
        Assert.Equal(n * n, open.Value.Length);
        Assert.All(open.Value, o => Assert.True(o.Gap?.Value >= 0.02 - 1e-9));
        // The message names ten openings and counts the rest
        Assert.True(enc.Error!.Message.Length < 3000, $"{enc.Error.Message.Length} characters");
        Assert.Contains($"and {n * n - 10} more", enc.Error.Message);
        Assert.Equal(n * n, enc.Diagnostics.Count(d => d.Code == ModelingDiagnostics.EncloseOpening));
    }

    // F1b: the in-plane bulge on the top face (the kept line lies on both planes?)
    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void Rev_in_plane_bulge_on_top(bool topFirst)
    {
        double s = 0.01;
        var faces = BoxFaces();
        Edge arc = ThreePointArc.Make(P(10, -10, 5), P(0, -10 - s, 5), P(-10, -10, 5)).Value;
        var w = ShapeFactory.FromEdges([arc, Line(P(-10, -10, 5), P(-10, 10, 5)), Line(P(-10, 10, 5), P(10, 10, 5)), Line(P(10, 10, 5), P(10, -10, 5))]).Value;
        var top = ShapeFactory.FromWire(w, planarOnly: true).Value;
        List<Face> given = topFirst ? [top, .. faces.Skip(1)] : [.. faces.Skip(1), top];
        var made = Enclose(Shapes(given), new EncloseOptions { Tolerance = 0.05 });
        Say("enclose 0.05", made);
        if (made.IsSuccess)
        {
            output.WriteLine(FormattableString.Invariant($"volume {made.Value.Volume:R} valid {made.Value.IsValid} top area {made.Value.Faces().MaxBy(f => f.Center().Z)!.Area:R} (given {top.Area:R})"));
            foreach (var e in made.Value.Edges())
                if (e.Tolerance > 1e-6) output.WriteLine(FormattableString.Invariant($"  edge tol {e.Tolerance:G3} at {e.Center()}"));
        }
        // Coplanar: a sheet of two squares, the shared edge one straight and one bulged in the plane
        var a = ShapeFactory.FromWire(ShapeFactory.FromEdges([Line(P(0, 0, 0), P(10, 0, 0)), Line(P(10, 0, 0), P(10, 10, 0)), Line(P(10, 10, 0), P(0, 10, 0)), Line(P(0, 10, 0), P(0, 0, 0))]).Value, planarOnly: true).Value;
        Edge bulge = ThreePointArc.Make(P(10, 0, 0), P(5, -s, 0), P(0, 0, 0)).Value;
        var b = ShapeFactory.FromWire(ShapeFactory.FromEdges([bulge, Line(P(0, 0, 0), P(0, -10, 0)), Line(P(0, -10, 0), P(10, -10, 0)), Line(P(10, -10, 0), P(10, 0, 0))]).Value, planarOnly: true).Value;
        var sheet = Sew(topFirst ? [a, b] : [b, a], new SheetOptions { Tolerance = 0.05 });
        Say("coplanar sheet 0.05", sheet);
        if (sheet.IsSuccess)
            output.WriteLine(FormattableString.Invariant($"sheet area {sheet.Value.Area:R} given {a.Area + b.Area:R}"));
        Assert.Contains(made.Diagnostics, d => d.Code == ModelingDiagnostics.SewToleranceRaised);
        Assert.Contains(sheet.Diagnostics, d => d.Code == ModelingDiagnostics.SewToleranceRaised);
    }

    [Fact]
    public void Rev_tangent_chain_round_a_rounded_cube()
    {
        Part box = new Box(20, 20, 20);
        var rounded = Fillet(box, box.Edges(), 6).Value;
        var line = rounded.Edges().Where(e => e.GeometryKind == GeometryKind.Line).MaxBy(e => e.Center().Z)!;
        var chain = TangentChain(rounded, line);
        Say("rounded cube", chain);
        // Round the top: four lines of 20 - 12 and four quarter circles of radius 6
        Assert.Equal(8, chain.Value.Edges().Count);
        Assert.True(chain.Value.IsClosed);
        Assert.Equal(4 * 8 + 4 * Math.PI / 2 * 6, chain.Value.Length, 9);
        var circle = new Cylinder(5, 10);
        var top = circle.Edges().MaxBy(e => e.Center().Z)!;
        var c2 = TangentChain(circle, top);
        Say("cylinder rim", c2);
        Assert.Single(c2.Value.Edges());
    }

    // F7: does a fuzzy section of 1e-6 lose a shallow crossing far (laterally) from any shared edge?
    [Theory]
    [InlineData(5e-7)]
    [InlineData(2e-6)]
    public void Rev_fuzzy_section_and_a_shallow_crossing(double depth)
    {
        Part ball = new Sphere(10);
        var sphere = ball.Faces()[0].Moved(Placement.Translation(new Vector3D(0, 0, 10 - depth)));
        var plane = ShapeFactory.FromWire(ShapeFactory.Polygon([P(-10, -10, 0), P(10, -10, 0), P(10, 10, 0), P(-10, 10, 0)], closed: true).Value, planarOnly: true).Value;
        var exact = Kerf.Booleans.BooleanOperations.Section([sphere], [plane]);
        var fuzzy = Kerf.Booleans.BooleanOperations.Section([sphere], [plane], new Kerf.Booleans.BooleanOptions { FuzzyTolerance = 1e-6 });
        string Of(Result<ShapeWithHistory<Shape>> r) => r.TryGetValue(out var sw) && sw.Shape is var sh ? $"{sh.SubShapes<Edge>().Count()} edges, {sh.SubShapes<Vertex>().Count()} vertices" : "failed";
        output.WriteLine($"depth {depth}: exact {Of(exact)}; fuzzy {Of(fuzzy)}; lateral radius {Math.Sqrt(2 * 10 * depth):G3}");
        // Decision 94506: a fuzzy section may drop a crossing shallower than its fuzz to a vertex, but leaves that vertex,
        // which the crossing check counts as a crossing (it is far from any shared edge)
        Assert.True(fuzzy.Value.Shape.SubShapes<Vertex>().Any());
    }
}
