// Lane TRA of 0.13.0 (decisions 96001, 96002): a sewn edge lying further from its own faces than the tolerance the sewing gave
// it is given a tolerance that states how far it lies, instead of being refused. Each figure is checked against the truth
// measured here by dense sampling against a closed form (the edge's points' distance from each face's plane).
using Kerf.Construction;
using Xunit.Abstractions;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Operations;

public class SewingRaiseTests(ITestOutputHelper output)
{
    private static Point3D P(double x, double y, double z) => new(x, y, z);
    private static Edge Line(Point3D a, Point3D b) => ShapeFactory.Line(a, b).Value;
    private static double V(Diagnostic d, string name) => d.TryGetValue(name, out var value) ? value : double.NaN;
    private static IShape[] Shapes(IEnumerable<Face> faces) => [.. faces.Select(f => (IShape)f)];

    private static List<Face> BoxFaces()
    {
        Part box = new Box(20, 20, 10);
        return [.. box.Faces().OrderByDescending(f => f.Center().Z)];
    }

    // The wall y = -10 with its top edge replaced by the given edge from (10,-10,5) to (-10,-10,5)
    private static Face Wall(Edge top)
    {
        var w = ShapeFactory.FromEdges([Line(P(-10, -10, -5), P(10, -10, -5)), Line(P(10, -10, -5), P(10, -10, 5)), top,
            Line(P(-10, -10, 5), P(-10, -10, -5))]).Value;
        return ShapeFactory.FromWire(w, planarOnly: true).Value;
    }

    private static List<Face> WithWall(Face wall)
    {
        var faces = BoxFaces();
        var old = faces.Single(f => Math.Abs(f.Center().Y + 10) < 1e-9);
        return [.. faces.Where(f => !f.IsSame(old)), wall];
    }

    // A spline from x = 10 to -10 at y = -10, z = 5, through points every `step`, with a bump of h at `at`
    private static Edge Bumped(double h, double at, double step)
    {
        var xs = new List<double>();
        int n = (int)Math.Round(20 / step);
        for (int i = 0; i <= n; i++) xs.Add(10 - 20.0 * i / n);
        int k = xs.FindIndex(x => Math.Abs(x - at) <= step / 2);
        xs[k] = at;
        return new Spline(xs.Select((x, i) => P(x, -10, 5 + (i == k ? h : 0))).ToList());
    }

    // Every vertex's and edge's tolerance of the faces given
    private static double[] Tolerances(IEnumerable<Face> faces) =>
        [.. faces.SelectMany(f => f.Edges().Select(e => e.Tolerance).Concat(f.Vertices().Select(v => v.Tolerance)))];

    // The largest distance of an edge's points from a plane, at 20001 points
    private static double FromPlane(Edge edge, Frame3D plane)
    {
        var n = plane.Axis.Direction;
        return Kerf.Modeling.Sewing.Samples(edge, 20001).Max(p => Math.Abs((p - plane.Origin).Dot(new Vector3D(n.X, n.Y, n.Z))));
    }

    private static void CheckRaised(Part solid, double tolerance)
    {
        foreach (var face in solid.Faces())
        {
            Assert.True(face.TryGetPlane(out var plane));
            foreach (var edge in face.Edges().Where(e => !e.IsDegenerate))
            {
                // Every edge within its tolerance (or near a vertex, the vertex's) of each face's plane, at 20001 points
                var n = plane.Axis.Direction;
                foreach (var p in Kerf.Modeling.Sewing.Samples(edge, 20001))
                {
                    double allowed = edge.Vertices().Where(v => v.Point.DistanceTo(p) <= v.Tolerance).Select(v => v.Tolerance).Append(edge.Tolerance).Max();
                    double d = Math.Abs((p - plane.Origin).Dot(new Vector3D(n.X, n.Y, n.Z)));
                    Assert.True(d <= allowed, FormattableString.Invariant($"{d} from its plane, allowed {allowed}"));
                }
                // A raised edge states at least its true distance and at most 1.1 times it (or the tolerance asked)
                if (edge.Tolerance > 1e-4)
                {
                    double truth = solid.Faces().Where(g => g.Edges().Any(x => x.IsSame(edge))).Max(f => f.TryGetPlane(out var q) ? FromPlane(edge, q) : 0);
                    Assert.True(edge.Tolerance >= truth, $"{edge.Tolerance} below the true {truth}");
                    // (the raise is 1.1 times the same-parameter deviation, which may pass the distance from the plane by a few tenths of a percent)
                    Assert.True(edge.Tolerance <= 1.1 * truth * 1.005, $"{edge.Tolerance} past 1.1 × the true {truth}");
                    Assert.All(edge.Vertices(), v => Assert.True(v.Tolerance >= edge.Tolerance));
                }
            }
        }
    }

    [Theory]
    [InlineData(0.05, 0.25, 0.1)]     // the bump repro of decision 94509: refused before
    [InlineData(0.05, 0.025, 0.1)]    // 800 spans
    [InlineData(0.01, 0.25, 0.05)]
    [InlineData(0.05, 0.25, 0.066)]   // the tolerance asked just past 1.1 times the deviation (0.0597): raised
    public void A_bumped_edge_is_raised_to_state_how_far_it_lies(double h, double step, double tolerance)
    {
        var bumped = Bumped(h, -9.375, step);
        double truth = Kerf.Modeling.Sewing.Samples(bumped, 200001).Max(p => Math.Abs(p.Z - 5));
        var given = WithWall(Wall(bumped));
        double[] before = Tolerances(given);
        var made = Enclose(Shapes(given), new EncloseOptions { Tolerance = tolerance });
        foreach (var d in made.Diagnostics)
            output.WriteLine($"{d.Severity} {d.Code}: {d.Message}");
        Assert.True(made.IsSuccess, made.Error?.Message);
        var solid = made.Value;
        Assert.True(solid.IsValid);
        // The faces given are as they were
        Assert.Equal(before, Tolerances(given));
        // The warning: the gap and the distance in full, one edge raised, at most 1.1 times the distance
        var said = made.Diagnostics.Single(d => d.Code == ModelingDiagnostics.SewToleranceRaised);
        Assert.Equal(1, V(said, "raised"));
        Assert.True(V(said, "distance") >= truth * 0.999 && V(said, "distance") <= truth * 1.005, $"{V(said, "distance")} against {truth}");
        Assert.Equal(1.1 * V(said, "distance"), V(said, "raised-tolerance"), 12);
        Assert.Contains("fuzz", said.Message);
        Assert.Contains(said.Shapes, s => s.Type == ShapeKind.Edge && solid.Edges().Any(e => e.IsSame(s) && e.Tolerance == V(said, "raised-tolerance")));
        CheckRaised(solid, tolerance);
        // The volume: the box's, and the bump is a sliver of the wall's plane above the top (no volume); its area times the
        // distance across the box bounds what the faces' integration can make of it
        double bumpArea = 0;
        var pts = Kerf.Modeling.Sewing.Samples(bumped, 20001).ToList();
        for (int i = 1; i < pts.Count; i++)
            bumpArea += Math.Abs(pts[i].X - pts[i - 1].X) * (Math.Abs(pts[i].Z - 5) + Math.Abs(pts[i - 1].Z - 5)) / 2;
        output.WriteLine(FormattableString.Invariant($"volume {solid.Volume:R}, bump area {bumpArea:G4}"));
        Assert.True(Math.Abs(solid.Volume - 4000) <= Math.Min(20 * bumpArea, 1e-6), FormattableString.Invariant($"{solid.Volume}"));
    }

    // Past the tolerance asked: the edge would need a tolerance the caller didn't allow, so it is refused
    [Fact]
    public void An_edge_further_off_than_the_tolerance_asked_is_refused()
    {
        // A bump of 0.05 with the top sewn at 0.06 is raised; the same with a top lifted 0.03 the other way is 0.08 off
        var bumped = Bumped(0.05, -9.375, 0.25);
        var given = WithWall(Wall(bumped));
        int top = given.FindIndex(f => f.Center().Z > 4.9);
        given[top] = given[top].Moved(Placement.Translation(new Vector3D(0, 0, -0.03)));
        var made = Enclose(Shapes(given), new EncloseOptions { Tolerance = 0.06 });
        foreach (var d in made.Diagnostics)
            output.WriteLine($"{d.Severity} {d.Code}: {d.Message}");
        Assert.False(made.IsSuccess);
        if (made.Error!.Code == ModelingDiagnostics.SewInconsistent)
            Assert.True(V(made.Error, "distance") > 0.06);
    }

    // Lineage resolves through the raise: the part's history runs from the faces and edges given to the raised solid's
    // (tags aren't carried through operations that build geometry, so the history is what finds them)
    [Fact]
    public void The_history_finds_the_bumped_edge_raised()
    {
        var bumped = Bumped(0.05, -9.375, 0.25);
        var given = WithWall(Wall(bumped));
        var wall = given[^1];
        var rim = wall.Edges().MaxBy(e => e.Center().Z);
        var made = Enclose(Shapes(given), new EncloseOptions { Tolerance = 0.1 });
        Assert.True(made.IsSuccess, made.Error?.Message);
        var history = made.Value.History!.ToHistory();
        var edge = (Edge)Assert.Single(history.Modified(rim));
        Assert.True(edge.Tolerance > 0.05, $"{edge.Tolerance}");
        Assert.Contains(made.Value.Edges(), e => e.IsSame(edge) && e.Tolerance == edge.Tolerance);
        var face = Assert.Single(history.Modified(wall));
        Assert.Contains(made.Value.Faces(), f => f.IsSame(face));
        Assert.Contains(((Face)face).Edges(), e => e.IsSame(edge));
        // Every face given finds one face of the solid
        foreach (var f in given)
        {
            var images = history.Modified(f);
            var image = images.Count == 1 ? images[0] : (Shape)f;
            Assert.Contains(made.Value.Faces(), g => g.IsSame(image));
        }
    }

    // Sew (a sheet) takes the same path: the sheet's bumped edge raised, the same warning
    [Fact]
    public void Sew_raises_as_enclose_does()
    {
        var bumped = Bumped(0.05, -9.375, 0.25);
        var given = WithWall(Wall(bumped));
        var top = given.Single(f => f.Center().Z > 4.9);
        var wall = given[^1];
        var made = Sew(Shapes([top, wall]), new SheetOptions { Tolerance = 0.1 });
        foreach (var d in made.Diagnostics)
            output.WriteLine($"{d.Severity} {d.Code}: {d.Message}");
        Assert.True(made.IsSuccess, made.Error?.Message);
        var said = made.Diagnostics.Single(d => d.Code == ModelingDiagnostics.SewToleranceRaised);
        Assert.Equal(1, V(said, "raised"));
        var edge = made.Value.Edges().MaxBy(e => e.Tolerance);
        double truth = top.TryGetPlane(out var plane) ? FromPlane(edge, plane) : double.NaN;
        Assert.True(edge.Tolerance >= truth && edge.Tolerance <= 1.1 * truth * 1.005, $"{edge.Tolerance} against {truth}");
    }

    // Review 2 of TRA: a seam's face is listed twice for its edge, and each use has its own curve on the face; the second is
    // read with the edge reversed. The premise, on a cylinder's seam: the two curves differ (u = 0 and u = 2π), each lies on
    // the face at the same parameter. (Making the kernel's sewing close a periodic face's two boundary edges into a seam,
    // so that the seam is a sewn edge of two sources, wasn't found within the lane's budget.)
    [Fact]
    public void A_seams_two_curves_on_its_face_are_both_read()
    {
        Part cylinder = new Cylinder(5, 10);
        var side = cylinder.Faces().Single(f => f.GeometryKind == GeometryKind.Cylinder);
        var seam = side.Edges().Single(e => e.IsSeam(side));
        var one = seam.CurveOnFace(side).Value!.Value;
        var other = seam.Reversed().CurveOnFace(side).Value!.Value;
        var surface = side.ToSurface().Value;
        Assert.NotEqual(one.Curve.Evaluate(one.Range.Minimum).X, other.Curve.Evaluate(other.Range.Minimum).X, 6);
        Assert.True(seam.TryGetCurve(out var curve, out var range));
        foreach (var (c2, r2) in new[] { one, other })
            for (int i = 0; i <= 10; i++)
            {
                double t = range.Minimum + (range.Maximum - range.Minimum) * i / 10;
                var uv = c2.Evaluate(r2.Minimum + (r2.Maximum - r2.Minimum) * i / 10);
                Assert.True(curve!.Evaluate(t).DistanceTo(surface.Evaluate(uv.X, uv.Y)) < 1e-9);
            }
    }

    // Decision 97101: a network tube (rational since MXN) capped by disks at the default tolerance. The sewing keeps each
    // disk's circle and makes the rim's curve on the tube anew, on the cylinder but running round it at another pace: 7.1e-6
    // apart at the same parameter. The rim is raised to state it, counted `along`, not refused; the solid is the cylinder
    [Fact]
    public void A_deviation_along_the_edge_is_stated_not_refused()
    {
        Edge Circle(double z) => ShapeFactory.Circle(new Circle3D(Frame3D.At(P(0, 0, z), new Vector3D(1, 0, 0), new Vector3D(0, 0, 1)), 5)).Value;
        var sections = new[] { 0.0, 4, 10 }.Select(z => (IShape)Circle(z)).ToList();
        var rails = Enumerable.Range(0, 4).Select(j => Math.PI / 2 * j)
            .Select(a => (IShape)Line(P(5 * Math.Cos(a), 5 * Math.Sin(a), 0), P(5 * Math.Cos(a), 5 * Math.Sin(a), 10))).ToList();
        var tube = NetworkSurface.Make(sections, rails).Value;
        var made = Enclose([tube, Patch.Make([Circle(0)]).Value, Patch.Make([Circle(10)]).Value]);
        foreach (var d in made.Diagnostics)
            output.WriteLine($"{d.Severity} {d.Code}: {d.Message}");
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(made.Value.IsValid);
        Assert.Equal(Math.PI * 25 * 10, made.Value.Volume, 6);
        if (made.Diagnostics.FirstOrDefault(d => d.Code == ModelingDiagnostics.SewToleranceRaised) is { } said)
        {
            Assert.Equal(V(said, "raised"), V(said, "along"));
            Assert.True(V(said, "past-asked") > 1);
            Assert.Contains("past the 1E-06 mm asked", said.Message);
            // Every edge of the solid within its tolerance of each face at the same parameter, at 20001 points
            foreach (var face in made.Value.Faces())
            {
                var surface = face.ToSurface().Value;
                foreach (var edge in face.Edges().Where(e => !e.IsDegenerate))
                {
                    var (c2, r2) = edge.CurveOnFace(face).Value!.Value;
                    Assert.True(edge.TryGetCurve(out var c, out var r));
                    for (int i = 0; i <= 20000; i++)
                    {
                        var uv = c2.Evaluate(r2.Minimum + (r2.Maximum - r2.Minimum) * i / 20000);
                        double d = c!.Evaluate(r.Minimum + (r.Maximum - r.Minimum) * i / 20000).DistanceTo(surface.Evaluate(uv.X, uv.Y));
                        Assert.True(d <= Math.Max(edge.Tolerance, edge.Vertices().Max(v => v.Tolerance)), $"{d} past {edge.Tolerance}");
                    }
                }
            }
        }
    }
}
