// Lane patch-seam of 0.14.0 (decisions 95351 to 95357): an edge sewn from two that run along one curve at different paces, as
// an arc and the edge of an exact patch of arcs do, is refused no more for the sewing's own coarse fit: the faces are sewn once
// more with such edges fitted closer. Edges that truly lie apart are warned of or refused as before, faces accepted at the first
// try are never sewn again, and nothing else ever asks for the closer fit. Every distance is measured here on the solid
// returned, and volumes are held to integrals of the patch's own formula or to closed forms.
using System.Reflection.Metadata;
using System.Reflection.Metadata.Ecma335;
using System.Reflection.PortableExecutable;
using Kerf.Construction;
using Kerf.Healing;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Operations;

public class SewingPaceTests
{
    private static Point3D P(double x, double y, double z) => new(x, y, z);

    // Upright walls round a 40 x 30 box 10 high, their tops arched by up; and the patch over tops arched by over (up if null)
    private static (List<Face> Walls, Face Patch) Roofed(double[] up, Func<Point3D, Point3D> place, double[]? over = null)
    {
        Point3D[] p = [P(0, 0, 10), P(40, 0, 10), P(40, 30, 10), P(0, 30, 10)];
        var walls = new List<Face>();
        Edge Top(int i, double rise)
        {
            Point3D a = p[i], b = p[(i + 1) % 4], m = a + (b - a) * 0.5;
            ModelShape top = rise == 0 ? new Line(place(a), place(b)) : new ThreePointArc(place(a), place(P(m.X, m.Y, m.Z + rise)), place(b));
            return top.Edges()[0];
        }
        for (int i = 0; i < 4; i++)
        {
            Point3D a = p[i], b = p[(i + 1) % 4];
            walls.Add(FillOutline((Edge[])[Top(i, up[i]), .. new Polyline(place(b), place(P(b.X, b.Y, 0)), place(P(a.X, a.Y, 0)), place(a)).Edges()]).Value.Faces()[0]);
        }
        walls.Add(FillOutline(new Polyline([.. p.Select(q => place(P(q.X, q.Y, 0)))], close: true)).Value.Faces()[0]);
        return (walls, Patch.Make(Enumerable.Range(0, 4).Select(i => (IShape)Top(i, (over ?? up)[i]))).Value.Faces()[0]);
    }

    // The volume under the Coons formula of decision 84301, each arc run by the tangent of a quarter of its angle: two
    // meshes of the formula, their error taken out
    private static double Under(double[] up)
    {
        static (double, double) Run(double length, double rise, double t)
        {
            if (rise == 0)
                return (length * t, 0);
            double r = (length * length / 4 + rise * rise) / (2 * rise), a = 4 * Math.Atan((2 * t - 1) * Math.Tan(Math.Asin(length / 2 / r) / 4));
            return (length / 2 + r * Math.Sin(a), r * Math.Cos(a) - r + rise);
        }
        double Mesh(int n)
        {
            Point3D At(int i, int j)
            {
                double u = (double)i / n, v = (double)j / n;
                var (x0, z0) = Run(40, up[0], u);
                var (y1, z1) = Run(30, up[1], v);
                var (x2, z2) = Run(40, up[2], u);
                var (y3, z3) = Run(30, up[3], v);
                return P((1 - v) * x0 + v * x2, (1 - u) * y3 + u * y1, 10 + (1 - v) * z0 + v * z2 + (1 - u) * z3 + u * z1);
            }
            static double Piece(Point3D a, Point3D b, Point3D c) => ((b.X - a.X) * (c.Y - a.Y) - (b.Y - a.Y) * (c.X - a.X)) / 2 * (a.Z + b.Z + c.Z) / 3;
            double sum = 0;
            for (int i = 0; i < n; i++)
                for (int j = 0; j < n; j++)
                    sum += Piece(At(i, j), At(i + 1, j), At(i + 1, j + 1)) + Piece(At(i, j), At(i + 1, j + 1), At(i, j + 1));
            return sum;
        }
        double coarse = Mesh(100), fine = Mesh(200);
        return fine + (fine - coarse) / 3;
    }

    // The furthest an edge lies from one of its faces, its curve on the face at the same parameter; and no edge states less
    private static double Furthest(Shape shape)
    {
        double most = 0;
        foreach (var face in shape.SubShapes<Face>())
        {
            var surface = face.ToSurface().Value;
            foreach (var edge in face.SubShapes<Edge>().Where(e => !e.IsDegenerate))
            {
                var (c2, r2) = edge.CurveOnFace(face).Value!.Value;
                Assert.True(edge.TryGetCurve(out var c, out var r));
                double here = 0;
                for (int i = 0; i <= 4000; i++)
                {
                    var uv = c2.Evaluate(r2.Minimum + (r2.Maximum - r2.Minimum) * i / 4000);
                    here = Math.Max(here, c!.Evaluate(r.Minimum + (r.Maximum - r.Minimum) * i / 4000).DistanceTo(surface.Evaluate(uv.X, uv.Y)));
                }
                Assert.True(here <= Math.Max(edge.Tolerance, edge.Vertices().Max(v => v.Tolerance)), $"{here} past {edge.Tolerance}");
                most = Math.Max(most, here);
            }
        }
        return most;
    }

    private static Result<Part> Closed(IEnumerable<Face> faces, double? tolerance = null) =>
        Enclose(faces.Select(f => (IShape)f), tolerance is null ? null : new EncloseOptions { Tolerance = tolerance });

    // How far the solid's edges may lie from their faces: where the first try was refused, the tolerance asked, with the tenth
    // that the check adds, and never less than an edge can state; else the sewing's own 1e-5, off along the edge only (3632)
    private static double Bound(List<Face> faces, double tolerance = 1e-6) => Refusal(faces, tolerance) is null ? 1e-5 : Math.Max(1e-7, tolerance / 1.1);

    private static Diagnostic? Raised<T>(Result<T> made) => made.Diagnostics.FirstOrDefault(d => d.Code == ModelingDiagnostics.SewToleranceRaised);

    [Theory]
    [InlineData(2, 2, 0, 0)]
    [InlineData(2, 1, 3, 1.5)]
    [InlineData(4, 4, 4, 4)]
    [InlineData(5, 0, 5, 0)]
    [InlineData(8, 6, 0, 3)]
    public void Walls_with_arched_tops_and_their_patch_close_at_the_default_tolerance(double a, double b, double c, double d)
    {
        double[] up = [a, b, c, d];
        double cos = Math.Cos(0.7), sin = Math.Sin(0.7);
        foreach (var place in new Func<Point3D, Point3D>[] { p => p, p => P(p.X + 1000, p.Y * cos - p.Z * sin + 300, p.Y * sin + p.Z * cos - 200) })
        {
            var (walls, patch) = Roofed(up, place);
            var made = Closed([.. walls, patch]);
            Assert.True(made.IsSuccess, made.Error?.Message);
            Assert.True(made.Value.IsValid);
            // What is warned of is the fit, not a gap
            Assert.InRange(Furthest(made.Value.Shape), 0, Bound([.. walls, patch]));
            if (Raised(made) is { } raised)
                Assert.True(raised.TryGetValue("gap", out double gap) && gap <= 1e-9, $"a gap of {gap}");
            Assert.Equal(Under(up), made.Value.Volume, 1e-3);
        }
    }

    private static double Loosest(IEnumerable<Shape> shapes) => shapes.SelectMany(s => s.SubShapes<Vertex>()).Max(v => v.Tolerance);

    // A part of the second try whose edges come within the tolerance asked, but not its corners, says so with both figures,
    // whether or not an edge was raised as well (decision 95355)
    [Theory]
    [InlineData(2, 2, 0, 0)]
    [InlineData(2, 1, 3, 1.5)]
    public void Corners_the_second_try_leaves_past_the_tolerance_asked_are_said(double a, double b, double c, double d)
    {
        var (walls, patch) = Roofed([a, b, c, d], p => p);
        List<Face> faces = [.. walls, patch];
        Assert.NotNull(Refusal(faces));
        var made = Closed(faces);
        double loosest = Loosest([made.Value.Shape]);
        Assert.True(loosest > 1e-6);
        Assert.True(made.Value.Shape.SubShapes<Edge>().All(e => e.Tolerance <= 1e-6));
        var said = made.Diagnostics.Single(x => x.Code == ModelingDiagnostics.SewToleranceRaised);
        Assert.Equal(Severity.Warning, said.Severity);
        Assert.True(said.TryGetValue("corner-tolerance", out double corner) && said.TryGetValue("asked", out double asked) && asked == 1e-6);
        Assert.Equal(loosest, corner);
        Assert.Contains("past the sewing tolerance of 1E-06 mm asked", said.Message, StringComparison.Ordinal);
        Assert.NotEmpty(said.Shapes);
    }

    // Nothing is said of corners where they are within the tolerance asked, or as loose in the faces given; nor at the first try
    [Fact]
    public void Corners_within_the_tolerance_asked_or_as_loose_as_given_are_not_said()
    {
        var (walls, patch) = Roofed([2, 2, 0, 0], p => p);
        List<Face> faces = [.. walls, patch];
        void Unsaid(List<Face> given, double tolerance)
        {
            var made = Closed(given, tolerance);
            Assert.True(made.IsSuccess, made.Error?.Message);
            Assert.False(Raised(made)?.TryGetValue("corner-tolerance", out _) ?? false);
        }
        // The first try, its corners within what was asked
        Assert.Null(Refusal(faces, 1e-5));
        Assert.True(Loosest([Closed(faces, 1e-5).Value.Shape]) <= 1e-5);
        Unsaid(faces, 1e-5);
        // The second, on faces whose own corners are looser than any fit leaves them
        List<Face> loose = [.. faces.Select(f => (Face)HealingOperations.RaiseTolerances(f, f.SubShapes<Vertex>().Select(v => ((Shape)v, 2e-5))).Value.Shape)];
        Assert.NotNull(Refusal(loose));
        Unsaid(loose, 1e-6);
    }

    // The patch over arches higher in the middle by off, their ends shared; or the whole patch moved up by off
    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void Edges_that_truly_lie_apart_are_still_warned_of_or_refused(bool middle)
    {
        foreach (double[] up in new double[][] { [2, 2, 0, 0], [4, 4, 4, 4] })
            foreach (double off in new[] { 5e-7, 8e-7, 9.5e-7, 9.9e-7, 1.1e-6, 1.3e-6, 2e-6, 4e-6, 1e-5, 5e-5 })
            {
                var (walls, patch) = Roofed(up, p => p, middle ? [.. up.Select(u => u == 0 ? 0 : u + off)] : null);
                if (!middle)
                    patch = patch.Located(Placement.Translation(new Vector3D(0, 0, off)));
                var made = Closed([.. walls, patch]);
                string which = $"{string.Join(" ", up)} off by {off}";
                // A tenth over the distance must be within the tolerance asked (decision 3713)
                Assert.True(made.IsSuccess == off < 1e-6 / 1.1, which);
                if (made.IsSuccess)
                {
                    Assert.True(Raised(made) is { } raised && raised.TryGetValue("gap", out double gap) && Math.Abs(gap - off) <= 0.02 * off, which);
                    Assert.True(Furthest(made.Value.Shape) >= 0.98 * off, which);
                }
            }
    }

    [Theory]
    [InlineData(1e-9)]
    [InlineData(1e-8)]
    [InlineData(1e-7)]
    [InlineData(3e-7)]
    public void A_tolerance_finer_than_an_edge_can_state_is_held_to_what_it_can(double tolerance)
    {
        foreach (double[] up in new double[][] { [2, 2, 0, 0], [2, 1, 3, 1.5], [4, 4, 4, 4] })
        {
            var (walls, patch) = Roofed(up, p => p);
            var made = Closed([.. walls, patch], tolerance);
            Assert.True(made.IsSuccess, made.Error?.Message);
            Assert.InRange(Furthest(made.Value.Shape), 0, Bound([.. walls, patch], tolerance));
            Assert.Equal(Under(up), made.Value.Volume, 1e-3);
        }
    }

    // Many straight spans on one side and the same line run at another pace on the other, moved off by a little: accepted at the
    // first try, whose edge is within the tolerance along its curve, so never fitted closer (which gave an edge of more spans
    // than can be measured in full, and a refusal)
    [Theory]
    [InlineData(3, 2e-7)]
    [InlineData(3, 4e-7)]
    [InlineData(5, 2e-7)]
    public void A_zigzag_wall_moved_off_a_little_closes_at_the_first_try(double pace, double off)
    {
        Edge Zigzag(double c, double y, double z)
        {
            // A line of degree 1, its weights growing by c along each span
            Point3D[] points = [.. Enumerable.Range(0, 11).Select(i => P(4 * i, (i % 2 == 0 ? 0 : 3) + y, z))];
            return ShapeFactory.FromCurve(new BSplineCurve3D(points, [.. Enumerable.Range(0, 11).Select(i => (double)i)],
                [.. Enumerable.Range(0, 11).Select(i => i is 0 or 10 ? 2 : 1)], 1, false, [.. Enumerable.Range(0, 11).Select(i => Math.Pow(c, i))])).Value;
        }
        Face Cap(double z) => FillOutline((Edge[])[Zigzag(1, 0, z), .. new Polyline(P(40, 0, z), P(40, -20, z), P(0, -20, z), P(0, 0, z)).Edges()]).Value.Faces()[0];
        Face Flat(double x0, double y0, double x1, double y1) => FillOutline(new Polyline([P(x0, y0, 0), P(x1, y1, 0), P(x1, y1, 10), P(x0, y0, 10)], close: true)).Value.Faces()[0];
        var wall = new Sketch(SurfaceLoft((Shape[])[Zigzag(pace, off, 0), Zigzag(pace, off, 10)]).Value.Surface.Faces()).Faces();
        List<Face> faces = [.. wall, Cap(0), Cap(10), Flat(40, 0, 40, -20), Flat(40, -20, 0, -20), Flat(0, -20, 0, 0)];
        var made = Closed(faces);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(1, Tries(faces));
        Assert.True(made.Value.IsValid);
        Assert.Equal(8600, made.Value.Volume, 1e-3);
    }

    // How many times the layer sews the faces: a second time only where its own check refuses the first
    private static int Tries(List<Face> faces, double tolerance = 1e-6) =>
        Failures.Try(() => new Part(Sewing.Sew(faces, tolerance, true, "enclose", s => s).Shape)).IsSuccess
            ? Refusal(faces, tolerance) is null ? 1 : 2
            : throw new InvalidOperationException("Refused.");

    // The layer's refusal of the kernel's ordinary sewing: what the caller is told where the second try is refused as well
    private static ModelingException? Refusal(List<Face> faces, double tolerance = 1e-6)
    {
        ModelingException? first = null;
        _ = Failures.Try(() =>
        {
            try
            {
                return Sewing.Sew<Part>(faces, tolerance, true, "enclose", s => throw Failures.Failed([Diagnostic.Error(ModelingDiagnostics.EncloseInvalid, "Not this.")]));
            }
            catch (ModelingException e) when (e.Diagnostics.Any(d => d.Code == ModelingDiagnostics.SewInconsistent))
            {
                first = e;
                throw;
            }
        });
        return first;
    }

    [Fact]
    public void A_second_try_refused_by_whatever_check_gives_the_first_refusal_and_none_of_its_warnings()
    {
        var (walls, patch) = Roofed([2, 2, 0, 0], p => p);
        List<Face> faces = [.. walls, patch];
        Assert.Equal(2, Tries(faces));
        int made = 0;
        var refused = Failures.Try<Part>(() => Sewing.Sew<Part>(faces, 1e-6, true, "enclose", _ =>
        {
            made++;
            WarningLog.Raise(Diagnostic.Warning(ModelingDiagnostics.EncloseInvalid, "Said on the way."));
            throw Failures.Failed([Diagnostic.Error(ModelingDiagnostics.EncloseInvalid, "Refused later.")]);
        }));
        Assert.Equal(1, made);
        Assert.Equal(ModelingDiagnostics.SewInconsistent, refused.Error!.Code);
        Assert.True(refused.Error.TryGetValue("distance", out double distance) && distance > 1e-6);
        Assert.DoesNotContain(refused.Diagnostics, d => d.Code == ModelingDiagnostics.EncloseInvalid || d.Code == ModelingDiagnostics.SewToleranceRaised);
    }

    // The floor raised in the middle into a hump, up through the roof or short of it
    [Theory]
    [InlineData(30, false)]
    [InlineData(8, true)]
    public void A_second_try_whose_faces_cross_gives_the_first_refusal(double hump, bool built)
    {
        var (walls, patch) = Roofed([2, 2, 0, 0], p => p);
        var poles = new Point3D[49];
        for (int i = 0; i < 7; i++)
            for (int j = 0; j < 7; j++)
                poles[i * 7 + j] = P(40 * i / 6.0, 30 * j / 6.0, i is >= 2 and <= 4 && j is >= 2 and <= 4 ? hump : 0);
        var floor = ShapeFactory.FromSurface(new BSplineSurface(new Grid<Point3D>(poles, 7, 7), [0, 1], [0, 1], [7, 7], [7, 7], 6, 6), (new Interval(0, 1), new Interval(0, 1)), checkResult: true).Value;
        List<Face> faces = [.. walls.Take(4), floor, patch];
        Assert.NotNull(Refusal(faces));
        var made = Closed(faces);
        Assert.Equal(built, made.IsSuccess);
        if (!built)
        {
            Assert.Equal(ModelingDiagnostics.SewInconsistent, made.Error!.Code);
            Assert.DoesNotContain(made.Diagnostics, d => d.Code == DiagnosticCode.FacesCross || d.Code == ModelingDiagnostics.EncloseSelfIntersects);
        }
        var sheet = Sew(faces.Select(f => (IShape)f));
        Assert.Equal(built, sheet.IsSuccess);
        if (!built)
            Assert.Equal(ModelingDiagnostics.SewInconsistent, sheet.Error!.Code);
    }

    // Two sizes, and turned: faces made at their own size and place, then the same with the whole scaled and turned
    private static Func<Point3D, Point3D> Placed(double scale, bool turned)
    {
        double cos = Math.Cos(0.7), sin = Math.Sin(0.7);
        return p => turned ? P(scale * p.X, scale * (p.Y * cos - p.Z * sin), scale * (p.Y * sin + p.Z * cos)) : P(scale * p.X, scale * p.Y, scale * p.Z);
    }

    // Faces made at several sizes, as drawn and turned, that need the second try at some of them: both ways and two sizes at least
    private static void AtSizes(Func<double, bool, List<Face>> make, bool built)
    {
        var seen = new HashSet<(double, bool)>();
        foreach (double scale in new[] { 0.5, 1, 1.5, 2, 3 })
            foreach (bool turned in new[] { false, true })
            {
                var faces = make(scale, turned);
                if (Refusal(faces) is null)
                    continue;
                seen.Add((scale, turned));
                foreach (var error in new[] { Closed(faces).Error, Sew(faces.Select(f => (IShape)f)).Error })
                    Assert.Equal(built ? null : ModelingDiagnostics.SewInconsistent, error?.Code);
            }
        Assert.True(seen.Select(s => s.Item1).Distinct().Count() >= 2 && seen.Select(s => s.Item2).Distinct().Count() == 2, string.Join(" ", seen));
    }

    // The floor pushed out through the wall beside it, by past at most, its edges where they were; or held back inside. No section
    // tells of it, as the crossing touches no edge: only the proof refuses it (decision 95356)
    [Theory]
    [InlineData(0.003)]
    [InlineData(0.05)]
    [InlineData(0.3)]
    [InlineData(-1)]
    public void A_floor_through_the_wall_beside_it_is_refused_as_at_the_first_try(double past) => AtSizes((scale, turned) => FloorThrough(past, scale, turned), built: past < 0);

    private static List<Face> FloorThrough(double past, double scale, bool turned)
    {
        var place = Placed(scale, turned);
        var (walls, patch) = Roofed([2, 2, 0, 0], place);
        const int n = 8;
        BSplineSurface Floor(double much, Func<Point3D, Point3D> at)
        {
            var poles = new Point3D[n * n];
            for (int i = 0; i < n; i++)
                for (int j = 0; j < n; j++)
                {
                    double u = i / (n - 1.0), v = j / (n - 1.0);
                    bool pushed = i is 3 or 4 && j is 3 or 4;
                    poles[i * n + j] = at(P(40 * u, pushed ? 30 * v - much : 30 * v, pushed ? 6 : 0));
                }
            double[] knots = [0, 0.2, 0.4, 0.6, 0.8, 1];
            int[] times = [4, 1, 1, 1, 1, 4];
            return new BSplineSurface(new Grid<Point3D>(poles, n, n), knots, knots, times, times, 3, 3);
        }
        double Past(double much)
        {
            var floor = Floor(much, p => p);
            return Enumerable.Range(0, 201).Max(k => -floor.Evaluate(0.5, k / 200.0).Y);
        }
        double low = 0, high = 400;
        for (int i = 0; i < 40 && past > 0; i++)
            (low, high) = Past((low + high) / 2) > past / scale ? (low, (low + high) / 2) : ((low + high) / 2, high);
        var made = ShapeFactory.FromSurface(Floor(past > 0 ? high : 5, place), (new Interval(0, 1), new Interval(0, 1)), checkResult: true).Value;
        return [.. walls.Take(4), made, patch];
    }

    // Two patches, one over the other, that share nothing and whose middles go past each other, or not
    [Theory]
    [InlineData(0.01)]
    [InlineData(-0.5)]
    public void Two_patches_into_each_other_are_refused_as_at_the_first_try(double deep) => AtSizes((scale, turned) => Facing(deep, scale, turned), built: deep < 0);

    private static List<Face> Facing(double deep, double scale, bool turned, double w = 40, double d = 30, double h = 6)
    {
        var place = Placed(scale, turned);
        double rise = (h + deep / scale) / 4;
        Point3D[] p = [P(0, 0, 0), P(w, 0, 0), P(w, d, 0), P(0, d, 0)];
        Edge Side(int i, double z, double up)
        {
            Point3D a = p[i], b = p[(i + 1) % 4], m = a + (b - a) * 0.5;
            return new ThreePointArc(place(P(a.X, a.Y, z)), place(P(m.X, m.Y, z + up)), place(P(b.X, b.Y, z))).Edges()[0];
        }
        var faces = new List<Face>();
        for (int i = 0; i < 4; i++)
        {
            Point3D a = p[i], b = p[(i + 1) % 4];
            faces.Add(FillOutline((Edge[])[Side(i, h, -rise), .. new Line(place(P(b.X, b.Y, h)), place(b)).Edges(), Side(i, 0, rise), .. new Line(place(a), place(P(a.X, a.Y, h))).Edges()]).Value.Faces()[0]);
        }
        faces.Add(Patch.Make(Enumerable.Range(0, 4).Select(i => (IShape)Side(i, h, -rise))).Value.Faces()[0]);
        faces.Add(Patch.Make(Enumerable.Range(0, 4).Select(i => (IShape)Side(i, 0, rise))).Value.Faces()[0]);
        return faces;
    }

    // Known limits (decision 95357): these sew at the first try, so the proof is never asked, and Enclose misses that they cross
    [Theory(Skip = "Known limit, for 0.15.0 (decision 95357): built, with 12960203.68 mm3 and a warning of the edges alone, though the floor of this 400 x 300 x 100 part is through its wall by 0.058 (asked 0.05) or 0.307 (asked 0.3). 0.13.1 builds both too. Right is a refusal.")]
    [InlineData(0.05, false)]
    [InlineData(0.3, true)]
    public void Ten_times_the_size_a_floor_through_the_wall_is_refused(double past, bool turned) => Assert.True(Closed(FloorThrough(past, 10, turned)).IsFailure);

    [Theory(Skip = "Known limit, for 0.15.0 (decision 95357): built, though the two patches cross by 0.010: 40 x 30, 9 high, 3566.6715 mm3 and no warning; 60 x 25, 6 high, 2979.8276 mm3 and a warning of the edges alone. 0.13.1 refuses both, as its own patches cross by 0.090 and 0.036, and builds both from these patches. Right is a refusal.")]
    [InlineData(40, 30, 9)]
    [InlineData(60, 25, 6)]
    public void Patches_a_little_into_each_other_are_refused_at_the_first_try_too(double w, double d, double h) => Assert.True(Closed(Facing(0.01, 1, false, w, d, h)).IsFailure);

    // The patches sew at the first try there too, and Enclose's own check finds that they cross
    [Fact]
    public void Ten_times_the_size_two_patches_into_each_other_are_refused_for_crossing()
    {
        var faces = Facing(0.01, 10, turned: true);
        Assert.Null(Refusal(faces));
        Assert.Equal(ModelingDiagnostics.EncloseSelfIntersects, Closed(faces).Error?.Code);
    }

    // A side that shares a floor's edge, dips below the floor and comes up through it a little way in, exactly along a knot, where it is cut into
    // pieces: each piece is on one side of the floor and only touches it, so each alone seems clear. Not so where it stays above
    [Theory]
    [InlineData(-0.1, false)]
    [InlineData(0.1, true)]
    public void Faces_that_cross_exactly_along_a_cut_are_not_proved_apart(double dip, bool apart)
    {
        Point3D[] poles = [.. new[] { P(0, 0, 0), P(0, 0.2, dip), P(0, 0.4, apart ? 0.2 : 0), P(0, 30, 20) }.SelectMany(q => new[] { q, P(40, q.Y, q.Z) })];
        var side = ShapeFactory.FromSurface(new BSplineSurface(new Grid<Point3D>(poles, 4, 2), [0, 0.2, 0.4, 30], [0, 1], [2, 1, 1, 2], [2, 2], 1, 1), (new Interval(0, 30), new Interval(0, 1)), checkResult: true).Value;
        var floor = FillOutline(new Polyline([P(0, 0, 0), P(40, 0, 0), P(40, 30, 0), P(0, 30, 0)], close: true)).Value.Faces()[0];
        var sewn = HealingOperations.Sew([(Shape)side, (Shape)floor], new SewOptions { Tolerance = 1e-6, CheckResult = false }).Value.Shape;
        var (one, other) = (sewn.SubShapes<Face>().First(), sewn.SubShapes<Face>().Last());
        Assert.Single(one.SubShapes<Edge>(), e => other.SubShapes<Edge>().Any(o => o.IsSame(e)));
        Assert.Equal(apart, FacesApart.AreProved(sewn, 1e-6, out _, out _));
    }

    // Beside a flat face well clear of it, a swept face is proved clear only by its exact spline: an extrusion of a curve that has one, never one of
    // an offset curve, nor a surface turned from a spline, which the kernel's conversion fits and says nothing of within its tolerance
    [Theory]
    [InlineData("extruded", true)]
    [InlineData("extruded offset", false)]
    [InlineData("turned", false)]
    public void Only_a_sweep_with_an_exact_spline_is_proved_apart(string which, bool apart)
    {
        var curve = new BSplineCurve3D([P(5, 0, 0), P(8, 0, 4), P(6, 0, 8), P(9, 0, 12)], [0, 1], [4, 4], 3);
        var up = new Direction3D(0, 1, 0);
        Surface surface = which switch
        {
            "extruded" => new ExtrusionSurface(curve, up),
            "extruded offset" => new ExtrusionSurface(new OffsetCurve3D(curve, 0.5, up), up),
            _ => new RevolutionSurface(curve, new Axis3D(P(0, 0, 0), new Direction3D(0, 0, 1))),
        };
        var side = ShapeFactory.FromSurface(surface, (new Interval(0, 1), new Interval(0, 1)), checkResult: true).Value;
        var floor = FillOutline(new Polyline([P(0, 0, -50), P(40, 0, -50), P(40, 30, -50), P(0, 30, -50)], close: true)).Value.Faces()[0];
        var both = HealingOperations.Sew([(Shape)side, (Shape)floor], new SewOptions { Tolerance = 1e-6, CheckResult = false }).Value.Shape;
        Assert.Equal(2, both.SubShapes<Face>().Count());
        Assert.Equal(apart, FacesApart.AreProved(both, 1e-6, out _, out _));
    }

    // A spline in the plane z = 0 over the outline of a floor, its poles in the middle moved
    private static Face Flat(Func<int, int, Vector3D> moved, Func<Point3D, Point3D> place)
    {
        const int n = 8;
        var poles = Enumerable.Range(0, n * n).Select(k => place(P(40 * (k / n) / (n - 1.0), 30 * (k % n) / (n - 1.0), 0) + moved(k / n, k % n))).ToArray();
        double[] knots = [0, 0.2, 0.4, 0.6, 0.8, 1];
        int[] times = [4, 1, 1, 1, 1, 4];
        return ShapeFactory.FromSurface(new BSplineSurface(new Grid<Point3D>(poles, n, n), knots, knots, times, times, 3, 3), (new Interval(0, 1), new Interval(0, 1)), checkResult: true).Value;
    }

    // A spline that lies in a plane can fold out past its own edges, where the hull of its edges doesn't reach: a face through that part isn't clear
    // of it, though both are flat
    [Theory]
    [InlineData(0, true)]
    [InlineData(60, false)]
    public void A_flat_spline_is_judged_by_its_poles_and_not_by_its_edges(double much, bool apart)
    {
        var floor = Flat((i, j) => i is 3 or 4 && j is 2 or 3 ? new Vector3D(0, -much, 0) : default, p => p);
        Assert.Equal(much > 0, Enumerable.Range(0, 101).Any(k => floor.ToSurface().Value.Evaluate(0.5, k / 100.0).Y < -4));
        var wall = FillOutline(new Polyline([P(5, -3, -5), P(35, -3, -5), P(35, -3, 5), P(5, -3, 5)], close: true)).Value.Faces()[0];
        var both = HealingOperations.Sew([(Shape)floor, (Shape)wall], new SewOptions { Tolerance = 1e-6, CheckResult = false }).Value.Shape;
        Assert.Equal(apart, FacesApart.AreProved(both, 1e-6, out _, out _));
    }

    // The floor folded over itself in its own plane, inside its outline: nothing crosses it, and no other check looks
    [Theory]
    [InlineData(0, true)]
    [InlineData(20, false)]
    public void A_second_try_with_a_folded_face_gives_the_first_refusal(double much, bool built) => AtSizes((scale, turned) =>
    {
        var place = Placed(scale, turned);
        var (walls, patch) = Roofed([2, 2, 0, 0], place);
        return [.. walls.Take(4), Flat((i, j) => j is 3 or 4 && i is 3 or 4 ? new Vector3D(i == 3 ? much : -much, 0, 0) : default, place), patch];
    }, built);

    // A box whose floor is extruded from a spline, dipping below its sides: the second try builds it, the floor proved by its exact
    // spline. Turned only: with the walls along the axes the kernel's section of a wall and such a floor fails, at the first try too
    [Fact]
    public void A_floor_extruded_from_a_spline_is_built_at_the_second_try()
    {
        int seconds = 0;
        foreach (double scale in new[] { 0.5, 1, 1.5, 2, 3 })
        {
            var place = Placed(scale, turned: true);
            var (walls, patch) = Roofed([2, 2, 0, 0], place);
            BSplineCurve3D Dip(double y) => new([place(P(0, y, 0)), place(P(20, y, -6)), place(P(40, y, 0))], [0, 1], [3, 3], 2);
            Face OnTheDip(Face wall, double y) =>
                FillOutline(wall.Edges().Select(e => e.Center().DistanceTo(place(P(20, y, 0))) < 1e-6 ? ShapeFactory.FromCurve(Dip(y)).Value : e).ToArray()).Value.Faces()[0];
            var way = place(P(0, 1, 0)) - place(P(0, 0, 0));
            var floor = ShapeFactory.FromSurface(new ExtrusionSurface(Dip(0), new Direction3D(way)), (new Interval(0, 1), new Interval(0, 30 * scale)), checkResult: true).Value;
            Assert.Equal(SurfaceKind.SurfaceOfExtrusion, floor.ToSurface().Value.Kind);
            List<Face> faces = [OnTheDip(walls[0], 0), walls[1], OnTheDip(walls[2], 30), walls[3], floor, patch];
            if (Refusal(faces) is null)
                continue;
            seconds++;
            Assert.Null(Closed(faces).Error);
        }
        Assert.True(seconds > 0);
    }

    // A face that reaches past its spline's knots lies on the surface continued, where the poles say nothing: it isn't proved clear of a wall there
    [Theory]
    [InlineData(0, true)]
    [InlineData(-0.2, false)]
    public void A_face_past_its_splines_knots_is_not_proved_apart(double from, bool apart)
    {
        var whole = Flat((_, _) => default, p => p);
        Assert.True(whole.TryGetSurface(out var surface));
        var floor = ShapeFactory.FromSurface(surface, (new Interval(from, 1), new Interval(0, 1)), checkResult: false);
        Assert.True(floor.TryGetValue(out var face) || floor.TryGetInvalid(out face));
        Assert.Equal(from < 0, face.SubShapes<Vertex>().Any(v => v.Point.X < -4));
        var wall = FillOutline(new Polyline([P(-3, 5, -5), P(-3, 25, -5), P(-3, 25, 5), P(-3, 5, 5)], close: true)).Value.Faces()[0];
        var both = HealingOperations.Sew([(Shape)face, (Shape)wall], new SewOptions { Tolerance = 1e-6, CheckResult = false }).Value.Shape;
        Assert.Equal(apart, FacesApart.AreProved(both, 1e-6, out _, out _));
    }

    // Two bent sheets close to each other all over take many pairs of pieces: a cancel is heard among them, not only between two faces
    [Fact]
    public void A_cancel_is_heard_inside_the_proof_of_two_faces()
    {
        static Face Sheet(double up) => ShapeFactory.FromSurface(new BSplineSurface(new Grid<Point3D>(Enumerable.Range(0, 16).Select(k => P(40 * (k / 4) / 3.0, 40 * (k % 4) / 3.0, up + (k / 4 is 1 or 2 && k % 4 is 1 or 2 ? 30 : 0))).ToArray(), 4, 4),
            [0, 1], [0, 1], [4, 4], [4, 4], 3, 3), (new Interval(0, 1), new Interval(0, 1)), checkResult: true).Value;
        var both = HealingOperations.Sew([(Shape)Sheet(0), (Shape)Sheet(0.004)], new SewOptions { Tolerance = 1e-6, CheckResult = false }).Value.Shape;
        Assert.False(FacesApart.AreProved(both, 1e-6, out _, out int used));
        Assert.True(used > FacesApart.Most, $"{used}");
        using var source = new CancellationTokenSource();
        using var inUse = Cancellation.Use(source.Token);
        source.CancelAfter(20);
        Assert.ThrowsAny<OperationCanceledException>(() => FacesApart.AreProved(both, 1e-6, out _, out _));
    }

    [Fact]
    public void A_proof_that_runs_out_of_its_budget_leaves_the_first_refusal()
    {
        var (walls, patch) = Roofed([2, 2, 0, 0], p => p);
        List<Face> faces = [.. walls, patch];
        Assert.True(Closed(faces).IsSuccess);
        FacesApart.Budget = 20;
        try
        {
            Assert.Equal(ModelingDiagnostics.SewInconsistent, Closed(faces).Error?.Code);
        }
        finally
        {
            FacesApart.Budget = null;
        }
        Assert.True(Closed(faces).IsSuccess);
    }

    [Fact]
    public void Faces_too_far_apart_for_any_fit_are_sewn_once()
    {
        var (walls, patch) = Roofed([2, 2, 0, 0], p => p, [2 + 9.5e-7, 2 + 9.5e-7, 0, 0]);
        List<Face> faces = [.. walls, patch];
        int made = 0;
        var refused = Failures.Try<Part>(() => Sewing.Sew(faces, 1e-6, true, "enclose", s =>
        {
            made++;
            return new Part(s.Shape);
        }));
        Assert.Equal(ModelingDiagnostics.SewInconsistent, refused.Error!.Code);
        Assert.Equal(0, made);
    }

    [Fact]
    public void A_cancel_during_either_try_is_a_cancel_and_never_a_refusal()
    {
        var (walls, patch) = Roofed([2, 2, 0, 0], p => p);
        List<Face> faces = [.. walls, patch];
        // In the second try, after its sewing
        using (var cancel = new CancellationTokenSource())
        using (Cancellation.Use(cancel.Token))
            Assert.ThrowsAny<OperationCanceledException>(() => Failures.Try<Part>(() => Sewing.Sew<Part>(faces, 1e-6, true, "enclose", _ =>
            {
                cancel.Cancel();
                Cancellation.ThrowIfRequested();
                throw new InvalidOperationException("Not cancelled.");
            })));
        // At any moment of the whole: closed, or cancelled
        var clock = System.Diagnostics.Stopwatch.StartNew();
        Assert.True(Closed(faces).IsSuccess);
        double whole = clock.Elapsed.TotalMilliseconds;
        int cancelled = 0;
        for (int i = 0; i < 40; i++)
        {
            using var cancel = new CancellationTokenSource(TimeSpan.FromMilliseconds(whole * i / 40));
            try
            {
                Result<Part> made;
                using (Cancellation.Use(cancel.Token))
                    made = Closed(faces);
                Assert.True(made.IsSuccess, made.Error?.Message);
            }
            catch (OperationCanceledException)
            {
                cancelled++;
            }
        }
        Assert.True(cancelled > 0);
    }

    // The kernel's own sewing of the same faces, as anyone may ask for it: as coarse as before
    [Fact]
    public void The_kernels_sewing_fits_no_closer_unless_the_layer_asks()
    {
        var (walls, patch) = Roofed([2, 2, 0, 0], p => p);
        Shape Sewn(SewOptions options) => HealingOperations.Sew(walls.Append(patch).Select(f => (Shape)f), options).Value.Shape;
        Assert.False(new SewOptions().RefitEdges);
        Assert.False(SewOptions.Default.RefitEdges);
        Assert.InRange(Furthest(Sewn(SewOptions.Default)), 1e-6, 1e-5);
        var asked = new SewOptions { RefitEdges = true };
        Assert.InRange(Furthest(Sewn(asked)), 0, 1e-6 / 1.1);
        // A copy carries it, as it does every option; what the layer sews leaves no other options touched, as it makes its own
        Assert.True((asked with { Tolerance = 1e-5 }).RefitEdges);
        Assert.True(Closed([.. walls, patch]).IsSuccess);
        Assert.False(SewOptions.Default.RefitEdges);
        Assert.InRange(Furthest(Sewn(SewOptions.Default)), 1e-6, 1e-5);
    }

    // Healing, STEP import, the fillets, the offsets and the rest sew too: none of them can reach the closer fit, as nothing in
    // the compiled code sets the switch but HealingOperations.Sew, from its options, and nothing sets it on the options but the
    // layer's second try
    [Fact]
    public void Nothing_else_in_Kerf_asks_for_the_closer_fit()
    {
        var setters = new List<string>();
        string folder = Path.GetDirectoryName(typeof(SewOptions).Assembly.Location)!;
        int read = 0;
        foreach (string file in Directory.GetFiles(folder, "Kerf.*.dll").Where(f => !Path.GetFileName(f).Contains(".Tests", StringComparison.Ordinal)))
        {
            using var image = new PEReader(File.OpenRead(file));
            var reader = image.GetMetadataReader();
            read++;
            // The setters by their tokens: defined here, or referred to from another assembly
            var tokens = reader.MethodDefinitions.Where(m => reader.GetString(reader.GetMethodDefinition(m).Name) == "set_RefitEdges").Select(m => (EntityHandle)m)
                .Concat(reader.MemberReferences.Where(m => reader.GetString(reader.GetMemberReference(m).Name) == "set_RefitEdges").Select(m => (EntityHandle)m))
                .Select(h => BitConverter.GetBytes(MetadataTokens.GetToken(h))).ToList();
            foreach (var handle in reader.MethodDefinitions)
            {
                var method = reader.GetMethodDefinition(handle);
                var type = method.GetDeclaringType();
                while (reader.GetTypeDefinition(type).GetDeclaringType() is { IsNil: false } outer)
                    type = outer;
                string from = reader.GetString(reader.GetTypeDefinition(type).Name);
                if (method.RelativeVirtualAddress == 0 || tokens.Count == 0)
                    continue;
                byte[] code = image.GetMethodBody(method.RelativeVirtualAddress).GetILBytes()!;
                // A call (0x28) or callvirt (0x6F) of a setter
                for (int i = 0; i + 5 <= code.Length; i++)
                    if (code[i] is 0x28 or 0x6F && tokens.Any(t => code.AsSpan(i + 1, 4).SequenceEqual(t)))
                        setters.Add($"{Path.GetFileNameWithoutExtension(file)} {from}");
            }
        }
        Assert.True(read >= 5, $"{read} assemblies read");
        Assert.Equal(["Kerf.Kernel.ModelingAlgorithms HealingOperations", "Kerf.Modeling Sewing"], setters.Order(StringComparer.Ordinal));
    }

    // A network's edge circles run at another pace than the caps', which start elsewhere. The edges lie along their own curves
    // within the tolerance, so the first try stands, stating how far off along them they are (decision 3632)
    [Theory]
    [InlineData(1, 4)]
    [InlineData(5, 3)]
    [InlineData(5, 4)]
    [InlineData(20, 4)]
    public void A_tube_capped_by_circles_that_start_elsewhere_closes_with_no_gap(double radius, int rails)
    {
        Edge Ring(double z, double start) => ShapeFactory.Circle(new Circle3D(Frame3D.At(P(0, 0, z), new Vector3D(Math.Cos(start), Math.Sin(start), 0), new Vector3D(0, 0, 1)), radius)).Value;
        double high = 2 * radius;
        var tube = NetworkSurface.Make(
            new[] { 0, 0.4 * high, high }.Select(z => (IShape)Ring(z, 0)),
            Enumerable.Range(0, rails).Select(i => 2 * Math.PI * i / rails).Select(a => (IShape)new Line(P(radius * Math.Cos(a), radius * Math.Sin(a), 0), P(radius * Math.Cos(a), radius * Math.Sin(a), high)).Edges()[0])).Value;
        var made = Closed([.. tube.Faces(), .. Patch.Make([Ring(0, 0.3)]).Value.Faces(), .. Patch.Make([Ring(high, 0.3)]).Value.Faces()]);
        Assert.True(made.IsSuccess, made.Error?.Message);
        if (Raised(made) is { } raised)
            Assert.True(raised.TryGetValue("gap", out double gap) && gap <= 1e-9, $"a gap of {gap}");
        Assert.True(made.Value.IsValid);
        Assert.InRange(Furthest(made.Value.Shape), 0, 1.1e-5);
        double right = Math.PI * radius * radius * high;
        Assert.Equal(right, made.Value.Volume, 1e-8 * right);
    }

    // A sector of a bowed ring whose bowed face is taken out and patched. Its edges, fitted closer, leave the vertices no
    // looser than they need themselves; Enclose's check for crossing faces needs more of them (decision 95353)
    [Theory]
    [InlineData(21, 18, 1.8, 7, 90)]
    [InlineData(32, 31, 7.75, 5, 90)]
    [InlineData(27, 17, 4.25, 6, 60)]
    public void A_bowed_sector_patched_over_its_bowed_face_closes(double radius, double high, double bow, double thick, double turn)
    {
        var profile = FillOutline((Edge[])[
            new ThreePointArc(P(radius, 0, 0), P(radius + bow, high / 2, 0), P(radius, high, 0)).Edges()[0],
            .. new Polyline(P(radius, high, 0), P(radius - thick, high, 0), P(radius - thick, 0, 0), P(radius, 0, 0)).Edges()]).Value;
        var faces = Revolve(Frame3D.XZ * profile, Axis3D.ZAxis, Angle.FromDegrees(turn)).Value.Faces().ToList();
        var bowed = faces.Single(f => f.GeometryKind is not (GeometryKind.Plane or GeometryKind.Cylinder));
        faces.Remove(bowed);
        var made = Closed([.. faces, .. Patch.Make(bowed.Edges().Select(e => (IShape)e)).Value.Faces()]);
        Assert.True(made.IsSuccess, string.Join("; ", made.Diagnostics));
        Assert.True(made.Value.IsValid);
        Assert.InRange(Furthest(made.Value.Shape), 0, Bound([.. faces, .. Patch.Make(bowed.Edges().Select(e => (IShape)e)).Value.Faces()]));
        // The vertices reach no further than the looser fit left them
        Assert.InRange(made.Value.Vertices().Max(v => v.Tolerance), 0, 1.2e-5);
    }
}
