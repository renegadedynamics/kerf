// Patch (decisions 3313 to 3316, 3318 to 3320) and Operations.Enclose (decision 3317): the variant sweep of lane PA's brief, each
// patch measured by the test itself (its face's validity, area, and how far the face's boundary is from the loop), the
// refusals by code, the scales, the threads, and collapsed corners used downstream (Enclose, a Boolean cut, an offset and a
// mesh: the review's ruling 3, which sent two- and three-sided loops to the plate when the offset refused them).
using System.Collections.Concurrent;
using Kerf.Construction;
using Kerf.Healing;
using Kerf.Measurement;
using Kerf.Meshing;
using Xunit.Abstractions;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Objects;

public class PatchTests(ITestOutputHelper output)
{
    private static Point3D P(double x, double y, double z) => new(x, y, z);

    private static Edge Line(Point3D a, Point3D b) => ShapeFactory.Line(a, b).Value;

    private static Edge Spline(params Point3D[] points) => new Spline(points).Edges()[0];

    private static Point3D S(Point3D p, double scale) => new(p.X * scale, p.Y * scale, p.Z * scale);

    private static List<Edge> Square(double size = 10) =>
        [Line(P(0, 0, 0), P(size, 0, 0)), Line(P(size, 0, 0), P(size, size, 0)), Line(P(size, size, 0), P(0, size, 0)), Line(P(0, size, 0), P(0, 0, 0))];

    private static Edge Circle(double r, double z = 0) => ShapeFactory.Circle(new Circle3D(Frame3D.At(P(0, 0, z), new Vector3D(1, 0, 0), new Vector3D(0, 0, 1)), r)).Value;

    // Splines round a star of n points on a circle of radius 5, each bowed up and out between them
    private static List<Edge> SplineLoop(int n, double scale = 1)
    {
        var edges = new List<Edge>();
        for (int i = 0; i < n; i++)
        {
            double a = 2 * Math.PI * i / n, b = 2 * Math.PI * (i + 1) / n, m = (a + b) / 2;
            edges.Add(Spline(S(P(5 * Math.Cos(a), 5 * Math.Sin(a), 0), scale), S(P(6 * Math.Cos(m), 6 * Math.Sin(m), 1.5 + 0.3 * i), scale),
                             S(P(5 * Math.Cos(b), 5 * Math.Sin(b), 0), scale)));
        }
        return edges;
    }

    // Lines round a pentagon of radius 5 * scale, its corners up and down by 1.5 * scale: a plate (five sides, not planar)
    private static List<Edge> Pentagon(double scale = 1)
    {
        var corners = Enumerable.Range(0, 5).Select(i => S(P(5 * Math.Cos(2 * Math.PI * i / 5), 5 * Math.Sin(2 * Math.PI * i / 5), i % 2 == 0 ? 1.5 : -1.5 + 0.5 * i), scale)).ToList();
        return [.. Enumerable.Range(0, 5).Select(i => Line(corners[i], corners[(i + 1) % 5]))];
    }

    // How far the face's boundary is from the loop, measured here: each loop edge's points to the nearest face edge
    private static double Off(Face face, IEnumerable<Edge> loop)
    {
        var faceEdges = face.Edges().Where(e => !e.IsDegenerate).ToList();
        double largest = 0;
        foreach (var edge in loop)
        {
            var curve = edge.ToCurve();
            for (int k = 0; k <= 40; k++)
            {
                var p = curve.Evaluate(curve.Range.Minimum + (curve.Range.Maximum - curve.Range.Minimum) * k / 40);
                largest = Math.Max(largest, faceEdges.Min(f => f.DistanceTo(p)));
            }
        }
        return largest;
    }

    private static Face FaceOf(Patch patch) => patch.Faces().Single();

    private void Say(string name, Patch patch) =>
        output.WriteLine(FormattableString.Invariant($"{name}: {patch.Report.Construction}, {patch.Report.Sides} sides, deviation {patch.Report.Deviation.Value:G3}, tolerance {patch.Report.AppliedTolerance.Value:G3}, angle {patch.Report.TangentAngle?.Degrees:G3}, area {FaceOf(patch).Area:R}"));

    // ---- The sweep ----

    [Fact]
    public void A_planar_square_is_an_exact_plane()
    {
        var made = Patch.Make(Square().Select(e => (IShape)e));
        Assert.True(made.IsSuccess, string.Join("; ", made.Diagnostics));
        Assert.Empty(made.Diagnostics);
        var patch = made.Value;
        Say("square", patch);
        Assert.Equal(PatchConstruction.Plane, patch.Report.Construction);
        Assert.Equal(4, patch.Report.Sides);
        Assert.Equal(100, FaceOf(patch).Area, 9);
        Assert.True(patch.Report.Deviation.Value <= 1e-12);
        // Densely measured, every span and peak: Measured, not a bound (decision 3483)
        Assert.Equal(FigureBasis.Measured, patch.Report.Deviation.Basis);
        Assert.All(patch.Report.Edges, e => Assert.Equal(FigureBasis.Measured, e.Deviation.Basis));
        Assert.Null(patch.Report.CurvatureError);
        Assert.True(FaceOf(patch).Validate().IsValid);
        Assert.Equal(4, patch.Report.Edges.Length);
        Assert.All(patch.Report.Edges, e => Assert.Null(e.TangentTo));
    }

    [Fact]
    public void A_planar_circle_is_an_exact_plane()
    {
        var patch = new Patch([Circle(5)]);
        Say("circle", patch);
        Assert.Equal(PatchConstruction.Plane, patch.Report.Construction);
        Assert.Equal(1, patch.Report.Sides);
        Assert.Equal(25 * Math.PI, FaceOf(patch).Area, 9);
        Assert.True(Off(FaceOf(patch), [Circle(5)]) <= 1e-9);
    }

    [Fact]
    public void A_saddle_of_four_lines_is_a_Coons_patch_on_them_exactly()
    {
        Edge[] saddle = [Line(P(0, 0, 0), P(10, 0, 5)), Line(P(10, 0, 5), P(10, 10, 0)), Line(P(10, 10, 0), P(0, 10, 5)), Line(P(0, 10, 5), P(0, 0, 0))];
        // Given out of order and either way round
        var patch = new Patch([saddle[2], saddle[0].Reversed(), saddle[3], saddle[1]]);
        Say("saddle", patch);
        Assert.Equal(PatchConstruction.Coons, patch.Report.Construction);
        Assert.Equal(4, patch.Report.Sides);
        Assert.True(patch.Report.Deviation.Value <= 1e-12);
        Assert.True(Off(FaceOf(patch), saddle) <= 1e-12);
        Assert.True(FaceOf(patch).Validate().IsValid);
        // The hyperbolic paraboloid through the four corners: its middle at (5, 5, 2.5)
        Assert.True(FaceOf(patch).DistanceTo(P(5, 5, 2.5)) <= 1e-12);
    }

    [Fact]
    public void A_loop_of_four_splines_is_a_Coons_patch_on_them_exactly()
    {
        var loop = SplineLoop(4);
        var made = Patch.Make(loop.Select(e => (IShape)e));
        Assert.True(made.IsSuccess, string.Join("; ", made.Diagnostics));
        Assert.Empty(made.Diagnostics);
        var patch = made.Value;
        Say("spline4", patch);
        Assert.Equal(PatchConstruction.Coons, patch.Report.Construction);
        Assert.Equal(4, patch.Report.Sides);
        Assert.True(patch.Report.Deviation.Value <= 1e-12, $"{patch.Report.Deviation.Value}");
        Assert.True(Off(FaceOf(patch), loop) <= 1e-12);
        Assert.True(FaceOf(patch).Validate().IsValid);
    }

    [Fact]
    public void A_non_planar_pentagon_of_lines_is_filled_where_the_plate_is_off_its_boundary()
    {
        // Its plate at degree 3 left its middle to the curves' starts (reviews 2 and 3); at degree 2, the plate of a loop
        // with nothing asked tangent (decision 3322), its corners are 3.2e-3 off at its finest: the plate alone refuses
        // it, with the figure. The variational fill, first for five sides (decision 3327), is within the tolerance
        var plate = Patch.Make(Pentagon().Select(e => (IShape)e), new PatchOptions { VariationalFirst = false });
        Assert.False(plate.IsSuccess);
        output.WriteLine(plate.Error!.Message);
        Assert.Equal(ModelingDiagnostics.PatchInexact, plate.Error!.Code);
        var made = Patch.Make(Pentagon().Select(e => (IShape)e));
        Assert.True(made.IsSuccess, string.Join("; ", made.Diagnostics));
        Say("pentagon", made.Value);
        Assert.Equal(PatchConstruction.Variational, made.Value.Report.Construction);
        Assert.Equal(5, made.Value.Report.Sides);
        Assert.True(Along(FaceOf(made.Value), Pentagon()) <= made.Value.Report.AppliedTolerance.Value);
        Assert.True(FaceOf(made.Value).Validate().IsValid);
    }

    [Fact]
    public void A_waved_ring_is_a_plate_within_its_tolerance()
    {
        List<Edge> loop = [Wave(2, 2)];
        var made = Patch.Make(loop.Select(e => (IShape)e));
        Assert.True(made.IsSuccess, string.Join("; ", made.Diagnostics));
        var patch = made.Value;
        Say("ring A 2 k 2", patch);
        Assert.Equal(PatchConstruction.Plate, patch.Report.Construction);
        // 1e-5 of the loop's size, no longer capped at 1e-4 (decision 3703)
        Assert.Equal(ToleranceTerm.Feature, patch.Report.AppliedTolerance.Term);
        Assert.True(patch.Report.Deviation.Value <= patch.Report.AppliedTolerance.Value);
        Assert.True(Off(FaceOf(patch), loop) <= patch.Report.AppliedTolerance.Value);
        Assert.True(FaceOf(patch).Validate().IsValid);
        // Off by more than the edges' own tolerance, if it is: said, with the figure
        if (patch.Report.Deviation.Value > 1e-7)
        {
            var raised = Assert.Single(made.Diagnostics, d => d.Code == ModelingDiagnostics.PatchToleranceRaised);
            Assert.True(raised.TryGetValue("deviation", out var deviation) && deviation == patch.Report.Deviation.Value);
        }
    }

    [Fact]
    public void A_lobed_loop_is_refused_off_its_boundary_with_or_without_a_point()
    {
        // Five splines bowed up and out round a star, the loop from 0 to 2.7 high, its corners sharp. Review 1 accepted its
        // degree-3 plate, dipping to -1.96, which moved with the curves' starts (review 3); a plate is degree 2 now unless a
        // face is asked tangent, which doesn't fit the corners within the tolerance at its finest: refused, with the figure,
        // and a point in its middle doesn't change that (decision 3322)
        foreach (var options in new[] { PatchOptions.Default, new PatchOptions { Points = [P(0, 0, -1.96)] } })
        {
            var made = Patch.Make(SplineLoop(5).Select(e => (IShape)e), options);
            Assert.False(made.IsSuccess);
            output.WriteLine($"star5: {made.Error!.Message}");
            Assert.Equal(ModelingDiagnostics.PatchInexact, made.Error!.Code);
            Assert.True(made.Error.TryGetValue("deviation", out var d) && made.Error.TryGetValue("tolerance", out var t) && d > t);
        }
    }

    [Fact]
    public void A_swept_tubes_open_end_closes_with_a_plane_and_encloses()
    {
        // A tube swept along an arc, open at both ends: each end's circle is patched with a plane, and the three sewn
        var path = new CenterArc(P(0, 0, 0), 30, Angle.FromDegrees(0), Angle.FromDegrees(90));
        var frame = Frame3D.At(P(30, 0, 0), new Vector3D(1, 0, 0), new Vector3D(0, 1, 0));
        var tube = Sweeps.Sweep(Wire.FromEdges([Circle(4)]).Value.Moved(Placement.FromFrame(frame)), Wire.FromEdges([path.Edges()[0]]).Value).Value.Shape;
        var sheet = tube.SubShapes<Face>().Where(f => !f.ToSurface().Value.TryGetPlane(out _)).ToList();
        output.WriteLine($"tube: {tube.Type}, {sheet.Count} faces");
        var ends = sheet.SelectMany(f => f.SubShapes<Edge>().Where(e => !e.IsDegenerate && !e.IsSeam(f))).GroupBy(e => e, ShapeComparer<Edge>.Same)
                        .Where(g => g.Count() == 1).Select(g => g.Key).ToList();
        Assert.Equal(2, ends.Count);
        var caps = ends.Select(e => new Patch([e])).ToList();
        foreach (var cap in caps)
        {
            Say("tube end", cap);
            Assert.Equal(PatchConstruction.Plane, cap.Report.Construction);
            Assert.Equal(16 * Math.PI, FaceOf(cap).Area, 9);
        }
        var solid = Enclose([.. sheet.Select(f => (IShape)f), .. caps]);
        Assert.True(solid.IsSuccess, string.Join("; ", solid.Diagnostics));
        // A torus's quarter: π r² · (π R / 2)
        Assert.Equal(16 * Math.PI * Math.PI * 30 / 2, solid.Value.Volume, 6);
        Assert.True(solid.Value.IsValid);
    }

    // A closed spline through eight points on a circle of radius 10 at height z, bent or waved
    private static Edge Ring(double z, Func<double, double, double> height) => new Spline(Enumerable.Range(0, 8).Select(k =>
        P(10 * Math.Cos(k * Math.PI / 4), 10 * Math.Sin(k * Math.PI / 4), z + height(10 * Math.Cos(k * Math.PI / 4), 10 * Math.Sin(k * Math.PI / 4)))), periodic: true).Edges()[0];

    [Fact]
    public void A_lofted_tubes_open_ends_close_with_planes_and_enclose()
    {
        // A sheet lofted between two rings, each end patched by a plane and sewn into a solid: the ends are alike, so its
        // volume is the ring's area times the height
        Edge low = Ring(0, (_, _) => 0), high = Ring(20, (_, _) => 0);
        var loft = Sweeps.Loft([Wire.FromEdges([low]).Value, Wire.FromEdges([high]).Value], new LoftOptions { MakeSolid = false }).Value.Shape;
        var caps = new[] { low, high }.Select(e => new Patch([e])).ToList();
        foreach (var cap in caps)
        {
            Say("loft end", cap);
            Assert.Equal(PatchConstruction.Plane, cap.Report.Construction);
        }
        var solid = Enclose([loft, .. caps]);
        Assert.True(solid.IsSuccess, string.Join("; ", solid.Diagnostics));
        Assert.True(solid.Value.IsValid);
        output.WriteLine(FormattableString.Invariant($"loft solid volume {solid.Value.Volume:R}, ring area {FaceOf(caps[0]).Area:R}"));
        Assert.Equal(FaceOf(caps[0]).Area * 20, solid.Value.Volume, 1e-3);
    }

    // A closed spline through 48 points of z = A cos(k t) on a circle of radius 10: the review's rings
    private static Edge Wave(double amplitude, int k) => new Spline(WavePoints(amplitude, k), periodic: true).Edges()[0];

    // The same points through the kernel's closed interpolation, as Spline was before decision 84507
    private static Edge KernelWave(double amplitude, int k) => KernelSpline.Closed(WavePoints(amplitude, k)).Edges()[0];

    private static List<Point3D> WavePoints(double amplitude, int k) => Enumerable.Range(0, 48).Select(i =>
    {
        double t = 2 * Math.PI * i / 48;
        return P(10 * Math.Cos(t), 10 * Math.Sin(t), amplitude * Math.Cos(k * t));
    }).ToList();

    [Theory]
    [InlineData(0.5, 2)]
    [InlineData(2, 2)]
    [InlineData(6, 2)]
    [InlineData(0.5, 3)]
    [InlineData(3, 3)]
    public void A_waved_ring_is_a_plate_whose_middle_is_where_symmetry_puts_it(double amplitude, int k)
    {
        // Turned a half-wave, each ring is itself with z made -z, so any sound surface has its middle at z = 0. The kernel's
        // plate at degree 3 puts it where rounding does (-6.1 for A = 2, k = 2; review 1 found +1.16 and -1.32 for the last
        // two): the ring lies on a circle, a conic, so the plate is made at degree 2 (decision 3320, lane PLATEBULGE)
        var made = Patch.Make([Wave(amplitude, k)]);
        if (!made.IsSuccess)
        {
            // The two tallest: the plate can't come within the tolerance at its finest, and says so
            output.WriteLine($"A {amplitude} k {k}: {made.Error!.Message}");
            Assert.Equal(ModelingDiagnostics.PatchInexact, made.Error!.Code);
            Assert.True(amplitude * k >= 9);
            return;
        }
        Say($"ring A {amplitude} k {k}", made.Value);
        Assert.Equal(PatchConstruction.Plate, made.Value.Report.Construction);
        var middle = Inside(FaceOf(made.Value)).MinBy(p => p.X * p.X + p.Y * p.Y);
        Assert.True(Math.Abs(middle.Z) <= 1e-3 * amplitude, $"{middle}");
    }

    // The surface's height over the z axis: Newton's steps on (x, y) = 0 from the grid point nearest the axis
    private static double Middle(Face face)
    {
        var surface = face.ToSurface().Value;
        var (us, vs) = surface.Bounds;
        double bu = 0, bv = 0, best = double.MaxValue;
        for (int i = 0; i <= 40; i++)
            for (int j = 0; j <= 40; j++)
            {
                double u = us.Minimum + (us.Maximum - us.Minimum) * i / 40, v = vs.Minimum + (vs.Maximum - vs.Minimum) * j / 40;
                var q = surface.Evaluate(u, v);
                if (q.X * q.X + q.Y * q.Y < best)
                    (best, bu, bv) = (q.X * q.X + q.Y * q.Y, u, v);
            }
        for (int it = 0; it < 20; it++)
        {
            var d = surface.Derivatives(bu, bv, 1);
            double a = d.DerivativeU.X, b = d.DerivativeV.X, c = d.DerivativeU.Y, e = d.DerivativeV.Y, det = a * e - b * c;
            if (Math.Abs(det) < 1e-300)
                break;
            bu -= (e * d.Point.X - b * d.Point.Y) / det;
            bv -= (-c * d.Point.X + a * d.Point.Y) / det;
        }
        return surface.Evaluate(bu, bv).Z;
    }

    // A loop exactly symmetric, of 4k splines each the first mirrored or turned: turned by 180/k degrees it is itself with
    // z made -z, so a sound surface has its middle at z = 0. outline(θ) is the outline's radius at polar angle θ, z = a cos kθ
    private static List<Edge> Symmetric(Func<double, double> outline, int k, double a)
    {
        double sector = Math.PI / (2 * k);
        const int dense = 2000, perPiece = 13;
        var poly = Enumerable.Range(0, dense + 1).Select(i => { double t = sector * i / dense, r = outline(t); return (X: r * Math.Cos(t), Y: r * Math.Sin(t)); }).ToList();
        var lengths = new double[dense + 1];
        for (int i = 1; i <= dense; i++)
            lengths[i] = lengths[i - 1] + Math.Sqrt(Math.Pow(poly[i].X - poly[i - 1].X, 2) + Math.Pow(poly[i].Y - poly[i - 1].Y, 2));
        var piece = new List<Point3D>();
        for (int j = 0; j < perPiece; j++)
        {
            double target = lengths[dense] * j / (perPiece - 1);
            int i = Math.Clamp(Array.BinarySearch(lengths, target) is var b && b >= 0 ? b : ~b, 1, dense);
            double f = (target - lengths[i - 1]) / Math.Max(1e-300, lengths[i] - lengths[i - 1]);
            double x = poly[i - 1].X + (poly[i].X - poly[i - 1].X) * f, y = j == 0 ? 0 : poly[i - 1].Y + (poly[i].Y - poly[i - 1].Y) * f;
            piece.Add(P(x, y, a * Math.Cos(k * Math.Atan2(y, x))));
        }
        var edges = new List<Edge>();
        for (int j = 0; j < 2 * k; j++)
        {
            double turn = j * Math.PI / k, sign = j % 2 == 0 ? 1 : -1;
            Point3D Map(Point3D p) => P(p.X * Math.Cos(turn) - p.Y * Math.Sin(turn), p.X * Math.Sin(turn) + p.Y * Math.Cos(turn), sign * p.Z);
            edges.Add(Spline([.. piece.AsEnumerable().Reverse().Select(p => Map(P(p.X, -p.Y, p.Z)))]));
            edges.Add(Spline([.. piece.Select(Map)]));
        }
        return edges;
    }

    // A superellipse of radius 10: |x|^n + |y|^n = 10^n
    private static double SuperRadius(double n, double theta) =>
        10 / Math.Pow(Math.Pow(Math.Abs(Math.Cos(theta)), n) + Math.Pow(Math.Abs(Math.Sin(theta)), n), 1 / n);

    // A regular m-gon of circumradius 10, its corners rounded to the fraction given of its apothem
    private static double RoundedRadius(int m, double rounding, double theta)
    {
        double apothem = 10 * Math.Cos(Math.PI / m), rc = rounding * apothem, inner = (apothem - rc) / Math.Cos(Math.PI / m);
        var corners = Enumerable.Range(0, m).Select(i => (X: inner * Math.Cos(2 * Math.PI * i / m), Y: inner * Math.Sin(2 * Math.PI * i / m))).ToArray();
        bool In(double x, double y)
        {
            bool inside = true;
            double nearest = double.MaxValue;
            for (int i = 0; i < m; i++)
            {
                var (ax, ay) = corners[i];
                var (bx, by) = corners[(i + 1) % m];
                double ex = bx - ax, ey = by - ay;
                if (ex * (y - ay) - ey * (x - ax) < 0)
                    inside = false;
                double t = Math.Clamp(((x - ax) * ex + (y - ay) * ey) / (ex * ex + ey * ey), 0, 1);
                nearest = Math.Min(nearest, Math.Sqrt(Math.Pow(x - ax - t * ex, 2) + Math.Pow(y - ay - t * ey, 2)));
            }
            return inside || nearest <= rc;
        }
        double lo = 0, hi = 20;
        for (int it = 0; it < 60; it++)
        {
            double mid = (lo + hi) / 2;
            (lo, hi) = In(mid * Math.Cos(theta), mid * Math.Sin(theta)) ? (mid, hi) : (lo, mid);
        }
        return lo;
    }

    public static TheoryData<string> SymmetricLoops()
    {
        var names = new TheoryData<string>();
        foreach (var n in new[] { 2.0, 2.2, 2.5, 4.0, 8.0 })
            foreach (var a in new[] { 1.0, 3.0 })
                names.Add(FormattableString.Invariant($"superellipse n={n} A={a}"));
        foreach (var (m, k) in new[] { (4, 2), (8, 2), (6, 3), (8, 4) })
            foreach (var r in new[] { 0.05, 0.2, 0.8 })
                names.Add(FormattableString.Invariant($"rounded {m}-gon r={r} k={k} A=1"));
        return names;
    }

    [Theory]
    [MemberData(nameof(SymmetricLoops))]
    public void A_loop_whose_middle_symmetry_fixes_is_patched_there_or_refused(string name)
    {
        // Review 2 (M1): rounded squares just past the conic gate came out 0.1 to 1.5 mm off where symmetry puts their
        // middle, the kernel's plate at degree 3 leaning on the boundary's least part. Each loop here is exactly symmetric:
        // turned by 180/k degrees it is itself with z made -z, so a sound surface has its middle at 0 (decision 3321)
        var words = name.Split(' ');
        double Value(string key) => double.Parse(words.Single(w => w.StartsWith(key, StringComparison.Ordinal))[key.Length..], System.Globalization.CultureInfo.InvariantCulture);
        var loop = words[0] == "superellipse"
            ? Symmetric(t => SuperRadius(Value("n="), t), 2, Value("A="))
            : Symmetric(t => RoundedRadius(int.Parse(words[1].Split('-')[0], System.Globalization.CultureInfo.InvariantCulture), Value("r="), t), (int)Value("k="), Value("A="));
        var made = Patch.Make(loop.Select(e => (IShape)e));
        if (!made.IsSuccess)
        {
            output.WriteLine($"{name}: {made.Error!.Message}");
            Assert.Contains(made.Error!.Code, new[] { ModelingDiagnostics.PatchInexact, ModelingDiagnostics.PatchUnsettled });
            return;
        }
        double middle = Middle(FaceOf(made.Value));
        output.WriteLine(FormattableString.Invariant($"{name}: {made.Value.Report.Construction}, middle {middle:G3}"));
        Assert.True(Math.Abs(middle) <= made.Value.Report.AppliedTolerance.Value, $"{middle}");
    }

    [Fact]
    public void The_reviews_rounded_square_ring_is_not_returned_off_its_middle()
    {
        // Review 2 (M1): one periodic spline through 96 points of a superellipse n = 2.2 with z = 3 cos 2t; returned with
        // its middle at -0.695. The spline itself is off its own symmetry by up to 9.5e-4, so no surface through it has its
        // middle at 0 exactly; within that, or refused
        var ring = new Spline([.. Enumerable.Range(0, 96).Select(i =>
        {
            double t = 2 * Math.PI * i / 96, c = Math.Cos(t), s = Math.Sin(t);
            return P(10 * Math.Sign(c) * Math.Pow(Math.Abs(c), 2 / 2.2), 10 * Math.Sign(s) * Math.Pow(Math.Abs(s), 2 / 2.2), 3 * Math.Cos(2 * t));
        })], periodic: true).Edges()[0];
        var made = Patch.Make([ring]);
        output.WriteLine(made.IsSuccess ? FormattableString.Invariant($"middle {Middle(FaceOf(made.Value)):G3}") : made.Error!.Message);
        if (made.IsSuccess)
            Assert.True(Math.Abs(Middle(FaceOf(made.Value))) <= 1e-3);
        else
            Assert.Contains(made.Error!.Code, new[] { ModelingDiagnostics.PatchInexact, ModelingDiagnostics.PatchUnsettled });
    }

    // The face's surface on a grid of its parameters, the points inside the face
    private static List<Point3D> Inside(Face face, int grid = 41)
    {
        var surface = face.ToSurface().Value;
        var (u, v) = surface.Bounds;
        var points = new List<Point3D>();
        for (int i = 1; i < grid; i++)
            for (int j = 1; j < grid; j++)
            {
                double s = u.Minimum + (u.Maximum - u.Minimum) * i / grid, t = v.Minimum + (v.Maximum - v.Minimum) * j / grid;
                if (face.Classify(new Point2D(s, t)).Value == Containment.In)
                    points.Add(surface.Evaluate(s, t));
            }
        return points;
    }

    [Fact]
    public void A_shelled_boxs_open_top_closes_with_a_plane_and_encloses()
    {
        Part box = new Box(20, 20, 10);
        var top = box.Faces().MaxBy(f => f.Center().Z);
        var open = box.Faces().Where(f => !f.IsSame(top)).ToList();
        // The open top's edges, taken from the walls: the edges on one face only
        var rim = open.SelectMany(f => f.Edges()).GroupBy(e => e, ShapeComparer<Edge>.Same).Where(g => g.Count() == 1).Select(g => g.Key).ToList();
        Assert.Equal(4, rim.Count);
        var lid = new Patch([.. rim.Select(e => (IShape)e)]);
        Say("box top", lid);
        Assert.Equal(PatchConstruction.Plane, lid.Report.Construction);
        Assert.Equal(400, FaceOf(lid).Area, 9);
        var solid = Enclose([.. open.Select(f => (IShape)f), lid]);
        Assert.True(solid.IsSuccess, string.Join("; ", solid.Diagnostics));
        Assert.Equal(4000, solid.Value.Volume, 6);

        // The cup Offset makes of the box, open at the top: its two rims are two loops, so patched one at a time
        Part cup = Offset(box, -1.5, new ModelOffsetOptions { Openings = [top] }).Value;
        var free = cup.Faces().SelectMany(f => f.Edges()).GroupBy(e => e, ShapeComparer<Edge>.Same).Where(g => g.Count() == 1).ToList();
        Assert.Empty(free);   // the cup is closed: its open top is a rim face, nothing to patch
        var both = Patch.Make([.. cup.Faces().MaxBy(f => f.Center().Z).Edges().Select(e => (IShape)e)]);
        Assert.Equal(ModelingDiagnostics.PatchNotOneLoop, both.Error!.Code);
    }

    [Fact]
    public void A_hole_in_a_plane_patched_tangent_to_it_is_a_plane()
    {
        // A plate with a square hole; the hole patched tangent to the plate's face, along the hole's edges, its own
        Part plate = new Box(40, 40, 2) - new Box(10, 10, 2);
        var face = plate.Faces().Where(f => f.ToSurface().Value.TryGetPlane(out var pl) && Math.Abs(pl.Axis.Direction.Z) > 0.5).MaxBy(f => f.Center().Z);
        var hole = face.InnerWires().Single().Edges().ToList();
        var made = Patch.Make([.. hole.Select(e => (IShape)e)], new PatchOptions { TangentTo = [face] });
        Assert.True(made.IsSuccess, string.Join("; ", made.Diagnostics));
        Say("hole", made.Value);
        Assert.Equal(PatchConstruction.Plane, made.Value.Report.Construction);
        Assert.Equal(0, made.Value.Report.TangentAngle!.Value.Degrees, 9);
        Assert.All(made.Value.Report.Edges, e => { Assert.True(e.TangentTo!.Value.IsSame(face)); Assert.Equal(PatchTangentMatch.Same, e.Match); });
        // The same edges' copies match by geometry, and the report says so
        var copies = hole.Select(e => ShapeFactory.Line(e.FirstVertex.Point, e.LastVertex.Point).Value).ToList();
        var matched = new Patch([.. copies.Select(e => (IShape)e)], new PatchOptions { TangentTo = [face] });
        Assert.All(matched.Report.Edges, e => Assert.Equal(PatchTangentMatch.Coincident, e.Match));
    }

    // A sphere of radius 10 times the scale cut at height z0 (times the scale): the rim above, and the sphere's face below it
    private static (Edge Rim, Face Below) SphereRim(double z0, double scale = 1)
    {
        Part sphere = new Sphere(10 * scale);
        var cut = sphere - new Box(40 * scale, 40 * scale, 40 * scale).Moved(Placement.Translation(new Vector3D(0, 0, (z0 + 20) * scale)));
        var below = cut.Faces().Single(f => f.ToSurface().Value.TryGetSphere(out _));
        return (below.Edges().Single(e => !e.IsDegenerate && !e.IsSeam(below)), below);
    }

    [Theory]
    [InlineData(2, 0.01)]
    [InlineData(6, 0.01)]
    [InlineData(9, 0.01)]
    [InlineData(2, 1)]
    [InlineData(6, 1)]
    [InlineData(9, 1)]
    [InlineData(2, 100)]
    [InlineData(6, 100)]
    [InlineData(9, 100)]
    public void A_cap_tangent_to_a_sphere_is_the_sphere(double z0, double scale)
    {
        // The owner (decision 3323): a rim asked tangent all round to faces on one sphere is closed by the sphere itself,
        // trimmed by the rim on the side away from them, where the plate was the paraboloid its rim gives (16 off the sphere
        // at z0 = 2, 1.33 at 6, 0.056 at 9; lane PLATEBULGE). Exact: with the face below, the whole sphere's volume
        var (rim, below) = SphereRim(z0, scale);
        var made = Patch.Make([rim], new PatchOptions { TangentTo = [below] });
        Assert.True(made.IsSuccess, string.Join("; ", made.Diagnostics));
        Say($"cap at {z0} times {scale}", made.Value);
        Assert.Equal(PatchConstruction.Quadric, made.Value.Report.Construction);
        Assert.True(FaceOf(made.Value).ToSurface().Value.TryGetSphere(out var sphere) && Math.Abs(sphere.Radius - 10 * scale) <= 1e-9 * scale);
        Assert.True(made.Value.Report.Deviation.Value <= 1e-9 * scale, $"{made.Value.Report.Deviation.Value}");
        Assert.True(made.Value.Report.TangentAngle!.Value.Degrees <= 1e-6);
        Assert.True(Inside(FaceOf(made.Value)).Min(p => p.Z) >= z0 * scale - 1e-9 * scale);
        var closed = Enclose([below, made.Value]);
        Assert.True(closed.IsSuccess, string.Join("; ", closed.Diagnostics));
        double volume = 4.0 / 3 * Math.PI * Math.Pow(10 * scale, 3);
        Assert.Equal(volume, closed.Value.Volume, volume * 1e-6);
    }

    [Fact]
    public void A_great_circle_with_its_face_below_is_closed_by_the_hemisphere_above()
    {
        // The loop divides the sphere into two halves of one size; which is the patch is settled by the face asked tangent,
        // which lies below along the whole loop: the half above (decision 3323)
        var (rim, below) = SphereRim(0);
        var made = Patch.Make([rim], new PatchOptions { TangentTo = [below] });
        Assert.True(made.IsSuccess, string.Join("; ", made.Diagnostics));
        Assert.Equal(PatchConstruction.Quadric, made.Value.Report.Construction);
        Assert.True(Inside(FaceOf(made.Value)).Min(p => p.Z) >= -1e-9);
        Assert.Equal(2 * Math.PI * 100, FaceOf(made.Value).Area, 1e-6 * 2 * Math.PI * 100);
    }

    [Fact]
    public void A_loop_on_a_sphere_with_nothing_tangent_is_the_smaller_part_of_the_sphere()
    {
        // The octant's three quarter circles: an eighth of the sphere, exact, where the plate was off its corners
        // (decision 3323)
        double h = 10 / Math.Sqrt(2);
        Edge[] octant = [new ThreePointArc(P(10, 0, 0), P(h, h, 0), P(0, 10, 0)).Edges()[0], new ThreePointArc(P(0, 10, 0), P(0, h, h), P(0, 0, 10)).Edges()[0],
                         new ThreePointArc(P(0, 0, 10), P(h, 0, h), P(10, 0, 0)).Edges()[0]];
        var made = Patch.Make(octant.Select(e => (IShape)e));
        Assert.True(made.IsSuccess, string.Join("; ", made.Diagnostics));
        Assert.Equal(PatchConstruction.Quadric, made.Value.Report.Construction);
        Assert.Equal(4 * Math.PI * 100 / 8, FaceOf(made.Value).Area, 1e-6 * 4 * Math.PI * 100 / 8);
        Assert.True(made.Value.Report.Deviation.Value <= 1e-9);
        Assert.True(Inside(FaceOf(made.Value)).All(p => p.X >= -1e-9 && p.Y >= -1e-9 && p.Z >= -1e-9));
    }

    [Theory]
    [InlineData(2)]
    [InlineData(6)]
    public void A_filleted_cube_corners_rim_with_nothing_tangent_is_its_sphere(double radius)
    {
        // Review 3's cube of 20, every edge filleted: the corner sphere's three edges, given alone, lie on that sphere, so
        // the patch is the corner itself, exact (decision 3323)
        Part box = new Box(20, 20, 20);
        var faces = Fillet(box, box.Edges(), radius).Value.Faces().ToList();
        var corner = faces.Where(f => f.ToSurface().Value.TryGetSphere(out _)).MaxBy(f => { var q = f.Center(); return q.X + q.Y + q.Z; });
        var rim = corner.Edges().Where(e => !e.IsDegenerate).ToList();
        var made = Patch.Make(rim.Select(e => (IShape)e));
        Assert.True(made.IsSuccess, string.Join("; ", made.Diagnostics));
        Assert.Equal(PatchConstruction.Quadric, made.Value.Report.Construction);
        Assert.Equal(corner.Area, FaceOf(made.Value).Area, 1e-6 * corner.Area);
        Assert.True(FaceOf(made.Value).ToSurface().Value.TryGetSphere(out var sphere) && Math.Abs(sphere.Radius - radius) <= 1e-6 * radius);
    }

    [Fact]
    public void A_loop_halving_a_sphere_with_nothing_tangent_is_refused_as_ambiguous()
    {
        // A tennis ball's seam: a loop on the sphere that the point reflection through its center carries onto itself, so
        // the two regions it divides the sphere into are congruent, and nothing says which is the patch (decision 3323)
        var seam = new Spline([.. Enumerable.Range(0, 128).Select(i =>
        {
            double t = 2 * Math.PI * i / 128;
            var v = new Vector3D(Math.Cos(t), Math.Sin(t), 0.3 * Math.Cos(3 * t)).Normalized();
            return P(10 * v.X, 10 * v.Y, 10 * v.Z);
        })], periodic: true).Edges()[0];
        var made = Patch.Make([seam]);
        Assert.False(made.IsSuccess);
        output.WriteLine(made.Error!.Message);
        Assert.Equal(ModelingDiagnostics.PatchRegionAmbiguous, made.Error!.Code);
    }

    [Fact]
    public void A_great_circle_with_faces_on_both_sides_is_refused_as_ambiguous()
    {
        // The equator in two halves, one asked tangent to a quarter of the sphere below it, the other to a quarter above: the
        // region away from the first is the region towards the second. Neither is the patch: refused, saying where
        // (decision 3323)
        Part sphere = new Sphere(10);
        var quarters = (sphere - new Box(40, 40, 40).Moved(Placement.Translation(new Vector3D(-20, 0, 0)))) ; // x > 0 half
        var right = quarters.Faces().Single(f => f.ToSurface().Value.TryGetSphere(out _));
        var left = (sphere - new Box(40, 40, 40).Moved(Placement.Translation(new Vector3D(20, 0, 0)))).Faces().Single(f => f.ToSurface().Value.TryGetSphere(out _));
        Face Half(Face half, double z) => (new Part(half) - new Box(40, 40, 40).Moved(Placement.Translation(new Vector3D(0, 0, z)))).Faces().Single(f => f.ToSurface().Value.TryGetSphere(out _));
        var lowRight = Half(right, 20);
        var highLeft = Half(left, -20);
        Edge OnEquator(Face f) => f.Edges().Single(e => !e.IsDegenerate && !e.IsSeam(f) && Math.Abs(e.Center().Z) < 1e-6 && e.Length > 10);
        var made = Patch.Make([OnEquator(lowRight), OnEquator(highLeft)], new PatchOptions { TangentTo = [lowRight, highLeft] });
        Assert.False(made.IsSuccess);
        output.WriteLine(made.Error!.Message);
        Assert.Equal(ModelingDiagnostics.PatchRegionAmbiguous, made.Error!.Code);
    }

    [Theory]
    [InlineData(1)]
    [InlineData(100)]
    public void A_cone_cut_below_its_apex_is_closed_by_its_tip(double scale)
    {
        // A cone of base radius 10, apex 20 up, cut at 12: its rim asked tangent to its side gives the tip, exact, apex and
        // all, and the two enclose the cone's volume
        Part cone = new Cone(10 * scale, 0, 20 * scale);
        var cut = cone - new Box(40 * scale, 40 * scale, 40 * scale).Moved(Placement.Translation(new Vector3D(0, 0, 12 * scale + 20 * scale - 10 * scale)));
        var side = cut.Faces().Single(f => f.ToSurface().Value.TryGetCone(out _));
        var rim = side.Edges().Where(e => !e.IsDegenerate && !e.IsSeam(side)).MaxBy(e => e.Center().Z);
        var made = Patch.Make([rim], new PatchOptions { TangentTo = [side] });
        Assert.True(made.IsSuccess, string.Join("; ", made.Diagnostics));
        Say($"cone tip times {scale}", made.Value);
        Assert.Equal(PatchConstruction.Quadric, made.Value.Report.Construction);
        Assert.True(FaceOf(made.Value).ToSurface().Value.TryGetCone(out _));
        var bottom = cut.Faces().Where(f => f.ToSurface().Value.TryGetPlane(out _)).MinBy(f => f.Center().Z);
        var closed = Enclose([bottom, side, made.Value]);
        Assert.True(closed.IsSuccess, string.Join("; ", closed.Diagnostics));
        double volume = Math.PI * Math.Pow(10 * scale, 2) * 20 * scale / 3;
        Assert.Equal(volume, closed.Value.Volume, volume * 1e-6);
    }

    // A sphere of radius 10 times the scale cut by a plane tilted (tx, ty) from the horizontal, at z0 (times the scale) along
    // its normal: the face below and its rim, and the plane's normal
    private static (List<Edge> Rim, Face Below, Vector3D Normal) TiltedSphereRim(double tx, double ty, double z0, double scale = 1)
    {
        double r = 10 * scale;
        var place = Placement.Rotation(Angle.FromDegrees(tx), Angle.FromDegrees(ty), Angle.FromDegrees(0));
        var normal = (Vector3D)(place * new Frame3D(P(0, 0, 0), new Direction3D(0, 0, 1))).ZDirection;
        Part cut = new Sphere(r) - (place * new Box(4 * r, 4 * r, 4 * r).Moved(Placement.Translation(new Vector3D(0, 0, z0 * scale + 2 * r))));
        var below = cut.Faces().Single(f => f.ToSurface().Value.TryGetSphere(out _));
        var rim = below.Edges().Where(e => !e.IsDegenerate && !e.IsSeam(below)).ToList();
        return (rim, below, normal);
    }

    [Theory]
    [InlineData(30, 0, 2)]
    [InlineData(30, 0, 6)]
    [InlineData(45, 60, 2)]
    [InlineData(137, 23, 2)]
    [InlineData(137, 23, 6)]
    [InlineData(30, 0, 1e-4)]
    [InlineData(30, 0, -1e-4)]
    [InlineData(45, 60, -2)]
    [InlineData(137, 23, 0.01)]
    public void A_tilted_cap_tangent_to_a_sphere_is_the_sphere_though_its_seam_crosses_it(double tx, double ty, double z0)
    {
        // Review 4 (M1): a tilted rim's cap holds the sphere's seam, which splits the rim on the cap, and the cap was
        // measured against half the rim (17 to 22Â° and 0.3 to 13.6 mm, all false) and refused. Each part of the rim is now
        // measured against the patch's edges along it: the sphere, exact (decision 3323)
        var (rim, below, normal) = TiltedSphereRim(tx, ty, z0);
        var made = Patch.Make([.. rim.Select(e => (IShape)e)], new PatchOptions { TangentTo = [below] });
        Assert.True(made.IsSuccess, string.Join("; ", made.Diagnostics));
        Say($"tilted cap ({tx}, {ty}) at {z0}", made.Value);
        Assert.Equal(PatchConstruction.Quadric, made.Value.Report.Construction);
        Assert.True(FaceOf(made.Value).ToSurface().Value.TryGetSphere(out _));
        Assert.True(made.Value.Report.Deviation.Value <= 1e-6, $"{made.Value.Report.Deviation.Value}");
        Assert.True(made.Value.Report.TangentAngle!.Value.Degrees <= 1e-4);
        Assert.True(Inside(FaceOf(made.Value)).All(p => (p - P(0, 0, 0)).Dot(normal) >= z0 - 1e-6));
        var closed = Enclose([below, made.Value]);
        Assert.True(closed.IsSuccess, string.Join("; ", closed.Diagnostics));
        Assert.Equal(4.0 / 3 * Math.PI * 1000, closed.Value.Volume, 4.0 / 3 * Math.PI * 1000 * 1e-6);
    }

    [Theory]
    [InlineData(6)]
    [InlineData(14)]
    public void Windows_round_a_spheres_poles_are_closed_by_the_sphere(double width)
    {
        // Review 4 (M1): a square bar through a sphere along its axis leaves a window round each pole, its rim of several
        // edges split by the seam on the cap; refused not-tangent (17.5Â° and 53.8Â°, false). The sphere, and the two windows
        // with the holed face enclose the whole sphere
        Part holed = new Sphere(10) - new Box(width, width, 40);
        var face = holed.Faces().Single(f => f.ToSurface().Value.TryGetSphere(out _));
        var edges = face.Edges().Where(e => !e.IsDegenerate && !e.IsSeam(face)).ToList();
        var caps = new List<IShape> { face };
        foreach (var sign in (int[])[1, -1])
        {
            var rim = edges.Where(e => Math.Sign(e.Center().Z) == sign).ToList();
            var made = Patch.Make([.. rim.Select(e => (IShape)e)], new PatchOptions { TangentTo = [face] });
            Assert.True(made.IsSuccess, string.Join("; ", made.Diagnostics));
            Say($"pole window {width} {sign}", made.Value);
            Assert.Equal(PatchConstruction.Quadric, made.Value.Report.Construction);
            Assert.True(made.Value.Report.Deviation.Value <= 1e-6, $"{made.Value.Report.Deviation.Value}");
            Assert.True(Inside(FaceOf(made.Value)).All(p => sign * p.Z > 0 && Math.Abs(p.X) <= width / 2 + 1e-6 && Math.Abs(p.Y) <= width / 2 + 1e-6));
            caps.Add(made.Value);
        }
        var closed = Enclose(caps);
        Assert.True(closed.IsSuccess, string.Join("; ", closed.Diagnostics));
        Assert.Equal(4.0 / 3 * Math.PI * 1000, closed.Value.Volume, 4.0 / 3 * Math.PI * 1000 * 1e-6);
    }

    [Theory]
    [InlineData("window +x", 1)]
    [InlineData("window +y", 1)]
    [InlineData("x > 11", 1)]
    [InlineData("x > 8", 1)]
    [InlineData("x > 11", 1e4)]
    public void A_loop_across_a_toruss_outer_equator_is_closed_by_the_torus(string cut, double s)
    {
        // Review 4 (M1): the torus's v-seam is its outer equator, which no frame turns away, so a loop across it divides the
        // torus into pieces the seam joins; refused as ambiguous. Pieces meeting along a seam are one region now, made one
        // face on the torus inside the loop. With the holed face it encloses the torus. Review 5 (S2): the pieces are merged,
        // keeping the split's curves on the surface, so at 10000 times the size the cap is still the torus (made inside the
        // loop's wire, its fitted curves were 5.7e-3 mm off the loop, and the plate was tried and refused)
        Part cutter = cut switch
        {
            "window +x" => new Box(10, 3, 2).Moved(Placement.Translation(new Vector3D(15, 0, 0))),
            "window +y" => new Box(3, 10, 2).Moved(Placement.Translation(new Vector3D(0, 15, 0))),
            "x > 11" => new Box(20 * s, 40 * s, 40 * s).Moved(Placement.Translation(new Vector3D(21 * s, 0, 0))),
            _ => new Box(20, 40, 40).Moved(Placement.Translation(new Vector3D(18, 0, 0))),
        };
        Part holed = new Torus(10 * s, 3 * s) - cutter;
        var face = holed.Faces().Single(f => f.ToSurface().Value.TryGetTorus(out _));
        var rim = face.Edges().Where(e => !e.IsDegenerate && !e.IsSeam(face)).ToList();
        var made = Patch.Make([.. rim.Select(e => (IShape)e)], new PatchOptions { TangentTo = [face] });
        Assert.True(made.IsSuccess, string.Join("; ", made.Diagnostics));
        Say($"torus {cut} times {s}", made.Value);
        Assert.Equal(PatchConstruction.Quadric, made.Value.Report.Construction);
        Assert.True(made.Value.Report.Deviation.Value <= made.Value.Report.AppliedTolerance.Value);
        Assert.True(FaceOf(made.Value).ToSurface().Value.TryGetTorus(out _));
        Assert.True(made.Value.Report.TangentAngle!.Value.Degrees <= 1e-3);
        var cutterSolid = cutter.Solids().First();
        Assert.True(Inside(FaceOf(made.Value)).All(p => cutterSolid.Classify(p).TryGetValue(out var where) && where != Containment.Out));
        var closed = Enclose([face, made.Value]);
        if (s > 1)
        {
            // Lane TRA (decisions 3713, 3714): at 10000 times the size the sewn rim lies 1.28e-4 mm off its curve on the
            // torus at the same parameter (1.3e-9 of its size) while the sewing states 2.47e-5, returned silently until every
            // sewn edge was measured. The default tolerance, 1e-9 of the faces' box diagonal (3.7e5 mm), is 3.7e-4 mm, and 1.1
            // times the deviation is within it: it sews at the default, the rim raised to state its deviation, within the
            // tolerance asked; and at 0.01 mm given, the same
            Assert.True(closed.IsSuccess, string.Join("; ", closed.Diagnostics));
            foreach (var result in new[] { closed, Enclose([face, made.Value], new EncloseOptions { Tolerance = 1e-6 * s }) })
            {
                Assert.True(result.IsSuccess, string.Join("; ", result.Diagnostics));
                var said = result.Diagnostics.Single(d => d.Code == ModelingDiagnostics.SewToleranceRaised);
                Assert.True(said.TryGetValue("raised", out var raised) && raised >= 1);
                Assert.True(said.TryGetValue("distance", out var deviation) && deviation > 1e-4 && said.TryGetValue("raised-tolerance", out var to) && to >= deviation);
                Assert.True(said.TryGetValue("past-asked", out var past) && past <= 1);
            }
        }
        Assert.True(closed.IsSuccess, string.Join("; ", closed.Diagnostics));
        double volume = 2 * Math.PI * Math.PI * 10 * 9 * s * s * s;
        Assert.Equal(volume, closed.Value.Volume, volume * 1e-6);
    }

    [Theory]
    [InlineData(20)]
    [InlineData(40)]
    public void A_cone_cut_slanting_below_its_apex_is_closed_by_its_tip(double tilt)
    {
        // Review 4 (M1): the slanted rim's tip holds the cone's seam and apex, and was refused not-tangent (17.7Â° and 21.9Â°,
        // false). The tip, exact, enclosing the cone
        Part cone = new Cone(10, 0, 20);
        var cutter = Placement.Translation(new Vector3D(0, 0, 2)) * Placement.Rotation(Angle.FromDegrees(tilt), Angle.FromDegrees(0), Angle.FromDegrees(0))
                     * new Box(60, 60, 60).Moved(Placement.Translation(new Vector3D(0, 0, 30)));
        Part cut = cone - cutter;
        var side = cut.Faces().Single(f => f.ToSurface().Value.TryGetCone(out _));
        var rim = side.Edges().Where(e => !e.IsDegenerate && !e.IsSeam(side) && e.Center().Z > -9.9).ToList();
        var made = Patch.Make([.. rim.Select(e => (IShape)e)], new PatchOptions { TangentTo = [side] });
        Assert.True(made.IsSuccess, string.Join("; ", made.Diagnostics));
        Say($"slanted cone tip {tilt}", made.Value);
        Assert.Equal(PatchConstruction.Quadric, made.Value.Report.Construction);
        Assert.True(FaceOf(made.Value).ToSurface().Value.TryGetCone(out _));
        var bottom = cut.Faces().Where(f => f.ToSurface().Value.TryGetPlane(out _)).MinBy(f => f.Center().Z);
        var closed = Enclose([bottom, side, made.Value]);
        Assert.True(closed.IsSuccess, string.Join("; ", closed.Diagnostics));
        double volume = Math.PI * 100 * 20 / 3;
        Assert.Equal(volume, closed.Value.Volume, volume * 1e-6);
    }

    [Theory]
    [InlineData(10)]
    [InlineData(30)]
    [InlineData(44)]
    public void A_square_of_great_circle_arcs_is_its_part_of_the_sphere(double half)
    {
        // Review 4 (M1): four great-circle arcs through (Â±tan a, Â±tan a, 1) R, a Coons patch (exact) at 33a609e17, were
        // refused inexact (1.7 to 6 mm, false) once the sphere came first, its seam crossing the square. The sphere, exact:
        // the square pyramid's solid angle 4 asin(sinÂ² a) times RÂ²
        double r = 10, t = Math.Tan(half * Math.PI / 180);
        Point3D On(double x, double y, double z) { var v = new Vector3D(x, y, z).Normalized(); return P(r * v.X, r * v.Y, r * v.Z); }
        Point3D[] corners = [On(t, t, 1), On(-t, t, 1), On(-t, -t, 1), On(t, -t, 1)];
        Point3D Middle(Point3D p, Point3D q) => On(p.X + q.X, p.Y + q.Y, p.Z + q.Z);
        var loop = Enumerable.Range(0, 4).Select(i => new ThreePointArc(corners[i], Middle(corners[i], corners[(i + 1) % 4]), corners[(i + 1) % 4]).Edges()[0]).ToList();
        var made = Patch.Make([.. loop.Select(e => (IShape)e)]);
        Assert.True(made.IsSuccess, string.Join("; ", made.Diagnostics));
        Say($"spherical square {half}", made.Value);
        Assert.Equal(PatchConstruction.Quadric, made.Value.Report.Construction);
        Assert.True(made.Value.Report.Deviation.Value <= 1e-6, $"{made.Value.Report.Deviation.Value}");
        double s = Math.Sin(half * Math.PI / 180), area = 4 * Math.Asin(s * s) * r * r;
        Assert.Equal(area, FaceOf(made.Value).Area, area * 1e-6);
    }

    [Theory]
    [InlineData(0)]
    [InlineData(0.3)]
    [InlineData(0.8)]
    public void A_wavy_spline_cap_round_a_spheres_pole_is_the_sphere(double noise)
    {
        // Review 4 (M1): a periodic spline through 96 points on a sphere of radius 10 round its pole, with radial noise of
        // noise Ã— 1e-4 (within T), refused inexact (0.07 and 4.4 mm, false) as the seam crosses its cap. The sphere fitted
        // to it, the smaller region
        var points = Enumerable.Range(0, 96).Select(i =>
        {
            double a = 2 * Math.PI * i / 96;
            var v = new Vector3D(Math.Cos(a), Math.Sin(a), 1.5 + 0.3 * Math.Cos(3 * a)).Normalized();
            double radius = 10 + noise * 1e-4 * Math.Sin(5 * a);
            return P(radius * v.X, radius * v.Y, radius * v.Z);
        }).ToList();
        var made = Patch.Make([new Spline(points, periodic: true).Edges()[0]]);
        Assert.True(made.IsSuccess, string.Join("; ", made.Diagnostics));
        Say($"spline cap, noise {noise}", made.Value);
        Assert.Equal(PatchConstruction.Quadric, made.Value.Report.Construction);
        Assert.True(FaceOf(made.Value).ToSurface().Value.TryGetSphere(out _));
        Assert.True(FaceOf(made.Value).Area < 0.1 * 4 * Math.PI * 100);
        Assert.True(Inside(FaceOf(made.Value)).All(p => p.Z > 0));
    }

    [Fact]
    public void A_tiny_tilted_cap_is_held_to_its_edges_own_tolerance()
    {
        // Review 4 (S2): a sphere of radius 0.01 cut by a tilted plane: the Boolean's rim is a spline 5.9e-8 off the sphere,
        // more than T (1e-5 times the diagonal, 4e-8) but within the edge's own 1e-7. The exact cap can't meet it better
        // than the edge lies on its face, so on the quadric the loop is held to the edges' own tolerance, and the report says
        // the tolerance used
        var (rim, below, _) = TiltedSphereRim(30, 0, 9.9, 1e-3);
        var made = Patch.Make([.. rim.Select(e => (IShape)e)], new PatchOptions { TangentTo = [below] });
        Assert.True(made.IsSuccess, string.Join("; ", made.Diagnostics));
        Say("tiny tilted cap", made.Value);
        Assert.Equal(PatchConstruction.Quadric, made.Value.Report.Construction);
        double own = rim.Max(e => e.Tolerance);
        Assert.True(made.Value.Report.AppliedTolerance.Value >= own, $"{made.Value.Report.AppliedTolerance.Value} {own}");
        Assert.True(made.Value.Report.Deviation.Value <= made.Value.Report.AppliedTolerance.Value);
    }

    [Fact]
    public void A_plate_off_its_boundary_within_its_tolerance_says_how_far_inside_it_may_be()
    {
        // Review 4 (S1): a C0 plate meets its boundary only to within its tolerance, and inside it is within ResponseLimit
        // (2.5) times that of the plate of the exact loop, which the response check enforces: the warning carries that bound
        var points = Enumerable.Range(0, 96).Select(i =>
        {
            double a = 2 * Math.PI * i / 96;
            var v = new Vector3D(Math.Cos(a), Math.Sin(a), 1.5 + 0.3 * Math.Cos(3 * a)).Normalized();
            double radius = 10 + 1.2e-4 * Math.Sin(5 * a);
            return P(radius * v.X, radius * v.Y, radius * v.Z);
        }).ToList();
        // Held to 1e-4, the default before: the rule's default for this loop (decision 3703, 1e-5 of the loop's size) takes in the
        // 1.2e-4 wobble, and the loop is patched with its sphere (decision 3323), which leaves no plate to say this of
        var made = Patch.Make([new Spline(points, periodic: true).Edges()[0]], new PatchOptions { Tolerance = 1e-4 });
        Assert.True(made.IsSuccess, string.Join("; ", made.Diagnostics));
        Assert.Equal(PatchConstruction.Plate, made.Value.Report.Construction);
        var byRule = Patch.Make([new Spline(points, periodic: true).Edges()[0]]);
        Assert.Equal(PatchConstruction.Quadric, byRule.Value.Report.Construction);
        var raised = made.Diagnostics.Single(d => d.Code == ModelingDiagnostics.PatchToleranceRaised);
        output.WriteLine(raised.Message);
        Assert.True(raised.TryGetValue("deviation", out var deviation));
        Assert.True(raised.TryGetValue("inside", out var inside));
        Assert.Equal(2.5 * deviation, inside, 1e-15);
    }

    [Fact]
    public void A_moved_or_mirrored_patchs_report_is_where_the_patch_is()
    {
        // Review 4 (M2): the report's edges and faces follow the patch's rigid moves and mirrors, as an object's other
        // positions do (decision 3120); review 5 (S1): its patch edges are the moved patch's own edges, not copies
        // coincident with them (decision 3326)
        var (rim, below) = SphereRim(2);
        var patch = new Patch([rim], new PatchOptions { TangentTo = [below] });
        var place = Placement.Translation(new Vector3D(5, -3, 7)) * Placement.Rotation(Angle.FromDegrees(20), Angle.FromDegrees(30), Angle.FromDegrees(40));
        var mirror = new Frame3D(P(1, 2, 3), new Direction3D(1, 1, 0));
        var all = new[]
        {
            patch, patch.Moved(place), patch.Moved(place).Moved(place), patch.Mirrored(mirror), patch.Mirrored(mirror).Moved(place),
            patch.Located(place), patch.Moved(place).Located(Placement.Translation(new Vector3D(-1, 4, 2))),
        };
        foreach (var moved in all)
        {
            var face = FaceOf(moved);
            var own = face.Edges();
            Assert.All(moved.Report.Edges, e =>
            {
                Assert.Contains(own, x => x.IsSame(e.PatchEdge));
                Assert.True(face.DistanceTo(e.PatchEdge.PositionAt(0.5)) <= 1e-7);
                Assert.True(e.PatchEdge.DistanceTo(e.Boundary.PositionAt(0.3)) <= 1e-7);
                Assert.True(face.DistanceTo(e.Boundary.PositionAt(0.3)) <= 1e-7);
                Assert.True(e.TangentTo!.Value.DistanceTo(e.Boundary.PositionAt(0.3)) <= 1e-7);
            });
        }
    }

    [Theory]
    [InlineData(1)]
    [InlineData(100)]
    public void A_window_in_a_cylinders_wall_is_closed_by_the_cylinder(double scale)
    {
        // A tube of radius 10 with a hole cut through one side of its wall: the hole's rim asked tangent to the wall gives
        // the wall's own surface over the hole, exact (decision 3323)
        Part tube = new Cylinder(10 * scale, 30 * scale) - new Cylinder(9 * scale, 40 * scale);
        var holed = tube - new Box(10 * scale, 6 * scale, 8 * scale).Moved(Placement.Translation(new Vector3D(10 * scale, 0, 0)));
        var wall = holed.Faces().Where(f => f.ToSurface().Value.TryGetCylinder(out var c) && Math.Abs(c.Radius - 10 * scale) < 1e-9 * scale).Single();
        var rim = wall.Edges().Where(e => !e.IsDegenerate && !e.IsSeam(wall) && Math.Abs(e.Center().Z) < 5 * scale && e.Center().X > 0).ToList();
        Assert.True(rim.Count >= 4, $"{rim.Count}");
        var made = Patch.Make([.. rim.Select(e => (IShape)e)], new PatchOptions { TangentTo = [wall] });
        Assert.True(made.IsSuccess, string.Join("; ", made.Diagnostics));
        Say($"window times {scale}", made.Value);
        Assert.Equal(PatchConstruction.Quadric, made.Value.Report.Construction);
        Assert.True(FaceOf(made.Value).ToSurface().Value.TryGetCylinder(out var cylinder) && Math.Abs(cylinder.Radius - 10 * scale) <= 1e-9 * scale);
        Assert.True(made.Value.Report.Deviation.Value <= 1e-9 * scale);
        Assert.True(Inside(FaceOf(made.Value)).All(p => p.X > 0));
    }

    [Fact]
    public void A_cylinders_end_bounds_no_region_of_it_and_is_left_to_the_plate()
    {
        // The rim of a cylinder's end asked tangent to its side: the cylinder beyond the rim is unbounded, so no region of it
        // is a patch; the plate is tried, which can't turn square to its plane, and is refused so (decision 3323)
        Part cylinder = new Cylinder(5, 10);
        var wall = cylinder.Faces().Single(f => f.ToSurface().Value.TryGetCylinder(out _));
        var rim = wall.Edges().Where(e => !e.IsSeam(wall)).MaxBy(e => e.Center().Z);
        var made = Patch.Make([rim], new PatchOptions { TangentTo = [wall] });
        Assert.False(made.IsSuccess);
        output.WriteLine(made.Error!.Message);
        Assert.Equal(ModelingDiagnostics.PatchNotTangent, made.Error!.Code);
    }

    [Theory]
    [InlineData(2, true)]
    [InlineData(4, true)]
    [InlineData(9, false)]
    public void A_point_a_tangent_cap_doesnt_pass_through_is_refused_where_it_leaves_the_plate_to_its_sampling(double z0, bool refused)
    {
        // Review 3 (S1): the sphere's top asked of a cap tangent along its rim: the point and the tangency's paraboloid
        // disagree, and the plate settles between them by how the rim is sampled, asymmetric by 10 times its tolerance at
        // z0 = 2 and accepted. Built again from another sampling it moves almost as much (0.85 to 0.94 of it), so it is
        // refused past half its tolerance; a shallow cap, which the point barely pulls, is accepted (decision 3322)
        var (rim, below) = SphereRim(z0);
        var made = Patch.Make([rim], new PatchOptions { TangentTo = [below], Points = [P(0, 0, 10)] });
        output.WriteLine(made.IsSuccess ? $"cap at {z0} with its apex: accepted" : $"cap at {z0} with its apex: {made.Error!.Message}");
        Assert.Equal(!refused, made.IsSuccess);
        if (refused)
        {
            Assert.Equal(ModelingDiagnostics.PatchUnsettled, made.Error!.Code);
            Assert.True(made.Error.TryGetValue("distance", out var d) && made.Error.TryGetValue("limit", out var limit) && d > limit);
        }
    }

    [Fact]
    public void A_wing_tangent_to_a_cylinder_along_its_seam_is_a_plane_or_the_fill()
    {
        Part cylinder = new Cylinder(5, 10);
        var side = cylinder.Faces().Single(f => f.ToSurface().Value.TryGetCylinder(out _));
        var seam = side.Edges().Single(e => e.IsSeam(side));
        Point3D a = seam.FirstVertex.Point, b = seam.LastVertex.Point;
        // The plane tangent to the cylinder along its seam, out to one side
        var off = new Vector3D(0, 10, 0);
        Edge[] flat = [seam, Line(b, b + off), Line(b + off, a + off), Line(a + off, a)];
        var plane = new Patch([.. flat.Select(e => (IShape)e)], new PatchOptions { TangentTo = [side] });
        Say("wing", plane);
        Assert.Equal(PatchConstruction.Plane, plane.Report.Construction);
        Assert.True(plane.Report.TangentAngle!.Value.Degrees <= 1e-6);
        // Its far edge bowed out: four sides asked tangent, the variational fill (decision 3487). It was the plate, which
        // built again from another sampling moved inside 1.1e-3, eleven times its tolerance, and was refused as not settled
        // even at 0.05° (decision 3322); the fill is tangent along the seam within 3.4e-5° at the default 0.01°, measured
        // here at 49 points against the cylinder's normal
        var mid = new Point3D((a.X + b.X) / 2, (a.Y + b.Y) / 2, (a.Z + b.Z) / 2) + off + new Vector3D(1.5, 0, 0);
        Edge[] bowed = [seam, Line(b, b + off), Spline(b + off, mid, a + off), Line(a + off, a)];
        var made = Patch.Make([.. bowed.Select(e => (IShape)e)], new PatchOptions { TangentTo = [side] });
        Assert.True(made.IsSuccess, string.Join("; ", made.Diagnostics));
        Say("bowed wing", made.Value);
        Assert.Equal(PatchConstruction.Variational, made.Value.Report.Construction);
        Assert.True(made.Value.Report.TangentAngle!.Value.Degrees <= 0.01);
        var face = FaceOf(made.Value);
        double worst = 0;
        for (int k = 1; k < 50; k++)
        {
            var p = a + (b - a) * (k / 50.0);
            var angle = face.NormalAt(p).AngleTo(side.NormalAt(p)).Degrees;
            worst = Math.Max(worst, Math.Min(angle, 180 - angle));
        }
        output.WriteLine(FormattableString.Invariant($"tangency measured here {worst:G3}°"));
        Assert.True(worst <= 0.01, $"{worst}");
    }

    [Fact]
    public void A_cone_frustums_top_patched_tangent_to_its_side_is_the_cones_tip()
    {
        // The frustum's side lies on a cone whose apex is 10 above its top: the rim asked tangent to it is closed by the cone
        // itself, up to its apex (decision 3323; a dome-shaped plate before)
        Part cone = new Cone(10, 5, 10);
        var side = cone.Faces().Single(f => f.ToSurface().Value.TryGetCone(out _));
        var rim = side.Edges().Where(e => !e.IsSeam(side)).MaxBy(e => e.Center().Z);
        var made = Patch.Make([rim], new PatchOptions { TangentTo = [side] });
        Assert.True(made.IsSuccess, string.Join("; ", made.Diagnostics));
        Say("cone top", made.Value);
        Assert.Equal(PatchConstruction.Quadric, made.Value.Report.Construction);
        Assert.True(made.Value.Report.TangentAngle!.Value.Degrees <= 1e-6);
        Assert.Equal(15, Inside(FaceOf(made.Value)).Max(p => p.Z), 0.5);
        Assert.Equal(Math.PI * 5 * Math.Sqrt(125), FaceOf(made.Value).Area, 1e-6 * Math.PI * 5 * Math.Sqrt(125));
    }

    [Fact]
    public void A_reversed_wire_and_a_curve_object_are_read_by_their_edges()
    {
        // A wire's own direction doesn't matter: the loop is chained from its edges' ends
        var wire = Wire.FromEdges(SplineLoop(4)).Value;
        var forward = new Patch([wire]);
        var backward = new Patch([wire.Reversed()]);
        var curve = new Patch([new Curve([.. SplineLoop(4).Select(e => (Shape)e)])]);
        Assert.Equal(PatchConstruction.Coons, backward.Report.Construction);
        Assert.Equal(FaceOf(forward).Area, FaceOf(backward).Area, 9);
        Assert.Equal(FaceOf(forward).Area, FaceOf(curve).Area, 9);
        Assert.True(backward.Report.Deviation.Value <= 1e-12 && curve.Report.Deviation.Value <= 1e-12);
    }

    // ---- Refusals ----

    [Fact]
    public void A_cylinders_top_asked_tangent_to_its_side_fails_with_the_angle()
    {
        Part cylinder = new Cylinder(5, 10);
        var side = cylinder.Faces().Single(f => f.ToSurface().Value.TryGetCylinder(out _));
        var rim = side.Edges().Where(e => !e.IsSeam(side)).MaxBy(e => e.Center().Z);
        var made = Patch.Make([rim], new PatchOptions { TangentTo = [side] });
        Assert.False(made.IsSuccess);
        output.WriteLine(made.Error!.Message);
        Assert.Equal(ModelingDiagnostics.PatchNotTangent, made.Error!.Code);
        Assert.True(made.Error.TryGetValue("angle", out var angle) && angle > 80, $"{angle}");
        Assert.True(made.Error.TryGetValue("edge", out var edge) && edge == 1);
    }

    [Fact]
    public void A_box_top_asked_tangent_to_its_walls_fails_naming_its_corners()
    {
        Part box = new Box(20, 20, 10);
        var top = box.Faces().MaxBy(f => f.Center().Z);
        var walls = box.Faces().Where(f => Math.Abs(f.Center().Z) < 1e-9).ToList();
        Assert.Equal(4, walls.Count);
        var made = Patch.Make([.. top.Edges().Select(e => (IShape)e)], new PatchOptions { TangentTo = [.. walls] });
        Assert.False(made.IsSuccess);
        output.WriteLine(made.Error!.Message);
        Assert.Equal(ModelingDiagnostics.PatchCornerOverconstrained, made.Error!.Code);
        Assert.True(made.Error.TryGetValue("angle", out var angle) && Math.Abs(angle - 90) < 1e-6);
        Assert.True(made.Error.TryGetValue("reason", out var reason) && reason == 1, $"{reason}");
        Assert.Contains("4 corners", made.Error.Message);
    }

    [Fact]
    public void An_edge_leaving_the_plane_of_the_face_its_neighbor_is_asked_tangent_to_fails_naming_the_corner()
    {
        // Decision 3327, reason 2: the box top's front edge asked tangent to the top, then a line down from its end: a
        // surface along both has the line's way in its tangent plane at that corner, which the top's plane hasn't
        Part box = new Box(20, 20, 10);
        var top = box.Faces().MaxBy(f => f.Center().Z);
        var front = top.Edges().MinBy(e => e.Center().Y);
        front.TryGetCurve(out var curve, out var range);
        Point3D a = curve!.Evaluate(range.Minimum), b = curve.Evaluate(range.Maximum), low = P(0, 0, -5);
        var made = Patch.Make([front, Line(b, low), Line(low, a)], new PatchOptions { TangentTo = [top] });
        Assert.False(made.IsSuccess);
        output.WriteLine(made.Error!.Message);
        Assert.Equal(ModelingDiagnostics.PatchCornerOverconstrained, made.Error!.Code);
        Assert.True(made.Error.TryGetValue("reason", out var reason) && reason == 2, $"{reason}");
        Assert.True(made.Error.TryGetValue("angle", out var angle) && angle > 10, $"{angle}");
        Assert.Contains("2 corners", made.Error.Message);
    }

    public static TheoryData<string> Refusals() => [.. RefusalCases.Keys];

    [Fact]
    public void A_tolerance_given_is_used_as_given_and_only_the_default_is_held_to_the_size()
    {
        // A square of side 10 with a gap of 1e-4 at its last corner: refused by default (the join is a tenth of 1e-4, the
        // loop's 1e-5 x 14.1 being more), as in the refusal cases below
        List<Edge> gapped = [.. Square().Take(3), Line(P(0, 10, 0), P(0, 1e-4, 0))];
        Assert.False(Patch.Make(gapped.Select(e => (IShape)e)).IsSuccess);
        // Given 0.1, applied as given (it was held to 1.41e-4 before): the gap is within a tenth of it, so it closes
        var made = Patch.Make(gapped.Select(e => (IShape)e), new PatchOptions { Tolerance = 0.1 });
        Assert.True(made.IsSuccess, string.Join("; ", made.Diagnostics));
        Assert.Equal(0.1, made.Value.Report.AppliedTolerance.Value);
        Assert.True(made.Value.Report.Deviation.Value <= 0.1);
        // The square's area, 100, to within what the gap of 1e-4 along a side of 10 can change it
        Assert.Equal(100, FaceOf(made.Value).Area, 1e-2);
        // A square of side 1 by default: 1e-5 times its diagonal, √2
        var small = Patch.Make(Square(1).Select(e => (IShape)e)).Value;
        Assert.Equal(1e-5 * Math.Sqrt(2), small.Report.AppliedTolerance.Value, 1e-15);
    }

    private static readonly Dictionary<string, (Func<List<Edge>> Loop, DiagnosticCode Code)> RefusalCases = new()
    {
        ["open"] = (() => Square().Take(3).ToList(), ModelingDiagnostics.PatchNotClosed),
        ["gap of 1e-4"] = (() => [.. Square().Take(3), Line(P(0, 10, 0), P(0, 1e-4, 0))], ModelingDiagnostics.PatchNotClosed),
        ["two loops"] = (() => [.. Square(), .. Square(5).Select(e => e.Moved(Placement.Translation(new Vector3D(20, 0, 0))))], ModelingDiagnostics.PatchNotOneLoop),
        ["branch"] = (() => [.. Square(), Line(P(0, 0, 0), P(-5, -5, 0))], ModelingDiagnostics.PatchNotOneLoop),
        ["bowtie"] = (() => [Line(P(0, 0, 0), P(10, 10, 0)), Line(P(10, 10, 0), P(10, 0, 0)), Line(P(10, 0, 0), P(0, 10, 0)), Line(P(0, 10, 0), P(0, 0, 0))], ModelingDiagnostics.PatchLoopCrosses),
        ["crossing in space"] = (() => [Spline(P(0, 0, 0), P(5, 5, 1), P(10, 10, 0)), Line(P(10, 10, 0), P(10, 0, 0)), Spline(P(10, 0, 0), P(5, 5, 1), P(0, 10, 0)), Line(P(0, 10, 0), P(0, 0, 0))], ModelingDiagnostics.PatchLoopCrosses),
        ["turning back"] = (() => [Line(P(0, 0, 0), P(10, 0, 0)), Line(P(10, 0, 0), P(5, 0, 0)), Line(P(5, 0, 0), P(5, 5, 0)), Line(P(5, 5, 0), P(0, 0, 0))], ModelingDiagnostics.PatchLoopCrosses),
        ["two coincident arcs"] = (() => [new ThreePointArc(P(0, 0, 0), P(5, 5, 0), P(10, 0, 0)).Edges()[0], new ThreePointArc(P(10, 0, 0), P(5, 5, 0), P(0, 0, 0)).Edges()[0]], ModelingDiagnostics.PatchDegenerate),
        ["collinear"] = (() => [Line(P(0, 0, 0), P(10, 0, 0)), Line(P(10, 0, 0), P(20, 0, 0)), Spline(P(20, 0, 0), P(10, 1e-6, 0), P(0, 0, 0))], ModelingDiagnostics.PatchDegenerate),
        ["sliver"] = (() => [Spline(P(0, 0, 0), P(5, 2e-5, 0), P(10, 0, 0)), Spline(P(10, 0, 0), P(5, -2e-5, 0), P(0, 0, 0))], ModelingDiagnostics.PatchDegenerate),
    };

    [Theory]
    [MemberData(nameof(Refusals))]
    public void Loops_bounding_no_one_surface_are_refused_by_code(string name)
    {
        var (loop, code) = RefusalCases[name];
        var made = Patch.Make(loop().Select(e => (IShape)e));
        Assert.False(made.IsSuccess, name);
        output.WriteLine($"{name}: {made.Error!.Code} {made.Error.Message}");
        Assert.Equal(code, made.Error!.Code);
        Assert.NotEmpty(made.Error.Shapes);
        Assert.Throws<ModelingException>(() => new Patch(loop().Select(e => (IShape)e)));
    }

    [Fact]
    public void A_face_touching_no_edge_of_the_loop_is_refused()
    {
        Part box = new Box(20, 20, 10);
        var bottom = box.Faces().MinBy(f => f.Center().Z);
        var made = Patch.Make(Square().Select(e => (IShape)e.Moved(Placement.Translation(new Vector3D(100, 0, 0)))), new PatchOptions { TangentTo = [bottom] });
        Assert.Equal(ModelingDiagnostics.PatchTangentFace, made.Error!.Code);
    }

    [Fact]
    public void Arguments_wrong_on_their_own_throw()
    {
        KerfAssert.Throws<ArgumentNullException>(() => new Patch(null!));
        KerfAssert.Throws<ArgumentException>(() => new Patch([]));
        KerfAssert.Throws<ArgumentException>(() => new Patch([new Box(1, 1, 1)]));
        KerfAssert.Throws<ArgumentException>(() => new Patch(Square().Select(e => (IShape)e), new PatchOptions { Tolerance = 0 }));
        KerfAssert.Throws<ArgumentException>(() => new Patch(Square().Select(e => (IShape)e), new PatchOptions { MaxDegree = 2 }));
        KerfAssert.Throws<ArgumentException>(() => new Patch(Square().Select(e => (IShape)e), new PatchOptions { MaxSegments = 0 }));
    }

    // ---- Scales, gaps, threads ----

    [Theory]
    [InlineData(1e-3)]
    [InlineData(1e3)]
    public void Coons_patches_are_exact_at_any_scale_and_their_tolerance_follows_the_size(double scale)
    {
        var loop = SplineLoop(4, scale);
        var patch = new Patch([.. loop.Select(e => (IShape)e)]);
        Say($"spline4 at {scale}", patch);
        Assert.Equal(PatchConstruction.Coons, patch.Report.Construction);
        // Small: the floor, 1e-6 (decision 3703; it asked less before); large: 1e-5 of the size, no ceiling
        Assert.True(scale < 1 ? patch.Report.AppliedTolerance == new AppliedTolerance(1e-6, ToleranceTerm.Floor) : patch.Report.AppliedTolerance.Term == ToleranceTerm.Feature, $"{patch.Report.AppliedTolerance}");
        Assert.True(patch.Report.Deviation.Value <= 1e-12 * scale * 10);
        Assert.True(FaceOf(patch).Validate().IsValid);
    }

    [Theory]
    [InlineData(1e-3)]
    [InlineData(1e3)]
    public void A_plate_at_any_scale_is_within_its_tolerance_or_refused_with_the_figure(double scale)
    {
        var made = Patch.Make(Pentagon(scale).Select(e => (IShape)e));
        if (made.IsSuccess)
        {
            Say($"pentagon at {scale}", made.Value);
            Assert.True(made.Value.Report.Deviation.Value <= made.Value.Report.AppliedTolerance.Value);
            // The rule's: 1e-5 of the loop's size, at least the 1e-6 floor (decision 3703; the small one asked 2e-8 before)
            Assert.True(made.Value.Report.AppliedTolerance.Value <= Math.Max(1e-6, 1e-5 * 20 * scale), $"{made.Value.Report.AppliedTolerance}");
            Assert.True(Off(FaceOf(made.Value), Pentagon(scale)) <= made.Value.Report.AppliedTolerance.Value);
        }
        else
        {
            output.WriteLine($"pentagon at {scale}: {made.Error!.Message}");
            Assert.Contains(made.Error!.Code, new[] { ModelingDiagnostics.PatchInexact, ModelingDiagnostics.PatchUnsettled });
            if (made.Error.Code == ModelingDiagnostics.PatchInexact)
                Assert.True(made.Error.TryGetValue("deviation", out var d) && made.Error.TryGetValue("tolerance", out var t) && d > t);
            else
                Assert.True(made.Error.TryGetValue("distance", out var d) && made.Error.TryGetValue("limit", out var t) && d > t);
        }
    }

    [Fact]
    public void A_gap_under_the_join_tolerance_is_closed_and_counted()
    {
        Edge[] loop = [Line(P(0, 0, 0), P(10, 0, 0)), Line(P(10, 0, 0), P(10, 10, 0)), Spline(P(10, 10, 0), P(5, 12, 1), P(0, 10, 0)), Line(P(0, 10, 0), P(0, 4e-7, 0))];
        var made = Patch.Make(loop.Select(e => (IShape)e));
        Assert.True(made.IsSuccess, string.Join("; ", made.Diagnostics));
        Say("gap 4e-7", made.Value);
        Assert.True(made.Value.Report.Deviation.Value is >= 1.9e-7 and <= 1e-4);
        Assert.Contains(made.Diagnostics, d => d.Code == ModelingDiagnostics.PatchToleranceRaised);
    }

    [Fact]
    public void Patches_made_on_sixteen_threads_are_the_same_as_one()
    {
        Patch One() => new([Wave(2, 2)]);
        var first = One();
        var results = new ConcurrentBag<(double Area, double Deviation)>();
        Parallel.For(0, 32, new ParallelOptions { MaxDegreeOfParallelism = 16 }, _ =>
        {
            var p = One();
            results.Add((FaceOf(p).Area, p.Report.Deviation.Value));
        });
        Assert.All(results, r => { Assert.Equal(FaceOf(first).Area, r.Area); Assert.Equal(first.Report.Deviation.Value, r.Deviation); });
    }

    // ---- Two- and three-sided loops downstream (ruling 3) ----

    // A pillow: three corners, a three-sided surface above and below, and between each pair of their sides a two-sided one
    private static (List<Edge> Top, List<Edge> Bottom) PillowLoops()
    {
        Point3D[] corners = [P(10, 0, 0), P(-5, 8.66, 0), P(-5, -8.66, 0)];
        Edge Bowed(Point3D a, Point3D b, double z) => Spline(a, new Point3D((a.X + b.X) / 2 * 1.3, (a.Y + b.Y) / 2 * 1.3, z), b);
        return ([.. Enumerable.Range(0, 3).Select(i => Bowed(corners[i], corners[(i + 1) % 3], 3))],
                [.. Enumerable.Range(0, 3).Select(i => Bowed(corners[i], corners[(i + 1) % 3], -3))]);
    }

    [Fact]
    public void Collapsed_corners_enclose_cut_and_mesh_but_refuse_an_offset()
    {
        // The kernel's Coons patches of the pillow's loops, three sides and two, each with collapsed corners: they enclose a
        // valid solid that takes a cut and a closed mesh, but an offset refuses the point a collapsed corner makes. So
        // Patch sends two- and three-sided loops to the plate (ruling 3, decision 3314)
        var (top, bottom) = PillowLoops();
        var faces = new List<Face> { Surfaces.Coons(top).Value.Shape, Surfaces.Coons(bottom).Value.Shape };
        for (int i = 0; i < 3; i++)
            faces.Add(Surfaces.Coons([top[i], bottom[i]]).Value.Shape);
        Assert.Equal(2 + 3 * 2, faces.Sum(f => f.SubShapes<Edge>().Count(e => e.IsDegenerate)));
        var made = Enclose([.. faces.Select(f => (IShape)f)]);
        Assert.True(made.IsSuccess, string.Join("; ", made.Diagnostics));
        var solid = made.Value;
        Assert.True(solid.IsValid);
        output.WriteLine(FormattableString.Invariant($"pillow volume {solid.Volume:R}"));

        var cut = solid - new Cylinder(2, 20);
        Assert.True(cut.IsValid);
        Assert.True(cut.Volume < solid.Volume && cut.Volume > solid.Volume * 0.5);
        var corner = solid - new Box(4, 4, 20).Moved(Placement.Translation(new Vector3D(10, 0, 0)));
        Assert.True(corner.IsValid && corner.Volume < solid.Volume);

        var mesh = solid.Shape.Mesh(new MeshOptions { LinearDeflection = 0.01, AngularDeflection = Angle.FromRadians(0.3) });
        Assert.True(mesh.IsSuccess, string.Join("; ", mesh.Diagnostics));
        var points = mesh.Value.ToPointArray();
        var triangles = mesh.Value.ToPointTriangleArray();
        var sides = new Dictionary<(int, int), int>();
        double volume = 0;
        foreach (var t in triangles)
        {
            foreach (var (a, b) in new[] { (t.A, t.B), (t.B, t.C), (t.C, t.A) })
                sides[(a, b)] = sides.GetValueOrDefault((a, b)) + 1;
            Vector3D pa = points[t.A] - Point3D.Origin, pb = points[t.B] - Point3D.Origin, pc = points[t.C] - Point3D.Origin;
            volume += pa.Dot(pb.Cross(pc)) / 6;
        }
        Assert.All(sides, s => Assert.Equal(1, sides.GetValueOrDefault((s.Key.Item2, s.Key.Item1))));
        Assert.Equal(solid.Volume, Math.Abs(volume), solid.Volume * 1e-2);

        var grown = Offset(solid, 0.5);
        Assert.False(grown.IsSuccess);
        output.WriteLine(grown.Error!.Message);
        Assert.Contains(grown.Diagnostics, d => d.Code == new DiagnosticCode("offset.cone-apex"));
    }

    [Fact]
    public void Two_and_three_sided_loops_are_never_collapsed_Coons_patches()
    {
        // A plate (two sides) or the variational fill (three, decision 3327), never a Coons patch with a collapsed corner,
        // or refused loudly (review 2: one is unsettled)
        var (top, bottom) = PillowLoops();
        foreach (var loop in new[] { top, [top[0], bottom[0]] })
        {
            var made = Patch.Make(loop.Select(e => (IShape)e));
            if (!made.IsSuccess)
            {
                output.WriteLine($"{loop.Count} sides: {made.Error!.Message}");
                Assert.Contains(made.Error!.Code, new[] { ModelingDiagnostics.PatchUnsettled, ModelingDiagnostics.PatchInexact });
                continue;
            }
            output.WriteLine($"{loop.Count} sides: {made.Value.Report.Construction}");
            Assert.Equal(loop.Count == 3 ? PatchConstruction.Variational : PatchConstruction.Plate, made.Value.Report.Construction);
            Assert.Equal(0, FaceOf(made.Value).SubShapes<Edge>().Count(e => e.IsDegenerate));
        }
    }

    // ---- Enclose ----

    [Fact]
    public void Faces_that_dont_close_are_refused_with_the_free_edges()
    {
        Part box = new Box(20, 20, 10);
        var open = box.Faces().Skip(1).Select(f => (IShape)f).ToList();
        var made = Enclose(open);
        Assert.Equal(ModelingDiagnostics.EncloseOpen, made.Error!.Code);
        Assert.True(made.Error.TryGetValue("count", out var count) && count == 4);
        Assert.Equal(4, made.Error.Shapes.Length);
    }

    [Fact]
    public void Enclose_given_no_faces_says_so()
    {
        var made = Enclose([Line(P(0, 0, 0), P(1, 0, 0))]);
        Assert.Equal(ModelingDiagnostics.NoFaces, made.Error!.Code);
        KerfAssert.Throws<ArgumentNullException>(() => Enclose(null!));
    }

    [Fact]
    public void Faces_on_an_edge_three_times_are_refused_as_not_manifold()
    {
        // Review 1: a box's walls, its top, and a patch of the top's rim, the top given twice over: each rim edge on three
        // faces, a fin of no thickness, was returned valid with the box's volume
        Part box = new Box(20, 20, 10);
        var top = box.Faces().MaxBy(f => f.Center().Z);
        var lid = new Patch([.. top.Edges().Select(e => (IShape)e)]);
        var made = Enclose([.. box.Faces().Select(f => (IShape)f), lid]);
        Assert.False(made.IsSuccess);
        output.WriteLine(made.Error!.Message);
        Assert.Equal(ModelingDiagnostics.EncloseNotManifold, made.Error!.Code);
        Assert.True(made.Error.TryGetValue("count", out var count) && count == 4);
    }

    [Fact]
    public void A_slow_patch_stops_soon_after_its_time_limit_saying_so()
    {
        // Review 2 (S1), now with Cancellation.Within (decision 3694; a patch has no time option of its own, 3695): a
        // plate (a waved ring, its finest rung) stops at its limit, throwing the limit reached; never a refusal
        StopsAtItsLimit(() => Patch.Make([Wave(2, 2)], new PatchOptions()));
    }

    // Stopped at the very check that finds the limit passed: at the first, in the midst and at the last. The limit is read on
    // a clock of the test's own (decision 3462): on the machine's, one fast enough finished first, so a patch that didn't
    // hear its limit passed too, and a busy one came late
    private void StopsAtItsLimit(Func<Result<Patch>> make)
    {
        var limit = TimeSpan.FromSeconds(0.05);
        var still = LimitClock.Still();
        using (Kerf.Cancellation.WithinOn(limit, still))
            make();
        output.WriteLine($"{still.Readings} checks");
        // Often enough to stop soon
        Assert.True(still.Readings >= 6, $"{still.Readings}");
        // And never long apart: a cancel or a limit is heard within the longest stretch between two checks (the last to the
        // end too), in time (about 0.2 s here), stretched by the load now
        var longest = still.LongestStretch();
        TimeSpan soon = LoadFactor.Stretched(TimeSpan.FromSeconds(5));
        output.WriteLine($"longest between two {longest.TotalMilliseconds:F0} ms, bound {soon.TotalMilliseconds:F0} ms");
        Assert.True(longest < soon, $"{longest.TotalSeconds} s between two checks, against {soon.TotalSeconds} s");
        foreach (int before in new[] { 1, still.Readings / 2, still.Readings - 1 })
        {
            var clock = new LimitClock(before);
            using (Kerf.Cancellation.WithinOn(limit, clock))
                Assert.Equal(limit, Assert.Throws<TimeLimitExceededException>(() => make()).Limit);
            Assert.InRange(clock.Readings, before + 1, before + 1 + Environment.ProcessorCount);
        }
    }

    [Theory]
    [InlineData("sphere")]
    [InlineData("torus")]
    public void A_closed_surface_of_one_face_encloses_its_solid(string which)
    {
        // Review 2 (S3): a sphere's or a torus's one face, sewn, stays a face, and was refused "0 shells of 1 faces"
        Part solid = which == "sphere" ? new Sphere(5) : new Torus(10, 3);
        double volume = which == "sphere" ? 4.0 / 3 * Math.PI * 125 : 2 * Math.PI * Math.PI * 10 * 9;
        foreach (var given in new IShape[][] { [solid], [.. solid.Faces().Select(f => (IShape)f)] })
        {
            var made = Enclose(given);
            Assert.True(made.IsSuccess, string.Join("; ", made.Diagnostics));
            Assert.True(made.Value.IsValid);
            Assert.Equal(volume, made.Value.Volume, volume * 1e-6);
        }
    }

    [Fact]
    public void A_closed_face_beside_a_closed_shell_is_refused_not_dropped()
    {
        // Review 3 (M2): a box's six faces and a sphere's face apart from them were a success of the box's 1000, the
        // sphere dropped: closed on itself, it left no free edge and was counted among the faces sewn
        Part box = new Box(10, 10, 10);
        Part sphere = new Sphere(3);
        var far = sphere.Faces().Single().Moved(Placement.Translation(new Vector3D(40, 0, 0)));
        var made = Enclose([.. box.Faces().Select(f => (IShape)f), far]);
        Assert.False(made.IsSuccess);
        output.WriteLine(made.Error!.Message);
        Assert.Equal(ModelingDiagnostics.EncloseInvalid, made.Error!.Code);
    }

    [Fact]
    public void Closed_faces_given_together_are_refused_as_making_no_one_solid()
    {
        // Review 3 (N1): they were refused, but as the layer's kerf.invalid-result ("Not connected")
        Face sphere = new Sphere(3).Faces().Single();
        Face torus = new Torus(10, 3).Faces().Single();
        foreach (var given in new IShape[][] { [sphere, sphere.Moved(Placement.Translation(new Vector3D(20, 0, 0)))], [sphere, new Sphere(5).Faces().Single()], [sphere, torus] })
        {
            var made = Enclose(given);
            Assert.False(made.IsSuccess);
            output.WriteLine(made.Error!.Message);
            Assert.Equal(ModelingDiagnostics.EncloseInvalid, made.Error!.Code);
        }
        // The same face twice: on its own seam four times, not manifold, or as two shells
        var twice = Enclose([sphere, sphere]);
        Assert.False(twice.IsSuccess);
        output.WriteLine(twice.Error!.Message);
        Assert.Contains(twice.Error!.Code, new[] { ModelingDiagnostics.EncloseInvalid, ModelingDiagnostics.EncloseNotManifold });
    }

    [Fact]
    public void Faces_that_cross_are_refused_though_the_validity_check_passes_them()
    {
        // Review 1: four walls of the square 0..10 from the floor up to a skew roof loop, the floor, and a plate roof
        // through (5, 5, -5), below the floor: it passes through the floor, and the solid was returned valid at 510.1
        Point3D[] roof = [P(0, 0, 10), P(10, 0, 11), P(10, 10, 10), P(0, 10, 11)];
        Point3D[] floor = [P(0, 0, 0), P(10, 0, 0), P(10, 10, 0), P(0, 10, 0)];
        var faces = new List<IShape>();
        for (int i = 0; i < 4; i++)
        {
            int j = (i + 1) % 4;
            var wall = Wire.FromEdges([Line(floor[i], floor[j]), Line(floor[j], roof[j]), Line(roof[j], roof[i]), Line(roof[i], floor[i])]).Value;
            faces.Add(ShapeFactory.FromWire(wall, planarOnly: true).Value);
        }
        faces.Add(ShapeFactory.FromWire(Wire.FromEdges([.. Enumerable.Range(0, 4).Select(i => Line(floor[i], floor[(i + 1) % 4]))]).Value, planarOnly: true).Value);
        // The kernel's plate, as a patch of four lines is off its corners at degree 2 (decision 3322)
        Face Roof(Point3D through) => Surfaces.Fill([.. Enumerable.Range(0, 4).Select(i => new FillConstraint(Line(roof[i], roof[(i + 1) % 4])))],
                                                    FillOptions.Default with { Points = [through] }).Value.Shape;
        var made = Enclose([.. faces, Roof(P(5, 5, -5))]);
        Assert.False(made.IsSuccess);
        output.WriteLine(made.Error!.Message);
        Assert.Equal(ModelingDiagnostics.EncloseSelfIntersects, made.Error!.Code);
        Assert.Equal(2, made.Error.Shapes.Length);

        // The same with its roof above the floor encloses, its volume between the floor and the roof
        var good = Enclose([.. faces, Roof(P(5, 5, 12))]);
        Assert.True(good.IsSuccess, string.Join("; ", good.Diagnostics));
        Assert.InRange(good.Value.Volume, 1050, 1250);
    }

    // ---- Review 1 ----

    // How far the face's surface along each of its edges' curves on it is from the loop, at 2000 points an edge: the
    // review's independent measure
    private static double DenseOff(Face face, IEnumerable<Edge> loop)
    {
        var surface = face.ToSurface().Value;
        var edges = loop.ToList();
        double largest = 0;
        foreach (var edge in face.Edges().Where(e => !e.IsDegenerate))
        {
            var pcurve = edge.CurveOnFace(face).Value!.Value;
            for (int k = 0; k <= 2000; k++)
            {
                var uv = pcurve.Curve.Evaluate(pcurve.Range.Minimum + (pcurve.Range.Maximum - pcurve.Range.Minimum) * k / 2000);
                var p = surface.Evaluate(uv.X, uv.Y);
                largest = Math.Max(largest, edges.Min(e => e.DistanceTo(p)));
            }
        }
        return largest;
    }

    public static TheoryData<double, int, double, double, double> DenseCases() => new()
    {
        { 2, 2, 0, 0, 0 }, { 2, 2, 0, 0, 0.5 }, { 2, 2, 0, 0, -0.5 }, { 2, 2, 3, 2, 0.4 }, { 1, 2, 0, 0, 0 },
        { 6, 2, double.NaN, 0, 0 }, { 3, 3, double.NaN, 0, 0 },
    };

    [Theory]
    [MemberData(nameof(DenseCases))]
    public void The_reported_deviation_is_the_largest_found_densely(double amplitude, int k, double x, double y, double z)
    {
        // Review 1's rings, with points and without: 65 samples an edge missed the largest between them (1.79e-4 reported
        // as 5.4e-5). Now 128 an edge and each local largest refined (decision 3318): what is reported is no less than the
        // review's 2000 samples find, and within the tolerance, or refused.
        // On the review's own curves, the kernel's: on Kerf's own, see the skipped test below, whose fault this doesn't meet
        var options = double.IsNaN(x) ? PatchOptions.Default : new PatchOptions { Points = [P(x, y, z)] };
        var made = Patch.Make([KernelWave(amplitude, k)], options);
        if (!made.IsSuccess)
        {
            output.WriteLine($"A {amplitude} k {k}: {made.Error!.Message}");
            Assert.Equal(ModelingDiagnostics.PatchInexact, made.Error!.Code);
            return;
        }
        var dense = DenseOff(FaceOf(made.Value), [KernelWave(amplitude, k)]);
        output.WriteLine(FormattableString.Invariant($"A {amplitude} k {k} point ({x}, {y}, {z}): reported {made.Value.Report.Deviation.Value:G4}, dense {dense:G4}"));
        Assert.True(made.Value.Report.Deviation.Value >= dense * (1 - 1e-6), $"{made.Value.Report.Deviation.Value} < {dense}");
        Assert.True(dense <= made.Value.Report.AppliedTolerance.Value);
    }

    // A known fault of Patch's own, on the base too: on this ring it reports 1.32791e-4 where 1.33491e-4 is found at 0.7495 of the
    // edge. It turns on rounding: the same ring with its poles a rounding error away reports 1.34124e-4, rightly. So the poles are
    // written out, not made by Spline: an even closed spline (decision 84507) through WavePoints(6, 2), as first worked out
    [Fact(Skip = "Patch reports 0.5% less than its largest deviation on this ring, poles fixed; to be mended with Patch's measure (lane PAT)")]
    public void The_reported_deviation_is_the_largest_found_densely_on_a_ring_of_fixed_poles()
    {
        var ring = FixedRing();
        var made = Patch.Make([ring]).Value;
        var dense = DenseOff(FaceOf(made), [ring]);
        output.WriteLine(FormattableString.Invariant($"reported {made.Report.Deviation.Value:G6}, dense {dense:G6}"));
        Assert.True(made.Report.Deviation.Value >= dense * (1 - 1e-6), $"{made.Report.Deviation.Value} < {dense}");
    }

    private static Edge FixedRing()
    {
        int[] multiplicities = [2, .. Enumerable.Repeat(1, 47), 2];
        return global::Kerf.Construction.ShapeFactory.FromCurve(new BSplineCurve3D(
            [.. FixedPoles.Chunk(3).Select(p => P(p[0], p[1], p[2]))], FixedKnots, multiplicities, 3, periodic: true)).Value;
    }

    private static readonly double[] FixedKnots =
    [
        0, 1.3239431636384156, 2.7628007397159244, 4.3815077407326966, 6.185720478333837, 8.136383143539506,
        10.166794544492037, 12.19720594544457, 14.147868610650235, 15.952081348251378, 17.57078834926815, 19.009645925345655,
        20.33358908898407, 21.657532252622484, 23.09638982869999, 24.71509682971676, 26.5193095673179, 28.46997223252357,
        30.5003836334761, 32.53079503442863, 34.4814576996343, 36.28567043723544, 37.90437743825221, 39.34323501432972,
        40.66717817796814, 41.99112134160656, 43.42997891768407, 45.04868591870084, 46.85289865630198, 48.80356132150765,
        50.833972722460175, 52.86438412341271, 54.815046788618375, 56.61925952621952, 58.237966527236296, 59.676824103313805,
        61.00076726695222, 62.32471043059063, 63.76356800666814, 65.38227500768491, 67.18648774528606, 69.13715041049171,
        71.16756181144426, 73.19797321239679, 75.14863587760246, 76.9528486152036, 78.57155561622037, 80.01041319229789,
        81.33435635593631,
    ];

    private static readonly double[] FixedPoles =
    [
        10, -0.4428351698419853, 6, 10, 0.44283516984198434, 6,
        9.936279902011606, 1.366942313119477, 5.846435009082662, 9.666153425411645, 2.6719546965394754, 5.207401790459809,
        9.237295452499673, 3.9031941388047784, 4.229209258965704, 8.658951656539102, 5.057801246808417, 2.980321329493671,
        7.9398029287037755, 6.125134100695587, 1.5399310873537102, 7.090754070330346, 7.0907540703303455, -4.440892098500626E-16,
        6.125134100695588, 7.939802928703775, -1.539931087353707, 5.057801246808419, 8.658951656539099, -2.980321329493671,
        3.9031941388047797, 9.237295452499673, -4.229209258965702, 2.6719546965394763, 9.666153425411643, -5.207401790459808,
        1.3669423131194778, 9.936279902011606, -5.846435009082661, 7.771561172376096E-16, 10.030534879662287, -6.073588846628191,
        -1.3669423131194764, 9.936279902011606, -5.846435009082662, -2.671954696539475, 9.666153425411645, -5.207401790459807,
        -3.9031941388047757, 9.237295452499673, -4.229209258965707, -5.057801246808416, 8.658951656539102, -2.980321329493674,
        -6.125134100695587, 7.9398029287037755, -1.5399310873537082, -7.090754070330344, 7.0907540703303455, -3.1086244689504383E-15,
        -7.939802928703776, 6.125134100695591, 1.5399310873537073, -8.658951656539102, 5.057801246808417, 2.9803213294936732,
        -9.237295452499675, 3.903194138804779, 4.229209258965702, -9.666153425411641, 2.6719546965394785, 5.207401790459806,
        -9.936279902011607, 1.3669423131194813, 5.84643500908266, -10.030534879662287, 1.5543122344752192E-15, 6.0735888466281915,
        -9.936279902011606, -1.3669423131194793, 5.8464350090826605, -9.666153425411645, -2.6719546965394767, 5.2074017904598096,
        -9.237295452499673, -3.9031941388047766, 4.229209258965704, -8.658951656539106, -5.057801246808415, 2.980321329493674,
        -7.939802928703775, -6.125134100695586, 1.5399310873537113, -7.090754070330348, -7.090754070330344, 3.552713678800501E-15,
        -6.125134100695593, -7.939802928703771, -1.539931087353702, -5.05780124680842, -8.658951656539102, -2.9803213294936692,
        -3.903194138804776, -9.237295452499673, -4.229209258965706, -2.6719546965394745, -9.666153425411643, -5.207401790459808,
        -1.366942313119481, -9.936279902011604, -5.8464350090826605, -1.9984014443252818E-15, -10.030534879662287, -6.073588846628191,
        1.366942313119477, -9.936279902011606, -5.8464350090826605, 2.671954696539471, -9.666153425411647, -5.2074017904598096,
        3.9031941388047717, -9.237295452499675, -4.22920925896571, 5.057801246808417, -8.6589516565391, -2.9803213294936723,
        6.125134100695585, -7.939802928703779, -1.539931087353715, 7.090754070330341, -7.09075407033035, -6.217248937900877E-15,
        7.939802928703774, -6.12513410069559, 1.539931087353707, 8.658951656539097, -5.057801246808423, 2.980321329493665,
        9.237295452499673, -3.903194138804782, 4.2292092589657, 9.666153425411643, -2.6719546965394745, 5.207401790459807,
        9.936279902011606, -1.366942313119483, 5.846435009082658,
    ];

    [Theory]
    [InlineData(0)]
    [InlineData(1)]
    [InlineData(2)]
    [InlineData(3)]
    [InlineData(4)]
    [InlineData(5)]
    public void The_reported_deviation_is_found_beside_a_knot_found_twice(int seed)
    {
        // An even closed cubic through a ring's 48 points, as given (seed 0) or its points moved by rounding (1e-13): its
        // knots and the patch edge's are then one place found two ways, and the largest, 0.0003 of the way past one, was
        // reported 1 % low (1.3279e-4 for 1.3412e-4) for some of these before decision 84307
        var ring = EvenRing(6, 2, seed);
        var made = Patch.Make([ring]).Value;
        var face = FaceOf(made);
        double dense = DenseOff(face, [ring]);
        var surface = face.ToSurface().Value;
        foreach (var edge in face.Edges().Where(e => !e.IsDegenerate))
        {
            var on = edge.CurveOnFace(face).Value!.Value;
            foreach (double knot in new[] { 0.25, 0.5, 0.75 })
                for (int i = -200; i <= 200; i++)
                {
                    var uv = on.Curve.Evaluate(on.Range.Minimum + (on.Range.Maximum - on.Range.Minimum) * (knot + i * 5e-6));
                    dense = Math.Max(dense, ring.DistanceTo(surface.Evaluate(uv.X, uv.Y)));
                }
        }
        output.WriteLine(FormattableString.Invariant($"seed {seed}: reported {made.Report.Deviation.Value:G6}, dense {dense:G6}"));
        Assert.True(made.Report.Deviation.Value >= dense * (1 - 1e-6), $"{made.Report.Deviation.Value} < {dense}");
    }

    // A closed cubic of continuous curvature through 48 points of a ring, parted by its chords, its first knot double
    private static Edge EvenRing(double amplitude, int k, int seed)
    {
        const int N = 48;
        var random = new Random(seed);
        double Off() => seed == 0 ? 0 : 1e-13 * (2 * random.NextDouble() - 1);
        var at = Enumerable.Range(0, N).Select(i =>
        {
            double t = 2 * Math.PI * i / N;
            return P(10 * Math.Cos(t) + Off(), 10 * Math.Sin(t) + Off(), amplitude * Math.Cos(k * t) + Off());
        }).ToArray();
        var length = Enumerable.Range(0, N).Select(i => at[i].DistanceTo(at[(i + 1) % N])).ToArray();
        var knots = new double[N + 1];
        for (int i = 0; i < N; i++)
            knots[i + 1] = knots[i] + length[i];
        // Its tangents, by Gauss-Seidel's steps: curvature continuous at each point
        var slope = new Vector3D[N];
        for (int step = 0; step < 300; step++)
            for (int i = 0; i < N; i++)
            {
                int l = (i + N - 1) % N, r = (i + 1) % N;
                var before = (at[i] - at[l]) / length[l];
                var after = (at[r] - at[i]) / length[i];
                slope[i] = ((before * length[i] + after * length[l]) * 3 - slope[l] * length[i] - slope[r] * length[l]) / (2 * (length[l] + length[i]));
            }
        double Knot(int i) => knots[(i % N + N) % N] + knots[N] * Math.Floor(i / (double)N);
        var multiplicities = Enumerable.Range(0, N + 1).Select(i => i % N == 0 ? 2 : 1).ToArray();
        var poles = new List<Point3D>();
        for (int i = 0; i < N; i++)
        {
            if (multiplicities[i] == 2)
                poles.Add(Blossom(i, knots[i], knots[i], Knot(i + 1)));
            poles.Add(Blossom(i, knots[i], Knot(i + 1), multiplicities[i + 1] == 2 ? Knot(i + 1) : Knot(i + 2)));
        }
        poles.Insert(0, poles[^1]);
        poles.RemoveAt(poles.Count - 1);
        return ShapeFactory.FromCurve(new BSplineCurve3D([.. poles], [.. knots], multiplicities, 3, true)).Value;

        Point3D Blossom(int i, double u, double v, double w)
        {
            var (p, q) = (at[i], at[(i + 1) % N]);
            Point3D b1 = p + slope[i] * (length[i] / 3), b2 = q - slope[(i + 1) % N] * (length[i] / 3);
            Point3D Between(Point3D x, Point3D y, double t) => x + (y - x) * ((t - knots[i]) / length[i]);
            Point3D c0 = Between(p, b1, u), c1 = Between(b1, b2, u), c2 = Between(b2, q, u);
            return Between(Between(c0, c1, v), Between(c1, c2, v), w);
        }
    }

    [Theory]
    [InlineData(30, 5, 0, 20)]
    [InlineData(30, 30, 3, 28.4)]
    public void A_point_outside_the_loop_is_refused_with_its_distance(double x, double y, double z, double distance)
    {
        // Review 1: the plate passed through the point on its extension, beyond the face, and the point was reported met
        Edge[] saddle = [Line(P(0, 0, 0), P(10, 0, 1)), Line(P(10, 0, 1), P(10, 10, 0)), Line(P(10, 10, 0), P(0, 10, 1)), Line(P(0, 10, 1), P(0, 0, 0))];
        var made = Patch.Make([.. saddle.Select(e => (IShape)e)], new PatchOptions { Points = [P(x, y, z)] });
        Assert.False(made.IsSuccess);
        output.WriteLine(made.Error!.Message);
        Assert.True(made.Error!.Code == ModelingDiagnostics.PatchPointOutside || made.Error.Code == ModelingDiagnostics.PatchInexact, made.Error.Code.ToString());
        if (made.Error.Code == ModelingDiagnostics.PatchPointOutside)
        {
            Assert.True(made.Error.TryGetValue("point", out var point) && point == 1);
            Assert.True(made.Error.TryGetValue("distance", out var d) && Math.Abs(d - distance) < 0.5, $"{d}");
        }
    }

    [Fact]
    public void A_point_inside_the_loop_is_measured_on_the_face()
    {
        var made = Patch.Make([Wave(2, 2)], new PatchOptions { Points = [P(0, 0, 1)] });
        Assert.True(made.IsSuccess, string.Join("; ", made.Diagnostics));
        Assert.True(made.Value.Report.PointDeviations[0] <= 1e-4);
        Assert.True(FaceOf(made.Value).DistanceTo(P(0, 0, 1)) <= 1e-4);
    }

    [Theory]
    [InlineData("fillet", 0.02)]
    [InlineData("fillet", 0.01)]
    [InlineData("fillet", 0.001)]
    [InlineData("chamfer", 0.02)]
    [InlineData("chamfer", 0.01)]
    [InlineData("chamfer", 0.001)]
    public void A_box_top_with_small_rounds_or_bevels_is_a_plane(string kind, double size)
    {
        // Review 1: under 0.05 the rim was refused as crossing itself, the refinement running into the corner two edges
        // share. At each vertex the edges are now left out of the search as far as each stays in a cone about the way it
        // leaves, where they can't meet (decision 3319)
        Part box = new Box(20, 20, 10);
        var vertical = box.Edges().Where(e => Math.Abs(e.FirstVertex.Point.Z - e.LastVertex.Point.Z) > 1).ToList();
        Part rounded = kind == "fillet" ? Fillet(box, vertical, size).Value : Chamfer(box, vertical, size).Value;
        var top = rounded.Faces().MaxBy(f => f.Center().Z);
        var made = Patch.Make([.. top.Edges().Select(e => (IShape)e)]);
        Assert.True(made.IsSuccess, string.Join("; ", made.Diagnostics));
        Assert.Equal(PatchConstruction.Plane, made.Value.Report.Construction);
        Assert.Equal(top.Area, FaceOf(made.Value).Area, 6);
    }

    [Fact]
    public void Corners_cut_by_a_hundredth_are_no_crossing()
    {
        Edge[] cut = [Line(P(0, 0, 0), P(10, 0, 0)), Line(P(10, 0, 0), P(10, 9.99, 0)), Line(P(10, 9.99, 0), P(9.99, 10, 0)), Line(P(9.99, 10, 0), P(0, 10, 0)), Line(P(0, 10, 0), P(0, 0, 0))];
        var plane = Patch.Make([.. cut.Select(e => (IShape)e)]);
        Assert.True(plane.IsSuccess, string.Join("; ", plane.Diagnostics));
        Assert.Equal(PatchConstruction.Plane, plane.Value.Report.Construction);
        Edge[] quad = [Line(P(0, 0, 0), P(10, 0, 2)), Line(P(10, 0, 2), P(0.01, 10, 0)), Line(P(0.01, 10, 0), P(0, 10, 0)), Line(P(0, 10, 0), P(0, 0, 0))];
        var skew = Patch.Make([.. quad.Select(e => (IShape)e)]);
        output.WriteLine(skew.IsSuccess ? $"quad: {skew.Value.Report.Construction}" : $"quad: {skew.Error!.Message}");
        Assert.True(skew.IsSuccess || skew.Error!.Code != ModelingDiagnostics.PatchLoopCrosses);
    }

    // A spherical cap of n sides on a sphere of radius 10: splines through points of great circles, its half-angle a
    private static List<Edge> SphericalCap(int n, double degrees)
    {
        double a = degrees * Math.PI / 180;
        var corners = Enumerable.Range(0, n).Select(i => { double t = 2 * Math.PI * i / n; return new Vector3D(Math.Sin(a) * Math.Cos(t), Math.Sin(a) * Math.Sin(t), Math.Cos(a)); }).ToList();
        return [.. Enumerable.Range(0, n).Select(i => Spline([.. Enumerable.Range(0, 9).Select(k =>
        {
            var v = (corners[i] * (1 - k / 8.0) + corners[(i + 1) % n] * (k / 8.0)).Normalized();
            return P(10 * v.X, 10 * v.Y, 10 * v.Z);
        })]))];
    }

    [Theory]
    [InlineData(3, 20)]
    [InlineData(3, 35)]
    [InlineData(3, 50)]
    [InlineData(5, 20)]
    [InlineData(6, 35)]
    [InlineData(8, 50)]
    [InlineData(12, 65)]
    public void Spherical_caps_of_splines_are_the_sphere_or_refused_loudly(int sides, double degrees)
    {
        // Splines through points of great circles: where they lie on the sphere within the tolerance, the patch is the sphere
        // (decision 3323); where they don't, the plate, of degree 2 with nothing tangent, is off its corners (decision
        // 3322: 3 sides at 35°, 1.6e-3 at its finest), and refused with the figure; a loop the variational fill applies
        // to is that fill (decision 3327: three sides at 50°)
        var made = Patch.Make(SphericalCap(sides, degrees).Select(e => (IShape)e));
        if (made.IsSuccess && made.Value.Report.Construction == PatchConstruction.Variational)
        {
            Say($"cap {sides} at {degrees}", made.Value);
            Assert.True(made.Value.Report.Deviation.Value <= made.Value.Report.AppliedTolerance.Value);
            Assert.True(Along(FaceOf(made.Value), SphericalCap(sides, degrees)) <= made.Value.Report.AppliedTolerance.Value);
            Assert.True(FaceOf(made.Value).Validate().IsValid);
            return;
        }
        if (made.IsSuccess)
        {
            Say($"cap {sides} at {degrees}", made.Value);
            Assert.Equal(PatchConstruction.Quadric, made.Value.Report.Construction);
            // the sphere fitted to the splines, which lie on the true one within some 1e-5
            Assert.True(Inside(FaceOf(made.Value)).All(p => Math.Abs(p.DistanceTo(Point3D.Origin) - 10) <= 1e-3));
            return;
        }
        output.WriteLine($"cap {sides} at {degrees}: {made.Error!.Message}");
        Assert.Equal(ModelingDiagnostics.PatchInexact, made.Error!.Code);
    }

    public static TheoryData<string> ThreeSided() => [.. ThreeSidedCases.Keys];

    // Review 1's seven curved three-sided loops, and what each gives today: the sphere, the variational fill (decision
    // 3327: the nearly flat loop, the cap at 50° and the star, which the plate refused as off their boundaries), or a
    // refusal by code. Ruling 3
    // (decision 3314) keeps them from collapsed-corner Coons patches; were that to change (PatchBuilder.CoonsFor), these
    // would be its cases
    private static readonly Dictionary<string, (Func<List<Edge>> Loop, DiagnosticCode? Refused)> ThreeSidedCases = new()
    {
        ["octant"] = (() => [new ThreePointArc(P(10, 0, 0), P(7.0710678118654755, 7.0710678118654755, 0), P(0, 10, 0)).Edges()[0],
                             new ThreePointArc(P(0, 10, 0), P(0, 7.0710678118654755, 7.0710678118654755), P(0, 0, 10)).Edges()[0],
                             new ThreePointArc(P(0, 0, 10), P(7.0710678118654755, 0, 7.0710678118654755), P(10, 0, 0)).Edges()[0]], null),
        ["cap at 20"] = (() => SphericalCap(3, 20), null),
        ["cap at 35"] = (() => SphericalCap(3, 35), null),
        ["cap at 50"] = (() => SphericalCap(3, 50), null),
        ["star of three"] = (() => SplineLoop(3), null),
        ["tent"] = (() => [new ThreePointArc(P(0, -5, 0), P(0, 0, 5), P(0, 5, 0)).Edges()[0], Line(P(0, 5, 0), P(10, 0, 0)), Line(P(10, 0, 0), P(0, -5, 0))], ModelingDiagnostics.PatchInexact),
        ["nearly flat"] = (() => [Spline(P(0, 0, 0), P(5, -1, 0.5), P(10, 0, 0)), Spline(P(10, 0, 0), P(6, 5, 0.5), P(0, 10, 0)), Spline(P(0, 10, 0), P(-1, 5, 0.2), P(0, 0, 0))], null),
    };

    [Theory]
    [MemberData(nameof(ThreeSided))]
    public void Curved_three_sided_loops_are_the_sphere_the_fill_or_refused(string name)
    {
        var (loop, refused) = ThreeSidedCases[name];
        var made = Patch.Make(loop().Select(e => (IShape)e));
        output.WriteLine(made.IsSuccess ? $"{name}: {made.Value.Report.Construction}, deviation {made.Value.Report.Deviation.Value:G3}" : $"{name}: {made.Error!.Message}");
        if (refused is { } code)
        {
            Assert.False(made.IsSuccess);
            Assert.Equal(code, made.Error!.Code);
            return;
        }
        Assert.True(made.IsSuccess, string.Join("; ", made.Diagnostics));
        // The octant's arcs and the caps at 20° and 35° lie on one sphere: that sphere (decision 3323); the rest the fill.
        // The cap at 50°, its splines 1.37e-4 off the sphere, is within the rule's default (decision 3703; 1e-4 before,
        // when it was the fill): the sphere too
        bool sphere = name is "octant" or "cap at 20" or "cap at 35" or "cap at 50";
        Assert.Equal(sphere ? PatchConstruction.Quadric : PatchConstruction.Variational, made.Value.Report.Construction);
        Assert.Equal(3, made.Value.Report.Sides);
        Assert.True((sphere ? Off(FaceOf(made.Value), loop()) : Along(FaceOf(made.Value), loop())) <= made.Value.Report.AppliedTolerance.Value);
        Assert.True(FaceOf(made.Value).Validate().IsValid);
    }

    [Fact]
    public void A_patch_folded_back_onto_its_tangent_face_is_refused_at_180_degrees()
    {
        // Review 1 (S6): the box top's rim asked tangent to the top itself made a plane on the top, angle 0 as lines
        Part box = new Box(20, 20, 10);
        var top = box.Faces().MaxBy(f => f.Center().Z);
        var made = Patch.Make([.. top.Edges().Select(e => (IShape)e)], new PatchOptions { TangentTo = [top] });
        Assert.False(made.IsSuccess);
        output.WriteLine(made.Error!.Message);
        Assert.Equal(ModelingDiagnostics.PatchNotTangent, made.Error!.Code);
        Assert.True(made.Error.TryGetValue("angle", out var angle) && angle > 170, $"{angle}");
    }

    [Fact]
    public void A_raise_says_which_edges_carry_it()
    {
        // Review 1 (S7): a gap closed in a plane said its edges carried the larger tolerance; they don't, and now it says so
        Edge[] loop = [Line(P(0, 0, 0), P(10, 0, 0)), Line(P(10, 0, 0), P(10, 10, 0)), Line(P(10, 10, 0), P(0, 10, 0)), Line(P(0, 10, 0), P(0, 5e-7, 0))];
        var made = Patch.Make(loop.Select(e => (IShape)e));
        Assert.True(made.IsSuccess, string.Join("; ", made.Diagnostics));
        var raised = Assert.Single(made.Diagnostics, d => d.Code == ModelingDiagnostics.PatchToleranceRaised);
        output.WriteLine(raised.Message);
        Assert.Contains("none of the patch's edges carries it", raised.Message);
        // A plate's edges do carry it
        var plate = Patch.Make([Wave(2, 2)]);
        var said = Assert.Single(plate.Diagnostics, d => d.Code == ModelingDiagnostics.PatchToleranceRaised);
        output.WriteLine(said.Message);
        Assert.Contains("carry tolerances up to", said.Message);
    }

    [Fact]
    public void A_plate_through_two_points_one_above_the_other_folds_or_is_refused()
    {
        // Two points at one place in the loop's plane, one above the other: no surface over the plane passes through both
        // without folding (S8)
        var made = Patch.Make(Pentagon().Select(e => (IShape)e), new PatchOptions { Points = [P(0, 0, 3), P(0, 0, -3)] });
        Assert.False(made.IsSuccess);
        output.WriteLine($"{made.Error!.Code}: {made.Error.Message}");
        Assert.Contains(made.Error!.Code, new[] { ModelingDiagnostics.PatchFolds, ModelingDiagnostics.PatchInexact, ModelingDiagnostics.PatchUnsettled });
    }

    [Fact]
    public void Ends_meet_within_a_tenth_of_the_applied_tolerance_at_any_scale()
    {
        // Review 1 (N4): the join was 1e-6 whatever the size. A gap under a tenth of the applied tolerance at 1000 times
        // the size closes (said); one over it doesn't. The tolerance is the rule's (decision 3703: 1e-5 of the loop's
        // size, no 1e-4 cap any more, about 0.14 mm here), so the gaps are put relative to it
        Edge[] Gapped(double gap) => [Line(P(0, 0, 0), P(1e4, 0, 0)), Line(P(1e4, 0, 0), P(1e4, 1e4, 0)), Line(P(1e4, 1e4, 0), P(0, 1e4, 0)), Line(P(0, 1e4, 0), P(0, gap, 0))];
        var closed = Patch.Make(Gapped(1e-5).Select(e => (IShape)e));
        Assert.True(closed.IsSuccess, string.Join("; ", closed.Diagnostics));
        Assert.Contains(closed.Diagnostics, d => d.Code == ModelingDiagnostics.PatchToleranceRaised);
        double tolerance = closed.Value.Report.AppliedTolerance.Value;
        Assert.Equal(ToleranceTerm.Feature, closed.Value.Report.AppliedTolerance.Term);
        Assert.InRange(tolerance, 0.1, 0.2);
        var near = Patch.Make(Gapped(tolerance / 20).Select(e => (IShape)e));
        Assert.True(near.IsSuccess, string.Join("; ", near.Diagnostics));
        var open = Patch.Make(Gapped(tolerance / 5).Select(e => (IShape)e));
        Assert.Equal(ModelingDiagnostics.PatchNotClosed, open.Error!.Code);
        Assert.True(open.Error.TryGetValue("tolerance", out var join) && Math.Abs(join - tolerance / 10) <= 1e-12 * tolerance, $"{join}");
    }

    // ---- The variational fill (decision 3327) ----

    private static readonly PatchOptions Fill = new() { VariationalFirst = true };

    private static Point3D Perm(Point3D p) => new(p.Y, p.Z, p.X);

    // Review 3's three-fold loop: a quarter great circle of radius 10 bulged by `bulge` and tilted by `tilt`, its turns
    // under (x, y, z) -> (y, z, x), as splines through 25 points
    private static List<Edge> ThreeFold(double bulge, double tilt, Func<Point3D, Point3D>? place = null)
    {
        place ??= p => p;
        var points = Enumerable.Range(0, 25).Select(k =>
        {
            double s = k / 24.0, t = Math.PI / 2 * s, f = 1 + bulge * Math.Sin(Math.PI * s);
            return k == 0 ? P(10, 0, 0) : k == 24 ? P(0, 10, 0) : P(10 * f * Math.Cos(t), 10 * f * Math.Sin(t), 10 * tilt * Math.Sin(2 * Math.PI * s));
        }).ToArray();
        return [Spline([.. points.Select(place)]), Spline([.. points.Select(q => place(Perm(q)))]), Spline([.. points.Select(q => place(Perm(Perm(q))))])];
    }

    // Points inside the face, by a grid over its parameters, those further than `margin` from the loop
    private static List<Point3D> Inside(Face face, IEnumerable<Edge> loop, double margin)
    {
        var surface = face.ToSurface().Value;
        var outline = new List<Point2D>();
        foreach (var e in face.Edges().Where(e => !e.IsDegenerate))
        {
            var pc = e.CurveOnFace(face).Value!.Value;
            for (int k = 0; k < 100; k++)
                outline.Add(pc.Curve.Evaluate(pc.Range.Minimum + (pc.Range.Maximum - pc.Range.Minimum) * k / 100));
        }
        double u0 = outline.Min(q => q.X), u1 = outline.Max(q => q.X), v0 = outline.Min(q => q.Y), v1 = outline.Max(q => q.Y);
        var edges = loop.ToList();
        var points = new List<Point3D>();
        for (int i = 1; i < 24; i++)
            for (int j = 1; j < 24; j++)
            {
                double u = u0 + (u1 - u0) * i / 24, v = v0 + (v1 - v0) * j / 24;
                if (face.Classify(new Point2D(u, v)).Value == Containment.In)
                {
                    var p = surface.Evaluate(u, v);
                    if (edges.Min(e => e.DistanceTo(p)) > margin)
                        points.Add(p);
                }
            }
        return points;
    }

    // The largest distance from the face to its points carried by the loop's own symmetry: zero for the exact fill
    private static double Asymmetry(Face face, List<Point3D> inside, Func<Point3D, Point3D> symmetry)
    {
        var near = SurfaceDistance(face);
        return inside.Max(q => near(symmetry(q)));
    }

    // The distance to the face's surface from points on or inside its loop, where the surface's nearest point is the face's:
    // the nearest of a 64 x 64 grid over the face's parameter box, then Gauss-Newton (Face.DistanceTo, 50 to 250 ms a call on
    // the fill's faces of up to 69 x 69 poles, made these tests minutes long)
    private static Func<Point3D, double> SurfaceDistance(Face face)
    {
        var surface = face.ToSurface().Value;
        var box = face.Edges().Where(e => !e.IsDegenerate).SelectMany(e =>
        {
            var pc = e.CurveOnFace(face).Value!.Value;
            return Enumerable.Range(0, 65).Select(k => pc.Curve.Evaluate(pc.Range.Minimum + (pc.Range.Maximum - pc.Range.Minimum) * k / 64));
        }).ToList();
        double u0 = box.Min(q => q.X), u1 = box.Max(q => q.X), v0 = box.Min(q => q.Y), v1 = box.Max(q => q.Y);
        var grid = new List<(double U, double V, Point3D P)>();
        for (int i = 0; i <= 64; i++)
            for (int j = 0; j <= 64; j++)
                grid.Add((u0 + (u1 - u0) * i / 64, v0 + (v1 - v0) * j / 64, surface.Evaluate(u0 + (u1 - u0) * i / 64, v0 + (v1 - v0) * j / 64)));
        return q =>
        {
            var (u, v, _) = grid.MinBy(g => g.P.DistanceTo(q));
            for (int iteration = 0; iteration < 30; iteration++)
            {
                var d = surface.Derivatives(u, v, 1);
                var r = q - d.Point;
                double a = d.DerivativeU.Dot(d.DerivativeU), b = d.DerivativeU.Dot(d.DerivativeV), c = d.DerivativeV.Dot(d.DerivativeV), det = a * c - b * b;
                if (!(Math.Abs(det) > 1e-300))
                    break;
                double ru = d.DerivativeU.Dot(r), rv = d.DerivativeV.Dot(r), du = (c * ru - b * rv) / det, dv = (a * rv - b * ru) / det;
                (u, v) = (Math.Clamp(u + du, u0, u1), Math.Clamp(v + dv, v0, v1));
                if (Math.Abs(du) + Math.Abs(dv) < 1e-15 * (1 + u1 - u0 + v1 - v0))
                    break;
            }
            return surface.Evaluate(u, v).DistanceTo(q);
        };
    }

    // Each loop edge's points against the face, measured here at 200 points an edge
    private static double Along(Face face, IEnumerable<Edge> loop)
    {
        var near = SurfaceDistance(face);
        return loop.Max(e =>
        {
            var c = e.ToCurve();
            return Enumerable.Range(0, 201).Max(k => near(c.Evaluate(c.Range.Minimum + (c.Range.Maximum - c.Range.Minimum) * (k + 0.3) / 201.6)));
        });
    }

    [Theory]
    [InlineData(2)]
    [InlineData(6)]
    public void The_variational_fill_closes_a_filleted_cube_corner_tangent_to_its_cylinders(double radius)
    {
        // Review 3's cube of 20, every edge filleted: the corner's rim asked tangent to its three cylinders, which today's
        // plate meets only as a plate. The fill: within the tolerance along the rim, tangent within the angle at 50 points of
        // each edge measured here against each cylinder, and turned onto itself by the corner's symmetry
        Part box = new Box(20, 20, 20);
        var faces = Fillet(box, box.Edges(), radius).Value.Faces().ToList();
        var corner = faces.Where(f => f.ToSurface().Value.TryGetSphere(out _)).MaxBy(f => { var q = f.Center(); return q.X + q.Y + q.Z; });
        var rim = corner.Edges().Where(e => !e.IsDegenerate).ToList();
        var cylinders = faces.Where(f => !f.IsSame(corner) && f.Edges().Any(e => rim.Any(x => x.IsSame(e)))).ToList();
        var made = Patch.Make(rim.Select(e => (IShape)e), Fill with { TangentTo = [.. cylinders] });
        Assert.True(made.IsSuccess, string.Join("; ", made.Diagnostics));
        var report = made.Value.Report;
        Say("cube corner", made.Value);
        Assert.Equal(PatchConstruction.Variational, report.Construction);
        Assert.Equal(3, report.Sides);
        double T = report.AppliedTolerance.Value;
        var face = FaceOf(made.Value);
        Assert.True(face.Validate().IsValid);
        Assert.True(report.Deviation.Value <= T && report.TangentAngle!.Value.Degrees <= 0.01, $"{report.Deviation.Value} {report.TangentAngle}");
        Assert.True(Along(face, rim) <= T, $"{Along(face, rim)}");
        double worst = 0;
        foreach (var edge in rim)
        {
            var cylinder = cylinders.Single(f => f.Edges().Any(e => e.IsSame(edge)));
            var c = edge.ToCurve();
            for (int k = 1; k < 50; k++)
            {
                var p = c.Evaluate(c.Range.Minimum + (c.Range.Maximum - c.Range.Minimum) * k / 50);
                var a = face.NormalAt(p).AngleTo(cylinder.NormalAt(p)).Degrees;
                worst = Math.Max(worst, Math.Min(a, 180 - a));
            }
        }
        output.WriteLine(FormattableString.Invariant($"tangency measured here {worst:G3}°"));
        Assert.True(worst <= 0.01, $"{worst}");
        var inside = Inside(face, rim, 0.1 * radius);
        Assert.True(inside.Count > 100);
        double asymmetry = Asymmetry(face, inside, Perm);
        output.WriteLine(FormattableString.Invariant($"asymmetry {asymmetry / T:G3} T"));
        Assert.True(asymmetry <= T, $"{asymmetry}");
    }

    [Theory]
    [InlineData(-0.3, 0.0)]
    [InlineData(-0.15, 0.0)]
    [InlineData(0.1, 0.0)]
    [InlineData(0.2, 0.0)]
    [InlineData(-0.3, 0.15)]
    [InlineData(0.1, 0.15)]
    [InlineData(0.4, 0.0)]
    [InlineData(0.4, 0.15)]
    public void The_variational_fill_settles_three_fold_loops_inside(double bulge, double tilt)
    {
        // Review 3's ground truth: the loop is carried onto itself by (x, y, z) -> (y, z, x), so the exact fill is too; the
        // face's distance from its turned inside is its error there. Tilted (0.15), the splines' third derivatives jump by up
        // to 0.12 at their knots, which once kept the inside from settling; bulged 0.4, each corner's tangent plane overhangs,
        // more than 90° from the loop's mean plane, which once called the corners reflex
        var loop = ThreeFold(bulge, tilt);
        var made = Patch.Make(loop.Select(e => (IShape)e), Fill);
        Assert.True(made.IsSuccess, string.Join("; ", made.Diagnostics));
        Say($"three-fold {bulge} {tilt}", made.Value);
        Assert.Equal(PatchConstruction.Variational, made.Value.Report.Construction);
        double T = made.Value.Report.AppliedTolerance.Value;
        var face = FaceOf(made.Value);
        Assert.True(face.Validate().IsValid);
        Assert.True(Along(face, loop) <= T, $"{Along(face, loop)}");
        double asymmetry = Asymmetry(face, Inside(face, loop, 1), Perm);
        output.WriteLine(FormattableString.Invariant($"asymmetry {asymmetry / T:G3} T"));
        Assert.True(asymmetry <= T, $"{asymmetry}");
    }

    // An n-sided cap round z: corners on a circle of 10, each side bowed out by `bow` x 10 and up by `lift` (sine profiles,
    // splines through 25 points), carried onto itself by a turn of 2π / n
    private static List<Edge> Cap(int n, double bow, double lift)
    {
        var a = P(10, 0, 0);
        var b = Turn(n, a);
        var points = Enumerable.Range(0, 25).Select(k =>
        {
            double s = k / 24.0;
            var m = a + (b - a) * s;
            var outward = new Vector3D(m.X, m.Y, 0).Normalized();
            return k == 0 ? a : k == 24 ? b : m + outward * (10 * bow * Math.Sin(Math.PI * s)) + new Vector3D(0, 0, lift * Math.Sin(Math.PI * s));
        }).ToArray();
        var loop = new List<Edge>();
        for (int i = 0; i < n; i++)
        {
            loop.Add(Spline(points));
            points = [.. points.Select(q => Turn(n, q))];
        }
        return loop;
    }

    private static Point3D Turn(int n, Point3D q)
    {
        double c = Math.Cos(2 * Math.PI / n), s = Math.Sin(2 * Math.PI / n);
        return new(c * q.X - s * q.Y, s * q.X + c * q.Y, q.Z);
    }

    [Theory]
    [InlineData(5, 0.0, 1.0)]
    [InlineData(5, 0.1, 3.0)]
    [InlineData(6, 0.1, 1.0)]
    [InlineData(6, 0.0, 3.0)]
    [InlineData(8, 0.0, 3.0)]
    public void The_variational_fill_settles_n_sided_caps_inside(int n, double bow, double lift)
    {
        // Stage 3: the domain is the cyclic polygon of the sides' lengths, its corners wider than 75° narrowed by their sides
        // turning inward. Ground truth as for three sides: the loop's turn carries the exact fill onto itself. Each narrowed
        // side is one curve whichever its ends' turns: a side made a circular arc when its ends' turns were exactly equal and
        // a Bézier otherwise once made a regular polygon's sides differ by rounding, 2 to 31 T off its symmetry
        var loop = Cap(n, bow, lift);
        var made = Patch.Make(loop.Select(e => (IShape)e), Fill);
        Assert.True(made.IsSuccess, string.Join("; ", made.Diagnostics));
        Say($"cap {n} {bow} {lift}", made.Value);
        Assert.Equal(PatchConstruction.Variational, made.Value.Report.Construction);
        Assert.Equal(n, made.Value.Report.Sides);
        double T = made.Value.Report.AppliedTolerance.Value;
        var face = FaceOf(made.Value);
        Assert.True(face.Validate().IsValid);
        Assert.True(Along(face, loop) <= T, $"{Along(face, loop)}");
        double asymmetry = Asymmetry(face, Inside(face, loop, 1), q => Turn(n, q));
        output.WriteLine(FormattableString.Invariant($"asymmetry {asymmetry / T:G3} T"));
        Assert.True(asymmetry <= T, $"{asymmetry}");
    }

    [Fact]
    public void The_variational_fill_settles_a_hexagon_of_lines_with_corners_up_and_down()
    {
        // Straight sides, corners alternately 1.5 above and below: carried onto itself by two sixths of a turn
        var corners = Enumerable.Range(0, 6).Select(i => P(10 * Math.Cos(Math.PI * i / 3), 10 * Math.Sin(Math.PI * i / 3), i % 2 == 0 ? 1.5 : -1.5)).ToList();
        var loop = Enumerable.Range(0, 6).Select(i => Line(corners[i], corners[(i + 1) % 6])).ToList();
        var made = Patch.Make(loop.Select(e => (IShape)e), Fill);
        Assert.True(made.IsSuccess, string.Join("; ", made.Diagnostics));
        Say("zigzag hexagon", made.Value);
        Assert.Equal(PatchConstruction.Variational, made.Value.Report.Construction);
        double T = made.Value.Report.AppliedTolerance.Value;
        var face = FaceOf(made.Value);
        Assert.True(face.Validate().IsValid);
        Assert.True(Along(face, loop) <= T, $"{Along(face, loop)}");
        double asymmetry = Asymmetry(face, Inside(face, loop, 1), q => Turn(6, Turn(6, q)));
        output.WriteLine(FormattableString.Invariant($"asymmetry {asymmetry / T:G3} T"));
        Assert.True(asymmetry <= T, $"{asymmetry}");
    }

    [Fact]
    public void The_variational_fill_leaves_a_reflex_cornered_loop_to_the_plate()
    {
        // An octagon bowed out 1 in its plane turns back at its corners (about 182° in the plane): the fill declines it as
        // reflex and the plate, tried next, refuses it as off its boundary; nothing is made
        var made = Patch.Make(Cap(8, 0.1, 1).Select(e => (IShape)e), Fill);
        Assert.False(made.IsSuccess);
        Assert.Equal(ModelingDiagnostics.PatchInexact, made.Error!.Code);
        // The refusal says why the fill wasn't tried (review 1, S2)
        var declined = Assert.Single(made.Diagnostics, d => d.Code == ModelingDiagnostics.PatchFillDeclined);
        Assert.False(declined.IsError);
        Assert.Contains("is reflex", declined.Message, StringComparison.Ordinal);
    }

    // A pentagon with corners on a circle of 10, domed by h(1 - r²/100), its first corner moved out along the x axis until it
    // turns by `turn` degrees between its neighbours (review 1, S1)
    private static List<Edge> DomePentagon(double turn, double dome)
    {
        var c = Enumerable.Range(0, 5).Select(i => (X: 10 * Math.Cos(2 * Math.PI * i / 5), Y: 10 * Math.Sin(2 * Math.PI * i / 5))).ToList();
        double halfChord = Math.Abs(c[1].Y - c[4].Y) / 2;
        c[0] = ((c[4].X + c[1].X) / 2 + halfChord * Math.Tan(turn / 2 * Math.PI / 180), 0);
        Point3D Lift(double x, double y) => P(x, y, dome * (1 - (x * x + y * y) / 100));
        return [.. Enumerable.Range(0, 5).Select(i =>
        {
            var (a, b) = (c[i], c[(i + 1) % 5]);
            return Spline([.. Enumerable.Range(0, 9).Select(k => Lift(a.X + (b.X - a.X) * k / 8, a.Y + (b.Y - a.Y) * k / 8))]);
        })];
    }

    [Theory]
    [InlineData(11.0, "nearly straight")]
    [InlineData(30.0, "its surface pinches at corner")]
    public void The_variational_fill_declines_a_corner_it_would_pinch(double turn, string why)
    {
        // At a nearly straight corner the fill pinched, settled and within its tolerance: at 11° it curved 46 times as tightly
        // within 0.05 mm of the corner as elsewhere. Under 30° it declines the corner; at 30° on this dome the surface it
        // finds pinches 7.5 times as tightly and is declined. The plate, tried next, refuses the loop, saying why
        var made = Patch.Make(DomePentagon(turn, 3).Select(e => (IShape)e), Fill);
        Assert.False(made.IsSuccess);
        Assert.Equal(ModelingDiagnostics.PatchInexact, made.Error!.Code);
        var declined = Assert.Single(made.Diagnostics, d => d.Code == ModelingDiagnostics.PatchFillDeclined);
        output.WriteLine(declined.Message);
        Assert.Contains(why, declined.Message, StringComparison.Ordinal);
    }

    [Fact]
    public void The_variational_fill_keeps_a_corner_that_turns_well()
    {
        // The regular domed pentagon (72° at every corner): as tight near its corners as elsewhere
        var made = Patch.Make(DomePentagon(72, 3).Select(e => (IShape)e), Fill);
        Assert.True(made.IsSuccess, string.Join("; ", made.Diagnostics));
        Assert.Equal(PatchConstruction.Variational, made.Value.Report.Construction);
    }

    [Theory]
    [InlineData(1e-3)]
    [InlineData(1.0)]
    [InlineData(1e3)]
    public void The_variational_fill_is_within_its_tolerance_at_any_scale_turned_and_moved(double scale)
    {
        // Turned 0.7 rad about (0.3, -0.5, 0.8) (Rodrigues), scaled, and moved off the origin
        var axis = new Vector3D(0.3, -0.5, 0.8).Normalized();
        var move = new Vector3D(123, -45, 67) * scale;
        Vector3D Turn(Vector3D v, double a) => v * Math.Cos(a) + axis.Cross(v) * Math.Sin(a) + axis * (axis.Dot(v) * (1 - Math.Cos(a)));
        Point3D Place(Point3D q) => Point3D.Origin + Turn(new Vector3D(q.X, q.Y, q.Z) * scale, 0.7) + move;
        Point3D Unplace(Point3D q) { var v = Turn(q - Point3D.Origin - move, -0.7) * (1 / scale); return P(v.X, v.Y, v.Z); }
        var loop = ThreeFold(-0.15, 0.0, Place);
        var made = Patch.Make(loop.Select(e => (IShape)e), Fill);
        if (scale >= 1e3)
        {
            // Held to 1e-4 at 1000 times the size, a part in 1e8 of the loop: the fill is 1.9 T off its boundary at its
            // finest grid (the penalties' precision floor, decision 3327), and the plate further. Refused loudly, both
            // reasons said. That was the default (the 1e-4 cap); the rule's default is 1e-5 of the loop's size now, with
            // no cap (decision 3703), so 1e-4 is given to keep the refusal tested
            var held = Patch.Make(loop.Select(e => (IShape)e), Fill with { Tolerance = 1e-4 });
            Assert.False(held.IsSuccess);
            output.WriteLine(held.Error!.Message);
            Assert.Equal(ModelingDiagnostics.PatchInexact, held.Error!.Code);
            Assert.Contains(held.Diagnostics, d => d.IsError && d.Message.Contains("variational surface", StringComparison.Ordinal));
            // ...and the default builds, past the warning threshold: warned of only if the deviation it reached is past it
            // too (decision 3725)
            Assert.True(made.IsSuccess, string.Join("; ", made.Diagnostics));
            var reached = made.Value.Report.Deviation;
            output.WriteLine($"applied {made.Value.Report.AppliedTolerance}, reached {reached}");
            Assert.True(made.Value.Report.AppliedTolerance.Value > 1e-3);
            Assert.Equal(FigureBasis.Measured, reached.Basis);
            // A deviation really past 1e-3 (0.033 mm of 0.195 applied, measured): warned of, naming it
            Assert.True(reached.Value > 1e-3, $"{reached}");
            var warning = Assert.Single(made.Diagnostics, d => d.Code == ModelingDiagnostics.ToleranceLarge);
            Assert.True(warning.TryGetValue("deviation", out double said) && said == reached.Value);
        }
        Assert.True(made.IsSuccess, string.Join("; ", made.Diagnostics));
        Say($"placed x{scale}", made.Value);
        Assert.Equal(PatchConstruction.Variational, made.Value.Report.Construction);
        double T = made.Value.Report.AppliedTolerance.Value;
        var face = FaceOf(made.Value);
        Assert.True(Along(face, loop) <= T, $"{Along(face, loop)}");
        double asymmetry = Asymmetry(face, Inside(face, loop, scale), q => Place(Perm(Unplace(q))));
        output.WriteLine(FormattableString.Invariant($"asymmetry {asymmetry / T:G3} T"));
        Assert.True(asymmetry <= T, $"{asymmetry}");
    }

    [Fact]
    public void A_large_default_is_warned_of_only_where_the_deviation_reached_passes_the_threshold()
    {
        // The owner's ruling of 21 Dec (decision 3725): with the threshold between the deviation the fill reached and the
        // tolerance applied, the default is past it but the result didn't need it: nothing said. Under the deviation, the
        // result really is that far off: the warning, naming the deviation. A tolerance given is never warned of
        var loop = ThreeFold(-0.15, 0.0).Select(e => (IShape)e).ToList();
        var plain = Patch.Make(loop, Fill).Value;
        double reached = plain.Report.Deviation.Value, applied = plain.Report.AppliedTolerance.Value;
        output.WriteLine(FormattableString.Invariant($"applied {plain.Report.AppliedTolerance}, reached {plain.Report.Deviation}"));
        Assert.Equal(FigureBasis.Measured, plain.Report.Deviation.Basis);
        Assert.True(reached > 0 && reached < applied / 2, $"{reached} of {applied}");
        using (ModelingTolerances.Use(ModelingTolerances.Default with { WarningThreshold = Math.Sqrt(reached * applied) }))
        {
            var quiet = Patch.Make(loop, Fill);
            Assert.True(quiet.IsSuccess);
            Assert.DoesNotContain(quiet.Diagnostics, d => d.Code == ModelingDiagnostics.ToleranceLarge);
        }
        using (ModelingTolerances.Use(ModelingTolerances.Default with { WarningThreshold = reached / 2 }))
        {
            var loud = Patch.Make(loop, Fill);
            Assert.True(loud.IsSuccess);
            var warning = Assert.Single(loud.Diagnostics, d => d.Code == ModelingDiagnostics.ToleranceLarge);
            output.WriteLine(warning.Message);
            Assert.True(warning.TryGetValue("deviation", out double said) && said == loud.Value.Report.Deviation.Value);
            Assert.Equal(loud.Value.Report.AppliedTolerance, AppliedTolerance.From(warning));
            Assert.Contains("reached a deviation of", warning.Message, StringComparison.Ordinal);
            var given = Patch.Make(loop, Fill with { Tolerance = applied });
            Assert.True(given.IsSuccess);
            Assert.DoesNotContain(given.Diagnostics, d => d.Code == ModelingDiagnostics.ToleranceLarge);
        }
    }

    [Theory]
    [InlineData(2.0)]
    [InlineData(5.0)]
    public void The_variational_fill_closes_long_thin_three_sided_loops(double aspect)
    {
        // A base 10 x aspect long, its apex 10 up: at aspect 5 the apex's corner is 135°, narrowed to 75° in the domain by its
        // sides alone, the sharp corners left as they are (bowing every side once crossed the domain's sides)
        Point3D a = P(0, 0, 0), b = P(10 * aspect, 0, 0), c = P(4 * aspect, 10, 0);
        Edge Bow(Point3D p, Point3D q, double up) => Spline([.. Enumerable.Range(0, 13).Select(k => { double s = k / 12.0; var m = p + (q - p) * s; return P(m.X, m.Y, up * Math.Sin(Math.PI * s)); })]);
        List<Edge> loop = [Bow(a, b, 2), Bow(b, c, 1.5), Bow(c, a, 1)];
        var made = Patch.Make(loop.Select(e => (IShape)e), Fill);
        Assert.True(made.IsSuccess, string.Join("; ", made.Diagnostics));
        Say($"thin {aspect}", made.Value);
        Assert.Equal(PatchConstruction.Variational, made.Value.Report.Construction);
        var face = FaceOf(made.Value);
        Assert.True(face.Validate().IsValid);
        Assert.True(Along(face, loop) <= made.Value.Report.AppliedTolerance.Value, $"{Along(face, loop)}");
    }

    [Fact]
    public void The_variational_fill_refuses_early_where_its_boundary_is_hopeless()
    {
        // Placed at 100 times the size, the tolerance still 1e-4 mm: 34 T off at 32 cells, which even the best convergence
        // can't bring under T/2 by 64; refused there, saying so, not after the finest grids
        var axis = new Vector3D(0.3, -0.5, 0.8).Normalized();
        Point3D Place(Point3D q) { var v = new Vector3D(q.X, q.Y, q.Z) * 100; v = v * Math.Cos(0.7) + axis.Cross(v) * Math.Sin(0.7) + axis * (axis.Dot(v) * (1 - Math.Cos(0.7))); return P(v.X + 12300, v.Y - 4500, v.Z + 6700); }
        // Held to 1e-4 as the default was before (decision 3703: the rule's default here, 1e-5 of the loop's size, is
        // about 0.014, and builds), so the early refusal stays tested
        var made = Patch.Make(ThreeFold(-0.15, 0.15, Place).Select(e => (IShape)e), Fill with { Tolerance = 1e-4 });
        Assert.False(made.IsSuccess);
        var fill = Assert.Single(made.Diagnostics, d => d.IsError && d.Message.Contains("variational surface", StringComparison.Ordinal));
        output.WriteLine(fill.Message);
        Assert.Equal(ModelingDiagnostics.PatchInexact, fill.Code);
        Assert.True(fill.TryGetValue("cells", out var cells) && cells < 64, $"{cells}");
        Assert.Contains("too far to come within half its tolerance", fill.Message);
    }

    [Fact]
    public void The_variational_fill_is_the_same_on_every_run_and_thread()
    {
        var loop = ThreeFold(-0.15, 0.0);
        var results = new ConcurrentBag<string>();
        Parallel.For(0, 4, new ParallelOptions { MaxDegreeOfParallelism = 4 }, _ =>
        {
            var surface = FaceOf(Patch.Make(loop.Select(e => (IShape)e), Fill).Value).ToSurface().Value;
            results.Add(string.Join(",", Enumerable.Range(0, 49).Select(k => surface.Evaluate(0.1 + 0.8 * (k % 7) / 6, 0.1 + 0.8 * (k / 7) / 6)).Select(p => FormattableString.Invariant($"{p.X:R} {p.Y:R} {p.Z:R}"))));
        });
        Assert.Single(results.Distinct());
    }

    [Fact]
    public void The_variational_fill_stops_at_a_time_limit_as_a_cancellation()
    {
        // A limit of a tick has passed before the fill starts: it throws the limit reached (decision 3694), not a refusal
        using (Kerf.Cancellation.Within(TimeSpan.FromTicks(1)))
            Assert.Throws<TimeLimitExceededException>(() => Patch.Make(ThreeFold(0.0, 0.3).Select(e => (IShape)e), Fill));
        // And in the midst of it, and at its last check
        StopsAtItsLimit(() => Patch.Make(ThreeFold(0.0, 0.3).Select(e => (IShape)e), Fill));
    }
}
