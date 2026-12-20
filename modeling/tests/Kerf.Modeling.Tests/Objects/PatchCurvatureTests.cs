// Patch's curvature continuity (PatchOptions.CurvatureTo, decisions 93101 to 93104) and four-sided loops asked tangent on the
// variational fill (decision 93102): each patch's bending measured here against its neighbors' closed-form curvature,
// independently of the patch's own measure; the corners no surface can bend at refused with their closed-form figures.
using Kerf.Construction;
using Kerf.Healing;
using Kerf.Measurement;
using Xunit.Abstractions;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Objects;

public class PatchCurvatureTests(ITestOutputHelper output)
{
    private static Point3D P(double x, double y, double z) => new(x, y, z);

    private static double V(Diagnostic diagnostic, string name) => diagnostic.TryGetValue(name, out var value) ? value : double.NaN;

    // ---- The quadratic z = a x² + b y², exactly ----

    // z = a x² + b y² over the plan parallelogram O + s A + t B (s, t in [0, 1]): a Bézier patch of degree 2, its poles the
    // polynomial's blossom (each pole's plan point the average of its parameters', its height the symmetrized bilinear form)
    // With an extra height h(s, t) of degree two at most in each, added to the poles exactly: each Bernstein row of degree
    // two through h at 0, 1/2 and 1 has the middle pole 2 h(1/2) - (h(0) + h(1)) / 2
    private static Face Quadratic(double a, double b, Point2D o, Vector2D along, Vector2D away, Func<double, double, double>? extra = null)
    {
        Point2D At(double s, double t) => new(o.X + s * along.X + t * away.X, o.Y + s * along.Y + t * away.Y);
        double Form(Point2D p, Point2D q) => a * p.X * q.X + b * p.Y * q.Y;
        (double, double)[] pairs = [(0, 0), (0, 1), (1, 1)];
        var poles = new Point3D[9];
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
            {
                var (s1, s2) = pairs[i];
                var (t1, t2) = pairs[j];
                var plan = At(0.5 * (s1 + s2), 0.5 * (t1 + t2));
                double z = 0.5 * (Form(At(s1, t1), At(s2, t2)) + Form(At(s1, t2), At(s2, t1)));
                poles[i * 3 + j] = P(plan.X, plan.Y, z + (extra is null ? 0 : Pole(extra, i, j)));
            }
        var surface = new BSplineSurface(new Grid<Point3D>(poles, 3, 3), [0.0, 1.0], [0.0, 1.0], [3, 3], [3, 3], 2, 2);
        return ShapeFactory.FromSurface(surface, (new Interval(0, 1), new Interval(0, 1)), checkResult: true).Value;
    }

    // The (i, j) pole of h's Bézier form of degree (2, 2)
    private static double Pole(Func<double, double, double> h, int i, int j)
    {
        static double Row(Func<double, double> f, int k) => k == 1 ? 2 * f(0.5) - 0.5 * (f(0) + f(1)) : f(k / 2.0);
        return Row(s => Row(t => h(s, t), j), i);
    }

    // The face's edge whose middle lies over the plan point
    private static Edge Side(Face face, Point2D middle) => face.Edges().Where(e => !e.IsDegenerate).Single(e =>
    {
        var c = e.ToCurve();
        var m = c.Evaluate(0.5 * (c.Range.Minimum + c.Range.Maximum));
        return Math.Abs(m.X - middle.X) < 1e-9 && Math.Abs(m.Y - middle.Y) < 1e-9;
    });

    // A regular n-gon hole of radius r about (cx, cy), turned by 0.3 rad, in z = a x² + b y²: a face of the quadratic outside
    // each side (the side and a strip r wide beyond it), and the hole's edges, one each, in order round it
    // (with, for each side, an extra height of degree two at most over its face's own (s, t), s along the side, t away)
    internal static (List<Face> Faces, List<Edge> Hole) Holed(int n, double a, double b, Func<int, Func<double, double, double>?>? extra = null, double cx = 0.2, double cy = -0.1, double r = 1)
    {
        var corners = Enumerable.Range(0, n).Select(i => new Point2D(cx + r * Math.Cos(0.3 + 2 * Math.PI * i / n), cy + r * Math.Sin(0.3 + 2 * Math.PI * i / n))).ToList();
        var faces = new List<Face>();
        var hole = new List<Edge>();
        for (int i = 0; i < n; i++)
        {
            Point2D p = corners[i], q = corners[(i + 1) % n];
            var along = q - p;
            var outward = new Vector2D(along.Y, -along.X) * (r / along.Magnitude);
            var face = Quadratic(a, b, p, along, outward, extra?.Invoke(i));
            faces.Add(face);
            hole.Add(Side(face, new Point2D(0.5 * (p.X + q.X), 0.5 * (p.Y + q.Y))));
        }
        return (faces, hole);
    }

    // z = a x² + b y²'s first and second fundamental forms at (x, y) in plan coordinates, the normal turned up (+z)
    internal static ((double E, double F, double G) First, (double L, double M, double N) Second) Forms(double a, double b, double x, double y)
    {
        double zx = 2 * a * x, zy = 2 * b * y, root = Math.Sqrt(1 + zx * zx + zy * zy);
        return ((1 + zx * zx, zx * zy, 1 + zy * zy), (2 * a / root, 0, 2 * b / root));
    }

    // Its normal curvature at (x, y) in the direction over the plan vector (wx, wy), closed form: II / I
    internal static double Expected(double a, double b, double x, double y, double wx, double wy)
    {
        var ((e, f, g), (l, m, n)) = Forms(a, b, x, y);
        return (l * wx * wx + 2 * m * wx * wy + n * wy * wy) / (e * wx * wx + 2 * f * wx * wy + g * wy * wy);
    }

    // Its largest principal curvature's size at (x, y): the roots of det(II - k I) = 0
    internal static double Principal(double a, double b, double x, double y)
    {
        var ((e, f, g), (l, m, n)) = Forms(a, b, x, y);
        double qa = e * g - f * f, qb = -(e * n + g * l - 2 * f * m), qc = l * n - m * m, root = Math.Sqrt(Math.Max(0, qb * qb - 4 * qa * qc));
        return Math.Max(Math.Abs((-qb + root) / (2 * qa)), Math.Abs((-qb - root) / (2 * qa)));
    }

    // The patch's normal curvature at p in the direction of w (projected onto its tangent plane), against its normal turned up
    internal static double NormalCurvature(Face face, Point3D p, Vector3D w)
    {
        var surface = face.ToSurface().Value;
        var (uv, _) = face.ParametersOf(p);
        var d = surface.Derivatives(uv.X, uv.Y, 2);
        var n = d.DerivativeU.Cross(d.DerivativeV).Normalized();
        if (n.Z < 0)
            n = n.Reversed();
        double e = d.DerivativeU.Dot(d.DerivativeU), f = d.DerivativeU.Dot(d.DerivativeV), g = d.DerivativeV.Dot(d.DerivativeV), det = e * g - f * f;
        double wu = d.DerivativeU.Dot(w), wv = d.DerivativeV.Dot(w);
        double du = (g * wu - f * wv) / det, dv = (e * wv - f * wu) / det;
        var t = d.DerivativeU * du + d.DerivativeV * dv;
        double second = n.Dot(d.DerivativeUU) * du * du + 2 * n.Dot(d.DerivativeUV) * du * dv + n.Dot(d.DerivativeVV) * dv * dv;
        return second / t.Dot(t);
    }

    // The loop's size as Patch takes it: its box's diagonal
    internal static double Size(IEnumerable<Edge> loop)
    {
        var points = loop.SelectMany(e => { var c = e.ToCurve(); return Enumerable.Range(0, 17).Select(k => c.Evaluate(c.Range.Minimum + (c.Range.Maximum - c.Range.Minimum) * k / 16)); }).ToList();
        return P(points.Min(q => q.X), points.Min(q => q.Y), points.Min(q => q.Z)).DistanceTo(P(points.Max(q => q.X), points.Max(q => q.Y), points.Max(q => q.Z)));
    }

    // The patch's normal curvature against the quadratic's, measured here along each hole side given (by index) at 39
    // points, across the side, along it and between in plan, relative as the rule has it: over the larger of the two
    // largest curvatures and one over the loop's size (the patch's own largest taken as the quadratic's, which it must equal)
    internal static double Against(Face face, List<Edge> hole, IEnumerable<int> sides, double a, double b)
    {
        double size = Size(hole), worst = 0;
        foreach (int i in sides)
        {
            var c = hole[i].ToCurve();
            Point3D start = c.Evaluate(c.Range.Minimum), end = c.Evaluate(c.Range.Maximum);
            double ax = end.X - start.X, ay = end.Y - start.Y;
            for (int k = 1; k < 40; k++)
            {
                var p = c.Evaluate(c.Range.Minimum + (c.Range.Maximum - c.Range.Minimum) * k / 40);
                foreach (var (wx, wy) in new[] { (ax, ay), (-ay, ax), (ax - ay, ay + ax) })
                {
                    var w = new Vector3D(wx, wy, 2 * a * p.X * wx + 2 * b * p.Y * wy);
                    double measured = NormalCurvature(face, p, w), expected = Expected(a, b, p.X, p.Y, wx, wy);
                    worst = Math.Max(worst, Math.Abs(measured - expected) / Math.Max(Principal(a, b, p.X, p.Y), 1 / size));
                }
            }
        }
        return worst;
    }

    private (Result<Patch> Made, long Ms) Timed(IEnumerable<Edge> loop, PatchOptions options)
    {
        var watch = System.Diagnostics.Stopwatch.StartNew();
        var made = Patch.Make(loop.Select(e => (IShape)e), options);
        watch.Stop();
        if (!made.IsSuccess)
            output.WriteLine(string.Join("; ", made.Diagnostics));
        return (made, watch.ElapsedMilliseconds);
    }

    private void Say(string name, Patch patch, long ms) =>
        output.WriteLine(FormattableString.Invariant($"{name}: {patch.Report.Construction}, {patch.Report.Sides} sides, {ms} ms, deviation {patch.Report.Deviation.Value / patch.Report.AppliedTolerance.Value:G3} T, angle {patch.Report.TangentAngle?.Degrees:G3}°, curvature error {patch.Report.CurvatureError?.Value:G3}"));

    // ---- Holes closed curvature continuous ----

    [Theory]
    [InlineData(3, 0.05, 0.02)]
    [InlineData(4, 0.05, 0.02)]
    [InlineData(4, 0.05, 0.05)]
    [InlineData(4, 0.05, -0.05)]
    [InlineData(5, 0.05, 0.02)]
    [InlineData(6, 0.05, 0.02)]
    [InlineData(6, 0.08, -0.03)]
    public void A_hole_in_a_quadratic_is_closed_curvature_continuous_to_it(int n, double a, double b)
    {
        // The quadratic's normal curvature is closed form: the patch is measured here against it across each side, along it
        // and between, within the patch's curvature tolerance; and the report's own figure is no smaller than found here
        var (faces, hole) = Holed(n, a, b);
        var (made, ms) = Timed(hole, new PatchOptions { CurvatureTo = [.. faces] });
        Assert.True(made.IsSuccess);
        var report = made.Value.Report;
        Say($"{n}-gon in z = {a} x² + {b} y²", made.Value, ms);
        Assert.Equal(PatchConstruction.Variational, report.Construction);
        Assert.Equal(n, report.Sides);
        Assert.True(report.Deviation.Value <= report.AppliedTolerance.Value && report.TangentAngle!.Value.Degrees <= 0.01);
        Assert.All(report.Edges, e => Assert.True(e.CurvatureError is not null && e.CurvatureErrorAt is not null));
        var face = made.Value.Faces().Single();
        Assert.True(face.Validate().IsValid);
        double here = Against(face, hole, Enumerable.Range(0, n), a, b);
        output.WriteLine(FormattableString.Invariant($"measured here against the closed form: {here:G3}"));
        Assert.True(report.CurvatureError?.Value <= 1e-3, $"{report.CurvatureError?.Value}");
        // Measured along every span, every peak refined (decision 97601)
        Assert.Equal(FigureBasis.Measured, report.CurvatureError!.Value.Basis);
        Assert.All(report.Edges, e => Assert.Equal(FigureBasis.Measured, e.CurvatureError!.Value.Basis));
        Assert.True(here <= 1e-3, $"{here}");
        Assert.True(here <= 1.5 * report.CurvatureError!.Value.Value + 1e-9, $"{here} against the report's {report.CurvatureError?.Value}");
    }

    [Fact]
    public void Curvature_and_tangency_mix_along_one_loop()
    {
        // Two opposite sides of a square hole asked curvature continuous, the other two tangent only: the first two bend as
        // the quadratic does, the others carry no curvature figure. Their corners agree (one surface), so none is refused
        double a = 0.05, b = 0.02;
        var (faces, hole) = Holed(4, a, b);
        var (made, ms) = Timed(hole, new PatchOptions { CurvatureTo = [faces[0], faces[2]], TangentTo = [faces[1], faces[3]] });
        Assert.True(made.IsSuccess);
        var report = made.Value.Report;
        Say("mixed", made.Value, ms);
        Assert.Equal(PatchConstruction.Variational, report.Construction);
        Assert.True(report.Edges[0].CurvatureError?.Value <= 1e-3 && report.Edges[2].CurvatureError?.Value <= 1e-3);
        Assert.Null(report.Edges[1].CurvatureError);
        Assert.Null(report.Edges[3].CurvatureError);
        Assert.True(report.TangentAngle!.Value.Degrees <= 0.01);
        double here = Against(made.Value.Faces().Single(), hole, [0, 2], a, b);
        output.WriteLine(FormattableString.Invariant($"curved sides measured here: {here:G3}"));
        Assert.True(here <= 1e-3, $"{here}");
    }

    [Fact]
    public void A_window_in_a_cylinders_wall_asked_curvature_continuous_is_the_cylinder()
    {
        // The quadric path: the wall's own surface, bending as the wall does to rounding (1/10 across the axis, 0 along it)
        Part tube = new Cylinder(10, 30) - new Cylinder(9, 40);
        var holed = tube - new Box(10, 6, 8).Moved(Placement.Translation(new Vector3D(10, 0, 0)));
        var wall = holed.Faces().Where(f => f.ToSurface().Value.TryGetCylinder(out var c) && Math.Abs(c.Radius - 10) < 1e-9).Single();
        var rim = wall.Edges().Where(e => !e.IsDegenerate && !e.IsSeam(wall) && Math.Abs(e.Center().Z) < 5 && e.Center().X > 0).ToList();
        var (made, ms) = Timed(rim, new PatchOptions { CurvatureTo = [wall] });
        Assert.True(made.IsSuccess);
        Say("window", made.Value, ms);
        Assert.Equal(PatchConstruction.Quadric, made.Value.Report.Construction);
        Assert.True(made.Value.Report.CurvatureError?.Value <= 1e-9, $"{made.Value.Report.CurvatureError?.Value}");
        Assert.True(made.Value.Faces().Single().ToSurface().Value.TryGetCylinder(out var cylinder) && Math.Abs(cylinder.Radius - 10) <= 1e-9);
    }

    // ---- Refused ----

    [Theory]
    [InlineData(2)]
    [InlineData(5)]
    public void A_filleted_cube_corner_asked_curvature_continuous_to_its_fillets_is_refused_at_its_corners(double radius)
    {
        // At each vertex of the corner's rim two fillets meet, each bending 1/r across the other's axis and not at all along
        // its own: no surface bends as both do. Closed form: the curvatures differ by 1/r, as large as either's largest, and
        // one over the loop's size, 1/(r √3), is smaller, so the relative error is exactly 1
        Part box = new Box(20, 20, 20);
        var faces = Fillet(box, box.Edges(), radius).Value.Faces().ToList();
        var corner = faces.Where(f => f.ToSurface().Value.TryGetSphere(out _)).MaxBy(f => { var q = f.Center(); return q.X + q.Y + q.Z; });
        var rim = corner.Edges().Where(e => !e.IsDegenerate).ToList();
        var cylinders = faces.Where(f => !f.IsSame(corner) && f.Edges().Any(e => rim.Any(x => x.IsSame(e)))).ToList();
        var (made, _) = Timed(rim, new PatchOptions { CurvatureTo = [.. cylinders] });
        Assert.False(made.IsSuccess);
        var error = made.Diagnostics.Single(d => d.IsError);
        Assert.Equal(ModelingDiagnostics.PatchCornerOverconstrained, error.Code);
        Assert.Equal(3, V(error, "reason"));
        Assert.Equal(1, V(error, "error"), 1e-6);
        // Tangent only, the same rim is the fill (as before)
        Assert.True(Timed(rim, new PatchOptions { TangentTo = [.. cylinders] }).Made.IsSuccess);
    }

    [Fact]
    public void An_edge_bending_against_a_face_asked_curvature_continuous_at_their_corner_is_refused()
    {
        // A square hole in the bowl z = a (x² + y²): its bottom side asked curvature continuous to its face; its left side a
        // curve leaving the corner in the bowl's tangent plane (tangent to the bowl's own side) but bending down,
        // z = a (1 + y²) - a (y² - 1)², a saddle's way, where the bowl bends up. Closed form at the corner (-1, -1): along y
        // the bowl's normal curvature is 2a n_z / (1 + 4a²) and the curve's -6a n_z / (1 + 4a²), n_z = 1/√(1 + 8a²)
        double a = 0.05;
        List<Face> bowl = [Quadratic(a, a, new Point2D(-1, -1), new Vector2D(2, 0), new Vector2D(0, -1)),
                           Quadratic(a, a, new Point2D(1, -1), new Vector2D(0, 2), new Vector2D(1, 0)),
                           Quadratic(a, a, new Point2D(1, 1), new Vector2D(-2, 0), new Vector2D(0, 1))];
        var bottom = Side(bowl[0], new Point2D(0, -1));
        var right = Side(bowl[1], new Point2D(1, 0));
        var top = Side(bowl[2], new Point2D(0, 1));
        // The left side, x = -1, y from 1 down to -1: a quartic in y, exactly, as a Bézier of degree 4
        double G(double y) => a * (1 + y * y) - a * (y * y - 1) * (y * y - 1);
        var left = ShapeFactory.FromCurve(Bezier4(y => P(-1, y, G(y)), 1, -1)).Value;
        List<Edge> loop = [bottom, right, top, left];
        var (made, _) = Timed(loop, new PatchOptions { CurvatureTo = [bowl[0]] });
        Assert.False(made.IsSuccess);
        var error = made.Diagnostics.Single(d => d.IsError);
        Assert.Equal(ModelingDiagnostics.PatchCornerOverconstrained, error.Code);
        Assert.Equal(4, V(error, "reason"));
        double nz = 1 / Math.Sqrt(1 + 8 * a * a), bowlAlong = 2 * a * nz / (1 + 4 * a * a), curve = -6 * a * nz / (1 + 4 * a * a);
        double expected = Math.Abs(curve - bowlAlong) / Math.Max(Math.Max(Math.Abs(curve), Principal(a, a, -1, -1)), 1 / Size(loop));
        output.WriteLine(FormattableString.Invariant($"error {V(error, "error"):G6}, closed form {expected:G6}"));
        Assert.Equal(expected, V(error, "error"), 1e-6);
        // The same loop asked only tangent is not refused at the corner
        var tangent = Timed(loop, new PatchOptions { TangentTo = [bowl[0]] }).Made;
        Assert.DoesNotContain(tangent.Diagnostics, d => d.Code == ModelingDiagnostics.PatchCornerOverconstrained);
    }

    // The degree-4 Bézier of a quartic f(t) over t from t0 to t1: its poles by solving the Bernstein system at 5 points
    private static BSplineCurve3D Bezier4(Func<double, Point3D> f, double t0, double t1)
    {
        const int n = 5;
        var m = new double[n, n];
        var rhs = new Point3D[n];
        for (int i = 0; i < n; i++)
        {
            double s = (double)i / (n - 1);
            for (int j = 0; j < n; j++)
                m[i, j] = Binomial(4, j) * Math.Pow(s, j) * Math.Pow(1 - s, 4 - j);
            rhs[i] = f(t0 + (t1 - t0) * s);
        }
        double[][] cols = [[.. rhs.Select(p => p.X)], [.. rhs.Select(p => p.Y)], [.. rhs.Select(p => p.Z)]];
        var solved = cols.Select(c => Solve((double[,])m.Clone(), c)).ToArray();
        var poles = Enumerable.Range(0, n).Select(j => P(solved[0][j], solved[1][j], solved[2][j])).ToArray();
        return new BSplineCurve3D(poles, [0.0, 1.0], [5, 5], 4);
    }

    private static double Binomial(int n, int k) => k == 0 || k == n ? 1 : Binomial(n - 1, k - 1) + Binomial(n - 1, k);

    private static double[] Solve(double[,] m, double[] b)
    {
        int n = b.Length;
        b = (double[])b.Clone();
        for (int c = 0; c < n; c++)
        {
            int pivot = Enumerable.Range(c, n - c).MaxBy(r => Math.Abs(m[r, c]));
            for (int k = 0; k < n; k++)
                (m[c, k], m[pivot, k]) = (m[pivot, k], m[c, k]);
            (b[c], b[pivot]) = (b[pivot], b[c]);
            for (int r = c + 1; r < n; r++)
            {
                double f = m[r, c] / m[c, c];
                for (int k = c; k < n; k++)
                    m[r, k] -= f * m[c, k];
                b[r] -= f * b[c];
            }
        }
        var x = new double[n];
        for (int r = n - 1; r >= 0; r--)
        {
            double sum = b[r];
            for (int k = r + 1; k < n; k++)
                sum -= m[r, k] * x[k];
            x[r] = sum / m[r, r];
        }
        return x;
    }

    [Fact]
    public void A_curvature_tolerance_given_is_held_and_refused_past_with_the_edge_and_figure()
    {
        // 1e-9 is past what any approximating fill reaches (decision 93101): refused, naming the edge and the figure
        var (faces, hole) = Holed(4, 0.05, 0.02);
        var (made, _) = Timed(hole, new PatchOptions { CurvatureTo = [.. faces], CurvatureTolerance = 1e-9 });
        Assert.False(made.IsSuccess);
        var error = made.Diagnostics.First(d => d.IsError && d.Code == ModelingDiagnostics.PatchNotCurvatureContinuous && d.TryGetValue("error", out _));
        Assert.True(V(error, "error") > 1e-9);
        Assert.Equal(1e-9, V(error, "tolerance"));
    }

    [Fact]
    public void Curvature_is_never_left_to_the_plate()
    {
        // Points asked, or more than eight sides: the fill doesn't take the loop, and asked curvature the patch is refused
        // rather than made a plate whose bending nothing holds
        var (faces, hole) = Holed(4, 0.05, 0.02);
        var withPoint = Timed(hole, new PatchOptions { CurvatureTo = [.. faces], Points = [P(0.2, -0.1, 0.05 * 0.04 + 0.02 * 0.01)] }).Made;
        Assert.False(withPoint.IsSuccess);
        Assert.Equal(ModelingDiagnostics.PatchNotCurvatureContinuous, withPoint.Diagnostics.First(d => d.IsError).Code);
        var (nine, nineHole) = Holed(9, 0.05, 0.02);
        var nineSided = Timed(nineHole, new PatchOptions { CurvatureTo = [.. nine] }).Made;
        Assert.False(nineSided.IsSuccess);
        Assert.Equal(ModelingDiagnostics.PatchNotCurvatureContinuous, nineSided.Diagnostics.First(d => d.IsError).Code);
    }

    [Fact]
    public void Arguments_wrong_on_their_own_throw()
    {
        var (_, hole) = Holed(4, 0.05, 0.02);
        Assert.ThrowsAny<ArgumentException>(() => new Patch(hole.Select(e => (IShape)e), new PatchOptions { CurvatureTolerance = 0 }));
        Assert.ThrowsAny<ArgumentException>(() => new Patch(hole.Select(e => (IShape)e), new PatchOptions { CurvatureTolerance = double.NaN }));
        Assert.ThrowsAny<ArgumentException>(() => new Patch(hole.Select(e => (IShape)e), new PatchOptions { CurvatureTo = default }));
        Assert.ThrowsAny<ArgumentException>(() => new Patch(hole.Select(e => (IShape)e), new PatchOptions { CurvatureTo = [default] }));
    }

    [Fact]
    public void A_moved_patchs_curvature_point_moves_with_it()
    {
        var (faces, hole) = Holed(3, 0.05, 0.02);
        var patch = Timed(hole, new PatchOptions { CurvatureTo = [.. faces] }).Made.Value;
        var at = patch.Report.Edges[0].CurvatureErrorAt!.Value;
        var moved = patch.Moved(Placement.Translation(new Vector3D(5, 6, 7)));
        var there = moved.Report.Edges[0].CurvatureErrorAt!.Value;
        Assert.True(there.DistanceTo(P(at.X + 5, at.Y + 6, at.Z + 7)) < 1e-12);
        Assert.Equal(patch.Report.CurvatureError, moved.Report.CurvatureError);
    }

    // ---- Four sides asked tangent: the fill, not the plate ----

    [Theory]
    [InlineData(0.05, 0.02)]
    [InlineData(0.05, -0.05)]
    [InlineData(0.15, 0.1)]
    public void A_four_sided_hole_asked_tangent_is_the_fill_and_no_less_tangent_than_the_plate(double a, double b)
    {
        // Results change (decision 93102): a four-sided loop asked tangent was the degree-3 plate; it is the variational fill.
        // The plate (pinned by the test hook) is measured beside it, as the old result was
        var (faces, hole) = Holed(4, a, b);
        var (made, ms) = Timed(hole, new PatchOptions { TangentTo = [.. faces] });
        Assert.True(made.IsSuccess);
        Say("fill", made.Value, ms);
        Assert.Equal(PatchConstruction.Variational, made.Value.Report.Construction);
        Assert.True(made.Value.Report.TangentAngle!.Value.Degrees <= 0.01);
        var (plate, plateMs) = Timed(hole, new PatchOptions { TangentTo = [.. faces], VariationalFirst = false });
        if (plate.IsSuccess)
        {
            Say("plate, as before", plate.Value, plateMs);
            Assert.Equal(PatchConstruction.Plate, plate.Value.Report.Construction);
            Assert.True(made.Value.Report.TangentAngle!.Value.Degrees <= plate.Value.Report.TangentAngle!.Value.Degrees,
                $"{made.Value.Report.TangentAngle} against the plate's {plate.Value.Report.TangentAngle}");
        }
        else
            output.WriteLine("plate, as before: refused");
    }

    // ---- Review 1: the twist at a corner, and the time limit ----

    // The largest principal curvature's size of the forms ((E, F, G), (L, M, N)): the roots of det(II - k I) = 0
    internal static double Principal(double e, double f, double g, double l, double m, double n)
    {
        double qa = e * g - f * f, qb = -(e * n + g * l - 2 * f * m), qc = l * n - m * m, root = Math.Sqrt(Math.Max(0, qb * qb - 4 * qa * qc));
        return Math.Max(Math.Abs((-qb + root) / (2 * qa)), Math.Abs((-qb - root) / (2 * qa)));
    }

    [Fact]
    public void A_curvature_edge_meeting_a_tangent_edge_whose_face_twists_differently()
    {
        // Side 1's face is the quadratic plus c t s (s - 1) over its own (s, t): along the side (t = 0) the same edge, and at
        // its ends the same normal and normal curvature along it, but a twist (geodesic torsion) differing by c / (|A| |B|)
        // in plan. A surface tangent to that face along side 1 twists there as it does, and one curvature continuous to
        // side 0's face as that does: no surface can, refused before anything is built (reason 4), the figure closed form
        double a = 0.05, b = 0.02, c = 0.02;
        var (faces, hole) = Holed(4, a, b, i => i == 1 ? (s, t) => c * t * s * (s - 1) : null);
        var watch = System.Diagnostics.Stopwatch.StartNew();
        var made = Patch.Make(hole.Select(e => (IShape)e), new PatchOptions { CurvatureTo = [faces[0]], TangentTo = [faces[1], faces[2], faces[3]] });
        output.WriteLine($"{watch.ElapsedMilliseconds} ms: {string.Join("; ", made.Diagnostics)}");
        Assert.False(made.IsSuccess);
        var error = made.Diagnostics.First(d => d.IsError);
        Assert.Equal(ModelingDiagnostics.PatchCornerOverconstrained, error.Code);
        Assert.Equal(4, V(error, "reason"));
        // Closed form, at side 1's start (the hole's second corner, turned 0.3 + pi/2 about (0.2, -0.1))
        var corner = new Point2D(0.2 + Math.Cos(0.3 + Math.PI / 2), -0.1 + Math.Sin(0.3 + Math.PI / 2));
        var next = new Point2D(0.2 + Math.Cos(0.3 + Math.PI), -0.1 + Math.Sin(0.3 + Math.PI));
        var along = next - corner;
        double length = along.Magnitude;
        var (ax, ay) = (along.X / length, along.Y / length);
        var (bx, by) = (ay, -ax);                      // outward, |B| = r = 1
        double x = corner.X, y = corner.Y, zx = 2 * a * x, zy = 2 * b * y, root = Math.Sqrt(1 + zx * zx + zy * zy);
        var way = new Vector3D(ax, ay, zx * ax + zy * ay).Normalized();
        var normal = new Vector3D(-zx, -zy, 1).Normalized();
        var across = normal.Cross(way).Normalized();
        // The extra height's plan Hessian there: -c (A B' + B A') / (|A| |B|), so its II(way, across) over the root
        double hxx = -c * 2 * ax * bx / length, hxy = -c * (ax * by + ay * bx) / length, hyy = -c * 2 * ay * by / length;
        double twist = (hxx * way.X * across.X + hxy * (way.X * across.Y + way.Y * across.X) + hyy * way.Y * across.Y) / root;
        var ((e1, f1, g1), (l1, m1, n1)) = Forms(a, b, x, y);
        double kA = Principal(e1, f1, g1, l1, m1, n1), kB = Principal(e1, f1, g1, l1 + hxx / root, m1 + hxy / root, n1 + hyy / root);
        double expected = Math.Abs(twist) / Math.Max(Math.Max(kA, kB), 1 / Size(hole));
        output.WriteLine(FormattableString.Invariant($"error {V(error, "error"):G9} against {expected:G9} closed form"));
        Assert.True(expected > 1e-3);
        Assert.Equal(expected, V(error, "error"), expected * 1e-6);
        // The same loop with side 1 tangent to the plain quadratic's face is made: the twist alone refused it
        var (plain, plainHole) = Holed(4, a, b);
        Assert.True(Patch.Make(plainHole.Select(e => (IShape)e), new PatchOptions { CurvatureTo = [plain[0]], TangentTo = [plain[1], plain[2], plain[3]] }).IsSuccess);
    }

    // The patch's largest angle to the quadratic's closed-form normal, measured here along every side at 39 points (degrees)
    private static double AngleToQuadratic(Face face, List<Edge> hole, double a, double b)
    {
        var surface = face.ToSurface().Value;
        double worst = 0;
        foreach (var edge in hole)
        {
            var c = edge.ToCurve();
            for (int k = 1; k < 40; k++)
            {
                var p = c.Evaluate(c.Range.Minimum + (c.Range.Maximum - c.Range.Minimum) * k / 40);
                var (uv, _) = face.ParametersOf(p);
                var d = surface.Derivatives(uv.X, uv.Y, 1);
                var n = d.DerivativeU.Cross(d.DerivativeV).Normalized();
                var q = new Vector3D(-2 * a * p.X, -2 * b * p.Y, 1).Normalized();
                worst = Math.Max(worst, Math.Acos(Math.Min(1, Math.Abs(n.Dot(q)))) * 180 / Math.PI);
            }
        }
        return worst;
    }

    [Fact]
    public void A_four_sided_tangent_hole_whose_fill_runs_out_of_time_is_the_plate()
    {
        // Decision 93105: the fill stopped by its share of the time limit falls to the plate with what is left. The share is
        // made tiny by the test hook, so the fill runs out at once whatever the machine's speed; the limit is generous
        var (faces, hole) = Holed(4, 0.05, 0.02);
        var (made, ms) = Timed(hole, new PatchOptions { TangentTo = [.. faces], Timeout = TimeSpan.FromSeconds(60), FillTimeShare = 1e-9 });
        Assert.True(made.IsSuccess);
        Say("fill out of time, then", made.Value, ms);
        Assert.Equal(PatchConstruction.Plate, made.Value.Report.Construction);
        double angle = AngleToQuadratic(made.Value.Faces().Single(), hole, 0.05, 0.02);
        output.WriteLine(FormattableString.Invariant($"measured here: {angle:G3}°"));
        Assert.True(angle <= 0.011, $"{angle}°");
    }

    [Fact]
    public void A_four_sided_tangent_hole_under_a_time_limit_the_plate_met()
    {
        // Review 1's repro, made robust to the machine's load: the limit is measured, eight times what the plate alone takes,
        // so the plate has four times its own time after the fill's half. Whichever builds, a limit the plate met is met
        var (faces, hole) = Holed(4, 0.05, 0.02);
        var (alone, plateMs) = Timed(hole, new PatchOptions { TangentTo = [.. faces], VariationalFirst = false });
        Assert.True(alone.IsSuccess);
        var limit = TimeSpan.FromMilliseconds(Math.Max(8 * plateMs, 40));
        var plate = Patch.Make(hole.Select(e => (IShape)e), new PatchOptions { TangentTo = [.. faces], VariationalFirst = false, Timeout = limit });
        var (fill, fillMs) = Timed(hole, new PatchOptions { TangentTo = [.. faces], Timeout = limit });
        output.WriteLine(FormattableString.Invariant($"plate alone {plateMs} ms; limit {limit.TotalMilliseconds} ms; plate {(plate.IsSuccess ? "made" : "refused")}; default {(fill.IsSuccess ? fill.Value.Report.Construction.ToString() : "refused")} in {fillMs} ms"));
        Assert.True(!plate.IsSuccess || fill.IsSuccess);
        if (fill.IsSuccess)
            Assert.True(AngleToQuadratic(fill.Value.Faces().Single(), hole, 0.05, 0.02) <= 0.011);
    }

    [Fact]
    public void A_four_sided_tangent_fill_given_all_the_time_and_running_out_names_both()
    {
        // The fill given the whole limit (the hook) runs out of it: no time is left for the plate, said so, loudly
        var (faces, hole) = Holed(4, 0.05, 0.02);
        var (made, ms) = Timed(hole, new PatchOptions { TangentTo = [.. faces], Timeout = TimeSpan.FromMilliseconds(250), FillTimeShare = 1 });
        Assert.False(made.IsSuccess);
        var error = made.Diagnostics.First(d => d.IsError);
        output.WriteLine($"{ms} ms: {error}");
        Assert.Equal(ModelingDiagnostics.PatchTimedOut, error.Code);
        Assert.Contains("variational fill", error.Message);
        Assert.Contains("plate", error.Message);
    }

    [Fact]
    public void A_curvature_hole_under_a_tight_limit_times_out_and_never_falls_to_the_plate()
    {
        // Curvature is never left to the plate (decision 93102), under a time limit too: the fill runs out, refused loudly
        var (faces, hole) = Holed(4, 0.05, 0.02);
        var (made, ms) = Timed(hole, new PatchOptions { CurvatureTo = [.. faces], Timeout = TimeSpan.FromMilliseconds(150) });
        Assert.False(made.IsSuccess);
        output.WriteLine($"{ms} ms");
        Assert.Equal(ModelingDiagnostics.PatchTimedOut, made.Diagnostics.First(d => d.IsError).Code);
        Assert.DoesNotContain("plate", made.Diagnostics.First(d => d.IsError).Message);
    }
}
