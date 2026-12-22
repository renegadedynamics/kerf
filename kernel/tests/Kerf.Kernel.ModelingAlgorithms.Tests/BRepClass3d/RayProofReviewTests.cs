// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

// Decision 97701, review 2: the attacks on the ray proof's "none missed" claim that broke it, kept as tests

using Kerf.Construction;
using Kerf.Engine.Classification;
using Kerf.Engine.Numerics;
using Kerf.Geometry;
using Kerf.Topology;
using Xunit;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepClass3d;

public class RayProofReviewTests(Xunit.Abstractions.ITestOutputHelper output)
{
    private readonly Xunit.Abstractions.ITestOutputHelper _output = output;

    private static NCollection_Array1<double> A(params double[] v)
    {
        var a = new NCollection_Array1<double>(1, v.Length);
        for (int i = 0; i < v.Length; i++) { a[i + 1] = v[i]; }
        return a;
    }

    private static NCollection_Array1<int> M(params int[] v)
    {
        var a = new NCollection_Array1<int>(1, v.Length);
        for (int i = 0; i < v.Length; i++) { a[i + 1] = v[i]; }
        return a;
    }

    private (RayProof.Outcome, List<RayProof.Crossing>) Cross(Face face, Point3D from, Direction3D along, double to)
    {
        SplinePatches patches = SplinePatches.Of(face)!;
        foreach (var p in patches.Patches)
        {
            _output.WriteLine($"patch u [{p.U0:R}, {p.U1:R}] v [{p.V0:R}, {p.V1:R}] error {p.Error:G3} scale {p.Scale:G3}");
        }
        var found = new List<RayProof.Crossing>();
        var outcome = RayProof.Crossings(patches, new Line3D(from, along), 0, to, found);
        _output.WriteLine($"outcome {outcome}, found {found.Count}: {string.Join(", ", found.Select(c => $"W {c.W:R} u {c.U:R}"))}");
        return (outcome, found);
    }

    // A degree-1 V: two flat leaves z = +x and z = -x (x >= 0), met by a line along Z at x = 2.5e-7, 1000 from its start:
    // two transversal crossings (45 degrees), 5e-7 apart along the line. Add's merge (1e-9 (1 + |W|) = 1e-6) drops one
    [Fact]
    public void Two_crossings_of_one_face_close_along_a_long_line_are_both_counted()
    {
        var poles = new NCollection_Array2<Point3D>(1, 3, 1, 2);
        for (int j = 1; j <= 2; j++)
        {
            double y = (j - 1) * 10.0;
            poles[1, j] = new Point3D(10, y, 10);
            poles[2, j] = new Point3D(0, y, 0);
            poles[3, j] = new Point3D(10, y, -10);
        }
        var surface = new BSplineSurface(poles, A(0, 1, 2), A(0, 1), M(2, 1, 2), M(2, 2), 1, 1);
        Face face = ShapeFactory.FromSurface(surface, boundary: null).Value;
        double x0 = 2.5e-7;
        var (outcome, found) = Cross(face, new Point3D(x0, 5, -1000), new Direction3D(0, 0, 1), 2000);
        Assert.Equal(RayProof.Outcome.Proved, outcome);
        Assert.Equal(2, found.Count);
    }

    // A flat B-spline face x = 100 u, y = 10 v, z = 0 (cubic in u, knot at 0.5), trimmed to u from 0.5 - 4e-10: the
    // converter moves a bound within PConfusion / 2 of a knot onto the knot, inward, so the strip u in [0.5 - 4e-10, 0.5]
    // (4e-8 wide in X) has no patch. A line along Z through it crosses the face once, transversally
    [Theory]
    [InlineData(4e-10, 2e-10)]
    [InlineData(4e-10, 3.9e-10)]
    public void A_crossing_in_a_strip_the_converter_snaps_away_is_found(double trim, double at)
    {
        // Greville abscissae of 0,0,0,0,0.5,1,1,1,1: 0, 1/6, 1/2, 5/6, 1 (linear precision: x = 100 u exactly)
        double[] g = [0, 1.0 / 6, 0.5, 5.0 / 6, 1];
        var poles = new NCollection_Array2<Point3D>(1, 5, 1, 2);
        for (int i = 1; i <= 5; i++)
        {
            for (int j = 1; j <= 2; j++)
            {
                poles[i, j] = new Point3D(100 * g[i - 1], (j - 1) * 10.0, 0);
            }
        }
        var surface = new BSplineSurface(poles, A(0, 0.5, 1), A(0, 1), M(4, 1, 4), M(2, 2), 3, 1);
        double u1 = 0.5 - trim;
        Face face = ShapeFactory.FromSurface(new TrimmedSurface(surface, u1, 1, 0, 1), boundary: null).Value;
        double x = 100 * (0.5 - at);
        _output.WriteLine($"surface point at u {0.5 - at:R}: {surface.Value(0.5 - at, 0.5)}");
        var (outcome, found) = Cross(face, new Point3D(x, 5, -10), new Direction3D(0, 0, 1), 20);
        Assert.Equal(RayProof.Outcome.Proved, outcome);
        Assert.Single(found);
    }

    // A curved cubic face trimmed to u from 0.5 - 8e-10: the converter leaves the bound (past PConfusion / 2), but Segment
    // inserts it as the knot 0.5 (within its eps 1e-9): the de Boor steps run at 0.5 - 8e-10 while the knot is recorded at
    // 0.5, so the patch on [0.5, 1] isn't the surface's. Its distance from the exact surface, against its stated bound
    [Fact]
    public void A_patch_from_a_bound_segment_merges_onto_a_knot_is_within_its_bound_of_the_surface()
    {
        double[] g = [0, 1.0 / 6, 0.5, 5.0 / 6, 1];
        double[] z = [0, 30, -20, 40, 0];
        var poles = new NCollection_Array2<Point3D>(1, 5, 1, 2);
        for (int i = 1; i <= 5; i++)
        {
            for (int j = 1; j <= 2; j++)
            {
                poles[i, j] = new Point3D(100 * g[i - 1], (j - 1) * 10.0, z[i - 1]);
            }
        }
        var surface = new BSplineSurface(poles, A(0, 0.5, 1), A(0, 1), M(4, 1, 4), M(2, 2), 3, 1);
        double u1 = 0.5 - 8e-10;
        Face face = ShapeFactory.FromSurface(new TrimmedSurface(surface, u1, 1, 0, 1), boundary: null).Value;
        SplinePatches patches = SplinePatches.Of(face)!;
        double worst = 0, bound = 0;
        foreach (var p in patches.Patches)
        {
            _output.WriteLine($"patch u [{p.U0:R}, {p.U1:R}] error {p.Error:G3} scale {p.Scale:G3}");
            // the patch's points along v = 0 (its first column), as a cubic curve in s
            int nu = p.UDegree + 1, nv = p.VDegree + 1;
            Point3D Eval(double s)
            {
                var w = new double[nu * 4];
                for (int i = 0; i < nu; i++) { for (int c = 0; c < 4; c++) { w[(4 * i) + c] = p.Poles[(4 * ((i * nv) + 0)) + c]; } }
                for (int l = 1; l < nu; l++) { for (int i = 0; i < nu - l; i++) { for (int c = 0; c < 4; c++) { w[(4 * i) + c] = ((1 - s) * w[(4 * i) + c]) + (s * w[(4 * (i + 1)) + c]); } } }
                return new Point3D(w[0] / w[3], w[1] / w[3], w[2] / w[3]);
            }
            // exact surface points over the patch's range (and the strip before it), distance to the patch's curve
            double lo = Math.Max(u1, p.U0);
            for (int k = 0; k <= 200; k++)
            {
                double u = lo + ((p.U1 - lo) * k / 200.0);
                Point3D e = surface.Value(u, 0);
                // nearest on the patch: a fine scan then golden refinement
                double best = double.MaxValue, bs = 0;
                for (int q = 0; q <= 2000; q++) { double s = q / 2000.0; double d = Eval(s).DistanceTo(e); if (d < best) { best = d; bs = s; } }
                double a = Math.Max(0, bs - 1e-3), b = Math.Min(1, bs + 1e-3);
                for (int it = 0; it < 200; it++)
                {
                    double m1 = a + ((b - a) * 0.381966), m2 = b - ((b - a) * 0.381966);
                    if (Eval(m1).DistanceTo(e) < Eval(m2).DistanceTo(e)) { b = m2; } else { a = m1; }
                }
                double dist = Math.Min(best, Eval(0.5 * (a + b)).DistanceTo(e));
                worst = Math.Max(worst, dist);
            }
            bound = Math.Max(bound, ProofRounding.PointError(p.Error, p.Scale, 100) * Math.Sqrt(3));
        }
        _output.WriteLine($"exact surface's farthest point from the patches: {worst:G3}; the patches' stated bound {bound:G3}");
        Assert.True(worst <= bound, $"{worst:G3} > {bound:G3}");
    }

    // Review 3: the V's two crossings within the hair of the crease (u = 1) the leaves share: both counted, or unproved
    [Theory]
    [InlineData(2.5e-7, 1000)]
    [InlineData(5e-9, 1000)]
    [InlineData(1e-9, 1000)]
    [InlineData(5e-10, 1)]
    public void Two_crossings_either_side_of_a_crease_are_both_counted_or_unproved(double x0, double far)
    {
        var poles = new NCollection_Array2<Point3D>(1, 3, 1, 2);
        for (int j = 1; j <= 2; j++)
        {
            double y = (j - 1) * 10.0;
            poles[1, j] = new Point3D(10, y, 10);
            poles[2, j] = new Point3D(0, y, 0);
            poles[3, j] = new Point3D(10, y, -10);
        }
        var surface = new BSplineSurface(poles, A(0, 1, 2), A(0, 1), M(2, 1, 2), M(2, 2), 1, 1);
        Face face = ShapeFactory.FromSurface(surface, boundary: null).Value;
        var (outcome, found) = Cross(face, new Point3D(x0, 5, -far), new Direction3D(0, 0, 1), 2 * far);
        Assert.True(outcome != RayProof.Outcome.Proved || found.Count == 2, $"proved with {found.Count} crossings");
    }

    // Review 3: one face per 4th span of a 40 x 40-span bicubic surface, each trimmed to half a span: their patches are
    // made from the spans each reaches, not the whole surface (which took 60 to 100 times as long). Generous bound: 1 s for
    // the 100 faces (about 10 ms measured before review 2)
    [Fact]
    public void Patches_of_one_span_faces_of_a_many_span_surface_cost_their_spans_only()
    {
        int n = 40, deg = 3, np = n + deg;
        var poles = new NCollection_Array2<Point3D>(1, np, 1, np);
        var random = new Random(3);
        for (int i = 1; i <= np; i++) { for (int j = 1; j <= np; j++) { poles[i, j] = new Point3D(i, j, random.NextDouble()); } }
        var knots = new double[n + 1];
        var mults = new int[n + 1];
        for (int k = 0; k <= n; k++) { knots[k] = k; mults[k] = k == 0 || k == n ? deg + 1 : 1; }
        var surface = new BSplineSurface(poles, A(knots), A(knots), M(mults), M(mults), deg, deg);
        var faces = new List<Face>();
        for (int i = 0; i < n; i += 4) { for (int j = 0; j < n; j += 4) { faces.Add(ShapeFactory.FromSurface(new TrimmedSurface(surface, i + 0.25, i + 0.75, j + 0.25, j + 0.75), boundary: null).Value); } }
        double best = double.MaxValue;
        for (int round = 0; round < 3; round++)
        {
            var watch = System.Diagnostics.Stopwatch.StartNew();
            int count = 0;
            foreach (Face f in faces) { count += SplinePatches.Of(f)!.Patches.Length; }
            best = Math.Min(best, watch.Elapsed.TotalMilliseconds);
            Assert.Equal(faces.Count, count);
        }
        _output.WriteLine($"{faces.Count} one-span faces: {best:F1} ms");
        Assert.True(best < 1000, $"{best:F0} ms");
    }

    // Decision 98204: of two crossings the same way merged as one found twice, the nearer is kept, not whichever was found first
    [Fact]
    public void Same_way_merge_keeps_the_nearer_crossing()
    {
        var add = typeof(RayProof).GetMethod("Add", System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Static)!;
        var far = new RayProof.Crossing(1000.0000005, 0.5, 0.5, false, 0, 1, 0, 1);
        var near = new RayProof.Crossing(1000.0, 0.5, 0.5, false, 0, 1, 0, 1);
        var found = new List<RayProof.Crossing> { far };
        Assert.True((bool)add.Invoke(null, [found, 0, near])!);
        Assert.Single(found);
        Assert.Equal(1000.0, found[0].W);
        // The nearer found first stays
        found = [near];
        Assert.True((bool)add.Invoke(null, [found, 0, far])!);
        Assert.Single(found);
        Assert.Equal(1000.0, found[0].W);
        // Opposite ways: unproved, nothing merged
        found = [far];
        Assert.False((bool)add.Invoke(null, [found, 0, near with { Leaving = true }])!);
        Assert.Equal(1000.0000005, found[0].W);
    }
}
