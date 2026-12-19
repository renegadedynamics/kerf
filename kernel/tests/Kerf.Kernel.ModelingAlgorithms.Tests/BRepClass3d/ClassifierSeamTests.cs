// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Classification;
using Kerf.Engine.Construction.Api;
using Kerf.Engine.Exchange.Brep.Binary;
using Kerf.Engine.Intersection.CurveSurface;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepClass3d;

/// <summary>
/// Decisions 96301 to 96303: Kerf.Modeling's `BooleanVolumeTests` lofted jacket less its core, cleaned, has two faces on
/// trimmed surfaces across its periodic loft's seam (0.82 to 1.18 and 0.62 to 1.38 of the period 1). A line from a point 1.87
/// inside leaves one of them 7.5716 along and enters it again 8.3499 along; the face's intersector found only the entry, and
/// the proof that exists to catch that (decision 2941) had no patches for a face past its surface's range, so the point read
/// OUT, unsaid. Lane EXT's ray (decision 94804) went another way.
/// </summary>
public class ClassifierSeamTests
{
    private static readonly Point3D Inside = new(97.626843, -13.958843, 7.0169254);

    private static Shape Read(string name)
    {
        using Stream stream = typeof(ClassifierSeamTests).Assembly.GetManifestResourceStream($"BRepClass3d.Issues.{name}.bbrep")
                              ?? throw new InvalidOperationException(name);
        BinTools.Read(out Shape shape, stream);
        return shape;
    }

    private static IEnumerable<Face> Faces(Shape shape)
    {
        for (var faces = new Explorer(shape, ShapeKind.Face); faces.More(); faces.Next())
        {
            yield return ShapeCasts.Face(faces.Current());
        }
    }

    // The point classified along one line alone, proof and all: 3 IN, 4 OUT, 2 ON, 5 where the line was faulty or unproved
    private static int AlongLine(SolidClassifier classifier, in Point3D p, in Direction3D along, double par)
    {
        SClassifier.s_testLine = (new Line3D(p, along), par);
        SClassifier.s_testLineFaulty = false;
        try
        {
            classifier.Perform(p, 1e-7);
            return SClassifier.s_testLineFaulty ? 5 : classifier.StateOrUnknown() switch
            {
                Containment.In => 3,
                Containment.Out => 4,
                Containment.On => 2,
                _ => 5,
            };
        }
        finally
        {
            SClassifier.s_testLine = null;
            SClassifier.s_testLineFaulty = false;
        }
    }

    [Fact]
    public void The_faces_across_the_seam_are_cut_into_patches_and_the_missed_crossing_is_found()
    {
        Shape cut = Read("jacket-cut-cleaned");
        Face[] across = [.. Faces(cut).Where(f => Tool.Surface(f, out _) is TrimmedSurface { BasisSurface: BSplineSurface { IsUPeriodic: true } })];
        Assert.Equal(2, across.Length);
        foreach (Face face in across)
        {
            SplinePatches patches = Assert.IsType<SplinePatches>(SplinePatches.Of(face));
            // The patches reach the face's box on both sides of the seam, at the face's own parameters
            BrepTools.UVBounds(face, out double u0, out double u1, out _, out _);
            Assert.True(patches.Patches.Min(p => p.U0) <= u0 + 1e-9 && patches.Patches.Max(p => p.U1) >= u1 - 1e-9);
            Assert.True(u1 > 1 && patches.Patches.Any(p => p.U1 > 1));
        }

        var line = new Line3D(Inside, new Direction3D(0, 0.4485996280888915, 0.8937328312636323));
        var found = new List<RayProof.Crossing>();
        var crossings = new List<RayProof.Crossing>();
        foreach (Face face in across)
        {
            found.Clear();
            Assert.Equal(RayProof.Outcome.Proved, RayProof.Crossings(SplinePatches.Of(face)!, line, -1, 20, found));
            crossings.AddRange(found.Where(c => new CurveSurfaceIntersector(face, 1e-7).ClassifyUVPoint(new Point2D(c.U, c.V)) == Containment.In));
        }

        // Out at 7.5716 (the crossing the intersector missed), in again at 8.3499, out at 14.0433
        var sorted = crossings.OrderBy(c => c.W).ToList();
        Assert.Equal(3, sorted.Count);
        Assert.Equal(7.571613552381928, sorted[0].W, 6);
        Assert.True(sorted[0].Leaving);
        Assert.Equal(8.349925867248041, sorted[1].W, 6);
        Assert.False(sorted[1].Leaving);
        Assert.Equal(14.04326484971496, sorted[2].W, 6);
        Assert.True(sorted[2].Leaving);
    }

    [Fact]
    public void The_point_inside_reads_in_along_the_line_that_read_it_out_and_along_every_line()
    {
        Shape cut = Read("jacket-cut-cleaned");
        var classifier = new SolidClassifier(cut);
        int corrected = SClassifier.s_corrected;
        Assert.Equal(3, AlongLine(classifier, Inside, new Direction3D(0, 0.4485996280888915, 0.8937328312636323), 14.043264849714959));
        Assert.True(SClassifier.s_corrected > corrected);

        // 64 lines, evenly spread over the sphere's directions (a Fibonacci spiral), each far enough to leave the solid
        var wrong = new List<string>();
        for (int k = 0; k < 64; k++)
        {
            double z = 1 - ((2 * k) + 1) / 64.0, r = Math.Sqrt(1 - (z * z)), a = k * Math.PI * (3 - Math.Sqrt(5));
            var along = new Direction3D(r * Math.Cos(a), r * Math.Sin(a), z);
            int state = AlongLine(classifier, Inside, along, 300);
            if (state != 3)
            {
                wrong.Add($"{along}: {state}");
            }
        }

        Assert.Empty(wrong);
        classifier.Perform(Inside, 1e-7);
        Assert.Equal(Containment.In, classifier.State());
    }

    // Decision 96303: the winding number's distance from the boundary read 0 where a face's search didn't settle, so the
    // point 1.87 inside read ON from it; now that distance is unproved, and the point is undecided or IN, never ON
    [Fact]
    public void The_winding_number_never_reads_a_point_inside_on_the_boundary_for_want_of_a_proof()
    {
        int state = SClassifier.ByWindingNumber(Read("jacket-cut-cleaned"), Inside, out string? why);
        Assert.True(state is 3 or 5, $"{state}: {why}");
    }

    // Decision 96301: a B-spline face the proof can't cut into patches leaves a line that may cross it unproved, not proved
    // (before, the line that read the jacket's point OUT was taken as proved). With no face given patches (a test switch),
    // that line is unproved, and the point, every line from it crossing the jacket's B-spline faces, is UNKNOWN, said so
    [Fact]
    public void A_line_that_may_cross_a_spline_face_without_patches_is_unproved()
    {
        Shape cut = Read("jacket-cut-cleaned");
        int unproved = RayProof.s_unproved;
        SolidExplorer.s_noPatches = true;
        try
        {
            var classifier = new SolidClassifier(cut);
            Assert.Equal(5, AlongLine(classifier, Inside, new Direction3D(0, 0.4485996280888915, 0.8937328312636323), 14.043264849714959));
            Assert.True(RayProof.s_unproved > unproved);
            classifier.Perform(Inside, 1e-7);
            Assert.Equal(Containment.Unknown, classifier.StateOrUnknown());
        }
        finally
        {
            SolidExplorer.s_noPatches = false;
        }

        // A point outside the solid's box needs no line: OUT as before
        var outside = new SolidClassifier(cut);
        SolidExplorer.s_noPatches = true;
        try
        {
            outside.Perform(new Point3D(1e4, 0, 0), 1e-7);
            Assert.Equal(Containment.Out, outside.State());
        }
        finally
        {
            SolidExplorer.s_noPatches = false;
        }
    }

    // Decision 96302: faces whose box passes a non-periodic surface's range (by their pcurves, 2.9e-7 to 9.2e-6 of a range
    // of 1 on these) have their end patches carried on to reach it; before, they had none
    [Theory]
    [InlineData("kernel/tests/Kerf.Kernel.ModelingAlgorithms.Tests/BOPAlgo/Issues/344-a.brep", 2)]
    [InlineData("kernel/tests/Kerf.Kernel.ModelingAlgorithms.Tests/BOPAlgo/Issues/344-b.brep", 5)]
    [InlineData("kernel/tests/Kerf.Kernel.PublicApi.Tests/Fixtures/occt575-part.brep", 3)]
    public void Faces_past_their_surfaces_range_are_covered_by_carried_on_patches(string name, int past)
    {
        Shape shape = ClassifierSweep.Shape(name);
        int count = 0;
        foreach (Face face in Faces(shape).Where(f => RayProof.IsSpline(f)))
        {
            Surface surface = Tool.Surface(face, out _)!;
            Surface basis = surface is TrimmedSurface trimmed ? trimmed.BasisSurface : surface;
            BrepTools.ReachedUVBounds(face, out double u0, out double u1, out double v0, out double v1);
            basis.ParameterBounds(out double su0, out double su1, out double sv0, out double sv1);
            SplinePatches patches = Assert.IsType<SplinePatches>(SplinePatches.Of(face));
            if (u0 < su0 - 1e-9 || u1 > su1 + 1e-9 || v0 < sv0 - 1e-9 || v1 > sv1 + 1e-9)
            {
                count++;
                Assert.True(patches.Patches.Min(p => p.U0) <= u0 + 1e-12 && patches.Patches.Max(p => p.U1) >= u1 - 1e-12
                            && patches.Patches.Min(p => p.V0) <= v0 + 1e-12 && patches.Patches.Max(p => p.V1) >= v1 - 1e-12);
                // The carried-on patches are the surface's own polynomials, which it evaluates past its range by: at each
                // corner and the middle of every carried-on patch, the patch's point is the surface's
                foreach (SplinePatches.Patch patch in patches.Patches.Where(p => p.U0 < su0 || p.U1 > su1 || p.V0 < sv0 || p.V1 > sv1))
                {
                    Assert.All(Enumerable.Range(0, patch.Poles.Length / 4), k => Assert.True(patch.Poles[(4 * k) + 3] > 0));
                    foreach ((double s, double t) in new[] { (0.0, 0.0), (0.0, 1.0), (1.0, 0.0), (1.0, 1.0), (0.5, 0.5) })
                    {
                        Point3D expected = basis.Value(patch.U0 + (s * (patch.U1 - patch.U0)), patch.V0 + (t * (patch.V1 - patch.V0))).Transformed(patches.Placement);
                        Point3D actual = Evaluate(patch, s, t);
                        Assert.True(new Vector3D(expected, actual).Magnitude < 1e-9 * (1 + new Vector3D(expected.X, expected.Y, expected.Z).Magnitude),
                            $"{expected} {actual}");
                    }
                }
            }
        }

        Assert.Equal(past, count);
    }

    // A face on the surface whose pcurves are the rectangle [u0, u1] x [v0, v1] (lines), whatever the surface's range (the
    // review of the first round's helper)
    private static Face Rect(Surface s, double u0, double u1, double v0, double v1)
    {
        var w = new MakeWire();
        (Point2D a, Point2D b)[] sides = [(new(u0, v0), new(u1, v0)), (new(u1, v0), new(u1, v1)), (new(u1, v1), new(u0, v1)), (new(u0, v1), new(u0, v0))];
        foreach (var (a, b) in sides)
        {
            var d = new Vector2D(a, b);
            w.Add(new MakeEdge(new LineCurve2D(a, new Direction2D(d.X, d.Y)), s, 0.0, d.Magnitude).InternalEdge());
        }

        Face f = new MakeFace(s, w.InternalWire()).InternalFace();
        Kerf.Engine.Construction.Library.BrepLibrary.BuildCurves3d(f);
        return f;
    }

    // Review of the first round, 1: a cubic sheet on [0, 1]^2, x = 10u, y = 10v, z a bump, its face reaching u = -0.1 (x = -1).
    // Lines down through x = -0.5 and -0.05 cross the carried-on strip, outside the hull of the surface's own poles, which
    // MayCross reads: the patches' poles are asked there, and the crossing is found
    [Fact]
    public void A_line_through_the_carried_on_strip_is_searched()
    {
        var poles = new Point3D[16];
        for (int i = 0; i < 4; i++)
        {
            for (int j = 0; j < 4; j++)
            {
                poles[(i * 4) + j] = new Point3D(10.0 * i / 3, 10.0 * j / 3, (i is 1 or 2 && j is 1 or 2) ? 1 : 0);
            }
        }

        var sheet = new BSplineSurface(new Grid<Point3D>(poles, 4, 4), [0, 1], [0, 1], [4, 4], [4, 4], 3, 3);
        Face face = Rect(sheet, -0.1, 1, 0, 1);
        Assert.True(SplinePatches.ReachesPast(face));
        SplinePatches patches = Assert.IsType<SplinePatches>(SplinePatches.Of(face));
        Assert.True(patches.CarriedOn);
        foreach (double x in new[] { -0.5, -0.05 })
        {
            var line = new Line3D(new Point3D(x, 5, 5), new Direction3D(0, 0, -1));
            Assert.False(RayProof.MayCross(face, line, 0, 10));
            Assert.True(RayProof.MayCross(patches, line, 0, 10));
            var found = new List<RayProof.Crossing>();
            Assert.Equal(RayProof.Outcome.Proved, RayProof.Crossings(patches, line, 0, 10, found));
            RayProof.Crossing only = Assert.Single(found);
            Assert.Equal(x / 10, only.U, 9);
        }

        // Beyond the strip, clear of both
        var clear = new Line3D(new Point3D(-1.5, 5, 5), new Direction3D(0, 0, -1));
        Assert.False(RayProof.MayCross(patches, clear, 0, 10));
    }

    // Review of the first round, 2: a patch carried on r widths by de Casteljau has its poles' rounding grown by up to
    // (1 + 2r)^degree, which the proof's guards are widened by; past 2^16 the face has no patches. Degree 25 carried 0.3 of
    // its span (1.6^25 = 1.3e5) is refused; degree 3 carried a whole span (27) and a cubic whose last span is 1e-6 wide
    // carried 1e-5 past it (21^3 = 9261) are accepted, the carried-on patch the surface's own polynomial
    [Theory]
    [InlineData(25, 1.0, 0.3, false)]
    [InlineData(3, 1.0, 1.0, true)]
    [InlineData(3, 1e-6, 10.0, true)]
    public void A_patch_is_carried_on_only_as_far_as_its_rounding_allows(int degree, double lastSpan, double spans, bool accepted)
    {
        var rng = new Random(7 + degree);
        double[] uKnots = lastSpan < 1 ? [0, 0.5, 1 - lastSpan, 1] : [0, 1];
        int[] uMults = lastSpan < 1 ? [degree + 1, 1, 1, degree + 1] : [degree + 1, degree + 1];
        int nu = uMults.Sum() - degree - 1, nv = 4;
        var poles = new Point3D[nu * nv];
        for (int k = 0; k < poles.Length; k++)
        {
            poles[k] = new Point3D(1000 + (100 * rng.NextDouble()), 100 * rng.NextDouble(), 100 * rng.NextDouble());
        }

        var surface = new BSplineSurface(new Grid<Point3D>(poles, nu, nv), uKnots, [0, 1], uMults, [4, 4], degree, 3);
        double past = spans * lastSpan;
        Face face = Rect(surface, 0, 1 + past, 0, 1);
        SplinePatches? patches = SplinePatches.Of(face);
        Assert.Equal(accepted, patches is not null);
        if (patches is null)
        {
            return;
        }

        SplinePatches.Patch end = patches.Patches.MaxBy(p => p.U1);
        Assert.True(end.U1 >= 1 + past - 1e-12 && end.Growth > 1);
        for (int a = 0; a <= 4; a++)
        {
            double u = end.U0 + ((end.U1 - end.U0) * a / 4);
            Point3D actual = Evaluate(end, a / 4.0, 0.5), expected = surface.Value(u, 0.5);
            Assert.True(new Vector3D(expected, actual).Magnitude < 1e-12 * 1200 * end.Growth, $"{u}: {new Vector3D(expected, actual).Magnitude}");
        }
    }

    // A patch's point at (s, t) of its own [0, 1] x [0, 1], by de Casteljau in homogeneous form
    private static Point3D Evaluate(SplinePatches.Patch patch, double s, double t)
    {
        int nu = patch.UDegree + 1, nv = patch.VDegree + 1;
        var row = new double[nu * 4];
        for (int i = 0; i < nu; i++)
        {
            var work = new double[nv * 4];
            Array.Copy(patch.Poles, i * nv * 4, work, 0, nv * 4);
            Reduce(work, nv, t);
            Array.Copy(work, 0, row, i * 4, 4);
        }

        Reduce(row, nu, s);
        return new Point3D(row[0] / row[3], row[1] / row[3], row[2] / row[3]);
    }

    private static void Reduce(double[] h, int n, double t)
    {
        for (int level = 1; level < n; level++)
        {
            for (int k = 0; k < n - level; k++)
            {
                for (int c = 0; c < 4; c++)
                {
                    h[(4 * k) + c] = ((1 - t) * h[(4 * k) + c]) + (t * h[(4 * (k + 1)) + c]);
                }
            }
        }
    }
}
