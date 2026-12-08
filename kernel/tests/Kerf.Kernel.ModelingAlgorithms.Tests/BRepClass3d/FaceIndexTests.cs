// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Engine.Classification;
using Kerf.Engine.Healing.Build;
using Kerf.Engine.Intersection.CurveSurface;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Kernel.ModelingData.Tests;
using Kerf.Topology;
using Xunit.Abstractions;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepClass3d;

/// <summary>
/// Decision 2702: the solid classifier's lines ask only the faces they can reach (<c>FaceIndex</c>), and every point is
/// classified as by the walk of every face: the same state, deciding face, undecided message and route, line by line.
/// </summary>
public sealed class FaceIndexTests : IDisposable
{
    private readonly ITestOutputHelper output;

    // Each test starts and ends with the default: the index from 32 faces, every face's box its own
    public FaceIndexTests(ITestOutputHelper output)
    {
        this.output = output;
        Dispose();
    }

    public void Dispose()
    {
        SolidExplorer.s_indexFrom = 0;
        CurveSurfaceIntersector.s_boxUnknown = null;
    }

    public static IEnumerable<object[]> Cases() => ClassifierSweep.Names();

    // The index on every shape it may be used for (b), or on none (not b)
    private static void Indexed(bool b) => SolidExplorer.s_indexFrom = b ? 1 : int.MaxValue;

    [Theory]
    [MemberData(nameof(Cases))]
    public void Every_point_is_classified_as_by_the_walk_of_every_face(string name)
    {
        Shape shape = ClassifierSweep.Shape(name);
        int lines = FaceIndex.s_lines, asked = FaceIndex.s_asked;
        ClassifierSweep.Report report = ClassifierSweep.Compare(shape, Indexed);
        lines = FaceIndex.s_lines - lines;
        asked = FaceIndex.s_asked - asked;
        output.WriteLine($"{name}: {report.Points} points, {report.On} on, {report.Retried} retried, {report.Fallback} past every line, {report.Unknown} unknown; {lines} lines indexed asking {(lines == 0 ? 0 : (double)asked / lines):F1} faces each of {Walked(shape)}; walked {report.SecondsA:F2} s, indexed {report.SecondsB:F2} s");
        Assert.True(report.Differences.Count == 0, string.Join("\n", report.Differences));
        // The comparison means something only where the index was used
        if (Walked(shape) > 0 && report.Points > 0)
        {
            Assert.True(lines > 0, "the index wasn't used");
        }

        // The point at infinity, which finds a solid's orientation, by the faces a probing line can reach: its state, whether
        // it failed, and the face that decided
        foreach (Shape oriented in new[] { shape, shape.Reversed() })
        {
            Indexed(false);
            (string walked, Face walkedFace) = Infinite(oriented);
            Indexed(true);
            (string indexed, Face indexedFace) = Infinite(oriented);
            Indexed(false);
            Assert.Equal(walked, indexed);
            Assert.True(walkedFace.IsDefault == indexedFace.IsDefault && (walkedFace.IsDefault || walkedFace.IsSameAndOriented(indexedFace)), "the deciding face differs");
        }
    }

    private static (string, Face) Infinite(in Shape shape)
    {
        try
        {
            var classifier = new SolidClassifier(shape);
            classifier.PerformInfinitePoint(1e-7);
            return ($"{classifier.StateOrUnknown()} {classifier.Rejected()} {classifier.IsAHoleInSpace}", classifier.Face());
        }
        catch (Exception e) when (Kerf.Engine.Foundation.Refusal.IsFailure(e))
        {
            return (e.GetType().Name + ": " + e.Message, new Face());
        }
    }

    // The faces the classifier's walk meets, shell by shell
    private static int Walked(in Shape shape)
    {
        int walked = 0;
        for (var shells = new Explorer(shape, ShapeKind.Shell); shells.More(); shells.Next())
        {
            for (var faces = new Explorer(shells.Current(), ShapeKind.Face); faces.More(); faces.Next())
            {
                walked++;
            }
        }
        return walked;
    }

    public static IEnumerable<object[]> FallbackCases() =>
        new[] { "generated:plate", "generated:mesh-sphere-cut", "generated:cavity", "generated:cylinder" }.Select(n => new object[] { n });

    /// <summary>
    /// A face whose box can't be had is the whole space (decision 2977): every line asks it. Every third face is made one,
    /// and the points are still classified as by the walk.
    /// </summary>
    [Theory]
    [MemberData(nameof(FallbackCases))]
    public void Faces_whose_box_is_the_whole_space_are_asked_by_every_line(string name)
    {
        Shape shape = ClassifierSweep.Shape(name);
        var picked = new HashSet<Shape>(ShapeHasher.Instance);
        int k = 0;
        for (var faces = new Explorer(shape, ShapeKind.Face); faces.More(); faces.Next())
        {
            if (k++ % 3 == 0)
            {
                picked.Add(faces.Current());
            }
        }

        CurveSurfaceIntersector.s_boxUnknown = face => picked.Contains(face);
        try
        {
            ClassifierSweep.Report report = ClassifierSweep.Compare(shape, Indexed, seed: 3);
            output.WriteLine($"{name}: {report.Points} points, {picked.Count} faces whole");
            Assert.True(report.Differences.Count == 0, string.Join("\n", report.Differences));

            // And the index holds them among the faces every line asks
            Indexed(true);
            var explorer = new SolidExplorer(shape);
            FaceIndex index = explorer.IndexForALine()!;
            var candidates = new List<int>();
            index.Candidates(new Line3D(new Point3D(1e6, 1e6, 1e6), new Direction3D(1, 0, 0)), 0, 1, candidates);
            Assert.Equal(Enumerable.Range(0, index.Count).Where(i => picked.Contains(index.Face(i))), candidates.Where(i => picked.Contains(index.Face(i))));
            Assert.True(candidates.All(i => picked.Contains(index.Face(i)) || TorusOrOther(index.Face(i))));
        }
        finally
        {
            CurveSurfaceIntersector.s_boxUnknown = null;
            Indexed(false);
        }
    }

    // A face no tree holds: a torus or a surface that is neither elementary nor a spline whose poles bound it
    private static bool TorusOrOther(in Face face) =>
        new Kerf.Engine.Topology.Adaptors.FaceSurfaceAdaptor(face, false).GetType() is not (SurfaceKind.Plane or SurfaceKind.Cylinder
            or SurfaceKind.Cone or SurfaceKind.Sphere);

    /// <summary>
    /// The guard on the claim the index rests on: for faces of every kind and lines every way, a face the index leaves out of
    /// a line is one whose intersector's first test says the line misses it, and whose <c>Perform</c> finds nothing, done,
    /// with its flag of a line found parallel clear; and a face the index keeps is one that test doesn't rule out.
    /// </summary>
    [Theory]
    [InlineData("generated:plate")]
    [InlineData("generated:sphere-cavity")]
    [InlineData("generated:mesh-sphere-cut")]
    [InlineData("modeling/tests/Kerf.Modeling.Tests/Reference/Exchange/loft.brep")]
    [InlineData("modeling/tests/Kerf.Modeling.Tests/Reference/Exchange/fillet.brep")]
    [InlineData("kernel/tests/Kerf.Kernel.ModelingAlgorithms.Tests/BRepClass3d/Issues/1703-teeth.bbrep")]
    [InlineData("kernel/tests/Kerf.Kernel.PublicApi.Tests/Fixtures/sheets-through-disc.brep")]
    public void The_index_leaves_out_exactly_the_faces_whose_first_test_misses(string name)
    {
        Shape shape = ClassifierSweep.Shape(name);
        Indexed(true);
        try
        {
            var explorer = new SolidExplorer(shape);
            FaceIndex index = explorer.IndexForALine()!;
            var box = new Kerf.Engine.Geometry.Bounds.Box();
            Kerf.Engine.Measurement.Bounds.Add(shape, ref box);
            box.Get(out double x0, out double y0, out double z0, out double x1, out double y1, out double z1);
            double size = Math.Sqrt((x1 - x0) * (x1 - x0) + (y1 - y0) * (y1 - y0) + (z1 - z0) * (z1 - z0));
            var random = new Random(11);
            var candidates = new List<int>();
            int left = 0, kept = 0;
            for (int n = 0; n < 60; n++)
            {
                var from = new Point3D(x0 + (x1 - x0) * random.NextDouble(), y0 + (y1 - y0) * random.NextDouble(), z0 + (z1 - z0) * random.NextDouble());
                var along = new Vector3D(random.NextDouble() - 0.5, random.NextDouble() - 0.5, random.NextDouble() - 0.5);
                // Along an axis too, where the slab test's division by a direction's part is by nothing
                if (n % 6 == 0)
                {
                    along = new Vector3D(0, 0, 1);
                }
                var line = new Line3D(from, new Direction3D(along));
                double low = -size * random.NextDouble() * 0.1, high = size * random.NextDouble();
                index.Candidates(line, low, high, candidates);
                var asked = new HashSet<int>(candidates);
                for (int k = 0; k < index.Count; k++)
                {
                    CurveSurfaceIntersector intersector = explorer.Intersector(index.Face(k));
                    CurveSurfaceIntersector.ReachKind kind = intersector.Reach(out _, out _, out _, out _, out _, out _);
                    bool misses = kind switch
                    {
                        CurveSurfaceIntersector.ReachKind.Segment => intersector.MissesFace(line, low, high),
                        CurveSurfaceIntersector.ReachKind.Line => intersector.MissesHullBox(line),
                        _ => false,
                    };
                    Assert.Equal(!misses, asked.Contains(k));
                    if (misses)
                    {
                        left++;
                        // A fresh intersector, as one a new classifier makes, asked the line where its own first test misses
                        var fresh = new CurveSurfaceIntersector(index.Face(k), Kerf.Engine.Foundation.Precision.Confusion(), true, false);
                        fresh.Perform(line, low, high);
                        Assert.True(fresh.IsDone && fresh.PntCount == 0 && !fresh.IsParallel, $"face {k} left out but found {fresh.PntCount}");
                    }
                    else
                    {
                        kept++;
                    }
                }
            }
            output.WriteLine($"{name}: {index.Count} faces, {left} left out of lines and {kept} kept");
            Assert.True(left > 0);
        }
        finally
        {
            Indexed(false);
        }
    }

    /// <summary>
    /// Below <see cref="SolidExplorer.IndexFrom"/> faces the walk asks every face; from it on, the index is used. Prisms of 31,
    /// 32 and 33 faces either side of the default of 32 are classified as by the walk.
    /// </summary>
    [Theory]
    [InlineData(29, false)]
    [InlineData(30, true)]
    [InlineData(31, true)]
    public void The_index_is_used_from_32_faces(int sides, bool indexed)
    {
        Assert.Equal(32, SolidExplorer.IndexFrom);
        Shape prism = ClassifierSweep.Prism(sides, 5, 3);
        Assert.Equal(sides + 2, Walked(prism));
        int lines = FaceIndex.s_lines;
        ClassifierSweep.Report report = ClassifierSweep.Compare(prism, b => SolidExplorer.s_indexFrom = b ? 0 : int.MaxValue, seed: 5);
        Assert.True(report.Differences.Count == 0, string.Join("\n", report.Differences));
        Assert.Equal(indexed, FaceIndex.s_lines > lines);
    }

    /// <summary>
    /// The index is kept only for a frozen shape, and never used inside a working overlay, where a frozen shape can read as its
    /// working copy: a classifier whose index was made outside an overlay walks every face inside one, after an edit there,
    /// and classifies as a new classifier made there does. A shape that isn't frozen is never indexed.
    /// </summary>
    [Fact]
    public void No_index_is_used_inside_a_working_overlay_or_for_a_shape_not_frozen()
    {
        Dispose();
        Shape mesh = ClassifierSweep.MeshSphere(9, 12, 5);
        Assert.True(mesh.TShape()!.IsFrozen);
        var kept = new SolidClassifier(mesh);
        var inside = new Point3D(0.3, 0.2, 0.1);
        kept.Perform(inside, 1e-7);
        Assert.Equal(Containment.In, kept.State());
        int lines = FaceIndex.s_lines;
        kept.Perform(new Point3D(9, 0, 0), 1e-7);
        Assert.True(FaceIndex.s_lines > lines, "the index wasn't used outside the overlay");

        var builder = new BrepBuilder();
        using (var overlay = WorkingOverlay.Begin(mesh))
        {
            // A face's tolerance raised in the overlay, which reads through to the classifiers there
            Face face = ShapeCasts.Face(new Explorer(mesh, ShapeKind.Face).Current());
            builder.UpdateFace(face, 1e-2);
            lines = FaceIndex.s_lines;
            foreach (Point3D p in ClassifierSweep.Points(mesh, 7, 8).Select(t => t.Item1).Take(60))
            {
                Indexed(false);
                ClassifierSweep.Outcome walked = ClassifierSweep.Classify(new SolidClassifier(mesh), p, 1e-7);
                Indexed(true);
                ClassifierSweep.Outcome keptOutcome = ClassifierSweep.Classify(kept, p, 1e-7);
                Indexed(false);
                Assert.True(walked.SameAs(keptOutcome), $"{p}: {walked} against {keptOutcome}");
            }
            Assert.Equal(lines, FaceIndex.s_lines);
            overlay.Finish(mesh);
        }

        // A box a builder made and nothing froze
        Shape loose = TestShapes.Box(4, 5, 6);
        Assert.False(loose.TShape()!.IsFrozen);
        Indexed(true);
        try
        {
            Assert.Null(new SolidExplorer(loose).IndexForALine());
        }
        finally
        {
            Indexed(false);
        }
    }

    /// <summary>
    /// The index can't outlive the intersectors it holds (decision 2702): giving a face any other intersector drops it,
    /// and putting back the one it holds keeps it.
    /// </summary>
    [Fact]
    public void Giving_a_face_another_intersector_drops_the_index()
    {
        Shape mesh = ClassifierSweep.MeshSphere(9, 12, 5);
        var explorer = new SolidExplorer(mesh);
        FaceIndex index = explorer.IndexForALine()!;
        Assert.NotNull(index);
        var put = typeof(SolidExplorer).GetMethod("PutIntersector", System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Instance)!;
        var held = typeof(SolidExplorer).GetField("_faceIndex", System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Instance)!;
        Face face = index.Face(3);
        CurveSurfaceIntersector own = explorer.Intersector(face);

        put.Invoke(explorer, [(Shape)face, own]);
        Assert.Same(index, held.GetValue(explorer));

        put.Invoke(explorer, [(Shape)face, new CurveSurfaceIntersector(face, Kerf.Engine.Foundation.Precision.Confusion(), false, false)]);
        Assert.Null(held.GetValue(explorer));
        FaceIndex again = explorer.IndexForALine()!;
        Assert.NotSame(index, again);
        Assert.True(again.Holds(face, explorer.Intersector(face)));
    }

    /// <summary>
    /// What the index is for: on a polyhedral sphere of 4,800 faces a line asks a few faces, not all of them. Counted, not
    /// timed, so that it holds on a loaded machine.
    /// </summary>
    [Fact]
    public void A_line_through_a_mesh_of_thousands_of_faces_asks_a_few()
    {
        Dispose();
        Shape mesh = ClassifierSweep.MeshSphere(41, 60, 20);
        Assert.Equal(4800, Walked(mesh));
        var classifier = new SolidClassifier(mesh);
        var random = new Random(2);
        int lines = FaceIndex.s_lines, asked = FaceIndex.s_asked;
        int inside = 0;
        for (int n = 0; n < 200; n++)
        {
            var p = new Point3D(random.NextDouble() * 50 - 25, random.NextDouble() * 50 - 25, random.NextDouble() * 50 - 25);
            classifier.Perform(p, 1e-7);
            inside += classifier.State() == Containment.In ? 1 : 0;
        }
        lines = FaceIndex.s_lines - lines;
        asked = FaceIndex.s_asked - asked;
        output.WriteLine($"{lines} lines, {(double)asked / lines:F1} faces asked each, {inside} inside");
        Assert.True(lines >= 200);
        Assert.True(asked < 40 * lines, $"{(double)asked / lines:F1} faces asked a line");
        Assert.True(inside > 20);
    }
}
