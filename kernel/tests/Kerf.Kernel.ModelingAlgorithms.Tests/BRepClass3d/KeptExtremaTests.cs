// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Engine.Classification;
using Kerf.Engine.Extrema;
using Kerf.Engine.Geometry.Adaptors;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Kernel.ModelingData.Tests;
using Kerf.Topology;
using Xunit.Abstractions;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepClass3d;

/// <summary>
/// Decision 2745 (perf finding 10): <c>SolidExplorer.OtherSegment</c> keeps each face's point-surface extrema, whose sample
/// grid of the whole surface depends on the face alone, for the face's next point, where it made a new one for every face and
/// point. Every point of the classifier's sweep is classified the same both ways, by the same route, and the extrema kept give
/// the same solutions, bit for bit, as new ones.
/// </summary>
public class KeptExtremaTests(ITestOutputHelper output)
{
    public static IEnumerable<object[]> Cases() => ClassifierSweep.Names().Concat(Splines.Keys.Select(k => new object[] { k }));

    // B-spline solids (NurbsConvert), which OtherSegment's extrema sample, as the sweep's files have few of
    private static readonly Dictionary<string, Func<Shape>> Splines = new(StringComparer.Ordinal)
    {
        ["spline:box"] = () => Spline(Primitives.Box(10, 7, 4).Value.Shape),
        ["spline:cylinder"] = () => Spline(Primitives.Cylinder(3, 8).Value.Shape),
        ["spline:sphere"] = () => Spline(Primitives.Sphere(5).Value.Shape),
        ["spline:torus"] = () => Spline(Primitives.Torus(6, 1.5).Value.Shape),
        ["spline:cone"] = () => Spline(Primitives.Cone(4, 0, 6).Value.Shape),
    };

    private static Shape Spline(Shape s) => new Kerf.Engine.Construction.Api.NurbsConvert(s).Shape();

    // Frozen, as an operation's result is, since only a frozen shape's extrema are kept (an empty shape has nothing to freeze)
    private static Shape Case(string name)
    {
        Shape shape = Splines.TryGetValue(name, out Func<Shape>? make) ? make() : ClassifierSweep.Shape(name);
        return shape.IsNull ? shape : TestShapes.Frozen(shape);
    }

    // The extrema kept (b), or none, as before (not b)
    private static void Kept(bool b) => SolidExplorer.s_extremaNodesKept = b ? 0 : -1;

    [Theory]
    [MemberData(nameof(Cases))]
    public void Every_point_is_classified_as_with_new_extrema_for_each_point(string name)
    {
        Shape shape = Case(name);
        int reused = SolidExplorer.s_extremaReused;
        ClassifierSweep.Report report;
        try
        {
            report = ClassifierSweep.Compare(shape, Kept);
        }
        finally
        {
            SolidExplorer.s_extremaNodesKept = 0;
        }
        reused = SolidExplorer.s_extremaReused - reused;
        output.WriteLine($"{name}: {report.Points} points, {report.On} on, {report.Retried} retried, {report.Fallback} past every line, {report.Unknown} unknown; {reused} extrema kept and used again; new {report.SecondsA:F2} s, kept {report.SecondsB:F2} s");
        Assert.True(report.Differences.Count == 0, string.Join("\n", report.Differences));
    }

    // The sweep's points keep their extrema somewhere, or the comparison above means nothing
    [Fact]
    public void The_sweep_uses_kept_extrema()
    {
        Shape shape = Case("spline:torus");
        int reused = SolidExplorer.s_extremaReused;
        ClassifierSweep.Compare(shape, Kept);
        SolidExplorer.s_extremaNodesKept = 0;
        Assert.True(SolidExplorer.s_extremaReused - reused > 50, $"only {SolidExplorer.s_extremaReused - reused} kept extrema used");
    }

    // The surfaces: of B-spline, analytic and swept solids' faces, swept surfaces of a B-spline (sampled) and of a circle
    // (closed form), whose extrema ExtPS keeps in their own algorithms, and offsets of the B-spline faces (sampled on their
    // basis's knots, the review's N3)
    private static List<Surface> Surfaces()
    {
        var shapes = Splines.Values.Select(m => m()).Concat(
        [
            Primitives.Box(10, 7, 4).Value.Shape, Primitives.Cylinder(3, 8).Value.Shape, Primitives.Sphere(5).Value.Shape,
            Primitives.Torus(6, 1.5).Value.Shape, Primitives.Cone(4, 1, 6).Value.Shape,
        ]);
        var surfaces = new List<Surface>();
        foreach (Shape shape in shapes)
        {
            for (var e = new Explorer(shape, ShapeType.Face); e.More(); e.Next())
            {
                surfaces.Add(Tool.Surface(ShapeCasts.Face(e.Current()))!);
            }
        }
        var spline = new BSplineCurve3D([new(2, 0, -4), new(5, 0, -2), new(3, 0, 1), new(6, 0, 3), new(4, 0, 5)],
            [0, 0.5, 1], [4, 1, 4], 3);
        var circle = new CircleCurve3D(new Frame3D(new Point3D(4, 0, 0), new Direction3D(0, 1, 0)), 1.5);
        var z = new Axis3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1));
        surfaces.Add(new TrimmedSurface(new RevolutionSurface(spline, z), 0, 2 * Math.PI, 0, 1));
        surfaces.Add(new TrimmedSurface(new RevolutionSurface(circle, z), 0, 2 * Math.PI, 0, 2 * Math.PI));
        surfaces.Add(new TrimmedSurface(new ExtrusionSurface(spline, new Direction3D(0.2, 1, 0.1)), 0, 1, -5, 5));
        surfaces.Add(new TrimmedSurface(new ExtrusionSurface(circle, new Direction3D(0, 1, 0)), 0, 2 * Math.PI, -5, 5));
        int offsets = 0;
        foreach (BSplineSurface bspline in surfaces.OfType<BSplineSurface>().ToList())
        {
            try
            {
                surfaces.Add(new OffsetSurface(bspline, 0.5));
                offsets++;
            }
            catch (Exception)
            {
                // A surface that can't be offset (its poles' singular corners) is left out
            }
        }
        Assert.True(offsets >= 4, $"only {offsets} offset surfaces");
        return surfaces;
    }

    /// <summary>
    /// The extrema as OtherSegment asks them of the surfaces above, at points through and around them: one algorithm kept for
    /// the surface against a new one for each point, every solution's parameters, point and square distance the same bit for
    /// bit, in the same order.
    /// </summary>
    [Fact]
    public void A_kept_algorithm_gives_each_point_what_a_new_one_does()
    {
        double tol = Kerf.Engine.Foundation.Precision.PConfusion();
        var random = new Random(6301);
        int compared = 0, solutions = 0;
        foreach (Surface surface in Surfaces())
        {
            {
                ExtPS? kept = null;
                for (int k = 0; k < 40; k++)
                {
                    var p = new Point3D(random.NextDouble() * 30 - 15, random.NextDouble() * 30 - 15, random.NextDouble() * 30 - 15);
                    var fresh = new ExtPS(p, new SurfaceAdaptor(surface), tol, tol, ExtFlag.ExtFlag_MIN);
                    if (kept is null)
                    {
                        kept = new ExtPS(p, new SurfaceAdaptor(surface), tol, tol, ExtFlag.ExtFlag_MIN);
                    }
                    else
                    {
                        kept.Perform(p);
                    }
                    Assert.Equal(fresh.IsDone, kept.IsDone);
                    if (!fresh.IsDone)
                    {
                        continue;
                    }
                    Assert.Equal(fresh.ExtCount, kept.ExtCount);
                    for (int i = 1; i <= fresh.ExtCount; i++)
                    {
                        fresh.Point(i).Parameter(out double u0, out double v0);
                        kept.Point(i).Parameter(out double u1, out double v1);
                        Assert.Equal(BitConverter.DoubleToInt64Bits(u0), BitConverter.DoubleToInt64Bits(u1));
                        Assert.Equal(BitConverter.DoubleToInt64Bits(v0), BitConverter.DoubleToInt64Bits(v1));
                        Assert.Equal(BitConverter.DoubleToInt64Bits(fresh.SquareDistance(i)), BitConverter.DoubleToInt64Bits(kept.SquareDistance(i)));
                        Point3D a = fresh.Point(i).Value(), b = kept.Point(i).Value();
                        Assert.True(a.X.Equals(b.X) && a.Y.Equals(b.Y) && a.Z.Equals(b.Z));
                        solutions++;
                    }
                    compared++;
                }
            }
        }
        output.WriteLine($"{compared} points compared, {solutions} solutions");
        Assert.True(solutions > 1000);
    }

    /// <summary>
    /// BRepExtrema's distance from a C0 edge to a face asks the face's extrema at each end of the edge's C1 intervals: one
    /// ExtPF initialised with the face and performed for each end gives each what a new one does, bit for bit (decision 2745).
    /// </summary>
    [Fact]
    public void A_kept_face_extrema_gives_each_vertex_what_a_new_one_does()
    {
        var shapes = Splines.Values.Select(m => m()).Concat([Primitives.Sphere(5).Value.Shape, Primitives.Torus(6, 1.5).Value.Shape]);
        var random = new Random(6302);
        int compared = 0, solutions = 0;
        foreach (Shape shape in shapes)
        {
            for (var e = new Explorer(shape, ShapeType.Face); e.More(); e.Next())
            {
                Face face = ShapeCasts.Face(e.Current());
                var kept = new Kerf.Engine.Measurement.Distance.ExtPF();
                kept.Initialize(face);
                for (int k = 0; k < 30; k++)
                {
                    var p = new Point3D(random.NextDouble() * 30 - 15, random.NextDouble() * 30 - 15, random.NextDouble() * 30 - 15);
                    Vertex v = new Kerf.Engine.Construction.Api.MakeVertex(p).InternalVertex();
                    var fresh = new Kerf.Engine.Measurement.Distance.ExtPF(v, face);
                    kept.Perform(v, face);
                    Assert.Equal(fresh.IsDone, kept.IsDone);
                    Assert.Equal(fresh.ExtCount, kept.ExtCount);
                    for (int i = 1; i <= fresh.ExtCount; i++)
                    {
                        fresh.Parameter(i, out double u0, out double v0);
                        kept.Parameter(i, out double u1, out double v1);
                        Assert.Equal(BitConverter.DoubleToInt64Bits(u0), BitConverter.DoubleToInt64Bits(u1));
                        Assert.Equal(BitConverter.DoubleToInt64Bits(v0), BitConverter.DoubleToInt64Bits(v1));
                        Assert.Equal(BitConverter.DoubleToInt64Bits(fresh.SquareDistance(i)), BitConverter.DoubleToInt64Bits(kept.SquareDistance(i)));
                        solutions++;
                    }
                    compared++;
                }
            }
        }
        output.WriteLine($"{compared} vertices compared, {solutions} solutions");
        Assert.True(solutions > 100);
    }

    // Nothing is kept for a shape that isn't frozen (an algorithm may change it between points), nor inside a working overlay
    // (where a frozen TShape can read as its working copy), nor past the bound
    [Fact]
    public void Extrema_are_kept_only_for_a_frozen_shape_outside_an_overlay_and_within_the_bound()
    {
        Shape unfrozen = (Shape)TestShapes.Box(10, 7, 4);
        Assert.False(unfrozen.TShape()!.IsFrozen);
        int reused = SolidExplorer.s_extremaReused;
        var classifier = new SolidClassifier(unfrozen);
        for (int k = 0; k < 20; k++)
        {
            classifier.Perform(new Point3D(0.1 * k, 0.2, 0.3), 1e-7);
        }
        Assert.Equal(reused, SolidExplorer.s_extremaReused);

        Shape frozen = TestShapes.Frozen(Spline(Primitives.Sphere(5).Value.Shape));
        using (WorkingOverlay.Begin(frozen))
        {
            classifier = new SolidClassifier(frozen);
            for (int k = 0; k < 20; k++)
            {
                classifier.Perform(new Point3D(0.1 * k, 0.2, 0.3), 1e-7);
            }
        }
        Assert.Equal(reused, SolidExplorer.s_extremaReused);

        try
        {
            SolidExplorer.s_extremaNodesKept = 1;
            classifier = new SolidClassifier(frozen);
            for (int k = 0; k < 20; k++)
            {
                classifier.Perform(new Point3D(0.1 * k, 0.2, 0.3), 1e-7);
            }
            Assert.Equal(reused, SolidExplorer.s_extremaReused);

            SolidExplorer.s_extremaNodesKept = 0;
            classifier = new SolidClassifier(frozen);
            for (int k = 0; k < 20; k++)
            {
                classifier.Perform(new Point3D(0.1 * k, 0.2, 0.3), 1e-7);
            }
            Assert.True(SolidExplorer.s_extremaReused > reused);
        }
        finally
        {
            SolidExplorer.s_extremaNodesKept = 0;
        }
    }

    // Classifiers of frozen B-spline solids, each asked a few points so that it keeps its faces' grids
    [System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.NoInlining)]
    private static List<SolidClassifier> Asked(int count, Action<ExtremaBudget>? check, ExtremaBudget budget)
    {
        var classifiers = new List<SolidClassifier>();
        for (int k = 0; k < count; k++)
        {
            Shape shape = TestShapes.Frozen(Spline(Primitives.Sphere(3 + 0.1 * k).Value.Shape));
            var classifier = new SolidClassifier(shape);
            for (int i = 0; i < 4; i++)
            {
                classifier.Perform(new Point3D(0.3 * i, 0.2, 0.1), 1e-7);
            }
            classifiers.Add(classifier);
            check?.Invoke(budget);
        }
        return classifiers;
    }

    [System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.NoInlining)]
    private static void AskedAndDropped(int count, ExtremaBudget budget) => Asked(count, null, budget);

    /// <summary>
    /// The review's S1: the grids every explorer keeps fit one budget across shapes, the classifiers kept alive or not; an
    /// explorer gives its nodes back when it forgets its shape, and those of an explorer collected are given back when a grid
    /// next doesn't fit.
    /// </summary>
    [Fact]
    public void The_grids_kept_across_shapes_fit_the_process_budget()
    {
        // Room for three spheres' grids: the first sphere's grid sets the size
        var probe = new ExtremaBudget(long.MaxValue);
        SolidExplorer.s_extremaBudget = probe;
        try
        {
            List<SolidClassifier> one = Asked(1, null, probe);
            long grid = probe.Nodes;
            Assert.True(grid > 0, "a sphere kept no grid");
            GC.KeepAlive(one);

            var budget = new ExtremaBudget(3 * grid + grid / 2);
            SolidExplorer.s_extremaBudget = budget;
            int reused = SolidExplorer.s_extremaReused;
            List<SolidClassifier> alive = Asked(12, b => Assert.True(b.Nodes <= b.Most, $"{b.Nodes} nodes kept, past {b.Most}"), budget);
            Assert.True(budget.Nodes > 0 && budget.Nodes <= budget.Most);
            // Those that fitted reuse their grids; the rest are made for each point, as before
            Assert.True(SolidExplorer.s_extremaReused > reused);

            // Forgetting a shape gives its nodes back
            long before = budget.Nodes;
            foreach (SolidClassifier classifier in alive)
            {
                classifier.Destroy();
            }
            Assert.Equal(0, budget.Nodes);
            Assert.True(before > 0);
            GC.KeepAlive(alive);

            // Classifiers dropped, not destroyed: their nodes count until collected, and are given back when a grid next
            // doesn't fit
            AskedAndDropped(12, budget);
            Assert.True(budget.Nodes > 0 && budget.Nodes <= budget.Most);
            GC.Collect();
            GC.WaitForPendingFinalizers();
            GC.Collect();
            List<SolidClassifier> after = Asked(3, null, budget);
            Assert.True(budget.Nodes <= 3 * grid, $"{budget.Nodes} nodes kept after the dropped explorers were collected");
            GC.KeepAlive(after);
        }
        finally
        {
            SolidExplorer.s_extremaBudget = null;
        }
    }

    /// <summary>
    /// Under a budget of 2,500 nodes (one 46 by 46 grid at most), every point of the B-spline solids is classified as with none
    /// kept. The torus and the box keep some of their grids and make the rest for each point; the sphere's degenerate isos give
    /// it grids of more than the budget, so it keeps none, which is the case of a budget already full (review 2 of lane P10, R2-1).
    /// </summary>
    [Theory]
    [InlineData("spline:sphere", false)]
    [InlineData("spline:torus", true)]
    [InlineData("spline:box", true)]
    public void Every_point_is_classified_alike_under_a_small_budget(string name, bool keepsSome)
    {
        Shape shape = Case(name);
        var small = new ExtremaBudget(2_500);
        ClassifierSweep.Report report;
        try
        {
            report = ClassifierSweep.Compare(shape, kept =>
            {
                SolidExplorer.s_extremaNodesKept = kept ? 0 : -1;
                SolidExplorer.s_extremaBudget = kept ? small : null;
            });
        }
        finally
        {
            SolidExplorer.s_extremaNodesKept = 0;
            SolidExplorer.s_extremaBudget = null;
        }
        output.WriteLine($"{name}: {report.Points} points, {small.Nodes} nodes kept of {small.Most}");
        Assert.True(report.Differences.Count == 0, string.Join(Environment.NewLine, report.Differences));
        Assert.True(small.Nodes <= small.Most);
        // Kept and not kept mixed where the case says so, or the comparison above would say nothing of a small budget
        Assert.Equal(keepsSome, small.Nodes > 0);
    }

    /// <summary>
    /// Decision 7704 (review 2 of lane P10, R2-3): a classifier kept with its shape for later points keeps its grids only while
    /// every explorer's together hold less than half the budget, so short-lived ones always have half; and it classifies as one
    /// that keeps none.
    /// </summary>
    [Fact]
    public void A_classifier_kept_for_later_keeps_grids_only_in_half_the_budget()
    {
        Shape shape = TestShapes.Frozen(Spline(Primitives.Sphere(3).Value.Shape));
        Point3D[] points = [.. Enumerable.Range(0, 6).Select(static i => new Point3D(0.4 * i, 0.2, -0.1 * i))];
        var probe = new ExtremaBudget(long.MaxValue);
        SolidExplorer.s_extremaBudget = probe;
        try
        {
            var plain = new SolidClassifier(shape);
            Containment[] states = [.. points.Select(p => { plain.Perform(p, 1e-7); return plain.StateOrUnknown(); })];
            long grid = probe.Nodes;
            Assert.True(grid > 0, "a sphere kept no grid");
            plain.Destroy();

            // A budget the grid fits, but not in half of it: kept for later, nothing is kept; otherwise it is
            var budget = new ExtremaBudget(grid + grid / 2);
            SolidExplorer.s_extremaBudget = budget;
            var later = new SolidClassifier(shape) { KeptForLater = true };
            Assert.Equal(states, points.Select(p => { later.Perform(p, 1e-7); return later.StateOrUnknown(); }));
            Assert.Equal(0, budget.Nodes);
            var now = new SolidClassifier(shape);
            Assert.Equal(states, points.Select(p => { now.Perform(p, 1e-7); return now.StateOrUnknown(); }));
            Assert.Equal(grid, budget.Nodes);
            now.Destroy();
            later.Destroy();

            // In a budget whose half the grid fits, one kept for later keeps it too
            budget = new ExtremaBudget(3 * grid);
            SolidExplorer.s_extremaBudget = budget;
            later = new SolidClassifier(shape) { KeptForLater = true };
            Assert.Equal(states, points.Select(p => { later.Perform(p, 1e-7); return later.StateOrUnknown(); }));
            Assert.Equal(grid, budget.Nodes);
            later.Destroy();
        }
        finally
        {
            SolidExplorer.s_extremaBudget = null;
        }
    }

    /// <summary>
    /// Decision 7704 (R2-3): the Boolean volume check destroys the classifiers its proofs made when it's done, so the nodes of
    /// the grids they kept go back to the budget at once, not when the collector takes them.
    /// </summary>
    [Fact]
    public void The_volume_check_gives_its_classifiers_grids_back_when_done()
    {
        Shape torus = TestShapes.Frozen(Spline(Primitives.Torus(6, 1.5).Value.Shape));
        Shape box = TestShapes.Frozen(Spline(Primitives.Box(8, 8, 8).Value.Shape).Moved(new Placement(new Transform3D().WithTranslation(new Vector3D(1, 1, -4)))));
        Shape cut = Kerf.Booleans.BooleanOperations.Cut([torus], [box], new Kerf.Booleans.BooleanOptions { CheckResult = false }).Value.Shape;
        var budget = new ExtremaBudget(1L << 22);
        SolidExplorer.s_extremaBudget = budget;
        int reused = SolidExplorer.s_extremaReused;
        try
        {
            Assert.Null(Kerf.Booleans.BooleanVolumes.Check(Kerf.Booleans.BooleanVolumeRule.Cut, [torus], [box], cut));
        }
        finally
        {
            SolidExplorer.s_extremaBudget = null;
        }
        // Its classifiers kept grids and used them again, and gave them back
        Assert.True(SolidExplorer.s_extremaReused > reused, "the check kept no grid");
        Assert.Equal(0, budget.Nodes);
    }
}
