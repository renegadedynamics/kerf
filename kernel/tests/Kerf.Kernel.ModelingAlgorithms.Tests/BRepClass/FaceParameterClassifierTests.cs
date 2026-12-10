// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Classification;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepClass;

/// <summary>
/// Decision 3025: <c>face.ParameterClassifier(tolerance)</c> classifies many points of a face with its wires sampled once, each
/// point as <c>Face.Classify(Point2D)</c> and a new <see cref="FaceClassifier2D"/> give it, in any order and on several threads;
/// it is kept only by its holder (nothing keeps it with the face).
/// </summary>
public class FaceParameterClassifierTests
{
    private static Shape Moved(Shape shape, double x, double y, double z) =>
        shape.Moved(new Placement(new Transform3D().WithTranslation(new Vector3D(x, y, z))));

    // A plate with holes and a boss: planes with holes in them, cylinders with seams
    private static Shape Part()
    {
        Shape plate = Solid.Box(40, 30, 6).Value.Shape;
        for (int i = 0; i < 4; i++)
        {
            plate = plate.Cut(Moved(Solid.Cylinder(2, 10).Value.Shape, 6 + 9 * i, 8, -2)).Value.Shape;
        }
        return plate.Fuse(Moved(Solid.Cylinder(5, 6).Value.Shape, 20, 20, 6)).Value.Shape;
    }

    // A grid over the face's parameters and a little past them, with points on its edges' lines
    private static List<Point2D> Grid(Face face)
    {
        Kerf.Engine.Topology.Tools.BrepTools.UVBounds(face, out double u1, out double u2, out double v1, out double v2);
        double du = u2 - u1, dv = v2 - v1;
        var points = new List<Point2D>();
        for (int i = 0; i <= 12; i++)
        {
            for (int j = 0; j <= 12; j++)
            {
                points.Add(new Point2D(u1 - 0.1 * du + 1.2 * du * i / 12, v1 - 0.1 * dv + 1.2 * dv * j / 12));
            }
        }
        return points;
    }

    private static Containment Fresh(in Face face, in Point2D uv, double tolerance = Tolerances.Linear) =>
        new FaceClassifier2D(face, tolerance).Perform(uv);

    [Fact]
    public void Each_point_gets_a_new_classifiers_state_in_any_order_and_at_any_tolerance()
    {
        Shape part = Part();
        int inside = 0, outside = 0;
        foreach (Face face in part.AllFaces())
        {
            foreach (Face f in new[] { face, (Face)((Shape)face).Reversed() })
            {
                foreach (double tolerance in new[] { Tolerances.Linear, 1e-3 })
                {
                    List<Point2D> grid = Grid(f);
                    FaceParameterClassifier classifier = f.ParameterClassifier(tolerance);
                    Assert.Equal(tolerance, classifier.Tolerance);
                    // Forwards, then backwards, on the one classifier
                    foreach (Point2D uv in grid.Concat(Enumerable.Reverse(grid)))
                    {
                        Containment state = classifier.Classify(uv).Value;
                        Assert.Equal(Fresh(f, uv, tolerance), state);
                        Assert.Equal(f.Classify(uv, tolerance).Value, state);
                        inside += state == Containment.In ? 1 : 0;
                        outside += state == Containment.Out ? 1 : 0;
                    }
                }
            }
        }
        Assert.True(inside > 100 && outside > 100, $"{inside} in, {outside} out");
    }

    [Fact]
    public void Threads_sharing_one_classifier_get_a_new_ones_states()
    {
        Shape part = Part();
        foreach (Face face in part.AllFaces())
        {
            List<Point2D> grid = Grid(face);
            Containment[] expected = [.. grid.Select(uv => Fresh(face, uv))];
            FaceParameterClassifier classifier = face.ParameterClassifier();
            var states = new Containment[grid.Count * 4];
            Parallel.For(0, states.Length, new ParallelOptions { MaxDegreeOfParallelism = 4 }, i => states[i] = classifier.Classify(grid[i % grid.Count]).Value);
            for (int i = 0; i < states.Length; i++)
            {
                Assert.Equal(expected[i % grid.Count], states[i]);
            }
        }
    }

    [Fact]
    public void Nothing_keeps_a_classifier_but_its_holder()
    {
        WeakReference held = UsedAndLetGo(out Shape part);
        for (int i = 0; i < 3 && held.IsAlive; i++)
        {
            GC.Collect();
            GC.WaitForPendingFinalizers();
        }
        Assert.False(held.IsAlive, "the classifier is still reachable after its holder let it go, while its face lives");
        GC.KeepAlive(part);
    }

    // Kept out of line, so that nothing of the classifier stays on the test's own stack
    [System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.NoInlining)]
    private static WeakReference UsedAndLetGo(out Shape part)
    {
        part = Part();
        Face face = part.AllFaces()[0];
        FaceParameterClassifier classifier = face.ParameterClassifier();
        foreach (Point2D uv in Grid(face))
        {
            classifier.Classify(uv);
        }
        return new WeakReference(classifier);
    }

    [Fact]
    public void A_face_without_a_surface_is_refused_as_Classify_refuses_it()
    {
        KernelAssert.Throws<ArgumentException>(() => default(Face).ParameterClassifier());
    }
}
