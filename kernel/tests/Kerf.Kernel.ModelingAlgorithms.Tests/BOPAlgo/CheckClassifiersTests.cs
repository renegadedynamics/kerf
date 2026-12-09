// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Classification;
using Kerf.Engine.Topology;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// A Boolean check's classifiers share their faces' intersectors (decision 47001), and its proofs one 2D classifier a face
/// (decision 47002): each point gets what classifiers of their own give it, in any order, each face's are made once in a check,
/// and they're used one thread at a time, under a lock, or another thread is given a 2D classifier of its own.
/// </summary>
public class CheckClassifiersTests
{
    private static readonly BooleanOptions Unchecked = new() { CheckResult = false, Simplify = false };

    private static Shape Moved(Shape shape, double x, double y, double z) =>
        shape.Moved(new Placement(new Transform3D().WithTranslation(new Vector3D(x, y, z))));

    // A plate with holes and a boss, and what three pins cut from it leave: the result keeps most of the plate's faces
    private static (Shape Plate, Shape[] Pins, Shape Result) Cut()
    {
        Shape plate = Solid.Box(40, 30, 6).Value.Shape;
        for (int i = 0; i < 4; i++)
        {
            plate = plate.Cut(Moved(Solid.Cylinder(2, 10).Value.Shape, 6 + 9 * i, 8, -2)).Value.Shape;
        }
        plate = plate.Fuse(Moved(Solid.Cylinder(5, 6).Value.Shape, 20, 20, 6)).Value.Shape;
        Shape[] pins = [Moved(Solid.Cylinder(1.5, 20).Value.Shape, 8, 22, -5), Moved(Solid.Cylinder(1.5, 20).Value.Shape, 32, 22, -5),
                        Moved(Solid.Sphere(3).Value.Shape, 20, 20, 12)];
        Shape result = BooleanOperations.Cut([plate], pins, Unchecked).Value.Shape;
        return (plate, pins, result);
    }

    // A grid through the plate's box, with points on the faces' planes and the holes' axes, where a ray meets edges
    private static List<Point3D> Points()
    {
        var points = new List<Point3D>();
        for (int i = 0; i <= 16; i++)
        {
            for (int j = 0; j <= 12; j++)
            {
                for (int k = 0; k <= 7; k++)
                {
                    points.Add(new Point3D(-1 + 42 * i / 16.0, -1 + 32 * j / 12.0, -1 + 14 * k / 7.0));
                }
            }
        }
        return points;
    }

    private static Containment Fresh(in Shape shape, in Point3D point)
    {
        var classifier = new SolidClassifier(shape);
        classifier.Perform(point, 1e-7);
        return classifier.StateOrUnknown();
    }

    private static Containment Asked(SolidClassifier classifier, in Point3D point)
    {
        classifier.Perform(point, 1e-7);
        return classifier.StateOrUnknown();
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void Classifiers_sharing_intersectors_give_each_point_what_their_own_give(bool backwards)
    {
        (Shape plate, Shape[] pins, Shape result) = Cut();
        Shape[] shapes = [plate, result, .. pins];
        List<Point3D> points = Points();
        if (backwards)
        {
            points.Reverse();
        }

        FaceIntersectors.s_made = FaceIntersectors.s_shared = 0;
        var intersectors = new FaceIntersectors();
        SolidClassifier[] sharing = [.. shapes.Select(s => new SolidClassifier(s, intersectors))];
        // Each point asked of every shape in turn, so the shapes' walks of the faces they share are interleaved
        foreach (Point3D point in points)
        {
            for (int s = 0; s < shapes.Length; s++)
            {
                Assert.Equal(Fresh(shapes[s], point), Asked(sharing[s], point));
            }
        }
        // The result's explorer took the plate's faces it keeps from the plate's, rather than making them again
        Assert.True(FaceIntersectors.s_shared > 0, "no intersector was shared");
        Assert.True(FaceIntersectors.s_made < shapes.Sum(s => s.AllFaces().Length));
    }

    [Fact]
    public void A_shared_intersector_answers_a_line_as_a_new_one_after_another_shapes_line()
    {
        // The same face's intersector asked by two explorers in turn, each with its own line: what one leaves is set afresh
        (Shape plate, _, Shape result) = Cut();
        var intersectors = new FaceIntersectors();
        var onPlate = new SolidClassifier(plate, intersectors);
        var onResult = new SolidClassifier(result, intersectors);
        List<Point3D> points = Points();
        for (int k = 0; k < points.Count; k++)
        {
            // The plate at one point and the result at another, so their lines differ
            Point3D p = points[k], q = points[points.Count - 1 - k];
            Assert.Equal(Fresh(plate, p), Asked(onPlate, p));
            Assert.Equal(Fresh(result, q), Asked(onResult, q));
        }
    }

    // At most one of each for each face (TShape, placement and orientation) a check's shapes have
    private static int Faces(params Shape[] shapes)
    {
        var faces = new HashSet<Shape>(EqualityComparer<Shape>.Default);
        foreach (Shape shape in shapes)
        {
            for (var explorer = new Explorer(shape, ShapeKind.Face); explorer.More(); explorer.Next())
            {
                faces.Add(explorer.Current());
            }
        }
        return faces.Count;
    }

    [Fact]
    public void A_checks_faces_each_get_one_intersector()
    {
        // A cut by several tools: its points through the plate are asked of the plate, the pins and the result, which keeps
        // most of the plate's faces
        (Shape plate, Shape[] pins, Shape result) = Cut();
        FaceIntersectors.s_made = FaceIntersectors.s_shared = 0;
        BooleanVolumes.FaceClassifiers.s_made = 0;
        Assert.Null(BooleanVolumes.Check(BooleanKind.Cut, [plate], pins, result));
        Assert.InRange(FaceIntersectors.s_made, 1, Faces([plate, .. pins, result]));
        Assert.InRange(BooleanVolumes.FaceClassifiers.s_made, 1, Faces([plate, .. pins, result]));
        Assert.True(FaceIntersectors.s_shared > 0, "no intersector was shared");
    }

    [Fact]
    public void A_checks_faces_each_get_one_2D_classifier()
    {
        // A pocket flush with the plate's top: the pocket's top face is asked against the plate's top, in its plane, whose
        // classifier the plate's own points made
        (Shape plate, _, _) = Cut();
        Shape pocket = Moved(Solid.Box(10, 8, 3).Value.Shape, 2, 17, 3);
        Shape result = plate.Cut(pocket, Unchecked).Value.Shape;
        BooleanVolumes.FaceClassifiers.s_made = BooleanVolumes.FaceClassifiers.s_shared = 0;
        Assert.Null(BooleanVolumes.Check(BooleanKind.Cut, [plate], [pocket], result));
        Assert.InRange(BooleanVolumes.FaceClassifiers.s_made, 1, Faces(plate, pocket, result));
        Assert.True(BooleanVolumes.FaceClassifiers.s_shared > 0, "no 2D classifier was shared");
    }

    [Fact]
    public void A_2D_classifier_given_again_answers_as_a_new_one()
    {
        (Shape plate, _, Shape result) = Cut();
        var classifiers = new BooleanVolumes.FaceClassifiers();
        Face[] faces = [.. plate.AllFaces(), .. result.AllFaces(), .. plate.AllFaces()];
        foreach (Face face in faces)
        {
            FaceClassifier2D kept = classifiers.Of(face);
            BrepToolsBounds(face, out double u0, out double u1, out double v0, out double v1);
            for (int i = -1; i <= 11; i++)
            {
                for (int j = -1; j <= 11; j++)
                {
                    var uv = new Point2D(u0 + (u1 - u0) * i / 10, v0 + (v1 - v0) * j / 10);
                    Assert.Equal(new FaceClassifier2D(face, Tolerances.Linear).Perform(uv), kept.Perform(uv));
                }
            }
        }
    }

    private static void BrepToolsBounds(in Face face, out double u0, out double u1, out double v0, out double v1) =>
        Kerf.Engine.Topology.Tools.BrepTools.UVBounds(face, out u0, out u1, out v0, out v1);

    [Fact]
    public void Shared_intersectors_on_several_threads_give_each_point_what_their_own_give()
    {
        // Four threads classify in the plate and its result at once, with classifiers sharing one set, each point under the
        // set's lock as the check's classifiers take it: a thread waits for another, and gets the answer a new classifier gives
        (Shape plate, _, Shape result) = Cut();
        var intersectors = new FaceIntersectors();
        Shape[] shapes = [plate, result];
        SolidClassifier[] sharing = [.. shapes.Select(s => new SolidClassifier(s, intersectors))];
        List<Point3D> points = Points();
        var expected = points.Select(p => shapes.Select(s => Fresh(s, p)).ToArray()).ToList();
        var got = new Containment[points.Count][];
        Parallel.For(0, points.Count, new ParallelOptions { MaxDegreeOfParallelism = 4 }, k =>
        {
            var states = new Containment[shapes.Length];
            for (int s = 0; s < shapes.Length; s++)
            {
                lock (intersectors.Gate)
                {
                    states[s] = Asked(sharing[s], points[k]);
                }
            }
            got[k] = states;
        });
        for (int k = 0; k < points.Count; k++)
        {
            Assert.Equal(expected[k], got[k]);
        }
    }

    [Fact]
    public void A_checks_2D_classifiers_asked_on_another_thread_give_the_same_answers()
    {
        // Another thread is given a classifier of its own, unshared, which answers each point as the check's does
        (Shape plate, _, _) = Cut();
        var classifiers = new BooleanVolumes.FaceClassifiers();
        foreach (Face face in plate.AllFaces())
        {
            FaceClassifier2D mine = classifiers.Of(face);
            FaceClassifier2D? theirs = null;
            var thread = new Thread(() => theirs = classifiers.Of(face));
            thread.Start();
            thread.Join();
            Assert.NotNull(theirs);
            Assert.NotSame(mine, theirs);
            BrepToolsBounds(face, out double u0, out double u1, out double v0, out double v1);
            for (int i = -1; i <= 11; i++)
            {
                for (int j = -1; j <= 11; j++)
                {
                    var uv = new Point2D(u0 + (u1 - u0) * i / 10, v0 + (v1 - v0) * j / 10);
                    Assert.Equal(mine.Perform(uv), theirs!.Perform(uv));
                }
            }
        }
    }

    [Fact]
    public void A_parallel_proofs_sets_share_their_own_intersectors_and_say_what_one_thread_says()
    {
        // Decision 47001 on the proof's workers (InParallel): each set of classifiers it makes shares a set of intersectors of
        // its own, and the check's own set shares the check's; the verdicts are the serial ones
        (Shape plate, Shape[] pins, _) = Cut();
        Shape tool = pins[2];
        var cases = new (BooleanKind Rule, Shape Result)[]
        {
            (BooleanKind.Cut, plate.Cut(tool, Unchecked).Value.Shape),
            (BooleanKind.Fuse, plate.Fuse(tool, Unchecked).Value.Shape),
            (BooleanKind.Intersect, plate.Intersect(tool, Unchecked).Value.Shape),
            // A wrong result: the plate itself for the cut
            (BooleanKind.Cut, plate),
        };
        int inParallel = 0;
        foreach ((BooleanKind rule, Shape result) in cases)
        {
            string? serial, parallel;
            using (ParallelVolumes.Use(false))
            {
                serial = BooleanVolumes.Check(rule, [plate], [tool], result)?.Message;
            }
            using (ParallelVolumes.Use())
            {
                BooleanVolumes.s_proofsInParallel = 0;
                parallel = BooleanVolumes.Check(rule, [plate], [tool], result)?.Message;
                inParallel += BooleanVolumes.s_proofsInParallel;
            }
            Assert.Equal(serial, parallel);
        }
        // The proof did run on its workers, unless this machine runs serially
        Assert.True(Kerf.Engine.Foundation.OsdParallel.IsSerial || inParallel > 0, "no proof ran in parallel");
    }
}
