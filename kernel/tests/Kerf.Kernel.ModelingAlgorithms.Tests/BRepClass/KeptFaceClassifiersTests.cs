// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Classification;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepClass;

/// <summary>
/// Decision 5002: a frozen face's 2D classifier is kept with its <c>TShape</c> for the next point asked of it
/// (<c>Face.Classify(Point2D)</c>, <c>KeptFaceClassifiers</c>): each point gets what a new classifier gives it, on one thread or
/// several, and nothing is kept inside a working overlay; another placement, orientation or tolerance has its own.
/// </summary>
public class KeptFaceClassifiersTests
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

    private static Containment Fresh(in Face face, in Point2D uv, double tolerance = Tolerances.Confusion) =>
        new FaceClassifier2D(face, tolerance).Perform(uv);

    [Fact]
    public void Points_asked_one_at_a_time_share_a_classifier_and_get_a_new_ones_states()
    {
        Shape part = Part();
        var faces = part.AllFaces();
        KeptFaceClassifiers.s_made = 0;
        KeptFaceClassifiers.s_lent = 0;
        int inside = 0, outside = 0, asked = 0;
        foreach (Face face in faces)
        {
            foreach (Point2D uv in Grid(face))
            {
                Containment state = face.Classify(uv);
                Assert.Equal(Fresh(face, uv), state);
                inside += state == Containment.In ? 1 : 0;
                outside += state == Containment.Out ? 1 : 0;
                asked++;
            }
        }
        Assert.True(inside > 100 && outside > 100, $"{inside} in, {outside} out");
        Assert.Equal(faces.Length, KeptFaceClassifiers.s_made);
        Assert.Equal(asked - faces.Length, KeptFaceClassifiers.s_lent);
    }

    [Fact]
    public void Threads_asking_one_part_get_a_new_ones_states()
    {
        Shape part = Part();
        var asks = part.AllFaces().SelectMany(f => Grid(f).Select(uv => (Face: f, UV: uv))).ToList();
        Containment[] expected = [.. asks.Select(a => Fresh(a.Face, a.UV))];
        var states = new Containment[asks.Count * 4];
        Parallel.For(0, states.Length, new ParallelOptions { MaxDegreeOfParallelism = 4 },
                     i => states[i] = asks[i % asks.Count].Face.Classify(asks[i % asks.Count].UV));
        for (int i = 0; i < states.Length; i++)
        {
            Assert.Equal(expected[i % asks.Count], states[i]);
        }
    }

    [Fact]
    public void Nothing_is_kept_in_an_overlay_and_another_placement_orientation_or_tolerance_has_its_own()
    {
        Shape part = Part();
        Face face = part.AllFaces().First(f => Grid(f).Any(uv => Fresh(f, uv) == Containment.In));
        Point2D uv = Grid(face).First(p => Fresh(face, p) == Containment.In);
        Assert.Equal(Containment.In, face.Classify(uv));
        KeptFaceClassifiers.s_made = 0;
        KeptFaceClassifiers.s_lent = 0;
        using (WorkingOverlay.Begin(part))
        {
            Assert.Equal(Containment.In, face.Classify(uv));
            Assert.Equal(Containment.In, face.Classify(uv));
        }
        Assert.Equal((2, 0), (KeptFaceClassifiers.s_made, KeptFaceClassifiers.s_lent));

        // Kept again outside the overlay
        Assert.Equal(Containment.In, face.Classify(uv));
        Assert.Equal((2, 1), (KeptFaceClassifiers.s_made, KeptFaceClassifiers.s_lent));

        // Moved, reversed and with another tolerance: a classifier of each one's own, each then kept
        Face moved = (Face)Moved(face, 100, 0, 0);
        Face reversed = (Face)((Shape)face).Reversed();
        foreach (var (f, tolerance) in new[] { (moved, Tolerances.Confusion), (reversed, Tolerances.Confusion), (face, 1e-3) })
        {
            KeptFaceClassifiers.s_made = 0;
            KeptFaceClassifiers.s_lent = 0;
            Assert.Equal(Fresh(f, uv, tolerance), f.Classify(uv, tolerance));
            Assert.Equal(Fresh(f, uv, tolerance), f.Classify(uv, tolerance));
            Assert.Equal((1, 1), (KeptFaceClassifiers.s_made, KeptFaceClassifiers.s_lent));
        }
    }
}
