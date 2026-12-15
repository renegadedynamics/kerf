// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Classification;
using Kerf.Engine.Construction.Api;
using Kerf.Engine.Geometry.Bounds.Computation;
using Kerf.Engine.Measurement;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// Decision 90651's classifier of a face's parameters (<see cref="TrimPoints"/>) against the face classifier, which is
/// independent of it (OCCT's ray against the edges' pcurves, BRepClass). Review B1: on a surface closed but not periodic
/// the seam is the face's boundary in (u, v), not glue; left out, the loop was open and points in the face came back out.
/// Review S2: INTERNAL and EXTERNAL edges bound nothing, as the face classifier reads them.
/// </summary>
public class TrimPointsTests
{
    // A tube on a cubic B-spline surface closed in u (its first pole column is its last) but not periodic, u in [0, 6] and v
    // in [0, 1]; z from 0 to 20, bulging to about 20 at mid-height
    private static Face ClosedTube(double phase)
    {
        double[] zs = [0, 6, 14, 20], rs = [10, 24, 24, 10];
        var poles = new Point3D[9 * 4];
        for (int i = 0; i < 9; i++)
        {
            for (int j = 0; j < 4; j++)
            {
                double a = phase + 2 * Math.PI * (i % 8) / 8;
                poles[i * 4 + j] = new Point3D(rs[j] * Math.Cos(a), rs[j] * Math.Sin(a), zs[j]);
            }
        }
        var surface = new BSplineSurface(new Grid<Point3D>(poles, 9, 4), [0, 1, 2, 3, 4, 5, 6], [0, 1], [4, 1, 1, 1, 1, 1, 4], [4, 4], 3, 3);
        Assert.False(surface.IsUPeriodic);
        Assert.True(surface.IsUClosed);
        return ShapeFactory.FromSurface(surface, boundary: null).Value;
    }

    private static Shape Block(double x0, double y0, double z0, double x1, double y1, double z1) =>
        Primitives.Box(new Point3D(x0, y0, z0), new Point3D(x1, y1, z1)).Value.Shape;

    private static readonly Dictionary<string, Shape> Trims = new()
    {
        ["z > 1"] = Block(-100, -100, 1, 100, 100, 99),
        ["1 < z < 19"] = Block(-100, -100, 1, 100, 100, 19),
        ["y > -15, z > 1"] = Block(-100, -15, 1, 100, 185, 99),
        ["x < 15"] = Block(-185, -100, -10, 15, 100, 30),
    };

    private static List<Face> Trimmed(double phase, string trim)
    {
        var result = BooleanOperations.Intersect([ClosedTube(phase)], [Trims[trim]]);
        Assert.True(result.IsSuccess);
        var faces = new List<Face>();
        for (var ex = new Explorer(result.Value.Shape, ShapeKind.Face); ex.More(); ex.Next())
        {
            faces.Add(ShapeCasts.Face(ex.Current()));
        }
        Assert.NotEmpty(faces);
        return faces;
    }

    private static Containment Classifier(in Face face, double u, double v)
    {
        var classifier = new FaceClassifier();
        classifier.Perform(face, new Point2D(u, v), 1e-9);
        return classifier.State();
    }

    [Theory]
    [InlineData(0.0)]
    [InlineData(0.3)]
    [InlineData(Math.PI)]
    public void A_point_in_a_face_on_a_closed_surface_is_in(double phase)
    {
        Face face = Assert.Single(Trimmed(phase, "z > 1"));
        TrimPoints trim = Assert.IsType<TrimPoints>(TrimPoints.Of(face, 0, 0));
        Assert.Equal(Containment.In, Classifier(face, 3, 0.5));
        Assert.Equal(RegionAnswer.In, trim.Classify(3, 0.5));
        // On the far side of the seam too, and below the cut (z < 1 near v = 0) out
        Assert.Equal(RegionAnswer.In, trim.Classify(0.2, 0.5));
        Assert.Equal(RegionAnswer.In, trim.Classify(5.8, 0.5));
        Assert.Equal(RegionAnswer.Out, trim.Classify(3, 0.001));
    }

    // Random points of each trimmed face's parameters (a little beyond its range), decided by the trim: each agrees with the
    // face classifier wherever that is settled a thousandth round the point (not on or beside the boundary); and the trim
    // decides most of them
    [Theory]
    [InlineData(0.0, "z > 1")]
    [InlineData(0.0, "1 < z < 19")]
    [InlineData(0.0, "y > -15, z > 1")]
    [InlineData(0.0, "x < 15")]
    [InlineData(0.3, "z > 1")]
    [InlineData(0.3, "y > -15, z > 1")]
    [InlineData(Math.PI, "z > 1")]
    [InlineData(Math.PI, "x < 15")]
    public void The_trim_agrees_with_the_face_classifier_on_a_closed_surface(double phase, string name)
    {
        var random = new Random(90651);
        foreach (Face face in Trimmed(phase, name))
        {
            TrimPoints trim = Assert.IsType<TrimPoints>(TrimPoints.Of(face, 0, 0));
            int decided = 0, tried = 0;
            for (int n = 0; n < 1500; n++)
            {
                double u = -0.05 + 6.1 * random.NextDouble(), v = -0.05 + 1.1 * random.NextDouble();
                if (u < 0 || u > 6 || v < 0 || v > 1)
                {
                    continue;
                }
                tried++;
                RegionAnswer answer = trim.Classify(u, v);
                if (answer == RegionAnswer.Undecided)
                {
                    continue;
                }
                decided++;
                Containment state = Classifier(face, u, v);
                const double h = 1e-3;
                if (state == Containment.On
                    || new[] { (h, 0.0), (-h, 0.0), (0.0, h), (0.0, -h) }.Any(d => Classifier(face, u + d.Item1, v + d.Item2) != state))
                {
                    continue;
                }
                Assert.True((answer == RegionAnswer.In) == (state == Containment.In), $"phase {phase} {name}: ({u}, {v}) trim {answer}, classifier {state}");
            }
            Assert.True(decided > 0.8 * tried, $"phase {phase} {name}: {decided} of {tried} decided");
        }
    }

    // A 10 × 10 square with a circle of radius 2 round (5, 5) added in the given orientation
    private static Face SquareWithCircle(Orientation orientation)
    {
        Face square = new MakeFace(new Plane3D(), 0, 10, 0, 10).Face();
        Edge circle = new MakeEdge(new Circle3D(new Frame3D(new Point3D(5, 5, 0), new Direction3D(0, 0, 1)), 2)).Edge();
        var builder = new BrepBuilder();
        Wire wire = new();
        builder.MakeWire(ref wire);
        builder.Add(wire, circle.Oriented(orientation));
        var make = new MakeFace(square);
        make.Add(wire);
        return make.Face();
    }

    // Review S2: the face is on both sides of an INTERNAL edge (an imprint), and an EXTERNAL one isn't its: a point within
    // either circle is in the face, as the face classifier says; a REVERSED circle is a hole
    [Theory]
    [InlineData(Orientation.Internal, true)]
    [InlineData(Orientation.External, true)]
    [InlineData(Orientation.Reversed, false)]
    public void An_internal_or_external_edge_bounds_nothing(Orientation orientation, bool inside)
    {
        Face face = SquareWithCircle(orientation);
        TrimPoints trim = Assert.IsType<TrimPoints>(TrimPoints.Of(face, 0, 0));
        Assert.Equal(inside ? Containment.In : Containment.Out, Classifier(face, 5.3, 4.9));
        Assert.Equal(inside ? RegionAnswer.In : RegionAnswer.Out, trim.Classify(5.3, 4.9));
        Assert.Equal(RegionAnswer.In, trim.Classify(1.3, 8.9));
        Assert.Equal(RegionAnswer.Out, trim.Classify(11.3, 4.9));
    }

    private static Shape Solid(Result<ShapeWithHistory<Solid>> made) => made.Value.Shape;

    private static Frame3D At(double x, double y, double z, double dx, double dy, double dz) => new(new Point3D(x, y, z), new Direction3D(dx, dy, dz));

    // Faces of tori that wrap round both periods (no ray decides them) and of spheres and partial tori (where rays do): the
    // classification from references (ByReference, round 3) agrees with the face classifier wherever that is settled a
    // thousandth round the point, and decides most points
    public static TheoryData<string, bool> ReferenceCases()
    {
        var data = new TheoryData<string, bool>();
        foreach (string name in new[] { "torus & half box", "torus & box", "tilted torus & box", "torus - hole through tube", "sphere & box", "sphere - y hole", "torus cavity" })
        {
            data.Add(name, false);
            data.Add(name, true);   // review 2, B1: each face REVERSED too
        }
        return data;
    }

    private static Face Flipped(Face face)
    {
        face.Orient(face.Orientation == Orientation.Forward ? Orientation.Reversed : Orientation.Forward);
        return face;
    }

    private static Shape ReferencePart(string name)
    {
        Shape torus = Solid(Primitives.Torus(20, 5));
        double tilt = 35 * Math.PI / 180;
        return name switch
        {
            // Split at its seam into two faces: the seam edge has two pcurves on the torus but bounds each face on one side,
            // so it is boundary, not glue
            "torus & half box" => BooleanOperations.Intersect([torus], [Block(0, -30, -10, 30, 30, 10)]).Value.Shape,
            "torus & box" => BooleanOperations.Intersect([torus], [Block(-22, -22, -10, 22, 22, 10)]).Value.Shape,
            "tilted torus & box" => BooleanOperations.Intersect([Solid(Primitives.Torus(20, 5, At(0, 0, 0, 0, Math.Sin(tilt), Math.Cos(tilt))))], [Block(-22, -22, -10, 22, 22, 10)]).Value.Shape,
            "torus - hole through tube" => BooleanOperations.Cut([torus], [Solid(Primitives.Cylinder(2, 20, At(20, 0, -10, 0, 0, 1)))]).Value.Shape,
            // A block with a trimmed torus taken out: its torus face is REVERSED in the solid and wraps both periods
            "torus cavity" => BooleanOperations.Cut([Block(-30, -30, -10, 30, 30, 10)], [BooleanOperations.Intersect([torus], [Block(-22, -22, -10, 22, 22, 10)]).Value.Shape]).Value.Shape,
            "sphere & box" => BooleanOperations.Intersect([Solid(Primitives.Sphere(25))], [Block(-20, -20, -20, 20, 20, 20)]).Value.Shape,
            _ => BooleanOperations.Cut([Solid(Primitives.Sphere(25))], [Solid(Primitives.Cylinder(5, 60, At(0, -30, 0, 0, 1, 0)))]).Value.Shape,
        };
    }

    [Theory]
    [MemberData(nameof(ReferenceCases))]
    public void Classification_from_references_agrees_with_the_face_classifier(string name, bool flipped)
    {
        var random = new Random(90651);
        int faces = 0;
        for (var ex = new Explorer(ReferencePart(name), ShapeKind.Face); ex.More(); ex.Next())
        {
            Face face = ShapeCasts.Face(ex.Current());
            if (flipped)
            {
                face = Flipped(face);
            }
            Surface surface = Tool.Surface(face, out _)!;
            if (surface is not (ToroidalSurface or SphericalSurface))
            {
                continue;
            }
            faces++;
            TrimPoints trim = Assert.IsType<TrimPoints>(TrimPoints.Of(face, 2 * Math.PI, surface is ToroidalSurface ? 2 * Math.PI : 0));
            int decided = 0, tried = 0;
            for (int n = 0; n < 600; n++)
            {
                double u = 2 * Math.PI * random.NextDouble();
                double v = surface is ToroidalSurface ? 2 * Math.PI * random.NextDouble() : Math.PI * (random.NextDouble() - 0.5) * 0.98;
                tried++;
                RegionAnswer answer = trim.ByReference(u, v);
                if (answer == RegionAnswer.Undecided)
                {
                    continue;
                }
                decided++;
                Containment state = Classifier(face, u, v);
                const double h = 1e-3;
                if (state == Containment.On
                    || new[] { (h, 0.0), (-h, 0.0), (0.0, h), (0.0, -h) }.Any(d => Classifier(face, u + d.Item1, v + d.Item2) != state))
                {
                    continue;
                }
                Assert.True((answer == RegionAnswer.In) == (state == Containment.In), $"{name}: ({u}, {v}) references {answer}, classifier {state}");
            }
            Assert.True(decided > 0.8 * tried, $"{name}: {decided} of {tried} decided");
        }
        Assert.True(faces > 0);
    }

    // Review 2, B1: on a REVERSED face a kept seam's pcurves were read swapped, so its segments' senses pointed off the face
    // and a reference was "proved in" at u = 6.0006, off the closed tube's domain [0, 6]. Each reference lies in the face,
    // and the classification from references agrees with the face classifier, either way round
    [Theory]
    [InlineData(null, false)]
    [InlineData(null, true)]
    [InlineData("z > 1", false)]
    [InlineData("z > 1", true)]
    public void References_on_a_closed_tube_lie_in_the_face_either_way_round(string? trimName, bool flipped)
    {
        Face face = trimName is null ? ClosedTube(0) : Assert.Single(Trimmed(0, trimName));
        if (flipped)
        {
            face = Flipped(face);
        }
        TrimPoints trim = Assert.IsType<TrimPoints>(TrimPoints.Of(face, 0, 0));
        Assert.NotEmpty(trim.ReferencePoints());
        foreach (var (u, v) in trim.ReferencePoints())
        {
            Assert.InRange(u, 0, 6);
            Assert.InRange(v, 0, 1);
            Assert.Equal(Containment.In, Classifier(face, u, v));
        }
        var random = new Random(90651);
        int decided = 0;
        for (int n = 0; n < 400; n++)
        {
            double u = 6 * random.NextDouble(), v = random.NextDouble();
            RegionAnswer answer = trim.ByReference(u, v);
            if (answer == RegionAnswer.Undecided)
            {
                continue;
            }
            decided++;
            Containment state = Classifier(face, u, v);
            const double h = 1e-3;
            if (state == Containment.On || new[] { (h, 0.0), (-h, 0.0), (0.0, h), (0.0, -h) }.Any(d => Classifier(face, u + d.Item1, v + d.Item2) != state))
            {
                continue;
            }
            Assert.True((answer == RegionAnswer.In) == (state == Containment.In), $"({u}, {v}) references {answer}, classifier {state}");
        }
        Assert.True(decided > 300, $"{decided} of 400 decided");
    }
}
