// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Classification;
using Kerf.Engine.Construction.Api;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;
using Xunit.Abstractions;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// The point the solid classifier looks for in a face, to aim a line at, is the one OCCT's order of questions finds, to the
/// bit, though the 2D classifier is asked first and the solid's edges only of a point it finds in (decision 95451).
/// </summary>
public class PointInTheFaceTests(ITestOutputHelper output)
{
    private static Shape Crossed(double thin)
    {
        var along = new Frame3D(new Point3D(-10, 0, 5), Direction3D.UnitX);
        return Solid.Cylinder(5, 10).Value.Shape.Fuse(Solid.Cylinder(thin, 20, along).Value.Shape).Value.Shape;
    }

    private static Shape Of(string which) => which switch
    {
        "box" => Solid.Box(new Point3D(0, 0, 0), new Point3D(10, 4, 0.2)).Value.Shape,
        "ball" => Solid.Sphere(5).Value.Shape,
        "ring" => Solid.Torus(8, 2).Value.Shape,
        "crossed" => Crossed(3),
        "nearly crossed" => Crossed(4.9999),
        "ball cut" => Solid.Sphere(5).Value.Shape.Cut(Solid.Box(new Point3D(-1, -9, -9), new Point3D(9, 9, 9)).Value.Shape).Value.Shape,
        _ => throw new ArgumentException(which),
    };

    private static Shape Loosened(Shape shape, double tolerance)
    {
        if (tolerance == 0)
        {
            return shape;
        }
        Shape copy = new Copy(shape).InternalShape();
        var builder = new BrepBuilder();
        foreach (Edge edge in copy.SubShapes<Edge>())
        {
            builder.UpdateEdge(edge, tolerance);
        }
        foreach (Vertex vertex in copy.SubShapes<Vertex>())
        {
            builder.UpdateVertex(vertex, tolerance);
        }
        return copy;
    }

    // Every point the grid of each face gives, one after another, with all that is left behind; an exception by its type
    private static List<string> Walk(Shape shape, bool edgesFirst, int most = 1500)
    {
        SolidExplorer.s_edgesFirst = edgesFirst;
        try
        {
            List<string> found = [];
            var explorer = new SolidExplorer(shape);
            foreach (Face face in shape.SubShapes<Face>())
            {
                Point3D point = new();
                double u = 0, v = 0, param = 0;
                for (int index = 1, before = 0; index > before && index < most; index++)
                {
                    before = index;
                    try
                    {
                        bool isFound = explorer.PointInTheFace(face, ref point, ref u, ref v, ref param, ref index);
                        found.Add(FormattableString.Invariant($"{isFound} {point.X:R} {point.Y:R} {point.Z:R} {u:R} {v:R} {param:R} {index}"));
                        if (!isFound)
                        {
                            break;
                        }
                    }
                    catch (Exception caught) when (caught is not OutOfMemoryException)
                    {
                        found.Add(caught.GetType().Name + " " + caught.Message);
                        break;
                    }
                }
            }
            return found;
        }
        finally
        {
            SolidExplorer.s_edgesFirst = false;
        }
    }

    private static int Asked() => SplineHull.s_keptAway + SplineHull.s_extremaAsked + SplineHull.s_analyticKeptAway;

    [Theory]
    [InlineData("box", 0)]
    [InlineData("box", 0.09)] // the narrow sides all but within their edges' tolerance
    [InlineData("box", 0.2)] // and wholly within it
    [InlineData("ball", 0)]
    [InlineData("ball", 1)]
    [InlineData("ring", 0)]
    [InlineData("ring", 0.5)]
    [InlineData("crossed", 0)]
    [InlineData("crossed", 0.5)]
    [InlineData("nearly crossed", 0)]
    [InlineData("nearly crossed", 0.05)]
    [InlineData("ball cut", 0)]
    [InlineData("ball cut", 3)]
    public void The_points_found_are_those_of_OCCTs_order_to_the_bit(string which, double loose)
    {
        Shape shape = Loosened(Of(which), loose);
        int start = Asked();
        List<string> before = Walk(shape, edgesFirst: true);
        int asked = Asked() - start;
        List<string> now = Walk(shape, edgesFirst: false);
        int less = Asked() - start - asked;
        output.WriteLine($"{before.Count} points, edges asked {asked} in OCCT's order, {less} now; {before.Count(b => !b.StartsWith("True"))} not found");
        Assert.Equal(before, now);
        Assert.True(less <= asked, $"{less} > {asked}");
    }

    // Half a rectangle of 1001 by 1001 turns of a torus, so that half the grid is outside it and the 2D classifier, which would
    // try those points a million periods round, refuses them (decision 86702)
    private static Face Runaway()
    {
        var world = new CoordinateSystem(new Point3D(), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0));
        var torus = new ToroidalSurface(world, 8, 2);
        double most = 1001 * 2 * Math.PI;
        Point2D[] corners = [new(0, 0), new(most, 0), new(most, most)];
        var wire = new MakeWire();
        for (int i = 0; i < 3; i++)
        {
            var along = new Vector2D(corners[i], corners[(i + 1) % 3]);
            wire.Add(new MakeEdge(new LineCurve2D(corners[i], new Direction2D(along.X, along.Y)), torus, 0.0, along.Magnitude).InternalEdge());
        }
        return new MakeFace(torus, wire.InternalWire()).InternalFace();
    }

    [Theory]
    [InlineData(0, true)] // the 2D classifier's refusal comes out in both orders
    [InlineData(30, false)] // every point is by an edge, so OCCT's order never asks the 2D classifier: its refusal stays unseen
    public void A_face_the_2D_classifier_refuses_is_refused_only_where_no_edge_answers(double loose, bool isRefused)
    {
        Shape shape = Loosened(Runaway(), loose);
        List<string> before = Walk(shape, edgesFirst: true), now = Walk(shape, edgesFirst: false);
        output.WriteLine(string.Join("\n", before.Take(5)) + $"\n{before.Count}");
        Assert.Equal(before, now);
        Assert.Equal(isRefused, before.Any(b => b.Contains("periods")));
    }
}
