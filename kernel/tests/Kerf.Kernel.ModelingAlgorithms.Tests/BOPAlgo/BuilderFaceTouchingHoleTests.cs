// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Engine.Booleans;
using Kerf.Engine.Construction.Api;
using Kerf.Engine.Construction.Library;
using Kerf.Engine.Measurement;
using Kerf.Geometry;
using Kerf.Topology;
using static Kerf.Topology.Orientation;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// A hole that touches the boundary of the face it lies in (lane RH1; decision 89403). BOPAlgo_BuilderFace decides whether
/// a hole belongs to a face from the middle of the hole's first edge, and took "on the boundary" for "not inside": a hole
/// tangent to the face's outer wire at exactly that point was left out, and the face was built without it, over the
/// hole's own disc (two squares side by side, a circle of radius 2 in one tangent to the side they share: areas of 212.57
/// for 200). These go straight through the face builder, so they fail without the decision whatever guards the
/// operations above it have. A hole left out counts its disc twice in the total area of the faces built; a hole inside
/// another given to the wrong face leaves the total right, so there each face's own area is the test.
/// </summary>
public class BuilderFaceTouchingHoleTests
{
    private static Vertex V(double x, double y) => new MakeVertex(new Point3D(x, y, 0)).Vertex();

    private static Edge E(in Vertex a, in Vertex b) => new MakeEdge(a, b).Edge();

    private static Face Outline(params (double X, double Y)[] corners)
    {
        Vertex[] vertices = [.. corners.Select(c => V(c.X, c.Y))];
        MakeWire wire = new();
        for (int i = 0; i < vertices.Length; i++)
        {
            wire.Add(E(vertices[i], vertices[(i + 1) % vertices.Length]));
        }
        return new MakeFace(wire.Wire(), true).Face();
    }

    private static NCollection_List<Shape> EdgesOf(in Face face)
    {
        NCollection_List<Shape> edges = new();
        for (global::Kerf.Engine.Topology.Explorer exp = new(face, ShapeKind.Edge); exp.More(); exp.Next())
        {
            edges.Append(exp.Current());
        }
        return edges;
    }

    private static void AddTwice(NCollection_List<Shape> edges, in Edge edge)
    {
        edges.Append(edge.Oriented(Forward));
        edges.Append(edge.Oriented(Reversed));
    }

    // A whole circle on z = 0, one edge, its ends at the angle start (degrees): its middle is opposite
    private static Edge Circle(double cx, double cy, double r, double start)
    {
        double t = start * Math.PI / 180;
        return new MakeEdge(new Circle3D(new Frame3D(new Point3D(cx, cy, 0), new Direction3D(0, 0, 1), new Direction3D(Math.Cos(t), Math.Sin(t), 0)), r)).Edge();
    }

    // A closed curve on a face's surface about the parameters (u, v), a circle of radius r in space to the first order
    // where a unit of u is ku long and a unit of v is kv: an ellipse in the parameters, one edge, its ends at the angle
    // start
    private static Edge Loop(Face face, double u, double v, double r, double ku, double kv, double start)
    {
        Assert.True(face.TryGetSurface(out Surface? surface));
        double t = start * Math.PI / 180, a = r / ku, b = r / kv;
        Ellipse2D ellipse = b > a
            ? new Ellipse2D(new Frame2D(new Point2D(u, v), new Direction2D(0, 1), new Direction2D(-1, 0)), b, a)
            : new Ellipse2D(new Frame2D(new Point2D(u, v), new Direction2D(1, 0), new Direction2D(0, 1)), a, b);
        double from = b > a ? t - Math.PI / 2 : t;
        Edge edge = new MakeEdge(new TrimmedCurve2D(new EllipseCurve2D(ellipse), from, from + 2 * Math.PI), surface!, from, from + 2 * Math.PI).InternalEdge();
        Assert.True(BrepLibrary.BuildCurves3d(edge));
        return edge;
    }

    private static Face FaceOn<T>(Shape solid) where T : Surface =>
        solid.AllFaces().Single(f => f.TryGetSurface(out Surface? s) && s is T);

    // The faces built: their areas with the count of their wires, in order, and the areas' sum. (A face whose hole
    // touches its outline with no vertex there is not a valid face to the checker, "Intersecting wires": the builder is
    // given edges that were not split where they touch, which the Booleans above it never do. What it must not do with
    // them is lose the hole)
    private static (double Total, string Faces) Build(in Face face, NCollection_List<Shape> edges)
    {
        BuilderFace builder = new();
        builder.SetFace(face);
        builder.SetShapes(edges);
        builder.Perform();
        Assert.False(builder.HasErrors);
        double total = 0;
        List<string> faces = [];
        for (NCollection_List<Shape>.Iterator it = new(builder.Areas()); it.More(); it.Next())
        {
            Properties props = new();
            MassPropertiesBuilder.SurfaceProperties(it.Value(), props);
            total += props.Mass();
            int wires = 0;
            for (global::Kerf.Engine.Topology.Iterator w = new(it.Value()); w.More(); w.Next())
            {
                wires++;
            }
            faces.Add(FormattableString.Invariant($"{props.Mass():F3}/{wires}"));
        }
        faces.Sort(StringComparer.Ordinal);
        return (total, string.Join(" ", faces));
    }

    // Two squares of 10 s side by side, one face: its outline has the ends of the side they share, x = 10 s
    private static Face TwoSquares(double s, out Vertex low, out Vertex high)
    {
        low = V(10 * s, 0);
        high = V(10 * s, 10 * s);
        Vertex[] ring = [V(0, 0), low, V(20 * s, 0), V(20 * s, 10 * s), high, V(0, 10 * s)];
        MakeWire wire = new();
        for (int i = 0; i < 6; i++)
        {
            wire.Add(E(ring[i], ring[(i + 1) % 6]));
        }
        return new MakeFace(wire.Wire(), true).Face();
    }

    // The review's case: two squares of 10 sharing the side x = 10, and a circle of radius 2 in the left one tangent to
    // that side, the circle's middle at the point of contact. Before: the left square whole, the right one, and the disc
    [Fact]
    public void A_circle_tangent_to_a_shared_side_at_its_middle_is_a_hole_of_its_square()
    {
        Face face = TwoSquares(1, out Vertex low, out Vertex high);
        NCollection_List<Shape> edges = EdgesOf(face);
        AddTwice(edges, E(low, high));
        AddTwice(edges, Circle(8, 5, 2, 180));

        (double total, string faces) = Build(face, edges);
        Assert.Equal(200, total, 1e-6);
        Assert.Equal("100.000/1 12.566/1 87.434/2", faces);
    }

    // The same at three sizes, with the circle in the left square, the right, or one in each; its middle at the contact,
    // opposite it, or a quarter round; and the circle touching, a little clear (the gap in space), or a little across.
    // At 1e3 times the size a circle 1e-7 across the side, the edges' own tolerance, with its middle there, is left out
    // as it was: its middle is then outside the square to the classifier, and that is the rounding's answer, not a rule's
    [Theory]
    [InlineData(1.0)]
    [InlineData(1e-3)]
    [InlineData(1e3)]
    public void Circles_tangent_to_a_shared_side_are_holes_wherever_their_middles_are(double s)
    {
        List<string> wrong = [];
        foreach (double gap in new[] { 0, 1e-9, 1e-8, 1e-7, 5e-7, 1e-6, 1e-5, 1e-3, -1e-8, -1e-7 })
        {
            foreach (string side in new[] { "left", "right", "both" })
            {
                foreach (double turn in new[] { 0.0, 180, 90 })
                {
                    if (s == 1e3 && gap == -1e-7 && turn == 0 && side != "right")
                    {
                        continue;
                    }
                    Face face = TwoSquares(s, out Vertex v2, out Vertex v5);
                    NCollection_List<Shape> edges = EdgesOf(face);
                    AddTwice(edges, E(v2, v5));
                    double g = gap / s;
                    if (side != "right")
                    {
                        AddTwice(edges, Scaled(10 - 2 - g, 5, 2, 180 + turn));
                    }
                    if (side != "left")
                    {
                        AddTwice(edges, Scaled(10 + 2 + g, 4, 2, turn));
                    }
                    (double total, string faces) = Build(face, edges);
                    if (Math.Abs(total / (s * s) - 200) > 1e-3)
                    {
                        wrong.Add(FormattableString.Invariant($"gap {gap} {side} turn {turn}: {total / (s * s):F5} ({faces})"));
                    }
                }
            }
        }
        Assert.True(wrong.Count == 0, string.Join("; ", wrong));

        Edge Scaled(double cx, double cy, double r, double start)
        {
            double t = start * Math.PI / 180;
            return new MakeEdge(new Circle3D(new Frame3D(new Point3D(cx * s, cy * s, 0), new Direction3D(0, 0, 1), new Direction3D(Math.Cos(t), Math.Sin(t), 0)), r * s)).Edge();
        }
    }

    // Loops in loops, and loops that touch each other: a circle of radius 2 inside one of radius 6 and tangent to it;
    // two circles side by side that touch; with the middle of the inner one, of both, of neither or of the outer one at
    // the contact. Before the decision the inner of two nested circles with its middle at the contact was made a hole of the
    // square and not of the outer circle's disc: faces of 113.097, 12.566 and 274.336, the total still 400. The two side by
    // side were right before, and are held here so that asking other points doesn't change them
    [Theory]
    [InlineData(0.0)]
    [InlineData(90.0)]
    [InlineData(37.0)]
    public void Nested_and_touching_loops_are_holes_of_the_right_faces(double at)
    {
        double th = at * Math.PI / 180;
        foreach (string middles in new[] { "inner", "both", "neither", "outer" })
        {
            Face face = Outline((0, 0), (20, 0), (20, 20), (0, 20));
            NCollection_List<Shape> edges = EdgesOf(face);
            AddTwice(edges, Circle(10, 10, 6, middles is "both" or "outer" ? at + 180 : at + 77));
            AddTwice(edges, Circle(10 + 4 * Math.Cos(th), 10 + 4 * Math.Sin(th), 2, middles is "both" or "inner" ? at + 180 : at + 77));
            (double total, string faces) = Build(face, edges);
            Assert.Equal(400, total, 1e-6);
            Assert.Equal("100.531/2 12.566/1 286.903/2", faces);

            edges = EdgesOf(face);
            AddTwice(edges, Circle(10 - 2 * Math.Cos(th), 10 - 2 * Math.Sin(th), 2, middles is "both" or "outer" ? at + 180 : at + 77));
            AddTwice(edges, Circle(10 + 2 * Math.Cos(th), 10 + 2 * Math.Sin(th), 2, middles is "both" or "inner" ? at : at + 77));
            (total, faces) = Build(face, edges);
            Assert.Equal(400, total, 1e-6);
            Assert.Equal("12.566/1 12.566/1 374.867/3", faces);
        }
    }

    // A circle tangent to both long sides of a strip (its middle at one contact where its ends are at the other: lost
    // before), and three circles in each other all tangent to the outline at one point (lost before with their middles
    // there)
    [Theory]
    [InlineData(0.0)]
    [InlineData(90.0)]
    [InlineData(180.0)]
    [InlineData(270.0)]
    [InlineData(37.0)]
    public void Loops_touching_the_outline_twice_or_together_are_holes(double start)
    {
        Face strip = Outline((0, 0), (20, 0), (20, 10), (0, 10));
        NCollection_List<Shape> edges = EdgesOf(strip);
        AddTwice(edges, Circle(10, 5, 5, start));
        (double total, string faces) = Build(strip, edges);
        Assert.Equal(200, total, 1e-6);
        Assert.Equal("121.460/2 78.540/1", faces);

        Face square = Outline((0, 0), (20, 0), (20, 20), (0, 20));
        edges = EdgesOf(square);
        AddTwice(edges, Circle(10, 6, 6, start + 90));
        AddTwice(edges, Circle(10, 4, 4, start + 90));
        AddTwice(edges, Circle(10, 2, 2, start + 90));
        (total, faces) = Build(square, edges);
        Assert.Equal(400, total, 1e-6);
        Assert.Equal("12.566/1 286.903/2 37.699/2 62.832/2", faces);
    }

    // Closed faces: a hole of a cylinder's side tangent to its bottom or top circle, to its seam from either side, to
    // seam and bottom at once; a hole of a sphere tangent to its seam; of a torus tangent to either seam or both. The
    // seam bounds the face in its parameters as any edge does. Ten of these forty-five lost the hole before
    [Theory]
    [InlineData(0.0)]
    [InlineData(90.0)]
    [InlineData(180.0)]
    [InlineData(270.0)]
    [InlineData(37.0)]
    public void A_hole_tangent_to_a_seam_or_a_rim_of_a_closed_face_is_a_hole(double start)
    {
        Face cylinder = FaceOn<CylindricalSurface>(Primitives.Cylinder(5, 10).Value.Shape);
        Face sphere = FaceOn<SphericalSurface>(Primitives.Sphere(5).Value.Shape);
        Face torus = FaceOn<ToroidalSurface>(Primitives.Torus(10, 3).Value.Shape);
        double side = 100 * Math.PI, ball = 100 * Math.PI, ring = 4 * Math.PI * Math.PI * 30;

        Hole("bottom", cylinder, side, Loop(cylinder, 3, 2, 2, 5, 1, start));
        Hole("top", cylinder, side, Loop(cylinder, 3, 8, 2, 5, 1, start));
        Hole("seam, low side", cylinder, side, Loop(cylinder, 0.4, 5, 2, 5, 1, start));
        Hole("seam, high side", cylinder, side, Loop(cylinder, 2 * Math.PI - 0.4, 5, 2, 5, 1, start));
        Hole("seam and bottom", cylinder, side, Loop(cylinder, 0.4, 2, 2, 5, 1, start));
        Hole("sphere's seam", sphere, ball, Loop(sphere, 0.3, 0, 1.5, 5, 5, start));
        Hole("torus's seam round the tube", torus, ring, Loop(torus, 0.1, 2, 1.3, 13, 3, start));
        Hole("torus's seam round the axis", torus, ring, Loop(torus, 2, 0.5, 1.5, 12, 3, start));
        Hole("torus's two seams", torus, ring, Loop(torus, 0.1, 0.4, 1.2, 13, 3, start));

        void Hole(string name, Face face, double area, Edge loop)
        {
            NCollection_List<Shape> all = EdgesOf(face);
            AddTwice(all, loop);
            (double sum, string built) = Build(face, all);
            Assert.True(Math.Abs(sum - area) < 1e-4 * area, $"{name}: {sum:F5} for {area:F5} ({built})");
            Assert.Contains("/2", built, StringComparison.Ordinal);
        }
    }

    // One hole in another on a cylinder's side, tangent to each other: the inner disc, the ring between the two, and the
    // side less the outer. Before the decision, with the inner one's middle at the contact (180), the inner was a hole of
    // the side and not of the outer disc: 12.566, 298.451 and 3.142, the total right, so each face is held
    [Theory]
    [InlineData(0.0)]
    [InlineData(90.0)]
    [InlineData(180.0)]
    [InlineData(270.0)]
    [InlineData(37.0)]
    public void Nested_holes_of_a_cylinder_are_holes_of_the_right_faces(double start)
    {
        Face cylinder = FaceOn<CylindricalSurface>(Primitives.Cylinder(5, 10).Value.Shape);
        NCollection_List<Shape> edges = EdgesOf(cylinder);
        AddTwice(edges, Loop(cylinder, 3, 5, 2, 5, 1, start));
        AddTwice(edges, Loop(cylinder, 3.2, 5, 1, 5, 1, start));
        (double total, string faces) = Build(cylinder, edges);
        Assert.Equal(100 * Math.PI, total, 1e-3);
        Assert.Equal("3.142/1 301.593/2 9.425/2", faces);
    }
}
