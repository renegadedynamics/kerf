// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Topology;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepFilletAPI;

/// <summary>
/// Chamfers of one length on a convex polyhedron at their limit, where they meet and faces close to a point or a line (unit 18C): cut
/// by the chamfers' planes, and proved by their polytope.
/// </summary>
public class ChamferConvexTests
{
    internal static Shape Prism(double height, params (double X, double Y)[] corners)
    {
        Point3D[] points = [.. corners.Select(static c => new Point3D(c.X, c.Y, 0))];
        Wire wire = Wire.Polygon(points, closed: true).Value;
        Face face = Face.FromWire(wire, planarOnly: true).Value;
        return face.Extrude(new Vector3D(0, 0, height)).Value.Shape;
    }

    internal static Shape Box(double x, double y, double z)
    {
        Solid box = Solid.Box(x, y, z).Value;
        return box;
    }

    internal static Shape Hexagon => Prism(8, [.. Enumerable.Range(0, 6).Select(static i => (5 * Math.Cos(i * Math.PI / 3), 5 * Math.Sin(i * Math.PI / 3)))]);

    // A box tapered from 12 by 10 at its foot to 8 by 6 at its top, 6 high: its sides lean in by 2 over 6
    internal static Shape Frustum
    {
        get
        {
            Point3D[] points = [new(-6, -5, 0), new(6, -5, 0), new(6, 5, 0), new(-6, 5, 0), new(-4, -3, 6), new(4, -3, 6), new(4, 3, 6), new(-4, 3, 6)];
            return Polyhedron(points, [0, 3, 2, 1], [4, 5, 6, 7], [0, 1, 5, 4], [1, 2, 6, 5], [2, 3, 7, 6], [3, 0, 4, 7]);
        }
    }

    // A square pyramid of side 10 and height 6
    internal static Shape Pyramid
    {
        get
        {
            Point3D[] points = [new(-5, -5, 0), new(5, -5, 0), new(5, 5, 0), new(-5, 5, 0), new(0, 0, 6)];
            return Polyhedron(points, [0, 3, 2, 1], [0, 1, 4], [1, 2, 4], [2, 3, 4], [3, 0, 4]);
        }
    }

    // The solid of these faces, each anticlockwise seen from outside
    internal static Shape Polyhedron(Point3D[] points, params int[][] faces)
    {
        var polygons = faces.Select(f =>
        {
            Vector3D normal = new Vector3D(points[f[0]], points[f[1]]).Cross(new Vector3D(points[f[0]], points[f[2]]));
            return (new Plane3D(points[f[0]], new Direction3D(normal)), f);
        });
        Shell shell = Shell.FromPolygons(points, polygons).Value;
        Solid solid = Solid.FromShells([shell]).Value;
        return solid;
    }

    internal static Shape AcuteTriangle => Prism(6, (0, 0), (10, 0), (2, 8));

    internal static Shape Pentagon => Prism(8, [.. Enumerable.Range(0, 5).Select(static i => (5 * Math.Cos(i * 2 * Math.PI / 5), 5 * Math.Sin(i * 2 * Math.PI / 5)))]);

    internal static Edge[] Top(Shape shape)
    {
        double top = shape.AllVertices().Max(static v => v.Point.Z);
        return [.. shape.AllEdges().Where(e => e.AllVertices().All(v => Math.Abs(v.Point.Z - top) < 1e-9))];
    }

    internal static Edge[] AtCorner(Shape shape, Point3D corner, int count) =>
        [.. shape.AllEdges().Where(e => e.AllVertices().Any(v => v.Point.DistanceTo(corner) < 1e-9)).Take(count)];

    public static TheoryData<string, double> BelowTheLimit => new()
    {
        { "cube all", 2 }, { "cube all", 4.5 }, { "cube top", 4.5 }, { "cube 3", 9 }, { "cube 2", 9 },
        { "hex top", 4 }, { "hex 2", 3 }, { "hex 2", 4.3 }, { "tri top", 2.5 }, { "box all", 2.5 }, { "frustum top", 2 }, { "frustum 2", 3 },

        // Corners of three that aren't square, filled by a plane as ChFi3d fills them (unit 19E)
        { "hex 3", 1 }, { "hex 3", 2 }, { "hex 3", 4 }, { "hex 3", 4.9 }, { "hex all", 1 }, { "hex all", 2 }, { "hex all", 2.4 },
        { "pentagon 3", 1 }, { "pentagon 3", 3 }, { "pentagon 3", 5.5 }, { "pentagon all", 1 }, { "pentagon all", 2.5 }, { "pentagon all", 2.9 },
        { "pyramid 3", 1 }, { "pyramid 3", 2.5 }, { "pyramid 3", 4 },
        { "frustum 3", 0.5 }, { "frustum 3", 2 }, { "frustum 3", 4 }, { "frustum all", 0.5 }, { "frustum all", 2 }, { "frustum all", 2.9 },
    };

    internal static (Shape Shape, Edge[] Edges) Case(string name)
    {
        Shape cube = Box(10, 10, 10);
        Shape hex = Hexagon, pentagon = Pentagon, tri = AcuteTriangle, box = Box(20, 10, 6), frustum = Frustum, pyramid = Pyramid;
        return name switch
        {
            "cube all" => (cube, [.. cube.AllEdges()]),
            "cube top" => (cube, Top(cube)),
            "cube 3" => (cube, AtCorner(cube, new Point3D(10, 10, 10), 3)),
            "cube 2" => (cube, AtCorner(cube, new Point3D(10, 10, 10), 2)),
            "hex top" => (hex, Top(hex)),
            "hex 2" => (hex, AtCorner(hex, new Point3D(5, 0, 8), 3).Where(e => !e.AllVertices().All(v => v.Point.Z > 7.9)).Take(1)
                                                                   .Concat(Top(hex).Where(e => e.AllVertices().Any(v => v.Point.DistanceTo(new Point3D(5, 0, 8)) < 1e-9)).Take(1)).ToArray()),
            "frustum top" => (frustum, Top(frustum)),
            "frustum 2" => (frustum, AtCorner(frustum, new Point3D(4, 3, 6), 3).Where(e => !e.AllVertices().All(v => v.Point.Z > 5.9)).Take(1)
                                                                   .Concat(Top(frustum).Where(e => e.AllVertices().Any(v => v.Point.DistanceTo(new Point3D(4, 3, 6)) < 1e-9)).Take(1)).ToArray()),
            "hex 3" => (hex, AtCorner(hex, new Point3D(5, 0, 8), 3)),
            "hex all" => (hex, [.. hex.AllEdges()]),
            "pentagon 3" => (pentagon, AtCorner(pentagon, new Point3D(5, 0, 8), 3)),
            "pentagon all" => (pentagon, [.. pentagon.AllEdges()]),
            "pyramid 3" => (pyramid, AtCorner(pyramid, new Point3D(5, 5, 0), 3)),
            "frustum 3" => (frustum, AtCorner(frustum, new Point3D(4, 3, 6), 3)),
            "frustum all" => (frustum, [.. frustum.AllEdges()]),
            "tri top" => (tri, Top(tri)),
            "box all" => (box, [.. box.AllEdges()]),
            "box top" => (box, Top(box)),
            "pyramid base" => (pyramid, [.. pyramid.AllEdges().Where(e => e.AllVertices().All(v => v.Point.Z < 1e-9))]),
            _ => throw new ArgumentException(name),
        };
    }

    [Theory]
    [MemberData(nameof(BelowTheLimit))]
    public void Below_the_limit_the_planes_give_what_ChFi3d_does(string name, double length)
    {
        (Shape shape, Edge[] edges) = Case(name);
        double chfi3d = shape.Chamfer(edges, length).Value.Shape.IntegrateVolume().Value;
        var planes = FilletLimits.ConvexChamfer(shape, edges, length, meeting: false)!.Value;
        Assert.Equal(chfi3d, planes.Shape().IntegrateVolume().Value, 1e-6);
    }

    // Each case at its limit, the volume derived (as in the limit sweep, kerf-tools/work/limit-sweep-18c/sweep.cs)
    public static TheoryData<string, double, double> AtTheLimit => new()
    {
        // Every edge of a cube at half its side: the octahedron |x| + |y| + |z| <= 5 about its centre, the corners' planes all that's left
        { "cube all", 5, 4.0 / 3 * 125 },
        // A loop round a top with an incircle of radius r, at r: the top closes to its centre, a pyramid of height r over its area A
        // on the rest, A (h - r) + A r / 3: the cube's square, the regular hexagon's apothem, the triangle's inradius
        { "cube top", 5, 500 + 100 * 5 / 3.0 },
        { "hex top", 2.5 * Math.Sqrt(3), 37.5 * Math.Sqrt(3) * (8 - 2.5 * Math.Sqrt(3) * 2 / 3) },
        { "tri top", 80 / (10 + Math.Sqrt(128) + Math.Sqrt(68)), 40 * (6 - 2 * (80 / (10 + Math.Sqrt(128) + Math.Sqrt(68))) / 3) },
        // Three edges at a corner of the cube, at its side: the corner's plane x + y + z <= 10 leaves the tetrahedron; two: the integral
        // of (10 - x)^2
        { "cube 3", 10, 1000 / 6.0 }, { "cube 2", 10, 1000 / 3.0 },
        // A box 20 by 10 by 6, every edge at 3: 8 times the octant, the sections in z the rectangle (10 - z)(5 - z) less the corner's
        // triangle of leg 3 - z; its top loop at 5, a hip roof of b^2 / 4 (a - b / 3) on a slab 1 high
        { "box all", 3, 8 * (150 - 15 * 9 / 2.0 + 9 - 27 / 6.0) }, { "box top", 5, 200 + 25 * (20 - 10 / 3.0) },
    };

    [Theory]
    [MemberData(nameof(AtTheLimit))]
    public void At_the_limit_and_within_its_tolerance_the_chamfer_is_built_and_proved(string name, double limit, double volume)
    {
        (Shape shape, Edge[] edges) = Case(name);
        Assert.Equal(limit, shape.ChamferDistanceBound(edges).Value!.Value.Value, 1e-9);
        foreach (double length in new[] { limit, limit - 1e-9, limit + 1e-9 })
        {
            Result<ShapeWithHistory<Shape>> made = shape.Chamfer(edges, length);
            Assert.True(made.IsSuccess, made.Error?.Message);
            Assert.True(new Kerf.Engine.Healing.Checks.Analyzer(made.Value.Shape).IsValid());
            Assert.Equal(volume, made.Value.Shape.IntegrateVolume().Value, 1e-6);
        }

        // Past it, refused, saying what fits
        Result<ShapeWithHistory<Shape>> past = shape.Chamfer(edges, limit + 0.01);
        Assert.True(past.IsFailure);
        Assert.False(past.TryGetInvalid(out _));
        Assert.Equal(FilletDiagnostics.TooLarge, past.Error!.Code);
        Assert.Contains($"the most that fits is {Math.Round(limit, 9)}, ", past.Error.Message, StringComparison.Ordinal);
    }

    [Fact]
    public void A_loop_on_a_face_that_isnt_four_sided_is_held_to_where_its_edges_close_up()
    {
        // The hexagonal prism's top: its side faces are 8 high, but the top closes to its centre at its apothem, and past that the
        // chamfers' lines don't meet the top; a triangle's at its inradius
        (Shape hex, Edge[] top) = Case("hex top");
        SizeBound limit = hex.ChamferDistanceBound(top).Value!.Value;
        Assert.Equal(4.330127019, limit.Value);
        Result<ShapeWithHistory<Shape>> refused = hex.Chamfer(top, 6);
        Assert.Equal("The chamfer with a length of 6 is too large for these 6 edges: the most that fits is 4.330127019, where its edge on a face beside "
                     + "them closes to a point.", refused.Error!.Message);
    }

    [Fact]
    public void The_faces_left_are_each_chamfers_and_the_corners_and_the_faces_that_close_up_are_gone()
    {
        // The cube's top at 5: four triangles from the four edges, which meet at the top's centre, and no top
        (Shape cube, Edge[] top) = Case("cube top");
        ShapeWithHistory<Shape> made = cube.Chamfer(top, 5).Value;
        Assert.Equal(9, made.Shape.AllFaces().Length);
        foreach (Edge edge in top)
        {
            Face chamfer = ShapeCasts.Face(Assert.Single(made.History.Generated(edge)));
            Assert.Equal(3, chamfer.AllVertices().Length);
            Assert.True(made.History.IsRemoved(edge));
        }

        // Every edge at 5: the chamfers close to lines, and the eight corners' triangles are the octahedron's faces
        (Shape whole, Edge[] all) = Case("cube all");
        ShapeWithHistory<Shape> octahedron = whole.Chamfer(all, 5).Value;
        Assert.Equal(8, octahedron.Shape.AllFaces().Length);
        Assert.All(all, e => Assert.Empty(octahedron.History.Generated(e)));
        Assert.All(whole.AllVertices(), v => Assert.Single(octahedron.History.Generated(v)));
    }

    // A corner of three that isn't square, at the limit, where ChFi3d fails: each case's volume carries on from ChFi3d's below it, by the
    // quadratic through three lengths short of the limit, as the limit sweep checks (unit 19E)
    public static TheoryData<string> CornersAtTheLimit => new() { "hex 3", "hex all", "pentagon 3", "pentagon all", "pyramid 3", "frustum 3", "frustum all" };

    [Theory]
    [MemberData(nameof(CornersAtTheLimit))]
    public void A_corner_of_three_that_isnt_square_is_built_at_the_limit_as_ChFi3d_fills_it_below(string name)
    {
        (Shape shape, Edge[] edges) = Case(name);
        double limit = shape.ChamferDistanceBound(edges).Value!.Value.Value;
        double[] below = [.. new[] { 1e-2, 5e-3, 1e-3 }.Select(h => shape.Chamfer(edges, limit - h).Value.Shape.IntegrateVolume().Value)];
        double carried = below[0] * (5e-3 * 1e-3) / ((-1e-2 + 5e-3) * (-1e-2 + 1e-3)) + below[1] * (1e-2 * 1e-3) / ((-5e-3 + 1e-2) * (-5e-3 + 1e-3))
                         + below[2] * (1e-2 * 5e-3) / ((-1e-3 + 1e-2) * (-1e-3 + 5e-3));
        double? at = null;
        foreach (double length in new[] { limit, limit - 1e-9, limit + 1e-9 })
        {
            Result<ShapeWithHistory<Shape>> made = shape.Chamfer(edges, length);
            Assert.True(made.IsSuccess, made.Error?.Message);
            Assert.True(new Kerf.Engine.Healing.Checks.Analyzer(made.Value.Shape).IsValid());
            double volume = made.Value.Shape.IntegrateVolume().Value;
            Assert.Equal(carried, volume, 1e-5);
            Assert.Equal(at ??= volume, volume, 1e-9);
        }
        Assert.Equal(FilletDiagnostics.TooLarge, shape.Chamfer(edges, limit + 0.01).Error!.Code);
    }

    [Fact]
    public void A_corner_of_three_that_ChFi3d_fills_with_a_surface_still_fails_at_the_limit_saying_why()
    {
        // The acute triangular prism's corner: two side faces tie for the widest angle, so ChFi3d's pivot is the first in its own order,
        // and its four points aren't coplanar, a surface it fills; at the limit that still fails, loudly
        Shape tri = AcuteTriangle;
        Edge[] corner = AtCorner(tri, new Point3D(10, 0, 6), 3);
        double limit = tri.ChamferDistanceBound(corner).Value!.Value.Value;
        Result<ShapeWithHistory<Shape>> made = tri.Chamfer(corner, limit);
        Assert.True(made.IsFailure);
        Assert.Contains("and this case can't be built yet", made.Error!.Message, StringComparison.Ordinal);
        Assert.Null(FilletLimits.ConvexChamfer(tri, corner, limit, meeting: true));
    }

    [Fact]
    public void A_shape_that_isnt_a_convex_polyhedron_isnt_built_by_its_planes()
    {
        // A box with a notch cut from it: a concave edge, so a chamfer's plane would cut the far side too
        Shape box = Box(10, 10, 10);
        Shape notch = Box(4, 4, 10);
        Shape notched = box.Cut(notch).Value.Shape;
        Edge[] top = Top(notched);
        Assert.Null(FilletLimits.ConvexChamfer(notched, top, 1, meeting: false));
    }
}
