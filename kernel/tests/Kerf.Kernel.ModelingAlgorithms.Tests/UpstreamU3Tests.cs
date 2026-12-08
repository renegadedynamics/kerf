// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Engine.Construction.Api;
using Kerf.Engine.Healing.Checks;
using Kerf.Engine.Meshing;
using Kerf.Engine.Offsets;
using Kerf.Engine.Offsets.Api;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Kernel.ModelingData.Tests;
using Kerf.Meshing;
using Kerf.Offsets;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// Lane U3's algorithms: a bent polyline edge's mesh (upstream 4dbfdcc448, decision 2962), the cone seam's side at the stored point's parameter (upstream b98a5bf471, decision 2965), the
/// offset of one circle or arc on its requested side (#1760, da3425a05d, decision 2967), 2D intersections after a failed
/// solve (3270746444, decision 2964), and a thick solid whose glue leaves a shell open refused (88cc61507b, decision 2969).
/// </summary>
public class UpstreamU3Tests
{
    // ---- The cone's seam (decision 2965)

    private static readonly double s_vMin = -25.0 * Math.Sqrt(2.0);
    private static readonly ConicalSurface s_cone = new(new CoordinateSystem(new Point3D(0, 0, 0), new Direction3D(0, 0, 1)), Angle.FromRadians(Math.PI / 4.0), 36.4);

    // Upstream's face: a cone's natural face bounded by its top and bottom circles and a seam whose pcurves lean by tilt
    private static Face TiltedSeamCone(double tilt)
    {
        Point3D top = s_cone.Value(0.0, 0.0), bottom = s_cone.Value(0.0, s_vMin);
        Vertex topVertex = TestShapes.Vertex(top), bottomVertex = TestShapes.Vertex(bottom);
        Edge topEdge = TestShapes.Edge(s_cone.VIsoCurve(0.0), 0.0, 2.0 * Math.PI, topVertex, topVertex);
        Edge bottomEdge = TestShapes.Edge(s_cone.VIsoCurve(s_vMin), 0.0, 2.0 * Math.PI, bottomVertex, bottomVertex);
        Edge seamEdge = TestShapes.Edge(new LineCurve3D(top, new Direction3D(new Vector3D(top, bottom))), 0.0, -s_vMin, topVertex, bottomVertex);

        BrepBuilder builder = new();
        Face face = new();
        builder.MakeFace(ref face, s_cone, global::Kerf.Engine.Foundation.Precision.Confusion());
        double tol = global::Kerf.Engine.Foundation.Precision.Confusion();
        builder.UpdateEdge(topEdge, new LineCurve2D(new Point2D(0.0, 0.0), new Direction2D(1.0, 0.0)), face, tol);
        builder.UpdateEdge(bottomEdge, new LineCurve2D(new Point2D(0.0, s_vMin), new Direction2D(1.0, 0.0)), face, tol);
        builder.UpdateEdge(seamEdge, new LineCurve2D(new Point2D(0.0, 0.0), new Direction2D(tilt, -1.0)),
                           new LineCurve2D(new Point2D(2.0 * Math.PI, 0.0), new Direction2D(tilt, -1.0)), face, tol);
        Wire wire = new();
        builder.MakeWire(ref wire);
        builder.Add(wire, topEdge.Reversed());
        builder.Add(wire, seamEdge);
        builder.Add(wire, bottomEdge);
        builder.Add(wire, seamEdge.Reversed());
        builder.Add(face, wire);
        return face;
    }

    // Every node lies on the cone at its UV, to Confusion() where the seam is upright; a leaning seam's pcurves stray from
    // its 3D line by up to the lean times the seam's length (in U) times the radius, so its nodes may too
    private static (int Triangles, double Area) Meshed(Face face, double tilt)
    {
        double onCone = global::Kerf.Engine.Foundation.Precision.Confusion() + Math.Abs(tilt) * -s_vMin * 2 * 36.4;
        IncrementalMesh mesher = new(face, 0.01);
        Assert.True(mesher.IsDone);
        Assert.Equal(0, mesher.GetStatusFlags());
        Face meshed = ShapeCasts.Face(mesher.Shape());
        Triangulation? triangulation = Tool.Triangulation(meshed, out Placement location);
        Assert.NotNull(triangulation);
        Assert.True(triangulation.HasUVNodes);
        Transform3D trsf = location.Transform;
        for (int i = 1; i <= triangulation.NodeCount; i++)
        {
            Point2D uv = triangulation.UVNode(i);
            Assert.True(triangulation.Node(i).Transformed(trsf).DistanceTo(s_cone.Value(uv.X, uv.Y)) <= onCone);
        }
        double area = 0;
        for (int i = 1; i <= triangulation.TriangleCount; i++)
        {
            triangulation.Triangle(i).Get(out int a, out int b, out int c);
            Point3D pa = triangulation.Node(a), pb = triangulation.Node(b), pc = triangulation.Node(c);
            area += 0.5 * new Vector3D(pa, pb).Cross(new Vector3D(pa, pc)).Magnitude;
        }
        return (triangulation.TriangleCount, area);
    }

    /// <summary>
    /// Upstream's <c>ConeWithTiltedSeamPCurves_IsTriangulated</c>, with the leans it found failing: the seam's pcurves
    /// leaning by 2e-16 (decision 1930's case) up to 1e-6, both orientations, mesh as the upright seam does, the same
    /// triangles and area, every node on the cone (within what the lean takes the pcurves off it). This face, as upstream
    /// builds it, meshed with decision 1930's choice too; where the pcurves come the other way round (the next test), a
    /// lean of 1e-8 or more put the seam's inner nodes on its other side and the face had no triangles.
    /// </summary>
    [Theory]
    [InlineData(2e-16)]
    [InlineData(-2e-16)]
    [InlineData(1e-9)]
    [InlineData(-1e-9)]
    [InlineData(1e-8)]
    [InlineData(-1e-8)]
    [InlineData(1e-7)]
    [InlineData(-1e-7)]
    [InlineData(1e-6)]
    [InlineData(-1e-6)]
    public void A_cone_whose_seam_leans_is_meshed_as_the_upright_one(double tilt)
    {
        var reference = Meshed(TiltedSeamCone(0.0), 0.0);
        Assert.True(reference.Triangles > 0);
        foreach (bool reversed in new[] { false, true })
        {
            Face face = TiltedSeamCone(tilt);
            var meshed = Meshed(reversed ? ShapeCasts.Face(face.Reversed()) : face, tilt);
            Assert.Equal(reference.Triangles, meshed.Triangles);
            Assert.Equal(reference.Area, meshed.Area, 1e-9 * reference.Area);
        }
    }

    /// <summary>
    /// Kerf's own natural face of the cone (ShapeFactory.FromSurface), its seam's two pcurves made to lean in its BREP
    /// text, meshed through the public API at 0.01: as the upright seam, 2457 triangles, nothing said, both orientations.
    /// With decision 1930's choice a lean of 1e-8 or more failed, <c>mesh.failed</c> (this face's pcurves come the
    /// other way round from upstream's, which 1930 already meshed).
    /// </summary>
    [Theory]
    [InlineData(2e-16)]
    [InlineData(1e-9)]
    [InlineData(1e-8)]
    [InlineData(-1e-8)]
    [InlineData(1e-7)]
    [InlineData(-1e-7)]
    [InlineData(1e-6)]
    [InlineData(-1e-6)]
    public void A_natural_cone_face_whose_seam_leans_meshes_through_the_public_api(double tilt)
    {
        var inv = System.Globalization.CultureInfo.InvariantCulture;
        var natural = ShapeFactory.FromSurface(s_cone, (new Interval(0, 2 * Math.PI), new Interval(s_vMin, 0))).Value;
        using StringWriter writer = new();
        global::Kerf.Engine.Topology.Tools.BrepTools.Write(natural, writer);
        int changed = 0;
        string text = System.Text.RegularExpressions.Regex.Replace(writer.ToString(), @"(?m)^1 (0|6\.283185\d*) (\S+) 0 (-?1) ?\r?$", m =>
        {
            changed++;
            double dy = double.Parse(m.Groups[3].Value, inv), n = Math.Sqrt(tilt * tilt + 1);
            return string.Format(inv, "1 {0} {1} {2:R} {3:R} ", m.Groups[1].Value, m.Groups[2].Value, tilt / n, dy / n);
        });
        Assert.Equal(2, changed);
        string file = Path.GetTempFileName();
        File.WriteAllText(file, text);
        Assert.True(global::Kerf.Engine.Topology.Tools.BrepTools.Read(out Shape leaning, file));
        File.Delete(file);
        foreach (bool reversed in new[] { false, true })
        {
            var mesh = (reversed ? leaning.Reversed() : leaning).Mesh(new global::Kerf.Meshing.MeshOptions { LinearDeflection = 0.01, Parallel = false });
            Assert.True(mesh.IsSuccess, mesh.IsSuccess ? "" : mesh.Error!.ToString());
            Assert.Empty(mesh.Diagnostics);
            Assert.Equal(2457, mesh.Value.TriangleCount);
        }
    }

    // ---- A bent polyline edge's mesh (decision 2962)

    /// <summary>
    /// A planar face bounded by a degree-1 B-spline (0, 0) → (500, h) → (1000, 0) and two lines, meshed through the public
    /// API at 0.01 and an angle of 0.1: its boundary keeps the deflection, the bend within 0.01 of the mesh's boundary
    /// polyline. With 8.0.1's line test the edge was one chord at every h, 0.02 and 0.05 from the bend, and nothing said.
    /// </summary>
    [Theory]
    [InlineData(0.005)]
    [InlineData(0.02)]
    [InlineData(0.05)]
    public void A_face_bounded_by_a_bent_polyline_meshes_within_its_deflection(double height)
    {
        var bent = new BSplineCurve3D([new Point3D(0, 0, 0), new Point3D(500, height, 0), new Point3D(1000, 0, 0)], [0.0, 0.5, 1.0], [2, 1, 2], 1);
        Wire wire = ShapeFactory.FromEdges([ShapeFactory.FromCurve(bent).Value, ShapeFactory.Line(new Point3D(1000, 0, 0), new Point3D(500, -300, 0)).Value,
                                            ShapeFactory.Line(new Point3D(500, -300, 0), new Point3D(0, 0, 0)).Value]).Value;
        Face face = ShapeFactory.FromPlane(new Plane3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1)), wire).Value;
        var mesh = face.Mesh(new MeshOptions { LinearDeflection = 0.01, AngularDeflection = Angle.FromRadians(0.1), Parallel = false });
        Assert.True(mesh.IsSuccess);
        // The boundary's nodes along the bent edge, in order of x; the polyline through them at x = 500
        double[] xs = [.. mesh.Value.ToPointArray().Where(p => p.Y > -1e-6 && p.Y <= height + 1e-9).Select(p => p.X).Order()];
        double left = xs.Where(x => x <= 500 + 1e-9).Max(), right = xs.Where(x => x >= 500 - 1e-9).Min();
        double yLeft = left * height / 500, yRight = (1000 - right) * height / 500;
        double atBend = right - left < 1e-9 ? yLeft : yLeft + (yRight - yLeft) * (500 - left) / (right - left);
        Assert.True(height - atBend <= 0.01 + 1e-9, $"the bend is {height - atBend} from the mesh's boundary");
    }

    // ---- One circle or arc offset in its plane (decision 2967)

    private const double SourceRadius = 30.0;
    private const double ArcFirst = 1.2 * Math.PI;
    private const double ArcLast = 1.8 * Math.PI;

    private static Face CircleOnPlane(bool isPlaneReversed, bool isArc, bool isEdgeReversed)
    {
        CircleCurve3D curve = new(new Frame3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1)), SourceRadius);
        Edge edge = isArc ? new MakeEdge(curve, ArcFirst, ArcLast).Edge() : new MakeEdge(curve).Edge();
        if (isEdgeReversed)
        {
            edge = ShapeCasts.Edge(edge.Reversed());
        }
        Plane3D plane = new(new Point3D(0, 0, 0), isPlaneReversed ? new Direction3D(0, 0, -1) : new Direction3D(0, 0, 1));
        MakeFace faceMaker = new(plane, new MakeWire(edge).Wire());
        Assert.True(faceMaker.IsDone);
        return faceMaker.Face();
    }

    public static TheoryData<bool, bool, bool, double> CircleMatrix()
    {
        TheoryData<bool, bool, bool, double> data = new();
        foreach (bool isPlaneReversed in new[] { false, true })
        {
            foreach (bool isArc in new[] { true, false })
            {
                foreach (bool isEdgeReversed in new[] { false, true })
                {
                    foreach (double offset in new[] { 14.0, -14.0 })
                    {
                        data.Add(isPlaneReversed, isArc, isEdgeReversed, offset);
                    }
                }
            }
        }
        return data;
    }

    /// <summary>
    /// Upstream's <c>CircularOffset_UsesRequestedSide</c>, ported: one circle or arc on a plane facing +Z or -Z, the edge
    /// forward or reversed, offset by 14 either way with an open result. A circle's offset is the circle of 30 + offset;
    /// an arc's goes to its left as it runs on the plane (30 + offset, or 30 - offset where exactly one of the plane and
    /// the edge is reversed). 8.0.1 put 12 of these 32 on the wrong side (an arc on +Z at -14 gave 44 for 16).
    /// </summary>
    [Theory]
    [MemberData(nameof(CircleMatrix))]
    public void One_circle_or_arc_is_offset_on_the_side_asked(bool isPlaneReversed, bool isArc, bool isEdgeReversed, double offset)
    {
        MakeWireOffset maker = new(CircleOnPlane(isPlaneReversed, isArc, isEdgeReversed), JoinKind.Arc, true);
        maker.Perform(offset);
        Assert.True(maker.IsDone);
        Shape result = maker.Shape();
        Assert.True(new Analyzer(result).IsValid());
        Edge[] edges = [.. result.SubShapes<Edge>()];
        Edge resultEdge = Assert.Single(edges);
        Assert.True(resultEdge.TryGetCurve(out Curve3D? curve, out Interval range));
        CircleCurve3D circle = Assert.IsType<CircleCurve3D>(curve is TrimmedCurve3D trimmed ? trimmed.BasisCurve : curve);
        double change = isArc && (isPlaneReversed != isEdgeReversed) ? -offset : offset;
        Assert.Equal(SourceRadius + change, circle.Radius, global::Kerf.Engine.Foundation.Precision.Confusion());
        Assert.True(circle.Frame.Origin.DistanceTo(new Point3D(0, 0, 0)) <= global::Kerf.Engine.Foundation.Precision.Confusion());
        Assert.Equal(isArc ? ArcLast - ArcFirst : 2 * Math.PI, range.Maximum - range.Minimum, global::Kerf.Engine.Foundation.Precision.PConfusion());
        Assert.Equal(!isArc, Tool.IsClosed(resultEdge));
    }

    /// <summary>
    /// The same matrix through the kernel's public <c>Offset2D</c>, of the face and of its wire on the plane, open and
    /// closed: each built, none refused, the open one's circle on the side asked; a closed result of a whole circle is the
    /// circle of 30 + offset. 8.0.1 refused 6 of them (<c>offset.wrong-side</c>, its own wrong side caught by Kerf's check).
    /// </summary>
    [Theory]
    [MemberData(nameof(CircleMatrix))]
    public void One_circle_or_arc_offset_through_the_public_api_is_built_on_its_side(bool isPlaneReversed, bool isArc, bool isEdgeReversed, double offset)
    {
        Face face = CircleOnPlane(isPlaneReversed, isArc, isEdgeReversed);
        Wire wire = Assert.Single(face.SubShapes<Wire>());
        Face plane = ShapeFactory.FromPlane(new Plane3D(new Point3D(0, 0, 0), isPlaneReversed ? new Direction3D(0, 0, -1) : new Direction3D(0, 0, 1))).Value;
        foreach (bool open in new[] { true, false })
        {
            if (isArc && !open)
            {
                continue; // a closed result of an arc is a slot round it: not one circle
            }
            double expected = SourceRadius + (isArc && (isPlaneReversed != isEdgeReversed) ? -offset : offset);
            foreach (bool viaFace in new[] { true, false })
            {
                var result = viaFace ? face.Offset2D(offset, new Offset2DOptions { OneSided = open })
                                     : wire.Offset2D(offset, plane, new Offset2DOptions { OneSided = open });
                Assert.True(result.IsSuccess, $"open {open}, via face {viaFace}: {(result.IsSuccess ? "" : result.Error!.Message)}");
                Edge edge = Assert.Single(result.Value.Shape.SubShapes<Edge>());
                Assert.True(edge.TryGetCurve(out Curve3D? curve, out _));
                CircleCurve3D circle = Assert.IsType<CircleCurve3D>(curve is TrimmedCurve3D trimmed ? trimmed.BasisCurve : curve);
                Assert.Equal(expected, circle.Radius, 1e-9);
            }
        }
    }

    private static double Length(Shape shape)
    {
        global::Kerf.Engine.Measurement.Properties props = new();
        global::Kerf.Engine.Measurement.MassPropertiesBuilder.LinearProperties(shape, props);
        return props.Mass();
    }

    /// <summary>
    /// A wire offset on an unbounded plane face goes where the face made of the wire sends it: an open polyline to its
    /// right for a positive distance and to its left for a negative one (on a plane facing +Z), as through the face; a
    /// closed square outwards for a positive distance and inwards for a negative one, whichever way it winds. OCCT made
    /// the same domain for both signs there (the plane has no wire of its own), so the open one went to one side for both
    /// and the closed one was refused for one sign (<c>offset.wrong-side</c>).
    /// </summary>
    [Theory]
    [InlineData(false, false)]
    [InlineData(false, true)]
    [InlineData(true, false)]
    [InlineData(true, true)]
    public void A_wire_offset_on_a_plane_goes_where_its_face_sends_it(bool closed, bool clockwise)
    {
        Point3D[] corners = closed
            ? [new(0, 0, 0), new(10, 0, 0), new(10, 10, 0), new(0, 10, 0)]
            : [new(0, 0, 0), new(10, 0, 0), new(10, 10, 0)];
        if (clockwise)
        {
            Array.Reverse(corners);
        }
        MakePolygon polygon = new();
        foreach (Point3D corner in corners)
        {
            polygon.Add(corner);
        }
        if (closed)
        {
            polygon.Close();
        }
        Wire wire = polygon.Wire();
        Face plane = ShapeFactory.FromPlane(new Plane3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1))).Value;
        foreach (double distance in new[] { 1.0, -1.0 })
        {
            var result = wire.Offset2D(distance, plane, new Offset2DOptions { OneSided = !closed });
            Assert.True(result.IsSuccess, result.IsSuccess ? "" : result.Error!.Message);
            Shape offset = result.Value.Shape;
            if (closed)
            {
                Assert.Equal(distance > 0 ? 40 + 2 * Math.PI : 32, Length(offset), 1e-9);
                continue;
            }
            // The first leg, from (0, 0) to (10, 0) (or its last, run back), is offset to y = -1 on the right, +1 on the left
            bool right = distance > 0;
            double y = right != clockwise ? -1 : 1;
            Assert.True(new global::Kerf.Engine.Measurement.Distance.DistanceShapeShape(offset, TestShapes.Vertex(new Point3D(5, y, 0))).Value() <= 1e-9);
            // The same through the face of the wire
            MakeWireOffset viaFace = new(new MakeFace(new Plane3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1)), wire).Face(), JoinKind.Arc, true);
            viaFace.Perform(distance);
            Assert.True(viaFace.IsDone);
            Assert.Equal(Length(viaFace.Shape()), Length(offset), 1e-9);
            Assert.True(new global::Kerf.Engine.Measurement.Distance.DistanceShapeShape(viaFace.Shape(), TestShapes.Vertex(new Point3D(5, y, 0))).Value() <= 1e-9);
        }
    }

    /// <summary>
    /// Upstream's <c>EllipticOffset_UsesRequestedSide</c>: an ellipse's offset goes through the offset curve, whose sign
    /// was already right in 8.0.1 and stays so: the lengths are upstream's.
    /// </summary>
    [Theory]
    [InlineData(true, false, 14.0)]
    [InlineData(true, false, -14.0)]
    [InlineData(true, true, 14.0)]
    [InlineData(true, true, -14.0)]
    [InlineData(false, false, 14.0)]
    [InlineData(false, false, -14.0)]
    [InlineData(false, true, 14.0)]
    [InlineData(false, true, -14.0)]
    public void An_ellipse_is_offset_on_the_side_asked(bool isArc, bool isEdgeReversed, double offset)
    {
        EllipseCurve3D curve = new(new Frame3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1)), 40.0, 30.0);
        Edge edge = isArc ? new MakeEdge(curve, ArcFirst, ArcLast).Edge() : new MakeEdge(curve).Edge();
        if (isEdgeReversed)
        {
            edge = ShapeCasts.Edge(edge.Reversed());
        }
        MakeFace faceMaker = new(new Plane3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1)), new MakeWire(edge).Wire());
        MakeWireOffset maker = new(faceMaker.Face(), JoinKind.Arc, true);
        maker.Perform(offset);
        Assert.True(maker.IsDone);
        Assert.True(new Analyzer(maker.Shape()).IsValid());
        bool isOutward = (offset > 0.0) != (isArc && isEdgeReversed);
        double expected = isArc ? (isOutward ? 93.539 : 48.6671) : (isOutward ? 309.0 : 133.07);
        global::Kerf.Engine.Measurement.Properties props = new();
        global::Kerf.Engine.Measurement.MassPropertiesBuilder.LinearProperties(maker.Shape(), props);
        Assert.Equal(expected, props.Mass(), 0.001);
    }

    // ---- 2D intersections after a failed solve (decision 2964)

    // Two pairs of B-splines from a random search (seed 1, cases 454 and 499 of 500): in each, a solve for a section
    // point fails before others are reached
    private static readonly Dictionary<int, (BSplineCurve2D First, BSplineCurve2D Second)> s_pairs = new()
    {
        [454] = (new BSplineCurve2D([new(0.34802368509025483, -0.7777631083119569), new(0.7455564823241154, -0.17860474141456995), new(1.29033344807201, 1.6452388826871645), new(2.1835318597970432, -1.7192562235021838), new(2.4762437668627935, 1.5589298228791917), new(2.994973019242466, 0.7722524549138169), new(3.532733788605792, -0.8154167005837379), new(4.175223949652351, 1.0358312147504438), new(5.079170767090391, 2.032206032298315), new(5.704142602885646, -0.3756507140463748), new(6.132707712329706, -0.15400395654469057), new(6.770789927586678, -0.469276416324706), new(7.124993636317356, 0.7401137915080477), new(7.746198745175577, 0.9086338343336832), new(8.62069833278798, -2.144346376638956), new(9.07461311396344, 0.8969615783659892), new(9.46640136966506, -0.23383971502439838), new(10.02671581857219, 0.05636309786821765)],
                                   [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13], [6, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 6], 5),
                new BSplineCurve2D([new(0.04981492345678384, -1.4611341277163032), new(0.7015406971688106, 1.0450554867991373), new(1.564433065855146, 1.1269941927338005), new(2.144070840100325, 0.5086603850285432), new(2.940343063995402, 0.9450080208351469), new(3.54967599218929, -1.0813190020222434), new(4.144391640971597, 0.22186882262897611), new(4.427627549996892, -0.2457479523248224), new(5.39868705482161, -0.8747015082021703), new(5.98610711230948, 1.3720024353300797), new(6.41346293579017, 0.19174275657537718), new(7.213472735294361, -1.2025109558387306), new(7.668542657591655, -0.860092260949679), new(8.301686814369953, -0.3155303061424897), new(9.033426131486625, 0.1951440502747173), new(9.505299208047939, 0.33285525596384263), new(10.474894534551956, 0.2923780733772098)],
                                   [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14], [4, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 4], 3)),
        [499] = (new BSplineCurve2D([new(0.08775806477654635, 2.539596041534901), new(1.1126869342348944, -2.3809318336216303), new(2.1167519502885415, 3.181040686615381), new(3.1288857130002627, -2.1251622939883164), new(4.3051916413499, -4.175251711505412), new(5.0721299883779745, 0.1644335744131921), new(6.369505693842426, 1.3258335975747044), new(7.380032992167414, 2.726868602953671), new(8.125534780847623, -4.04595088828602), new(9.198186050261457, -0.8553612106584494), new(10.176139920799127, -2.774470479264467)],
                                   [0, 1, 2, 3, 4, 5, 6], [6, 1, 1, 1, 1, 1, 6], 5),
                new BSplineCurve2D([new(0.23681657027304945, -2.120505128073929), new(0.6344482190950999, 0.6926168453545729), new(1.4968487858990434, 1.4700980280269522), new(1.9789558661188724, -2.499581190564011), new(2.621083249394355, 1.3318757351150197), new(3.3701332075265857, 1.371740433965022), new(4.125634350057521, -3.429903986253329), new(4.588118438475354, -1.7802185693674302), new(5.3307967769591125, -0.9380076399654699), new(6.071784313277707, 3.906100135772501), new(6.525665629550659, 0.20372072337730202), new(6.935716511011457, 2.2190623283774658), new(7.519371544252788, 2.782379307639673), new(8.393730265213517, -0.1846732128224542), new(8.753794289661476, -0.4060648631538796), new(9.601354681992138, -4.2310515540015246), new(10.471971855020138, -0.7805185378941718)],
                                   [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14], [4, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 4], 3)),
    };

    // The crossings of two curves counted independently: their polylines of 4000 chords each, crossing chord by chord
    private static int PolylineCrossings(Curve2D first, Curve2D second)
    {
        const int n = 4000;
        Point2D[] Sample(Curve2D c) => [.. Enumerable.Range(0, n + 1).Select(i => c.Value(c.FirstParameter + (c.LastParameter - c.FirstParameter) * i / n))];
        Point2D[] a = Sample(first), b = Sample(second);
        static double Cross(Point2D o, Point2D p, Point2D q) => (p.X - o.X) * (q.Y - o.Y) - (p.Y - o.Y) * (q.X - o.X);
        int count = 0;
        for (int i = 0; i < n; i++)
        {
            double minX = Math.Min(a[i].X, a[i + 1].X), maxX = Math.Max(a[i].X, a[i + 1].X);
            double minY = Math.Min(a[i].Y, a[i + 1].Y), maxY = Math.Max(a[i].Y, a[i + 1].Y);
            for (int j = 0; j < n; j++)
            {
                if (Math.Max(b[j].X, b[j + 1].X) < minX || Math.Min(b[j].X, b[j + 1].X) > maxX
                    || Math.Max(b[j].Y, b[j + 1].Y) < minY || Math.Min(b[j].Y, b[j + 1].Y) > maxY)
                {
                    continue;
                }
                if (Math.Sign(Cross(a[i], a[i + 1], b[j])) * Math.Sign(Cross(a[i], a[i + 1], b[j + 1])) < 0
                    && Math.Sign(Cross(b[j], b[j + 1], a[i])) * Math.Sign(Cross(b[j], b[j + 1], a[i + 1])) < 0)
                {
                    count++;
                }
            }
        }
        return count;
    }

    /// <summary>
    /// Two B-splines cross as often as their polylines do, each crossing found on both curves. 8.0.1's
    /// <c>IntCurve_ExactIntersectionPoint</c> kept its error flag set after one failed solve, so <c>IntPolyPolyGen</c>
    /// skipped every later section point, roots too: these pairs gave 1 crossing of 4 and 4 of 9, as a success.
    /// </summary>
    [Theory]
    [InlineData(454, 4)]
    [InlineData(499, 9)]
    public void Two_curves_crossings_after_a_failed_solve_are_all_found(int pair, int crossings)
    {
        var (first, second) = s_pairs[pair];
        Assert.Equal(crossings, PolylineCrossings(first, second));
        var hits = first.Intersect(second);
        Assert.True(hits.IsSuccess);
        Assert.Equal(crossings, hits.Value.Length);
        foreach (var hit in hits.Value)
        {
            Assert.True(first.Value(hit.FirstParameter).DistanceTo(hit.Point) <= 1e-6);
            Assert.True(second.Value(hit.SecondParameter).DistanceTo(hit.Point) <= 1e-6);
        }
    }

    // ---- The law B-spline's weights (decision 2963)

    /// <summary>
    /// The law B-spline refuses a weight that isn't a positive finite number in its constructor and in its setter (review
    /// 1: the setter let NaN and infinity through).
    /// </summary>
    [Theory]
    [InlineData(double.NaN)]
    [InlineData(double.PositiveInfinity)]
    [InlineData(0.0)]
    public void The_law_bsplines_weights_are_positive_and_finite(double weight)
    {
        var poles = NCollection_Array1<double>.From([1.0, 2.0, 3.0]);
        var knots = NCollection_Array1<double>.From([0.0, 1.0]);
        var mults = NCollection_Array1<int>.From([3, 3]);
        Assert.Throws<global::Kerf.Engine.Foundation.ConstructionErrorException>(() =>
            new global::Kerf.Engine.Construction.Laws.BSpline(poles, NCollection_Array1<double>.From([1.0, weight, 1.0]), knots, mults, 2));
        var law = new global::Kerf.Engine.Construction.Laws.BSpline(poles, NCollection_Array1<double>.From([1.0, 2.0, 1.0]), knots, mults, 2);
        Assert.Throws<global::Kerf.Engine.Foundation.ConstructionErrorException>(() => law.SetWeight(2, weight));
    }

    // ---- A thick solid whose glue leaves a shell open (decision 2969)

    /// <summary>
    /// Upstream's <c>ThickSolidDoesNotReportOpenShellsAsSuccess</c>: a quarter revolution of a profile with an elliptic
    /// arc, its two end faces removed, thickened by 1 with intersections. Done, its result is valid; else it reports an
    /// error. 8.0.1 put a shell the glue left open into the solid and marked it closed.
    /// </summary>
    [Fact]
    public void A_thick_solid_whose_glue_leaves_a_shell_open_isnt_a_success()
    {
        EllipseCurve3D ellipse = new(new Frame3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1)), 15.0, 10.0);
        Transform3D rotation = new Transform3D().WithRotation(new Axis3D(new Point3D(0, 0, 0), new Direction3D(1, 0, 0)), Angle.FromRadians(Math.PI / 2.0));
        Curve3D turned = (Curve3D)ellipse.Transformed(rotation);
        MakeEdge arc = new(turned, 0.0, Math.PI / 2.0);
        Assert.True(arc.IsDone);
        MakePolygon polygon = new(new Point3D(0.0, 0.0, 10.0), new Point3D(0.0, 0.0, -10.0), new Point3D(25.0, 0.0, -10.0), new Point3D(15.0, 0.0, 0.0));
        Assert.True(polygon.IsDone);
        MakeWire wire = new(arc.Edge());
        wire.Add(polygon.Wire());
        Assert.True(wire.IsDone);
        MakeFace profile = new(wire.Wire(), true);
        Assert.True(profile.IsDone);
        ApiMakeRevol revolution = new(profile.Face(), new Axis3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1)), Math.PI / 2.0);
        Assert.True(revolution.IsDone);
        Assert.True(new Analyzer(revolution.Shape()).IsValid());

        MakeOffset offset = new();
        offset.Initialize(revolution.Shape(), 1.0, 1.0e-7, OffsetMode.Skin, true, false, JoinKind.Intersection);
        offset.AddFace(ShapeCasts.Face(revolution.FirstShape()));
        offset.AddFace(ShapeCasts.Face(revolution.LastShape()));
        offset.MakeThickSolid();
        if (offset.IsDone)
        {
            Assert.True(new Analyzer(offset.Shape()).IsValid());
            foreach (Shell shell in offset.Shape().SubShapes<Shell>())
            {
                Assert.True(Tool.IsClosed(shell));
            }
        }
        else
        {
            Assert.NotEqual(Error.NoError, offset.Error());
        }
    }

    /// <summary>Upstream's <c>ThickSolidWithDegeneratePoleEdges</c>: a sphere's cap with its plane removed thickens inwards, valid.</summary>
    [Fact]
    public void A_spheres_cap_with_its_plane_removed_thickens()
    {
        Shape cap = new MakeSphere(5.0, -Math.PI / 2.0, 40.0 * Math.PI / 180.0, 2.0 * Math.PI).Shape();
        Assert.True(new Analyzer(cap).IsValid());
        MakeOffset offset = new();
        offset.Initialize(cap, -1.0, 1.0e-7, OffsetMode.Skin, false, false, JoinKind.Arc);
        int removed = 0;
        foreach (Face face in cap.SubShapes<Face>())
        {
            if (Tool.Surface(face) is PlaneSurface)
            {
                offset.AddFace(face);
                removed++;
            }
        }
        Assert.Equal(1, removed);
        offset.MakeThickSolid();
        Assert.True(offset.IsDone);
        Assert.True(new Analyzer(offset.Shape()).IsValid());
    }
}
