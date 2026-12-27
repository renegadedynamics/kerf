// Differential tests: shapes built with Python build123d's direct API (tests/reference/topology_reference.py)
// rebuilt by the port, comparing volume, area, centre, bounding box and topology counts.
using System.Text.Json;
using Xunit.Sdk;
using Kerf.Measurement;

namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;

public class TopologyReferenceTests
{
    static readonly JsonElement Data = JsonDocument.Parse(
        File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "Reference", "topology.json"))).RootElement;

    static Solid Box(double l, double w, double h, Point3D? at = null) => global::Kerf.Construction.Primitives.Box(l, w, h, Frame3D.At(at ?? new Point3D(0, 0, 0))).Value.Shape;

    /// <summary>The cases, named as in topology_reference.py.</summary>
    static Dictionary<string, Func<Shape>> Cases()
    {
        var block = Box(10, 10, 10);
        var rect = global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-4 * 0.5, 4 * 0.5), new Interval(-2 * 0.5, 2 * 0.5)), checkResult: true).Value;
        var holed = global::Kerf.Construction.ShapeFactory.FromWires(global::Kerf.Construction.ShapeFactory.Polygon([Frame3D.XY.FromLocalCoordinates(new Point3D(6 / 2.0, 6 / 2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(6 / 2.0, 6 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(6 / -2.0, 6 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(6 / -2.0, 6 / 2.0, 0))], closed: true).Value, [global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 1)).Value]).Value], planarOnly: true, fix: true).Value;
        var path = global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(0, 0, 5)).Value, new ThreePointArc(new Point3D(0, 0, 5), new Point3D(0.6, 0, 6.2), new Point3D(2, 0, 7)).Edge]).Value;
        var square = global::Kerf.Construction.ShapeFactory.Polygon([Frame3D.XY.FromLocalCoordinates(new Point3D(4 / 2.0, 4 / 2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(4 / 2.0, 4 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(4 / -2.0, 4 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(4 / -2.0, 4 / 2.0, 0))], closed: true).Value;
        Point3D[] splinePoints = [new Point3D(0, 0, 0), new Point3D(1, 2, 0), new Point3D(3, 1, 1), new Point3D(4, 3, 0)];
        return new()
        {
            // Primitives
            ["box"] = () => Box(1, 2, 3),
            ["cylinder"] = () => global::Kerf.Construction.Primitives.Cylinder(2, 5).Value.Shape,
            ["partial_cylinder"] = () => global::Kerf.Construction.Primitives.Cylinder(2, 5, Frame3D.XZ, sweepAngle: Angle.FromDegrees(120)).Value.Shape,
            ["cone"] = () => global::Kerf.Construction.Primitives.Cone(3, 1, 4).Value.Shape,
            ["sphere"] = () => global::Kerf.Construction.Primitives.Sphere(2.5).Value.Shape,
            ["partial_sphere"] = () => global::Kerf.Construction.Primitives.Sphere(2, new global::Kerf.Construction.SphereOptions { MinLatitude = Angle.FromDegrees(-45), MaxLatitude = Angle.FromDegrees(60), SweepAngle = Angle.FromDegrees(270) }).Value.Shape,
            ["torus"] = () => global::Kerf.Construction.Primitives.Torus(5, 1).Value.Shape,
            ["wedge"] = () => global::Kerf.Construction.Primitives.Wedge(4, 3, 2, new global::Kerf.Construction.WedgeOptions { TopMinimum = (1, 0.5), TopMaximum = (3, 1.5) }, Frame3D.XY).Value.Shape,
            // Booleans
            ["box_minus_cylinder"] = () => Box(10, 10, 10, new Point3D(-5, -5, -5)) - global::Kerf.Construction.Primitives.Cylinder(3, 10, Frame3D.At(new Point3D(0, 0, -5))).Value.Shape,
            ["box_plus_box"] = () => Box(2, 2, 2) + Box(2, 2, 2, new Point3D(1, 1, 1)),
            ["box_and_sphere"] = () => Box(4, 4, 4, new Point3D(-2, -2, -2)) & global::Kerf.Construction.Primitives.Sphere(2.5).Value.Shape,
            ["disjoint_fuse"] = () => Box(1, 1, 1) + Box(1, 1, 1, new Point3D(3, 0, 0)),
            ["pocket"] = () => Box(20, 20, 10) - Box(10, 10, 10, new Point3D(5, 5, 5)),
            // Features
            ["fillet_top"] = () => block.FilletedOrThrow(1.5, block.Edges().GroupBy(Axis3D.ZAxis).Last()),
            ["chamfer_vertical"] = () => block.ChamferedOrThrow(1, null, null, block.Edges().ParallelTo(Axis3D.ZAxis)),
            ["chamfer_asymmetric"] = () => block.ChamferedOrThrow(2, 1, null, block.Edges().GroupBy(Axis3D.ZAxis).Last()),
            ["hollow"] = () => block.Hollow([block.Faces().OrderBy(Axis3D.ZAxis).Last()], -1),
            ["offset_3d"] = () => block.Offset3D(null, 1),
            // Faces and extrusions
            ["rect_face"] = () => rect,
            ["extrude_rect"] = () => (Solid)global::Kerf.Construction.Sweeps.Extrude(rect, new Vector3D(0, 0, 3)).Value.Shape,
            ["extrude_taper"] = () => Operations.Extrude(global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-4 * 0.5, 4 * 0.5), new Interval(-4 * 0.5, 4 * 0.5)), checkResult: true).Value, 2, new ModelExtrudeOptions { Taper = Angle.FromDegrees(10), Direction = new Vector3D(0, 0, 2), Clean = false }).Value.Solids()[0],
            ["revolve_rect"] = () => (Solid)global::Kerf.Construction.Sweeps.Revolve(global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XZ.Offset(0).ShiftOriginBy(3, 0)))), (new Interval(-1 * 0.5, 1 * 0.5), new Interval(-2 * 0.5, 2 * 0.5)), checkResult: true).Value, Axis3D.ZAxis, Angle.FromDegrees(270), copyProfile: true).Value.Shape,
            ["holed_face"] = () => holed,
            ["extrude_holed"] = () => (Solid)global::Kerf.Construction.Sweeps.Extrude(holed, new Vector3D(0, 0, 1)).Value.Shape,
            ["thicken_face"] = () => Operations.Thicken(global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-3 * 0.5, 3 * 0.5), new Interval(-3 * 0.5, 3 * 0.5)), checkResult: true).Value, 0.5).Value.Solids()[0],
            ["face_from_spline_wire"] = () => global::Kerf.Construction.ShapeFactory.FromWire(global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([new Spline([new Point3D(0, 0, 0), new Point3D(2, 1, 0), new Point3D(4, 0, 0)]).Edge, global::Kerf.Construction.ShapeFactory.Line(new Point3D(4, 0, 0), new Point3D(0, 0, 0)).Value]).Value).Value,
            // Lofts and sweeps
            ["loft"] = () => (Solid)global::Kerf.Construction.Sweeps.Loft([.. ((IEnumerable<Wire>)[global::Kerf.Construction.ShapeFactory.Polygon([Frame3D.XY.FromLocalCoordinates(new Point3D(4 / 2.0, 4 / 2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(4 / 2.0, 4 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(4 / -2.0, 4 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(4 / -2.0, 4 / 2.0, 0))], closed: true).Value, global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY.Offset(5), 1)).Value]).Value]).Select(shape => ((IShape)shape).AsShape())]).Value.Shape,
            ["loft_ruled"] = () => (Solid)global::Kerf.Construction.Sweeps.Loft([.. ((IEnumerable<Wire>)[global::Kerf.Construction.ShapeFactory.Polygon([Frame3D.XY.FromLocalCoordinates(new Point3D(2 / 2.0, 2 / 2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(2 / 2.0, 2 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(2 / -2.0, 2 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(2 / -2.0, 2 / 2.0, 0))], closed: true).Value, global::Kerf.Construction.ShapeFactory.Polygon([Frame3D.XY.Offset(3).FromLocalCoordinates(new Point3D(1.0 / 2.0, 1.0 / 2.0, 0)), Frame3D.XY.Offset(3).FromLocalCoordinates(new Point3D(1.0 / 2.0, 1.0 / -2.0, 0)), Frame3D.XY.Offset(3).FromLocalCoordinates(new Point3D(1.0 / -2.0, 1.0 / -2.0, 0)), Frame3D.XY.Offset(3).FromLocalCoordinates(new Point3D(1.0 / -2.0, 1.0 / 2.0, 0))], closed: true).Value]).Select(shape => ((IShape)shape).AsShape())], new global::Kerf.Construction.LoftOptions { Ruled = true }).Value.Shape,
            ["loft_to_vertex"] = () => (Solid)global::Kerf.Construction.Sweeps.Loft([global::Kerf.Construction.ShapeFactory.Polygon([Frame3D.XY.FromLocalCoordinates(new Point3D(2 / 2.0, 2 / 2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(2 / 2.0, 2 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(2 / -2.0, 2 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(2 / -2.0, 2 / 2.0, 0))], closed: true).Value, global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(0, 0, 3))]).Value.Shape,
            // build123d's transition is transformed; the kernel's default right corner can't meet the arc after the 11.3° corner
            ["sweep_circle"] = () => global::Kerf.Construction.Sweeps.Sweep(global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 0.5)).Value]).Value, path,
                                                 new global::Kerf.Construction.SweepOptions { Transition = global::Kerf.Construction.TransitionMode.Transformed }).Value.Shape,
            ["sweep_helix"] = () => global::Kerf.Construction.Sweeps.Sweep(global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.At(new Point3D(3, 0, 0), zDirection: new Vector3D(0, 1, 0)), 0.2)).Value]).Value,
                                                global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([new Helix(2, 6, 3).Edge]).Value,
                                                // at build123d's fit, OCCT's 1e-4 (decision 3427): Kerf's default 1e-5 gives 7.10611577,
                                                // 8.5e-8 from the true 7.10611517 (π r² cos θ × length), build123d's 1.6e-6 off it
                                                new global::Kerf.Construction.SweepOptions { Frame = global::Kerf.Construction.SweepFrame.Frenet, Tolerance = 1e-4 }).Value.Shape,
            // Edges and wires
            ["line"] = () => global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(3, 4, 0)).Value,
            ["circle"] = () => global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 2)).Value,
            ["arc"] = () => global::Kerf.Construction.ShapeFactory.FromCurve(TrimmedCurve3D.Arc(new Circle3D(Frame3D.XY, 2), Angle.FromDegrees(30), Angle.FromDegrees(200)).Value).Value,
            ["arc_cw"] = () => global::Kerf.Construction.ShapeFactory.Arc(new Circle3D(Frame3D.XY, 2), Angle.FromDegrees(200), Angle.FromDegrees(30), counterclockwise: false).Value,
            ["arc_xz"] = () => global::Kerf.Construction.ShapeFactory.FromCurve(TrimmedCurve3D.Arc(new Circle3D(Frame3D.XZ, 1.5), Angle.FromDegrees(0), Angle.FromDegrees(90)).Value).Value,
            ["ellipse"] = () => global::Kerf.Construction.ShapeFactory.FromCurve(new EllipseCurve3D(new Ellipse3D(Frame3D.XY, 3, 1))).Value,
            ["ellipse_arc"] = () => global::Kerf.Construction.ShapeFactory.Arc(Ellipse3D.FromRadii(Frame3D.XY, 1, 3), Angle.FromDegrees(10 - 90), Angle.FromDegrees(250 - 90)).Value,   // from the major axis, y
            ["spline"] = () => new Spline(splinePoints).Edge,
            ["spline_tangents"] = () => new Spline([new SplinePoint(new Point3D(0, 0, 0)) { Tangents = [new SplineTangent.Along(new Vector3D(0, 1, 0))] }, new Point3D(2, 1, 0), new SplinePoint(new Point3D(4, 0, 0)) { Tangents = [new SplineTangent.Along(new Vector3D(0, -1, 0))] }]).Edge,
            ["bezier"] = () => new Bezier(new Point3D(0, 0, 0), new Point3D(1, 2, 0), new Point3D(3, 2, 0), new Point3D(4, 0, 0)).Edge,
            ["helix"] = () => new Helix(1, 4, 2).Edge,
            // build123d measures the pitch along the cone's slope, Kerf along the axis (issue 261, decision 87602): the same helix
            ["conical_helix"] = () => new Helix(Math.Cos(Math.PI / 12), 4, 2, coneAngle: Angle.FromDegrees(15)).Edge,
            ["three_point_arc"] = () => new ThreePointArc(new Point3D(0, 0, 0), new Point3D(1, 1, 0), new Point3D(2, 0, 0)).Edge,
            ["tangent_arc"] = () => new TangentArc(new Point3D(0, 0, 0), new Point3D(2, 2, 0), new Vector3D(1, 0, 0)).Edge,
            ["trimmed_spline"] = () => new Spline(splinePoints).Edge.Trim(0.2, 0.7),
            ["polygon"] = () => global::Kerf.Construction.ShapeFactory.Polygon([new Point3D(0, 0, 0), new Point3D(3, 0, 0), new Point3D(3, 2, 0), new Point3D(1, 3, 0)], closed: true).Value,
            ["rect_wire"] = () => global::Kerf.Construction.ShapeFactory.Polygon([Frame3D.XZ.FromLocalCoordinates(new Point3D(5.0 / 2.0, 3.0 / 2.0, 0)), Frame3D.XZ.FromLocalCoordinates(new Point3D(5.0 / 2.0, 3.0 / -2.0, 0)), Frame3D.XZ.FromLocalCoordinates(new Point3D(5.0 / -2.0, 3.0 / -2.0, 0)), Frame3D.XZ.FromLocalCoordinates(new Point3D(5.0 / -2.0, 3.0 / 2.0, 0))], closed: true).Value,
            ["offset_wire"] = () => global::Kerf.Construction.ShapeFactory.Polygon([Frame3D.XY.FromLocalCoordinates(new Point3D(4 / 2.0, 2 / 2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(4 / 2.0, 2 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(4 / -2.0, 2 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(4 / -2.0, 2 / 2.0, 0))], closed: true).Value.Offset2D(0.5).AsShape(),
            ["offset_wire_intersection"] = () => global::Kerf.Construction.ShapeFactory.Polygon([Frame3D.XY.FromLocalCoordinates(new Point3D(4 / 2.0, 2 / 2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(4 / 2.0, 2 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(4 / -2.0, 2 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(4 / -2.0, 2 / 2.0, 0))], closed: true).Value.Offset2D(-0.5, kind: JoinKind.Intersection).AsShape(),
            ["offset_arc"] = () => global::Kerf.Construction.ShapeFactory.FromCurve(TrimmedCurve3D.Arc(new Circle3D(Frame3D.XY, 3), Angle.FromDegrees(0), Angle.FromDegrees(120)).Value).Value.Offset2D(0.5).AsShape(),
            ["offset_arc_left"] = () => global::Kerf.Construction.ShapeFactory.FromCurve(TrimmedCurve3D.Arc(new Circle3D(Frame3D.XY, 3), Angle.FromDegrees(0), Angle.FromDegrees(120)).Value).Value.Offset2D(0.5, side: Side.Left).AsShape(),
            ["chamfer_wire"] = () => square.Chamfer2DOrThrow(1, 0.5, square.Vertices()[..2]),
            // Transforms
            ["mirror_box"] = () => Box(1, 2, 3, new Point3D(1, 1, 1)).Mirrored(Frame3D.YZ),
            ["rotate_box"] = () => Box(1, 2, 3).Rotated(Axis3D.ZAxis, Angle.FromDegrees(30)),
            ["scale_box"] = () => Box(1, 2, 3).Scaled(2),
            ["scale_box_xyz"] = () => Box(1, 2, 3).Scaled(new Vector3D(1, 2, 3)),
            // build123d's transformed(rotate, offset): its geometry turned about X, Y then Z and moved (the kernel's Transformed)
            ["transformed_box"] = () => Kerf.Construction.ShapeTransforms.Transformed((Shape)Box(1, 2, 3), (Placement.Translation(1, 2, 3) * Placement.Rotation(Angle.FromDegrees(10), Angle.FromDegrees(20), Angle.FromDegrees(30))).Transform, copyGeometry: true).Value.Shape,
            ["located_cylinder"] = () => global::Kerf.Construction.Primitives.Cylinder(1, 2).Value.Shape.Located(Placement.At(new Point3D(1, 2, 3), Angle.FromDegrees(30), Angle.FromDegrees(0), Angle.FromDegrees(45))),
            // Splits
            ["split_top"] = () => Box(2, 2, 2).Split(Frame3D.At(new Point3D(0, 0, 0.5)))[0],
            ["split_bottom"] = () => Box(2, 2, 2).Split(Frame3D.At(new Point3D(0, 0, 0.5)), Keep.Bottom)[0],
            // Clean
            ["clean_fuse"] = () => (Box(1, 1, 1) + Box(1, 1, 1, new Point3D(1, 0, 0))).Clean(),
        };
    }

    public static TheoryData<string> Names => [.. Cases().Keys];

    static void Close(double expected, double actual, string what, double tolerance = 1e-9)
    {
        if (Math.Abs(expected - actual) > tolerance * Math.Max(1, Math.Abs(expected)))
            throw new XunitException($"{what}: expected {expected:R} got {actual:R}");
    }

    // Kerf (decision 2977): boxes larger than build123d's until the face oracle proves a cut. None now: box_and_sphere (a
    // 4 mm cube at the origin and a sphere of radius 2.5) was ±2.5 in x and y, the sphere's points furthest along them lying
    // in the holes the cube's faces cut, until decision 3170 proved them out of the face. Its true extent is ±2 each way
    // (the cube's faces, which the solid reaches: (±2, 0, 0) is inside the sphere), build123d's box, compared below
    static readonly Dictionary<string, (Vector3D Min, Vector3D Max)> LooserUntilProved = new();

    static void CloseVector(Vector3D expected, Vector3D actual, string what, double tolerance)
    {
        double[] e = [expected.X, expected.Y, expected.Z], a = [actual.X, actual.Y, actual.Z];
        for (int i = 0; i < 3; i++)
            Close(e[i], a[i], $"{what}[{i}]", tolerance);
    }

    static void CloseVector(JsonElement expected, Point3D actual, string what, double tolerance) =>
        CloseVector(expected, actual.ToVector(), what, tolerance);

    static void CloseVector(JsonElement expected, Vector3D actual, string what, double tolerance)
    {
        double[] a = [actual.X, actual.Y, actual.Z];
        for (int i = 0; i < 3; i++)
            Close(expected[i].GetDouble(), a[i], $"{what}[{i}]", tolerance);
    }

    [Fact]
    public void EveryReferenceCaseIsBuilt() =>
        Assert.Equal(Data.EnumerateObject().Select(p => p.Name).Order(), Cases().Keys.Order());

    [Theory]
    [MemberData(nameof(Names))]
    public void MatchesBuild123d(string name)
    {
        var expected = Data.GetProperty(name);
        var shape = Cases()[name]();
        // A build123d composite of pieces (a Part of solids…) is the kernel's compound
        var expectedType = expected.GetProperty("type").GetString() is "Part" or "Sketch" or "Curve" ? "Compound" : expected.GetProperty("type").GetString();
        Assert.Equal(expectedType, TopoUtil.KindName(shape));
        Assert.Equal(expected.GetProperty("vertices").GetInt32(), shape.Vertices().Count);
        Assert.Equal(expected.GetProperty("edges").GetInt32(), shape.Edges().Count);
        Assert.Equal(expected.GetProperty("faces").GetInt32(), shape.Faces().Count);
        Assert.Equal(expected.GetProperty("solids").GetInt32(), shape.Solids().Count);
        Assert.Equal(expected.GetProperty("valid").GetBoolean(), shape.IsValid);
        // Boxes come from the same OCCT algorithms, so they agree closely; areas and volumes to the precision asked for, as build123d integrates by the fixed default
        Close(expected.GetProperty("volume").GetDouble(), shape.Volume, "volume", 1e-6);
        Close(expected.GetProperty("area").GetDouble(), shape.Area, "area", 1e-6);
        var box = shape.Bounds().Value;
        if (LooserUntilProved.TryGetValue(name, out var looser))
        {
            // Kerf (decision 2977): a box larger than build123d's where the cut of a side back to the face's edges isn't
            // proved yet, pinned: it holds build123d's box, and is this, so one closed by the face oracle (the next lane) or
            // moved fails
            double[] min = [box.Minimum.X, box.Minimum.Y, box.Minimum.Z], max = [box.Maximum.X, box.Maximum.Y, box.Maximum.Z];
            for (int i = 0; i < 3; i++)
            {
                Assert.True(min[i] <= expected.GetProperty("bbox_min")[i].GetDouble() + 1e-7 && max[i] >= expected.GetProperty("bbox_max")[i].GetDouble() - 1e-7,
                            $"{name}'s box doesn't hold build123d's on axis {i}");
            }
            CloseVector(looser.Min, box.Minimum.ToVector(), "bbox min (looser until proved)", 1e-7);
            CloseVector(looser.Max, box.Maximum.ToVector(), "bbox max (looser until proved)", 1e-7);
        }
        else
        {
            CloseVector(expected.GetProperty("bbox_min"), box.Minimum, "bbox min", 1e-7);
            CloseVector(expected.GetProperty("bbox_max"), box.Maximum, "bbox max", 1e-7);
        }
        // These lengths and midpoints were by too few Gauss points (decision 1768): the ellipse's centre, half way round
        // it, was recorded at x = -2.99867 and not -3. ArcLengthLawTests holds them to the true length
        double along = name is "bezier" or "ellipse" or "ellipse_arc" or "spline_tangents" ? 0.05 : 1e-7;
        if (expected.TryGetProperty("center", out var center))
            CloseVector(center, shape.Center(), "center", Math.Max(along, 1e-5));   // and its centres of mass by the fixed default
        if (expected.TryGetProperty("length", out var length))
            Close(length.GetDouble(), TopoUtil.As1D(shape).Length, "length", along);
    }
}
