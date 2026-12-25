// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).
using Kerf.Construction;

using System.Reflection;
using Kerf.Geometry;
using Kerf.Topology;
using Xunit.Abstractions;

namespace Kerf.Modeling.Tests.Objects;

using Kerf.Modeling;

/// <summary>
/// The positions an object keeps (a polygon's points, a slot's centre, an arc's ends, a triangle's sides) stay true through
/// every move, locate, turn, translation and mirror that keeps its class (decision 3120, the owner's Q10), and from the
/// start through a sketch object's own alignment and turn (decision 3121). Every concrete object × every such
/// transformation: each position property of the copy is the same transformation of the original's.
/// </summary>
public class PositionsStayTrueTests(ITestOutputHelper output)
{
    private static Point3D P(double x, double y, double z = 0) => new(x, y, z);

    private static readonly Line Guide = new(P(0, 0), P(10, 5));

    // One of every concrete object of the layer (the base kinds too), turned and aligned where it can be, so its own
    // construction moved it from where it worked out what it keeps
    private static IEnumerable<ModelShape> Samples() =>
    [
        new Part(new Box(1, 2, 3).Shape), new Sketch(new Rectangle(2, 1).Shape), new Curve(Guide.Shape),
        new Assembly([new Box(1, 1, 1), Placement.Translation(3, 0, 0) * new Sphere(1)]),
        new Box(1, 2, 3, align: new Alignment(Align.Minimum, Align.Maximum, Align.Center)), new Cylinder(1, 3), new Cone(2, 1, 3), new Sphere(2),
        new Torus(3, 1), new ConvexPolyhedron([P(0, 0), P(4, 0), P(0, 3), P(1, 1, 2)]),
        new Hole(1, 5), new CounterBoreHole(1, 2, 1, 5), new CounterSinkHole(1, 2, 5),
        new Circle(2, align: new Alignment(Align.Minimum, Align.Minimum)), new Ellipse(3, 1, Angle.FromDegrees(20)),
        new Rectangle(4, 2, Angle.FromDegrees(30), new Alignment(Align.Minimum, Align.Maximum)), new RectangleRounded(4, 3, 0.5, Angle.FromDegrees(15)),
        new RegularPolygon(2, 6, rotation: Angle.FromDegrees(10)), new Trapezoid(6, 2, Angle.FromDegrees(60), rotation: Angle.FromDegrees(25)),
        new Superellipse(4, 2, rotation: Angle.FromDegrees(40)),
        new Polygon([P(0, 0), P(5, 0), P(6, 3), P(1, 4)], Angle.FromDegrees(30), new Alignment(Align.Minimum, Align.Center)),
        new Polygon(P(1, 1), P(4, 1), P(2, 5)),
        new SlotOverall(10, 2, Angle.FromDegrees(20)), new SlotCenterToCenter(6, 2, Angle.FromDegrees(35)),
        new SlotCenterPoint(P(1, 2), P(5, 4), 2, Angle.FromDegrees(45)), new SlotCenterPoint(P(-1, 0), P(3, 0), 1),
        new SlotCurve(new Line(P(0, 0), P(8, 3)).Edge, 1.5, Angle.FromDegrees(30)), new SlotCurve(Guide, 1),
        new Triangle(3, 4, 5, align: new Alignment(Align.Minimum, Align.Minimum), rotation: Angle.FromDegrees(70)),
        new Triangle(sideA: 6, angleB: Angle.FromDegrees(40), angleC: Angle.FromDegrees(75)),
        new Line(P(0, 0), P(3, 4, 5)), new PolarLine(P(1, 1), 5, Angle.FromDegrees(30)),
        new Polyline([P(0, 0), P(3, 0), P(3, 4)]), new FilletPolyline([P(0, 0), P(5, 0), P(5, 5)], 1),
        new CenterArc(P(1, 1), 3, Angle.FromDegrees(10), Angle.FromDegrees(100)), new RadiusArc(P(0, 0), P(4, 0), 3),
        new SagittaArc(P(0, 0), P(4, 0), 1), new ThreePointArc(P(0, 0), P(2, 1), P(4, 0)),
        new TangentArc(P(0, 0), P(3, 3), new Vector3D(1, 0, 0)), new TangentRadiusArc(P(1, 2, 3), new Vector3D(1, 1, 0), 2, Angle.FromDegrees(120)),
        new DoubleTangentArc(P(0, 5), new Vector3D(1, 0, 0), new Line(P(10, 0), P(30, 20))),
        new EllipticalCenterArc(P(1, 0), 3, 2, Angle.FromDegrees(0), Angle.FromDegrees(140)),
        new EllipticalStartArc(P(0, 0), new Vector3D(1, 0, 0), 2, 1, Angle.FromDegrees(90), startAngle: Angle.FromDegrees(30)),
        new HyperbolicCenterArc(P(0, 0), 2, 1, Angle.FromDegrees(0), sweepAngle: Angle.FromDegrees(90)),
        new ParabolicCenterArc(P(0, 0), 1, Angle.FromDegrees(0), sweepAngle: Angle.FromDegrees(90)),
        new Helix(2, 6, 1), new Spline([P(0, 0), P(2, 3), P(5, 1), P(7, 4)]), new Bezier([P(0, 0), P(2, 4), P(5, 4), P(6, 0)]),
        new BSpline([P(0, 0), P(1, 3), P(4, 3), P(5, 0)], [0, 0, 0, 0, 1, 1, 1, 1], 3),
        new BridgeCurve(new BridgeEnd(new Line(P(0, 0), P(2, 0)).Edge, 1.0) { Continuity = GeometricContinuity.G1 }, new BridgeEnd(new Line(P(4, 2), P(4, 5)).Edge, 0.0) { Continuity = GeometricContinuity.G1 }),
        new ProjectedCurve(new Line(P(0, 0, 3), P(2, 1, 4)), [Face.FromSurface(new PlaneSurface(new CoordinateSystem(P(0, 0), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0))), (new Interval(-5, 5), new Interval(-5, 5))).Value],
                           new ProjectionOptions { Direction = new Vector3D(0, 0, -1) }),
        new SectionCurve(Face.FromSurface(new PlaneSurface(new CoordinateSystem(P(0, 0), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0))), (new Interval(-5, 5), new Interval(-5, 5))).Value,
                         Face.FromSurface(new SphericalSurface(new CoordinateSystem(P(0, 0, 0.5), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0)), 2), (new Interval(0, 2 * Math.PI), new Interval(-Math.PI / 2, Math.PI / 2))).Value),
        new IntersectingLine(P(0, 0), new Vector3D(1, 1, 0), new Line(P(5, 0), P(5, 10))),
        new ConstrainedArcs(new CenterArc(P(0, 0), 3, Angle.FromDegrees(0), Angle.FromDegrees(180)).Edge, new Line(P(-5, -1), P(5, -1)).Edge, 1.0),
        new ConstrainedLines(new CenterArc(P(0, 0), 3, Angle.FromDegrees(0), Angle.FromDegrees(180)).Edge, P(6, 6)),
        new Airfoil("2412"),
        new Wedge(4, 3, 2, (1, 0.5), (3, 1.5)),
        new Text("Kerf", 5, new ModelTextOptions { Path = new CenterArc(P(0, 0), 20, Angle.FromDegrees(30), Angle.FromDegrees(120)), PositionOnPath = 0.1, Rotation = Angle.FromDegrees(25) }),
        new Text("Kerf", 5),
        new Patch([new Line(P(0, 0), P(4, 0, 1)), new Line(P(4, 0, 1), P(4, 3)), new Line(P(4, 3), P(0, 3, 1)), new Line(P(0, 3, 1), P(0, 0))]),
        new NetworkSurface([new Line(P(0, 0), P(2, 0, 1)), new Line(P(0, 2, 1), P(2, 2))], [new Line(P(0, 0), P(0, 2, 1)), new Line(P(2, 0, 1), P(2, 2))]),
    ];

    private sealed record Move(string Name, Func<ModelShape, ModelShape> Apply, Func<ModelShape, Transform3D> Transformation);

    private static readonly Placement Somewhere = Placement.Translation(3, -2, 5) * Placement.Rotation(new Axis3D(P(1, 1, 0), new Direction3D(1, 2, 3)), Angle.FromDegrees(35));
    private static readonly Placement There = Placement.Translation(-4, 1, 2) * Placement.Rotation(Axis3D.ZAxis, Angle.FromDegrees(-50));
    private static readonly Axis3D Turn = new(P(2, -1, 0), new Direction3D(0, 1, 1));
    private static readonly Frame3D Mirror = new(P(1, 2, 3), new Direction3D(1, 1, 0));
    private static readonly Frame3D Local = new Frame3D(P(5, 5, 1), new Direction3D(0, 0, 1), new Direction3D(1, 1, 0));
    private static readonly Vector3D Shift = new(2, -3, 4);

    private static IEnumerable<Move> Moves() =>
    [
        new("Moved", s => s.Moved(Somewhere), _ => Somewhere.Transform),
        new("Located", s => s.Located(There), s => There.Transform.Multiplied(s.Shape.Placement.Transform.Inverted())),
        new("Rotated", s => s.Rotated(Turn, Angle.FromDegrees(40)), _ => Transform3D.Rotation(Turn, Angle.FromDegrees(40))),
        new("Rotated with its geometry", s => s.Rotated(Turn, Angle.FromDegrees(40), transformGeometry: true), _ => Transform3D.Rotation(Turn, Angle.FromDegrees(40))),
        new("Translated", s => s.Translated(Shift), _ => Transform3D.Translation(Shift)),
        new("Translated with its geometry", s => s.Translated(Shift, transformGeometry: true), _ => Transform3D.Translation(Shift)),
        new("Mirrored", s => s.Mirrored(Mirror), _ => Transform3D.Mirror(Mirror)),
        new("WithPosition", s => s.WithPosition(P(7, 8, 9)), s => s.Shape.Placement.WithOrigin(P(7, 8, 9)).Transform.Multiplied(s.Shape.Placement.Transform.Inverted())),
        new("ToLocalCoordinates", s => Local.ToLocalCoordinates(s), _ => Local.ForwardTransform.ToTransform()),
        new("FromLocalCoordinates", s => Local.FromLocalCoordinates(s), _ => Local.ReverseTransform.ToTransform()),
        new("Mirrored then moved", s => s.Mirrored(Mirror).Moved(Somewhere), _ => Somewhere.Transform.Multiplied(Transform3D.Mirror(Mirror))),
        new("Moved, mirrored, located", s => s.Moved(Somewhere).Mirrored(Mirror).Located(There), s =>
        {
            var mirrored = s.Moved(Somewhere).Mirrored(Mirror);
            return There.Transform.Multiplied(mirrored.Shape.Placement.Transform.Inverted()).Multiplied(Transform3D.Mirror(Mirror)).Multiplied(Somewhere.Transform);
        }),
    ];

    [Fact]
    public void Every_concrete_object_has_a_sample()
    {
        var sampled = Samples().Select(s => s.GetType()).ToHashSet();
        var missing = typeof(ModelShape).Assembly.GetTypes()
            .Where(t => t.IsPublic && !t.IsAbstract && typeof(ModelShape).IsAssignableFrom(t) && !sampled.Contains(t))
            .Select(t => t.Name).ToList();
        Assert.Empty(missing);
    }

    [Fact]
    public void Every_position_an_object_keeps_follows_every_move_and_mirror()
    {
        var failures = new List<string>();
        int checkedValues = 0;
        var positionClasses = new HashSet<string>();
        foreach (var sample in Samples())
        {
            var properties = PositionProperties(sample.GetType()).ToList();
            foreach (var move in Moves())
            {
                var moved = move.Apply(sample);
                Assert.Equal(sample.GetType(), moved.GetType());
                var t = move.Transformation(sample);
                foreach (var property in properties)
                {
                    var before = property.GetValue(sample);
                    var after = property.GetValue(moved);
                    if (before is null && after is null)
                        continue;
                    var expected = Expected(before, t).ToList();
                    var got = PointsOf(after).ToList();
                    checkedValues++;
                    positionClasses.Add($"{sample.GetType().Name}.{property.Name}");
                    if (!Matches(expected, got, Unordered(property)))
                        failures.Add($"{sample.GetType().Name}.{property.Name} after {move.Name}: expected {string.Join(" ", expected)}, got {string.Join(" ", got)}");
                }
            }
        }
        output.WriteLine($"{checkedValues} values of {positionClasses.Count} properties: {string.Join(", ", positionClasses.Order())}");
        Assert.Empty(failures);
        // The properties the plan names are among those checked
        Assert.Superset(new HashSet<string>(["Polygon.Points", "SlotCenterPoint.Point", "SlotCenterPoint.SlotCenter", "TangentRadiusArc.Start", "TangentRadiusArc.Center",
            "TangentRadiusArc.End", "Airfoil.CamberLine", "SlotCurve.Curve", "Triangle.EdgeA", "Triangle.EdgeB", "Triangle.EdgeC", "Triangle.VertexA",
            "Triangle.VertexB", "Triangle.VertexC", "Text.Path"]), positionClasses);
    }

    // Measured from the shape, not from the property's own transformation: what a sketch object keeps is where its shape is,
    // from the start (its own alignment and turn, decision 3121) and after a mirror and a move
    [Fact]
    public void Positions_are_where_the_shape_is_from_the_start()
    {
        var polygon = new Polygon([P(0, 0), P(5, 0), P(6, 3), P(1, 4)], Angle.FromDegrees(30), new Alignment(Align.Minimum, Align.Center));
        var slot = new SlotCenterPoint(P(1, 2), P(5, 4), 2, Angle.FromDegrees(45));
        var curveSlot = new SlotCurve(new Line(P(0, 0), P(8, 3)), 1.5, Angle.FromDegrees(30));
        var arc = new TangentRadiusArc(P(1, 2, 3), new Vector3D(1, 1, 0), 2, Angle.FromDegrees(120));
        var triangle = new Triangle(3, 4, 5, align: new Alignment(Align.Minimum, Align.Minimum), rotation: Angle.FromDegrees(70));
        foreach (var move in new Func<ModelShape, ModelShape>[] { s => s, s => s.Mirrored(Mirror).Moved(Somewhere), s => Local.ToLocalCoordinates(s.Rotated(Turn, Angle.FromDegrees(80), true)) })
        {
            var p = (Polygon)move(polygon);
            var corners = p.Vertices().Select(v => v.Point).ToList();
            Assert.All(p.Points, point => Assert.Contains(corners, c => c.DistanceTo(point) < 1e-9));

            var s = (SlotCenterPoint)move(slot);
            Assert.True(s.SlotCenter.DistanceTo(s.Center(CenterOf.Mass)!.Value) < 1e-9, $"{s.SlotCenter} {s.Center(CenterOf.Mass)}");
            // The end arcs' centres are the point and its opposite
            var arcCenters = s.Edges().Select(e => e.ArcCenter).OfType<Point3D>().ToList();
            Assert.NotEmpty(arcCenters);
            Assert.All(arcCenters, center => Assert.True(Math.Min(center.DistanceTo(s.Point), center.DistanceTo(s.SlotCenter + (s.SlotCenter - s.Point))) < 1e-9));

            var c = (SlotCurve)move(curveSlot);
            var line = c.Curve.AsShape().Edges()[0];
            Assert.True(c.Center(CenterOf.Mass)!.Value.DistanceTo(line.PositionAt(0.5)) < 1e-9);

            var a = (TangentRadiusArc)move(arc);
            Assert.True(new[] { a.Edge.PositionAt(0), a.Edge.PositionAt(1) }.Min(x => x.DistanceTo(a.Start)) < 1e-9);
            Assert.True(new[] { a.Edge.PositionAt(0), a.Edge.PositionAt(1) }.Min(x => x.DistanceTo(a.End)) < 1e-9);
            Assert.True(a.Edge.ArcCenter!.Value.DistanceTo(a.Center) < 1e-9);

            var t = (Triangle)move(triangle);
            Assert.Equal(3, t.EdgeA.Length, 9);
            Assert.Equal(4, t.EdgeB.Length, 9);
            Assert.Equal(5, t.EdgeC.Length, 9);
            Assert.Contains(t.Edges(), e => e.AsShape().IsSame(t.EdgeA.AsShape()));
            // A vertex is the corner opposite its side
            Assert.True(t.EdgeB.FindCommonVertex(t.EdgeC)!.Value.AsShape().IsSame(t.VertexA.AsShape()));
            Assert.True(t.EdgeA.FindCommonVertex(t.EdgeC)!.Value.AsShape().IsSame(t.VertexB.AsShape()));
            Assert.True(t.EdgeA.FindCommonVertex(t.EdgeB)!.Value.AsShape().IsSame(t.VertexC.AsShape()));
        }
    }

    [Fact]
    public void An_unmoved_object_keeps_its_positions_to_the_bit()
    {
        var points = new[] { P(0.1, 0.2), P(5.3, 0.7), P(6.1, 3.9) };
        var polygon = new Polygon(points);
        Assert.Null(polygon.SinceBuilt);
        Assert.Equal(points, polygon.Points);
        var arc = new TangentRadiusArc(P(1.1, 2.2, 3.3), new Vector3D(1, 1, 0), 2, Angle.FromDegrees(120));
        Assert.Equal(P(1.1, 2.2, 3.3), arc.Start);
        // A move there and back is a transformation still: the positions are computed, not kept
        Assert.NotNull(polygon.Moved(Placement.Translation(1, 0, 0)).SinceBuilt);
        // A scale gives the base kind, which keeps none
        Assert.Null(((ModelShape)polygon.Moved(Placement.Translation(1, 0, 0))).Scaled(2).SinceBuilt);
    }

    private static IEnumerable<PropertyInfo> PositionProperties(Type type) =>
        type.GetProperties(BindingFlags.Public | BindingFlags.Instance)
            .Where(p => p.DeclaringType is { } d && d != typeof(ModelShape) && d != typeof(Part) && d != typeof(Sketch) && d != typeof(Curve)
                        && p.GetIndexParameters().Length == 0 && IsPosition(p.PropertyType));

    private static bool IsPosition(Type t) =>
        t == typeof(Point3D) || t == typeof(IReadOnlyList<Point3D>) || t == typeof(Edge) || t == typeof(Wire) || t == typeof(Vertex)
        || t == typeof(IShape1D) || t == typeof(Vector3D) || t == typeof(Direction3D) || t == typeof(Axis3D) || t == typeof(Frame3D)
        || t == typeof(Placement);

    // Curves are compared by their ends and middle, whichever way round a mirror leaves them
    private static bool Unordered(PropertyInfo p) => p.PropertyType != typeof(Point3D) && p.PropertyType != typeof(IReadOnlyList<Point3D>);

    private static IEnumerable<Point3D> PointsOf(object? value) => value switch
    {
        null => [],
        Point3D p => [p],
        IEnumerable<Point3D> points => points,
        Vertex v => [v.Point],
        Edge e => [e.PositionAt(0), e.PositionAt(0.5), e.PositionAt(1)],
        Wire w => [w.PositionAt(0), w.PositionAt(0.5), w.PositionAt(1)],
        Curve c => [c.PositionAt(0), c.PositionAt(0.5), c.PositionAt(1)],
        IShape1D s => PointsOf(TopoUtil.Typed(s.AsShape())),
        // A vector's or frame's points: its tip from the origin, or its origin and axes' tips
        Vector3D v => [P(v.X, v.Y, v.Z)],
        Direction3D d => [P(d.X, d.Y, d.Z)],
        Axis3D a => [a.Origin, a.Origin + a.Direction.ToVector()],
        Frame3D f => [f.Origin, f.Origin + f.XDirection.ToVector(), f.Origin + f.ZDirection.ToVector()],
        Placement l => [P(0, 0).Transformed(l.Transform), P(1, 0).Transformed(l.Transform), P(0, 0, 1).Transformed(l.Transform)],
        _ => throw new InvalidOperationException($"No points for {value.GetType().Name}"),
    };

    // The original's points transformed; a vector or direction turned (and mirrored), not moved
    private static IEnumerable<Point3D> Expected(object? before, Transform3D t) => before switch
    {
        Vector3D v => PointsOf(v.Transformed(t)),
        Direction3D d => PointsOf(d.Transformed(t)),
        _ => PointsOf(before).Select(p => p.Transformed(t)),
    };

    private static bool Matches(List<Point3D> expected, List<Point3D> got, bool unordered)
    {
        if (expected.Count != got.Count)
            return false;
        const double tolerance = 1e-7;
        if (!unordered)
            return expected.Zip(got).All(pair => pair.First.DistanceTo(pair.Second) < tolerance);
        return expected.All(e => got.Any(g => g.DistanceTo(e) < tolerance)) && got.All(g => expected.Any(e => e.DistanceTo(g) < tolerance));
    }
}
