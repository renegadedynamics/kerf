#:package Kerf.Sketching@0.12.0
#:property PublishAot=false
// The guide's "Wireframe: points, splines through them, curves joined" (0.12.0): reference points, a spline with
// conditions on its tangents, a curve joined smoothly and its joins, a tagged point along an edge, and a sketch's point
// found after solving
using Kerf;
using Kerf.Geometry;
using Kerf.Topology;
using Kerf.Modeling;
using Kerf.Sketching;
using static Kerf.Modeling.Operations;

// Points from geometry and numbers
Edge arc = new ThreePointArc(new Point3D(0, 0, 0), new Point3D(10, 10, 0), new Point3D(20, 0, 0)).Edge;
Point3D quarter = ReferencePoints.Along(arc, 0.25).Value;
Console.WriteLine($"1 a quarter along the arc ({quarter.X:F3}, {quarter.Y:F3}) (guide: (2.929, 7.071))");
Point3D back = ReferencePoints.Between(arc, new Point3D(20, 0, 0), new Point3D(10, 10, 0), 0.5).Value;
Console.WriteLine($"2 half way from its end to its top ({back.X:F3}, {back.Y:F3}) (guide: (17.071, 7.071))");
Point3D onAxis = ReferencePoints.Cylindrical(Axis3D.ZAxis, new Vector3D(1, 0, 0), 5, Angle.FromDegrees(90), 3);
Point3D pole = ReferencePoints.Spherical(Axis3D.ZAxis, new Vector3D(1, 0, 0), 5, Angle.Zero, Angle.FromDegrees(90));
Console.WriteLine($"3 cylindrical {onAxis}, spherical {pole} (guide: (0, 5, 3), (0, 0, 5))");
Face top = new Box(10, 10, 10).Faces().GroupBy(Axis3D.ZAxis).Last()[0];
Point3D through = ReferencePoints.Intersection(new Line(new Point3D(1, 2, -20), new Point3D(1, 2, 20)).Edge, top).Value;
Console.WriteLine($"4 the line meets the top at {through} (guide: (1, 2, 5))");
Console.WriteLine($"5 {ReferencePoints.OnFace(new Circle(5).Faces()[0], 0.95, 0.95).Error!.Code} (guide: modeling.point-outside-face)");

// A spline through points with conditions on its tangents
Spline spline = new([
    new SplinePoint(new Point3D(0, 0, 0)).With(new SplineTangent.PerpendicularTo(Frame3D.XY)),     // leaves straight up
    new Point3D(10, 5, 8),
    new SplinePoint(new Point3D(20, 0, 10)) { Tangents = [new SplineTangent.Along(new Vector3D(1, 0, 0))], Weight = 2 },
]);
Vector3D start = spline.Edge.TangentAt(0);
Console.WriteLine($"6 it leaves along ({start.X:F3}, {start.Y:F3}, {start.Z:F3}) (guide: (0, 0, 1))");
var refused = Spline.Make([new SplinePoint(new Point3D(0, 0, 0)).With(new SplineTangent.Along(new Vector3D(1, 0, 0))).With(new SplineTangent.PerpendicularTo(Frame3D.XY)),
                           new Point3D(5, 3, 1)]);
Console.WriteLine($"7 {refused.Error!.Code} (guide: modeling.spline-tangents-conflict)");

// Joined: the spline between the line and the arc takes their directions
Curve joined = Curve.Join([new Line(new Point3D(-10, 0, 0), new Point3D(0, 0, 0)),
                           new Spline(new Point3D(0, 0, 0), new Point3D(5, 4, 0), new Point3D(10, 0, 0)),
                           new ThreePointArc(new Point3D(10, 0, 0), new Point3D(15, -5, 0), new Point3D(20, 0, 0))], smoothAt: [0, 1]).Value;
foreach (CurveJoin join in joined.Joins().Value)
    Console.WriteLine($"8 join {join.Index} at {join.Point} turns {join.Angle.Degrees:F6} degrees, smooth {join.Smooth} (guide: 0, True)");
Console.WriteLine($"9 {Curve.Join([new Line(new Point3D(0, 0, 0), new Point3D(10, 0, 0)), new Line(new Point3D(10, 0, 0), new Point3D(20, 5, 0))], smoothAt: [0]).Error!.Code} (guide: modeling.join-not-smooth)");

// A tagged point along an edge, carried by FindRegions
Curve frame = new Polyline([new Point3D(0, 0, 0), new Point3D(40, 0, 0), new Point3D(40, 20, 0), new Point3D(0, 20, 0)], close: true);
Curve marked = frame.WithTag("drill", frame.Edges()[0], 0.25);
Sketch regions = FindRegions([marked, new Line(new Point3D(25, 0, 0), new Point3D(25, 20, 0))]).Value;
TaggedPoint drill = regions.TaggedPoint("drill").Value;
Console.WriteLine($"10 drill at {drill.Point}, {drill.Fraction:F3} along an edge {drill.Edge!.Value.Length:F3} long (guide: (10, 0, 0), 0.400, 25)");

// A sketch's point found after solving, tagged
ConstrainedSketch sketch = new ConstrainedSketch()
    .Line("bottom", new(0, 0), new(40, 0)).Line("right", new(40, 0), new(40, 20))
    .Line("top", new(40, 20), new(0, 20)).Line("left", new(0, 20), new(0, 0))
    .Coincident("c1", "bottom.end", "right.start").Coincident("c2", "right.end", "top.start")
    .Coincident("c3", "top.end", "left.start").Coincident("c4", "left.end", "bottom.start")
    .PointAlong("third", "bottom", 1.0 / 3).Tag("hole", "third");
SketchSolution solution = sketch.Solve().Value;
Point2D third = solution.Position("third");
Console.WriteLine($"11 third at ({third.X:F3}, {third.Y:F3}), tagged at x {FindRegions(solution.ToCurve().Value).Value.TaggedPoint("hole").Value.Point.X:F3} (guide: (13.333, 0), 13.333)");
