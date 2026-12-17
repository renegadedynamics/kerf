#:package Kerf.Modeling@0.8.0
#:property PublishAot=false
using Kerf;
using Kerf.Geometry;
using Kerf.Topology;
using Kerf.Modeling;
using static Kerf.Modeling.Operations;
Point3D[] points = [new(0, 0, 0), new(10, 0, 0), new(0, 10, 0), new(0, 0, 10), new(3, 3, 3)];
// Primitives: Box, Cylinder, Sphere, Cone, Torus, Wedge; holes: Hole, CounterBoreHole, CounterSinkHole
Part block = new Box(40, 30, 20);
Part withHole = block - new Cylinder(5, 20);            // 24000 - 1570.796 = 22429.204

// A sketch, extruded
Sketch outline = new Rectangle(50, 20) - new Circle(4);
Result<Part> bar = Extrude(outline, 8);                 // 7597.876

// A profile on another plane, revolved about Z
Sketch profile = Frame3D.XZ * new Rectangle(5, 10, align: new Alignment(Align.Minimum, Align.Minimum));
Result<Part> ring = Revolve(profile.Moved(Placement.Translation(10, 0, 0)), Axis3D.ZAxis);   // π(15² − 10²)·10

// A loft between sections
Sketch bottom = new Rectangle(20, 20);
Sketch top = Placement.Translation(0, 0, 30) * new Circle(6);
Result<LoftedPart> loft = Loft([bottom, top]);   // .Value.Part is the solid, .Value.Report what it did

// The convex hull of points: one face for each flat side (points closer than 1e-6 count as one)
Part hull = new ConvexPolyhedron(points);
Result<ConvexPolyhedron> checkedHull = ConvexPolyhedron.Make(points);   // modeling.hull-failed if the points are flat or too few

// Patterns: spacing first, then counts
Part plate = new Box(100, 60, 5) - new GridPlacements(40, 40, 3, 2) * new Cylinder(3, 5);   // six holes
Console.WriteLine($"withHole {withHole.Volume:F3} bar {bar.Value.Volume:F3} ring {ring.Value.Volume:F3} pi {Math.PI*(225-100)*10:F3} loft {loft.Value.Part.Volume:F3}");
Console.WriteLine($"hull {hull.Volume:F3} faces {hull.Faces().Count} checked {checkedHull.IsSuccess}; plate {plate.Volume:F3} holes {plate.Faces().Where(GeometryKind.Cylinder).Count}");
Point3D[] flat = [new(0,0,0), new(1,0,0), new(0,1,0)];
Console.WriteLine($"flat: {ConvexPolyhedron.Make(flat).Error?.Code}");
