#:package Kerf.Sketching@0.8.0
#:property PublishAot=false
// The guide's section 10, "Sketching on a solid: projected geometry" (unit 19D3)
using Kerf;
using Kerf.Geometry;
using Kerf.Topology;
using Kerf.Modeling;
using Kerf.Sketching;
using static Kerf.Modeling.Operations;

// A 40 × 30 × 10 plate with a hole of radius 4 through it at (20, 15)
Shape plate = Kerf.Booleans.BooleanOperations.Cut([Kerf.Construction.Primitives.Box(40, 30, 10).Value.Shape], [Kerf.Construction.Primitives.Cylinder(4, 10, Frame3D.XY.WithOrigin(new Point3D(20, 15, 0))).Value.Shape]).Value.Shape;
Face top = plate.Faces().OrderBy(Axis3D.ZAxis).Last();
Edge rim = plate.Edges().Where(GeometryKind.Circle).OrderBy(Axis3D.ZAxis).First();     // the hole's rim, underneath
Edge back = top.Edges().Where(GeometryKind.Line).OrderBy(Axis3D.YAxis).Last();
Edge right = top.Edges().Where(GeometryKind.Line).OrderBy(Axis3D.XAxis).Last();

// On the top face (its plane's origin at the face's centre, (20, 15, 10)): a ring about the hole and a 10 × 5 tab in the
// back right corner, placed by the projected edges alone
var sketch = ConstrainedSketch.OnFace(top)
    .Project("hole", rim).Project("back", back).Project("right", right)
    .Circle("outer", new(1, 1), 7).Circle("inner", new(0.5, 0), 3)
    .Concentric("k1", "outer", "hole").Concentric("k2", "inner", "hole")
    .Equal("e", "inner", "hole").Diameter("d", "outer", 16)
    .Line("a", new(11, 14), new(19, 14)).Line("b", new(19, 14), new(19, 11))
    .Line("c", new(19, 11), new(11, 11)).Line("dd", new(11, 11), new(11, 14))
    .Coincident("j1", "a.end", "b.start").Coincident("j2", "b.end", "c.start")
    .Coincident("j3", "c.end", "dd.start").Coincident("j4", "dd.end", "a.start")
    .Collinear("on1", "a", "back").Collinear("on2", "b", "right")
    .Parallel("p1", "c", "back").Parallel("p2", "dd", "right")
    .Length("w", "a", 10).Length("h", "b", 5);

var hole = (SketchCircle)sketch.Entity("hole");
Point3D center = sketch.Frame.FromLocalCoordinates(new Point3D(hole.Center.X, hole.Center.Y, 0));
Console.WriteLine($"1 the hole projected: centre ({centre.X:F3}, {centre.Y:F3}, {centre.Z:F3}), radius {hole.Radius:F3}, reference {hole.IsReference} (guide: (20, 15, 10), 4, True)");

SketchSolution solution = sketch.Solve().Value;
Point3D corner = solution.GlobalPoint("a.end");
Console.WriteLine($"2 solved: degrees of freedom {solution.DegreesOfFreedom}, the tab's corner at ({corner.X:F3}, {corner.Y:F3}, {corner.Z:F3}) (guide: 0, (40, 30, 10))");
Console.WriteLine($"3 the profile: {string.Join(", ", solution.Edges().Select(e => e.Id))}; with the references, {solution.Edges(includeReferences: true).Length} edges (guide: outer, inner, a, b, c, dd; 9)");

Sketch regions = FindRegions(solution.Edges().Select(e => (Shape)e.Edge), solution.Plane).Value;
Console.WriteLine($"4 regions {string.Join(", ", regions.Faces().Select(f => f.Area).Order().Select(a => a.ToString("F3")))} (guide: 50.000, 50.265, 150.796)");
var ring = regions.Faces().Single(f => Math.Abs(f.Area - 48 * Math.PI) < 1e-6);
var tab = regions.Faces().Single(f => Math.Abs(f.Area - 50) < 1e-6);
Shape whole = Kerf.Booleans.BooleanOperations.Fuse([plate], [Extrude([ring, tab], 5).Value.Shape]).Value.Shape;
Console.WriteLine($"5 extruded 5 and fused: volume {whole.Volume:F3}, {whole.Solids().Count} solid (guide: 12501.327, 1)");

// What it won't do: move projected geometry (the back edge is 15 from the hole's centre, not 12)
var moved = sketch.Distance("far", "hole.center", "back", 12).Solve();
Console.WriteLine($"6 {moved.Error!.Code}: {moved.Error!.Message}");

// An edge seen end-on is a point, and every solve says so
Edge post = plate.Edges().Where(GeometryKind.Line).ParallelTo(Axis3D.ZAxis).OrderBy(Axis3D.XAxis).Last();
var below = new ConstrainedSketch(Frame3D.XY).Project("post", post);
Console.WriteLine($"7 {below.Entity("post").GetType().Name}; " + string.Join("; ", below.Solve().Diagnostics.Select(d => $"{d.Code}: {d.Message}")));

// A circle at an angle projects to an ellipse: radius 5 tilted 60° about x, radii 5 along x and 2.5 across
var tilted = Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.At(new Point3D(0, 0, 0), new Vector3D(1, 0, 0), new Vector3D(0, -Math.Sqrt(3), 1)), 5)).Value;
var seen = (SketchEllipse)new ConstrainedSketch(Frame3D.XY).Project("t", tilted).Entity("t");
Console.WriteLine($"8 the tilted circle: {seen.GetType().Name}, radii {seen.MajorRadius:F6} and {seen.MinorRadius:F6}, major axis's end ({seen.MajorAxisEnd.X:F6}, {seen.MajorAxisEnd.Y:F6}) (guide: 5, 2.5; (5, 0))");
