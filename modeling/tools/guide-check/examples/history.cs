#:package Kerf.Modeling@0.9.0
#:property PublishAot=false
// The guide's "Selecting faces and edges", "What an operation made: Select.New and Select.Last"
using Kerf;
using Kerf.Geometry;
using Kerf.Modeling;
using Kerf.Topology;
using static Kerf.Modeling.Operations;

Part block = Extrude(new Rectangle(40, 20), 10).Value;
var made = block.Faces(Select.New).Value;
Console.WriteLine($"1 extruded: {made.Count} of {block.Faces().Count} faces new, the lowest at z {made.Min(f => f.Center().Z):F3} (guide: the sides and the top)");
Part holed = block - Placement.Translation(z: 10) * new Cylinder(4, 8);
var rim = holed.Edges(Select.New).Value;
Console.WriteLine($"2 cut: {rim.Count} new edge, a {rim[0].GeometryKind} of radius {rim[0].Radius:F3} at z {rim[0].Center().Z:F3} (guide: the circle in the top)");
Part rounded = Fillet(holed, rim, 1).Value;
Console.WriteLine($"3 filleted: {rounded.Faces().Count} faces, volume {rounded.Volume:F3}");
Console.WriteLine($"4 mirrored: {Mirror(block, Frame3D.YZ.Offset(30)).Faces(Select.New).Value.Count} new");
Part swept = Sweep(new Circle(2), new Line(new Point3D(0, 0, 0), new Point3D(0, 0, 10))).Value.Shape;
var sweptNew = swept.Faces(Select.New);
Console.WriteLine($"5 swept: history {(swept.History is null ? "none" : "kept")}, {(sweptNew.IsSuccess ? $"{sweptNew.Value.Count} new" : $"unknown ({sweptNew.Error!.Code})")}");
// "What a step made, through the steps after it"
Part plate = new Box(60, 40, 10);
Part boss = Extrude(Placement.Translation(z: 5) * new Rectangle(20, 10), 8).Value;
Part joined = plate + boss;
Part top = Fillet(joined, joined.EdgesMadeBy(boss).Value.Where(e => e.Center().Z > 12.9), 1).Value;
Console.WriteLine($"6 made by the boss: {top.FacesMadeBy(boss).Value.Count} faces, {top.FacesMadeBy(boss, MadeByIncluding.Generated).Value.Count} with the rounds (guide: four walls and the top, and four rounds)");
