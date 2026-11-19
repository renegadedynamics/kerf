#:package Kerf.Modeling@0.9.0
#:property PublishAot=false
// The guide's "Selecting faces and edges", "What an operation made: Select.New and Select.Last"
using Kerf;
using Kerf.Geometry;
using Kerf.Modeling;
using static Kerf.Modeling.Operations;

Part block = Extrude(new Rectangle(40, 20), 10).Value;
var made = block.Faces(Select.New);
Console.WriteLine($"1 extruded: {made.Count} of {block.Faces().Count} faces new, the lowest at z {made.Min(f => f.Center().Z):F3} (guide: the sides and the top)");
Part holed = block - new Pos(z: 10) * new Cylinder(4, 8);
var rim = holed.Edges(Select.New);
Console.WriteLine($"2 cut: {rim.Count} new edge, a {rim[0].GeomType} of radius {rim[0].Radius:F3} at z {rim[0].Center().Z:F3} (guide: the circle in the top)");
Part rounded = Fillet(rim, 1).Value;
Console.WriteLine($"3 filleted: {rounded.Faces().Count} faces, volume {rounded.Volume:F3}");
Console.WriteLine($"4 mirrored: {Mirror(block, Plane.YZ.Offset(30)).Faces(Select.New).Count} new");
using (var warnings = Warnings.Capture())
{
    Part swept = Sweep(new Circle(2), new Line(new Point3D(0, 0, 0), new Point3D(0, 0, 10))).Value;
    Console.WriteLine($"5 swept: history {(swept.History is null ? "none" : "kept")}, {swept.Faces(Select.New).Count} new");
    foreach (var message in warnings.Messages)
        Console.WriteLine($"  warning: {message}");
}
