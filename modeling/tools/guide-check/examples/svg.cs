#:package Kerf.Modeling@0.8.0
#:property PublishAot=false
using Kerf;
using Kerf.Geometry;
using Kerf.Drawing;
using Kerf.Modeling;
using static Kerf.Modeling.Operations;

Part box = new Box(60, 40, 10) - new Cylinder(8, 10);
Part part = Fillet(box, box.Edges().GroupBy(Axis3D.ZAxis).Last(), 2).Value;

// Hidden-line projection, then SVG
Result<LineDrawing> iso = part.Shape.ProjectLines(Camera.Isometric);
if (!iso.TryGetValue(out LineDrawing? drawing)) { Console.Error.WriteLine(iso.Error); return 1; }
Result written;
using (var file = File.Create("iso.svg"))
    written = Svg.Write(drawing, file);
Console.WriteLine($"iso: {written}, {new FileInfo("iso.svg").Length} bytes");

// A front view, visible lines only, as a string
var front = part.Shape.ProjectLines(Camera.Front, new DrawingOptions { IncludeHidden = false }).Value;
string svg = Svg.WriteToString(front, new SvgOptions { IncludeHidden = false, Margin = 2 });
File.WriteAllText("front.svg", svg);
Console.WriteLine($"front: {svg.Length} characters, starts {svg[..Math.Min(60, svg.Length)].ReplaceLineEndings(" ")}");

// A custom view
var camera = Camera.LookAt(new Point3D(100, -80, 60), Point3D.Origin, Direction3D.UnitZ);
Console.WriteLine($"custom: {part.Shape.ProjectLines(camera).IsSuccess}");
return 0;
