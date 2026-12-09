#:package Kerf.Modeling@0.8.0
#:property PublishAot=false
using Kerf;
using Kerf.Geometry;
using Kerf.Drawing;
using Kerf.Meshing;
using Kerf.Modeling;
using Kerf.Topology;
using static Kerf.Modeling.Operations;

Part box = new Box(60, 40, 10) - new Cylinder(8, 10);
Part part = Fillet(box, box.Edges().GroupBy(Axis3D.ZAxis).Last(), 2).Value;
Part pin = Placement.Translation(0, 0, 15) * new Cylinder(7, 20);

var mesh = part.Shape.Mesh(Renderer.DefaultMeshOptions(part.Shape).Value).Value;
var pinMesh = pin.Shape.Mesh(Renderer.DefaultMeshOptions(pin.Shape).Value).Value;
var scene = new Scene(new SceneItem(mesh), new SceneItem(pinMesh, new Color(0.2, 0.4, 0.8)));

Result<RgbaImage> image = Renderer.Render(scene, Camera.Isometric, new RenderOptions { Width = 640, Height = 480 });
if (!image.TryGetValue(out RgbaImage? picture)) { Console.Error.WriteLine(image.Error); return 1; }
using (var file = File.Create("part.png"))
    Console.WriteLine($"png {Png.Write(picture, file)}, {picture.Width}x{picture.Height}");
Console.WriteLine($"{new FileInfo("part.png").Length} bytes");
return 0;
