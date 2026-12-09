#:package Kerf.Modeling@0.8.0
#:property PublishAot=false
using Kerf;
using Kerf.Geometry;
using Kerf.Drawing;
using Kerf.Meshing;
using Kerf.Fillets;
using Kerf.Modeling;
using static Kerf.Modeling.Operations;

// Hulls
Point3D[] cube = [new(0, 0, 0), new(1, 0, 0), new(0, 1, 0), new(1, 1, 0), new(0, 0, 1), new(1, 0, 1), new(0, 1, 1), new(1, 1, 1),
                  new(1, 1, 1 + 1e-7)];
Part hull = new ConvexPolyhedron(cube);
Console.WriteLine($"hull volume {hull.Volume:F6} faces {hull.Faces().Count} valid {hull.IsValid}");
Point3D[] flat = [new(0, 0, 0), new(1, 0, 0), new(0, 1, 0), new(1, 1, 0)];
var flatHull = ConvexPolyhedron.Make(flat);
Console.WriteLine($"flat hull: {flatHull.IsSuccess} {flatHull.Error}");

// Chamfer limits and tight corners, as in the guide
Part block = new Box(40, 30, 30);
Part body = Fillet(block, block.Edges().ParallelTo(Axis3D.ZAxis), 1.7).Value;
var end = body.Edges().GroupBy(Axis3D.ZAxis).Last();
Result<Part> refused = Chamfer(body, end, 3);
Console.WriteLine($"refused: {refused.IsSuccess} {refused.Error}");
Result<Part> past = Chamfer(body, end, 3, options: new ChamferOptions { TightCorners = TightCorners.Collapse });
Console.WriteLine($"past: {past.IsSuccess} {(past.IsSuccess ? past.Value.Volume : 0):F3} valid {(past.IsSuccess && past.Value.IsValid)}");
Console.WriteLine($"max chamfer {body.FindMaximumChamferDistance(end).Value}");

// See-through
var mesh = body.Shape.Mesh(Renderer.DefaultMeshOptions(body.Shape).Value).Value;
var pin = new Cylinder(5, 50);
var pinMesh = pin.Shape.Mesh(Renderer.DefaultMeshOptions(pin.Shape).Value).Value;
var scene = new Scene(new SceneItem(mesh, new Color(0.2, 0.5, 0.9, 0.35)), new SceneItem(pinMesh, new Color(0.9, 0.3, 0.2)));
var image = Renderer.Render(scene, Camera.Isometric, new RenderOptions { Width = 400, Height = 300 }).Value;
using (var f = File.Create("see-through.png")) Console.WriteLine($"png {Png.Write(image, f)}");
return 0;
