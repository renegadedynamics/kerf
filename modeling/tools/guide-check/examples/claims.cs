#:package Kerf.Modeling@0.8.0
#:property PublishAot=false
using Kerf;
using Kerf.Geometry;
using Kerf.Topology;
using Kerf.Modeling;
using Kerf.Meshing;
using Kerf.Exchange;
using static Kerf.Modeling.Operations;

Part box = new Box(30, 30, 10);
Part part = box - new Cylinder(5, 10);
Result<Part> cut = box.Subtract(new Cylinder(5, 10));
Console.WriteLine($"TrySubtract {cut.IsSuccess} {cut.Value.Volume:F3}");
Console.WriteLine($"circles {part.Edges().Where(GeometryKind.Circle).Count}, longest {part.Edges().OrderBy(ShapeKey.Length).Last().Length:F3}, between {part.Faces().Between(Axis3D.ZAxis, 0, 5).Count}");
Console.WriteLine($"linq {part.Edges().Where(e => e.Length > 20).ToShapeList().Count}");
var tol = MeshOptions.For(part.Shape);
Console.WriteLine($"tolerances {tol}");
var capped = part.Shape.Mesh(new MeshOptions { LinearDeflection = 1e-6, MaxTriangles = 10000 });
Console.WriteLine($"capped {capped.IsSuccess} {capped.Error}");
Part filleted = Fillet(box, box.Edges().GroupBy(Axis3D.ZAxis).Last(), 2).Value;
Console.WriteLine($"b123d {filleted.Volume:F3}");
Console.WriteLine($"glb {Exporters3D.ExportGltf(part, "part.glb", new GltfWriteOptions { Binary = true })} 3mf {Exporters3D.ExportThreeMf(part, "part.3mf")} brep {Exporters3D.ExportBrep(part, "part.brep")}");
var brep = Importers.ImportBrep("part.brep");
Console.WriteLine($"brep {brep.IsSuccess} {new Point3D(1, 2, 3).IsNear(new Point3D(1, 2, 3 + 1e-9))}");
// The forms without a target are gone in 0.10 (the guide's "Common mistakes"): the part comes first
Console.WriteLine($"fillet part first {Fillet(box, box.Edges().GroupBy(Axis3D.ZAxis).Last(), 2).IsSuccess}");
Console.WriteLine($"taper {Extrude(new Rectangle(10, 10), 10, new ModelExtrudeOptions { Taper = Angle.FromDegrees(5) }).Value.Volume:F3}");
try { var x = Fillet(box, box.Edges().GroupBy(Axis3D.ZAxis).Last(), 20).Value; } catch (InvalidOperationException) { Console.WriteLine("Value throws IOE"); }
