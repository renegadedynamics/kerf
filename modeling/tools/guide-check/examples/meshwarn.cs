#:package Kerf.Modeling@0.8.0
#:property PublishAot=false
using Kerf;
using Kerf.Geometry;
using Kerf.Topology;
using Kerf.Modeling;
using static Kerf.Modeling.Operations;
using Kerf.Meshing;
using Kerf.Exchange;
Part box = new Box(30, 30, 10);
Part rounded = Fillet(box, box.Edges().GroupBy(Axis3D.ZAxis).Last(), 2).Value;
Part sphere = new Sphere(10);
Part longBar = new Box(200, 10, 10);
Part bar = new Cylinder(10, 40);
Part filletedBar = Fillet(bar, bar.Edges().GroupBy(Axis3D.ZAxis).Last(), 0.3).Value;
foreach (var (name, part) in new[] { ("rounded", rounded), ("sphere", sphere), ("filletedBar", filletedBar) })
{
var written = Exporters3D.ExportStl(part, $"{name}.stl");                    // 0.01 mm by default (0.10; it was relative to each edge before)
foreach (var d in written.Diagnostics) Console.WriteLine(d);              // warning mesh.deflection-exceeded: Face 2 is …
    Console.WriteLine($"{name}: {written} [{string.Join(" | ", written.Diagnostics)}]");
    using (var w = Warnings.Capture()) { var m = part.Triangulate(0.05); Console.WriteLine($"  Triangulate warnings {w.Messages.Count}"); }
    var km = part.Shape.Mesh(new MeshOptions { LinearDeflection = 0.001, IsRelative = true });
    Console.WriteLine($"  kernel relative: [{string.Join(" | ", km.Diagnostics)}]");
}
var opt = Exporters3D.ExportStl(filletedBar, "filleted-005.stl", new StlWriteOptions { LinearDeflection = 0.005, AngularDeflection = 0.5 });
Console.WriteLine($"filleted cylinder at 0.005 mm/0.5: [{string.Join(" | ", opt.Diagnostics)}]");
