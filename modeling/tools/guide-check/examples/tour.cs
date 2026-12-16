#:package Kerf.Modeling@0.8.0
#:property PublishAot=false
using Kerf;
using Kerf.Geometry;
using Kerf.Topology;
using Kerf.Exchange;
using Kerf.Modeling;
using Kerf.Meshing;
using static Kerf.Modeling.Operations;

// 1. Primitives and Booleans
Part block = new Box(40, 30, 20);
Part withHole = block - new Cylinder(5, 20);
Console.WriteLine($"1 block {block.Volume:F3}, with hole {withHole.Volume:F3}");

// 2. A sketch extruded
Sketch outline = new Rectangle(50, 20) - new Circle(4);
Result<Part> bar = Extrude(outline, 8);
Console.WriteLine($"2 bar {bar.IsSuccess} {bar.Value.Volume:F3}");

// 3. Fillet the top edges, selected by position
Part box = new Box(30, 30, 10);
var topEdges = box.Edges().GroupBy(Axis3D.ZAxis).Last();
Result<Part> rounded = Fillet(box, topEdges, 2);
Console.WriteLine($"3 rounded {rounded.IsSuccess} {(rounded.IsSuccess ? rounded.Value.Volume : 0):F3}");

// 4. A fillet that can't be built fails as a Result, not an exception
Result<Part> tooBig = Fillet(box, topEdges, 20);
Console.WriteLine($"4 too big: {tooBig.IsSuccess} {tooBig.Error}");

// 5. Chamfer the vertical edges
var vertical = box.Edges().ParallelTo(Axis3D.ZAxis);
Result<Part> chamfered = Chamfer(box, vertical, 1.5);
Console.WriteLine($"5 chamfered {chamfered.IsSuccess} {chamfered.Value.Volume:F3}");

// 6. Shell: hollow the box out, open at the top
Face top = box.Faces().OrderBy(Axis3D.ZAxis).Last();
Result<Part> cup = Offset(box, -1.5, new ModelOffsetOptions { Openings = [top] });
Console.WriteLine($"6 cup {cup.IsSuccess} {(cup.IsSuccess ? cup.Value.Volume : 0):F3}");

// 7. Revolve a profile on the XZ plane about Z
Sketch profile = Frame3D.XZ * new Rectangle(5, 10, align: new Alignment(Align.Minimum, Align.Minimum));
Result<Part> ring = Revolve(profile.Moved(Placement.Translation(10, 0, 0)), Axis3D.ZAxis);
Console.WriteLine($"7 ring {ring.IsSuccess} {(ring.IsSuccess ? ring.Value.Volume : 0):F3}");

// 8. Loft between a square and a circle
Sketch bottom = new Rectangle(20, 20);
Sketch topSection = Placement.Translation(0, 0, 30) * new Circle(6);
Result<LoftedPart> loft = Loft([bottom, topSection]);
Console.WriteLine($"8 loft {loft.IsSuccess} {(loft.IsSuccess ? loft.Value.Part.Volume : 0):F3}");

// 9. Patterns
Part plate = new Box(100, 60, 5) - new GridPlacements(40, 40, 3, 2) * new Cylinder(3, 5);
Console.WriteLine($"9 plate {plate.Volume:F3} faces {plate.Faces().Count}");

// 10. Mesh
var mesh = rounded.Value.Triangulate(0.05);
Console.WriteLine($"10 mesh {mesh.TriangleCount} triangles, {mesh.Faces.Count} faces");

// 11. Export
Console.WriteLine($"11 step {Exporters3D.ExportStep(rounded.Value, "rounded.step")}, stl {Exporters3D.ExportStl(rounded.Value, "rounded.stl", new StlWriteOptions { LinearDeflection = 0.01 })}");

// 12. Import, and check
Result<ModelShape> back = Importers.ImportStep("rounded.step");
Console.WriteLine($"12 import {back.IsSuccess} volume {back.Value.Volume:F3} valid {back.Value.IsValid}");

// 13. Warnings
{
    var r = Offset(box, -1.5, new ModelOffsetOptions { Openings = [top] });
    Console.WriteLine($"13 warnings: {(r.IsSuccess ? string.Join("; ", r.Value.Warnings.Select(d => d.Message)) : "")} | result diagnostics: {string.Join("; ", r.Diagnostics)}");
}

// 14. The kernel's mesher: a Result, with faces it couldn't mesh as warnings
Result<Kerf.Meshing.ShapeMesh> km = rounded.Value.Shape.Mesh(new Kerf.Meshing.MeshOptions { LinearDeflection = 0.05, AngularDeflection = Angle.FromRadians(0.3) });
Console.WriteLine($"14 kernel mesh {km.IsSuccess} {km.Value.TriangleCount} triangles, {km.Value.Faces.Count} faces, diagnostics [{string.Join("; ", km.Diagnostics)}]");

// 15. Handling a failure without exceptions
if (!Fillet(box, topEdges, 20).TryGetValue(out Part? p15))
    Console.WriteLine("15 handled the failure");

// 16. Sphere mesh accuracy
var sphere = new Sphere(10);
var sm = sphere.Shape.Mesh(new Kerf.Meshing.MeshOptions { LinearDeflection = 0.01 }).Value;
Console.WriteLine($"16 sphere {sm.TriangleCount} triangles");
