#:package Kerf.Modeling@0.8.0
#:property PublishAot=false
using Kerf;
using Kerf.Geometry;
using Kerf.Topology;
using Kerf.Modeling;
using static Kerf.Modeling.Operations;
using Kerf.Drawing;
using Kerf.Exchange;
Part shape = new Box(60, 40, 10) - new Cylinder(8, 10);
Part part = Fillet(shape, shape.Edges().GroupBy(Axis3D.ZAxis).Last(), 2).Value;
Result written = new ExportDxf(new DxfWriteOptions { Unit = LengthUnit.Millimeter })
    .WithLayer("cut", ColorIndex.Red)
    .WithLayer("engrave", ColorIndex.Blue, lineWeight: 0.25)
    .WithShape(new Rectangle(50, 20) - new Circle(4), "cut")
    .WithShape(Placement.Translation(18, 0) * new Circle(2), "engrave")
    .Write("plate.dxf");

// A drawing: the visible lines on "visible", the hidden ones on "hidden" (grey, dashed)
Result<LineDrawing> drawing = part.Shape.ProjectLines(Camera.Isometric);
new ExportDxf().WithDrawing(drawing.Value).Write("part.dxf");
Console.WriteLine($"plate.dxf {written} [{string.Join(" | ", written.Diagnostics)}]");
var dxf = new ExportDxf(); var same = dxf; dxf.WithLayer("x"); Console.WriteLine($"immutable: AddLayer on its own left it unchanged {ReferenceEquals(dxf, same)} {dxf.WithLayer("x") != dxf}");
var r12 = new ExportDxf(new DxfWriteOptions { Version = DxfVersion.R12 }).WithShape(new Ellipse(10, 5)).WithDrawing(drawing.Value).Write("part-r12.dxf"); Console.WriteLine($"r12 {r12}");
var off = new ExportDxf().WithShape(Frame3D.XZ * new Circle(3)).Write("offplane.dxf"); Console.WriteLine($"off-plane {off} [{string.Join(" | ", off.Diagnostics.Select(d => d.Code))}]");
try { new ExportDxf().WithShape(new Circle(3), "nolayer"); Console.WriteLine("no layer: accepted"); } catch (Exception e) { Console.WriteLine($"no layer: {e.GetType().Name}"); }
