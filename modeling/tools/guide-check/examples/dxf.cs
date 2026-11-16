#:package Kerf.Modeling@0.8.0
#:property PublishAot=false
using Kerf;
using Kerf.Geometry;
using Kerf.Topology;
using Kerf.Modeling;
using static Kerf.Modeling.Operations;
using Kerf.Drawing;
Part shape = new Box(60, 40, 10) - new Cylinder(8, 10);
Part part = Fillet(shape, shape.Edges().GroupBy(Axis.Z).Last(), 2).Value;
Result written = new ExportDxf(unit: Unit.Millimeter)
    .AddLayer("cut", ColorIndex.Red)
    .AddLayer("engrave", ColorIndex.Blue, lineWeight: 0.25)
    .AddShape(new Rectangle(50, 20) - new Circle(4), "cut")
    .AddShape(new Pos(18, 0) * new Circle(2), "engrave")
    .Write("plate.dxf");

// A drawing: the visible lines on "visible", the hidden ones on "hidden" (grey, dashed)
Result<LineDrawing> drawing = part.Shape.ProjectLines(Camera.Isometric);
new ExportDxf().AddDrawing(drawing.Value).Write("part.dxf");
Console.WriteLine($"plate.dxf {written} [{string.Join(" | ", written.Diagnostics)}]");
var dxf = new ExportDxf(); var same = dxf; dxf.AddLayer("x"); Console.WriteLine($"immutable: AddLayer on its own left it unchanged {ReferenceEquals(dxf, same)} {dxf.AddLayer("x") != dxf}");
var r12 = new ExportDxf(DxfVersion.R12).AddShape(new Ellipse(10, 5)).AddDrawing(drawing.Value).Write("part-r12.dxf"); Console.WriteLine($"r12 {r12}");
var off = new ExportDxf().AddShape(new Location(Plane.XZ) * new Circle(3)).Write("offplane.dxf"); Console.WriteLine($"off-plane {off} [{string.Join(" | ", off.Diagnostics.Select(d => d.Code))}]");
try { new ExportDxf().AddShape(new Circle(3), "nolayer"); Console.WriteLine("no layer: accepted"); } catch (Exception e) { Console.WriteLine($"no layer: {e.GetType().Name}"); }
