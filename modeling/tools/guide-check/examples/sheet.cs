#:package Kerf.Modeling@0.8.0
#:property PublishAot=false
using Kerf;
using Kerf.Geometry;
using Kerf.Topology;
using Kerf.Modeling;
using static Kerf.Modeling.Operations;
using Kerf.Drawing;
using Kerf.Fonts;   // TextAlign, for notes

Part plate = new Box(30, 20, 10) - new Cylinder(4, 10);
var sheet = new Sheet(PageSize.A4)          // landscape by default; ISO A0 to A10, Letter, Legal, Ledger, ANSI C to E
{
    TitleBlock = new TitleBlock { Title = "Plate", PartNumber = "KF-0001", Date = "2026-11-09", Author = "Kerf" },
    Views =
    [
        new SheetView(plate.Shape.ProjectLines(Camera.Top).Value, new Point2D(90, 140), 2),    // 2:1, centred there
        new SheetView(plate.Shape.ProjectLines(Camera.Front).Value, new Point2D(200, 140), 2),
        new SheetView(plate.Shape.ProjectLines(Camera.Isometric).Value, new Point2D(90, 60), 1),
    ],
};
LineDrawing drawn = sheet.Draw().Value;      // a Result: it warns of a view or an entry that doesn't fit
File.WriteAllText("plate.svg", Svg.WriteToString(drawn, sheet.ToSvgOptions()));   // a page of the paper's size
new ExportDxf().WithDrawing(drawn).Write("plate.dxf");                             // millimetres from its corner

// A note on any drawing: text at a point, set in a font
DrawingNote note = DrawingNote.Make("Ø8 through", new Point2D(20, 15), new NoteStyle { Size = 3.5 }).Value;
LineDrawing annotated = plate.Shape.ProjectLines(Camera.Top).Value.WithNotes(note);
string asText = Svg.WriteToString(annotated, new SvgOptions { TextOutput = TextOutput.Text });
new ExportDxf(new DxfWriteOptions { TextOutput = TextOutput.Text }).WithDrawing(annotated).Write("plate-top.dxf");
var dr = sheet.Draw(); Console.WriteLine($"sheet {dr.IsSuccess} diags [{string.Join(" | ", dr.Diagnostics)}]");
var opts = sheet.ToSvgOptions(); Console.WriteLine($"page {opts.PageWidth} x {opts.PageHeight} {opts.Unit}");
Console.WriteLine($"plate.svg {new FileInfo("plate.svg").Length} bytes; plate.dxf {new ExportDxf().WithDrawing(drawn).Write("plate.dxf")}");
File.WriteAllText("plate-top-text.svg", asText);
Console.WriteLine($"asText has <text> {asText.Contains("<text")}; plate-top.dxf {new FileInfo("plate-top.dxf").Length} bytes");
File.WriteAllText("plate-top-outlines.svg", Svg.WriteToString(annotated));
new ExportDxf().WithDrawing(annotated).Write("plate-top-outlines.dxf");
new ExportDxf(new DxfWriteOptions { FillOutlines = false }).WithDrawing(annotated).Write("plate-top-nofill.dxf");
var r12 = new ExportDxf(new DxfWriteOptions { Version = DxfVersion.R12, TextOutput = TextOutput.Text }).WithDrawing(annotated).Write("plate-top-r12.dxf");
Console.WriteLine($"r12 text: [{string.Join(" | ", r12.Diagnostics.Select(d => d.Code))}]");
var over = (sheet with { Views = [new SheetView(plate.Shape.ProjectLines(Camera.Top).Value, new Point2D(250, 30), 5)] }).Draw();
Console.WriteLine($"overflow: {over.IsSuccess} [{string.Join(" | ", over.Diagnostics.Select(d => d.Code))}]");
Console.WriteLine($"empty note: {DrawingNote.Make("", new Point2D(0,0)).Error?.Code}");
// same sheet, same file
Console.WriteLine($"deterministic {Svg.WriteToString(sheet.Draw().Value, sheet.ToSvgOptions()) == File.ReadAllText("plate.svg")}");
